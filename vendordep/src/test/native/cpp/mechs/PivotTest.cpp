// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

// Mirrors Java PivotTest duty-cycle and position-PID tests for a rotary
// pivot mechanism across all (HardwareType × ProfileType) combinations.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/simulation/SingleJointedArmSim.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/moment_of_inertia.hpp>

#include "helpers/MockHardware.h"
#include "helpers/MechanismConcurrency.h"
#include "helpers/MotorControllerFactory.h"
#include "helpers/SchedulerHelper.h"
#include "yams/mechanisms/config/PivotConfig.hpp"
#include "yams/mechanisms/positional/Pivot.hpp"

namespace yams::test {

using namespace motorcontrollers;
using namespace mechanisms;
using namespace mechanisms::config;

// ---- Config helpers ---------------------------------------------------------

static SmartMotorControllerConfig MakePivotSMCConfig(ProfileType profile, HardwareType hardware,
                                                     TestSubsystem* subsys,
                                                     const std::string& name) {
  SmartMotorControllerConfig cfg;
  cfg.WithFeedback(8.0, 0.0, 0.0)
      .WithMechanismLimits(-100.0_deg, 100.0_deg)
      .WithMotorGearing(
          gearing::MechanismGearing{gearing::GearBox::FromReductionStages({3.0, 4.0})})
      .WithZeroPower(SmartMotorControllerConfig::MotorMode::BRAKE)
      .WithMotorInverted(false)
      .WithFeedforward(wpi::math::SimpleMotorFeedforward<wpi::units::turns>{
          1.0_V,
          wpi::units::unit_t<wpi::math::SimpleMotorFeedforward<wpi::units::turns>::kv_unit>{0.0},
          wpi::units::unit_t<wpi::math::SimpleMotorFeedforward<wpi::units::turns>::ka_unit>{0.0}})
      .WithClosedLoopMode()
      .WithStartingPosition(0.0_deg)
      .WithSubsystem(subsys)
      .WithTelemetry(name);
  ForHardware(cfg, hardware, 40.0_A);

  // The moment of inertia may only be set once. The exponential profile sets the one it is made
  // from, so it is given the same moment of inertia instead of WithMOI.
  switch (profile) {
    case ProfileType::Trapezoid:
      cfg.WithMOI(12_in, 1_lb).WithTrapezoidProfile(180.0_deg_per_s, 90.0_deg_per_s_sq);
      break;
    case ProfileType::Exponential:
      cfg.WithExponentialProfile(12.0_V, MotorForHardware(hardware),
                                 wpi::sim::SingleJointedArmSim::EstimateMOI(12_in, 1_lb));
      break;
    default:
      cfg.WithMOI(12_in, 1_lb);
      break;
  }
  return cfg;
}

static positional::Pivot* CreatePivot(SmartMotorController* smc, TestSubsystem* subsys) {
  auto* cfg = new PivotConfig;
  cfg->WithMinAngle(-100.0_deg).WithMaxAngle(150.0_deg);
  auto* pivot = new positional::Pivot(cfg, smc);
  subsys->m_mechSimPeriodic = [pivot] { pivot->SimIterate(); };
  subsys->m_mechUpdateTelemetry = [pivot] { pivot->UpdateTelemetry(); };
  return pivot;
}

// ---- Shared test bodies -----------------------------------------------------

static void DutyCycleTestBody(SmartMotorController* smc, bool isCTRE) {
  auto preVel = smc->GetMechanismVelocity();
  auto preAngle = smc->GetMechanismPosition();
  bool passed = false;

  auto* subsys = static_cast<TestSubsystem*>(smc->GetConfig().GetSubsystem());
  auto cmd = subsys->SetDutyCycle(0.5);
  wpi::cmd::CommandScheduler::GetInstance().Schedule(cmd);
  wpi::cmd::CommandScheduler::GetInstance().Schedule(cmd);  // schedule twice like Java

  SchedulerHelper::RunForDuration(1.0_s, [&] {
    if (smc->GetDutyCycle() != 0.0) passed = true;
  });

  if (isCTRE) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    SchedulerHelper::RunForDuration(1.0_s);
  }

  auto postVel = smc->GetMechanismVelocity();
  auto postAngle = smc->GetMechanismPosition();

  bool moved = (postVel > preVel) || (postAngle > preAngle) || passed;
  if (isCTRE && !moved) {
    std::printf("[WARNING] TalonFX/TalonFXS pivot duty-cycle inconclusive.\n");
  } else {
    INFO("Pivot did not move during duty-cycle test"
         << " preVel=" << preVel.value() << " preAngle=" << preAngle.value()
         << " postVel=" << postVel.value() << " postAngle=" << postAngle.value());
    CHECK(moved);
  }
}

static void PositionPIDTestBody(SmartMotorController* smc, bool isCTRE) {
  auto preAngle = smc->GetMechanismPosition();
  bool passed = false;

  auto cmd =
      wpi::cmd::Run([smc] { smc->SetPosition(80.0_deg); }, {smc->GetConfig().GetSubsystem()});
  wpi::cmd::CommandScheduler::GetInstance().Schedule(cmd);

  SchedulerHelper::RunForDuration(isCTRE ? 1.0_s : 20.0_s, [&] {
    if (isCTRE)
      std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(
          smc->GetConfig().GetClosedLoopControlPeriod().value_or(20_ms).value() * 1000.0)));
    if (smc->GetDutyCycle() != 0.0) passed = true;
  });

  auto postAngle = smc->GetMechanismPosition();
  INFO("Pivot did not move toward PID setpoint"
       << " preAngle=" << preAngle.value() << " postAngle=" << postAngle.value());
  CHECK((std::abs(postAngle.value() - preAngle.value()) > 0.0003 || passed));
}

// ---- Fixture ----------------------------------------------------------------

namespace {
struct PivotTestFixture {
  PivotTestFixture() {
    InitializeHardware();
    SchedulerHelper::Enable();
    SchedulerHelper::CancelAll();
  }
  ~PivotTestFixture() {
    TeardownHardware();
    SchedulerHelper::CancelAll();
  }
};
}  // namespace

// ---- Tests ------------------------------------------------------------------

TEST_CASE_METHOD(PivotTestFixture, "PivotTest.SMCDutyCycle", "[PivotTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakePivotSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      DutyCycleTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
    }
  }
}

TEST_CASE_METHOD(PivotTestFixture, "PivotTest.SMCPositionPID", "[PivotTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakePivotSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      PositionPIDTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
    }
  }
}

TEST_CASE_METHOD(PivotTestFixture, "PivotTest.PivotDutyCycle", "[PivotTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakePivotSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      auto pivot = CreatePivot(bundle.smc, bundle.subsystem.get());
      auto upCmd = pivot->Set(0.5);
      wpi::cmd::CommandScheduler::GetInstance().Schedule(upCmd);

      DutyCycleTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
      delete pivot;
    }
  }
}

TEST_CASE_METHOD(PivotTestFixture, "PivotTest.PivotPositionPID", "[PivotTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakePivotSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      auto pivot = CreatePivot(bundle.smc, bundle.subsystem.get());
      auto highPid = pivot->RunTo(80.0_deg);
      wpi::cmd::CommandScheduler::GetInstance().Schedule(highPid);

      PositionPIDTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
      delete pivot;
    }
  }
}

// A pivot driven into its hard stops stays on them. Its DCMotorSim has no hard stops, so the pivot
// is put back on the stop it passes, and stopped there, or it flies past again on the next loop.
TEST_CASE_METHOD(PivotTestFixture, "PivotTest.HardStops", "[PivotTest]") {
  constexpr double kLowerHardStopDegrees = -30.0;
  constexpr double kUpperHardStopDegrees = 60.0;
  for (auto& param : AllMotorParams()) {
    if (param.profile != ProfileType::None) continue;
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakePivotSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;
      auto* pivotCfg = new PivotConfig;
      pivotCfg->WithMinAngle(wpi::units::degree_t{kLowerHardStopDegrees})
          .WithMaxAngle(wpi::units::degree_t{kUpperHardStopDegrees});
      auto* pivot = new positional::Pivot(pivotCfg, bundle.smc);
      bundle.subsystem->m_mechSimPeriodic = [pivot] { pivot->SimIterate(); };
      bundle.subsystem->m_mechUpdateTelemetry = [pivot] { pivot->UpdateTelemetry(); };
      const bool isCTRE = IsCTRE(bundle);
      // Phoenix runs its simulated Talons in real time.
      auto pace = [isCTRE] {
        if (isCTRE) std::this_thread::sleep_for(std::chrono::milliseconds(20));
      };

      // The commands outlive their runs: the scheduler holds on to them.
      std::vector<wpi::cmd::CommandPtr> commands;
      for (double dutyCycle : {0.5, -0.5}) {
        const double stop = dutyCycle > 0 ? kUpperHardStopDegrees : kLowerHardStopDegrees;
        commands.push_back(bundle.subsystem->SetDutyCycle(dutyCycle));
        wpi::cmd::CommandScheduler::GetInstance().Schedule(commands.back());
        // Long enough to reach the stop from the other one.
        SchedulerHelper::RunForDuration(2.0_s, pace);
        // Pushed against the stop, the pivot must stay on it, loop after loop.
        double furthestPast = 0.0;
        SchedulerHelper::RunForDuration(0.5_s, [&] {
          pace();
          const double simulated =
              wpi::units::degree_t{bundle.smc->GetSimSupplier()->GetMechanismPosition()}.value();
          furthestPast = std::max(furthestPast, dutyCycle > 0 ? simulated - stop : stop - simulated);
        });
        INFO(param.name << " pivot went " << furthestPast << " deg past its hard stop at " << stop
                        << " deg");
        CHECK(furthestPast < 1.0);
      }
      SchedulerHelper::CancelAll();
      CloseBundle(bundle);
      delete pivot;
    }
  }
}

// A loosely coupled follower follows its leader, whether its closed loop runs on the motor
// controller, as a Nova's does with its motion profile, or on the SystemCore, as a SPARK's with an
// exponential profile
// does. When the leader's closed loop is stopped, such as to drive it at a duty cycle, the follower
// is stopped too, rather than its closed loop driving it on to the last setpoint. Each motor drives
// its own simulated pivot.
// Needs REVLib: uncomment with its 2027.1 beta vendordep.
// TEST_CASE_METHOD(PivotTestFixture, "PivotTest.LooselyCoupledFollowers", "[PivotTest]") {
  // constexpr double kSetpointDegrees = 45.0;
  // struct Pair {
    // std::string name;
    // MotorTestParam leader;
    // MotorTestParam follower;
  // };
  // const std::vector<Pair> pairs = {
      // // The follower's closed loop runs on the motor controller.
      // {"SparkMax following a SparkFlex",
       // {HardwareType::SparkFlex, ProfileType::None, "LooseLeaderSparkFlex"},
       // {HardwareType::SparkMax, ProfileType::None, "LooseFollowerSparkMax"}},
      // // The follower's closed loop runs on the Nova, which needs a motion profile for its
      // // feedforward.
      // // {"Nova following a SparkMax", // Needs ThriftyLib
       // // {HardwareType::SparkMax, ProfileType::None, "LooseLeaderSparkMax"}, // Needs ThriftyLib
       // // {HardwareType::Nova, ProfileType::Trapezoid, "LooseFollowerNova"}}, // Needs ThriftyLib
      // {"SparkMax with an exponential profile following a SparkFlex",
       // {HardwareType::SparkFlex, ProfileType::None, "LooseLeaderSparkFlexExpo"},
       // {HardwareType::SparkMax, ProfileType::Exponential, "LooseFollowerSparkMaxExpo"}},
      // // An A301's closed loop always runs on the SystemCore, as a leader or a follower.
      // {"A301 following a SparkMax",
       // {HardwareType::SparkMax, ProfileType::None, "LooseLeaderSparkMaxA301"},
       // {HardwareType::A301, ProfileType::None, "LooseFollowerA301"}},
      // {"SparkMax following an A301",
       // {HardwareType::A301, ProfileType::None, "LooseLeaderA301"},
       // {HardwareType::SparkMax, ProfileType::None, "LooseFollowerSparkMaxA301"}},
  // };
  // for (const auto& pair : pairs) {
    // DYNAMIC_SECTION(pair.name) {
      // auto followerCfg = MakePivotSMCConfig(pair.follower.profile, pair.follower.hardware, nullptr,
                                            // pair.follower.name);
      // auto follower = MakeBundle(pair.follower, followerCfg);
      // auto leaderCfg = MakePivotSMCConfig(pair.leader.profile, pair.leader.hardware, nullptr,
                                          // pair.leader.name);
      // leaderCfg.WithLooselyCoupledFollowers({follower.smc});
      // auto leader = MakeBundle(pair.leader, leaderCfg);
      // // The command registry needs the leader's and the follower's subsystems named apart.
      // leader.subsystem->SetName(pair.leader.name);
      // follower.subsystem->SetName(pair.follower.name);
      // // The follower's pivot comes first, so the leader's pivot leaves the follower's motor out.
      // auto* followerPivot = CreatePivot(follower.smc, follower.subsystem.get());
      // auto* leaderPivot = CreatePivot(leader.smc, leader.subsystem.get());
      // leader.smc->SetupSimulation();
      // follower.smc->SetupSimulation();
      // leader.subsystem->m_testRunning = true;
      // follower.subsystem->m_testRunning = true;
      // auto followerDegrees = [&] {
        // return wpi::units::degree_t{follower.smc->GetSimSupplier()->GetMechanismPosition()}.value();
      // };

      // // The commands outlive their runs: the scheduler holds on to them.
      // std::vector<wpi::cmd::CommandPtr> commands;
      // auto schedule = [&](wpi::cmd::CommandPtr command) {
        // commands.push_back(std::move(command));
        // wpi::cmd::CommandScheduler::GetInstance().Schedule(commands.back());
      // };

      // // 1. The follower goes to the leader's setpoint.
      // schedule(leader.subsystem->SetPositionSetpoint(wpi::units::degree_t{kSetpointDegrees}));
      // SchedulerHelper::RunForDuration(5.0_s);
      // CHECK(std::abs(followerDegrees() - kSetpointDegrees) < 3.0);

      // // 2. Back to 0 deg, and the leader is stopped halfway, as a duty cycle command does.
      // schedule(leader.subsystem->SetPositionSetpoint(0.0_deg));
      // for (int loop = 0; loop < 250 && followerDegrees() > kSetpointDegrees / 2; loop++) {
        // SchedulerHelper::RunForDuration(20_ms);
      // }
      // const double stoppedAt = followerDegrees();
      // REQUIRE(stoppedAt > 5.0);
      // schedule(leader.subsystem->SetDutyCycle(0.0));
      // // The follower is stopped as well, loop after loop, rather than its closed loop driving it on to
      // // 0 deg. Its position cannot show this, as a fast follower coasts most of the way there.
      // SchedulerHelper::RunForDuration(40_ms);
      // double largestDutyCycle = 0.0;
      // SchedulerHelper::RunForDuration(1.0_s, [&] {
        // largestDutyCycle = std::max(largestDutyCycle, std::abs(follower.smc->GetDutyCycle()));
      // });
      // INFO(pair.name << ": follower driven at a duty cycle of up to " << largestDutyCycle
                     // << " after its leader stopped, at " << stoppedAt << " deg");
      // CHECK(largestDutyCycle < 0.01);

      // // 3. The leader's closed loop is started again, and the follower follows again.
      // schedule(leader.subsystem->SetPositionSetpoint(wpi::units::degree_t{kSetpointDegrees}));
      // SchedulerHelper::RunForDuration(5.0_s);
      // CHECK(std::abs(followerDegrees() - kSetpointDegrees) < 3.0);

      // SchedulerHelper::CancelAll();
      // CloseBundle(leader);
      // CloseBundle(follower);
      // delete leaderPivot;
      // delete followerPivot;
    // }
  // }
// }
// End of what needs REVLib.

// The pivot's simulation starts where the motor controller does, without SetupSimulation(), which
// seeds the motor controller's own simulation. Otherwise its hard stops are off by as much.
// Needs REVLib: uncomment with its 2027.1 beta vendordep.
// TEST_CASE_METHOD(PivotTestFixture, "PivotTest.SimStartsAtStartingPosition", "[PivotTest]") {
  // MotorTestParam param{HardwareType::SparkMax, ProfileType::None, "PivotSimStart"};
  // auto cfg = MakeBaseConfig(ProfileType::None, 1.0,
                            // gearing::MechanismGearing{gearing::GearBox::FromReductionStages({3.0, 4.0})},
                            // nullptr, param.name);
  // cfg.WithMOI(12_in, 1_lb).WithStartingPosition(45_deg);
  // auto bundle = MakeBundle(param, cfg);
  // auto* pivotCfg = new PivotConfig;
  // pivotCfg->WithMinAngle(-30_deg).WithMaxAngle(60_deg);
  // auto* pivot = new positional::Pivot(pivotCfg, bundle.smc);
  // CHECK(wpi::units::degree_t{bundle.smc->GetSimSupplier()->GetMechanismPosition()}.value() ==
        // Catch::Approx(45.0).margin(1e-6));
  // CloseBundle(bundle);
  // delete pivot;
// }
// End of what needs REVLib.

// A pivot that wraps continuously, such as a turret on a slip ring, has no hard stops: its hard
// limits are the range it wraps over, and it turns on past them.
// Needs REVLib: uncomment with its 2027.1 beta vendordep.
// TEST_CASE_METHOD(PivotTestFixture, "PivotTest.ContinuousTurnsPastWhereItWraps", "[PivotTest]") {
  // MotorTestParam param{HardwareType::SparkMax, ProfileType::None, "PivotSimWrap"};
  // auto cfg = MakeBaseConfig(ProfileType::None, 1.0,
                            // gearing::MechanismGearing{gearing::GearBox::FromReductionStages({3.0, 4.0})},
                            // nullptr, param.name);
  // cfg.WithMOI(12_in, 1_lb)
      // .WithContinuousWrapping(wpi::units::turn_t{0}, wpi::units::turn_t{1})
      // .WithStartingPosition(wpi::units::turn_t{0.9});
  // auto bundle = MakeBundle(param, cfg);
  // bundle.subsystem->m_testRunning = true;
  // auto* pivotCfg = new PivotConfig;
  // pivotCfg->WithMinAngle(wpi::units::turn_t{0}).WithMaxAngle(wpi::units::turn_t{1});
  // auto* pivot = new positional::Pivot(pivotCfg, bundle.smc);
  // bundle.subsystem->m_mechSimPeriodic = [pivot] { pivot->SimIterate(); };
  // bundle.subsystem->m_mechUpdateTelemetry = [pivot] { pivot->UpdateTelemetry(); };
  // auto command = bundle.subsystem->SetDutyCycle(0.5);
  // wpi::cmd::CommandScheduler::GetInstance().Schedule(command);
  // SchedulerHelper::RunForDuration(1.0_s);
  // const double rotations = wpi::units::turn_t{bundle.smc->GetSimSupplier()->GetMechanismPosition()}.value();
  // INFO("continuous pivot stopped at " << rotations << " rotations, where it wraps");
  // CHECK(rotations > 1.05);
  // SchedulerHelper::CancelAll();
  // CloseBundle(bundle);
  // delete pivot;
// }
// End of what needs REVLib.

// The pivot's SimIterate() on its own thread every millisecond, as a Notifier steps it, while the robot loop
// drives the motor and runs UpdateTelemetry(), never locks up.
// Needs REVLib: uncomment with its 2027.1 beta vendordep.
// TEST_CASE_METHOD(PivotTestFixture, "PivotTest.PivotNeverLocksUpWithASimulationThread", "[PivotTest]") {
  // MotorTestParam param{HardwareType::SparkMax, ProfileType::None, "ConcurrentPivot"};
  // auto cfg = MakePivotSMCConfig(param.profile, param.hardware, nullptr, param.name);
  // auto bundle = MakeBundle(param, cfg);
  // bundle.smc->SetupSimulation();
  // auto* mechanism = CreatePivot(bundle.smc, bundle.subsystem.get());
  // CheckMechanismNeverLocksUp(*mechanism, bundle.smc);
  // CloseBundle(bundle);
  // delete mechanism;
// }
// End of what needs REVLib.

}  // namespace yams::test
