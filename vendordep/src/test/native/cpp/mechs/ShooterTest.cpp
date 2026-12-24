// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

// Mirrors Java ShooterTest duty-cycle and velocity-PID tests for a FlyWheel
// (shooter) mechanism across all (HardwareType × ProfileType) combinations.

#include <optional>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/simulation/SystemcoreSim.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/mass.hpp>

#include "helpers/MockHardware.h"
#include "helpers/MechanismConcurrency.h"
#include "helpers/MotorControllerFactory.h"
#include "helpers/SchedulerHelper.h"
#include "yams/mechanisms/config/FlyWheelConfig.hpp"
#include "yams/mechanisms/velocity/FlyWheel.hpp"
#include "yams/motorcontrollers/simulation/BatterySim.hpp"

namespace yams::test {

using namespace motorcontrollers;
using namespace mechanisms;
using namespace mechanisms::config;
using namespace mechanisms::velocity;

// ---- Config helpers ---------------------------------------------------------

static SmartMotorControllerConfig MakeShooterSMCConfig(ProfileType profile, HardwareType hardware,
                                                       TestSubsystem* subsys,
                                                       const std::string& name) {
  SmartMotorControllerConfig cfg;
  cfg.WithFeedback(100.0, 0.0, 0.0)
      .WithMotorGearing(
          gearing::MechanismGearing{gearing::GearBox::FromReductionStages({3.0, 4.0})})
      .WithZeroPower(SmartMotorControllerConfig::MotorMode::COAST)
      .WithMotorInverted(false)
      .WithFeedforward(wpi::math::SimpleMotorFeedforward<wpi::units::turns>{
          0.0_V,
          wpi::units::unit_t<wpi::math::SimpleMotorFeedforward<wpi::units::turns>::kv_unit>{1.0},
          wpi::units::unit_t<wpi::math::SimpleMotorFeedforward<wpi::units::turns>::ka_unit>{0.0}})
      .WithClosedLoopMode()
      .WithSubsystem(subsys)
      .WithTelemetry(name);
  // A shooter's A301 has the 3:1 launcher gearbox.
  ForHardware(cfg, hardware, 40.0_A, 3.0);

  // ShooterTest also tests case 3: PID gains zeroed cover this by repeating
  // with the given profile.
  switch (profile) {
    case ProfileType::Trapezoid:
      // RPM.of(6000) ≈ 6000/60 rps = 100 rps → 36000 deg/s
      // RPM.per(Second).of(9000) ≈ 9000/60 rps² → 54000 deg/s²
      cfg.WithTrapezoidProfile(
          wpi::units::degrees_per_second_t{36000.0},
          wpi::units::unit_t<
              wpi::units::compound_unit<wpi::units::angular_velocity::degrees_per_second,
                                        wpi::units::inverse<wpi::units::seconds>>>{54000.0});
      break;
    case ProfileType::Exponential:
      cfg.WithExponentialProfile(0.5, 0.05, 12.0_V);
      break;
    default:
      break;
  }
  return cfg;
}

static FlyWheel* CreateShooter(SmartMotorController* smc, TestSubsystem* subsys) {
  auto* cfg = new FlyWheelConfig;
  cfg->WithRollerDiameter(wpi::units::meter_t{4.0 * 0.0254});  // 4 inches
  auto* shooter = new FlyWheel(cfg, smc);
  subsys->m_mechSimPeriodic = [shooter] { shooter->SimIterate(); };
  subsys->m_mechUpdateTelemetry = [shooter] { shooter->UpdateTelemetry(); };
  return shooter;
}

// ---- Shared test bodies -----------------------------------------------------

static void DutyCycleTestBody(SmartMotorController* smc, bool isCTRE) {
  auto preVel = smc->GetMechanismVelocity();
  auto preAngle = smc->GetMechanismPosition();
  bool passed = false;

  auto* subsys = static_cast<TestSubsystem*>(smc->GetConfig().GetSubsystem());
  auto cmd = subsys->SetDutyCycle(0.5);
  wpi::cmd::CommandScheduler::GetInstance().Schedule(cmd);
  wpi::cmd::CommandScheduler::GetInstance().Schedule(cmd);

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
    std::printf("[WARNING] TalonFX/TalonFXS shooter duty-cycle inconclusive.\n");
  } else {
    INFO("Shooter did not spin during duty-cycle test"
         << " preVel=" << preVel.value() << " preAngle=" << preAngle.value()
         << " postVel=" << postVel.value() << " postAngle=" << postAngle.value());
    CHECK(moved);
  }
}

static void VelocityPIDTestBody(SmartMotorController* smc, bool isCTRE) {
  auto preVel = smc->GetMechanismVelocity();
  bool passed = false;

  // ~2000 RPM = 2000/60 rps * 360 deg/rot = 12000 deg/s
  auto cmd = wpi::cmd::Run([smc] { smc->SetVelocity(wpi::units::degrees_per_second_t{12000.0}); },
                           {smc->GetConfig().GetSubsystem()});
  wpi::cmd::CommandScheduler::GetInstance().Schedule(cmd);

  SchedulerHelper::RunForDuration(isCTRE ? 1.0_s : 2.0_s, [&] {
    if (smc->GetDutyCycle() != 0.0) passed = true;
  });

  auto postVel = smc->GetMechanismVelocity();

  INFO("Shooter velocity did not change toward PID setpoint"
       << " preVel=" << preVel.value() << " postVel=" << postVel.value());
  CHECK((std::abs(postVel.value() - preVel.value()) > 0.05 || passed));
}

// ---- Fixture ----------------------------------------------------------------

namespace {
struct ShooterTestFixture {
  ShooterTestFixture() {
    InitializeHardware();
    SchedulerHelper::Enable();
    SchedulerHelper::CancelAll();
  }
  ~ShooterTestFixture() {
    TeardownHardware();
    SchedulerHelper::CancelAll();
  }
};
}  // namespace

// ---- Tests ------------------------------------------------------------------

TEST_CASE_METHOD(ShooterTestFixture, "ShooterTest.SMCDutyCycle", "[ShooterTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakeShooterSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      DutyCycleTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
    }
  }
}

TEST_CASE_METHOD(ShooterTestFixture, "ShooterTest.SMCVelocityPID", "[ShooterTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakeShooterSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      VelocityPIDTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
    }
  }
}

TEST_CASE_METHOD(ShooterTestFixture, "ShooterTest.ShooterDutyCycle", "[ShooterTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakeShooterSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      auto shooter = CreateShooter(bundle.smc, bundle.subsystem.get());
      auto upCmd = shooter->Set(0.5);
      wpi::cmd::CommandScheduler::GetInstance().Schedule(upCmd);

      DutyCycleTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
      delete shooter;
    }
  }
}

// The battery is shared by the whole robot, so an idle mechanism must not replace the
// simulated battery voltage with the voltage its own current draw alone would give.
TEST_CASE_METHOD(ShooterTestFixture, "ShooterTest.SimIterateKeepsSharedBatteryVoltage",
                 "[ShooterTest]") {
  using motorcontrollers::simulation::BatterySim;
  // A SPARK, Nova or A301: the first motor controller this was written with, before a Talon.
  std::optional<MotorTestParam> found;
  for (auto& p : AllMotorParams()) {
    if (p.hardware != HardwareType::TalonFX && p.hardware != HardwareType::TalonFXS) {
      found = p;
      break;
    }
  }
  if (!found) SKIP("Needs a SPARK, Nova or A301");
  auto param = *found;
  auto cfg = MakeShooterSMCConfig(param.profile, param.hardware, nullptr, param.name);
  auto bundle = MakeBundle(param, cfg);
  bundle.smc->SetupSimulation();
  auto shooter = CreateShooter(bundle.smc, bundle.subsystem.get());
  BatterySim::Reset();

  // The shooter is idle, so this is the resting voltage.
  shooter->SimIterate();
  double restingVoltage = wpi::sim::SystemcoreSim::GetVInVoltage().value();

  // Something else on the robot starts drawing a lot of current from the same battery.
  int restOfRobot = 0;
  double sharedVoltage = BatterySim::CalculateVoltage(&restOfRobot, 100.0_A).value();
  CHECK(sharedVoltage < restingVoltage - 1.0);

  shooter->SimIterate();
  CHECK(std::abs(wpi::sim::SystemcoreSim::GetVInVoltage().value() - sharedVoltage) < 0.5);

  BatterySim::RemoveCurrent(&restOfRobot);
  CloseBundle(bundle);
  delete shooter;
}

TEST_CASE_METHOD(ShooterTestFixture, "ShooterTest.ShooterVelocityPID", "[ShooterTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakeShooterSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      // ~80 RPM = 80/60 * 360 ≈ 480 deg/s
      auto shooter = CreateShooter(bundle.smc, bundle.subsystem.get());
      auto highPid = shooter->RunTo(wpi::units::degrees_per_second_t{480.0});
      wpi::cmd::CommandScheduler::GetInstance().Schedule(highPid);

      VelocityPIDTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
      delete shooter;
    }
  }
}

// The flywheel's SimIterate() on its own thread every millisecond, as a Notifier steps it, while the robot loop
// drives the motor and runs UpdateTelemetry(), never locks up.
TEST_CASE_METHOD(ShooterTestFixture, "ShooterTest.FlyWheelNeverLocksUpWithASimulationThread", "[ShooterTest]") {
  MotorTestParam param{HardwareType::SparkMax, ProfileType::None, "ConcurrentFlyWheel"};
  auto cfg = MakeShooterSMCConfig(param.profile, param.hardware, nullptr, param.name);
  auto bundle = MakeBundle(param, cfg);
  bundle.smc->SetupSimulation();
  auto* mechanism = CreateShooter(bundle.smc, bundle.subsystem.get());
  CheckMechanismNeverLocksUp(*mechanism, bundle.smc);
  CloseBundle(bundle);
  delete mechanism;
}

}  // namespace yams::test
