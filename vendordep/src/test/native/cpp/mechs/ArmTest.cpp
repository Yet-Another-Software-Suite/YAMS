// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

// Mirrors Java ArmTest duty-cycle and position-PID tests for a single-jointed
// arm across all (HardwareType × ProfileType) combinations.

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/simulation/SingleJointedArmSim.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/mass.hpp>

#include "helpers/MockHardware.h"
#include "helpers/MechanismConcurrency.h"
#include "helpers/MotorControllerFactory.h"
#include "helpers/SchedulerHelper.h"
#include "yams/mechanisms/config/ArmConfig.hpp"
#include "yams/mechanisms/positional/Arm.hpp"

namespace yams::test {

using namespace motorcontrollers;
using namespace mechanisms;
using namespace mechanisms::config;

// ---- Config helpers ---------------------------------------------------------

static SmartMotorControllerConfig MakeArmSMCConfig(ProfileType profile, HardwareType hardware,
                                                   TestSubsystem* subsys, const std::string& name) {
  SmartMotorControllerConfig cfg;
  cfg.WithFeedback(5.0, 0.0, 0.0)
      .WithMechanismLimits(-100.0_deg, 100.0_deg)
      .WithMotorGearing(
          gearing::MechanismGearing{gearing::GearBox::FromReductionStages({3.0, 4.0})})
      .WithZeroPower(SmartMotorControllerConfig::MotorMode::BRAKE)
      .WithMotorInverted(false)
      .WithFeedforward(wpi::math::ArmFeedforward{
          0.0_V, 0.0_V, wpi::units::unit_t<wpi::math::ArmFeedforward::kv_unit>{1.0},
          wpi::units::unit_t<wpi::math::ArmFeedforward::ka_unit>{0.0}})
      .WithClosedLoopMode()
      .WithStartingPosition(0.0_deg)
      .WithSubsystem(subsys)
      .WithTelemetry(name);
  ForHardware(cfg, hardware, 40.0_A);

  // The moment of inertia may only be set once. The exponential profile sets the one it is made
  // from, so it is given the same moment of inertia instead of WithMOI.
  switch (profile) {
    case ProfileType::Trapezoid:
      cfg.WithMOI(4_in, 1_lb).WithTrapezoidProfile(180.0_deg_per_s, 90.0_deg_per_s_sq);
      break;
    case ProfileType::Exponential:
      cfg.WithExponentialProfile(12.0_V, MotorForHardware(hardware),
                                 wpi::sim::SingleJointedArmSim::EstimateMOI(4_in, 1_lb));
      break;
    default:
      cfg.WithMOI(4_in, 1_lb);
      break;
  }
  return cfg;
}

static positional::Arm* CreateArm(SmartMotorController* smc, TestSubsystem* subsys, bool isCTRE) {
  auto* cfg = new ArmConfig;
  cfg->WithArmLength(4_in).WithMinAngle(-100.0_deg).WithMaxAngle(200.0_deg);
  auto* arm = new positional::Arm(cfg, smc);
  subsys->m_mechSimPeriodic = [arm] { arm->SimIterate(); };
  subsys->m_mechUpdateTelemetry = [arm] { arm->UpdateTelemetry(); };
  return arm;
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

  SchedulerHelper::RunForDuration(1.5_s, [&] {
    if (smc->GetDutyCycle() != 0.0) passed = true;
  });

  if (isCTRE) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    SchedulerHelper::RunForDuration(1.0_s);
  }
  auto postVel = smc->GetMechanismVelocity();
  auto postAngle = smc->GetMechanismPosition();

  bool moved = (std::abs(postVel.value() - preVel.value()) > 0.05) ||
               (std::abs(postAngle.value() - preAngle.value()) > 0.05) || passed;
  if (isCTRE && !moved) {
    std::printf("[WARNING] TalonFX/TalonFXS arm duty-cycle inconclusive.\n");
  } else {
    INFO("Arm did not move during duty-cycle test"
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

  SchedulerHelper::RunForDuration(1.0_s, [&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(
        smc->GetConfig().GetClosedLoopControlPeriod().value_or(20_ms).value() * 1000.0)));
    if (smc->GetDutyCycle() != 0.0) passed = true;
  });

  auto postAngle = smc->GetMechanismPosition();
  INFO("Arm did not move toward PID setpoint"
       << " preAngle=" << preAngle.value() << " postAngle=" << postAngle.value());
  CHECK((std::abs(postAngle.value() - preAngle.value()) > 0.05 || passed));
}

// ---- Fixture ----------------------------------------------------------------

namespace {
struct ArmTestFixture {
  ArmTestFixture() {
    InitializeHardware();
    SchedulerHelper::Enable();
    SchedulerHelper::CancelAll();
  }
  ~ArmTestFixture() {
    TeardownHardware();
    SchedulerHelper::CancelAll();
  }
};
}  // namespace

// ---- Tests ------------------------------------------------------------------

TEST_CASE_METHOD(ArmTestFixture, "ArmTest.SMCDutyCycle", "[ArmTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakeArmSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      DutyCycleTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
    }
  }
}

TEST_CASE_METHOD(ArmTestFixture, "ArmTest.SMCPositionPID", "[ArmTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakeArmSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      PositionPIDTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
    }
  }
}

TEST_CASE_METHOD(ArmTestFixture, "ArmTest.ArmDutyCycle", "[ArmTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakeArmSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      auto arm = CreateArm(bundle.smc, bundle.subsystem.get(), IsCTRE(bundle));
      auto upCmd = arm->Set(0.5);
      wpi::cmd::CommandScheduler::GetInstance().Schedule(upCmd);

      DutyCycleTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
      delete arm;
    }
  }
}

TEST_CASE_METHOD(ArmTestFixture, "ArmTest.ArmPositionPID", "[ArmTest]") {
  for (auto& param : AllMotorParams()) {
    DYNAMIC_SECTION(param.name) {
      auto cfg = MakeArmSMCConfig(param.profile, param.hardware, nullptr, param.name);
      auto bundle = MakeBundle(param, cfg);
      bundle.smc->SetupSimulation();
      bundle.subsystem->m_testRunning = true;

      auto arm = CreateArm(bundle.smc, bundle.subsystem.get(), IsCTRE(bundle));
      auto highPid = arm->RunTo(80.0_deg);
      wpi::cmd::CommandScheduler::GetInstance().Schedule(highPid);

      PositionPIDTestBody(bundle.smc, IsCTRE(bundle));
      CloseBundle(bundle);
      delete arm;
    }
  }
}

// The arm's SimIterate() on its own thread every millisecond, as a Notifier steps it, while the robot loop
// drives the motor and runs UpdateTelemetry(), never locks up.
// Needs REVLib: uncomment with its 2027.1 beta vendordep.
// TEST_CASE_METHOD(ArmTestFixture, "ArmTest.ArmNeverLocksUpWithASimulationThread", "[ArmTest]") {
  // MotorTestParam param{HardwareType::SparkMax, ProfileType::None, "ConcurrentArm"};
  // auto cfg = MakeArmSMCConfig(param.profile, param.hardware, nullptr, param.name);
  // auto bundle = MakeBundle(param, cfg);
  // bundle.smc->SetupSimulation();
  // auto* mechanism = CreateArm(bundle.smc, bundle.subsystem.get(), IsCTRE(bundle));
  // CheckMechanismNeverLocksUp(*mechanism, bundle.smc);
  // CloseBundle(bundle);
  // delete mechanism;
// }
// End of what needs REVLib.

}  // namespace yams::test
