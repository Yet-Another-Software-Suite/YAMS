// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

// Factory helpers used by all mechanism tests to create SmartMotorController
// instances for each (HardwareType × ProfileType) combination.

// Needs REVLib: uncomment with its 2027.1 beta vendordep.
// #include <first/A301.h>
// #include <rev/SparkFlex.h>
// #include <rev/SparkMax.h>
// End of what needs REVLib.
// Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
// #include <thrifty/nova/Nova.h>
// End of what needs ThriftyLib.

#include <atomic>
#include <stdexcept>
#include <wpi/hardware/bus/CANPort.hpp>
#include <wpi/math/system/DCMotor.hpp>
// Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
// #include <ctre/phoenix6/TalonFX.hpp>
// #include <ctre/phoenix6/TalonFXS.hpp>
// End of what needs Phoenix 6.
#include <memory>
#include <string>
#include <vector>

#include "TestSubsystem.h"
#include "yams/gearing/GearBox.hpp"
#include "yams/gearing/MechanismGearing.hpp"
#include "yams/motorcontrollers/SmartMotorControllerCommandRegistry.hpp"
#include "yams/motorcontrollers/SmartMotorControllerConfig.hpp"
#include "yams/motorcontrollers/YMotors.hpp"
// Needs REVLib: uncomment with its 2027.1 beta vendordep.
// #include "yams/motorcontrollers/local/A301Wrapper.hpp"
// #include "yams/motorcontrollers/local/SparkWrapper.hpp"
// End of what needs REVLib.
// Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
// #include "yams/motorcontrollers/local/NovaWrapper.hpp"
// End of what needs ThriftyLib.
// Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
// #include "yams/motorcontrollers/remote/TalonFXSWrapper.hpp"
// #include "yams/motorcontrollers/remote/TalonFXWrapper.hpp"
// End of what needs Phoenix 6.

namespace yams::test {

using namespace motorcontrollers;

// CAN IDs kReservedCanIdStart-62 are reserved for hardware that lives for the whole test binary
// (see NextReservedCanId()); per-test hardware must never reuse them, or two devices would share
// the same Phoenix/REV simulation state.
inline constexpr int kReservedCanIdStart = 55;

// CAN IDs kTalonTestCanIdStart-(kReservedCanIdStart - 1) are used by the Phoenix devices shared by
// the TalonFX/TalonFXS wrapper tests (see TalonTestHardware.h). Phoenix's simulation identifies
// devices by type and ID only, so per-test hardware must not reuse them either.
inline constexpr int kTalonTestCanIdStart = 52;

// Unique CAN IDs across per-test instances, incremented atomically.
// Wraps within 1-(kTalonTestCanIdStart - 1).
inline std::atomic<int> gCanIdCounter{0};

inline int NextCanId() { return (gCanIdCounter.fetch_add(1) % (kTalonTestCanIdStart - 1)) + 1; }

// CAN IDs of A301s, on a bus of their own. They have their own counter so adding A301s does not
// move the other devices onto IDs whose simulated state an earlier device left behind.
inline std::atomic<int> gA301CanIdCounter{0};

inline int NextA301CanId() { return (gA301CanIdCounter.fetch_add(1) % 62) + 1; }

// CAN IDs for hardware kept alive for the whole test binary (e.g. shared swerve hardware).
// Never wraps; running out of reserved IDs is a test setup bug.
inline std::atomic<int> gReservedCanIdCounter{kReservedCanIdStart};

inline int NextReservedCanId() {
  int id = gReservedCanIdCounter.fetch_add(1);
  if (id > 62) throw std::runtime_error("Out of reserved test CAN IDs");
  return id;
}

enum class HardwareType { SparkMax, SparkFlex, TalonFXS, TalonFX, Nova, A301 };
enum class ProfileType { None, Trapezoid, Exponential };

struct MotorTestParam {
  HardwareType hardware;
  ProfileType profile;
  std::string name;
};

// Concrete hardware objects that must outlive the wrapper.
struct HardwareBundle {
  HardwareType hardware{};
  // Only one of these is non-null per bundle.
  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // std::unique_ptr<rev::spark::SparkMax> sparkMax;
  // std::unique_ptr<rev::spark::SparkFlex> sparkFlex;
  // std::unique_ptr<first::a301::A301> a301;
  // End of what needs REVLib.
  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // std::unique_ptr<ctre::phoenix6::hardware::TalonFXS> talonFXS;
  // std::unique_ptr<ctre::phoenix6::hardware::TalonFX> talonFX;
  // End of what needs Phoenix 6.
  // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
  // std::unique_ptr<thrifty::Nova> nova;
  // End of what needs ThriftyLib.

  // Config must outlive the wrapper; stored here so its address stays stable.
  SmartMotorControllerConfig cfg;
  std::unique_ptr<TestSubsystem> subsystem;
  SmartMotorController* smc{nullptr};
};

// Build a base SMC config – callers supply the mechanism-specific parts
// (gearing, circumference, feedforward).
inline SmartMotorControllerConfig MakeBaseConfig(ProfileType profile, double kP,
                                                 const gearing::MechanismGearing& gearing,
                                                 TestSubsystem* subsys,
                                                 const std::string& telemetryName) {
  SmartMotorControllerConfig cfg;
  cfg.WithFeedback(kP, 0.0, 0.0)
      .WithMotorGearing(gearing)
      .WithZeroPower(SmartMotorControllerConfig::MotorMode::BRAKE)
      .WithMotorInverted(false)
      .WithClosedLoopMode()
      .WithSubsystem(subsys)
      .WithTelemetry(telemetryName);
  return cfg;
}

// The A301's 64:1 gearbox, for arms and general use. Its gearboxes are 135:1, 64:1, 36:1, 27:1,
// 13.5:1 and 3:1.
inline constexpr double kA301Gearbox = 64.0;

// Give a mechanism's config what its hardware takes: a stator current limit, which an A301 does
// not have, or for an A301 an A301 gearbox, since its motor is too small to move the tests'
// mechanisms through the gearing the other motors get. Call it before setting an exponential
// profile, which is worked out from the gearing.
inline void ForHardware(SmartMotorControllerConfig& cfg, HardwareType hardware,
                        wpi::units::ampere_t currentLimit, double a301Gearbox = kA301Gearbox) {
  if (hardware == HardwareType::A301) {
    cfg.WithMotorGearing(
        gearing::MechanismGearing{gearing::GearBox::FromReductionStages({a301Gearbox})});
  } else {
    cfg.WithStatorCurrentLimit(currentLimit);
  }
}

// Return the canonical DCMotor model for a given hardware type.
inline wpi::math::DCMotor MotorForHardware(HardwareType hw) {
  switch (hw) {
    case HardwareType::SparkMax:
      return wpi::math::DCMotor::Neo(1);
    case HardwareType::SparkFlex:
      return wpi::math::DCMotor::NeoVortex(1);
    case HardwareType::TalonFXS:
      return wpi::math::DCMotor::Neo(2);
    case HardwareType::TalonFX:
      return wpi::math::DCMotor::KrakenX60(1);
    case HardwareType::Nova:
      return wpi::math::DCMotor::Neo(1);
    case HardwareType::A301:
      return YMotors::A301();
  }
  return wpi::math::DCMotor::Neo(1);
}

// Create a bundle (hardware + subsystem + wrapper) for a given parameter set.
inline HardwareBundle MakeBundle(const MotorTestParam& param, SmartMotorControllerConfig cfg) {
  HardwareBundle bundle;
  bundle.subsystem = std::make_unique<TestSubsystem>();
  cfg.WithSubsystem(bundle.subsystem.get());
  cfg.WithSimMotor(MotorForHardware(param.hardware));

  // Move the fully-configured cfg into the bundle so its address is stable for
  // the lifetime of the bundle (the wrapper stores a SmartMotorControllerConfig*).
  bundle.cfg = std::move(cfg);

  bundle.hardware = param.hardware;
  [[maybe_unused]] int canId = param.hardware == HardwareType::A301 ? NextA301CanId() : NextCanId();

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // if (param.hardware == HardwareType::SparkMax) {
    // bundle.sparkMax = std::make_unique<rev::spark::SparkMax>(
        // wpi::CANPort::CAN_S0, canId, rev::spark::SparkLowLevel::MotorType::kBrushless);
    // bundle.smc = new local::SparkWrapper(bundle.sparkMax.get(), MotorForHardware(param.hardware),
                                         // &bundle.cfg);
  // }
  // if (param.hardware == HardwareType::SparkFlex) {
    // bundle.sparkFlex = std::make_unique<rev::spark::SparkFlex>(
        // wpi::CANPort::CAN_S0, canId, rev::spark::SparkLowLevel::MotorType::kBrushless);
    // bundle.smc = new local::SparkWrapper(bundle.sparkFlex.get(), MotorForHardware(param.hardware),
                                         // &bundle.cfg);
  // }
  // if (param.hardware == HardwareType::A301) {
    // // A301s are on a bus of their own.
    // bundle.a301 = std::make_unique<first::a301::A301>(wpi::CANPort::CAN_S2, canId);
    // bundle.smc = new local::A301Wrapper(bundle.a301.get(), &bundle.cfg);
  // }
  // End of what needs REVLib.
  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // if (param.hardware == HardwareType::TalonFXS) {
    // bundle.talonFXS = std::make_unique<ctre::phoenix6::hardware::TalonFXS>(
        // canId, ctre::phoenix6::CANBus{});
    // bundle.smc =
        // new remote::TalonFXSWrapper(bundle.talonFXS.get(), MotorForHardware(param.hardware),
                                    // remote::TalonFXSWrapper::MotorArrangement::NEO, &bundle.cfg);
  // }
  // if (param.hardware == HardwareType::TalonFX) {
    // bundle.talonFX = std::make_unique<ctre::phoenix6::hardware::TalonFX>(
        // canId, ctre::phoenix6::CANBus{});
    // bundle.smc = new remote::TalonFXWrapper(bundle.talonFX.get(),
                                            // MotorForHardware(param.hardware), &bundle.cfg);
  // }
  // End of what needs Phoenix 6.
  // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
  // if (param.hardware == HardwareType::Nova) {
    // // Thrifty devices take a bus and a CAN ID; only Novas use the Thrifty simulation on bus 0.
    // bundle.nova = std::make_unique<thrifty::Nova>(0, canId, thrifty::Motor::NEO);
    // bundle.smc = new local::NovaWrapper(bundle.nova.get(), MotorForHardware(param.hardware),
                                        // &bundle.cfg);
  // }
  // End of what needs ThriftyLib.
  if (!bundle.smc) throw std::runtime_error("No vendordep for " + param.name);

  bundle.subsystem->SetSMC(bundle.smc);
  return bundle;
}

// True if the bundle wraps a CTRE TalonFX or TalonFXS.
inline bool IsCTRE(const HardwareBundle& b) {
  return b.hardware == HardwareType::TalonFXS || b.hardware == HardwareType::TalonFX;
}


// Standard teardown: unregister subsystem, close SMC, delete wrapper.
inline void CloseBundle(HardwareBundle& b) {
  motorcontrollers::SmartMotorControllerCommandRegistry::RemoveCommands(b.subsystem.get());
  wpi::cmd::CommandScheduler::GetInstance().UnregisterSubsystem(b.subsystem.get());
  b.subsystem->Close();
  delete b.smc;
  b.smc = nullptr;
}

// All (hardware × profile) combinations used by each mechanism test suite.
inline std::vector<MotorTestParam> AllMotorParams() {
  std::vector<MotorTestParam> params;
  const std::vector<HardwareType> hardware{
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // HardwareType::SparkMax, HardwareType::SparkFlex,
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // HardwareType::TalonFXS, HardwareType::TalonFX,
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // HardwareType::Nova,
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // HardwareType::A301,
      // End of what needs REVLib.
  };
  for (auto hw : hardware) {
    for (auto prof : {ProfileType::None, ProfileType::Trapezoid, ProfileType::Exponential}) {
      // A Nova applies the mechanisms' feedforward only with a motion profile, so it has no case
      // without one; its trapezoidal profile case runs its closed loop on the Nova.
      if (hw == HardwareType::Nova && prof == ProfileType::None) continue;
      std::string hwName;
      switch (hw) {
        case HardwareType::SparkMax:
          hwName = "SparkMax";
          break;
        case HardwareType::SparkFlex:
          hwName = "SparkFlex";
          break;
        case HardwareType::TalonFXS:
          hwName = "TalonFXS";
          break;
        case HardwareType::TalonFX:
          hwName = "TalonFX";
          break;
        case HardwareType::Nova:
          hwName = "Nova";
          break;
        case HardwareType::A301:
          hwName = "A301";
          break;
      }
      std::string profName;
      switch (prof) {
        case ProfileType::None:
          profName = "NoPro";
          break;
        case ProfileType::Trapezoid:
          profName = "Trap";
          break;
        case ProfileType::Exponential:
          profName = "Expo";
          break;
      }
      params.push_back({hw, prof, hwName + "_" + profName});
    }
  }
  return params;
}

}  // namespace yams::test
