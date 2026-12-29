// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "yams/motorcontrollers/SmartMotorController.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>
#include <wpi/framework/RobotBase.hpp>
#include <wpi/commands2/Commands.hpp>
#include <wpi/driverstation/DriverStation.hpp>
#include <wpi/driverstation/RobotState.hpp>
#include <wpi/math/filter/Debouncer.hpp>
#include <wpi/math/util/MathUtil.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/system/Errors.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/time.hpp>

#include "yams/Rivet.hpp"
#include "yams/exceptions.hpp"
#include "yams/motorcontrollers/SmartMotorControllerCommandRegistry.hpp"
#include "yams/motorcontrollers/simulation/BatterySim.hpp"
#include "yams/motorcontrollers/simulation/FollowerSimSupplier.hpp"

namespace yams::motorcontrollers {

SmartMotorController::SmartMotorController() { yams::Rivet::Show(); }

SmartMotorController::~SmartMotorController() { Close(); }

// ---- Closed-loop controller thread ----------------------------------------

void SmartMotorController::ResetProfileStates() {
  using TrapTurns = wpi::math::TrapezoidProfile<wpi::units::turns>;
  using TrapMeters = wpi::math::TrapezoidProfile<wpi::units::meters>;
  using ExpoTurns = wpi::math::ExponentialProfile<wpi::units::turns, wpi::units::volts>;
  using ExpoMeters = wpi::math::ExponentialProfile<wpi::units::meters, wpi::units::volts>;
  m_trapState.reset();
  m_expoState.reset();
  m_linearTrapState.reset();
  m_linearExpoState.reset();
  // A velocity profile starts from the measured velocity in the closed-loop iteration.
  if (m_config->GetVelocityTrapezoidalProfileInUse()) return;
  if (m_config->GetLinearClosedLoopControllerUse()) {
    auto pos = GetMeasurementPosition();
    auto vel = GetMeasurementVelocity();
    if (m_config->GetLinearTrapezoidProfile()) m_linearTrapState = TrapMeters::State{pos, vel};
    if (m_config->GetLinearExponentialProfile()) m_linearExpoState = ExpoMeters::State{pos, vel};
  } else {
    auto pos = GetMechanismPosition();
    auto vel = GetMechanismVelocity();
    if (m_config->GetTrapezoidProfile()) m_trapState = TrapTurns::State{pos, vel};
    if (m_config->GetExponentialProfile()) m_expoState = ExpoTurns::State{pos, vel};
  }
}

void SmartMotorController::SetupClosedLoopController() {
  if (!m_closedLoopControllerThread) {
    m_closedLoopControllerThread =
        std::make_unique<wpi::Notifier>([this] { IterateClosedLoopController(); });
    if (auto name = m_config->GetTelemetryName(); name)
      m_closedLoopControllerThread->SetName(*name + " Closed Loop Controller");
  }
  if (m_config->GetMotorControllerMode() == ControlMode::CLOSED_LOOP) {
    if (m_systemCoreClosedLoopAlert) m_systemCoreClosedLoopAlert->Set(true);
    StartClosedLoopController();
  } else if (m_config->GetClosedLoopControlPeriod()) {
    throw std::invalid_argument(
        "[Error] Closed loop control period is only supported in closed loop mode.");
  }
}

void SmartMotorController::TeardownClosedLoopController() {
  if (!m_closedLoopControllerThread) return;
  StopClosedLoopController();
  m_closedLoopControllerThread.reset();
  if (m_systemCoreClosedLoopAlert) m_systemCoreClosedLoopAlert->Set(false);
}

void SmartMotorController::StopClosedLoopController() {
  if (m_closedLoopControllerThread) {
    m_closedLoopControllerThread->Stop();
    m_closedLoopControllerRunning = false;
  }
  // Stop the loosely coupled followers too: they are not sent the duty cycle or voltage the leader
  // is driven at instead, and a follower's closed loop running on the SystemCore would otherwise keep
  // driving it to the last setpoint, and set its output again after it is stopped.
  for (auto* f : m_looseFollowers) {
    f->StopClosedLoopController();
    f->SetDutyCycle(0.0);
  }
}

std::optional<wpi::units::second_t> SmartMotorController::GetVelocityMeasurementDelay() const {
  if (wpi::RobotBase::IsSimulation()) return m_config->GetSimulationPeriod();
  return std::nullopt;
}

wpi::units::second_t SmartMotorController::GetClosedLoopControllerPeriod() const {
  if (m_closedLoopControllerThread) {
    return m_config->GetClosedLoopControlPeriod().value_or(20_ms);
  }
  return 1_ms;
}

bool SmartMotorController::IsClosedLoopControllerStopped() const {
  return m_closedLoopControllerThread && !m_closedLoopControllerRunning;
}

math::LQRController* SmartMotorController::GetLQRController() { return m_lqr ? &*m_lqr : nullptr; }

math::ADRCController* SmartMotorController::GetADRCController() { return m_adrc ? &*m_adrc : nullptr; }

bool SmartMotorController::UsesSystemCoreController() const { return m_lqr.has_value() || m_adrc.has_value(); }

void SmartMotorController::ApplyADRCConfig(const SmartMotorControllerConfig& config) {
  const auto adrcConfig = config.GetADRCController(m_slot);
  if (!adrcConfig) {
    m_adrc.reset();
    return;
  }
  const wpi::units::second_t period = config.GetClosedLoopControlPeriod().value_or(20_ms);
  m_adrc.emplace(math::ADRCConfig::BuildController(adrcConfig, GetDCMotor(), config, period));
}

void SmartMotorController::StartClosedLoopController() {
  if (m_closedLoopControllerThread &&
      m_config->GetMotorControllerMode() == ControlMode::CLOSED_LOOP && !m_closedLoopControllerRunning) {
    ResetClosedLoopControllerState();
    m_closedLoopControllerThread->Stop();
    wpi::units::second_t period = m_config->GetClosedLoopControlPeriod().value_or(20_ms);
    m_closedLoopControllerThread->StartPeriodic(period);
    m_closedLoopControllerRunning = true;
  }
  for (auto* f : m_looseFollowers) f->StartClosedLoopController();
}

void SmartMotorController::ResetClosedLoopControllerState() {
  if (m_pid) m_pid->Reset();
  // The closed loop ramp starts from the voltage the motor controller applies now.
  m_lastClosedLoopVoltage.reset();
  // The motion profile starts from this position, so continuous wrapping keeps the angles the
  // loop measures next to it, rather than a whole wrapping range away from it.
  m_lastClosedLoopMechanismPosition = GetMechanismPosition();
  ResetProfileStates();
  if (m_lqr) {
    if (m_config->GetLinearClosedLoopControllerUse()) {
      m_lqr->Reset(GetMeasurementPosition(), GetMeasurementVelocity());
    } else {
      m_lqr->Reset(wpi::units::radian_t{GetMechanismPosition()},
                   wpi::units::radians_per_second_t{GetMechanismVelocity()});
    }
  }
  if (m_adrc) {
    // The ADRC's observer starts from what the loop steps it with: the velocity while only a velocity setpoint is
    // set, the position otherwise.
    const bool velocityLoop = !m_setpointPosition && m_setpointVelocity;
    if (m_config->GetLinearClosedLoopControllerUse()) {
      m_adrc->Reset(velocityLoop ? GetMeasurementVelocity().value() : GetMeasurementPosition().value());
    } else {
      m_adrc->Reset(velocityLoop ? wpi::units::turns_per_second_t{GetMechanismVelocity()}.value()
                                 : wpi::units::turn_t{GetMechanismPosition()}.value());
    }
  }
}

void SmartMotorController::IterateClosedLoopController() {
  // Synchronize before the running check, like the Java implementation.
  SynchronizeRelativeEncoder();
  if (!m_closedLoopControllerRunning) return;

  if (!wpi::RobotState::IsEnabled()) {
    // A disabled robot's motors get no power, so the mechanism can move, such as an arm falling.
    // Follow it, so the loop starts from where it is once the robot is enabled, rather than from
    // where it was.
    ResetClosedLoopControllerState();
    return;
  }

  const SmartMotorControllerConfig& cfg = *m_config;
  const bool linear = cfg.GetLinearClosedLoopControllerUse();
  const bool velocityProfileConfigured = cfg.GetVelocityTrapezoidalProfileInUse();
  const wpi::units::second_t loopTime = cfg.GetClosedLoopControlPeriod().value_or(20_ms);
  const auto mechLower = cfg.GetMechanismLowerLimit();
  const auto mechUpper = cfg.GetMechanismUpperLimit();
  const auto armFF = cfg.GetArmFeedforward(m_slot);
  const auto elevFF = cfg.GetElevatorFeedforward(m_slot);
  const auto simpleFF = cfg.GetSimpleFeedforward(m_slot);
  const auto tempCutoff = cfg.GetTemperatureCutoff();
  const auto maxV = cfg.GetClosedLoopControllerMaximumVoltage();

  // Profiles in the units of the closed-loop controller (rotations, or meters when linear).
  auto trapProfile = cfg.GetTrapezoidProfile();
  auto expoProfile = cfg.GetExponentialProfile();
  auto linTrapProfile = cfg.GetLinearTrapezoidProfile();
  auto linExpoProfile = cfg.GetLinearExponentialProfile();
  const bool hasExpo = linear ? linExpoProfile.has_value() : expoProfile.has_value();
  const bool hasTrap = linear ? linTrapProfile.has_value() : trapProfile.has_value();

  // With continuous wrapping an absolute encoder's angle jumps by a whole wrapping range at the
  // wrapping point; use the equivalent angle nearest the last one so the profile state and the
  // LQR estimate, which carry over from the last loop, do not see the jump.
  const bool wrapping = cfg.IsWrappingContinuous();
  const wpi::units::turn_t mechanismPosition =
      wrapping && m_lastClosedLoopMechanismPosition
          ? cfg.GetContinuousWrappingSetpoint(GetMechanismPosition(),
                                              *m_lastClosedLoopMechanismPosition)
          : wpi::units::turn_t{GetMechanismPosition()};
  m_lastClosedLoopMechanismPosition = mechanismPosition;

  // Read the setpoint once, and use only these below: SetPosition() and SetVelocity() change it from
  // another thread, and a first setpoint that arrived part way through was read from an empty optional.
  const auto setpointVelocity = m_setpointVelocity;
  const auto setpointFeedforwardForce = m_setpointFeedforwardForce;
  auto setpointPosition = m_setpointPosition;

  // Clamp setpoint to limits
  if (setpointPosition.has_value()) {
    if (mechLower && *setpointPosition < *mechLower) {
      WPILIB_ReportWarning(
          "[WARNING] Setpoint is lower than Mechanism {} lower limit, changing setpoint to lower "
          "limit.",
          GetName());
      setpointPosition = mechLower;
      m_setpointPosition = setpointPosition;
    }
    if (mechUpper && *setpointPosition > *mechUpper) {
      WPILIB_ReportWarning(
          "[WARNING] Setpoint is higher than Mechanism {} upper limit, changing setpoint to upper "
          "limit.",
          GetName());
      setpointPosition = mechUpper;
      m_setpointPosition = setpointPosition;
    }
  }

  // With continuous wrapping, go to the equivalent setpoint nearest the current position so the
  // profile and controller take the short way around.
  std::optional<wpi::units::turn_t> wrappedSetpoint;
  if (setpointPosition) {
    wrappedSetpoint = wrapping
                          ? cfg.GetContinuousWrappingSetpoint(*setpointPosition, mechanismPosition)
                          : *setpointPosition;
  }

  // Current and next profile states, as {position, velocity} in controller units.  For a
  // velocity profile the "position" is the velocity setpoint.
  struct ProfileState {
    double position{0.0};
    double velocity{0.0};
  };
  ProfileState nextTrap{};
  ProfileState nextExpo{};
  // The profile's state at the start of this loop, which the next state is profiled from.
  std::optional<ProfileState> profileNow;
  bool velocityTrapezoidalProfile = false;

  auto calculateTrap = [&](ProfileState current, double goal) {
    if (linear) {
      using P = wpi::math::TrapezoidProfile<wpi::units::meters>;
      auto st = m_linearTrapState.value_or(P::State{wpi::units::meter_t{current.position},
                                                     wpi::units::meters_per_second_t{current.velocity}});
      profileNow = ProfileState{st.position.value(), st.velocity.value()};
      auto n = P::Generate(*linTrapProfile, st, P::State{wpi::units::meter_t{goal}, {}}).SampleAt(loopTime);
      return ProfileState{n.position.value(), n.velocity.value()};
    }
    using P = wpi::math::TrapezoidProfile<wpi::units::turns>;
    auto st = m_trapState.value_or(P::State{wpi::units::turn_t{current.position},
                                            wpi::units::turns_per_second_t{current.velocity}});
    profileNow = ProfileState{st.position.value(), st.velocity.value()};
    auto n = P::Generate(*trapProfile, st, P::State{wpi::units::turn_t{goal}, {}}).SampleAt(loopTime);
    return ProfileState{n.position.value(), n.velocity.value()};
  };

  if (setpointPosition) {
    double setpoint = wrappedSetpoint->value();
    double position = mechanismPosition.value();
    double velocity = wpi::units::turns_per_second_t{GetMechanismVelocity()}.value();
    if (linear) {
      position = GetMeasurementPosition().value();
      velocity = GetMeasurementVelocity().value();
      setpoint = cfg.ConvertFromMechanism(*setpointPosition).value();
    }
    if (hasExpo) {
      if (linear) {
        using P = wpi::math::ExponentialProfile<wpi::units::meters, wpi::units::volts>;
        auto st = m_linearExpoState.value_or(
            P::State{wpi::units::meter_t{position}, wpi::units::meters_per_second_t{velocity}});
        profileNow = ProfileState{st.position.value(), st.velocity.value()};
        auto n = P::Generate(*linExpoProfile, st, P::State{wpi::units::meter_t{setpoint}, {}}).SampleAt(loopTime);
        nextExpo = {n.position.value(), n.velocity.value()};
      } else {
        using P = wpi::math::ExponentialProfile<wpi::units::turns, wpi::units::volts>;
        auto st = m_expoState.value_or(
            P::State{wpi::units::turn_t{position}, wpi::units::turns_per_second_t{velocity}});
        profileNow = ProfileState{st.position.value(), st.velocity.value()};
        auto n = P::Generate(*expoProfile, st, P::State{wpi::units::turn_t{setpoint}, {}}).SampleAt(loopTime);
        nextExpo = {n.position.value(), n.velocity.value()};
      }
    } else if (hasTrap && !velocityProfileConfigured) {
      nextTrap = calculateTrap({position, velocity}, setpoint);
    }
  } else if (setpointVelocity) {
    double setpoint = setpointVelocity->value();
    double velocity = wpi::units::turns_per_second_t{GetMechanismVelocity()}.value();
    if (linear) {
      velocity = GetMeasurementVelocity().value();
      setpoint = cfg.ConvertFromMechanism(*setpointVelocity).value();
    }
    if (hasTrap && velocityProfileConfigured) {
      nextTrap = calculateTrap({velocity, 0.0}, setpoint);
      velocityTrapezoidalProfile = true;
    }
  }

  // PID / LQR output
  double pidOutput = 0.0;
  double ffOutput = 0.0;

  if (setpointPosition) {
    double measured = mechanismPosition.value();
    double setpoint = wrappedSetpoint->value();
    double velProfile = 0.0;
    bool profiled = false;
    if (linear) {
      measured = GetMeasurementPosition().value();
      setpoint = cfg.ConvertFromMechanism(*setpointPosition).value();
    }
    if (hasExpo) {
      setpoint = nextExpo.position;
      velProfile = nextExpo.velocity;
      profiled = true;
    } else if (hasTrap && !velocityProfileConfigured) {
      setpoint = nextTrap.position;
      velProfile = nextTrap.velocity;
      profiled = true;
    }
    if (m_pid) pidOutput = m_pid->Calculate(measured, setpoint);
    // The ADRC follows the profile's state now and feeds forward how it moves to the next one, so it neither trails a
    // moving profile nor runs a loop ahead of it. Without a profile, the setpoint stands still. The observer is told the
    // voltage the motor controller applied, not the one it asked for, so a current limit or a low battery is not
    // mistaken for a disturbance.
    if (m_adrc) {
      const math::ADRCController::Reference next{setpoint, velProfile};
      const math::ADRCController::Reference now =
          profiled && profileNow ? math::ADRCController::Reference{profileNow->position, profileNow->velocity} : next;
      pidOutput = m_adrc->Calculate(measured, now, next, GetVoltage()).value();
    }
    if (m_lqr) {
      if (!linear) {
        pidOutput =
            m_lqr
                ->Calculate(wpi::units::radian_t{wpi::units::turn_t{measured}},
                            wpi::units::radian_t{wpi::units::turn_t{setpoint}},
                            wpi::units::radians_per_second_t{
                                wpi::units::turns_per_second_t{velProfile}})
                .value();
      } else {
        pidOutput = m_lqr
                        ->Calculate(wpi::units::meter_t{measured}, wpi::units::meter_t{setpoint},
                                    wpi::units::meters_per_second_t{velProfile})
                        .value();
      }
    }
  } else if (setpointVelocity) {
    double measured = wpi::units::turns_per_second_t{GetMechanismVelocity()}.value();
    double setpoint = setpointVelocity->value();
    if (linear) {
      measured = GetMeasurementVelocity().value();
      setpoint = cfg.ConvertFromMechanism(*setpointVelocity).value();
    }
    // A velocity profile's state holds the setpoint velocity as its position and the acceleration as its velocity.
    double accelProfile = 0.0;
    if (velocityTrapezoidalProfile) {
      setpoint = nextTrap.position;
      accelProfile = nextTrap.velocity;
    }
    if (m_pid) pidOutput = m_pid->Calculate(measured, setpoint);
    // A velocity profile's state is a velocity and its acceleration: the ADRC follows it the same way it follows a
    // position profile.
    if (m_adrc) {
      const math::ADRCController::Reference next{setpoint, accelProfile};
      const math::ADRCController::Reference now =
          velocityTrapezoidalProfile && profileNow
              ? math::ADRCController::Reference{profileNow->position, profileNow->velocity}
              : next;
      pidOutput = m_adrc->Calculate(measured, now, next, GetVoltage()).value();
    }
    if (m_lqr) {
      if (!linear) {
        pidOutput = m_lqr
                        ->Calculate(wpi::units::radians_per_second_t{
                                        wpi::units::turns_per_second_t{measured}},
                                    wpi::units::radians_per_second_t{
                                        wpi::units::turns_per_second_t{setpoint}})
                        .value();
      } else {
        pidOutput = m_lqr
                        ->Calculate(wpi::units::meters_per_second_t{measured},
                                    wpi::units::meters_per_second_t{setpoint})
                        .value();
      }
    }
  }

  // Feedforward.  Profile states are read before they are advanced below, so the current and
  // next setpoint velocities differ and the kA term is applied.
  if (setpointPosition || setpointVelocity) {
    const bool profiled = (hasExpo || hasTrap) && setpointPosition.has_value();
    // Profile velocities in controller units (rotations/s, or meters/s when linear).
    double curVel = 0.0;
    if (hasTrap) {
      curVel = linear ? (m_linearTrapState ? m_linearTrapState->velocity.value() : 0.0)
                      : (m_trapState ? m_trapState->velocity.value() : 0.0);
    } else if (hasExpo) {
      curVel = linear ? (m_linearExpoState ? m_linearExpoState->velocity.value() : 0.0)
                      : (m_expoState ? m_expoState->velocity.value() : 0.0);
    }
    const double nextVel = hasTrap ? nextTrap.velocity : (hasExpo ? nextExpo.velocity : 0.0);
    // Next velocity setpoint when not position-profiled; for a velocity profile its "position".
    double nextVelocitySetpoint =
        velocityTrapezoidalProfile
            ? nextTrap.position
            : (linear && setpointVelocity
                   ? cfg.ConvertFromMechanism(*setpointVelocity).value()
                   : setpointVelocity.value_or(wpi::units::turns_per_second_t{0}).value());
    // Rotational feedforwards take rotations; convert linear controller units back.
    auto toTurns = [&](double v) {
      return linear ? cfg.ConvertToMechanism(wpi::units::meters_per_second_t{v}).value() : v;
    };

    if (armFF) {
      if (profiled && !velocityTrapezoidalProfile) {
        ffOutput = armFF
                       ->Calculate(wpi::units::radian_t{mechanismPosition},
                                   wpi::units::radians_per_second_t{
                                       wpi::units::turns_per_second_t{toTurns(curVel)}},
                                   wpi::units::radians_per_second_t{
                                       wpi::units::turns_per_second_t{toTurns(nextVel)}})
                       .value();
      } else {
        ffOutput = armFF
                       ->Calculate(wpi::units::radian_t{mechanismPosition},
                                   wpi::units::radians_per_second_t{GetMechanismVelocity()},
                                   wpi::units::radians_per_second_t{wpi::units::turns_per_second_t{
                                       toTurns(nextVelocitySetpoint)}})
                       .value();
      }
    }

    if (elevFF) {
      if (profiled && setpointPosition && !velocityTrapezoidalProfile) {
        ffOutput = elevFF
                       ->Calculate(wpi::units::meters_per_second_t{curVel},
                                   wpi::units::meters_per_second_t{nextVel})
                       .value();
      } else {
        // The velocity setpoint, or none while holding a position; an elevator's controller is
        // linear, so it is in meters per second.
        ffOutput = elevFF
                       ->Calculate(GetMeasurementVelocity(),
                                   wpi::units::meters_per_second_t{nextVelocitySetpoint})
                       .value();
      }
    }

    if (simpleFF) {
      if (profiled && !velocityTrapezoidalProfile) {
        ffOutput = simpleFF
                       ->Calculate(wpi::units::turns_per_second_t{toTurns(curVel)},
                                   wpi::units::turns_per_second_t{toTurns(nextVel)})
                       .value();
      } else {
        ffOutput = simpleFF
                       ->Calculate(wpi::units::turns_per_second_t{GetMechanismVelocity()},
                                   wpi::units::turns_per_second_t{toTurns(nextVelocitySetpoint)})
                       .value();
      }
    }
  }

  // Save the advanced profile states.
  if (hasExpo && setpointPosition) {
    if (linear) {
      m_linearExpoState = wpi::math::ExponentialProfile<wpi::units::meters, wpi::units::volts>::State{
          wpi::units::meter_t{nextExpo.position}, wpi::units::meters_per_second_t{nextExpo.velocity}};
    } else {
      m_expoState = wpi::math::ExponentialProfile<wpi::units::turns, wpi::units::volts>::State{
          wpi::units::turn_t{nextExpo.position}, wpi::units::turns_per_second_t{nextExpo.velocity}};
    }
  }
  if (hasTrap && ((setpointPosition && !velocityProfileConfigured) || velocityTrapezoidalProfile)) {
    if (linear) {
      m_linearTrapState = wpi::math::TrapezoidProfile<wpi::units::meters>::State{
          wpi::units::meter_t{nextTrap.position}, wpi::units::meters_per_second_t{nextTrap.velocity}};
    } else {
      m_trapState = wpi::math::TrapezoidProfile<wpi::units::turns>::State{
          wpi::units::turn_t{nextTrap.position}, wpi::units::turns_per_second_t{nextTrap.velocity}};
    }
  }
  // Without a profile step the profile follows the mechanism, and the next setpoint is profiled from
  // where it is.
  if (!setpointPosition && !velocityTrapezoidalProfile) ResetProfileStates();

  // Feedforward force supplied to SetVelocity(velocity, force).
  if (setpointVelocity && setpointFeedforwardForce) {
    ffOutput += cfg.ConvertToVoltage(GetDCMotor(), *setpointFeedforwardForce).value();
  }

  double output = pidOutput + ffOutput;

  // This loop sends the motor controller a voltage, which it treats as open loop, so its own closed loop ramp never
  // applies. Ramp the output here instead, from the voltage sent last, or from the one applied when the loop starts
  // over. The limits below still stop it at once.
  if (const auto rampRate = cfg.GetClosedLoopRampRate(); rampRate && rampRate->value() > 0.0) {
    const double last = m_lastClosedLoopVoltage.value_or(GetVoltage().value());
    const double maxChange = kClosedLoopRampFullScaleVolts / rampRate->value() * loopTime.value();
    output = last + std::clamp(output - last, -maxChange, maxChange);
  }

  // Boundary safety
  if (mechUpper && GetMechanismPosition() > *mechUpper && output > 0.0) {
    output = 0.0;
  }
  if (mechLower && GetMechanismPosition() < *mechLower && output < 0.0) {
    output = 0.0;
  }
  if (tempCutoff && GetTemperature() >= *tempCutoff) {
    output = 0.0;
  }
  if (maxV) {
    output = std::clamp(output, -maxV->value(), maxV->value());
  }
  m_lastClosedLoopVoltage = output;
  SetVoltage(wpi::units::volt_t{output});
}

// ---- Setpoints ------------------------------------------------------------

void SmartMotorController::SetVelocity(wpi::units::turns_per_second_t velocity,
                                       wpi::units::newton_t feedforwardForce) {
  SetVelocity(velocity);
  m_setpointFeedforwardForce = feedforwardForce;
}

void SmartMotorController::SetVelocity(wpi::units::meters_per_second_t velocity,
                                       wpi::units::newton_t feedforwardForce) {
  SetVelocity(m_config->ConvertToMechanism(velocity), feedforwardForce);
}

void SmartMotorController::SetMechanismGearing(const gearing::MechanismGearing& gearing) {
  m_config->WithMotorGearing(gearing);
  for (auto* f : m_looseFollowers) f->SetMechanismGearing(gearing);
}

void SmartMotorController::SetMechanismCircumference(wpi::units::meter_t circumference) {
  m_config->WithMechanismCircumference(circumference);
}

// ---- Telemetry ------------------------------------------------------------

SmartMotorController& SmartMotorController::WithTelemetry(
    telemetry::SmartMotorControllerTelemetryConfig config) {
  m_telemetryConfig = std::move(config);
  m_telemetryConfigExplicit = true;
  return *this;
}

void SmartMotorController::SetupTelemetry(std::shared_ptr<wpi::nt::NetworkTable> dataTable,
                                          std::shared_ptr<wpi::nt::NetworkTable> tuningTable) {
  if (m_parentTable) return;  // already set up
  m_parentTable = dataTable;
  if (!m_config->GetTelemetryName()) return;

  m_telemetryTable = dataTable->GetSubTable(GetName());
  m_tuningTable = tuningTable->GetSubTable(GetName());

  telemetry::SmartMotorControllerTelemetryConfig* telemetryConfig = &m_telemetryConfig;
  if (!m_telemetryConfigExplicit) {
    m_specifiedTelemetryConfig = m_config->GetSmartControllerTelemetryConfig();
    if (m_specifiedTelemetryConfig) {
      telemetryConfig = m_specifiedTelemetryConfig.get();
    } else {
      m_telemetryConfig.WithTelemetryVerbosity(
          m_config->GetVerbosity().value_or(SmartMotorControllerConfig::TelemetryVerbosity::HIGH));
    }
  }

  auto& dfields = telemetryConfig->GetDoubleFields(*this);
  auto& bfields = telemetryConfig->GetBoolFields(*this);
  m_telemetry.SetupTelemetry(*this, m_telemetryTable, m_tuningTable, dfields, bfields,
                             telemetryConfig->GetNT4Enabled(), telemetryConfig->GetDataLogName());
  UpdateTelemetry();
}

void SmartMotorController::SetupTelemetry() {
  auto inst = wpi::nt::NetworkTableInstance::GetDefault();
  SetupTelemetry(inst.GetTable("Mechanisms"), inst.GetTable("Tuning"));
  SetupLiveTuning();
}

void SmartMotorController::SetupLiveTuning() {
  if (m_config->GetVerbosity().value_or(SmartMotorControllerConfig::TelemetryVerbosity::LOW) ==
          SmartMotorControllerConfig::TelemetryVerbosity::HIGH &&
      m_telemetryTable && !m_liveTuningRegistered && m_config->HasSubsystem()) {
    // Live Tuning command (one per subsystem, shared across all SMCs)
    auto* subsystem = m_config->GetSubsystem();
    SmartMotorControllerCommandRegistry::AddCommand(
        "Live Tuning", subsystem, [this] { ApplyTuningValues(); }, [this] { StopLiveTuning(); });
    // The registered callback captures this; drop the registration when this SMC is closed.
    AddCloseHook([subsystem] { SmartMotorControllerCommandRegistry::RemoveCommands(subsystem); });
    m_liveTuningRegistered = true;
  }
}

void SmartMotorController::UpdateTelemetry() {
  if (!m_config->GetVerbosity()) return;
  if (m_telemetryTable) {
    m_telemetry.Publish(*this);
  } else {
    SetupTelemetry();
  }
}

bool SmartMotorController::TuningEnabled() const { return m_telemetry.TuningEnabled(); }

void SmartMotorController::ApplyTuningValues() { m_telemetry.ApplyTuningValues(*this); }

void SmartMotorController::StopLiveTuning() { m_telemetry.StopTuning(*this); }

void SmartMotorController::AddCloseHook(std::function<void()> hook) {
  m_closeHooks.push_back(std::move(hook));
}

telemetry::UnsupportedTelemetryFields SmartMotorController::GetUnsupportedTelemetryFields() {
  return {};  // base: no unsupported fields
}

SmartMotorController::ClosedLoopControllerSlot SmartMotorController::GetClosedLoopControllerSlot()
    const {
  return m_slot;
}

// ---- Misc -----------------------------------------------------------------

std::optional<wpi::units::turn_t> SmartMotorController::GetMechanismPositionSetpoint() const {
  return m_setpointPosition;
}

std::optional<wpi::units::turns_per_second_t> SmartMotorController::GetMechanismSetpointVelocity()
    const {
  return m_setpointVelocity;
}

std::optional<wpi::units::meter_t> SmartMotorController::GetMeasurementPositionSetpoint() const {
  if (!m_setpointPosition) return std::nullopt;
  if (!m_config->GetMechanismCircumference()) return std::nullopt;
  return m_config->ConvertFromMechanism(*m_setpointPosition);
}

std::optional<wpi::units::meters_per_second_t>
SmartMotorController::GetMeasurementSetpointVelocity() const {
  if (!m_setpointVelocity) return std::nullopt;
  if (!m_config->GetMechanismCircumference()) return std::nullopt;
  return m_config->ConvertFromMechanism(*m_setpointVelocity);
}

std::optional<wpi::units::newton_t> SmartMotorController::GetSetpointFeedforwardForce() const {
  return m_setpointFeedforwardForce;
}

std::string SmartMotorController::GetName() const {
  if (!m_config) return "SmartMotorController";
  return m_config->GetTelemetryName().value_or("SmartMotorController");
}

bool SmartMotorController::IsMotor(const wpi::math::DCMotor& a, const wpi::math::DCMotor& b) const {
  return a.stallTorque == b.stallTorque && a.stallCurrent == b.stallCurrent &&
         a.freeCurrent == b.freeCurrent && a.freeSpeed == b.freeSpeed && a.Kt == b.Kt &&
         a.Kv == b.Kv && a.nominalVoltage == b.nominalVoltage;
}

void SmartMotorController::CheckConfigSafety() {
  wpi::math::DCMotor neo550 = wpi::math::DCMotor::Neo550(1);
  if (IsMotor(GetDCMotor(), neo550)) {
    auto limit = m_config->GetStatorStallCurrentLimit();
    if (!limit) {
      throw exceptions::SmartMotorControllerConfigurationException(
          "Stator current limit is not defined for NEO550!", "Safety check failed.",
          "WithStatorCurrentLimit(Current)");
    }
    if (*limit > 40) {
      throw exceptions::SmartMotorControllerConfigurationException(
          "Stator current limit is too high for NEO550!", "Safety check failed.",
          "WithStatorCurrentLimit(Current) where the Current is under 40A");
    }
  }
}

void SmartMotorController::Close() {
  if (m_closedLoopControllerThread) {
    m_closedLoopControllerThread->Stop();
    m_closedLoopControllerThread.reset();
  }
  m_closedLoopControllerRunning = false;
  if (m_closed) return;
  m_closed = true;
  m_telemetry.Close();
  simulation::BatterySim::RemoveCurrent(BatterySimKey());
  auto hooks = std::move(m_closeHooks);
  m_closeHooks.clear();
  for (auto& hook : hooks) hook();
}

// ---- SimSupplier ------------------------------------------------------------

void SmartMotorController::SetSimSupplier(std::shared_ptr<SimSupplier> supplier) {
  m_simSupplier = std::move(supplier);
  m_simulatesMechanism = false;
  m_iteratedByLeader = false;
}

SimSupplier* SmartMotorController::GetSimSupplier() const { return m_simSupplier.get(); }

// ---- Loosely coupled followers ----------------------------------------------

wpi::math::DCMotor SmartMotorController::GetMechanismDCMotor() {
  wpi::math::DCMotor motor = GetDCMotor();
  if (m_looseFollowers.empty()) return motor;
  const auto ratioOf = [](SmartMotorController& smc) {
    return smc.GetConfig()
        .GetMotorGearing()
        .value_or(gearing::MechanismGearing::kOne)
        .GetMechanismToRotorRatio();
  };
  const double ratio = ratioOf(*this);
  auto stallTorque = motor.stallTorque;
  auto stallCurrent = motor.stallCurrent;
  auto freeCurrent = motor.freeCurrent;
  for (auto* follower : m_looseFollowers) {
    // It drives its own mechanism, not this one.
    if (follower->m_simulatesMechanism) continue;
    const auto followerMotor = follower->GetMechanismDCMotor();
    // The follower's torque at the mechanism, given at this motor's rotor.
    stallTorque += followerMotor.stallTorque * (ratioOf(*follower) / ratio);
    stallCurrent += followerMotor.stallCurrent;
    freeCurrent += followerMotor.freeCurrent;
  }
  return wpi::math::DCMotor{motor.nominalVoltage, stallTorque, stallCurrent, freeCurrent,
                            motor.freeSpeed, 1};
}

void SmartMotorController::SetMechanismSimSupplier(std::shared_ptr<SimSupplier> supplier) {
  SetSimSupplier(std::move(supplier));
  m_simulatesMechanism = true;
  // A motor controller with its own mechanism is not simulated by a leader.
  simulation::BatterySim::SetSimulatedByLeader(BatterySimKey(), false);
  for (auto* follower : m_looseFollowers) {
    // A follower with its own mechanism keeps simulating it.
    if (!follower->m_simulatesMechanism) follower->Follow(*this, false);
  }
}

double SmartMotorController::GetMechanismDutyCycle(double dutyCycle) {
  return m_simulatesMechanism ? CalculateSimDutyCycle(dutyCycle) : dutyCycle;
}

void SmartMotorController::SimIterate() {
  for (auto* follower : m_looseFollowers) {
    if (!follower->m_iteratedByLeader) continue;
    // Its own SimIterate() does nothing while it reads this simulation, unless this does it.
    follower->m_iteratedByLeader = false;
    follower->SimIterate();
    follower->m_iteratedByLeader = true;
  }
}

double SmartMotorController::CalculateSimDutyCycle(double dutyCycle) {
  if (m_looseFollowers.empty()) return dutyCycle;
  const auto ratioOf = [](SmartMotorController& smc) {
    return smc.GetConfig()
        .GetMotorGearing()
        .value_or(gearing::MechanismGearing::kOne)
        .GetMechanismToRotorRatio();
  };
  const double ratio = ratioOf(*this);
  double totalWeight = GetDCMotor().stallTorque.value();
  double weighted = dutyCycle * totalWeight;
  for (auto* follower : m_looseFollowers) {
    // It drives its own mechanism, not this one.
    if (follower->m_simulatesMechanism) continue;
    // A motor's torque for a voltage, at this motor's rotor.
    const double weight =
        follower->GetMechanismDCMotor().stallTorque.value() * ratioOf(*follower) / ratio;
    weighted += follower->CalculateSimDutyCycle(follower->GetDutyCycle()) * weight;
    totalWeight += weight;
  }
  return weighted / totalWeight;
}

void SmartMotorController::Follow(SmartMotorController& leader, bool inverted) {
  SetSimSupplier(std::make_shared<simulation::FollowerSimSupplier>(leader, *this, inverted));
  m_iteratedByLeader = true;
  simulation::BatterySim::SetSimulatedByLeader(BatterySimKey(), true);
  for (auto* follower : m_looseFollowers) {
    if (!follower->m_simulatesMechanism) follower->Follow(leader, false);
  }
}

void SmartMotorController::LoadLooselyCoupledFollowers() {
  m_looseFollowers = m_config->GetLooselyCoupledFollowers();
}

void SmartMotorController::ConfigureSoftwarePID(const SmartMotorControllerConfig& config) {
  auto tolerance = config.GetClosedLoopTolerance();
  auto wrapMax = config.GetWrappingMax();
  auto wrapMin = config.GetWrappingMin();
  if (!m_pid) return;
  // The PID wraps only when the wrapping is continuous.
  if (config.IsWrappingContinuous() && wrapMax && wrapMin)
    m_pid->EnableContinuousInput(wrapMin->value(), wrapMax->value());
  else
    m_pid->DisableContinuousInput();
  if (tolerance) {
    m_pid->SetTolerance(config.GetLinearClosedLoopControllerUse()
                            ? config.ConvertFromMechanism(*tolerance).value()
                            : tolerance->value());
  }
}

void SmartMotorController::ForwardPositionToFollowers(wpi::units::turn_t pos) {
  for (auto* f : m_looseFollowers) f->SetPosition(pos);
}

void SmartMotorController::ForwardPositionToFollowers(wpi::units::meter_t dist) {
  for (auto* f : m_looseFollowers) f->SetPosition(dist);
}

void SmartMotorController::ForwardVelocityToFollowers(wpi::units::turns_per_second_t vel) {
  for (auto* f : m_looseFollowers) f->SetVelocity(vel);
}

void SmartMotorController::ForwardVelocityToFollowers(wpi::units::meters_per_second_t vel) {
  for (auto* f : m_looseFollowers) f->SetVelocity(vel);
}

}  // namespace yams::motorcontrollers
