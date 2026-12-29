// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <wpi/math/controller/ArmFeedforward.hpp>
#include <wpi/math/controller/ElevatorFeedforward.hpp>
#include <wpi/math/controller/PIDController.hpp>
#include <wpi/math/controller/SimpleMotorFeedforward.hpp>
#include <wpi/math/system/DCMotor.hpp>
#include <wpi/math/trajectory/ExponentialProfile.hpp>
#include <wpi/math/trajectory/TrapezoidProfile.hpp>
#include <wpi/nt/NetworkTable.hpp>
#include <wpi/system/Notifier.hpp>
#include <wpi/util/Alert.hpp>
#include <wpi/units/acceleration.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_jerk.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/force.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/temperature.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/units/voltage.hpp>

#include "SimSupplier.hpp"
#include "SmartMotorControllerConfig.hpp"
#include "yams/math/ADRCController.hpp"
#include "yams/math/LQRController.hpp"
#include "yams/telemetry/SmartMotorControllerTelemetry.hpp"
#include "yams/telemetry/SmartMotorControllerTelemetryConfig.hpp"

namespace yams::motorcontrollers {

/**
 * Abstract base class for all YAMS motor controller wrappers.
 *
 * Provides a hardware-agnostic interface for open-loop control, closed-loop setpoints,
 * encoder reads/writes, simulation, telemetry, and SysId characterization.  Concrete
 * implementations wrap CTRE TalonFX/TalonFXS and REV SPARK Max/Flex.
 */
class SmartMotorController {
 public:
  using ClosedLoopControllerSlot = SmartMotorControllerConfig::ClosedLoopControllerSlot;
  using MotorMode = SmartMotorControllerConfig::MotorMode;
  using ControlMode = SmartMotorControllerConfig::ControlMode;

  /** Calls Close() so telemetry, battery-sim state and close hooks are always released. */
  virtual ~SmartMotorController();

 protected:
  /** Shows Rivet on the Driver Station display the first time any YAMS motor controller is built. */
  SmartMotorController();

 public:
  // ---- Configuration ------------------------------------------------------

  /**
   * Apply a SmartMotorControllerConfig to the underlying hardware.
   *
   * @param config Configuration to apply.
   * @return true if the configuration was applied successfully.
   */
  virtual bool ApplyConfig(const SmartMotorControllerConfig& config) = 0;

  // ---- Simulation ---------------------------------------------------------

  /** Initialize the DCMotorSim used for simulation. */
  virtual void SetupSimulation() = 0;

  /**
   * Advance the motor simulation by one loop iteration. Each motor controller's SimIterate() calls
   * this last, with SmartMotorController::SimIterate(): it iterates the loosely coupled followers
   * reading this motor controller's mechanism's simulation, which a mechanism steps right before.
   * Each follower's iterates its own.
   */
  virtual void SimIterate();

  /**
   * Attach a SimSupplier that provides physics-model position and velocity for
   * simulation.  When set, mechanism SimIterate() calls will use this supplier
   * instead of the internal DCMotorSim.
   *
   * @param supplier Shared SimSupplier instance, or nullptr to detach.
   */
  virtual void SetSimSupplier(std::shared_ptr<SimSupplier> supplier);

  /**
   * Get the attached SimSupplier, or nullptr if none is set.
   *
   * @return Raw pointer to the SimSupplier (valid as long as the shared_ptr is held).
   */
  SimSupplier* GetSimSupplier() const;

  // ---- Encoder sync -------------------------------------------------------

  /** Seed the relative encoder from the absolute sensor position (one-shot on startup). */
  virtual void SeedRelativeEncoder() = 0;

  /** Periodically re-synchronize the relative encoder to the absolute sensor. */
  virtual void SynchronizeRelativeEncoder() = 0;

  // ---- Open-loop outputs --------------------------------------------------

  /**
   * Command a duty-cycle output to the motor.
   *
   * @param dutyCycle Normalized duty cycle in [-1, 1].
   */
  virtual void SetDutyCycle(double dutyCycle) = 0;

  /**
   * Get the current motor duty cycle.
   *
   * @return Duty cycle in [-1, 1].
   */
  virtual double GetDutyCycle() = 0;

  /**
   * Command a voltage output to the motor.
   *
   * @param voltage Voltage to apply.
   */
  virtual void SetVoltage(wpi::units::volt_t voltage) = 0;

  /**
   * Get the voltage currently applied to the motor.
   *
   * @return Applied voltage.
   */
  virtual wpi::units::volt_t GetVoltage() = 0;

  // ---- Closed-loop setpoints ----------------------------------------------

  /**
   * Command a mechanism angle position setpoint (closed-loop).
   *
   * @param angle Target mechanism angle.
   */
  virtual void SetPosition(wpi::units::turn_t angle) = 0;

  /**
   * Command a linear measurement position setpoint (closed-loop).
   *
   * @param distance Target linear distance.
   */
  virtual void SetPosition(wpi::units::meter_t distance) = 0;

  /**
   * Command a mechanism angular velocity setpoint (closed-loop).
   *
   * @param velocity Target mechanism angular velocity.
   */
  virtual void SetVelocity(wpi::units::turns_per_second_t velocity) = 0;

  /**
   * Command a linear measurement velocity setpoint (closed-loop).
   *
   * @param velocity Target linear velocity.
   */
  virtual void SetVelocity(wpi::units::meters_per_second_t velocity) = 0;

  /**
   * Command a mechanism angular velocity setpoint with an additional feedforward force applied on
   * top, e.g. from a path-following set-point generator.
   *
   * The force is converted to a voltage with SmartMotorControllerConfig::ConvertToVoltage and
   * added by the RoboRIO closed-loop controller, so the mechanism circumference must be set.
   *
   * @param velocity         Target mechanism angular velocity.
   * @param feedforwardForce Additional feedforward force at the mechanism.
   */
  virtual void SetVelocity(wpi::units::turns_per_second_t velocity,
                           wpi::units::newton_t feedforwardForce);

  /**
   * Command a linear velocity setpoint with an additional feedforward force applied on top.
   *
   * Throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   * configured.
   *
   * @param velocity         Target linear velocity.
   * @param feedforwardForce Additional feedforward force at the mechanism.
   */
  void SetVelocity(wpi::units::meters_per_second_t velocity, wpi::units::newton_t feedforwardForce);

  // ---- Encoder writes -----------------------------------------------------

  /**
   * Write a mechanism angle into the encoder (seeds the position).
   *
   * @param angle Mechanism angle to write.
   */
  virtual void SetEncoderPosition(wpi::units::turn_t angle) = 0;

  /**
   * Write a linear distance into the encoder (seeds the position).
   *
   * @param distance Linear distance to write.
   */
  virtual void SetEncoderPosition(wpi::units::meter_t distance) = 0;

  /**
   * Write a mechanism angular velocity into the encoder.
   *
   * @param velocity Angular velocity to write.
   */
  virtual void SetEncoderVelocity(wpi::units::turns_per_second_t velocity) = 0;

  /**
   * Write a linear velocity into the encoder.
   *
   * @param velocity Linear velocity to write.
   */
  virtual void SetEncoderVelocity(wpi::units::meters_per_second_t velocity) = 0;

  // ---- Encoder reads ------------------------------------------------------

  /**
   * Get the mechanism position (applies gearing). Uses the external (absolute) encoder when one is
   * configured with SmartMotorControllerConfig::WithUseExternalFeedbackEncoder(), otherwise the
   * relative encoder. Use GetRelativeMechanismPosition() to only read the relative encoder.
   *
   * @return Mechanism position in turns.
   */
  virtual wpi::units::turn_t GetMechanismPosition() = 0;

  /**
   * Get the mechanism velocity (applies gearing). Uses the external (absolute) encoder when one is
   * configured with SmartMotorControllerConfig::WithUseExternalFeedbackEncoder(), otherwise the
   * relative encoder. Use GetRelativeMechanismVelocity() to only read the relative encoder.
   *
   * @return Mechanism velocity in turns per second.
   */
  virtual wpi::units::turns_per_second_t GetMechanismVelocity() = 0;

  /**
   * Get the mechanism position from the relative encoder in the motor (applies gearing). Never uses
   * the external (absolute) encoder.
   *
   * @return Mechanism position in turns from the relative encoder.
   */
  virtual wpi::units::turn_t GetRelativeMechanismPosition() = 0;

  /**
   * Get the mechanism velocity from the relative encoder in the motor (applies gearing). Never uses
   * the external (absolute) encoder.
   *
   * @return Mechanism velocity in turns per second from the relative encoder.
   */
  virtual wpi::units::turns_per_second_t GetRelativeMechanismVelocity() = 0;

  /**
   * Get the mechanism acceleration (derived from velocity).
   *
   * @return Mechanism acceleration in turns per second squared.
   */
  virtual wpi::units::turns_per_second_squared_t GetMechanismAcceleration() = 0;

  /**
   * Get the raw rotor position (no gearing applied).
   *
   * @return Rotor position in turns.
   */
  virtual wpi::units::turn_t GetRotorPosition() = 0;

  /**
   * Get the raw rotor velocity (no gearing applied).
   *
   * @return Rotor velocity in turns per second.
   */
  virtual wpi::units::turns_per_second_t GetRotorVelocity() = 0;

  /**
   * Get the linear measurement position (applies circumference conversion).
   *
   * @return Linear position in meters.
   */
  virtual wpi::units::meter_t GetMeasurementPosition() = 0;

  /**
   * Get the linear measurement velocity (applies circumference conversion).
   *
   * @return Linear velocity in meters per second.
   */
  virtual wpi::units::meters_per_second_t GetMeasurementVelocity() = 0;

  /**
   * Get the linear measurement acceleration.
   *
   * @return Linear acceleration in meters per second squared.
   */
  virtual wpi::units::meters_per_second_squared_t GetMeasurementAcceleration() = 0;

  /**
   * Get the mechanism position from the external (absolute) encoder (applies the external encoder
   * gearing). Available whether or not the external encoder is used for feedback.
   *
   * @return Mechanism position in turns from the external encoder, or empty if none is attached.
   */
  virtual std::optional<wpi::units::turn_t> GetExternalEncoderMechanismPosition() = 0;

  /**
   * Get the mechanism velocity from the external (absolute) encoder (applies the external encoder
   * gearing). Available whether or not the external encoder is used for feedback.
   *
   * @return Mechanism velocity in turns per second from the external encoder, or empty if none is
   * attached.
   */
  virtual std::optional<wpi::units::turns_per_second_t> GetExternalEncoderMechanismVelocity() = 0;

  // ---- Motor status -------------------------------------------------------

  /**
   * Get the supply (input) current draw.
   *
   * @return Supply current, or empty if not supported by the hardware.
   */
  virtual std::optional<wpi::units::ampere_t> GetSupplyCurrent() = 0;

  /**
   * Get the stator (output) current draw.
   *
   * @return Stator current.
   */
  virtual wpi::units::ampere_t GetStatorCurrent() = 0;

  /**
   * Get the motor controller temperature.
   *
   * @return Temperature in degrees Celsius.
   */
  virtual wpi::units::celsius_t GetTemperature() = 0;

  /**
   * Get the DC motor model associated with this controller.
   *
   * @return wpi::math::DCMotor model.
   */
  virtual wpi::math::DCMotor GetDCMotor() = 0;

  /**
   * Get the motors of the mechanism this motor controller drives: its own GetDCMotor() and its
   * loosely coupled followers', except those already given a mechanism of their own. A mechanism
   * simulates every motor with it. A follower's torque is given at this motor's rotor, from the
   * gearing of each, and the free speed is this motor's.
   *
   * @return DCMotor of every motor on the mechanism.
   */
  wpi::math::DCMotor GetMechanismDCMotor();

  /**
   * Set the simulation of the mechanism this motor controller drives, made with
   * GetMechanismDCMotor(). Each loosely coupled follower reads it, so its encoder follows the
   * mechanism, and its current is not counted again by BatterySim. A follower that drives a
   * mechanism of its own must be given it first, so it is left out of this one.
   *
   * @param supplier Simulation of the mechanism.
   */
  void SetMechanismSimSupplier(std::shared_ptr<SimSupplier> supplier);

  /**
   * Get the duty cycle the motors of this motor controller's simulation apply. A mechanism's
   * simulation has its loosely coupled followers' motors too, and each motor controller applies its
   * own output, as its vendor simulation limits it, so this is each one's duty cycle weighted by its
   * share of GetMechanismDCMotor()'s torque. Otherwise it is the given duty cycle.
   *
   * @param dutyCycle Duty cycle this motor controller applies.
   * @return Duty cycle of every motor in its simulation.
   */
  double GetMechanismDutyCycle(double dutyCycle);

  // ---- Configuration setters (live tuning) --------------------------------

  /**
   * Set the idle (neutral) mode of the motor.
   *
   * @param mode COAST or BRAKE.
   */
  virtual void SetZeroPower(MotorMode mode) = 0;

  /**
   * Set the motor output direction.
   *
   * @param inverted true to invert the motor direction.
   */
  virtual void SetMotorInverted(bool inverted) = 0;

  /**
   * Set the encoder count direction.
   *
   * @param inverted true to invert the encoder.
   */
  virtual void SetEncoderInverted(bool inverted) = 0;

  /**
   * Set the proportional gain (live update).
   *
   * @param kP Proportional gain.
   */
  virtual void SetKp(double kP) = 0;

  /**
   * Set the integral gain (live update).
   *
   * @param kI Integral gain.
   */
  virtual void SetKi(double kI) = 0;

  /**
   * Set the derivative gain (live update).
   *
   * @param kD Derivative gain.
   */
  virtual void SetKd(double kD) = 0;

  /**
   * Set all three PID feedback gains at once (live update).
   *
   * @param kP Proportional gain.
   * @param kI Integral gain.
   * @param kD Derivative gain.
   */
  virtual void SetFeedback(double kP, double kI, double kD) = 0;

  /**
   * Set the static friction feedforward (live update).
   *
   * @param kS Static friction voltage.
   */
  virtual void SetKs(double kS) = 0;

  /**
   * Set the velocity feedforward coefficient (live update).
   *
   * @param kV Velocity feedforward coefficient.
   */
  virtual void SetKv(double kV) = 0;

  /**
   * Set the acceleration feedforward coefficient (live update).
   *
   * @param kA Acceleration feedforward coefficient.
   */
  virtual void SetKa(double kA) = 0;

  /**
   * Set the gravity feedforward coefficient (live update).
   *
   * @param kG Gravity feedforward coefficient.
   */
  virtual void SetKg(double kG) = 0;

  /**
   * Set all four feedforward gains at once (live update).
   *
   * @param kS Static friction voltage.
   * @param kV Velocity feedforward coefficient.
   * @param kA Acceleration feedforward coefficient.
   * @param kG Gravity feedforward coefficient.
   */
  virtual void SetFeedforward(double kS, double kV, double kA, double kG) = 0;

  /**
   * Set the stator (output) current limit.
   *
   * @param currentLimit Maximum stator current.
   */
  virtual void SetStatorCurrentLimit(wpi::units::ampere_t currentLimit) = 0;

  /**
   * Set the supply (input) current limit.
   *
   * @param currentLimit Maximum supply current.
   */
  virtual void SetSupplyCurrentLimit(wpi::units::ampere_t currentLimit) = 0;

  /**
   * Set the closed-loop output ramp rate.
   *
   * @param rampRate Time to ramp from 0 to full output.
   */
  virtual void SetClosedLoopRampRate(wpi::units::second_t rampRate) = 0;

  /**
   * Set the open-loop output ramp rate.
   *
   * @param rampRate Time to ramp from 0 to full output.
   */
  virtual void SetOpenLoopRampRate(wpi::units::second_t rampRate) = 0;

  /**
   * Set the upper angular soft limit for the mechanism.
   *
   * @param upperLimit Upper angle limit.
   */
  virtual void SetMechanismUpperLimit(wpi::units::turn_t upperLimit) = 0;

  /**
   * Set the lower angular soft limit for the mechanism.
   *
   * @param lowerLimit Lower angle limit.
   */
  virtual void SetMechanismLowerLimit(wpi::units::turn_t lowerLimit) = 0;

  /**
   * Set both angular soft limits for the mechanism.
   *
   * @param lower Lower angle limit.
   * @param upper Upper angle limit.
   */
  virtual void SetMechanismLimits(wpi::units::turn_t lower, wpi::units::turn_t upper) = 0;

  /**
   * Enable or disable the mechanism angular soft limits.
   *
   * @param enabled true to enforce the limits.
   */
  virtual void SetMechanismLimitsEnabled(bool enabled) = 0;

  /**
   * Set the upper linear soft limit for the measurement.
   *
   * @param upperLimit Upper distance limit.
   */
  virtual void SetMeasurementUpperLimit(wpi::units::meter_t upperLimit) = 0;

  /**
   * Set the lower linear soft limit for the measurement.
   *
   * @param lowerLimit Lower distance limit.
   */
  virtual void SetMeasurementLowerLimit(wpi::units::meter_t lowerLimit) = 0;

  /**
   * Set the maximum angular velocity for the motion profile.
   *
   * @param maxVelocity Maximum mechanism angular velocity.
   */
  virtual void SetMotionProfileMaxVelocity(wpi::units::turns_per_second_t maxVelocity) = 0;

  /**
   * Set the maximum linear velocity for the motion profile.
   *
   * @param maxVelocity Maximum linear velocity.
   */
  virtual void SetMotionProfileMaxVelocity(wpi::units::meters_per_second_t maxVelocity) = 0;

  /**
   * Set the maximum angular acceleration for the motion profile.
   *
   * @param maxAcc Maximum mechanism angular acceleration.
   */
  virtual void SetMotionProfileMaxAcceleration(wpi::units::turns_per_second_squared_t maxAcc) = 0;

  /**
   * Set the maximum linear acceleration for the motion profile.
   *
   * @param maxAcc Maximum linear acceleration.
   */
  virtual void SetMotionProfileMaxAcceleration(wpi::units::meters_per_second_squared_t maxAcc) = 0;

  /**
   * Set the maximum angular jerk for the motion profile.
   *
   * @param maxJerk Maximum angular jerk (degrees/s²/s).
   */
  virtual void SetMotionProfileMaxJerk(
      wpi::units::angular_jerk::turns_per_second_cubed_t maxJerk) = 0;

  /**
   * Configure or update the exponential motion profile parameters.
   *
   * @param kV       Optional velocity constant (empty keeps the current value).
   * @param kA       Optional acceleration constant (empty keeps the current value).
   * @param maxInput Optional maximum voltage input (empty keeps the current value).
   */
  virtual void SetExponentialProfile(std::optional<double> kV, std::optional<double> kA,
                                     std::optional<wpi::units::volt_t> maxInput) = 0;

  /**
   * Select the active closed-loop gain slot.
   *
   * @param slot Gain slot to activate.
   */
  virtual void SetClosedLoopSlot(ClosedLoopControllerSlot slot) = 0;

  /**
   * Update the mechanism gearing used for position/velocity conversions.
   *
   * The base implementation updates the config and forwards the gearing to loosely coupled
   * followers; wrappers override it to also reconfigure the hardware.
   *
   * @param gearing New mechanism gearing.
   */
  virtual void SetMechanismGearing(const gearing::MechanismGearing& gearing);

  /**
   * Update the mechanism circumference used for linear position/velocity conversions.
   *
   * The base implementation updates the config; wrappers override it to also reconfigure the
   * hardware.
   *
   * @param circumference New mechanism circumference.
   */
  virtual void SetMechanismCircumference(wpi::units::meter_t circumference);

  // ---- Closed-loop controller thread --------------------------------------

  /**
   * Get the period the closed-loop controller runs at. A closed-loop controller run on the
   * SystemCore, such as an LQR or an exponential profile, runs at
   * SmartMotorControllerConfig::WithClosedLoopControlPeriod(), 20 ms by default. One run on the motor
   * controller runs at 1 kHz.
   *
   * @return The closed-loop controller's period.
   */
  wpi::units::second_t GetClosedLoopControllerPeriod() const;

  /**
   * Get how far behind the mechanism the measured velocity is, from how the motor controller filters
   * it, as WPILib's SysId works it out for its presets. Feedback gains worked out for the closed loop
   * depend on it. In simulation, the simulation period, since the simulated sensor is updated once a
   * period.
   *
   * @return The delay, or nullopt if it is not known for this motor controller.
   */
  virtual std::optional<wpi::units::second_t> GetVelocityMeasurementDelay() const;

  /**
   * Start the background closed-loop controller thread, and the loosely coupled followers'. Only a stopped one is
   * started, from where the mechanism is now: one that is already running carries on as it is, so setting a setpoint
   * every loop doesn't reset it.
   */
  void StartClosedLoopController();

  /**
   * Stop the background closed-loop controller thread, and the loosely coupled followers'. The
   * followers are stopped too, as they are not sent the duty cycle or voltage the leader is driven at.
   */
  void StopClosedLoopController();

  /**
   * Whether a closed-loop controller run on the SystemCore, such as an LQR or an exponential profile, has been
   * stopped, as a duty cycle or voltage command does. False when the closed-loop controller runs on the motor
   * controller.
   *
   * @return true if the SystemCore closed-loop controller is stopped.
   */
  bool IsClosedLoopControllerStopped() const;

  /**
   * The LQR this motor controller runs, which live tuning retunes.
   *
   * @return The LQR controller, or nullptr if it isn't configured with one.
   */
  math::LQRController* GetLQRController();

  /**
   * The ADRC running the closed loop, if the config selected one. Use it to read the estimated disturbance or states.
   * The ADRC was written by FRC Team 8331.
   *
   * @return The ADRC, or nullptr if the closed loop does not use one.
   */
  math::ADRCController* GetADRCController();

  /** Run one iteration of the closed-loop controller on the calling thread. */
  void IterateClosedLoopController();

  // ---- Telemetry ----------------------------------------------------------

  /**
   * Set up NetworkTables telemetry using explicit table references.
   *
   * @param dataTable   Table for sensor and state data.
   * @param tuningTable Table for live gain tuning entries.
   */
  void SetupTelemetry(std::shared_ptr<wpi::nt::NetworkTable> dataTable,
                      std::shared_ptr<wpi::nt::NetworkTable> tuningTable);

  /** Set up NetworkTables telemetry using the name configured in the SmartMotorControllerConfig. */
  void SetupTelemetry();

  /**
   * Set up live tuning for this motor controller when its telemetry verbosity is HIGH, so the
   * values under the Tuning table are applied while the "Live Tuning" command runs. Only sets it
   * up once, however many times it is called.
   */
  void SetupLiveTuning();

  /**
   * Publish the current sensor readings and setpoints to NetworkTables.
   *
   * Does nothing unless a telemetry verbosity is configured; sets telemetry up on first use.
   * Live-tuned values are not applied here, only by the "Live Tuning" command (or
   * ApplyTuningValues()).
   */
  void UpdateTelemetry();

  /**
   * Whether live tuning is enabled, i.e. whether tunable setpoints are published.
   *
   * @return true if live tuning is enabled.
   */
  bool TuningEnabled() const;

  /**
   * Apply the live-tuned values from the Tuning NetworkTable to this motor controller.
   *
   * Throws SmartMotorControllerConfigurationException if the control mode is not CLOSED_LOOP.
   */
  void ApplyTuningValues();

  /**
   * Stop live tuning, as when the "Live Tuning" command ends. A tuning voltage stops, it is turned
   * off in the Tuning table, and the closed-loop controller holds the setpoint again.
   */
  void StopLiveTuning();

  /**
   * Get the loosely coupled followers, which are sent the leader's setpoints and run their own
   * closed-loop controllers.
   *
   * @return The loosely coupled followers, empty if there are none.
   */
  const std::vector<SmartMotorController*>& GetLooselyCoupledFollowers() const {
    return m_looseFollowers;
  }

  /**
   * Register a hook to run when Close() is called, so helpers (e.g. live tuning) can clean up
   * resources they registered elsewhere.
   *
   * @param hook Callable run once on Close().
   */
  void AddCloseHook(std::function<void()> hook);

  /**
   * Override the telemetry configuration used when publishing data to NetworkTables.
   *
   * Call before SetupTelemetry() or UpdateTelemetry() to apply fine-grained control over
   * which fields are published.
   *
   * @param config SmartMotorControllerTelemetryConfig to apply.
   * @return *this for chaining.
   */
  SmartMotorController& WithTelemetry(telemetry::SmartMotorControllerTelemetryConfig config);

  /**
   * Return telemetry fields not supported by this motor controller implementation.
   *
   * Subclasses override this to disable fields for hardware that lacks certain signals
   * (e.g. SPARK controllers do not expose supply current).
   *
   * @return Struct with optional lists of unsupported boolean and double fields.
   */
  virtual telemetry::UnsupportedTelemetryFields GetUnsupportedTelemetryFields();

  /**
   * Get the active closed-loop gain slot.
   *
   * @return Current ClosedLoopControllerSlot.
   */
  ClosedLoopControllerSlot GetClosedLoopControllerSlot() const;

  // ---- Misc ---------------------------------------------------------------

  /**
   * Get the last commanded mechanism position setpoint.
   *
   * @return Optional mechanism angle setpoint.
   */
  std::optional<wpi::units::turn_t> GetMechanismPositionSetpoint() const;

  /**
   * Get the last commanded mechanism velocity setpoint.
   *
   * @return Optional mechanism angular velocity setpoint.
   */
  std::optional<wpi::units::turns_per_second_t> GetMechanismSetpointVelocity() const;

  /**
   * Get the last commanded linear measurement position setpoint.
   * Converts the internal mechanism-angle setpoint using the configured circumference.
   *
   * @return Optional linear position setpoint, or empty if no setpoint has been commanded or
   *         no circumference is configured.
   */
  std::optional<wpi::units::meter_t> GetMeasurementPositionSetpoint() const;

  /**
   * Get the last commanded linear measurement velocity setpoint.
   * Converts the internal mechanism-velocity setpoint using the configured circumference.
   *
   * @return Optional linear velocity setpoint, or empty if no setpoint has been commanded or
   *         no circumference is configured.
   */
  std::optional<wpi::units::meters_per_second_t> GetMeasurementSetpointVelocity() const;

  /**
   * Get the feedforward force last supplied to SetVelocity(velocity, force).
   *
   * @return Optional feedforward force.
   */
  std::optional<wpi::units::newton_t> GetSetpointFeedforwardForce() const;

  /**
   * Get a mutable reference to the current configuration.
   *
   * @return Reference to the SmartMotorControllerConfig.
   */
  virtual SmartMotorControllerConfig& GetConfig() = 0;

  /**
   * Get a type-erased pointer to the underlying hardware motor controller object.
   *
   * @return void* that can be cast to the concrete motor controller type.
   */
  virtual void* GetMotorController() = 0;

  /**
   * Get a type-erased pointer to the underlying hardware configuration object.
   *
   * @return void* that can be cast to the concrete motor controller config type.
   */
  virtual void* GetMotorControllerConfig() = 0;

  /**
   * Get the telemetry name of this motor controller.
   *
   * @return Name string from the configuration.
   */
  std::string GetName() const;

  /**
   * Check whether two DCMotor models describe the same motor type.
   *
   * @param a First motor model.
   * @param b Second motor model.
   * @return true if the models have matching electrical constants.
   */
  bool IsMotor(const wpi::math::DCMotor& a, const wpi::math::DCMotor& b) const;

  /** Validate the current configuration and throw if safety constraints are violated. */
  void CheckConfigSafety();

  /**
   * Release resources held by this controller: stops the closed-loop thread, closes telemetry,
   * removes this controller's current from BatterySim, and runs the close hooks.  Safe to call
   * more than once.
   */
  void Close();

 protected:
  /**
   * Config used by this controller (owned by the caller; set by the wrapper constructor before
   * anything else uses it).
   */
  SmartMotorControllerConfig* m_config{nullptr};
  ClosedLoopControllerSlot m_slot{ClosedLoopControllerSlot::SLOT_0};
  std::shared_ptr<SimSupplier> m_simSupplier;

  /** Loosely coupled followers populated by LoadLooselyCoupledFollowers(). */
  std::vector<SmartMotorController*> m_looseFollowers;

  /**
   * Whether this motor controller reads a leader's simulation, such as a mechanism's, which the
   * leader iterates right after it steps. Its own SimIterate() then does nothing, so it is not
   * iterated twice in a loop.
   */
  bool m_iteratedByLeader{false};

  /**
   * Whether this motor controller's simulation is its mechanism's, set with
   * SetMechanismSimSupplier, which has its loosely coupled followers' motors.
   */
  bool m_simulatesMechanism{false};

  /**
   * Populate m_looseFollowers from the current m_config.
   * Call this at the end of each concrete ApplyConfig() implementation.
   */
  void LoadLooselyCoupledFollowers();

  /**
   * Read the simulation of a leader whose motor model has this motor, instead of simulating it. Its
   * current is in the leader's, so BatterySim does not count it again. Its own loosely coupled
   * followers read the leader's simulation too.
   *
   * @param leader   Motor controller whose simulation has this motor. Must outlive this one's use
   *                 of it.
   * @param inverted Whether this motor is inverted from the leader.
   */
  void Follow(SmartMotorController& leader, bool inverted);

  /** Weigh a duty cycle this motor controller applies with its loosely coupled followers' own. */
  double CalculateSimDutyCycle(double dutyCycle);



  /**
   * Configure the software PID controller (m_pid) from @p config: continuous input over the
   * continuous wrapping range and the closed-loop tolerance.  Call in ApplyConfig() right after
   * m_pid is (re)created; consumes the ClosedLoopTolerance and ContinuousWrapping options.
   *
   * @param config Config being applied.
   */
  void ConfigureSoftwarePID(const SmartMotorControllerConfig& config);

  /**
   * Forward a position setpoint to all loosely coupled followers.
   * Call at the end of SetPosition(turn_t) in each concrete wrapper.
   */
  void ForwardPositionToFollowers(wpi::units::turn_t pos);

  /**
   * Forward a linear position setpoint to all loosely coupled followers.
   * Call at the end of SetPosition(meter_t) in each concrete wrapper.
   */
  void ForwardPositionToFollowers(wpi::units::meter_t dist);

  /**
   * Forward a velocity setpoint to all loosely coupled followers.
   * Call at the end of SetVelocity(turns_per_second_t) in each concrete wrapper.
   */
  void ForwardVelocityToFollowers(wpi::units::turns_per_second_t vel);

  /**
   * Forward a linear velocity setpoint to all loosely coupled followers.
   * Call at the end of SetVelocity(meters_per_second_t) in each concrete wrapper.
   */
  void ForwardVelocityToFollowers(wpi::units::meters_per_second_t vel);

  std::optional<wpi::math::PIDController> m_pid;
  std::optional<math::LQRController> m_lqr;
  /** ADRC running the closed loop, when the config selects one. Written by FRC Team 8331. */
  std::optional<math::ADRCController> m_adrc;

  /**
   * Whether the closed loop controller runs on the SystemCore instead of the motor controller. An LQR and an ADRC
   * both need the measured state every loop, so they run here. Wrappers use this to leave their onboard closed loop
   * alone and send a plain voltage.
   *
   * @return true when an LQR or an ADRC owns the closed loop.
   */
  bool UsesSystemCoreController() const;

  /**
   * Build the ADRC for this motor's slot from the config, replacing any previous one, or clear it. The control period
   * is the closed loop control period, the one IterateClosedLoopController runs at, so the controller's discrete model
   * cannot drift from the loop that steps it. Each wrapper calls this when a config is applied.
   *
   * @param config Config being applied.
   * @throws exceptions::SmartMotorControllerConfigurationException if the ADRC config cannot build a controller.
   */
  void ApplyADRCConfig(const SmartMotorControllerConfig& config);

  // Angular motion profile state
  std::optional<wpi::math::TrapezoidProfile<wpi::units::turns>::State> m_trapState;
  std::optional<wpi::math::ExponentialProfile<wpi::units::turns, wpi::units::volts>::State>
      m_expoState;

  // Linear motion profile state
  std::optional<wpi::math::TrapezoidProfile<wpi::units::meters>::State> m_linearTrapState;
  std::optional<wpi::math::ExponentialProfile<wpi::units::meters, wpi::units::volts>::State>
      m_linearExpoState;

  /**
   * Mechanism position the closed-loop controller last used, unwrapped across the continuous
   * wrapping point.
   */
  std::optional<wpi::units::turn_t> m_lastClosedLoopMechanismPosition;
  /**
   * Full scale of SmartMotorControllerConfig::WithClosedLoopRampRate: the ramp rate is the time the output takes to
   * change by this much, as on a Talon.
   */
  static constexpr double kClosedLoopRampFullScaleVolts = 12.0;
  /** The voltage the closed loop sent last, which the closed loop ramp starts from; empty until it runs, and again
   * whenever it starts over. */
  std::optional<double> m_lastClosedLoopVoltage;

  std::optional<wpi::units::turn_t> m_setpointPosition;
  std::optional<wpi::units::turns_per_second_t> m_setpointVelocity;
  /** Feedforward force applied on top of the velocity setpoint (see SetVelocity(vel, force)). */
  std::optional<wpi::units::newton_t> m_setpointFeedforwardForce;

  /** Hooks run once by Close(). */
  std::vector<std::function<void()>> m_closeHooks;

  /**
   * Key this controller's current draw is tracked under in simulation::BatterySim.  Sim
   * suppliers built from this controller use the same key.
   *
   * @return Battery simulation key.
   */
  const void* BatterySimKey() const { return this; }

  std::unique_ptr<wpi::Notifier> m_closedLoopControllerThread;
  bool m_closedLoopControllerRunning{false};
  /**
   * Alert shown while the closed-loop controller runs on the SystemCore. Empty until the wrapper
   * makes it, once it has a name.
   */
  std::optional<wpi::util::Alert> m_systemCoreClosedLoopAlert;

  /**
   * Set up the closed-loop controller on the SystemCore, if it isn't already, with its thread named
   * after the motor controller's telemetry name, if it has one. In closed loop mode, show
   * the alert that it runs there and start it as StartClosedLoopController() does, so one that is
   * already running carries on. To apply a new config, call TeardownSystemCoreClosedLoopController()
   * first.
   *
   * @throws std::invalid_argument if a closed-loop control period is configured outside of closed loop
   *         mode.
   */
  void SetupSystemCoreClosedLoopController();

  /**
   * Stop the closed-loop controller on the SystemCore, with the loosely coupled followers' as
   * StopClosedLoopController() does, and remove it, so the motor controller can run the closed loop
   * itself. It waits for the last iteration, so the two never drive the motor together. Does nothing
   * when the SystemCore doesn't run the closed loop.
   */
  void TeardownSystemCoreClosedLoopController();

  std::shared_ptr<wpi::nt::NetworkTable> m_parentTable;
  std::shared_ptr<wpi::nt::NetworkTable> m_telemetryTable;
  std::shared_ptr<wpi::nt::NetworkTable> m_tuningTable;

  telemetry::SmartMotorControllerTelemetry m_telemetry;
  telemetry::SmartMotorControllerTelemetryConfig m_telemetryConfig;
  bool m_telemetryConfigExplicit{false};
  /** Telemetry config given to SmartMotorControllerConfig::WithTelemetry(name, config), if any. */
  std::shared_ptr<telemetry::SmartMotorControllerTelemetryConfig> m_specifiedTelemetryConfig;
  bool m_liveTuningRegistered{false};
  bool m_closed{false};

 private:
  /** Reset the motion profile states to the current mechanism (or measurement) state. */
  void ResetProfileStates();

  /** Start the closed loop controller's PID, motion profile and LQR from where the mechanism is now. */
  void ResetClosedLoopControllerState();
};

}  // namespace yams::motorcontrollers
