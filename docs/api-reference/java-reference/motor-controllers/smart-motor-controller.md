# SmartMotorController

**Package:** `yams.core.motorcontrollers`\
**Javadoc:** [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html)

Abstract base class for all motor controller wrappers. Do not instantiate directly; construct a concrete subclass ([`SparkWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/SparkWrapper.html), [`NovaWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/NovaWrapper.html), [`A301Wrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/A301Wrapper.html), [`TalonFXWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/remote/TalonFXWrapper.html), or [`TalonFXSWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/remote/TalonFXSWrapper.html)) and assign it to a [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) variable. Configure all implementations through [SmartMotorControllerConfig](smart-motor-controller-config.md).

[`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) is the same class for Commands v2 and Commands v3 robot code. Only the config you pass to the wrapper differs: [`yams.commands2.config.SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html) (bound to a `Subsystem`) or [`yams.commands3.config.SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SmartMotorControllerConfig.html) (bound to a `Mechanism`).

## Construction

Instantiate the vendor-specific subclass directly:

```java
import yams.commands2.config.SmartMotorControllerConfig; // or yams.commands3.config
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.motorcontrollers.remote.TalonFXWrapper;

SmartMotorControllerConfig config = new SmartMotorControllerConfig(this)
    .withMotorInverted(false)
    .withGearing(new MechanismGearing(GearBox.fromTeeth(14, 72)))
    .withClosedLoopController(0.5, 0.0, 0.0)
    .withFeedforward(new ArmFeedforward(0.1, 0.5, 0.01))
    .withSoftLimits(Degrees.of(-90), Degrees.of(90));

// REV SPARK MAX
SmartMotorController motor = new SparkWrapper(
    new SparkMax(CANPort.CAN_S0, 1, MotorType.kBrushless),
    DCMotor.getNEO(1),
    config
);

// CTRE TalonFX
SmartMotorController motor = new TalonFXWrapper(
    new TalonFX(1, new CANBus(CANPort.CAN_S0)),
    DCMotor.getKrakenX60(1),
    config
);
```

## Utility

* **[`isMotor(DCMotor a, DCMotor b)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#isMotor%28org.wpilib.math.system.DCMotor,org.wpilib.math.system.DCMotor%29)** (returns `boolean`): Compares two `DCMotor` instances by all physical parameters. Useful for runtime motor type checks.
* **[`close()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#close%28%29)**: Stops the closed loop thread, removes this controller from [`BatterySim`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html), closes its telemetry and alerts, and runs any registered close hooks (such as the live tuning registration). Use in unit tests.

## Control

* **[`setDutyCycle(double dutyCycle)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setDutyCycle%28double%29)**: Sets output duty cycle in `[-1, 1]`.
* **[`getDutyCycle()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getDutyCycle%28%29)** (returns `double`): Returns current duty cycle output.
* **[`setVoltage(Voltage voltage)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setVoltage%28org.wpilib.units.measure.Voltage%29)**: Sets output voltage directly. Useful for SysId.
* **[`getVoltage()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getVoltage%28%29)** (returns `Voltage`): Returns current voltage output.
* **[`setPosition(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setPosition%28org.wpilib.units.measure.Angle%29)**: Commands the mechanism to the given angular position using configured PID and feedforward.
* **[`setPosition(Distance distance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setPosition%28org.wpilib.units.measure.Distance%29)**: Commands the mechanism to the given linear position. Requires `withMechanismCircumference` to be set.
* **[`setVelocity(AngularVelocity velocity)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setVelocity%28org.wpilib.units.measure.AngularVelocity%29)**: Commands the mechanism to the given angular velocity.
* **[`setVelocity(LinearVelocity velocity)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setVelocity%28org.wpilib.units.measure.LinearVelocity%29)**: Commands the mechanism to the given linear velocity.
* **[`setVelocity(AngularVelocity velocity, Force feedforwardForce)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setVelocity%28org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.Force%29)**: Commands the mechanism to the given angular velocity, with an additional feedforward `Force` applied on top (for example, from a PathPlanner setpoint generator). Requires `withGearing`/`withMechanismCircumference` to be set. Pass `null` to fall back to plain velocity control.
* **[`setVelocity(LinearVelocity velocity, Force feedforwardForce)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setVelocity%28org.wpilib.units.measure.LinearVelocity,org.wpilib.units.measure.Force%29)**: Linear-velocity counterpart of the previous method.

{% hint style="info" %}
`Force` here means the drive wheel feedforward force from a setpoint generator, such as PathPlanner's `DriveFeedforwards.linearForces()`. It's not a torque or a raw voltage.

* [`SmartMotorControllerConfig.convertToVoltage(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#convertToVoltage%28org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Force%29) and [`convertToCurrent(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#convertToCurrent%28org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Force%29) turn it into the right motor feedforward, using the configured gearing and mechanism circumference (wheel radius). See [SmartMotorControllerConfig](smart-motor-controller-config.md#feedforward-conversion).
* A `null` force is the same as calling the version without a force: no feedforward is applied, and [`getSetpointFeedforwardForce()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getSetpointFeedforwardForce%28%29) reads back empty.
{% endhint %}

## Measurement

* **`getMechanismPosition()`** (returns `Angle`): Mechanism-space angle after gearing is applied. Uses the external encoder when `withUseExternalFeedbackEncoder(true)` is set, otherwise the relative encoder.
* **`getMechanismVelocity()`** (returns `AngularVelocity`): Mechanism-space angular velocity after gearing.
* **`getRelativeMechanismPosition()`** (returns `Angle`): Mechanism angle from the motor's relative encoder, scaled by the configured gearing. Never uses the external encoder.
* **`getRelativeMechanismVelocity()`** (returns `AngularVelocity`): Mechanism angular velocity from the motor's relative encoder. Never uses the external encoder.
* **`getMechanismAcceleration()`** (returns `AngularAcceleration`): Mechanism-space angular acceleration.
* **`getMeasurementPosition()`** (returns `Distance`): Linear position. Requires `withMechanismCircumference`.
* **`getMeasurementVelocity()`** (returns `LinearVelocity`): Linear velocity. Requires `withMechanismCircumference`.
* **`getMeasurementAcceleration()`** (returns `LinearAcceleration`): Linear acceleration. Requires `withMechanismCircumference`.
* **`getRotorPosition()`** (returns `Angle`): Raw rotor-encoder position scaled to mechanism rotations.
* **`getRotorVelocity()`** (returns `AngularVelocity`): Raw rotor-encoder angular velocity.
* **`getExternalEncoderMechanismPosition()`** (returns `Optional<Angle>`): Mechanism angle from the external encoder, scaled by the external encoder gearing. Available whether or not the external encoder is used for feedback; empty if none is attached.
* **`getExternalEncoderMechanismVelocity()`** (returns `Optional<AngularVelocity>`): Mechanism angular velocity from the external encoder; empty if none is attached.
* **`getMechanismPositionSetpoint()`** (returns `Optional<Angle>`): Current position setpoint, if set.
* **`getMechanismSetpointVelocity()`** (returns `Optional<AngularVelocity>`): Current velocity setpoint, if set.
* **`getSetpointFeedforwardForce()`** (returns `Optional<Force>`): Feedforward force last supplied to `setVelocity(velocity, Force)`. Empty if the no-force overload (or a `null` force) was used most recently.

{% hint style="info" %}
`getExternalEncoderPosition()` and `getExternalEncoderVelocity()` were renamed to [`getExternalEncoderMechanismPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getExternalEncoderMechanismPosition%28%29) and [`getExternalEncoderMechanismVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getExternalEncoderMechanismVelocity%28%29). Use [`getRelativeMechanismPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getRelativeMechanismPosition%28%29) / [`getRelativeMechanismVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getRelativeMechanismVelocity%28%29) when you need the motor encoder reading even while the external encoder is the feedback source.
{% endhint %}

## Electrical

| Method               | Returns             | Description                                               |
| -------------------- | ------------------- | --------------------------------------------------------- |
| [`getStatorCurrent()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getStatorCurrent%28%29) | `Current`           | Motor output current (stator).                            |
| [`getSupplyCurrent()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getSupplyCurrent%28%29) | `Optional<Current>` | Battery-side current draw. Not available on all hardware. |
| [`getTemperature()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getTemperature%28%29)   | `Temperature`       | Motor controller temperature.                             |

## Encoder

* **[`setEncoderPosition(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setEncoderPosition%28org.wpilib.units.measure.Angle%29)**: Seeds the relative encoder to the given mechanism angle.
* **[`setEncoderPosition(Distance distance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setEncoderPosition%28org.wpilib.units.measure.Distance%29)**: Seeds the relative encoder from a linear position.
* **[`setEncoderVelocity(AngularVelocity velocity)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setEncoderVelocity%28org.wpilib.units.measure.AngularVelocity%29)**: Override the reported angular velocity (simulation use).
* **[`setEncoderVelocity(LinearVelocity velocity)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setEncoderVelocity%28org.wpilib.units.measure.LinearVelocity%29)**: Override the reported linear velocity (simulation use).
* **[`seedRelativeEncoder()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#seedRelativeEncoder%28%29)**: Seeds the relative encoder from the absolute/external encoder.
* **[`synchronizeRelativeEncoder()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#synchronizeRelativeEncoder%28%29)**: Checks whether the relative encoder has drifted beyond the configured threshold and re-seeds it if so.

## Closed loop controller

* **[`startClosedLoopController()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#startClosedLoopController%28%29)**: Starts the background closed loop control thread, and the loosely coupled followers'. Only a stopped one is started, from where the mechanism is now; a running one carries on, so calling it every loop is safe. The mechanism classes' position and velocity setpoints call it for you.
* **[`isClosedLoopControllerStopped()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#isClosedLoopControllerStopped%28%29)** (returns `boolean`): whether a closed loop run on the SystemCore (such as an LQR or an exponential profile) was stopped, as a duty cycle or voltage command does. `false` when the closed loop runs on the motor controller.
* **[`stopClosedLoopController()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#stopClosedLoopController%28%29)**: Stops the closed loop control thread.
* **[`getClosedLoopControllerPeriod()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getClosedLoopControllerPeriod%28%29)** (returns `Time`): How often the closed loop runs: [`withClosedLoopControlPeriod(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopControlPeriod%28org.wpilib.units.measure.Frequency%29), 20 ms by default, when it runs on the SystemCore, or 1 ms when it runs on the motor controller. Published as `closedloop/period`.
* **[`iterateClosedLoopController()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#iterateClosedLoopController%28%29)**: Executes one closed loop iteration. Called automatically by the background thread. While the robot is disabled it sends no voltage, and resets its PID, motion profile and LQR to where the mechanism is, so enabling starts from there.
* **[`setClosedLoopSlot(ClosedLoopControllerSlot slot)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setClosedLoopSlot%28yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot%29)**: Selects the active PID slot.
* **[`setKp(double kP)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setKp%28double%29) / [`setKi(double kI)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setKi%28double%29) / [`setKd(double kD)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setKd%28double%29)**: Sets one PID gain at runtime.
* **[`setFeedback(double kP, double kI, double kD)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setFeedback%28double,double,double%29)**: Sets all PID gains at runtime.
* **[`setKs(double)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setKs%28double%29) / [`setKv(double)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setKv%28double%29) / [`setKa(double)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setKa%28double%29) / [`setKg(double)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setKg%28double%29)**: Sets one feedforward gain at runtime.
* **[`setFeedforward(double kS, double kV, double kA, double kG)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setFeedforward%28double,double,double,double%29)**: Sets all feedforward gains at runtime.
* **[`setMotionProfileMaxVelocity(AngularVelocity)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMotionProfileMaxVelocity%28org.wpilib.units.measure.AngularVelocity%29) / [`setMotionProfileMaxVelocity(LinearVelocity)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMotionProfileMaxVelocity%28org.wpilib.units.measure.AngularVelocity%29)**: Updates the motion profile cruise velocity at runtime.
* **[`setMotionProfileMaxAcceleration(AngularAcceleration)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMotionProfileMaxAcceleration%28org.wpilib.units.measure.AngularAcceleration%29) / [`setMotionProfileMaxAcceleration(LinearAcceleration)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMotionProfileMaxAcceleration%28org.wpilib.units.measure.AngularAcceleration%29)**: Updates the motion profile acceleration at runtime.
* **[`setMotionProfileMaxJerk(Velocity<AngularAccelerationUnit> maxJerk)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMotionProfileMaxJerk%28org.wpilib.units.measure.Velocity%29)**: Updates the motion profile jerk at runtime.
* **[`setExponentialProfile(OptionalDouble kV, OptionalDouble kA, Optional<Voltage> maxInput)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setExponentialProfile%28java.util.OptionalDouble,java.util.OptionalDouble,java.util.Optional%29)**: Updates the exponential profile constraints at runtime.
* **[`getClosedLoopControllerSlot()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getClosedLoopControllerSlot%28%29)** (returns [`ClosedLoopControllerSlot`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.ClosedLoopControllerSlot.html)): Returns the active PID slot.

### ClosedLoopControllerSlot

| Value    | Description  |
| -------- | ------------ |
| `SLOT_0` | Default slot |
| `SLOT_1` | Second slot  |
| `SLOT_2` | Third slot   |
| `SLOT_3` | Fourth slot  |

## Configuration

* **[`applyConfig(SmartMotorControllerConfig config)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#applyConfig%28yams.core.motorcontrollers.SmartMotorControllerConfig%29)** (returns `boolean`): Applies a new configuration to the controller. Returns `true` on success.
* **[`getConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getConfig%28%29)** (returns [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html)): Returns the active configuration.
* **[`checkConfigSafety()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#checkConfigSafety%28%29)**: Validates safety constraints. Throws [`SmartMotorControllerConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SmartMotorControllerConfigurationException.html) for unsafe configurations (for example, NEO 550 without a stator current limit).
* **[`setZeroPower(MotorMode mode)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setZeroPower%28yams.core.motorcontrollers.enums.MotorMode%29)**: Sets coast or brake mode at runtime.
* **[`setMotorInverted(boolean inverted)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMotorInverted%28boolean%29)**: Sets motor output inversion at runtime.
* **[`setEncoderInverted(boolean inverted)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setEncoderInverted%28boolean%29)**: Sets encoder phase inversion at runtime.
* **[`setStatorCurrentLimit(Current limit)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setStatorCurrentLimit%28org.wpilib.units.measure.Current%29)**: Sets stator current limit at runtime.
* **[`setSupplyCurrentLimit(Current limit)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setSupplyCurrentLimit%28org.wpilib.units.measure.Current%29)**: Sets supply current limit at runtime.
* **[`setOpenLoopRampRate(Time rampRate)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setOpenLoopRampRate%28org.wpilib.units.measure.Time%29)**: Sets the open loop ramp rate at runtime.
* **[`setClosedLoopRampRate(Time rampRate)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setClosedLoopRampRate%28org.wpilib.units.measure.Time%29)**: Sets the closed loop ramp rate at runtime.
* **[`setMeasurementUpperLimit(Distance upper)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMeasurementUpperLimit%28org.wpilib.units.measure.Distance%29)**: Sets the upper soft limit in distance units at runtime.
* **[`setMeasurementLowerLimit(Distance lower)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMeasurementLowerLimit%28org.wpilib.units.measure.Distance%29)**: Sets the lower soft limit in distance units at runtime.
* **[`setMechanismUpperLimit(Angle upper)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMechanismUpperLimit%28org.wpilib.units.measure.Angle%29)**: Sets upper soft limit at runtime.
* **[`setMechanismLowerLimit(Angle lower)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMechanismLowerLimit%28org.wpilib.units.measure.Angle%29)**: Sets lower soft limit at runtime.
* **[`setMechanismLimits(Angle lower, Angle upper)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMechanismLimits%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)**: Sets both soft limits at runtime.
* **[`setMechanismLimitsEnabled(boolean enabled)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMechanismLimitsEnabled%28boolean%29)**: Enables or disables soft limit enforcement.
* **[`setMechanismGearing(MechanismGearing gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMechanismGearing%28yams.core.gearing.MechanismGearing%29)**: Updates the gear ratio at runtime.
* **[`setMechanismCircumference(Distance circumference)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMechanismCircumference%28org.wpilib.units.measure.Distance%29)**: Updates the mechanism circumference at runtime.

## Telemetry

* **[`setupTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setupTelemetry%28%29)**: Registers this motor under the default `Mechanisms` and `Tuning` NetworkTables. At `TelemetryVerbosity.HIGH` it also calls the config's [`setupLiveTuning()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setupLiveTuning%28%29).
* **[`setupTelemetry(NetworkTable telemetry, NetworkTable tuning)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setupTelemetry%28org.wpilib.networktables.NetworkTable,org.wpilib.networktables.NetworkTable%29)**: Registers under the provided NetworkTables.
* **[`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#updateTelemetry%28%29)**: Publishes current state to NetworkTables. Call from `periodic()`.
* **[`getName()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getName%28%29)** (returns `String`): Returns the telemetry name, or `"SmartMotorController"` if none is set.
* **[`tuningEnabled()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#tuningEnabled%28%29)** (returns `boolean`): Whether live tuning values are pulled from NetworkTables.
* **[`applyTuningValues()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#applyTuningValues%28%29)**: Applies the values from the `Tuning` table to this controller. Run every loop by the `Live Tuning` command.
* **[`getUnsupportedTelemetryFields()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getUnsupportedTelemetryFields%28%29)** (returns `Pair<Optional<List<BooleanTelemetryField>>, Optional<List<DoubleTelemetryField>>>`): Telemetry fields this implementation cannot report.

### Live tuning

At `TelemetryVerbosity.HIGH`, [`setupTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setupTelemetry%28%29) registers a `Live Tuning` command for the motor through the config's [`setupLiveTuning()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setupLiveTuning%28%29): a Commands v2 `Command` on the config's `Subsystem` ([`yams.commands2.config.SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html)), or a Commands v3 `Command` on the config's `Mechanism` ([`yams.commands3.config.SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SmartMotorControllerConfig.html)). Start it from the dashboard and the values edited under `Tuning/<name>` are applied every loop. At other verbosities, call [`config.setupLiveTuning()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setupLiveTuning%28%29) yourself after the motor controller is created.

## Simulation

* **[`setupSimulation()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setupSimulation%28%29)**: Initialises the simulation model. Called once on construction.
* **[`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#simIterate%28%29)**: Advances the simulation by one loop iteration. Call from `simulationPeriodic()`.
* **[`getSimSupplier()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getSimSupplier%28%29)** (returns `Optional<SimSupplier>`): Returns the attached simulation supplier.
* **[`setSimSupplier(SimSupplier supplier)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setSimSupplier%28yams.core.motorcontrollers.SimSupplier%29)**: Attaches or replaces the simulation supplier.
* **[`setMechanismSimSupplier(SimSupplier supplier)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setMechanismSimSupplier%28yams.core.motorcontrollers.SimSupplier%29)**: Attaches the simulation of the mechanism this controller drives, made with [`getMechanismDCMotor()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getMechanismDCMotor%28%29). Each loosely coupled follower reads it, and its current is not counted again by [`BatterySim`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/BatterySim.html). The mechanism classes call it.
* **[`getMechanismDutyCycle(double dutyCycle)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getMechanismDutyCycle%28double%29)** (returns `double`): The duty cycle the motors of this controller's simulation apply. In a mechanism's simulation, each motor controller's own duty cycle weighted by its share of [`getMechanismDCMotor()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getMechanismDCMotor%28%29)'s torque; otherwise the given duty cycle. The simulation suppliers use it.

In a mechanism class, such as an [`Arm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html), the leader's loosely coupled followers are simulated with it:

* The mechanism's simulation is made from the leader's [`getMechanismDCMotor()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getMechanismDCMotor%28%29), which has every motor.
* It applies each motor controller's own output, as its vendor simulation limits it, weighted by its share of the torque: [`getMechanismDutyCycle(double)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getMechanismDutyCycle%28double%29).
* The leader's [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#simIterate%28%29), which the mechanism calls right after it steps, iterates the followers, and each follower's encoder reads its simulation. A follower's own [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#simIterate%28%29) does nothing while it reads a mechanism's simulation, so it is not iterated twice in a loop.

Without a mechanism class, each follower simulates its own motor and load, and you call its [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#simIterate%28%29).

[`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#simIterate%28%29) also reports this controller's simulated current draw into [`BatterySim`](../sensor/battery-sim.md) under a UUID unique to this instance (`m_batterySimUUID`), which combines the draw of every simulated [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) on the robot into one shared, loaded battery voltage.

While the robot is disabled, the [`ArmSimSupplier`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/ArmSimSupplier.html), [`DCMotorSimSupplier`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/DCMotorSimSupplier.html) and [`ElevatorSimSupplier`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/simulation/ElevatorSimSupplier.html) apply 0 V to the simulated motor on every step. So a mechanism falls or coasts like an unpowered one, instead of holding its last voltage.

## Introspection

* **[`getMotorController()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getMotorController%28%29)** (returns `Object`): Returns the underlying vendor motor controller object.
* **[`getMotorControllerConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getMotorControllerConfig%28%29)** (returns `Object`): Returns the vendor-specific configuration object generated by YAMS.
* **[`getDCMotor()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getDCMotor%28%29)** (returns `DCMotor`): Returns the `DCMotor` model.
* **[`getMechanismDCMotor()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getMechanismDCMotor%28%29)** (returns `DCMotor`): Returns the `DCMotor` of every motor on the mechanism: [`getDCMotor()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getDCMotor%28%29) and each loosely coupled follower's, with a follower's torque given at this motor's rotor. The mechanism classes simulate it.

## Examples

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/advantage_kit/java/first/robot/subsystems/ArmSubsystem.java#L114-L147" %}

## See also

* [SmartMotorControllerConfig](smart-motor-controller-config.md)
* [SparkWrapper](spark-wrapper.md)
* [NovaWrapper](nova-wrapper.md)
* [A301Wrapper](a301-wrapper.md)
* [TalonFXWrapper](talonfx-wrapper.md)
* [BatterySim](../sensor/battery-sim.md)
* [C++ SmartMotorController](../../c++-reference/motor-controllers/smart-motor-controller.md)
