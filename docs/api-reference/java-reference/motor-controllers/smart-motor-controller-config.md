# SmartMotorControllerConfig

**Package:** `yams.commands2.config` (Commands v2) or `yams.commands3.config` (Commands v3)\
**Extends:** `yams.core.motorcontrollers.SmartMotorControllerConfig<T>`\
**Javadoc:** [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html) (Commands v2), [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SmartMotorControllerConfig.html) (Commands v3)

Configuration class for [SmartMotorController](smart-motor-controller.md). All builder methods return the [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html) instance for chaining. Pass the completed config to a [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) wrapper constructor.

Robot code imports the config from the command framework package it uses. Both classes extend the abstract `yams.core.motorcontrollers.SmartMotorControllerConfig<T>`, which holds every builder method on this page. They only differ in what the config is bound to: a `Subsystem` in Commands v2, a `Mechanism` in Commands v3. The binding is used to register the `Live Tuning` command.

{% tabs %}
{% tab title="Commands v2" %}
For example:

```java
import yams.commands2.config.SmartMotorControllerConfig;
```
{% endtab %}

{% tab title="Commands v3" %}
```java
import yams.commands3.config.SmartMotorControllerConfig;
```
{% endtab %}
{% endtabs %}

## Enums

### ControlMode

[`yams.core.motorcontrollers.enums.ControlMode`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/enums/ControlMode.html)

| Value         | Description                                                                     |
| ------------- | ------------------------------------------------------------------------------- |
| `OPEN_LOOP`   | Motor is driven directly by duty cycle or voltage. The onboard PID is not used. |
| `CLOSED_LOOP` | Motor uses the configured PID controller (onboard or YAMS software). Default.   |

### MotorMode

[`yams.core.motorcontrollers.enums.MotorMode`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/enums/MotorMode.html)

| Value   | Description                                       |
| ------- | ------------------------------------------------- |
| `BRAKE` | Motor actively resists motion when not commanded. |
| `COAST` | Motor freewheels when not commanded.              |

### TelemetryVerbosity

[`yams.core.telemetry.enums.TelemetryVerbosity`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/enums/TelemetryVerbosity.html)

| Value  | Description                                              |
| ------ | -------------------------------------------------------- |
| `LOW`  | Position and velocity only.                              |
| `MID`  | Adds current and voltage.                                |
| `HIGH` | Full state including temperature and feedforward values. |

## Constructors

{% tabs %}
{% tab title="Commands v2" %}
```java
SmartMotorControllerConfig()
SmartMotorControllerConfig(Subsystem subsystem)
```

The no-argument constructor is valid; call [`withSubsystem(Subsystem)`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html#withSubsystem%28org.wpilib.command2.Subsystem%29) before passing the config to a [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html).
{% endtab %}

{% tab title="Commands v3" %}
```java
SmartMotorControllerConfig()
SmartMotorControllerConfig(Mechanism mechanism)
```

`Mechanism` is `org.wpilib.command3.Mechanism`. The no-argument constructor is valid; call [`withMechanism(Mechanism)`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SmartMotorControllerConfig.html#withMechanism%28org.wpilib.command3.Mechanism%29) before passing the config to a [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html).
{% endtab %}
{% endtabs %}

## Builder methods: Motor settings

| Method                                          | Parameters      | Description                                                                                                  |
| ----------------------------------------------- | --------------- | ------------------------------------------------------------------------------------------------------------ |
| [`withMotorInverted(boolean inverted)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMotorInverted%28boolean%29)           | `inverted`      | Reverses motor output direction.                                                                             |
| [`withEncoderInverted(boolean inverted)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withEncoderInverted%28boolean%29)         | `inverted`      | Reverses the reported encoder direction.                                                                     |
| [`withExternalEncoderInverted(boolean inverted)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExternalEncoderInverted%28boolean%29) | `inverted`      | Reverses the external encoder reading direction.                                                             |
| [`withZeroPower(MotorMode mode)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withZeroPower%28yams.core.motorcontrollers.enums.MotorMode%29)                 | `mode`          | Sets coast or brake mode.                                                                                    |
| [`withStatorCurrentLimit(Current limit)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withStatorCurrentLimit%28org.wpilib.units.measure.Current%29)         | `limit`         | Maximum motor output current.                                                                                |
| [`withOutputCurrentLimit(Current stallCurrent)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withOutputCurrentLimit%28org.wpilib.units.measure.Current%29)  | `stallCurrent`  | Alias for `withStatorCurrentLimit`. Use when thinking in terms of output current rather than stator current. |
| [`withSupplyCurrentLimit(Current limit)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSupplyCurrentLimit%28org.wpilib.units.measure.Current%29)         | `limit`         | Maximum current drawn from the battery.                                                                      |
| [`withInputCurrentLimit(Current supplyCurrent)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withInputCurrentLimit%28org.wpilib.units.measure.Current%29)  | `supplyCurrent` | Alias for `withSupplyCurrentLimit`. Use when thinking in terms of input current rather than supply current.  |
| [`withVoltageCompensation(Voltage voltage)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withVoltageCompensation%28org.wpilib.units.measure.Voltage%29)      | `voltage`       | Enables voltage compensation; normalizes output to this battery voltage.                                     |
| [`withTemperatureCutoff(Temperature temp)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTemperatureCutoff%28org.wpilib.units.measure.Temperature%29)       | `temp`          | Disables motor output when temperature exceeds this value.                                                   |
| [`withOpenLoopRampRate(Time rate)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withOpenLoopRampRate%28org.wpilib.units.measure.Time%29)               | `rate`          | Time to ramp from 0 to full output in open loop mode.                                                        |
| [`withClosedLoopRampRate(Time rate)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopRampRate%28org.wpilib.units.measure.Time%29)             | `rate`          | Time to ramp from 0 to full output in closed loop mode.                                                      |
| [`withControlMode(ControlMode mode)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withControlMode%28yams.core.motorcontrollers.enums.ControlMode%29)             | `mode`          | Selects `OPEN_LOOP` or `CLOSED_LOOP`.                                                                        |
| [`withResetPreviousConfig(boolean reset)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withResetPreviousConfig%28boolean%29)        | `reset`         | When `true` (default), clears any previously burned configuration before applying this one.                  |

## Builder methods: Gearing and measurement

* **[`withGearing(MechanismGearing gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withGearing%28yams.core.gearing.MechanismGearing%29)** (`gearing`): Sets the motor-to-mechanism gear ratio. Affects all position and velocity scaling.
* **[`withGearing(double reductionRatio)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withGearing%28double%29)** (`ratio`): Shorthand for a single-stage reduction. A ratio of `3.0` means 3 motor rotations per mechanism rotation.
* **[`withMechanismCircumference(Distance circumference)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMechanismCircumference%28org.wpilib.units.measure.Distance%29)** (`circumference`): Converts rotational position/velocity to linear distance (for example, for an elevator or drive wheel).
* **[`withWheelRadius(Distance radius)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withWheelRadius%28org.wpilib.units.measure.Distance%29)** (`radius`): Sets circumference from wheel radius: `2π × radius`.
* **[`withWheelDiameter(Distance diameter)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withWheelDiameter%28org.wpilib.units.measure.Distance%29)** (`diameter`): Sets circumference from wheel diameter: `π × diameter`.
* **[`withDrumRadius(Distance radius)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withDrumRadius%28org.wpilib.units.measure.Distance%29)** (`radius`): Alias for `withWheelRadius`. Intended for elevator drums.
* **[`withDrumRadius(Distance chainPitch, int teeth)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withDrumRadius%28org.wpilib.units.measure.Distance,int%29)** (`chainPitch`, `teeth`): Computes radius from chain pitch and sprocket tooth count.
* **[`withCascadingElevatorStages(int stages)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withCascadingElevatorStages%28int%29)** (`stages`): Divides the configured gearing by `stages` to account for a cascading elevator.
* **[`withSoftLimits(Angle lower, Angle upper)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSoftLimits%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)** (`lower`, `upper`): Sets both mechanism soft limits. Lower must be less than upper.
* **[`withSoftLimits(Distance low, Distance high)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSoftLimits%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29)** (`low`, `high`): Sets soft limits in distance units. Requires `withMechanismCircumference`.
* **[`withExternalEncoderZeroOffset(Angle offset)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExternalEncoderZeroOffset%28org.wpilib.units.measure.Angle%29)** (`offset`): Applies a zero offset to the external encoder reading. Negative values are automatically wrapped. Read it back with [`getExternalEncoderZeroOffset()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#getExternalEncoderZeroOffset%28%29) (formerly `getZeroOffset()`).
* **[`withExternalEncoderZeroOffset(Distance distance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExternalEncoderZeroOffset%28org.wpilib.units.measure.Distance%29)** (`distance`): Zero offset in distance units. Requires `withMechanismCircumference`.
* **[`withWrapping(Angle min, Angle max)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withWrapping%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)** (`min`, `max`): Sets the wrapping range: one rotation an absolute external encoder reads, such as `Rotations.of(-0.5)` to `Rotations.of(0.5)` or `Rotations.of(0)` to `Rotations.of(1)`. The closed loop does not wrap, so it never takes the mechanism the other way round. Can be combined with soft limits. See [Wrapping](smart-motor-controller-config.md#wrapping).
* **[`withContinuousWrapping(Angle min, Angle max)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withContinuousWrapping%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)** (`min`, `max`): Sets the same wrapping range as `withWrapping`, and makes the closed loop take the shortest path to a setpoint, which can be the other way round. For a swerve azimuth or turret. Incompatible with soft limits (in either order) and distance-based mechanisms. Requires `withClosedLoopController` to be called first. See [Wrapping](smart-motor-controller-config.md#wrapping).
* **[`withClosedLoopTolerance(Angle tolerance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopTolerance%28org.wpilib.units.measure.Angle%29)** (`tolerance`): Sets the position tolerance for the PID controller.
* **[`withClosedLoopTolerance(Distance tolerance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopTolerance%28org.wpilib.units.measure.Distance%29)** (`tolerance`): Sets position tolerance in distance units. Requires [`withLinearClosedLoopController(true)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withLinearClosedLoopController%28boolean%29).
* **[`withFeedbackSynchronizationThreshold(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withFeedbackSynchronizationThreshold%28org.wpilib.units.measure.Angle%29)** (`angle`): Relative encoder is re-seeded from absolute encoder when drift exceeds this angle. Incompatible with distance-based mechanisms.

## Builder methods: Closed loop control

* **[`withClosedLoopController(double kP, double kI, double kD)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopController%28double,double,double%29)**: Sets position PID gains for SLOT\_0. Units: rotations in, volts out (meters in if linear).
* **[`withClosedLoopController(double kP, double kI, double kD, ClosedLoopControllerSlot slot)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopController%28double,double,double,yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot%29)**: Same as above for a specific slot.
* **[`withClosedLoopController(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopController%28org.wpilib.math.controller.PIDController%29)** (`controller`): Attaches an existing `PIDController` to SLOT\_0.
* **[`withClosedLoopController(PIDController controller, ClosedLoopControllerSlot slot)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopController%28org.wpilib.math.controller.PIDController,yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot%29)**: Same, for a specific slot.
* **[`withClosedLoopController(LQRController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopController%28yams.core.math.LQRController%29)** (`controller`): Replaces the PID with an [LQR controller](../math/lqr-controller.md). Clears all PID slots.
* **[`withClosedLoopControlPeriod(Time time)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopControlPeriod%28org.wpilib.units.measure.Time%29)** (`time`): Period of the software closed loop thread. Default: 20 ms.
* **[`withClosedLoopControlPeriod(Frequency freq)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopControlPeriod%28org.wpilib.units.measure.Frequency%29)** (`freq`): Sets the period from a frequency.
* **[`withClosedLoopControllerMaximumVoltage(Voltage volts)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withClosedLoopControllerMaximumVoltage%28org.wpilib.units.measure.Voltage%29)** (`volts`): Clamps the closed loop voltage output to ±`volts`.
* **[`withLinearClosedLoopController(boolean linear)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withLinearClosedLoopController%28boolean%29)** (`linear`): When `true`, the controller operates in meters instead of rotations.
* **[`withFeedforward(SimpleMotorFeedforward ff)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withFeedforward%28org.wpilib.math.controller.SimpleMotorFeedforward%29)** (`ff`): Attaches a `SimpleMotorFeedforward` (kS, kV, kA) to SLOT\_0.
* **[`withFeedforward(SimpleMotorFeedforward ff, ClosedLoopControllerSlot slot)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withFeedforward%28org.wpilib.math.controller.SimpleMotorFeedforward,yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot%29)**: Same, for a specific slot.
* **[`withFeedforward(ArmFeedforward ff)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withFeedforward%28org.wpilib.math.controller.ArmFeedforward%29)** (`ff`): Attaches an `ArmFeedforward` (kS, kG, kV, kA) to SLOT\_0. Feedforward is gravity-compensated as a function of angle.
* **[`withFeedforward(ArmFeedforward ff, ClosedLoopControllerSlot slot)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withFeedforward%28org.wpilib.math.controller.ArmFeedforward,yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot%29)**: Same, for a specific slot.
* **[`withFeedforward(ElevatorFeedforward ff)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withFeedforward%28org.wpilib.math.controller.ElevatorFeedforward%29)** (`ff`): Attaches an `ElevatorFeedforward` (kS, kG, kV, kA) to SLOT\_0. Enables linear closed loop mode.
* **[`withFeedforward(ElevatorFeedforward ff, ClosedLoopControllerSlot slot)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withFeedforward%28org.wpilib.math.controller.ElevatorFeedforward,yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot%29)**: Same, for a specific slot.
* **[`withExponentialProfile(ExponentialProfile.Constraints constraints)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExponentialProfile%28org.wpilib.math.trajectory.ExponentialProfile.Constraints%29)** (`constraints`): Enables an exponential motion profile.
* **[`withExponentialProfile(Voltage maxVolts, DCMotor motor, MomentOfInertia moi)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExponentialProfile%28org.wpilib.units.measure.Voltage,org.wpilib.math.system.DCMotor,org.wpilib.units.measure.MomentOfInertia%29)**: Derives exponential profile constraints from motor and MOI (single-jointed arm).
* **[`withExponentialProfile(Voltage maxVolts, DCMotor motor, Mass mass, Distance drumRadius)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExponentialProfile%28org.wpilib.units.measure.Voltage,org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Mass,org.wpilib.units.measure.Distance%29)**: Derives exponential profile constraints for an elevator. Enables linear mode.
* **[`withExponentialProfile(Voltage maxVolts, AngularVelocity maxVel, AngularAcceleration maxAccel)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExponentialProfile%28org.wpilib.units.measure.Voltage,org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.AngularAcceleration%29)**: Derives exponential profile constraints from velocity and acceleration bounds.
* **[`withTrapezoidalProfile(AngularVelocity maxVel, AngularAcceleration maxAccel)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTrapezoidalProfile%28org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.AngularAcceleration%29)**: Enables a trapezoidal motion profile for angular position control.
* **[`withTrapezoidalProfile(LinearVelocity maxVel, LinearAcceleration maxAccel)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTrapezoidalProfile%28org.wpilib.units.measure.LinearVelocity,org.wpilib.units.measure.LinearAcceleration%29)**: Trapezoidal profile for linear position control. Enables linear mode.
* **[`withTrapezoidalProfile(AngularAcceleration maxAccel, Velocity<AngularAccelerationUnit> maxJerk)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTrapezoidalProfile%28org.wpilib.units.measure.AngularAcceleration,org.wpilib.units.measure.Velocity%29)**: Trapezoidal profile for angular velocity control.
* **[`withTrapezoidalProfile(LinearAcceleration maxAccel, Velocity<LinearAccelerationUnit> maxJerk)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTrapezoidalProfile%28org.wpilib.units.measure.LinearAcceleration,org.wpilib.units.measure.Velocity%29)**: Trapezoidal profile for linear velocity control.
* **[`withVelocityTrapezoidalProfile(boolean enabled)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withVelocityTrapezoidalProfile%28boolean%29)** (`enabled`): Marks the trapezoidal profile as a velocity profile explicitly.
* **[`withTrapezoidalProfileConstraints(TrapezoidProfile.Constraints constraints)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTrapezoidalProfileConstraints%28org.wpilib.math.trajectory.TrapezoidProfile.Constraints%29)** (`constraints`): Sets trapezoidal constraints directly, in rotations or meters per second (per second squared for a velocity profile).
* **[`withProfile(TrapezoidProfile.Constraints profile)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withProfile%28org.wpilib.math.trajectory.ExponentialProfile.Constraints%29)** (`profile`): Sets a trapezoidal profile from raw constraints (rotations/s and rotations/s², or meters for a linear controller). Clears any exponential profile.
* **[`withProfile(ExponentialProfile.Constraints profile)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withProfile%28org.wpilib.math.trajectory.ExponentialProfile.Constraints%29)** (`profile`): Sets an exponential profile from raw constraints. Clears any trapezoidal profile.

{% hint style="info" %}
`withClosedLoopController` must be called before `withContinuousWrapping` or `withClosedLoopTolerance`. The PID controller must exist to configure those options. `withWrapping` does not need one.
{% endhint %}

## Builder methods: Simulation overrides

These methods set values used only when running in simulation. If no sim-specific value is set, the real-hardware value is used in simulation as well.

| Method                                                                                        | Parameters   | Description                                                                                                     |
| --------------------------------------------------------------------------------------------- | ------------ | --------------------------------------------------------------------------------------------------------------- |
| [`withSimClosedLoopController(double kP, double kI, double kD)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimClosedLoopController%28double,double,double%29)                                | N/A          | PID gains used only in simulation.                                                                              |
| [`withSimClosedLoopController(double kP, double kI, double kD, ClosedLoopControllerSlot slot)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimClosedLoopController%28double,double,double,yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot%29) | N/A          | Same, for a specific slot.                                                                                      |
| [`withSimClosedLoopController(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimClosedLoopController%28org.wpilib.math.controller.PIDController%29)                                       | `controller` | `PIDController` used only in simulation.                                                                        |
| [`withSimClosedLoopController(PIDController controller, ClosedLoopControllerSlot slot)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimClosedLoopController%28org.wpilib.math.controller.PIDController,yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot%29)        | N/A          | Same, for a specific slot.                                                                                      |
| [`withSimClosedLoopController(LQRController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimClosedLoopController%28yams.core.math.LQRController%29)                                       | `controller` | [LQR controller](../math/lqr-controller.md) used only in simulation.                                            |
| [`withSimFeedforward(ArmFeedforward ff)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimFeedforward%28org.wpilib.math.controller.ArmFeedforward%29)                                                       | `ff`         | Arm feedforward used only in simulation.                                                                        |
| [`withSimFeedforward(ElevatorFeedforward ff)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimFeedforward%28org.wpilib.math.controller.ElevatorFeedforward%29)                                                  | `ff`         | Elevator feedforward used only in simulation.                                                                   |
| [`withSimFeedforward(SimpleMotorFeedforward ff)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimFeedforward%28org.wpilib.math.controller.SimpleMotorFeedforward%29)                                               | `ff`         | Simple feedforward used only in simulation.                                                                     |
| [`withSimFeedforward(<feedforward> ff, ClosedLoopControllerSlot slot)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimFeedforward%28org.wpilib.math.controller.ArmFeedforward,yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot%29)                         | N/A          | Each `withSimFeedforward` overload also takes a slot.                                                           |
| [`withSimulationPeriod(Time time)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimulationPeriod%28org.wpilib.units.measure.Time%29)                                                             | `time`       | Period at which the simulated physics is stepped, independent of `withClosedLoopControlPeriod`. Default: 20 ms. |
| [`withSimStartingPosition(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimStartingPosition%28org.wpilib.units.measure.Angle%29)                                                        | `angle`      | Seeds the simulated encoder to this angle at startup (simulation only).                                         |
| [`withSimStartingPosition(Distance distance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSimStartingPosition%28org.wpilib.units.measure.Distance%29)                                                  | `distance`   | Seeds from a linear distance (simulation only).                                                                 |

## Builder methods: External encoder

* **[`withExternalEncoder(Object encoder)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExternalEncoder%28java.lang.Object%29)** (`encoder`): Attaches an external encoder. SPARK MAX/Flex: the SPARK's absolute encoder, the SPARK MAX alternate encoder, the SPARK Flex external encoder, or a REVLib `DetachedEncoder`. TalonFX/TalonFXS: a `CANcoder` or `CANdi`. Thrifty Nova: `FeedbackSensorType.ABS`, `FeedbackSensorType.QUAD` or a `CanEncoder` (see [NovaWrapper](nova-wrapper.md)). FIRST A301: the `A301` itself, for its absolute encoder (see [A301Wrapper](a301-wrapper.md)).
* **[`withExternalEncoderGearing(MechanismGearing gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExternalEncoderGearing%28yams.core.gearing.MechanismGearing%29)** (`gearing`): Gear ratio between the external encoder and the mechanism.
* **[`withExternalEncoderGearing(double reductionRatio)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withExternalEncoderGearing%28double%29)** (`reductionRatio`): Shorthand for a single reduction, for example, `3` for 3:1 or `0.5` for 1:2.
* **[`withUseExternalFeedbackEncoder(boolean use)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withUseExternalFeedbackEncoder%28boolean%29)** (`use`): When `true` (default), the external encoder is used as the PID feedback source.

## Wrapping

[`withWrapping(min, max)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withWrapping%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) and [`withContinuousWrapping(min, max)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withContinuousWrapping%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) both set the range an absolute external encoder reads, one rotation from `min` up to `max`. Only `withContinuousWrapping` makes the closed loop wrap (PID continuous input, Talon `ClosedLoopGeneral.ContinuousWrap`, SPARK position wrapping, Nova `absWrapping`). Use `withWrapping` on an arm whose encoder must read across zero, and `withContinuousWrapping` on a mechanism that can turn all the way round.

For example:

```java
// Arm: the encoder reads [-0.5, 0.5) rotations, soft limits still apply
.withWrapping(Rotations.of(-0.5), Rotations.of(0.5))
.withSoftLimits(Degrees.of(-30), Degrees.of(100))

// Turret or swerve azimuth: the closed loop takes the shortest path
.withClosedLoopController(4, 0, 0)
.withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
```

Each vendor limits the range an absolute encoder can read; any other range throws [`SmartMotorControllerConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SmartMotorControllerConfigurationException.html) when the config is applied:

* **`CANcoder`, `CANdi` PWM**
  * Accepted wrapping range: A maximum from 0 to 1 rotation, sent as the encoder's `AbsoluteSensorDiscontinuityPoint`.
  * Without wrapping: The encoder's own range.
* **`SparkAbsoluteEncoder`**
  * Accepted wrapping range: One rotation from \[-1, 0) to \[0, 1). REVLib's range offset is the middle of the range, `(min + max) / 2`.
  * Without wrapping: \[0, 1)
* **REVLib `DetachedEncoder`**
  * Accepted wrapping range: \[-0.5, 0.5) (zero centered) or \[0, 1).
  * Without wrapping: \[0, 1)
* **Thrifty Nova `ABS` or `CanEncoder`**
  * Accepted wrapping range: Any range. For the absolute encoder closing the loop, \[0, 1), or any range with continuous wrapping and 1:1 external encoder gearing, runs on the Nova; any other range on the SystemCore.
  * Without wrapping: \[0, 1)
* **FIRST A301 absolute encoder**
  * Accepted wrapping range: Any range, applied by the wrapper.
  * Without wrapping: \[0, 1)

Getters:

* [`getWrappingMax()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#getWrappingMax%28%29) and [`getWrappingMin()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#getWrappingMin%28%29) (formerly `getContinuousWrapping()` and `getContinuousWrappingMin()`) return the range, or empty without wrapping.
* [`isWrappingContinuous()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#isWrappingContinuous%28%29) says whether the closed loop wraps. It throws [`SmartMotorControllerConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SmartMotorControllerConfigurationException.html) if continuous wrapping and soft limits are both set.
* [`getContinuousWrappingSetpoint(setpoint, current)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#getContinuousWrappingSetpoint%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) returns the setpoint unchanged, unless the wrapping is continuous.

{% hint style="info" %}
`withExternalEncoderDiscontinuityPoint` is removed. Replace `.withExternalEncoderDiscontinuityPoint(Rotations.of(0.5))` with `.withWrapping(Rotations.of(-0.5), Rotations.of(0.5))`, and `Rotations.of(1)` with `.withWrapping(Rotations.of(0), Rotations.of(1))`.
{% endhint %}

## Builder methods: Simulation model

| Method                                            | Parameters       | Description                                                                         |
| ------------------------------------------------- | ---------------- | ----------------------------------------------------------------------------------- |
| [`withMomentOfInertia(Distance length, Mass mass)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMomentOfInertia%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Mass%29) | `length`, `mass` | Estimates MOI for simulation using `SingleJointedArmSim.estimateMOI(length, mass)`. |
| [`withMomentOfInertia(MomentOfInertia moi)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMomentOfInertia%28org.wpilib.units.measure.MomentOfInertia%29)        | `moi`            | Sets MOI directly.                                                                  |
| [`withStartingPosition(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withStartingPosition%28org.wpilib.units.measure.Angle%29)               | `angle`          | Seeds the encoder to this angle at startup (real hardware and simulation).          |
| [`withStartingPosition(Distance distance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withStartingPosition%28org.wpilib.units.measure.Distance%29)         | `distance`       | Seeds from a linear distance.                                                       |

## Builder methods: Subsystem/Mechanism & telemetry

* **[`withSubsystem(Subsystem subsystem)`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html#withSubsystem%28org.wpilib.command2.Subsystem%29)** (`subsystem`): Commands v2 only. Associates this motor with a WPILib `Subsystem`. Must be called exactly once if not provided in the constructor.
* **[`withMechanism(Mechanism mechanism)`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SmartMotorControllerConfig.html#withMechanism%28org.wpilib.command3.Mechanism%29)** (`mechanism`): Commands v3 only. Associates this motor with a Commands v3 `Mechanism`. Must be called exactly once if not provided in the constructor.
* **[`withTelemetry(String name, TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29)**: Enables NetworkTables telemetry. Publishes under `Mechanisms/<name>`.
* **[`withTelemetry(TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTelemetry%28yams.core.telemetry.enums.TelemetryVerbosity%29)** (`verbosity`): Enables telemetry with the default name `"motor"`.
* **[`withTelemetry(String name, SmartMotorControllerTelemetryConfig telemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SmartMotorControllerTelemetryConfig%29)**: Enables telemetry with a custom field selection. Sets the verbosity to `HIGH`.
* **[`setupLiveTuning()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#setupLiveTuning%28%29)**: Registers the `Live Tuning` command for the motor controller this config is attached to, on the config's `Subsystem` (v2) or `Mechanism` (v3). Called automatically at `TelemetryVerbosity.HIGH`; call it yourself to opt in at other verbosities. Returns `void`.
* **[`withFollowers(Pair<Object, Boolean>... followers)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withFollowers%28org.wpilib.util.Pair...%29)** (`followers`): Adds native follower motors (varargs). Each `Pair` contains the vendor motor controller object and an inversion boolean relative to the leader. Followers must be the same vendor as the leader. An A301 is followed by [`A301Wrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/A301Wrapper.html)s instead (see [A301Wrapper](a301-wrapper.md#several-a301s-on-one-mechanism)).
* **[`withLooselyCoupledFollowers(SmartMotorController... followers)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withLooselyCoupledFollowers%28yams.core.motorcontrollers.SmartMotorController...%29)** (`followers`): adds [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) followers on separate shafts, each with its own config and closed loop.
  * They're sent the leader's position and velocity setpoints, and live tuning changes. They aren't sent its configuration, other duty cycles or voltages, or `setEncoderPosition`.
  * Stopping the leader's closed loop (as a mechanism does before driving it at a duty cycle or voltage) stops theirs and sets them to a duty cycle of 0. Starting it starts theirs.
  * Call [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#updateTelemetry%28%29) on each follower yourself.
  * In a mechanism class, such as an [`Arm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html), the followers are simulated with the leader (from its [`getMechanismDCMotor()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getMechanismDCMotor%28%29), with each motor controller's own output), and the mechanism iterates them. Without one, call [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#simIterate%28%29) on each follower too. See [Simulation](smart-motor-controller.md#simulation).
* **[`withVendorConfig(Object vendorConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withVendorConfig%28java.lang.Object%29)** (`vendorConfig`): Provides a vendor-specific base configuration. YAMS options applied through this class always take precedence and overwrite it.
* **[`withVendorControlRequest(Object vendorControlRequest)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withVendorControlRequest%28java.lang.Object%29)** (`vendorControlRequest`): Provides a vendor-specific control request object that overrides YAMS default control requests for velocity and position.

## Feedforward conversion

* **[`convertToVoltage(DCMotor motor, Force force)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#convertToVoltage%28org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Force%29)** (returns `Voltage`): Converts a feedforward `Force` applied at the mechanism into the motor voltage that produces it (the resistive drop of the matching current), using the configured `withGearing`/`withMechanismCircumference`. It does not include the back-EMF of the commanded speed, because it is added on top of a velocity feedforward that already covers that. Used for voltage-mode closed loop control.
* **[`convertToCurrent(DCMotor motor, Force force)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#convertToCurrent%28org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Force%29)** (returns `Current`): Same conversion, but returns the equivalent motor current instead of voltage. Used for torque-current-mode closed loop control (for example, TorqueCurrentFOC).

These back [`SmartMotorController.setVelocity(velocity, Force feedforwardForce)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setVelocity%28org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.Force%29) (see [SmartMotorController](smart-motor-controller.md#control)). A [`SwerveModule`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html)'s drive motor uses them to turn a PathPlanner setpoint generator's per-wheel `Force` into the right feedforward for whichever control mode that motor is using.

{% hint style="warning" %}
Both methods throw [`SmartMotorControllerConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SmartMotorControllerConfigurationException.html) if no mechanism circumference was configured with [`withMechanismCircumference(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMechanismCircumference%28org.wpilib.units.measure.Distance%29) (or [`withWheelRadius(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withWheelRadius%28org.wpilib.units.measure.Distance%29)/[`withWheelDiameter(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withWheelDiameter%28org.wpilib.units.measure.Distance%29)), including for a `Force` of exactly zero.
{% endhint %}

## See also

* [SmartMotorController](smart-motor-controller.md)
* [SparkWrapper](spark-wrapper.md)
* [NovaWrapper](nova-wrapper.md)
* [A301Wrapper](a301-wrapper.md)
* [TalonFXWrapper](talonfx-wrapper.md)
