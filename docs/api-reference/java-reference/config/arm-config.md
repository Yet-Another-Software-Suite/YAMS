# ArmConfig

**Package:** `yams.core.mechanisms.config`\
**Javadoc:** [`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html)

[`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html) configures a single-jointed arm mechanism. All builder methods return the [`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html) instance for chaining.

See also: [Arm](../mechanisms/arm.md)

***

## Constructor

```java
ArmConfig()
ArmConfig clone()  // Deep copy
```

***

## Builder methods

> **Required for simulation:** [`withLength()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#withLength%28org.wpilib.units.measure.Distance%29) and [`withHardLimits()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#withHardLimits%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) must be set; [`Arm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html) throws [`ArmConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ArmConfigurationException.html) in simulation without them. All other methods are optional.
>
> The moment of inertia and starting position are no longer part of [`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html). Set them on the motor controller config with [`SmartMotorControllerConfig.withMomentOfInertia(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMomentOfInertia%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Mass%29) and [`SmartMotorControllerConfig.withStartingPosition(Angle)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withStartingPosition%28org.wpilib.units.measure.Angle%29).

| Method                                                        | Parameters                                             | Description                                                                                                                                                                                                                        |
| ------------------------------------------------------------- | ------------------------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`withLength(Distance distance)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#withLength%28org.wpilib.units.measure.Distance%29)                               | `distance`: arm link length                            | **Required for simulation.** Sets the physical length of the arm link. Used by `SingleJointedArmSim`. Without this, the physics simulation cannot model the arm.                                                                   |
| [`withHardLimits(Angle min, Angle max)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#withHardLimits%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)                        | `min`: lower bound, `max`: upper bound                 | **Required for simulation.** Sets the physical rotation limits used by `SingleJointedArmSim` and the Mechanism2d visualization. For limits enforced by the motor controller, use [`SmartMotorControllerConfig.withSoftLimits(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSoftLimits%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29). |
| [`withTelemetry(String name, TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29)    | `name`: NT key prefix, `verbosity`: `LOW`/`MID`/`HIGH` | Enables NetworkTables telemetry for this mechanism. Optional.                                                                                                                                                                      |
| [`withSimColor(Color8Bit color)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#withSimColor%28org.wpilib.util.Color8Bit%29)                               | `color`: RGB color                                     | Sets the Mechanism2d visualization color. Defaults to orange if not set. Optional.                                                                                                                                                 |
| [`withMechanismPositionConfig(MechanismPositionConfig config)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#withMechanismPositionConfig%28yams.core.mechanisms.config.MechanismPositionConfig%29) | `config`: position config                              | Where the mechanism is on the robot, for [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getPose3d%28%29), and the plane it moves in. See [MechanismPositionConfig](mechanism-position-config.md). Optional.                                                                          |

***

## Getters

| Method                         | Returns                        | Description                                                          |
| ------------------------------ | ------------------------------ | -------------------------------------------------------------------- |
| [`getTelemetryName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#getTelemetryName%28%29)           | `Optional<String>`             | The configured NT prefix, or empty if telemetry is not set.          |
| [`getTelemetryVerbosity()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#getTelemetryVerbosity%28%29)      | `Optional<TelemetryVerbosity>` | The configured verbosity, or empty.                                  |
| [`getLength()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#getLength%28%29)                  | `Optional<Distance>`           | The arm length, or empty if not configured.                          |
| [`getLowerHardLimit()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#getLowerHardLimit%28%29)          | `Optional<Angle>`              | Lower hard limit angle, or empty.                                    |
| [`getUpperHardLimit()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#getUpperHardLimit%28%29)          | `Optional<Angle>`              | Upper hard limit angle, or empty.                                    |
| [`getSimColor()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#getSimColor%28%29)                | `Color8Bit`                    | The visualization color. Always returns a value; defaults to orange. |
| [`getMechanismPositionConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html#getMechanismPositionConfig%28%29) | [`MechanismPositionConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/MechanismPositionConfig.html)      | The position/plane configuration.                                    |

***

## Example

```java
ArmConfig config = new ArmConfig()
    .withLength(Meters.of(0.6))
    .withHardLimits(Degrees.of(-90), Degrees.of(90))
    .withTelemetry("Arm", TelemetryVerbosity.HIGH);
```
