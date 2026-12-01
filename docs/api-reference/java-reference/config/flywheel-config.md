# FlyWheelConfig

**Package:** `yams.core.mechanisms.config`\
**Javadoc:** [`FlyWheelConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html)

[`FlyWheelConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html) configures a velocity-controlled spinning mechanism: shooters, and also intakes, rollers, feeders and indexers (even when driven open loop).

All builder methods return the [`FlyWheelConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html) instance for chaining.

See also: [FlyWheel](../mechanisms/flywheel.md)

{% hint style="info" %}
**Simulation Note:** Moment of inertia is not configured on [`FlyWheelConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html). Set it via [`SmartMotorControllerConfig.withMomentOfInertia(Distance length, Mass mass)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMomentOfInertia%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Mass%29).
{% endhint %}

***

## Constructor

```java
FlyWheelConfig()
FlyWheelConfig clone()  // Deep copy
```

***

## Builder methods

| Method                                                        | Parameters                                             | Description                                                                                                                                               |
| ------------------------------------------------------------- | ------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`withDiameter(Distance diameter)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#withDiameter%28org.wpilib.units.measure.Distance%29)                             | `diameter`: wheel/roller outer diameter                | Wheel size used for angular-to-linear velocity conversion (`getLinearVelocity`, `getAngularVelocity`) and the visualization.                              |
| [`withSpeedometerSimulation(AngularVelocity maxVelocity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#withSpeedometerSimulation%28org.wpilib.units.measure.AngularVelocity%29)      | `maxVelocity`: maximum simulated velocity              | Enables a simulated speedometer gauge capped at `maxVelocity`.                                                                                            |
| [`withSpeedometerSimulation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#withSpeedometerSimulation%28%29)                                 | _(none)_                                               | Enables the speedometer with the previously configured max velocity. Throws a [`FlyWheelConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/FlyWheelConfigurationException.html) if max velocity was not set first.         |
| [`disableSpeedometerSimulation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#disableSpeedometerSimulation%28%29)                              | _(none)_                                               | Disables the speedometer simulation.                                                                                                                      |
| [`withSimColor(Color8Bit color)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#withSimColor%28org.wpilib.util.Color8Bit%29)                               | `color`: RGB color                                     | Sets the Mechanism2d visualization color. Optional; defaults to orange.                                                                                   |
| [`withMechanismPositionConfig(MechanismPositionConfig config)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#withMechanismPositionConfig%28yams.core.mechanisms.config.MechanismPositionConfig%29) | `config`: position config                              | Where the mechanism is on the robot, for [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getPose3d%28%29), and the plane it moves in. See [MechanismPositionConfig](mechanism-position-config.md). Optional. |
| [`withTelemetry(String name, TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29)    | `name`: NT key prefix, `verbosity`: `LOW`/`MID`/`HIGH` | Enables NetworkTables telemetry for this mechanism. Optional.                                                                                             |

***

## Getters

| Method                                        | Returns                        | Description                                                                  |
| --------------------------------------------- | ------------------------------ | ---------------------------------------------------------------------------- |
| [`getTelemetryName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#getTelemetryName%28%29)                          | `Optional<String>`             | The configured NT prefix, or empty if telemetry is not set.                  |
| [`getTelemetryVerbosity()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#getTelemetryVerbosity%28%29)                     | `Optional<TelemetryVerbosity>` | The configured verbosity, or empty.                                          |
| [`getDiameter()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#getDiameter%28%29)                               | `Optional<Distance>`           | The wheel diameter, or empty if not configured.                              |
| [`getCircumference()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#getCircumference%28%29)                          | `Distance`                     | The wheel circumference. Requires `withDiameter`.                            |
| [`getLinearVelocity(AngularVelocity velocity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#getLinearVelocity%28org.wpilib.units.measure.AngularVelocity%29) | `LinearVelocity`               | Converts a wheel angular velocity to surface speed. Requires `withDiameter`. |
| [`getAngularVelocity(LinearVelocity velocity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#getAngularVelocity%28org.wpilib.units.measure.LinearVelocity%29) | `AngularVelocity`              | Converts a surface speed to wheel angular velocity. Requires `withDiameter`. |
| [`isUsingSpeedometerSimulation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#isUsingSpeedometerSimulation%28%29)              | `boolean`                      | Whether the speedometer simulation is enabled.                               |
| [`getSpeedometerMaxVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#getSpeedometerMaxVelocity%28%29)                 | `Optional<AngularVelocity>`    | The speedometer maximum velocity, or empty.                                  |
| [`getSimColor()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#getSimColor%28%29)                               | `Color8Bit`                    | The visualization color. Defaults to orange.                                 |
| [`getMechanismPositionConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/FlyWheelConfig.html#getMechanismPositionConfig%28%29)                | [`MechanismPositionConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/MechanismPositionConfig.html)      | The position/plane configuration.                                            |

***

## Example

```java
FlyWheelConfig config = new FlyWheelConfig()
    .withDiameter(Inches.of(4))
    .withSpeedometerSimulation(RPM.of(6000))
    .withTelemetry("Shooter", TelemetryVerbosity.HIGH);
```

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/ShooterSubsystem.java#L49-L53" %}
