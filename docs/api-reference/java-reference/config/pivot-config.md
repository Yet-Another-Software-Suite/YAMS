# PivotConfig

**Package:** `yams.core.mechanisms.config`\
**Javadoc:** [`PivotConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html)

[`PivotConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html) configures a rotational mechanism in the XY plane (e.g., a turret or shooter hood). For mechanisms rotating in the XZ plane, use [ArmConfig](arm-config.md) instead.

All builder methods return the [`PivotConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html) instance for chaining.

See also: [Pivot](../mechanisms/pivot.md)

***

## Constructor

```java
PivotConfig()
PivotConfig(PivotConfig cfg)  // Copy constructor
PivotConfig clone()           // Deep copy
```

***

## Builder methods

> **All methods are optional.** Unlike [`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html), [`PivotConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html) has no simulation-required parameters: a pivot does not use arm length in its physics model.

| Method                                                        | Parameters                                             | Description                                                                                                                                                                         |
| ------------------------------------------------------------- | ------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`withHardLimits(Angle min, Angle max)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#withHardLimits%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)                        | `min`: lower bound, `max`: upper bound                 | Sets the physical rotation limits. The motor controller will not command positions outside these angles. Optional.                                                                  |
| [`withTelemetry(String name, TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29)    | `name`: NT key prefix, `verbosity`: `LOW`/`MID`/`HIGH` | Enables NetworkTables telemetry for this mechanism. Optional.                                                                                                                       |
| [`withSimColor(Color8Bit color)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#withSimColor%28org.wpilib.util.Color8Bit%29)                               | `color`: RGB color                                     | Sets the Mechanism2d visualization color. Defaults to orange if not set. Optional.                                                                                                  |
| [`withMechanismPositionConfig(MechanismPositionConfig config)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#withMechanismPositionConfig%28yams.core.mechanisms.config.MechanismPositionConfig%29) | `config`: position config                              | Where the mechanism is on the robot, for [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getPose3d%28%29), and the plane it moves in. See [MechanismPositionConfig](mechanism-position-config.md). Defaults to the XY plane. Optional. |

***

## Getters

| Method                         | Returns                        | Description                                                                     |
| ------------------------------ | ------------------------------ | ------------------------------------------------------------------------------- |
| [`getTelemetryName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#getTelemetryName%28%29)           | `Optional<String>`             | The configured NT prefix, or empty if telemetry is not set.                     |
| [`getTelemetryVerbosity()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#getTelemetryVerbosity%28%29)      | `Optional<TelemetryVerbosity>` | The configured verbosity, or empty.                                             |
| [`getLowerHardLimit()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#getLowerHardLimit%28%29)          | `Optional<Angle>`              | Lower hard limit angle, or empty if not set.                                    |
| [`getUpperHardLimit()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#getUpperHardLimit%28%29)          | `Optional<Angle>`              | Upper hard limit angle, or empty if not set.                                    |
| [`getSimColor()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#getSimColor%28%29)                | `Color8Bit`                    | The visualization color. Always returns a value; defaults to orange.            |
| [`getMechanismPositionConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/PivotConfig.html#getMechanismPositionConfig%28%29) | [`MechanismPositionConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/MechanismPositionConfig.html)      | The position/plane configuration. Always returns a value; defaults to XY plane. |

***

## Example

```java
PivotConfig config = new PivotConfig()
    .withHardLimits(Degrees.of(-180), Degrees.of(180))
    .withTelemetry("Turret", TelemetryVerbosity.MID);
```
