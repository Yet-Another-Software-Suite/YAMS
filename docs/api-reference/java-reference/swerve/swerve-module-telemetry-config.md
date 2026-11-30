# SwerveModuleTelemetryConfig

**Package:** `yams.core.telemetry`\
**Javadoc:** [`SwerveModuleTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html)

Chooses what a [SwerveModule](swerve-module.md) publishes, and where. Every field is **off by default**: turn fields on with [`withTelemetryVerbosity(...)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#withTelemetryVerbosity%28yams.core.telemetry.enums.TelemetryVerbosity%29) or one at a time with the `with*()` methods below. Pass the config to [`SwerveModuleConfig`](swerve-module-config.md)`.withTelemetry(String name, SwerveModuleTelemetryConfig config)`.

The module publishes under its drive's table, at `NT:/Mechanisms/<drive name>/modules/<module name>`. The drive sets that up, so a module's telemetry appears once its drive is created. The drive itself has [SwerveDriveTelemetryConfig](swerve-drive-telemetry-config.md), and the module's drive and azimuth motors each have their own [SmartMotorControllerTelemetryConfig](../motor-controllers/smart-motor-controller-telemetry-config.md).

## Constructors

```java
SwerveModuleTelemetryConfig()
SwerveModuleTelemetryConfig(TelemetryVerbosity verbosity)   // same as new SwerveModuleTelemetryConfig().withTelemetryVerbosity(verbosity)
```

## Verbosity presets

| Level         | Fields turned on                                                           |
| ------------- | -------------------------------------------------------------------------- |
| `LOW`, `MID`  | The absolute encoder's raw angle, which is what finding the offset needs.  |
| `HIGH`        | The absolute encoder's angle and the module's state.                       |

## Builder methods

| Method                                                 | Key       | Description                                                                                         |
| ------------------------------------------------------ | --------- | --------------------------------------------------------------------------------------------------- |
| [`withAbsoluteEncoder()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#withAbsoluteEncoder%28%29)                                | `encoder` | The absolute encoder's angle in degrees, raw, with no offset: with the wheel forward, it is the offset. |
| [`withState()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#withState%28%29)                                          | `state`   | The module's measured speed and angle, a `SwerveModuleVelocity`.                                     |
| [`withDataLogName(String dataLogName)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#withDataLogName%28java.lang.String%29)                  |           | Records the module's telemetry to a DataLog entry with this name.                                   |
| [`withNetworkTables(boolean NT4Telemetry)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#withNetworkTables%28boolean%29)              |           | Turns NetworkTables publishing on or off. On by default.                                            |
| [`withoutNetworkTables()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#withoutNetworkTables%28%29)                               |           | Turns NetworkTables publishing off.                                                                 |
| [`withTelemetryVerbosity(TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#withTelemetryVerbosity%28yams.core.telemetry.enums.TelemetryVerbosity%29) |           | Turns on a verbosity level's fields, as above.                                                      |
| [`withCustom(field, boolean value)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#withCustom%28yams.core.telemetry.SwerveModuleTelemetry.DoubleTelemetryField,boolean%29)                     |           | Turns a `SwerveModuleTelemetry.DoubleTelemetryField` (`AbsoluteEncoder`) or `SwerveModuleTelemetry.StructTelemetryField` (`State`), or an array of either, on or off. |

## Getters

| Method              | Returns            | Description                                  |
| ------------------- | ------------------ | -------------------------------------------- |
| [`getDataLogName()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#getDataLogName%28%29)  | `Optional<String>` | The DataLog entry name, if set.              |
| [`getNT4Enabled()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#getNT4Enabled%28%29)   | `boolean`          | Whether the telemetry goes to NetworkTables. |

The module reads the fields with [`getDoubleFields()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#getDoubleFields%28%29) and [`getStructFields()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#getStructFields%28%29). Robot code doesn't need them.

## Example

```java
SwerveModuleTelemetryConfig telemetryConfig = new SwerveModuleTelemetryConfig(TelemetryVerbosity.HIGH)
    .withDataLogName("swerve/modules/frontleft");

SwerveModuleConfig moduleConfig = new SwerveModuleConfig(driveMotor, azimuthMotor)
    .withAbsoluteEncoder(encoder.getAbsolutePosition().asSupplier())
    .withLocation(Meters.of(0.3), Meters.of(0.3))
    .withTelemetry("frontleft", telemetryConfig);
```

## Related pages

* [SwerveDriveTelemetryConfig](swerve-drive-telemetry-config.md)
* [SwerveModuleConfig](swerve-module-config.md)
* [Telemetry and tuning](https://yams.yassrobotics.com/documentation/understanding/swerve-drive/telemetry-and-tuning#module-telemetry)
