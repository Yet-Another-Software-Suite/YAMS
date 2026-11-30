# SwerveDriveTelemetryConfig

**Package:** `yams.core.telemetry`\
**Javadoc:** [`SwerveDriveTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html)

Chooses what a [SwerveDrive](swerve-drive.md) publishes, and where. Every field is **off by default**: turn fields on with [`withTelemetryVerbosity(...)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withTelemetryVerbosity%28yams.core.telemetry.enums.TelemetryVerbosity%29) or one at a time with the `with*()` methods below. Pass the config to [`SwerveDriveConfig`](swerve-drive-config.md)`.withTelemetry(String name, SwerveDriveTelemetryConfig config)`.

For most robots, [`SwerveDriveConfig.withTelemetry(String name, TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29) is enough. Use this config to choose fields yourself, turn the tuning keys off, or send the telemetry to a DataLog instead of NetworkTables. The drive's modules have their own [SwerveModuleTelemetryConfig](swerve-module-telemetry-config.md), and each drive and azimuth motor its own [SmartMotorControllerTelemetryConfig](../motor-controllers/smart-motor-controller-telemetry-config.md).

The drive publishes under `NT:/Mechanisms/<name>`, and its tunable keys under `NT:/Tuning/<name>`. [Telemetry and tuning](https://yams.yassrobotics.com/documentation/understanding/swerve-drive/telemetry-and-tuning) shows the tree and explains the fields.

## Constructors

```java
SwerveDriveTelemetryConfig()
SwerveDriveTelemetryConfig(TelemetryVerbosity verbosity)   // same as new SwerveDriveTelemetryConfig().withTelemetryVerbosity(verbosity)
```

## Verbosity presets

[`withTelemetryVerbosity(TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withTelemetryVerbosity%28yams.core.telemetry.enums.TelemetryVerbosity%29) turns on every field of a level and the levels below it.

| Level  | Fields turned on                                                                                                                                                                                                                         |
| ------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `LOW`  | Pose, rotation from odometry, gyro rotation, current and desired module states, maximum module velocity, current and desired robot relative chassis speeds. Everything a dashboard's swerve drive widget needs.                         |
| `MID`  | Everything in `LOW`, plus the field relative chassis speeds.                                                                                                                                                                             |
| `HIGH` | Everything in `MID`, plus the tunable keys: the auto-align translation and rotation gains, target pose and enable, and the shared drive and azimuth motor gains, setpoints, voltages and enables used by live tuning.                    |

The auto-align gains are only published for a controller the drive has, and the target pose and enable only when it has both. The maximum module velocity is only published when the drive has one. The tunable keys start at the drive's configured values, not `0`.

## Builder methods: output channels

| Method                                                 | Description                                                                                          |
| ------------------------------------------------------ | ---------------------------------------------------------------------------------------------------- |
| [`withDataLogName(String dataLogName)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withDataLogName%28java.lang.String%29)                  | Records the drive's telemetry to a DataLog entry with this name.                                     |
| [`withNetworkTables(boolean NT4Telemetry)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withNetworkTables%28boolean%29)              | Turns NetworkTables publishing on or off. On by default.                                             |
| [`withoutNetworkTables()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withoutNetworkTables%28%29)                               | Turns NetworkTables publishing off, such as during a competition match, when a DataLog is enough.    |
| [`withTelemetryVerbosity(TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withTelemetryVerbosity%28yams.core.telemetry.enums.TelemetryVerbosity%29) | Turns on a verbosity level's fields, as above.                                                       |

## Builder methods: fields

| Method                                      | Key               | What it publishes                                                                                              |
| ------------------------------------------- | ----------------- | -------------------------------------------------------------------------------------------------------------- |
| [`withPose()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withPose%28%29)                                | `pose`            | The estimated pose, a `Pose2d`.                                                                                |
| [`withRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withRotation%28%29)                            | `rotation`        | The robot's rotation from odometry, which turns field relative speeds into module states, a `Rotation2d`.      |
| [`withGyro()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withGyro%28%29)                                | `gyro`            | The gyro's rotation, a `Rotation2d`.                                                                           |
| [`withMaximumModuleVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withMaximumModuleVelocity%28%29)               | `maxModuleVelocity` | The maximum module speed in meters per second, so a dashboard can scale its arrows. Only when the drive has one. |
| [`withCurrentRobotRelativeChassisSpeeds()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withCurrentRobotRelativeChassisSpeeds%28%29)   | `chassis/current` | The measured robot relative speeds, a `ChassisVelocities`.                                                     |
| [`withDesiredRobotRelativeChassisSpeeds()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withDesiredRobotRelativeChassisSpeeds%28%29)   | `chassis/desired` | The robot relative speeds last asked for.                                                                      |
| [`withFieldRelativeChassisSpeeds()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withFieldRelativeChassisSpeeds%28%29)          | `chassis/field`   | The measured field relative speeds.                                                                            |
| [`withCurrentModuleStates()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withCurrentModuleStates%28%29)                 | `states/current`  | Every module's measured speed and angle, a `SwerveModuleVelocity[]`.                                           |
| [`withDesiredModuleStates()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withDesiredModuleStates%28%29)                 | `states/desired`  | Every module's speed and angle last asked for.                                                                 |

## Builder methods: custom fields

[`withCustom(field, boolean value)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#withCustom%28yams.core.telemetry.SwerveDriveTelemetry.BooleanTelemetryField,boolean%29) turns any field on (`true`) or off (`false`), including the tunable keys, which have no method of their own. It takes one field or an array of them, of any of the [`SwerveDriveTelemetry`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetry.html) field enums:

| Enum                                         | Fields                                                                                                                                                                                                                                                                                                                                                              |
| -------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `SwerveDriveTelemetry.StructTelemetryField`      | `Pose`, `Rotation`, `Gyro`, `CurrentRobotRelativeChassisSpeeds`, `DesiredRobotRelativeChassisSpeeds`, `FieldRelativeChassisSpeeds`, `TargetPose`                                                                                                                                                                                                                  |
| `SwerveDriveTelemetry.StructArrayTelemetryField` | `CurrentModuleStates`, `DesiredModuleStates`                                                                                                                                                                                                                                                                                                                      |
| `SwerveDriveTelemetry.DoubleTelemetryField`      | `MaximumModuleVelocity`, `TranslationP`, `TranslationI`, `TranslationD`, `RotationP`, `RotationI`, `RotationD`, `AutoAlignPoseX`, `AutoAlignPoseY`, `AutoAlignPoseRotation`, `ModulesDriveP`, `ModulesDriveI`, `ModulesDriveD`, `ModulesDriveKs`, `ModulesDriveKv`, `ModulesDriveKa`, `ModulesDriveVelocity`, `ModulesDriveVoltage`, `ModulesAzimuthP`, `ModulesAzimuthI`, `ModulesAzimuthD`, `ModulesAzimuthKs`, `ModulesAzimuthKv`, `ModulesAzimuthKa`, `ModulesAzimuthAngle`, `ModulesAzimuthVoltage` |
| `SwerveDriveTelemetry.BooleanTelemetryField`     | `AutoAlignEnabled`, `ModulesDriveTuningEnabled`, `ModulesDriveInPlace`, `ModulesDriveVoltageEnabled`, `ModulesAzimuthTuningEnabled`, `ModulesAzimuthVoltageEnabled`                                                                                                                                                                                              |

## Getters

| Method                   | Returns            | Description                                    |
| ------------------------ | ------------------ | ---------------------------------------------- |
| [`getDataLogName()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#getDataLogName%28%29)       | `Optional<String>` | The DataLog entry name, if set.                |
| [`getNT4Enabled()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#getNT4Enabled%28%29)        | `boolean`          | Whether the telemetry goes to NetworkTables.   |

The drive reads the fields with [`getStructFields()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#getStructFields%28%29), [`getStructArrayFields()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#getStructArrayFields%28%29), [`getDoubleFields(SwerveDrive drive)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#getDoubleFields%28yams.core.mechanisms.swerve.SwerveDrive%29) and [`getBoolFields()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#getBoolFields%28%29). Robot code doesn't need them.

## Example

```java
SwerveDriveTelemetryConfig telemetryConfig = new SwerveDriveTelemetryConfig(TelemetryVerbosity.HIGH)
    // HIGH turns on auto-align tuning; turn it back off.
    .withCustom(SwerveDriveTelemetry.BooleanTelemetryField.AutoAlignEnabled, false)
    // In a match, record to a DataLog instead of NetworkTables.
    .withoutNetworkTables()
    .withDataLogName("swerve");

SwerveDriveConfig config = new SwerveDriveConfig(this, frontLeft, frontRight, backLeft, backRight)
    .withGyro(gyro::getRotation3d)
    .withTelemetry("swerve", telemetryConfig);
```

## Related pages

* [SwerveModuleTelemetryConfig](swerve-module-telemetry-config.md)
* [SwerveDriveConfig](swerve-drive-config.md)
* [SmartMotorControllerTelemetryConfig](../motor-controllers/smart-motor-controller-telemetry-config.md)
* [Telemetry and tuning](https://yams.yassrobotics.com/documentation/understanding/swerve-drive/telemetry-and-tuning)
* [Tune a swerve drive](https://yams.yassrobotics.com/documentation/how-to-tuning/live-tuning/swerve-drive)
