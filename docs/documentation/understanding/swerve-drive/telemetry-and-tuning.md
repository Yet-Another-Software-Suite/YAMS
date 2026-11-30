---
icon: chart-line
---

# Telemetry and tuning

A [`SwerveDrive`](./) publishes its pose, speeds and module states for dashboards, and at `HIGH` verbosity the keys to tune it live. Each module publishes its own fields under the drive's table. [Telemetry](../telemetry.md) explains how verbosity and struct fields work across YAMS.

## Drive telemetry

Like every other mechanism, [`SwerveDriveConfig.withTelemetry(name, TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29) picks a preset bundle of fields to publish. `LOW` publishes everything a dashboard's swerve drive widget needs: the pose, the robot's rotation from odometry, the gyro's rotation, the current and desired chassis speeds and module states, and the modules' maximum speed. `MID` adds the field-relative chassis speeds, and `HIGH` the tuning keys. Each level includes everything the level below it publishes. Whenever NetworkTables output is on, `.type` reads `SwerveDrive`, so a dashboard can recognize the drive's table.

```java
config.withTelemetry("swerve", TelemetryVerbosity.HIGH);
```

| Field                                      | NetworkTables key                   | `LOW` | `MID` | `HIGH` |
| ------------------------------------------ | ----------------------------------- | :---: | :---: | :----: |
| Pose                                       | `pose`                              |   ✓   |   ✓   |    ✓   |
| Rotation from odometry (`Rotation2d`)      | `rotation`                          |   ✓   |   ✓   |    ✓   |
| Gyro rotation (`Rotation2d`)               | `gyro`                              |   ✓   |   ✓   |    ✓   |
| Current robot-relative ChassisVelocities   | `chassis/current`                   |   ✓   |   ✓   |    ✓   |
| Desired robot-relative ChassisVelocities   | `chassis/desired`                   |   ✓   |   ✓   |    ✓   |
| Current module states                      | `states/current`                    |   ✓   |   ✓   |    ✓   |
| Desired module states                      | `states/desired`                    |   ✓   |   ✓   |    ✓   |
| Maximum module speed (m/s)                 | `maxModuleVelocity`                 |   ✓   |   ✓   |    ✓   |
| Field-relative ChassisVelocities           | `chassis/field`                     |       |   ✓   |    ✓   |
| Translation P/I/D (tunable)                | `autoalign/translation/p,i,d`       |       |       |    ✓   |
| Rotation P/I/D (tunable)                   | `autoalign/rotation/p,i,d`          |       |       |    ✓   |
| Auto-align target X (tunable)              | `autoalign/setpoint/x`              |       |       |    ✓   |
| Auto-align target Y (tunable)              | `autoalign/setpoint/y`              |       |       |    ✓   |
| Auto-align target rotation (tunable)       | `autoalign/setpoint/rot`            |       |       |    ✓   |
| Auto-align enabled (tunable)               | `autoalign/enabled`                 |       |       |    ✓   |
| Modules drive P/I/D (tunable, shared)      | `modules/drive/feedback/p,i,d`      |       |       |    ✓   |
| Modules drive kS/kV/kA (tunable, shared)   | `modules/drive/feedforward/s,v,a`   |       |       |    ✓   |
| Modules drive velocity (tunable, shared)   | `modules/drive/velocity`            |       |       |    ✓   |
| Modules drive tuning enabled (tunable)     | `modules/drive/enabled`             |       |       |    ✓   |
| Modules drive in place (tunable)           | `modules/drive/inplace`             |       |       |    ✓   |
| Modules drive voltage (tunable, shared)    | `modules/drive/voltage/setpoint`    |       |       |    ✓   |
| Modules drive voltage enabled (tunable)    | `modules/drive/voltage/enabled`     |       |       |    ✓   |
| Modules azimuth P/I/D (tunable, shared)    | `modules/azimuth/feedback/p,i,d`    |       |       |    ✓   |
| Modules azimuth kS/kV/kA (tunable, shared) | `modules/azimuth/feedforward/s,v,a` |       |       |    ✓   |
| Modules azimuth angle (tunable, shared)    | `modules/azimuth/angle`             |       |       |    ✓   |
| Modules azimuth tuning enabled (tunable)   | `modules/azimuth/enabled`           |       |       |    ✓   |
| Modules azimuth voltage (tunable, shared)  | `modules/azimuth/voltage/setpoint`  |       |       |    ✓   |
| Modules azimuth voltage enabled (tunable)  | `modules/azimuth/voltage/enabled`   |       |       |    ✓   |

{% hint style="info" %}
`autoalign/setpoint/x`/`autoalign/setpoint/y`/`autoalign/setpoint/rot` and `autoalign/enabled`, and the `modules/drive/*`/`modules/azimuth/*` tuning fields, only take effect while the `Tuning/<name>/Live Tuning` command is scheduled, since that's the loop that actually reads them. Publishing values to them with the tuning command idle has no effect on the robot.
{% endhint %}

{% hint style="warning" %}
The `modules/drive/*` and `modules/azimuth/*` fields are **shared across every module**, not per-module. There is no way to tune a single module's PID or setpoint independently through this mechanism; it applies the same gains and setpoint to all modules on the drive at once.
{% endhint %}

### Using `SwerveDriveTelemetryConfig` directly

Pass a `SwerveDriveTelemetryConfig` instead of a verbosity level when you need finer control than a preset gives you, such as disabling the auto-align tuning fields, or routing telemetry to a DataLog instead of NetworkTables during competition:

```java
SwerveDriveTelemetryConfig telemetryCfg =
    new SwerveDriveTelemetryConfig(TelemetryVerbosity.HIGH)
        // HIGH enables this by default; opt back out if you don't want live driveToPose tuning exposed.
        .withCustom(SwerveDriveTelemetry.BooleanTelemetryField.AutoAlignEnabled, false)
        .withoutNetworkTables()
        .withDataLogName("swerve");

SwerveDriveConfig config = new SwerveDriveConfig(this, fl, fr, bl, br)
      .withGyro(gyro::getRotation3d)
      .withTranslationController(new PIDController(1.0, 0, 0))
      .withRotationController(new PIDController(1.0, 0, 0))
      .withTelemetry("swerve", telemetryCfg);
```

[`SwerveDriveTelemetryConfig(TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#%3Cinit%3E%28yams.core.telemetry.enums.TelemetryVerbosity%29) is a shorthand constructor equivalent to `new SwerveDriveTelemetryConfig().withTelemetryVerbosity(verbosity)`, useful when you're about to layer more `with*()` calls on top anyway. See [Telemetry](../telemetry.md) for the shared telemetry architecture these configs build on.

## Live tuning

At `HIGH` verbosity the drive publishes a tuning command, `NT:/Tuning/<name>/Live Tuning`, and the tunable keys in the table above. While the command runs it can tune three things, one at a time: the drive motors, the azimuth motors, and auto-align. The module keys apply the same gains and setpoint to every module.

[Tune a swerve drive](../../how-to-tuning/live-tuning/swerve-drive.md) walks through each, in the order to do them.

## Module telemetry

[`SwerveModuleConfig.withTelemetry(name, TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveModuleTelemetryConfig%29) (or the `SwerveModuleTelemetryConfig` overload for finer control) is separate from the parent drive's telemetry, but `SwerveDrive` wires it up for you: [`SwerveDriveTelemetry.setupTelemetry(...)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetry.html#setupTelemetry%28yams.core.mechanisms.swerve.SwerveDrive%29) calls [`SwerveModule.setupTelemetry(driveName)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setupTelemetry%28java.lang.String%29) for every module, which nests each module's NetworkTables entries under `Mechanisms/<driveName>/modules/<moduleName>`.

`SwerveModuleTelemetryConfig` publishes two fields:

| Field                                               | NetworkTables key | `LOW` | `MID` | `HIGH` |
| --------------------------------------------------- | ----------------- | :---: | :---: | :----: |
| Absolute encoder angle, raw (no offset), in degrees | `encoder`         |   ✓   |   ✓   |    ✓   |
| SwerveModuleVelocity                                | `state`           |       |       |    ✓   |

See [Telemetry](../telemetry.md) for how struct-encoded fields and verbosity presets work across YAMS generally.

### Using `SwerveModuleTelemetryConfig` directly

Pass a `SwerveModuleTelemetryConfig` instead of a verbosity level when you need to route a single module's telemetry somewhere specific, such as nesting its DataLog entries under the same prefix as the parent drive:

```java
SwerveModuleTelemetryConfig telemetryCfg =
    new SwerveModuleTelemetryConfig(TelemetryVerbosity.HIGH)
        .withDataLogName("swerve/modules/frontleft");

SwerveModuleConfig moduleConfig = new SwerveModuleConfig(driveSMC, azimuthSMC)
      .withAbsoluteEncoder(encoder.getAbsolutePosition().asSupplier())
      .withLocation(Meters.of(0.3), Meters.of(0.3))
      .withOptimization(true)
      .withTelemetry("frontleft", telemetryCfg);
```

[`SwerveModuleTelemetryConfig(TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html#%3Cinit%3E%28yams.core.telemetry.enums.TelemetryVerbosity%29) is a shorthand constructor equivalent to `new SwerveModuleTelemetryConfig().withTelemetryVerbosity(verbosity)`.
