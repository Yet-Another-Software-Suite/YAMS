---
icon: chart-line
---

# Telemetry and tuning

A [`SwerveDrive`](./) publishes its pose, speeds and module states for dashboards, and at `HIGH` verbosity the keys to tune it live. This page covers both, and how to [tune the way the robot turns to a heading](#tune-how-the-robot-turns-to-a-heading). Each module publishes its own fields under the drive's table. [Telemetry](../telemetry.md) explains how verbosity and struct fields work across YAMS.

## Drive telemetry

A swerve drive publishes poses, chassis velocities and module states. Those are not single numbers, so they are published as NT4 structs that AdvantageScope understands directly.

<figure><img src="../../.gitbook/assets/telemetry-swerve-tree.png" alt="The NetworkTables tree for a swerve drive named swerve: its .type, then pose, rotation (the robot&#x27;s rotation from odometry, used for the module states, as a Rotation2d), gyro (the gyro&#x27;s Rotation2d), maxModuleVelocity, chassis/current, chassis/desired, states/current and states/desired at LOW verbosity, chassis/field at MID, and a modules table with one entry per module holding its absolute encoder, its state and its drive and azimuth motors"><figcaption><p>What a swerve drive publishes, and at which verbosity.</p></figcaption></figure>

Like every other mechanism, [`SwerveDriveConfig.withTelemetry(name, TelemetryVerbosity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods) picks a preset of fields to publish. Each level includes everything below it:

* **`LOW`:** everything a dashboard's swerve widget needs:
  * the pose, the robot's rotation from odometry, and the gyro's rotation
  * the current and desired chassis speeds and module states
  * the modules' maximum speed
* **`MID`:** adds the field-relative chassis speeds.
* **`HIGH`:** adds the tuning keys.

Whenever NetworkTables output is on, `.type` reads [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive), so a dashboard can recognize the drive's table.

For example:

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
The `modules/drive/*` and `modules/azimuth/*` fields are **shared across every module**, not per-module. You can't tune one module's PID or setpoint on its own this way. It applies the same gains and setpoint to every module on the drive at once.
{% endhint %}

### Use `SwerveDriveTelemetryConfig` directly

Pass a [`SwerveDriveTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config) instead of a verbosity level when you need more control than a preset. For example, to turn off the auto-align tuning fields, or to send telemetry to a DataLog instead of NetworkTables during competition:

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

`SwerveDriveTelemetryConfig(TelemetryVerbosity)` is a shorthand constructor equivalent to `new SwerveDriveTelemetryConfig().withTelemetryVerbosity(verbosity)`, useful when you're about to layer more `with*()` calls on top anyway. [`SwerveModuleTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config) has the same shorthand. See [Telemetry](../telemetry.md) for the shared telemetry architecture these configs build on.

Each field also has its own `with*()` method. The drive's and the module's telemetry configs work the same way as a motor's: every field is off until a verbosity level or a `with*()` method turns it on.

| Config                        | Passed to                                        | Notable fields                                                                                                                        |
| ----------------------------- | ------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------- |
| [`SwerveDriveTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config)  | [`SwerveDriveConfig.withTelemetry(name, config)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods)  | [`withPose()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-fields), [`withRotation()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-fields), [`withGyro()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-fields), [`withCurrentModuleStates()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-fields), [`withDesiredModuleStates()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-fields), [`withMaximumModuleVelocity()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-fields) |
| [`SwerveModuleTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config) | [`SwerveModuleConfig.withTelemetry(name, config)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) | [`withAbsoluteEncoder()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config#builder-methods), [`withState()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config#builder-methods)                                                                                                |

For example:

```java
SwerveDriveTelemetryConfig driveTelemetryConfig = new SwerveDriveTelemetryConfig()
    .withTelemetryVerbosity(TelemetryVerbosity.HIGH)
    .withPose()
    .withRotation() // the odometry rotation used for the module states, as a Rotation2d
    .withGyro()     // the gyro's Rotation2d
    .withMaximumModuleVelocity()
    .withCurrentRobotRelativeChassisSpeeds()
    .withFieldRelativeChassisSpeeds()
    .withDesiredRobotRelativeChassisSpeeds()
    .withDesiredModuleStates()
    .withCurrentModuleStates()
    .withDataLogName("swerve");

SwerveDriveConfig driveConfig = new SwerveDriveConfig(this, frontLeft, frontRight, backLeft, backRight)
    .withGyro(gyro::getRotation3d)
    .withTelemetry("swerve", driveTelemetryConfig);
```

## Things that differ from a motor's telemetry

* **The name is required.** [`SwerveDriveConfig.withTelemetry(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods) always takes the name first: [`withTelemetry(name, TelemetryVerbosity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods) or [`withTelemetry(name, SwerveDriveTelemetryConfig)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods). There is no `withTelemetryName(...)`.
* **DataLog is set on the telemetry config.** [`SwerveDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config) and [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config) have no [`withDataLogName(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-output-channels). Use [`SwerveDriveTelemetryConfig.withDataLogName(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-output-channels) and [`SwerveModuleTelemetryConfig.withDataLogName(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config#builder-methods).
* **A module's state is `HIGH` only.** At `LOW` and `MID` a module publishes only its absolute encoder angle.
* **The motors are configured separately.** Neither swerve config reaches the drive and azimuth motors inside a module. Give each motor's [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) its own `.withTelemetry(name, SmartMotorControllerTelemetryConfig)`, as for any other motor. See [DataLog Best Practices](../datalog-best-practices.md).
* **[`withCustom(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-custom-fields) works here too.** It takes a `DoubleTelemetryField`, `StructTelemetryField`, `StructArrayTelemetryField` or `BooleanTelemetryField`, or an array of one, and a boolean.

{% hint style="info" %}
WPILib 2027 renamed `ChassisSpeeds` to `ChassisVelocities` and `SwerveModuleState` to `SwerveModuleVelocity`. The YAMS method and telemetry field names ([`withDesiredModuleStates()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-fields), [`setSwerveModuleStates(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving), [`withFieldRelativeChassisSpeeds()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-fields)) kept their old spelling.
{% endhint %}

<details>

<summary>How struct telemetry works: StructTelemetry and StructArrayTelemetry</summary>

`SmartMotorControllerTelemetry` publishes plain numbers and booleans with `DoubleTelemetry` and `BooleanTelemetry`. Swerve telemetry is built on two generic counterparts:

| Class                     | Publishes                 | Used for                                                  |
| ------------------------- | ------------------------- | --------------------------------------------------------- |
| `StructTelemetry<T>`      | One struct value          | `Pose2d`, `ChassisVelocities`, one `SwerveModuleVelocity` |
| `StructArrayTelemetry<T>` | An array of struct values | The four module `SwerveModuleVelocity[]` fields           |

Both behave like `DoubleTelemetry`: they can be enabled per field, sent to NetworkTables and to a DataLog, and, for fields marked tunable, read back a value edited on the dashboard. You do not normally construct them yourself. The swerve telemetry configs create and manage them.

</details>

## Live tuning

At `HIGH` verbosity the drive publishes a tuning command, `NT:/Tuning/<name>/Live Tuning`, and the tunable keys listed in [Drive telemetry](#drive-telemetry). While the command runs it can tune three things, one at a time: the drive motors, the azimuth motors, and auto-align. The module keys apply the same gains and setpoint to every module.

[How do I tune a swerve drive?](../../how-to-tuning/live-tuning/swerve-drive.md) walks through each, in the order to do them.

## Tune how the robot turns to a heading

When your robot aims at a target, snaps to a heading, or holds its heading while it drives, the drive's rotation controller does the turning. Graph where the robot should face against where it does face, and you can see which gain to change.

<figure><img src="../../.gitbook/assets/tune-heading-controller.gif" alt="AdvantageScope graphing the heading setpoint in blue and the robot&#x27;s heading in yellow, above a swerve widget and a controller. With p at 1, holding the heading button turns the robot slowly and it stops short of the setpoint. The user starts Live Tuning, changes p to 10 and stops Live Tuning. Now the robot overshoots and wobbles. The user changes d to 0.6 the same way, and the robot turns quickly and stops on the setpoint."><figcaption><p>Tuning a simulated robot. Blue is the heading to face, and yellow is the robot's heading. Your gains will be different.</p></figcaption></figure>

**Before you begin:**

* The drive needs a [`withTranslationController`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods) and a [`withRotationController`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods), and [telemetry](#drive-telemetry) at `HIGH`.
* Your [`SwerveInputStream`](swerve-input-stream/) needs [telemetry](swerve-input-stream/swerve-input-stream-telemetry.md#turn-on-telemetry) at `MID` or above, and a button that turns the robot, such as [`withAim`](swerve-input-stream/swerve-input-stream-aim.md#aim-at-a-target) or [`withHeadingControl`](swerve-input-stream/swerve-input-stream-aim.md#withheadingcontrol).

{% stepper %}
{% step %}
### Graph the two headings

Enable the robot in Teleoperated. Put both of these on one line graph. `<stream>` is the name you gave the stream's `withTelemetry`, such as `Driver`:

* **`NT:/SwerveInputStream/<stream>/rotationController/setpoint`:** the heading to face.
* **`NT:/SwerveInputStream/<stream>/rotationController/measurement`:** the robot's heading.

Both are in radians, so `1.57` is 90 degrees. They only have values while the button is held.
{% endstep %}

{% step %}
### Hold the button and watch

Turn the robot well away from the heading first, so it has a big turn to make. Then hold the button and compare the two lines:

* **Slow, or stops short:** raise `p`.
* **Overshoots and wobbles:** lower `p`, or add a little `d`.
* **Quick, and stops on the line:** it's tuned. Go to the last step.
{% endstep %}

{% step %}
### Change a gain

1. Start the **drive's** `Live Tuning` command: in AdvantageScope, turn on tuning mode and click `running` under `NT:/Tuning/<drive>/Live Tuning`. The stream has its own `Live Tuning`, which doesn't change these gains.
2. Under `NT:/Tuning/<drive>/autoalign/rotation`, type a new `p` or `d`, then click away from the field. Don't press Enter: it disables the robot.
3. Stop `Live Tuning`. The sticks don't work while it runs, and the new gain stays after it stops.

Then hold the button again. Change one gain at a time, and repeat until the lines meet quickly without a wobble.
{% endstep %}

{% step %}
### Copy the gains into your code

Gains you type are lost when the robot code restarts, so copy them into the drive's config:

```java
.withRotationController(new PIDController(10, 0, 0.6)) // p, i, d
```

[Auto-align](auto-align-and-paths.md#auto-align) uses this controller too, so check that it still lines up well.
{% endstep %}
{% endstepper %}

{% hint style="info" %}
**Does a line jump between 3.14 and -3.14?** Those are the same heading, 180 degrees. The robot still turns the short way.
{% endhint %}

**Trails a target while you drive past it?** That's a job for [aim feedforward](swerve-input-stream/swerve-input-stream-aim.md#aim-feedforward), once these gains are good.

To use the two headings in your own code, such as to show the driver how far off the aim is, read [`getRotationControllerSetpoint()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods) and [`getRotationControllerMeasurement()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream#output-methods) from the stream. They're empty while the driver turns with the stick.

## Module telemetry

[`SwerveModuleConfig.withTelemetry(name, TelemetryVerbosity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) (or the [`SwerveModuleTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config) version, for more control) is separate from the drive's telemetry. But [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) sets it up for you: `SwerveDriveTelemetry.setupTelemetry(...)` calls [`SwerveModule.setupTelemetry(driveName)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) for every module. That puts each module's NetworkTables entries under `Mechanisms/<driveName>/modules/<moduleName>`.

[`SwerveModuleTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config) publishes three fields:

| Field                                                | NetworkTables key                                     | `LOW` | `MID` | `HIGH` |
| ---------------------------------------------------- | ----------------------------------------------------- | :---: | :---: | :----: |
| Absolute encoder angle, raw (no offset), in degrees  | `encoder`                                             |   ✓   |   ✓   |    ✓   |
| SwerveModuleVelocity                                 | `state`                                               |       |       |    ✓   |
| Absolute encoder offset, in degrees (tunable)        | `absoluteEncoderOffset`, under `Tuning/<driveName>/modules/<moduleName>` |       |       |    ✓   |

### Change the absolute encoder offset on the robot

Each module's tuning table has `absoluteEncoderOffset`, which starts at the module's offset. Write a new one there, or call [`SwerveModule.setAbsoluteEncoderOffset(Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) (C++ `SetAbsoluteEncoderOffset`), and the module uses it right away, robot enabled or not:

* The offset is the absolute encoder's reading with the wheel facing forwards, bevel to the left. Read it from `encoder` with the wheels pointed that way.
* With the absolute encoder plugged into the azimuth motor controller, its config is applied again with the new zero offset, which can take a moment. Change it with the robot disabled.
* It isn't saved. Copy the offset into your code or config, such as YAGSL's `absoluteEncoderOffset`, before you redeploy.

See [Telemetry](../telemetry.md) for how struct-encoded fields and verbosity presets work across YAMS generally.

### Use `SwerveModuleTelemetryConfig` directly

Pass a [`SwerveModuleTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config) instead of a verbosity level to send one module's telemetry somewhere specific. For example, to nest its DataLog entries under the parent drive's prefix:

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

`SwerveModuleTelemetryConfig(TelemetryVerbosity)` is a shorthand constructor equivalent to `new SwerveModuleTelemetryConfig().withTelemetryVerbosity(verbosity)`.
