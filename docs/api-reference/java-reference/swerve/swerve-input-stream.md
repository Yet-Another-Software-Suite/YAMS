# SwerveInputStream

**Package:** `yams.commands2.swerve` (Commands v2) or `yams.commands3.swerve` (Commands v3)\
**Javadoc:** [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html) (Commands v2), [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands3/swerve/SwerveInputStream.html) (Commands v3)

Converts raw joystick axis values into field-relative `ChassisVelocities` for swerve drive control. Handles deadbands, cubic input curves, axis scaling, alliance-relative flipping, and multiple drive modes (angular-velocity, heading-snap, translation-only, aim-at-target). Implements `Supplier<ChassisVelocities>` so it can be passed directly wherever a `ChassisVelocities` supplier is expected.

The API is the same in both packages; they differ only in the type of the `Live Tuning` command published by [telemetry](swerve-input-stream.md#telemetry-and-live-tuning). Import the one matching your command framework.

***

## Creating a stream

```java
// Translation only; add rotation later with withControllerRotationAxis() or withControllerHeadingAxis()
SwerveInputStream.of(SwerveDrive drive, DoubleSupplier x, DoubleSupplier y)

// With a rotation axis (angular-velocity mode)
SwerveInputStream.of(SwerveDrive drive, DoubleSupplier x, DoubleSupplier y, DoubleSupplier rot)
new SwerveInputStream(SwerveDrive drive, DoubleSupplier x, DoubleSupplier y, DoubleSupplier rot)

// With heading axes (heading-angle mode, used while withHeadingControl() is true)
new SwerveInputStream(SwerveDrive drive, DoubleSupplier x, DoubleSupplier y,
                      DoubleSupplier headingX, DoubleSupplier headingY)
```

Every constructor and `of(...)` also takes a [`MecanumDrive`](../mecanum/mecanum-drive.md) in place of the `SwerveDrive`. The stream then reads the mecanum drive's pose, rotation, speeds, rotation controller and maximum chassis speeds, and its output goes to the mecanum drive's `drive(...)` or `driveFieldRelative(...)`.

| Parameter  | Type             | Description                                                                                                                                                   |
| ---------- | ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `drive`    | [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html)    | The drivetrain instance ([`yams.core.mechanisms.swerve.SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html), so a v2 or v3 [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) works). Used for heading reference, rotation PID, and config. |
| `x`        | `DoubleSupplier` | Forward/back axis in range `[-1, 1]`. Positive is forward.                                                                                                    |
| `y`        | `DoubleSupplier` | Left/right axis in range `[-1, 1]`. Positive is left.                                                                                                         |
| `rot`      | `DoubleSupplier` | Rotation axis in range `[-1, 1]`, counter-clockwise positive. Used for angular-velocity control.                                                              |
| `headingX` | `DoubleSupplier` | Heading X component in range `[-1, 1]`. Used for heading-angle control.                                                                                       |
| `headingY` | `DoubleSupplier` | Heading Y component in range `[-1, 1]`. Used for heading-angle control.                                                                                       |

***

## Builder methods

All builder methods return [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html) for chaining.

### Velocity limits

| Method                                                 | Parameters | Description                                                                                                                    |
| ------------------------------------------------------ | ---------- | ------------------------------------------------------------------------------------------------------------------------------ |
| [`withMaximumLinearVelocity(LinearVelocity velocity)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withMaximumLinearVelocity%28org.wpilib.units.measure.LinearVelocity%29)   | `velocity` | Chassis speed a full translation axis maps to. Defaults to the drive's maximum chassis linear velocity, or 4 m/s.              |
| [`withMaximumAngularVelocity(AngularVelocity velocity)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withMaximumAngularVelocity%28org.wpilib.units.measure.AngularVelocity%29) | `velocity` | Chassis rotation rate a full rotation axis maps to. Defaults to the drive's maximum chassis angular velocity, or 1 rotation/s. |

{% hint style="info" %}
A stream copies [`SwerveDriveConfig.withMaximumChassisSpeed(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withMaximumChassisSpeed%28org.wpilib.units.measure.LinearVelocity,org.wpilib.units.measure.AngularVelocity%29)'s value (if set) into its own maximum fields once, at construction time; otherwise it starts from its own defaults (4 m/s, 1 rotation/s). Calling [`withMaximumLinearVelocity(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withMaximumLinearVelocity%28org.wpilib.units.measure.LinearVelocity%29)/[`withMaximumAngularVelocity(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withMaximumAngularVelocity%28org.wpilib.units.measure.AngularVelocity%29) afterward overrides that value for this stream and takes effect immediately; the drive's config is not re-checked after construction.
{% endhint %}

### Axis configuration

| Method                                                                        | Parameters                              | Description                                                                                                                                                                  |
| ----------------------------------------------------------------------------- | --------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`withControllerRotationAxis(DoubleSupplier rot)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withControllerRotationAxis%28java.util.function.DoubleSupplier%29)                              | `rot`: range `[-1, 1]`                  | Set or replace the rotation axis supplier after construction. Enables angular-velocity mode.                                                                                 |
| [`withControllerHeadingAxis(DoubleSupplier headingX, DoubleSupplier headingY)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withControllerHeadingAxis%28java.util.function.DoubleSupplier,java.util.function.DoubleSupplier%29) | `headingX`, `headingY`: range `[-1, 1]` | Face the direction the stick points while [`withHeadingControl()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withHeadingControl%28java.util.function.BooleanSupplier%29) is active. The robot stops turning while the stick is inside the deadband. Replaces any [`withHeading(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withHeading%28java.util.function.Supplier%29). |
| [`withHeading(Supplier<Angle> heading)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withHeading%28java.util.function.Supplier%29)                                        | `heading`                               | Field-relative heading to face while [`withHeadingControl()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withHeadingControl%28java.util.function.BooleanSupplier%29) is active. Replaces any controller heading axis.                                                                 |
| [`withDeadband(double deadband)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withDeadband%28double%29) / [`deadband(double deadband)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#deadband%28double%29)                 | `deadband`: 0.0 to 1.0                  | Deadband applied to all axes before scaling. `0` disables it.                                                                                                                |
| [`withScaleTranslation(double scale)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withScaleTranslation%28double%29)                                          | `scale`: range `(0, 1]`                 | Multiplies the translation output magnitude by `scale`. `0` disables scaling.                                                                                                |
| [`withScaleRotation(double scale)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withScaleRotation%28double%29)                                             | `scale`: range `(0, 1]`                 | Multiplies the rotation axis value by `scale`. `0` disables scaling.                                                                                                         |

### Input curves

| Method                                                       | Parameters | Description                                                                                 |
| ------------------------------------------------------------ | ---------- | ------------------------------------------------------------------------------------------- |
| [`withCubeTranslationControllerAxis()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withCubeTranslationControllerAxis%28%29)                        | N/A        | Applies a cubic curve to translation magnitude for finer low-speed control. Always enabled. |
| [`withCubeTranslationControllerAxis(BooleanSupplier enabled)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withCubeTranslationControllerAxis%28java.util.function.BooleanSupplier%29) | `enabled`  | Applies a cubic curve to translation magnitude when supplier returns `true`.                |
| [`withCubeRotationControllerAxis()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withCubeRotationControllerAxis%28%29)                           | N/A        | Applies a cubic curve to the rotation axis. Always enabled.                                 |
| [`withCubeRotationControllerAxis(BooleanSupplier enabled)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withCubeRotationControllerAxis%28java.util.function.BooleanSupplier%29)    | `enabled`  | Applies a cubic curve to the rotation axis when supplier returns `true`.                    |

### Drive modes

Heading, aim and translation-only control need a rotation controller on the drive ([`SwerveDriveConfig.withRotationController(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withRotationController%28org.wpilib.math.controller.PIDController%29)); without one, [`get()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#get%28%29) throws [`SwerveDriveConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SwerveDriveConfigurationException.html) in those modes.

| Method                                                             | Parameters          | Description                                                                                                                 |
| ------------------------------------------------------------------ | ------------------- | --------------------------------------------------------------------------------------------------------------------------- |
| [`withHeadingControl(BooleanSupplier trigger)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withHeadingControl%28java.util.function.BooleanSupplier%29)                      | `trigger`           | Enables heading-angle control mode while trigger returns `true`. Requires [`withControllerHeadingAxis()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withControllerHeadingAxis%28java.util.function.DoubleSupplier,java.util.function.DoubleSupplier%29) or [`withHeading()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withHeading%28java.util.function.Supplier%29). |
| [`withAim(Supplier<Pose2d> target, BooleanSupplier trigger)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withAim%28java.util.function.Supplier,java.util.function.BooleanSupplier%29)        | `target`, `trigger` | Rotates the robot to face the target pose while translating. Enables AIM mode while trigger is `true`.                      |
| [`withAimLookahead(Time lookahead)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withAimLookahead%28org.wpilib.units.measure.Time%29)                                 | `lookahead`         | Aims from where the robot will be after the lookahead time, moving the pose along its field relative velocity.              |
| [`withAimFeedforward(SimpleMotorFeedforward feedforward)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withAimFeedforward%28org.wpilib.math.controller.SimpleMotorFeedforward%29)           | `feedforward`       | Adds a feedforward to the aim rotation so the robot keeps up with a target whose direction is changing.                     |
| [`withAimHeadingOffset(Rotation2d offset)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withAimHeadingOffset%28org.wpilib.math.geometry.Rotation2d%29)                          | `offset`            | Rotates the aim heading, for a shooter that does not point out of the front of the robot.                                   |
| [`withAimHeadingOffset(Rotation2d offset, BooleanSupplier enabled)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withAimHeadingOffset%28org.wpilib.math.geometry.Rotation2d,java.util.function.BooleanSupplier%29) | `offset`, `enabled` | Rotates the aim heading while `enabled` is `true`.                                                                          |
| [`aimLock(Angle tolerance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#aimLock%28org.wpilib.units.measure.Angle%29)                                         | `tolerance`         | Returns a `Trigger` that is true while aiming and within the tolerance of the aim heading.                                  |
| [`isAimLocked(Angle tolerance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#isAimLocked%28org.wpilib.units.measure.Angle%29)                                     | `tolerance`         | Whether the robot is aiming and within the tolerance of the aim heading.                                                    |
| [`getTargetVector(Pose2d target)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getTargetVector%28org.wpilib.math.geometry.Pose2d%29)                                   | `target`            | Field relative vector from the robot to the target, from the looked ahead position if a lookahead is set.                   |
| [`calculateAngularVelocity(Angle target)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#calculateAngularVelocity%28org.wpilib.units.measure.Angle%29)                           | `target`            | Angular velocity that turns the robot to a heading, from the rotation controller and the aim feedforward.                   |
| [`withTranslationOnly(BooleanSupplier trigger)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withTranslationOnly%28java.util.function.BooleanSupplier%29)                     | `trigger`           | Suppresses rotation and holds the heading the robot had when enabled while trigger returns `true`.                          |

### Field orientation

| Method                                                                    | Parameters         | Description                                                                                                                          |
| ------------------------------------------------------------------------- | ------------------ | ------------------------------------------------------------------------------------------------------------------------------------ |
| [`withAllianceRelativeControl()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withAllianceRelativeControl%28%29)                                           | N/A                | Flips translation 180 degrees on the Red alliance so "forward" always points away from your driver station. Always enabled.          |
| [`withAllianceRelativeControl(BooleanSupplier enabled)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withAllianceRelativeControl%28java.util.function.BooleanSupplier%29)                    | `enabled`          | Alliance-relative control when supplier returns `true`.                                                                              |
| [`withRobotRelative()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withRobotRelative%28%29)                                                     | N/A                | Treats the translation axes as robot relative. The output is still field relative, and alliance flipping is skipped. Always enabled. |
| [`withRobotRelative(BooleanSupplier enabled)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withRobotRelative%28java.util.function.BooleanSupplier%29)                              | `enabled`          | Robot-relative translation axes when supplier returns `true`.                                                                        |
| [`withTranslationHeadingOffset(Rotation2d angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withTranslationHeadingOffset%28org.wpilib.math.geometry.Rotation2d%29)                          | `angle`            | Rotates the translation direction by `angle`. Always enabled.                                                                        |
| [`withTranslationHeadingOffset(Rotation2d angle, BooleanSupplier enabled)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withTranslationHeadingOffset%28org.wpilib.math.geometry.Rotation2d,java.util.function.BooleanSupplier%29) | `angle`, `enabled` | Rotates the translation direction by `angle` when supplier returns `true`.                                                           |

### Utility

| Method    | Parameters | Description                                                                                                          |
| --------- | ---------- | -------------------------------------------------------------------------------------------------------------------- |
| [`clone()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#clone%28%29) | N/A        | Returns a copy of this stream. Subsequent changes to the copy do not affect the original. The copy has no telemetry. |

***

## Output methods

| Method                               | Returns             | Description                                                                                                                                                                                                                                                                                                |
| ------------------------------------ | ------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`get()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#get%28%29)                              | `ChassisVelocities` | Computes and returns the current **field-relative** `ChassisVelocities` based on all configured inputs and the active drive mode. Call once per robot loop, and pass the result to [`SwerveDrive.setFieldRelativeChassisSpeeds(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setFieldRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29) (or convert with `toRobotRelative(...)` for [`SwerveDrive.drive(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#drive%28java.util.function.Supplier%29)). |
| [`getCurrentModeName()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getCurrentModeName%28%29)               | `String`            | Name of the drive mode used by the last [`get()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#get%28%29) call.                                                                                                                                                                                                                                                      |
| [`getRotationControllerMeasurement()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getRotationControllerMeasurement%28%29) | `Optional<Angle>`   | The measurement the last [`get()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#get%28%29) gave the rotation controller in `HEADING`, `AIM` or `TRANSLATION_ONLY`: the robot's heading, on the field, from the drive's odometry rotation. Empty if the last [`get()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#get%28%29) did not use the controller.                                                                      |
| [`getRotationControllerSetpoint()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getRotationControllerSetpoint%28%29)    | `Optional<Angle>`   | The setpoint the last [`get()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#get%28%29) gave the rotation controller: the heading being turned to, on the field, from the drive's odometry rotation. Empty if the last [`get()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#get%28%29) did not use the controller.                                                                                                           |

The current configuration can also be read and changed at runtime (this is what live tuning uses): [`getAxisDeadband()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getAxisDeadband%28%29)/[`setAxisDeadband(double)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#setAxisDeadband%28double%29), [`getTranslationAxisScale()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getTranslationAxisScale%28%29)/[`setTranslationAxisScale(double)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#setTranslationAxisScale%28double%29), [`getOmegaAxisScale()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getOmegaAxisScale%28%29)/[`setOmegaAxisScale(double)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#setOmegaAxisScale%28double%29), [`getMaximumChassisLinearVelocity()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getMaximumChassisLinearVelocity%28%29)/[`setMaximumChassisLinearVelocity(LinearVelocity)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#setMaximumChassisLinearVelocity%28org.wpilib.units.measure.LinearVelocity%29), [`getMaximumChassisAngularVelocity()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getMaximumChassisAngularVelocity%28%29)/[`setMaximumChassisAngularVelocity(AngularVelocity)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#setMaximumChassisAngularVelocity%28org.wpilib.units.measure.AngularVelocity%29), [`isTranslationCubeEnabled()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#isTranslationCubeEnabled%28%29)/[`setTranslationCubeEnabled(boolean)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#setTranslationCubeEnabled%28boolean%29), [`isOmegaCubeEnabled()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#isOmegaCubeEnabled%28%29)/[`setOmegaCubeEnabled(boolean)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#setOmegaCubeEnabled%28boolean%29), [`isAllianceRelativeEnabled()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#isAllianceRelativeEnabled%28%29)/[`setAllianceRelativeEnabled(boolean)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#setAllianceRelativeEnabled%28boolean%29), and [`isRobotRelativeEnabled()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#isRobotRelativeEnabled%28%29)/[`setRobotRelativeEnabled(boolean)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#setRobotRelativeEnabled%28boolean%29).

***

## Drive modes

[`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html) automatically selects the active drive mode each loop based on which suppliers are configured and active.

| Mode               | Description                                                                                                                                         |
| ------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ANGULAR_VELOCITY` | Default. Rotates using the angular-velocity axis (`withControllerRotationAxis`).                                                                    |
| `HEADING`          | Turns to a heading from [`withControllerHeadingAxis()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withControllerHeadingAxis%28java.util.function.DoubleSupplier,java.util.function.DoubleSupplier%29) or [`withHeading()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withHeading%28java.util.function.Supplier%29). Active when the [`withHeadingControl()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withHeadingControl%28java.util.function.BooleanSupplier%29) trigger is `true`.                 |
| `AIM`              | Rotates to face a target `Pose2d`. Active when [`withAim()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withAim%28java.util.function.Supplier,java.util.function.BooleanSupplier%29) trigger is `true` and a target is set.                                                   |
| `TRANSLATION_ONLY` | Suppresses rotation and holds the current heading. Active when [`withTranslationOnly()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withTranslationOnly%28java.util.function.BooleanSupplier%29) trigger is `true`, or when no rotation source is configured. |

Mode priority (highest to lowest): `TRANSLATION_ONLY` > `AIM` > `HEADING` > `ANGULAR_VELOCITY`.

{% hint style="info" %}
An earlier `DRIVE_TO_POSE` mode (with a matching `atTargetPose(...)` method) has been removed from [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html). Use [`SwerveDrive.driveToPose(...)`](swerve-drive.md#commands) for auto-align instead.
{% endhint %}

***

## Telemetry and live tuning

Telemetry is off until you call [`withTelemetry(name, verbosity)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29). It publishes every time the stream is read with [`get()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#get%28%29), so there is nothing to call each loop.

| Method                                                     | Returns                                | Description                                                                                                                                                                                                               |
| ---------------------------------------------------------- | -------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`withTelemetry(String name, TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29) | [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html)                    | Publishes this stream's telemetry under `SwerveInputStream/<name>`. Replaces any telemetry the stream already had. Call it last, after the rest of the configuration, so the dashboard starts with the configured values. |
| [`getTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#getTelemetry%28%29)                                           | `Optional<SwerveInputStreamTelemetry>` | The stream's telemetry, or empty if `withTelemetry` was not called.                                                                                                                                                       |

| Verbosity | Publishes                                                                                                                                                                                                                                                                                                                                                                                                                                          |
| --------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `LOW`     | The current drive mode (`mode`).                                                                                                                                                                                                                                                                                                                                                                                                                   |
| `MID`     | Also the stream's configuration, read-only: `deadband`, `translationScale`, `rotationScale`, `maxLinearVelocity`, `maxAngularVelocity`, `translationCube`, `rotationCube`, `allianceRelative`, `robotRelative`. And the rotation controller's inputs, `rotationController/measurement` and `rotationController/setpoint`, in radians on the field, from the drive's odometry rotation. They are `NaN` while the stream isn't using the controller. |
| `HIGH`    | Also editable copies of the configuration under `Tuning/SwerveInputStream/<name>`, and a `Live Tuning` command at `Tuning/SwerveInputStream/<name>/Live Tuning`.                                                                                                                                                                                                                                                                                   |

While the `Live Tuning` command runs, dashboard edits are applied to the stream every loop and changes made in code (for example a slow-mode binding calling `withScaleTranslation`) are published back to the dashboard. Dashboard values outside the allowed range are replaced with the stream's current value. The command requires no subsystem or mechanism, so it does not interrupt the command driving with the stream.

### SwerveInputStreamTelemetry

**Package:** `yams.commands2.telemetry` (Commands v2) or `yams.commands3.telemetry` (Commands v3). Implements `AutoCloseable`.

| Method                   | Returns             | Description                                                                                                                                                                                       |
| ------------------------ | ------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`getLiveTuningCommand()`](https://javadocs.yassrobotics.com/yams/yams/commands2/telemetry/SwerveInputStreamTelemetry.html#getLiveTuningCommand%28%29) | `Optional<Command>` | The `Live Tuning` command at `HIGH` verbosity, otherwise empty. A `org.wpilib.command2.Command` in v2, a `org.wpilib.command3.Command` in v3. Bind it to a button or start it from the dashboard. |
| [`applyTuningValues()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#applyTuningValues%28%29)    | `void`              | Applies dashboard edits to the stream and publishes code changes. The `Live Tuning` command calls this every loop. Does nothing below `HIGH`.                                                     |
| [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#updateTelemetry%28%29)      | `void`              | Publishes the mode, the configuration and the rotation controller's inputs. Called by [`SwerveInputStream.get()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html#get%28%29).                                                                                  |
| [`close()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#close%28%29)                | `void`              | Stops publishing, canceling and removing the `Live Tuning` command. Use it when replacing a stream with another of the same name.                                                                 |

{% tabs %}
{% tab title="Commands v2" %}
In Commands v2 the `Live Tuning` command is a regular `Command`, published directly to the dashboard.

```java
import yams.commands2.swerve.SwerveInputStream;

SwerveInputStream driveStream = SwerveInputStream.of(drive, () -> -controller.getLeftY(), () -> -controller.getLeftX())
    .withControllerRotationAxis(() -> -controller.getRightX())
    .withDeadband(0.05)
    .withScaleTranslation(0.8)
    .withTelemetry("Driver", TelemetryVerbosity.HIGH);

// SwerveInputStream output is field relative.
setDefaultCommand(run(() -> drive.setFieldRelativeChassisSpeeds(driveStream.get())));
```
{% endtab %}

{% tab title="Commands v3" %}
Commands v3 `Command`s do not implement WPILib's `ComplexTunable`, so YAMS wraps the `Live Tuning` command in a [`CommandTunable`](https://javadocs.yassrobotics.com/yams/yams/commands3/telemetry/CommandTunable.html) ([`yams.commands3.telemetry.CommandTunable`](https://javadocs.yassrobotics.com/yams/yams/commands3/telemetry/CommandTunable.html)) before publishing it. [`CommandTunable(Command command)`](https://javadocs.yassrobotics.com/yams/yams/commands3/telemetry/CommandTunable.html#%3Cinit%3E%28org.wpilib.command3.Command%29) exposes a `running` boolean on the dashboard: setting it `true` schedules the command and `false` cancels it. YAMS uses the same wrapper for the v3 mechanism and swerve tuning commands; you only need it to publish your own v3 commands with `Tunables.publish(...)`.

```java
import yams.commands3.swerve.SwerveInputStream;

// In a teleop opmode.
robot.drive.setInputStream(SwerveInputStream.of(robot.drive.getSwerveDrive(),
                                                () -> -controller.getLeftY(),
                                                () -> -controller.getLeftX(),
                                                () -> -controller.getRightX())
    .withDeadband(0.05)
    .withScaleTranslation(0.8)
    .withTelemetry("Driver", TelemetryVerbosity.HIGH));
robot.drive.setDefaultCommand(robot.drive.driveInputStream());
```

Where the mechanism drives with the active stream in a coroutine:

```java
public Command driveInputStream() {
    return run(coroutine -> {
        while (true) {
            drive.setFieldRelativeChassisSpeeds(inputStream.get());
            coroutine.yield();
        }
    }).named("Swerve Drive Input Stream");
}

public void setInputStream(SwerveInputStream inputStream) {
    if (this.inputStream != null) {
        // Stop publishing the old stream's telemetry before replacing it.
        this.inputStream.getTelemetry().ifPresent(SwerveInputStreamTelemetry::close);
    }
    this.inputStream = inputStream;
}
```
{% endtab %}
{% endtabs %}

***

## Example

```java
NiDsXboxController driver = new NiDsXboxController(0);

// Angular-velocity stream: left stick translates, right stick X rotates
SwerveInputStream driveInput = SwerveInputStream.of(swerveDrive,
        () -> -driver.getLeftY(),
        () -> -driver.getLeftX())
    .withControllerRotationAxis(() -> -driver.getRightX())
    .withDeadband(0.05)
    .withScaleTranslation(0.8)
    .withScaleRotation(0.6)
    .withAllianceRelativeControl()
    .withCubeTranslationControllerAxis();

// Heading-snap variant: clone so changes don't affect the original
SwerveInputStream headingInput = driveInput.clone()
    .withControllerHeadingAxis(driver::getRightX, driver::getRightY)
    .withHeadingControl(() -> driver.getRightStickButton());

// get() returns field-relative ChassisVelocities. Call it once per loop, e.g. in a command:
swerveDrive.setFieldRelativeChassisSpeeds(driveInput.get());
```

***

## See also

* [SwerveDrive](swerve-drive.md)
* [C++ SwerveInputStream](../../c++-reference/swerve/swerve-input-stream.md)
