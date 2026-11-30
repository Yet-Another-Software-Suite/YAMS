---
icon: location-crosshairs
---

# Auto-align and paths

A [`SwerveDrive`](./) can drive itself to a pose on the field, and follow paths from a path planner with a feedforward force for each module. Both need the pose estimate, so call [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#updateTelemetry%28%29) every loop.

## Auto-align

`SwerveDrive` has a built-in field relative auto-align.

| Method                                 | What it does                                                                                                                             |
| -------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| [`driveToPose(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29)                  | Returns a `Command` that drives to the pose until it is interrupted, then stops the drive.                                               |
| [`driveToPose(Pose2d, Distance, Angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d,org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29) | Returns a `Command` that drives to the pose and ends once the robot is within the distance and heading tolerances, then stops the drive. |
| [`isNear(Pose2d, Distance, Angle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#isNear%28org.wpilib.math.geometry.Pose2d,org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29)      | Whether the robot is within the distance and heading tolerances of the pose.                                                             |
| [`driveToPoseSetpoint(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#driveToPoseSetpoint%28org.wpilib.math.geometry.Pose2d%29)          | Computes the `ChassisVelocities` that drive toward the pose, for use in your own command.                                                |

The commands and [`driveToPoseSetpoint`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#driveToPoseSetpoint%28org.wpilib.math.geometry.Pose2d%29) use the translation and rotation `PIDController`s from [`SwerveDriveConfig.withTranslationController(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTranslationController%28org.wpilib.math.controller.PIDController%29) and [`withRotationController(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withRotationController%28org.wpilib.math.controller.PIDController%29). Each command is a Commands v2 or Commands v3 `Command`, depending on which `SwerveDrive` you use, and all of them exist in both.

A fragment for your bindings. `driver` is a `CommandGamepad`:

```java
// Hold to align: drives to the pose for as long as the button is held.
driver.faceDown().whileTrue(drive.driveToPose(new Pose2d(2, 4, Rotation2d.ZERO)));

// Press to align: ends by itself within 5 cm and 3 degrees, so it can be used in a sequence or an auto.
driver.faceRight().onTrue(drive.driveToPose(new Pose2d(2, 4, Rotation2d.ZERO), Centimeters.of(5), Degrees.of(3)));
```

Use the version with tolerances whenever something has to happen after the robot arrives. The version without them never ends on its own.

{% hint style="success" %}
The auto-align gains, and the drive and azimuth motor gains, can be tuned from a dashboard without redeploying. See [Tune a swerve drive](../../how-to-tuning/live-tuning/swerve-drive.md).
{% endhint %}

## Following PathPlanner paths

[`setRobotRelativeChassisSpeeds`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29) has an overload that accepts a per-module drive-wheel feedforward `Force[]` (FL, FR, BL, BR order, matching module order) alongside the `ChassisVelocities`:

```java
drive.setRobotRelativeChassisSpeeds(speeds, feedforwardForces);
```

This exists specifically to plug into PathPlanner's `AutoBuilder.configure(...)`, whose `driveRobotRelative` consumer hands back a `DriveFeedforwards` alongside the requested `ChassisVelocities`. Its `linearForces()` is exactly the `Force[]` this overload expects:

```java
AutoBuilder.configure(
    drive::getPose,
    drive::resetOdometry,
    drive::getRobotRelativeSpeed,
    (speeds, feedforwards) -> drive.setRobotRelativeChassisSpeeds(speeds, feedforwards.linearForces()),
    new PPHolonomicDriveController(new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0)),
    RobotConfig.fromGUISettings(),
    () -> MatchState.getAlliance().map(alliance -> alliance == Alliance.RED).orElse(false),
    this);
```

Each module's drive `SmartMotorController` converts its share of the `Force[]` into the correct feedforward for whatever control mode it's using (voltage or torque-current) via [`SmartMotorControllerConfig.convertToVoltage(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#convertToVoltage%28org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Force%29)/[`convertToCurrent(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#convertToCurrent%28org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Force%29), which need [`withGearing(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withGearing%28double%29) and [`withMechanismCircumference(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMechanismCircumference%28org.wpilib.units.measure.Distance%29)/[`withWheelRadius(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withWheelRadius%28org.wpilib.units.measure.Distance%29) configured on that motor to do the conversion. Passing an empty `Force[]` (or just calling the original single-argument overload) skips the feedforward entirely, so existing code that only calls [`setRobotRelativeChassisSpeeds(speeds)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29) keeps working unchanged.

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/BroncBotz_2026/java/first/robot/subsystems/Swerve.java#L185-L200" %}

{% hint style="info" %}
[`SmartMotorController.setVelocity(velocity, force)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setVelocity%28org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.Force%29) is the underlying per-motor API this builds on, and it isn't specific to swerve: any velocity-controlled `SmartMotorController` with gearing and a mechanism circumference configured can take a feedforward `Force` the same way. A `null`/unset force falls back to plain velocity control, which is what [`getSetpointFeedforwardForce()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getSetpointFeedforwardForce%28%29) and the `SetpointForce` telemetry field then read back as empty/`0`.
{% endhint %}
