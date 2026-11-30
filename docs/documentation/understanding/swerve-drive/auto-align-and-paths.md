---
icon: location-crosshairs
---

# Auto-align and paths

A [`SwerveDrive`](./) can drive itself to a pose on the field, and follow paths from a path planner with a feedforward force for each module. Both need the pose estimate, so call [`updateTelemetry()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#lifecycle) every loop.

## Auto-align

[`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) has a built-in field relative auto-align.

| Method                                 | What it does                                                                                                                             |
| -------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| [`driveToPose(Pose2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#commands)                  | Returns a `Command` that drives to the pose until it is interrupted, then stops the drive.                                               |
| [`driveToPose(Pose2d, Distance, Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#commands) | Returns a `Command` that drives to the pose and ends once the robot is within the distance and heading tolerances, then stops the drive. |
| [`isNear(Pose2d, Distance, Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#commands)      | Whether the robot is within the distance and heading tolerances of the pose.                                                             |
| [`driveToPoseSetpoint(Pose2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#auto-align-drive-to-pose)          | Computes the `ChassisVelocities` that drive toward the pose, for use in your own command.                                                |

The commands and [`driveToPoseSetpoint`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#auto-align-drive-to-pose) use the translation and rotation `PIDController`s from [`SwerveDriveConfig.withTranslationController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods) and [`withRotationController(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods). Each command is a Commands v2 or Commands v3 `Command`, depending on which [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) you use, and all of them exist in both.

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

[`setRobotRelativeChassisSpeeds`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving) has an overload that accepts a per-module drive-wheel feedforward `Force[]` (FL, FR, BL, BR order, matching module order) alongside the `ChassisVelocities`:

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

Each module's drive [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller) converts its share of the `Force[]` into the correct feedforward for whatever control mode it's using (voltage or torque-current) via [`SmartMotorControllerConfig.convertToVoltage(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#feedforward-conversion), which need [`withGearing(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) and [`withMechanismCircumference(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) configured on that motor to do the conversion. Passing an empty `Force[]` (or just calling the original single-argument overload) skips the feedforward entirely, so existing code that only calls [`setRobotRelativeChassisSpeeds(speeds)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving) keeps working unchanged.

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/BroncBotz_2026/java/first/robot/subsystems/Swerve.java#L185-L200" %}

{% hint style="info" %}
[`SmartMotorController.setVelocity(velocity, force)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#control) is the underlying per-motor API this builds on, and it isn't specific to swerve: any velocity-controlled [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller) with gearing and a mechanism circumference configured can take a feedforward `Force` the same way. A `null`/unset force falls back to plain velocity control, which is what `getSetpointFeedforwardForce()` and the `SetpointForce` telemetry field then read back as empty/`0`.
{% endhint %}
