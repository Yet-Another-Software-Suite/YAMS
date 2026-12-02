# SwerveDrive

**Package (robot code):** `yams.commands2.swerve` (Commands v2) or `yams.commands3.swerve` (Commands v3)\
**Extends:** [`yams.core.mechanisms.swerve.SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html)\
**Javadoc:** [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) (Commands v2), [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands3/swerve/SwerveDrive.html) (Commands v3)

Manages a complete swerve drivetrain: kinematics, module states, odometry via `SwerveDrivePoseEstimator`, and optional vision measurement fusion.

The state, odometry and simulation logic lives in [`yams.core.mechanisms.swerve.SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html), which robot code does not construct directly. Import the [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) from the package matching your command framework; it adds the `Subsystem` (v2) or `Mechanism` (v3) binding and the `Command` factories.

Java swerve APIs use the WPILib 2027 kinematics types: `ChassisVelocities` (formerly `ChassisSpeeds`) and `SwerveModuleVelocity` (formerly `SwerveModuleState`), both in `org.wpilib.math.kinematics`.

## Constructor

```java
SwerveDrive(SwerveDriveConfig config)
```

* **`config`** ([`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html)): Full drivetrain configuration including modules, kinematics, and gyro. Use [`yams.commands2.config.SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html) with the v2 drive and [`yams.commands3.config.SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SwerveDriveConfig.html) with the v3 drive.

On a real robot (not in simulation) the constructor throws `IllegalStateException` if no gyro was set with [`SwerveDriveConfig.withGyro(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyro%28java.util.function.Supplier%29).

***

## Commands

The command factories differ between the two frameworks.

{% tabs %}
{% tab title="Commands v2" %}
| Method                                                          | Returns     | Description                                                                                                                    |
| --------------------------------------------------------------- | ----------- | ------------------------------------------------------------------------------------------------------------------------------ |
| [`drive(Supplier<ChassisVelocities> robotRelativeChassisSpeeds)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#drive%28java.util.function.Supplier%29) | `Command`   | Continuously sets robot-relative chassis velocities from a supplier. Requires the drive's `Subsystem`. Runs until interrupted. |
| [`driveToPose(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29)                                      | `Command`   | Resets the translation/rotation PID controllers, then continuously drives toward the field-relative `pose` until interrupted.  |
| [`getSubsystem()`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#getSubsystem%28%29)                                                | `Subsystem` | The `Subsystem` set on the [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html).                                                                                |
{% endtab %}

{% tab title="Commands v3" %}
* **[`drive(Supplier<ChassisVelocities> robotRelativeChassisSpeeds)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#drive%28java.util.function.Supplier%29)** (returns `Command`): Continuously sets robot-relative chassis velocities from a supplier. Requires the drive's `Mechanism`. Runs until canceled.
* **[`driveToPose(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29)** (returns `Command`): Resets the PID controllers, then drives toward the field-relative `pose` until canceled. Stops the drive when canceled.
* **[`driveToPose(Pose2d pose, Distance translationTolerance, Angle rotationTolerance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d,org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29)** (returns `Command`): Same, but ends once the robot is within both tolerances, then stops the drive.
* **[`isNear(Pose2d pose, Distance translationTolerance, Angle rotationTolerance)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#isNear%28org.wpilib.math.geometry.Pose2d,org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29)** (returns `boolean`): Whether the robot is within both tolerances of `pose`.
* **[`stop()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#stop%28%29)**: Commands zero chassis velocities.
* **[`getMechanism()`](https://javadocs.yassrobotics.com/yams/yams/commands3/swerve/SwerveDrive.html#getMechanism%28%29)** (returns `Mechanism`): The `Mechanism` set on the [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html).
{% endtab %}
{% endtabs %}

***

## Driving

* **[`setRobotRelativeChassisSpeeds(ChassisVelocities speeds)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29)**: Directly sets robot-relative velocities. Call from `periodic()` or a command.
* **[`setRobotRelativeChassisSpeeds(ChassisVelocities speeds, Force[] feedforwardForces)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities,org.wpilib.units.measure.Force[]%29)**: Same, plus a per-module drive-wheel feedforward `Force`, FL/FR/BL/BR order (matching module order). Pass an empty array for no feedforward; any other length that does not match the module count throws `IllegalArgumentException`. Designed to plug PathPlanner's `AutoBuilder.configure(...)` `driveRobotRelative` consumer straight in: `(speeds, ff) -> drive.setRobotRelativeChassisSpeeds(speeds, ff.linearForces())`.
* **[`setFieldRelativeChassisSpeeds(ChassisVelocities speeds)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setFieldRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29)**: Sets field-relative velocities, rotating them by [`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29), the robot's rotation from odometry, before applying.
* **[`setSwerveModuleStates(SwerveModuleVelocity[] states)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setSwerveModuleStates%28org.wpilib.math.kinematics.SwerveModuleVelocity[]%29)**: Directly commands module states, bypassing chassis-velocities-to-states kinematics.
* **[`setSwerveModuleStates(SwerveModuleVelocity[] states, boolean force)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setSwerveModuleStates%28org.wpilib.math.kinematics.SwerveModuleVelocity[],boolean%29)**: Same, optionally forcing the states: forced, they are sent exactly as given, without optimization, the modules' velocity deadband or cosine compensation, so even a slow speed such as 0.1 m/s is driven. Drive live tuning forces its setpoint.
* **[`setSwerveModuleStates(SwerveModuleVelocity[] states, Force[] feedforwardForces)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setSwerveModuleStates%28org.wpilib.math.kinematics.SwerveModuleVelocity[],org.wpilib.units.measure.Force[]%29)**: Same, plus a per-module drive-wheel feedforward `Force` (FL/FR/BL/BR order).
* **[`getStateFromRobotRelativeChassisSpeeds(ChassisVelocities speeds)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getStateFromRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29)** (returns `SwerveModuleVelocity[]`): Converts robot-relative velocities to module states, desaturated by [`withMaximumModuleSpeed(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withMaximumModuleSpeed%28org.wpilib.units.measure.LinearVelocity%29) (and [`withMaximumChassisSpeed(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withMaximumChassisSpeed%28org.wpilib.units.measure.LinearVelocity,org.wpilib.units.measure.AngularVelocity%29) if set).
* **[`lockPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#lockPose%28%29)**: Turns every module toward the robot center without driving it (the X pattern), making the robot hard to push. Uses [`SwerveModule.setAzimuthAngle(Rotation2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setAzimuthAngle%28org.wpilib.math.geometry.Rotation2d%29), which skips the velocity deadband, so the wheels actually turn. Call it every loop while locking, e.g. from a command.
* **[`setAzimuthAngles(Rotation2d angle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setAzimuthAngles%28org.wpilib.math.geometry.Rotation2d%29)**: Turns every module to `angle` without driving it, as for tuning the azimuth motors. Uses [`SwerveModule.setAzimuthAngle(Rotation2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setAzimuthAngle%28org.wpilib.math.geometry.Rotation2d%29), so the velocity deadband does not hold the wheels where they are, and records the desired states for telemetry. Used by swerve azimuth live tuning.

***

## Gyro

* **[`getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29)** (returns `Rotation3d`): The robot's attitude from the gyro (see [`SwerveDriveConfig.getGyroRotation3d()`](swerve-drive-config.md#gyro)). Its yaw (`getZ()`, or `toRotation2d()`) is the robot heading, wrapped to +/-180 degrees; its roll and pitch are the robot's tilt. In simulation, the simulated heading with no tilt.
* **[`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29)** (returns `Rotation2d`): The robot's rotation from odometry, the heading of [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29), which vision measurements correct. Field relative driving, [`getFieldRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getFieldRelativeSpeed%28%29), driving to a pose and [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html)'s heading control use it to turn field relative speeds into module states.
* **[`zeroOdometryHeading()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroOdometryHeading%28%29)**: Resets the odometry to the same position facing 0 (toward the red alliance), so [`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29) and field-relative "forward" read 0. The gyro is not changed.
* **[`zeroGyro()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroGyro%28%29)**: **Deprecated.** Same as [`zeroOdometryHeading()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroOdometryHeading%28%29). Use it instead, or [`resetOdometry(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29) to set the whole pose.

{% hint style="warning" %}
`getGyroAngle()` was removed from [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) and [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html). Use [`getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29) instead, e.g. [`drive.getGyroRotation3d().toRotation2d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29) for the heading as a `Rotation2d`.
{% endhint %}

***

## Auto-align (drive to pose)

* **[`driveToPoseSetpoint(Pose2d targetPose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#driveToPoseSetpoint%28org.wpilib.math.geometry.Pose2d%29)** (returns `ChassisVelocities`): Computes one loop's robot-relative `ChassisVelocities` toward `targetPose` using the configured PID controllers. Lower-level building block behind [`driveToPose(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29); reset the PID controllers yourself before looping on this. Throws [`SwerveDriveConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SwerveDriveConfigurationException.html) if either controller is not configured.
* **[`driveToPoseSetpoint(Pose2d targetPose, Pose2d currentPose, Rotation2d heading)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#driveToPoseSetpoint%28org.wpilib.math.geometry.Pose2d,org.wpilib.math.geometry.Pose2d,org.wpilib.math.geometry.Rotation2d%29)** (returns `ChassisVelocities`): Same, from a given pose and heading (e.g. replayed from a log).
* **[`getDistanceFromPose(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getDistanceFromPose%28org.wpilib.math.geometry.Pose2d%29)** (returns `Distance`): Distance from `pose` to the robot.
* **[`getAngleDifferenceFromPose(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getAngleDifferenceFromPose%28org.wpilib.math.geometry.Pose2d%29)** (returns `Angle`): Heading difference between the robot and `pose`.
* **[`setTranslationPID(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setTranslationPID%28org.wpilib.math.controller.PIDController%29)**: Replaces the translation controller used by [`driveToPose(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29). Only resets the controller (clearing its integrator) if P, I, or D actually changed, so live tuning doesn't wipe accumulated state every loop.
* **[`setRotationPID(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRotationPID%28org.wpilib.math.controller.PIDController%29)**: Replaces the rotation controller used by [`driveToPose(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29), with the same change-detection guard as `setTranslationPID`.
* **[`resetTranslationPID()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetTranslationPID%28%29)**: Resets the translation controller's internal state (e.g. integrator).
* **[`resetRotationPID()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetRotationPID%28%29)**: Resets the rotation controller's internal state.

{% hint style="info" %}
When both a translation and a rotation controller are set, [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) publishes a live tuning command at `Mechanisms/<name>/tuning`. In v2 it's a Commands v2 `Command`. In v3 it's a Commands v3 `Command` wrapped in a [`CommandTunable`](https://javadocs.yassrobotics.com/yams/yams/commands3/telemetry/CommandTunable.html). See [Telemetry & DataLog](swerve-drive.md#telemetry-and-datalog) below.

* Running it resets both PID controllers.
* Then, every loop, while a tunable `AutoAlignEnabled` boolean is `true`, it drives toward a tunable target pose (`autoalign/setpoint/x`, `/y`, `/rot`).
* Use it to tune the `withTranslationController` and `withRotationController` gains (or drive to any pose) without redeploying.
* The `TranslationP/I/D` and `RotationP/I/D` entries start from the PID controllers passed to `withTranslationController` and `withRotationController` (not `0`), the same way [`SmartMotorControllerTelemetry`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetry.html) starts its `kP`/`kI`/`kD` from the motor's PID.
{% endhint %}

***

## Odometry and pose

* **[`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29)** (returns `Pose2d`): Returns the current estimated robot pose.
* **[`resetOdometry(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29)**: Resets the pose estimator to `pose`. The gyro is not changed: the pose estimator keeps the offset between the gyro and the pose, and field-relative driving uses [`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29), the pose's heading.
* **[`addVisionMeasurement(Pose2d pose, double timestamp)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#addVisionMeasurement%28org.wpilib.math.geometry.Pose2d,double%29)**: Fuses a vision-derived pose into the estimator at `timestamp` (FPGA seconds).
* **[`addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#addVisionMeasurement%28org.wpilib.math.geometry.Pose2d,double,org.wpilib.math.linalg.Matrix%29)**: Same, with per-measurement standard deviations.
* **[`setVisionMeasurementStdDevs(Matrix<N3, N1> stdDevs)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setVisionMeasurementStdDevs%28org.wpilib.math.linalg.Matrix%29)**: Sets the estimator's default trust in vision measurements (x, y in meters, theta in radians).
* **[`getRobotRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRobotRelativeSpeed%28%29)** (returns `ChassisVelocities`): Measured robot-relative velocities, from the module states.
* **[`getFieldRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getFieldRelativeSpeed%28%29)** (returns `ChassisVelocities`): Measured field-relative velocities.
* **[`getModuleStates()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModuleStates%28%29)** (returns `SwerveModuleVelocity[]`): Returns the current state (speed and angle) of each module.
* **[`getModulePositions()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModulePositions%28%29)** (returns `SwerveModulePosition[]`): Returns the integrated position of each module.
* **[`getDesiredChassisSpeeds()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getDesiredChassisSpeeds%28%29)** (returns `ChassisVelocities`): Returns the last-commanded robot-relative setpoint (not a measurement).
* **[`getDesiredModuleStates()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getDesiredModuleStates%28%29)** (returns `SwerveModuleVelocity[]`): Returns the last-commanded module states (not a measurement).
* **[`getRobotRelativeChassisSpeedsFromState(SwerveModuleVelocity[])`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRobotRelativeChassisSpeedsFromState%28org.wpilib.math.kinematics.SwerveModuleVelocity[]%29)** (returns `ChassisVelocities`): Converts an arbitrary set of module states back into robot-relative chassis velocities.
* **[`getKinematics()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getKinematics%28%29)** (returns `SwerveDriveKinematics`): Builds a `SwerveDriveKinematics` from the module locations.
* **[`getSimPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getSimPose%28%29)** (returns `Pose2d`): Returns the simulated ground-truth pose. See below.
* **[`getField2d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getField2d%28%29)** (returns `Field2d`): Returns the `Field2d` the drive already publishes (at `Mechanisms/<name>/field`). Add your own `FieldObject2d`s to it instead of creating another `Field2d`.
* **[`getModule(String moduleName)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModule%28java.lang.String%29)** (returns `Optional<SwerveModule>`): The module with the given name, if any.
* **[`getModules()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModules%28%29)** (returns `SwerveModule[]`): All modules of the drive.
* **[`getConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getConfig%28%29)** (returns `SwerveDriveConfig<?>`): The drive's configuration.
* **[`getName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getName%28%29)** (returns `String`): The telemetry name of the drive.

{% hint style="warning" %}
[`getDesiredChassisSpeeds()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getDesiredChassisSpeeds%28%29) returns a **setpoint**, not the robot's actual measured motion: it is whatever was last passed to [`setRobotRelativeChassisSpeeds(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29) (directly, or via [`setFieldRelativeChassisSpeeds(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setFieldRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29)/[`drive(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#drive%28java.util.function.Supplier%29)), cached and republished every [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#updateTelemetry%28%29) call. If nothing has commanded the drive yet, it returns a zeroed `ChassisVelocities`. For the drive's actual measured speed, use [`getRobotRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRobotRelativeSpeed%28%29) / [`getFieldRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getFieldRelativeSpeed%28%29) instead.
{% endhint %}

{% hint style="info" %}
There's no way to get the underlying `SwerveDrivePoseEstimator` directly. [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) keeps it to itself, so callers can't accidentally call `update(...)`, `resetPosition(...)` or `resetPose(...)` on it. Those would corrupt the pose estimate, by feeding it duplicate or out-of-order samples, or by losing the drive's gyro offset.

Use [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29), [`resetOdometry(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29) and [`addVisionMeasurement(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#addVisionMeasurement%28org.wpilib.math.geometry.Pose2d,double%29) instead. They cover everything `SwerveDrive` supports.
{% endhint %}

{% hint style="info" %}
[`getSimPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getSimPose%28%29) returns a separate, ground-truth `Pose2d`: where the simulated robot really is. It's **not** the same as [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29), the noisy estimate fused from the gyro and odometry.

* In simulation, [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#simIterate%28%29) updates it from a `Twist2d` built from the modules' measured states (their simulated wheel speeds and angles). So a module still turning or speeding up moves the robot as it really would.
* [`resetOdometry(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29) also snaps it to the given pose, so it stays in sync with the estimate.
* On a real robot, it stays at the configured starting pose.

That makes it a handy "known truth" pose for a simulated vision system (for example, to make fake AprilTag detections), so you can test vision code without a camera.
{% endhint %}

***

## Lifecycle

* **[`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#updateTelemetry%28%29)**: Updates the pose estimator and publishes pose, module states, and speeds to NetworkTables. Call from `periodic()`.
* **[`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#simIterate%28%29)**: Advances the swerve physics simulation by one simulation period of its motor controllers, 20 ms by default. Call from `simulationPeriodic()`, or from a `Notifier` as often as that period.

`simIterate()`, `updateTelemetry()`, `addVisionMeasurement(...)`, `setVisionMeasurementStdDevs(...)` and `resetOdometry(...)` change the pose estimator and the simulation, so they hold the drive's lock.

* So `simIterate()` can run from its own thread, such as a `Notifier` stepping the simulation every millisecond, while the robot loop updates telemetry and a vision thread adds measurements.
* Getters read the latest value without the lock.
* The gyro supplier runs while the lock is held, so it must never wait on another thread. See [Gyro](swerve-drive-config.md#gyro).

```java
// Every motor's config: new SmartMotorControllerConfig(...).withSimulationPeriod(Milliseconds.of(1))
Notifier simulation = new Notifier(drive::simIterate);
simulation.startPeriodic(0.001);
```

***

## Telemetry and DataLog

[`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#updateTelemetry%28%29) publishes the pose, the robot's rotation from odometry (`rotation`, a `Rotation2d`), the gyro's rotation (`gyro`, a `Rotation2d`), chassis speeds and module states to NetworkTables under `Mechanisms/<name>` at the verbosity configured via [`SwerveDriveConfig.withTelemetry(String name, TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29) (default `HIGH`). Tunable values are published under `Tuning/<name>`. It also calls [`SwerveModule.updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#updateTelemetry%28%29) for each module in the drive.

For full control over which fields are published, pass a [`SwerveDriveTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html) (`yams.core.telemetry`) to [`SwerveDriveConfig.withTelemetry(String name, SwerveDriveTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29). That covers the fields the live tuning command uses:

* the auto-align PID gains `TranslationP/I/D` and `RotationP/I/D`
* the tunable target pose `AutoAlignPoseX`/`AutoAlignPoseY`/`AutoAlignPoseRotation` (`autoalign/setpoint/x`, `/y`, `/rot`), and the `AutoAlignEnabled` boolean
* the shared drive tuning fields `ModulesDriveP/I/D`, `ModulesDriveKs/Kv/Ka`, `ModulesDriveVelocity`, `ModulesDriveTuningEnabled`, `ModulesDriveInPlace`, `ModulesDriveVoltage` and `ModulesDriveVoltageEnabled` (`modules/drive/feedback/p,i,d`, `modules/drive/feedforward/s,v,a`, `modules/drive/velocity`, `modules/drive/enabled`, `modules/drive/inplace`, `modules/drive/voltage/setpoint`, `modules/drive/voltage/enabled`)
* the shared azimuth tuning fields `ModulesAzimuthP/I/D`, `ModulesAzimuthKs/Kv/Ka`, `ModulesAzimuthAngle`, `ModulesAzimuthTuningEnabled`, `ModulesAzimuthVoltage` and `ModulesAzimuthVoltageEnabled` (`modules/azimuth/feedback/p,i,d`, `modules/azimuth/feedforward/s,v,a`, `modules/azimuth/angle`, `modules/azimuth/enabled`, `modules/azimuth/voltage/setpoint`, `modules/azimuth/voltage/enabled`)

The module tuning fields apply to every module on the drive at once, not to one module. Their gains start from the first module's PID controller and `SimpleMotorFeedforward`, not `0`. To also record fields to a WPILib DataLog (to review later in AdvantageScope), call `.withDataLogName(String)` on that `SwerveDriveTelemetryConfig`. See [SwerveDriveConfig](swerve-drive-config.md#datalog-telemetry).

{% hint style="warning" %}
`AutoAlignEnabled`, `ModulesDriveTuningEnabled` and `ModulesAzimuthTuningEnabled` can't be on together. `applyTuningValues()` reads which modes are on, and a mode that's on turns off the ones it outranks (auto-align, then drive tuning, then azimuth tuning), setting their NetworkTables value back to `false`.

* **Auto-align** drives to its target pose every loop.
* **When the modes change**, the new modes' setpoints are sent:
  * **Drive tuning** commands every module through [`SwerveDrive.setSwerveModuleStates(states, true)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setSwerveModuleStates%28org.wpilib.math.kinematics.SwerveModuleVelocity[],boolean%29). It's forced, so the velocity deadband doesn't hold a slow setpoint such as 0.1 m/s at zero. The modules point at `0°`, or with `ModulesDriveInPlace`, tangent to their position around the robot's center (their location angle plus `90°`), so a positive `ModulesDriveVelocity` spins the robot counterclockwise.
  * **Azimuth tuning** turns every module to exactly the tuned angle, with `0` drive velocity. It's forced too, so optimization never turns a wheel to the opposite angle.
  * **No mode on:** every wheel is held where it is.
* After that, only values that changed are applied.
* **Voltage:** `ModulesDriveVoltageEnabled` and `ModulesAzimuthVoltageEnabled`, while their tuning mode is on, drive the drive or azimuth motors at `ModulesDriveVoltage` or `ModulesAzimuthVoltage` volts instead, without their closed loops, as for characterizing them. The drive wheels point as for drive tuning and aren't optimized. The drive motors are held at the coupling velocity while the azimuth turns. A closed loop that runs on the SystemCore is stopped while its voltage is on, and started again when it turns off.
* **When the tuning command ends**, [`SwerveDriveTelemetry.stopTuning(drive)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetry.html#stopTuning%28yams.core.mechanisms.swerve.SwerveDrive%29) turns every mode off and applies it once more. So a voltage stops, and the wheels are held.
{% endhint %}

***

## Example usage

{% tabs %}
{% tab title="Commands v2" %}
```java
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.kinematics.ChassisVelocities;
import java.util.function.Supplier;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;

public class SwerveSubsystem extends SubsystemBase {
    private final SwerveDrive m_drive;

    public SwerveSubsystem() {
        m_drive = new SwerveDrive(new SwerveDriveConfig(this, fl, fr, bl, br)
            .withGyro(m_gyro::getRotation3d));
    }

    public Command driveCommand(Supplier<ChassisVelocities> robotRelativeSpeeds) {
        return m_drive.drive(robotRelativeSpeeds);
    }

    public Command lock() {
        return run(m_drive::lockPose);
    }

    @Override
    public void periodic() {
        m_drive.updateTelemetry();
    }

    @Override
    public void simulationPeriodic() {
        m_drive.simIterate();
    }
}
```
{% endtab %}

{% tab title="Commands v3" %}
```java
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.kinematics.ChassisVelocities;
import java.util.function.Supplier;
import yams.commands3.config.SwerveDriveConfig;
import yams.commands3.swerve.SwerveDrive;

public class SwerveMechanism implements Mechanism {
    private final SwerveDrive m_drive;

    public SwerveMechanism() {
        m_drive = new SwerveDrive(new SwerveDriveConfig(this, fl, fr, bl, br)
            .withGyro(m_gyro::getRotation3d));
    }

    public Command driveCommand(Supplier<ChassisVelocities> robotRelativeSpeeds) {
        return m_drive.drive(robotRelativeSpeeds);
    }

    public Command lock() {
        return run(coroutine -> {
            while (true) {
                m_drive.lockPose();
                coroutine.yield();
            }
        }).named("Swerve Lock");
    }

    // Called from the robot's periodic loop.
    public void periodic() {
        m_drive.updateTelemetry();
    }

    public void simulationPeriodic() {
        m_drive.simIterate();
    }
}
```
{% endtab %}
{% endtabs %}

Full examples: [Commands v2 `SwerveSubsystem`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/SwerveSubsystem.java) and [Commands v3 `SwerveMechanism`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands3/simple_robot-2027/src/main/java/first/robot/mechanisms/SwerveMechanism.java).

***

## See also

* [SwerveDriveConfig](swerve-drive-config.md)
* [SwerveModule](swerve-module.md)
* [SwerveInputStream](swerve-input-stream.md)
* [C++ SwerveDrive](../../c++-reference/swerve/swerve-drive.md)
