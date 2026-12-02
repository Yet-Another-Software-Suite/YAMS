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

| Parameter | Type                | Description                                                                                                                                                                                             |
| --------- | ------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `config`  | [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html) | Full drivetrain configuration including modules, kinematics, and gyro. Use [`yams.commands2.config.SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html) with the v2 drive and [`yams.commands3.config.SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SwerveDriveConfig.html) with the v3 drive. |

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
| Method                                                                             | Returns     | Description                                                                                                                 |
| ---------------------------------------------------------------------------------- | ----------- | --------------------------------------------------------------------------------------------------------------------------- |
| [`drive(Supplier<ChassisVelocities> robotRelativeChassisSpeeds)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#drive%28java.util.function.Supplier%29)                    | `Command`   | Continuously sets robot-relative chassis velocities from a supplier. Requires the drive's `Mechanism`. Runs until canceled. |
| [`driveToPose(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29)                                                         | `Command`   | Resets the PID controllers, then drives toward the field-relative `pose` until canceled. Stops the drive when canceled.     |
| [`driveToPose(Pose2d pose, Distance translationTolerance, Angle rotationTolerance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d,org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29) | `Command`   | Same, but ends once the robot is within both tolerances, then stops the drive.                                              |
| [`isNear(Pose2d pose, Distance translationTolerance, Angle rotationTolerance)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#isNear%28org.wpilib.math.geometry.Pose2d,org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29)      | `boolean`   | Whether the robot is within both tolerances of `pose`.                                                                      |
| [`stop()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#stop%28%29)                                                                           | `void`      | Commands zero chassis velocities.                                                                                           |
| [`getMechanism()`](https://javadocs.yassrobotics.com/yams/yams/commands3/swerve/SwerveDrive.html#getMechanism%28%29)                                                                   | `Mechanism` | The `Mechanism` set on the [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html).                                                                             |
{% endtab %}
{% endtabs %}

***

## Driving

| Method                                                                               | Returns                  | Description                                                                                                                                                                                                                                                                                                                                                                                                                   |
| ------------------------------------------------------------------------------------ | ------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`setRobotRelativeChassisSpeeds(ChassisVelocities speeds)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29)                            | `void`                   | Directly sets robot-relative velocities. Call from `periodic()` or a command.                                                                                                                                                                                                                                                                                                                                                 |
| [`setRobotRelativeChassisSpeeds(ChassisVelocities speeds, Force[] feedforwardForces)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities,org.wpilib.units.measure.Force[]%29) | `void`                   | Same, plus a per-module drive-wheel feedforward `Force`, FL/FR/BL/BR order (matching module order). Pass an empty array for no feedforward; any other length that does not match the module count throws `IllegalArgumentException`. Designed to plug PathPlanner's `AutoBuilder.configure(...)` `driveRobotRelative` consumer straight in: `(speeds, ff) -> drive.setRobotRelativeChassisSpeeds(speeds, ff.linearForces())`. |
| [`setFieldRelativeChassisSpeeds(ChassisVelocities speeds)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setFieldRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29)                            | `void`                   | Sets field-relative velocities, rotating them by [`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29), the robot's rotation from odometry, before applying.                                                                                                                                                                                                                                                                                                        |
| [`setSwerveModuleStates(SwerveModuleVelocity[] states)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setSwerveModuleStates%28org.wpilib.math.kinematics.SwerveModuleVelocity[]%29)                               | `void`                   | Directly commands module states, bypassing chassis-velocities-to-states kinematics.                                                                                                                                                                                                                                                                                                                                           |
| [`setSwerveModuleStates(SwerveModuleVelocity[] states, boolean force)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setSwerveModuleStates%28org.wpilib.math.kinematics.SwerveModuleVelocity[],boolean%29) | `void` | Same, optionally forcing the speeds through: forced, the modules' velocity deadband and cosine compensation are skipped, so every wheel drives its speed once it points the right way, even a slow one such as 0.1 m/s. A wheel asked for no speed holds its angle. Drive live tuning forces its setpoint. |
| [`setSwerveModuleStates(SwerveModuleVelocity[] states, Force[] feedforwardForces)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setSwerveModuleStates%28org.wpilib.math.kinematics.SwerveModuleVelocity[],org.wpilib.units.measure.Force[]%29)    | `void`                   | Same, plus a per-module drive-wheel feedforward `Force` (FL/FR/BL/BR order).                                                                                                                                                                                                                                                                                                                                                  |
| [`getStateFromRobotRelativeChassisSpeeds(ChassisVelocities speeds)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getStateFromRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29)                   | `SwerveModuleVelocity[]` | Converts robot-relative velocities to module states, desaturated by [`withMaximumModuleSpeed(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withMaximumModuleSpeed%28org.wpilib.units.measure.LinearVelocity%29) (and [`withMaximumChassisSpeed(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withMaximumChassisSpeed%28org.wpilib.units.measure.LinearVelocity,org.wpilib.units.measure.AngularVelocity%29) if set).                                                                                                                                                                                                                                                                                |
| [`lockPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#lockPose%28%29)                                                                         | `void`                   | Turns every module toward the robot center without driving it (the X pattern), making the robot hard to push. Uses [`SwerveModule.setAzimuthAngle(Rotation2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setAzimuthAngle%28org.wpilib.math.geometry.Rotation2d%29), which skips the velocity deadband, so the wheels actually turn. Call it every loop while locking, e.g. from a command.                                                                                                                                         |
| [`setAzimuthAngles(Rotation2d angle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setAzimuthAngles%28org.wpilib.math.geometry.Rotation2d%29)                                                 | `void`                   | Turns every module to `angle` without driving it, as for tuning the azimuth motors. Uses [`SwerveModule.setAzimuthAngle(Rotation2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setAzimuthAngle%28org.wpilib.math.geometry.Rotation2d%29), so the velocity deadband does not hold the wheels where they are, and records the desired states for telemetry. Used by swerve azimuth live tuning.                                                                                                                                      |

***

## Gyro

| Method                  | Returns      | Description                                                                                                                                                                                                                                                                                           |
| ----------------------- | ------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29)   | `Rotation3d` | The robot's attitude from the gyro (see [`SwerveDriveConfig.getGyroRotation3d()`](swerve-drive-config.md#gyro)). Its yaw (`getZ()`, or `toRotation2d()`) is the robot heading, wrapped to +/-180 degrees; its roll and pitch are the robot's tilt. In simulation, the simulated heading with no tilt. |
| [`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29)         | `Rotation2d` | The robot's rotation from odometry, the heading of [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29), which vision measurements correct. Field relative driving, [`getFieldRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getFieldRelativeSpeed%28%29), driving to a pose and [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html)'s heading control use it to turn field relative speeds into module states.                            |
| [`zeroOdometryHeading()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroOdometryHeading%28%29) | `void`       | Resets the odometry to the same position facing 0 (toward the red alliance), so [`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29) and field-relative "forward" read 0. The gyro is not changed.                                                                                                                                         |
| [`zeroGyro()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroGyro%28%29)            | `void`       | **Deprecated.** Same as [`zeroOdometryHeading()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroOdometryHeading%28%29). Use it instead, or [`resetOdometry(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29) to set the whole pose.                                                                                                                                                                                                                                                                      |

{% hint style="warning" %}
`getGyroAngle()` was removed from [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) and [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html). Use [`getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29) instead, e.g. [`drive.getGyroRotation3d().toRotation2d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29) for the heading as a `Rotation2d`.
{% endhint %}

***

## Auto-align (drive to pose)

| Method                                                                           | Returns             | Description                                                                                                                                                                                                                                                                                                          |
| -------------------------------------------------------------------------------- | ------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`driveToPoseSetpoint(Pose2d targetPose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#driveToPoseSetpoint%28org.wpilib.math.geometry.Pose2d%29)                                         | `ChassisVelocities` | Computes one loop's robot-relative `ChassisVelocities` toward `targetPose` using the configured PID controllers. Lower-level building block behind [`driveToPose(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29); reset the PID controllers yourself before looping on this. Throws [`SwerveDriveConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SwerveDriveConfigurationException.html) if either controller is not configured. |
| [`driveToPoseSetpoint(Pose2d targetPose, Pose2d currentPose, Rotation2d heading)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#driveToPoseSetpoint%28org.wpilib.math.geometry.Pose2d,org.wpilib.math.geometry.Pose2d,org.wpilib.math.geometry.Rotation2d%29) | `ChassisVelocities` | Same, from a given pose and heading (e.g. replayed from a log).                                                                                                                                                                                                                                                      |
| [`getDistanceFromPose(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getDistanceFromPose%28org.wpilib.math.geometry.Pose2d%29)                                               | `Distance`          | Distance from `pose` to the robot.                                                                                                                                                                                                                                                                                   |
| [`getAngleDifferenceFromPose(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getAngleDifferenceFromPose%28org.wpilib.math.geometry.Pose2d%29)                                        | `Angle`             | Heading difference between the robot and `pose`.                                                                                                                                                                                                                                                                     |
| [`setTranslationPID(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setTranslationPID%28org.wpilib.math.controller.PIDController%29)                                    | `void`              | Replaces the translation controller used by [`driveToPose(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29). Only resets the controller (clearing its integrator) if P, I, or D actually changed, so live tuning doesn't wipe accumulated state every loop.                                                                                                       |
| [`setRotationPID(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRotationPID%28org.wpilib.math.controller.PIDController%29)                                       | `void`              | Replaces the rotation controller used by [`driveToPose(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29), with the same change-detection guard as `setTranslationPID`.                                                                                                                                                                                            |
| [`resetTranslationPID()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetTranslationPID%28%29)                                                          | `void`              | Resets the translation controller's internal state (e.g. integrator).                                                                                                                                                                                                                                                |
| [`resetRotationPID()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetRotationPID%28%29)                                                             | `void`              | Resets the rotation controller's internal state.                                                                                                                                                                                                                                                                     |

{% hint style="info" %}
When both a translation and a rotation controller are configured, [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) publishes a live-tuning command at `Mechanisms/<name>/tuning` (a Commands v2 `Command` in v2, or a Commands v3 `Command` wrapped in a [`CommandTunable`](https://javadocs.yassrobotics.com/yams/yams/commands3/telemetry/CommandTunable.html) in v3; see [Telemetry & DataLog](swerve-drive.md#telemetry-and-datalog) below). Running it resets both PID controllers, then every loop checks a tunable `AutoAlignEnabled` boolean and, while `true`, drives toward a tunable target pose (`autoalign/setpoint/x`/`autoalign/setpoint/y`/`autoalign/setpoint/rot`). This is useful for tuning `withTranslationController`/`withRotationController` gains, or driving to an arbitrary pose, without redeploying code. The `TranslationP/I/D`/`RotationP/I/D` tuning entries are pre-seeded from the PID controllers passed to `withTranslationController`/`withRotationController` (not `0`), the same way [`SmartMotorControllerTelemetry`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetry.html) seeds its `kP`/`kI`/`kD` entries from the motor's configured PID.
{% endhint %}

***

## Odometry and pose

| Method                                                                        | Returns                  | Description                                                                                                                                                                                           |
| ----------------------------------------------------------------------------- | ------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29)                                                                   | `Pose2d`                 | Returns the current estimated robot pose.                                                                                                                                                             |
| [`resetOdometry(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29)                                                  | `void`                   | Resets the pose estimator to `pose`. The gyro is not changed: the pose estimator keeps the offset between the gyro and the pose, and field-relative driving uses [`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29), the pose's heading. |
| [`addVisionMeasurement(Pose2d pose, double timestamp)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#addVisionMeasurement%28org.wpilib.math.geometry.Pose2d,double%29)                         | `void`                   | Fuses a vision-derived pose into the estimator at `timestamp` (FPGA seconds).                                                                                                                         |
| [`addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#addVisionMeasurement%28org.wpilib.math.geometry.Pose2d,double,org.wpilib.math.linalg.Matrix%29) | `void`                   | Same, with per-measurement standard deviations.                                                                                                                                                       |
| [`setVisionMeasurementStdDevs(Matrix<N3, N1> stdDevs)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setVisionMeasurementStdDevs%28org.wpilib.math.linalg.Matrix%29)                         | `void`                   | Sets the estimator's default trust in vision measurements (x, y in meters, theta in radians).                                                                                                         |
| [`getRobotRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRobotRelativeSpeed%28%29)                                                     | `ChassisVelocities`      | Measured robot-relative velocities, from the module states.                                                                                                                                           |
| [`getFieldRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getFieldRelativeSpeed%28%29)                                                     | `ChassisVelocities`      | Measured field-relative velocities.                                                                                                                                                                   |
| [`getModuleStates()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModuleStates%28%29)                                                           | `SwerveModuleVelocity[]` | Returns the current state (speed and angle) of each module.                                                                                                                                           |
| [`getModulePositions()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModulePositions%28%29)                                                        | `SwerveModulePosition[]` | Returns the integrated position of each module.                                                                                                                                                       |
| [`getDesiredChassisSpeeds()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getDesiredChassisSpeeds%28%29)                                                   | `ChassisVelocities`      | Returns the last-commanded robot-relative setpoint (not a measurement).                                                                                                                               |
| [`getDesiredModuleStates()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getDesiredModuleStates%28%29)                                                    | `SwerveModuleVelocity[]` | Returns the last-commanded module states (not a measurement).                                                                                                                                         |
| [`getRobotRelativeChassisSpeedsFromState(SwerveModuleVelocity[])`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRobotRelativeChassisSpeedsFromState%28org.wpilib.math.kinematics.SwerveModuleVelocity[]%29)              | `ChassisVelocities`      | Converts an arbitrary set of module states back into robot-relative chassis velocities.                                                                                                               |
| [`getKinematics()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getKinematics%28%29)                                                             | `SwerveDriveKinematics`  | Builds a `SwerveDriveKinematics` from the module locations.                                                                                                                                           |
| [`getSimPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getSimPose%28%29)                                                                | `Pose2d`                 | Returns the simulated ground-truth pose. See below.                                                                                                                                                   |
| [`getField2d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getField2d%28%29)                                                                | `Field2d`                | Returns the `Field2d` the drive already publishes (at `Mechanisms/<name>/field`). Add your own `FieldObject2d`s to it instead of creating another `Field2d`.                                          |
| [`getModule(String moduleName)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModule%28java.lang.String%29)                                                | `Optional<SwerveModule>` | The module with the given name, if any.                                                                                                                                                               |
| [`getModules()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModules%28%29)                                                                | `SwerveModule[]`         | All modules of the drive.                                                                                                                                                                             |
| [`getConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getConfig%28%29)                                                                 | `SwerveDriveConfig<?>`   | The drive's configuration.                                                                                                                                                                            |
| [`getName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getName%28%29)                                                                   | `String`                 | The telemetry name of the drive.                                                                                                                                                                      |

{% hint style="warning" %}
[`getDesiredChassisSpeeds()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getDesiredChassisSpeeds%28%29) returns a **setpoint**, not the robot's actual measured motion: it is whatever was last passed to [`setRobotRelativeChassisSpeeds(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29) (directly, or via [`setFieldRelativeChassisSpeeds(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setFieldRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29)/[`drive(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#drive%28java.util.function.Supplier%29)), cached and republished every [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#updateTelemetry%28%29) call. If nothing has commanded the drive yet, it returns a zeroed `ChassisVelocities`. For the drive's actual measured speed, use [`getRobotRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRobotRelativeSpeed%28%29) / [`getFieldRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getFieldRelativeSpeed%28%29) instead.
{% endhint %}

{% hint style="info" %}
There is no direct accessor for the underlying `SwerveDrivePoseEstimator`. [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) owns it exclusively to avoid callers accidentally calling [`update(...)`](https://javadocs.yassrobotics.com/yams/yams/core/math/TrackingDifferentiator.html#update%28double%29)/`resetPosition(...)`/`resetPose(...)` on it directly (which would corrupt the pose estimate by feeding it duplicate or out-of-order samples, or desyncing it from the drive's gyro offset). Use [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29), [`resetOdometry(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29), and [`addVisionMeasurement(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#addVisionMeasurement%28org.wpilib.math.geometry.Pose2d,double%29) instead; they cover the estimator interactions [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html) supports.
{% endhint %}

{% hint style="info" %}
[`getSimPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getSimPose%28%29) returns a separate, ground-truth `Pose2d`, where the simulated robot is; it is **not** the same as [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29) (the noisy, gyro/odometry-fused estimate). It's updated in simulation by [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#simIterate%28%29), by integrating a `Twist2d` built from the modules' measured states (their simulated wheel speeds and angles, so a module still turning or speeding up moves the robot as it really would), and is also snapped to the given pose by [`resetOdometry(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29) so it stays in sync with the fused estimate. On a real robot it stays at the configured starting pose. This makes it a convenient "known truth" pose to feed into a simulated vision system (e.g. to generate synthetic AprilTag detections) so you can test vision code end-to-end without a physical camera.
{% endhint %}

***

## Lifecycle

| Method              | Returns | Description                                                                                                        |
| ------------------- | ------- | ------------------------------------------------------------------------------------------------------------------ |
| [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#updateTelemetry%28%29) | `void`  | Updates the pose estimator and publishes pose, module states, and speeds to NetworkTables. Call from `periodic()`. |
| [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#simIterate%28%29)      | `void`  | Advances the swerve physics simulation by one simulation period of its motor controllers, 20 ms by default. Call from `simulationPeriodic()`, or from a `Notifier` as often as that period. |

`simIterate()`, `updateTelemetry()`, `addVisionMeasurement(...)`, `setVisionMeasurementStdDevs(...)` and `resetOdometry(...)`, which change the pose estimator and the simulation, hold the drive's lock. So `simIterate()` can run from its own thread, such as a `Notifier` stepping the simulation every millisecond, while the robot loop updates telemetry and a vision thread adds measurements. Getters read the latest value without the lock. The gyro supplier runs while the lock is held, so it must never wait on another thread: see [Gyro](swerve-drive-config.md#gyro).

```java
// Every motor's config: new SmartMotorControllerConfig(...).withSimulationPeriod(Milliseconds.of(1))
Notifier simulation = new Notifier(drive::simIterate);
simulation.startPeriodic(0.001);
```

***

## Telemetry and DataLog

[`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#updateTelemetry%28%29) publishes the pose, the robot's rotation from odometry (`rotation`, a `Rotation2d`), the gyro's rotation (`gyro`, a `Rotation2d`), chassis speeds and module states to NetworkTables under `Mechanisms/<name>` at the verbosity configured via [`SwerveDriveConfig.withTelemetry(String name, TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29) (default `HIGH`). Tunable values are published under `Tuning/<name>`. It also calls [`SwerveModule.updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#updateTelemetry%28%29) for each module in the drive.

For full control over exactly which fields are published (including the auto-align PID gains `TranslationP/I/D`, `RotationP/I/D`, the tunable target pose fields `AutoAlignPoseX`/`AutoAlignPoseY`/`AutoAlignPoseRotation` (`autoalign/setpoint/x`, `autoalign/setpoint/y`, `autoalign/setpoint/rot`), the `AutoAlignEnabled` boolean, and the shared module tuning fields `ModulesDriveP/I/D`/`ModulesDriveKs/Kv/Ka`/`ModulesDriveVelocity`/`ModulesDriveTuningEnabled`/`ModulesDriveInPlace`/`ModulesDriveVoltage`/`ModulesDriveVoltageEnabled` (`modules/drive/feedback/p,i,d`, `modules/drive/feedforward/s,v,a`, `modules/drive/velocity`, `modules/drive/enabled`, `modules/drive/inplace`, `modules/drive/voltage/setpoint`, `modules/drive/voltage/enabled`) and `ModulesAzimuthP/I/D`/`ModulesAzimuthKs/Kv/Ka`/`ModulesAzimuthAngle`/`ModulesAzimuthTuningEnabled`/`ModulesAzimuthVoltage`/`ModulesAzimuthVoltageEnabled` (`modules/azimuth/feedback/p,i,d`, `modules/azimuth/feedforward/s,v,a`, `modules/azimuth/angle`, `modules/azimuth/enabled`, `modules/azimuth/voltage/setpoint`, `modules/azimuth/voltage/enabled`), all used by the live-tuning dashboard command), pass a [`SwerveDriveTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html) (`yams.core.telemetry`) to [`SwerveDriveConfig.withTelemetry(String name, SwerveDriveTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29). The module tuning fields apply to every module on the drive at once, not to a single module, and the feedback/feedforward gains are pre-seeded from the first module's configured PID controller and `SimpleMotorFeedforward`, not `0`. To additionally record fields to a WPILib DataLog (for offline review in AdvantageScope), call `.withDataLogName(String)` on that [`SwerveDriveTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html); see [SwerveDriveConfig](swerve-drive-config.md#datalog-telemetry).

{% hint style="warning" %}
`AutoAlignEnabled`, `ModulesDriveTuningEnabled`, and `ModulesAzimuthTuningEnabled` are mutually exclusive. applyTuningValues() reads which tuning modes are on, and a mode that is on turns the ones it outranks back off (priority: auto-align, then drive tuning, then azimuth tuning), forcing their NetworkTables value back to `false`. Auto-align drives to its target pose every loop. When the modes change, the new modes' setpoints are sent: drive tuning commands every module through [`SwerveDrive.setSwerveModuleStates(states, true)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setSwerveModuleStates%28org.wpilib.math.kinematics.SwerveModuleVelocity[],boolean%29), forced so the velocity deadband doesn't hold a slow setpoint such as 0.1 m/s at zero, at `0°` or, with `ModulesDriveInPlace`, tangent to its position around the robot center (its location angle plus `90°`) so a positive `ModulesDriveVelocity` spins the robot counter-clockwise; azimuth tuning turns every module to the tuned angle with `0` drive velocity; and with no mode on, every wheel is held where it is. After that, only values that changed are applied. `ModulesDriveVoltageEnabled` and `ModulesAzimuthVoltageEnabled`, while their tuning mode is on, drive the drive or azimuth motors at `ModulesDriveVoltage` or `ModulesAzimuthVoltage` volts instead, without their closed loops, as for characterizing them: the drive wheels point as for drive tuning and are not optimized, and the drive motors are held at the coupling velocity while the azimuth turns. A closed loop that runs on the SystemCore is stopped while its voltage is on and started again when it turns off. When the tuning command ends, [`SwerveDriveTelemetry.stopTuning(drive)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetry.html#stopTuning%28yams.core.mechanisms.swerve.SwerveDrive%29) turns every mode off and applies it once more, so a voltage stops and the wheels are held.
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
