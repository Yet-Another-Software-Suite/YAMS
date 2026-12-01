# MecanumDrive

**Package (robot code):** `yams.commands2.mecanum` (Commands v2) or `yams.commands3.mecanum` (Commands v3)\
**Extends:** `yams.core.mechanisms.mecanum.MecanumDrive`\
**Javadoc:** [`MecanumDrive`](https://javadocs.yassrobotics.com/yams/yams/commands2/mecanum/MecanumDrive.html) (Commands v2), [`MecanumDrive`](https://javadocs.yassrobotics.com/yams/yams/commands3/mecanum/MecanumDrive.html) (Commands v3)

Manages a four wheel mecanum drivetrain: kinematics, wheel velocities, odometry with `MecanumDrivePoseEstimator`, and vision measurement fusion. It drives the wheels closed loop, with each wheel's velocity controller, or open loop at duty cycles or voltages, like WPILib's `MecanumDrive`.

The state, odometry and simulation logic lives in `yams.core.mechanisms.mecanum.MecanumDrive`, which robot code does not construct directly. Import the `MecanumDrive` from the package matching your command framework; it adds the `Subsystem` (v2) or `Mechanism` (v3) binding and the `Command` factories.

Wheels are always in front left, front right, back left, back right (FL, FR, BL, BR) order, the order WPILib's `MecanumDriveKinematics` takes them in. X is forward and Y is left; counterclockwise rotation is positive.

## Constructor

```java
MecanumDrive(MecanumDriveConfig config)
```

| Parameter | Type                 | Description                                                                                                                                                    |
| --------- | -------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `config`  | `MecanumDriveConfig` | The four wheel motors and locations, gyro and drive settings. Use `yams.commands2.config.MecanumDriveConfig` with the v2 drive and `yams.commands3.config.MecanumDriveConfig` with the v3 drive. |

The constructor throws `IllegalArgumentException` unless the config has four wheel motors and four wheel locations. On a real robot (not in simulation) it throws `IllegalStateException` if no gyro was set with `MecanumDriveConfig.withGyro(...)`.

***

## Commands

`drive` and `driveFieldRelative` are closed loop when given `ChassisVelocities`, and open loop when given three axes.

{% tabs %}
{% tab title="Commands v2" %}
| Method                                                                             | Returns     | Description                                                                                                                          |
| ---------------------------------------------------------------------------------- | ----------- | ------------------------------------------------------------------------------------------------------------------------------------ |
| `drive(Supplier<ChassisVelocities> robotRelativeChassisSpeeds)`                    | `Command`   | Closed loop: sets robot relative chassis velocities from a supplier, such as a [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html), every loop until interrupted.    |
| `drive(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rotation)`               | `Command`   | Open loop: calls `driveCartesian(x, y, rotation)` every loop until interrupted. Each axis is in [-1, 1].                              |
| `driveFieldRelative(Supplier<ChassisVelocities> fieldRelativeChassisSpeeds)`       | `Command`   | Closed loop: sets field relative chassis velocities every loop until interrupted.                                                    |
| `driveFieldRelative(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rotation)`  | `Command`   | Open loop: calls `driveCartesian(x, y, rotation, getRotation())`, so `x` and `y` are along the field.                                 |
| `driveToPose(Pose2d pose)`                                                         | `Command`   | Resets the PID controllers, then drives toward the field relative `pose` until interrupted. Stops the drive when interrupted.         |
| `driveToPose(Pose2d pose, Distance translationTolerance, Angle rotationTolerance)` | `Command`   | Same, but ends once the robot is within both tolerances, then stops the drive.                                                       |
| `getSubsystem()`                                                                   | `Subsystem` | The `Subsystem` set on the `MecanumDriveConfig`.                                                                                     |
{% endtab %}

{% tab title="Commands v3" %}
| Method                                                                             | Returns     | Description                                                                                                                 |
| ---------------------------------------------------------------------------------- | ----------- | --------------------------------------------------------------------------------------------------------------------------- |
| `drive(Supplier<ChassisVelocities> robotRelativeChassisSpeeds)`                    | `Command`   | Closed loop: sets robot relative chassis velocities from a supplier every loop. Requires the drive's `Mechanism`.           |
| `drive(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rotation)`               | `Command`   | Open loop: calls `driveCartesian(x, y, rotation)` every loop. Each axis is in [-1, 1].                                      |
| `driveFieldRelative(Supplier<ChassisVelocities> fieldRelativeChassisSpeeds)`       | `Command`   | Closed loop: sets field relative chassis velocities every loop.                                                             |
| `driveFieldRelative(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rotation)`  | `Command`   | Open loop: calls `driveCartesian(x, y, rotation, getRotation())`.                                                           |
| `driveToPose(Pose2d pose)`                                                         | `Command`   | Resets the PID controllers, then drives toward the field relative `pose` until canceled. Stops the drive when canceled.     |
| `driveToPose(Pose2d pose, Distance translationTolerance, Angle rotationTolerance)` | `Command`   | Same, but ends once the robot is within both tolerances, then stops the drive.                                              |
| `getMechanism()`                                                                   | `Mechanism` | The `Mechanism` set on the `MecanumDriveConfig`.                                                                            |
{% endtab %}
{% endtabs %}

***

## Driving closed loop

| Method                                                                                        | Returns                       | Description                                                                                                                                                                                                                      |
| --------------------------------------------------------------------------------------------- | ----------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `setRobotRelativeChassisSpeeds(ChassisVelocities speeds)`                                     | `void`                        | Sets robot relative velocities. Call from `periodic()` or a command.                                                                                                                                                             |
| `setRobotRelativeChassisSpeeds(ChassisVelocities speeds, Force[] feedforwardForces)`          | `void`                        | Same, plus a drive wheel feedforward `Force` per wheel, FL/FR/BL/BR order. Pass an empty array for no feedforward; any other length but four throws `IllegalArgumentException`.                                                 |
| `setFieldRelativeChassisSpeeds(ChassisVelocities speeds)`                                     | `void`                        | Sets field relative velocities, rotating them by `getRotation()`, the robot's rotation from odometry.                                                                                                                            |
| `setWheelVelocities(MecanumDriveWheelVelocities velocities)`                                  | `void`                        | Drives each wheel at a velocity with its closed loop controller, bypassing the kinematics.                                                                                                                                       |
| `setWheelVelocities(MecanumDriveWheelVelocities velocities, Force[] feedforwardForces)`       | `void`                        | Same, plus a feedforward `Force` per wheel.                                                                                                                                                                                      |
| `getWheelVelocitiesFromRobotRelativeChassisSpeeds(ChassisVelocities speeds)`                  | `MecanumDriveWheelVelocities` | Converts robot relative velocities to wheel velocities, about the center of rotation if one is set, desaturated by `withMaximumWheelSpeed(...)` (and `withMaximumChassisSpeed(...)` if set) so the direction of travel is kept. |
| `getRobotRelativeChassisSpeedsFromWheelVelocities(MecanumDriveWheelVelocities velocities)`    | `ChassisVelocities`           | Forward kinematics.                                                                                                                                                                                                              |
| `stop()`                                                                                      | `void`                        | Commands zero chassis velocities, holding the wheels still with their closed loop controllers.                                                                                                                                  |

Every closed loop command starts a wheel's closed loop controller again if open loop driving stopped it.

***

## Driving open loop

These work like WPILib's `org.wpilib.drive.MecanumDrive`: the same clamping to [-1, 1], gyro compensation, scaling down only when a wheel would exceed 1, deadband (default 0.02) and maximum output (default 1). The wheel signs follow WPILib's `MecanumDriveKinematics`, so a positive `ySpeed` drives left and a positive `zRotation` turns counterclockwise, and odometry agrees with the motion.

A closed loop controller run on the SystemCore, such as a Nova's or an A301's, would replace a duty cycle on its next loop, so each wheel stops it before driving open loop.

| Method                                                                                       | Returns           | Description                                                                                                                            |
| -------------------------------------------------------------------------------------------- | ----------------- | -------------------------------------------------------------------------------------------------------------------------------------- |
| `driveCartesian(double xSpeed, double ySpeed, double zRotation)`                             | `void`            | Drives robot relative. Each input is in [-1, 1].                                                                                       |
| `driveCartesian(double xSpeed, double ySpeed, double zRotation, Rotation2d gyroAngle)`       | `void`            | Same, with the inputs turned by `gyroAngle`. Pass `getRotation()` to drive field relative.                                             |
| `drivePolar(double magnitude, Rotation2d angle, double zRotation)`                           | `void`            | Drives at `magnitude` in the direction `angle`, counterclockwise from forward.                                                         |
| `static driveCartesianIK(double xSpeed, double ySpeed, double zRotation)`                    | `WheelVelocities` | The wheel duty cycles `driveCartesian` sends, as WPILib's `MecanumDrive.WheelVelocities`.                                              |
| `static driveCartesianIK(double xSpeed, double ySpeed, double zRotation, Rotation2d gyroAngle)` | `WheelVelocities` | Same, turned by `gyroAngle`.                                                                                                        |
| `setDeadband(double deadband)`                                                               | `void`            | Deadband applied to `xSpeed` and `ySpeed`.                                                                                             |
| `setMaxOutput(double maxOutput)`                                                             | `void`            | Multiplies every duty cycle `driveCartesian` sends.                                                                                    |
| `stopMotor()`                                                                                | `void`            | Sets every wheel's duty cycle to 0.                                                                                                    |
| `setWheelDutyCycles(double frontLeft, double frontRight, double backLeft, double backRight)` | `void`            | Drives each wheel at a duty cycle.                                                                                                     |
| `setWheelVoltages(Voltage frontLeft, Voltage frontRight, Voltage backLeft, Voltage backRight)` | `void`          | Drives each wheel at a voltage, as for characterizing the drive.                                                                       |

***

## Gyro

| Method                  | Returns      | Description                                                                                                                                                                      |
| ----------------------- | ------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `getGyroRotation3d()`   | `Rotation3d` | The robot's attitude from the gyro. Its yaw is the robot heading; its roll and pitch are the robot's tilt. In simulation, the simulated heading with no tilt.                    |
| `getRotation()`         | `Rotation2d` | The robot's rotation from odometry, the heading of `getPose()`, which vision measurements correct. Field relative driving, driving to a pose and [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html) use it.      |
| `zeroOdometryHeading()` | `void`       | Resets the odometry to the same position facing 0 (toward the red alliance). The gyro is not changed.                                                                            |
| `zeroGyro()`            | `void`       | Same as `zeroOdometryHeading()`.                                                                                                                                                 |

***

## Auto-align (drive to pose)

| Method                                                                           | Returns             | Description                                                                                                                                                          |
| -------------------------------------------------------------------------------- | ------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `driveToPoseSetpoint(Pose2d targetPose)`                                         | `ChassisVelocities` | One loop's robot relative velocities toward `targetPose` from the configured PID controllers. Throws `MecanumDriveConfigurationException` if either is not configured. |
| `driveToPoseSetpoint(Pose2d targetPose, Pose2d currentPose, Rotation2d heading)` | `ChassisVelocities` | Same, from a given pose and heading (e.g. replayed from a log).                                                                                                      |
| `isNear(Pose2d pose, Distance translationTolerance, Angle rotationTolerance)`    | `boolean`           | Whether the robot is within both tolerances of `pose`.                                                                                                               |
| `getDistanceFromPose(Pose2d pose)`                                               | `Distance`          | Distance from `pose` to the robot.                                                                                                                                   |
| `getAngleDifferenceFromPose(Pose2d pose)`                                        | `Angle`             | Heading difference between the robot and `pose`.                                                                                                                     |
| `setTranslationPID(PIDController controller)` / `setRotationPID(PIDController controller)` | `void`    | Replace a drive to pose controller, resetting it only if its gains changed.                                                                                          |
| `resetTranslationPID()` / `resetRotationPID()`                                   | `void`              | Reset a controller's internal state.                                                                                                                                 |

***

## Odometry and vision

| Method                                                                                        | Returns                       | Description                                                                                    |
| --------------------------------------------------------------------------------------------- | ----------------------------- | ---------------------------------------------------------------------------------------------- |
| `getPose()`                                                                                   | `Pose2d`                      | The estimated pose, from the wheels and gyro, or from the [odometry pods](odometry-pods.md) if set. |
| `resetOdometry(Pose2d pose)`                                                                  | `void`                        | Resets the pose. The gyro is not changed.                                                      |
| `addVisionMeasurement(Pose2d robotPose, double timestamp)`                                    | `void`                        | Fuses a vision pose into the estimate.                                                         |
| `addVisionMeasurement(Pose2d robotPose, double timestamp, Matrix<N3, N1> stdDevs)`            | `void`                        | Same, with standard deviations for this measurement.                                           |
| `setVisionMeasurementStdDevs(Matrix<N3, N1> stdDevs)`                                         | `void`                        | Sets how much vision measurements are trusted.                                                 |
| `getRobotRelativeSpeed()` / `getFieldRelativeSpeed()`                                         | `ChassisVelocities`           | Measured chassis speed, from the wheel velocities.                                             |
| `getWheelPositions()`                                                                         | `MecanumDriveWheelPositions`  | Distance each wheel has driven.                                                                |
| `getWheelVelocities()`                                                                        | `MecanumDriveWheelVelocities` | Measured wheel velocities.                                                                     |
| `getDesiredChassisSpeeds()` / `getDesiredWheelVelocities()`                                   | various                       | The last commanded setpoints.                                                                  |
| `getKinematics()`                                                                             | `MecanumDriveKinematics`      | Kinematics built from the wheel locations.                                                     |
| `getSimPose()`                                                                                | `Pose2d`                      | In simulation, where the simulated robot is, moved by the wheels' measured velocities.          |

***

## Telemetry and simulation

Call `updateTelemetry()` every loop, from `periodic()`, and `simIterate()` from `simulationPeriodic()`. `updateTelemetry()` also updates the pose estimator.

`simIterate()`, `updateTelemetry()`, `addVisionMeasurement(...)`, `setVisionMeasurementStdDevs(...)` and `resetOdometry(...)`, which change the pose estimator and the simulation, hold the drive's lock. So `simIterate()` can run from its own thread, such as a `Notifier` stepping the simulation every millisecond, while the robot loop updates telemetry and a vision thread adds measurements. Getters read the latest value without the lock. The gyro supplier and the odometry pods' encoders are read while the lock is held, so they must never wait on another thread: see [Gyro](mecanum-drive-config.md#gyro).

```java
// Every motor's config: new SmartMotorControllerConfig(...).withSimulationPeriod(Milliseconds.of(1))
Notifier simulation = new Notifier(drive::simIterate);
simulation.startPeriodic(0.001);
```

The drive publishes under `Mechanisms/<name>` with `.type` `MecanumDrive`: `pose`, `rotation`, `gyro`, `chassis/desired`, `chassis/current`, `chassis/field`, `wheels/desired`, `wheels/current`, `wheels/positions` and `maxWheelVelocity`, chosen by `MecanumDriveTelemetryConfig` or the telemetry verbosity. Each wheel motor publishes its own telemetry under `Mechanisms/<name>/motors/<motor>`, by the motor's telemetry name. The `Field2d` at `Mechanisms/<name>/field` shows the robot; `getField2d()` returns it.

With both drive to pose controllers configured, a `Live Tuning` command is published under `Tuning/<name>`. It tunes the drive to pose gains and drives to a target pose (`autoalign/...`), and tunes every wheel's drive gains, drives every wheel at a velocity (`wheels/drive/velocity`) or voltage (`wheels/drive/voltage/...`), and can spin the robot in place (`wheels/drive/inplace`). Auto-align turns wheel drive tuning off.

| Method                                 | Returns                 | Description                                                 |
| -------------------------------------- | ----------------------- | ----------------------------------------------------------- |
| `getName()`                            | `String`                | Telemetry name.                                             |
| `getConfig()`                          | `MecanumDriveConfig<?>` | The drive's config.                                         |
| `getMotors()`                          | `SmartMotorController[]` | The wheel motors, FL, FR, BL, BR.                          |
| `getWheelLocations()`                  | `Translation2d[]`       | The wheel locations, FL, FR, BL, BR.                        |
| `isOpenLoop()`                         | `boolean`               | Whether the wheels were last driven open loop.              |
| `getField2d()`                         | `Field2d`               | The field widget, to add your own objects to.               |
