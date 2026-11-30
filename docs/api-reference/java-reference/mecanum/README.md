# Mecanum drive

Mecanum drive with closed loop and open loop driving, odometry, vision and drive to pose, built on WPILib's `MecanumDriveKinematics` and `MecanumDrivePoseEstimator`.

Robot code imports `MecanumDrive` from `yams.commands2.mecanum` (Commands v2) or `yams.commands3.mecanum` (Commands v3), and `MecanumDriveConfig` from `yams.commands2.config` or `yams.commands3.config`. Each wheel is one [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html), with any other motors in its gearbox as followers. [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html) drives a `MecanumDrive` too.

FTC robots usually track their pose with odometry pods instead of the mecanum wheels: see [`OdometryPods`](odometry-pods.md), from `yams.core.mechanisms.mecanum`.
