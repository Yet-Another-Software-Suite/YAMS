# Mecanum drive

Mecanum drive with closed loop and open loop driving, odometry, vision and drive to pose, built on WPILib's `MecanumDriveKinematics` and `MecanumDrivePoseEstimator`.

Robot code imports `MecanumDrive` from `yams.commands2.mecanum` (Commands v2) or `yams.commands3.mecanum` (Commands v3), and `MecanumDriveConfig` from `yams.commands2.config` or `yams.commands3.config`. Each wheel is one `SmartMotorController`, with any other motors in its gearbox as followers. `SwerveInputStream` drives a `MecanumDrive` too.

FTC robots usually track their pose with odometry pods instead of the mecanum wheels: see [`OdometryPod`](odometry-pod.md) and [`OdometryPods`](odometry-pods.md), from `yams.core.mechanisms.mecanum`.
