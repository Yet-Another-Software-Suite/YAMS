# Mecanum drive

Mecanum drive with closed loop and open loop driving, odometry, vision and drive to pose, built on WPILib's `MecanumDriveKinematics` and `MecanumDrivePoseEstimator`.

Robot code imports `MecanumDrive` from `yams.commands2.mecanum` (Commands v2) or `yams.commands3.mecanum` (Commands v3), and `MecanumDriveConfig` from `yams.commands2.config` or `yams.commands3.config`. `MecanumWheel` and `MecanumWheelConfig` come from `yams.core`. `SwerveInputStream` drives a `MecanumDrive` too.
