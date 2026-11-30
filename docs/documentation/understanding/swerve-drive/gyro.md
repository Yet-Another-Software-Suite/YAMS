---
icon: compass
---

# The gyro

The gyro tells a [`SwerveDrive`](./) which way the robot faces, so it can drive field relative and keep its pose. This page covers giving the drive its gyro, inverting it, gyros mounted on their side, and reading the heading back. [Field relative and robot relative speeds](driving.md#field-relative-and-robot-relative-speeds) explains how the drive uses the heading.

## Giving the drive its gyro

[`SwerveDriveConfig.withRotation(Supplier<Rotation3d>)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withRotation%28java.util.function.Supplier%29), or [`withGyro`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyro%28java.util.function.Supplier%29), which is the same method, gives `SwerveDrive` the gyro. The supplier returns the gyro's full attitude, such as `pigeon::getRotation3d` or `imu::getRotation3d`: its yaw is the robot's heading, and its roll and pitch are the robot's tilt. Odometry starts from the gyro's heading, and vision measurements can correct it.

[`withGyroInverted`](../../reference/mechanism-configs/swerve-drive-config.md#the-gyro) corrects the gyro's sign without touching your drive code. It applies to the heading (the yaw). There is no gyro offset: the pose estimator keeps the offset between the gyro and the pose, so set where the robot faces with the starting pose, [`resetOdometry(pose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29) or [`zeroOdometryHeading()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroOdometryHeading%28%29).

## Gyros mounted on their side

If the gyro is not mounted flat, the robot turning shows up as the gyro's roll or pitch instead of its yaw. [`withGyroHeadingAxis(GyroAxis)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroHeadingAxis%28yams.core.mechanisms.config.enums.GyroAxis%29) tells `SwerveDriveConfig` which gyro axis points up through the robot. `GyroAxis` lives in `yams.core.mechanisms.config.enums` and has three values:

| `GyroAxis` | Gyro axis pointing up | Use when                                                 |
| ---------- | --------------------- | -------------------------------------------------------- |
| `YAW`      | Z                     | The gyro is mounted flat. This is the default.           |
| `ROLL`     | X                     | The gyro is on its side, with its Y axis to robot left.  |
| `PITCH`    | Y                     | The gyro is on its side, with its X axis to robot front. |

```java
import yams.core.mechanisms.config.enums.GyroAxis;

config.withGyro(pigeon::getRotation3d)
      .withGyroHeadingAxis(GyroAxis.ROLL);
```

The gyro's attitude is rotated into the robot's frame first, then [`withGyroInverted`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroInverted%28boolean%29) is applied to the resulting heading.

## Reading the heading

[`SwerveDrive.getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29) (and [`SwerveDriveConfig.getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#getGyroRotation3d%28%29)) returns the robot's attitude after the heading axis and inversion are applied. Its yaw (`getZ()`, or `toRotation2d()`) is the heading, wrapped to +/-180 degrees, and its roll and pitch are the robot's tilt. In simulation, [`SwerveDrive.getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29) returns the simulated heading with no tilt.

```java
Rotation2d heading = drive.getGyroRotation3d().toRotation2d();
```

{% hint style="info" %}
`GyroAxis`, [`withGyroHeadingAxis`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroHeadingAxis%28yams.core.mechanisms.config.enums.GyroAxis%29) and [`getGyroRotation3d`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29) are Java only. C++ takes a heading with `WithGyro(std::function<wpi::units::degree_t()>)` and reads it back with `GetGyroAngle()`.
{% endhint %}

## Correcting drift while turning

[`withGyroVelocity`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroVelocity%28java.util.function.Supplier%29) and [`withGyroAngularVelocityScaleFactor`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroAngularVelocityScaleFactor%28double%29) correct the path of a robot that drives and turns at the same time, using how fast the gyro says the robot is turning. [`withGyroAngularVelocityScaleFactor`](../../reference/mechanism-configs/swerve-drive-config.md#withgyroangularvelocityscalefactor) explains how to find the value.
