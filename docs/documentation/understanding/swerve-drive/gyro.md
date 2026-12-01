---
icon: compass
---

# The gyro

The gyro tells a [`SwerveDrive`](./) which way the robot faces, so it can drive field relative and keep its pose. This page covers giving the drive its gyro, inverting it, gyros mounted on their side, and reading the heading back. [Field relative and robot relative speeds](driving.md#field-relative-and-robot-relative-speeds) explains how the drive uses the heading.

## Giving the drive its gyro

[`SwerveDriveConfig.withRotation(Supplier<Rotation3d>)`](../../../api-reference/java-reference/swerve/swerve-drive-config.md#builder-methods), or [`withGyro`](../../../api-reference/java-reference/swerve/swerve-drive-config.md#builder-methods), which is the same method, gives [`SwerveDrive`](../../../api-reference/java-reference/swerve/swerve-drive.md) the gyro. The supplier returns the gyro's full attitude, such as `pigeon::getRotation3d` or `imu::getRotation3d`: its yaw is the robot's heading, and its roll and pitch are the robot's tilt. Odometry starts from the gyro's heading, and vision measurements can correct it.

[`withGyroInverted`](../../reference/mechanism-configs/swerve-drive-config.md#the-gyro) corrects the gyro's sign without touching your drive code. It applies to the heading (the yaw). There is no gyro offset: the pose estimator keeps the offset between the gyro and the pose, so set where the robot faces with the starting pose, [`resetOdometry(pose)`](../../../api-reference/java-reference/swerve/swerve-drive.md#odometry-and-pose) or [`zeroOdometryHeading()`](../../../api-reference/java-reference/swerve/swerve-drive.md#gyro).

## Gyros mounted on their side

If the gyro is not mounted flat, the robot turning shows up as the gyro's roll or pitch instead of its yaw. [`withGyroHeadingAxis(GyroAxis)`](../../../api-reference/java-reference/swerve/swerve-drive-config.md#builder-methods) tells [`SwerveDriveConfig`](../../../api-reference/java-reference/swerve/swerve-drive-config.md) which gyro axis points up through the robot. [`GyroAxis`](../../../api-reference/java-reference/swerve/gyro-axis.md) lives in `yams.core.mechanisms.config.enums` and has three values:

| [`GyroAxis`](../../../api-reference/java-reference/swerve/gyro-axis.md) | Gyro axis pointing up | Use when                                                 |
| ---------- | --------------------- | -------------------------------------------------------- |
| `YAW`      | Z                     | The gyro is mounted flat. This is the default.           |
| `ROLL`     | X                     | The gyro is on its side, with its Y axis to robot left.  |
| `PITCH`    | Y                     | The gyro is on its side, with its X axis to robot front. |

```java
import yams.core.mechanisms.config.enums.GyroAxis;

config.withGyro(pigeon::getRotation3d)
      .withGyroHeadingAxis(GyroAxis.ROLL);
```

The gyro's attitude is rotated into the robot's frame first, then [`withGyroInverted`](../../../api-reference/java-reference/swerve/swerve-drive-config.md#builder-methods) is applied to the resulting heading.

## Reading the heading

[`SwerveDrive.getGyroRotation3d()`](../../../api-reference/java-reference/swerve/swerve-drive.md#gyro) (and [`SwerveDriveConfig.getGyroRotation3d()`](../../../api-reference/java-reference/swerve/swerve-drive-config.md#gyro) returns the robot's attitude after the heading axis and inversion are applied. Its yaw (`getZ()`, or `toRotation2d()`) is the heading, wrapped to +/-180 degrees, and its roll and pitch are the robot's tilt. In simulation, [`SwerveDrive.getGyroRotation3d()`](../../../api-reference/java-reference/swerve/swerve-drive.md#gyro) returns the simulated heading with no tilt.

```java
Rotation2d heading = drive.getGyroRotation3d().toRotation2d();
```

{% hint style="info" %}
[`GyroAxis`](../../../api-reference/java-reference/swerve/gyro-axis.md), [`withGyroHeadingAxis`](../../../api-reference/java-reference/swerve/swerve-drive-config.md#builder-methods) and [`getGyroRotation3d`](../../../api-reference/java-reference/swerve/swerve-drive.md#gyro) are Java only. C++ takes a heading with `WithGyro(std::function<wpi::units::degree_t()>)` and reads it back with `GetGyroAngle()`.
{% endhint %}

## Correcting drift while turning

[`withGyroVelocity`](../../../api-reference/java-reference/swerve/swerve-drive-config.md#builder-methods) and [`withGyroAngularVelocityScaleFactor`](../../../api-reference/java-reference/swerve/swerve-drive-config.md#builder-methods) correct the path of a robot that drives and turns at the same time, using how fast the gyro says the robot is turning. [`withGyroAngularVelocityScaleFactor`](../../reference/mechanism-configs/swerve-drive-config.md#withgyroangularvelocityscalefactor) explains how to find the value.
