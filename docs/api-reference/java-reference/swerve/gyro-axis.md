# GyroAxis

**Package:** `yams.core.mechanisms.config.enums`\
**Javadoc:** [`GyroAxis`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/enums/GyroAxis.html)

The gyro axis that points up through the robot, so the robot turning shows up as rotation about it. A gyro mounted flat reports the robot turning as its yaw. One mounted on its side reports it as its roll or pitch, and [`GyroAxis`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/enums/GyroAxis.html) tells the drive which. Pass it to [`SwerveDriveConfig`](swerve-drive-config.md)`.withGyroHeadingAxis(GyroAxis axis)`.

```java
import yams.core.mechanisms.config.enums.GyroAxis;

config.withGyro(pigeon::getRotation3d)
      .withGyroHeadingAxis(GyroAxis.ROLL);
```

## Values

| Value           | Gyro axis pointing up | The robot turning is the gyro's | Mounting                                                                              |
| --------------- | --------------------- | ------------------------------- | ------------------------------------------------------------------------------------- |
| `YAW` (default) | Z                     | Yaw                             | Flat.                                                                                 |
| `ROLL`          | X                     | Roll                            | On its side. The gyro's Y axis is taken to point to the robot's left, as in WPILib's robot frame. |
| `PITCH`         | Y                     | Pitch                           | On its side. The gyro's X axis is taken to point to the robot's front, as in WPILib's robot frame. |

## Methods

| Method                                        | Returns      | Description                                                                                                                                                                                                                          |
| --------------------------------------------- | ------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [`toRobotAttitude(Rotation3d gyroAttitude)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/enums/GyroAxis.html#toRobotAttitude%28org.wpilib.math.geometry.Rotation3d%29)    | `Rotation3d` | Rotates the gyro's attitude into the robot's frame, so its yaw is the robot's heading and its roll and pitch are the robot's tilt, whichever way the gyro is mounted. Reading the heading as the robot frame's yaw keeps its full half rotation each way, which a `Rotation3d`'s pitch does not have. `YAW` returns the attitude unchanged. |

The drive applies it for you: [`SwerveDriveConfig.getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#getGyroRotation3d%28%29) and [`SwerveDrive.getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29) return the robot's attitude after the heading axis and [`withGyroInverted(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroInverted%28boolean%29) are applied.

## Related pages

* [SwerveDriveConfig](swerve-drive-config.md)
* [How do I use a gyro mounted on its side?](https://yams.yassrobotics.com/documentation/how-to-motor-controllers-and-sensors/how-do-i-use-a-gyro-mounted-on-its-side)
* [The gyro](https://yams.yassrobotics.com/documentation/understanding/swerve-drive/gyro)
