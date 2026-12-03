# SwerveDeviceObjectTest

**Group:** [other](./)\
**Source:** `vendordep/src/test/java/yams/core/mechanisms/config/SwerveDeviceObjectTest.java`

Checks that a swerve config keeps the gyro and absolute encoder objects it is given, so `SwerveDrive.getGyro()` and `SwerveModule.getAbsoluteEncoder()` can return them.

## Setup

* A Commands v2 [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html) and a [`SwerveModuleConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html) with no motors.
* Plain objects stand in for the gyro and the encoder.

## Tests

* **`gyroObjectIsKeptAlongsideItsRotation`**: `withGyro(gyro, rotation)` keeps the gyro object, and the heading still comes from the rotation (30°).
* **`gyroSupplierAloneHasNoObject`**: Calling `withGyro(rotation)` afterwards forgets the gyro object.
* **`absoluteEncoderObjectIsKeptAlongsideItsAngle`**: `withAbsoluteEncoder(encoder, supplier)` keeps the encoder object, and the angle still comes from the supplier (90°).
* **`absoluteEncoderSupplierAloneHasNoObject`**: Calling `withAbsoluteEncoder(supplier)` afterwards forgets the encoder object.

## Run it

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.core.mechanisms.config.SwerveDeviceObjectTest"
```
