# SwerveModuleConfig

**Package:** `yams.core.mechanisms.config`\
**C++ equivalent:** [C++ SwerveModuleConfig](../../c++-reference/swerve/swerve-module-config.md)\
**Javadoc:** [`SwerveModuleConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html)

Configures one swerve module. Takes drive and azimuth motor controllers in the constructor. It does not need a `Subsystem` or `Mechanism`, so the same class is used with Commands v2 and Commands v3.

## Constructor

```java
SwerveModuleConfig(SmartMotorController driveMotor, SmartMotorController azimuthMotor)
```

| Parameter      | Type                   | Description                                  |
| -------------- | ---------------------- | -------------------------------------------- |
| `driveMotor`   | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | Motor controller for the drive wheel.        |
| `azimuthMotor` | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | Motor controller for the steering mechanism. |

Use the no-arg constructor plus [`withSmartMotorController(SmartMotorController, SmartMotorController)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withSmartMotorController%28yams.core.motorcontrollers.SmartMotorController,yams.core.motorcontrollers.SmartMotorController%29) when the motors aren't available yet at construction time.

All builder methods return [`SwerveModuleConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html) for chaining.

***

## Builder methods

* **[`withSmartMotorController(SmartMotorController driveMotor, SmartMotorController azimuthMotor)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withSmartMotorController%28yams.core.motorcontrollers.SmartMotorController,yams.core.motorcontrollers.SmartMotorController%29)** (`driveMotor`, `azimuthMotor`): Sets both motor controllers (use with the no-arg constructor).
* **[`withCosineCompensation(boolean compensate)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withCosineCompensation%28boolean%29)** (`compensate`): Scales drive speed by `cos(angle_error)` to reduce skew while steering.
* **[`withCouplingRatio(GearBox couplingRatio)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withCouplingRatio%28yams.core.gearing.GearBox%29)** (`couplingRatio`): Steer-to-drive coupling, compensated as in the CTRE swerve API: drive motor (input) to azimuth (output), for example, [`GearBox.fromReductionStages(kCoupleRatio)`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/GearBox.html#fromReductionStages%28double...%29) with `kCoupleRatio` from CTRE Tuner X. The motion steering causes is added to the drive setpoint and removed from the measured wheel speed and distance.
* **[`withCouplingRatio(double driveMotorRotationsPerAzimuthRotation)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withCouplingRatio%28double%29)** (`driveMotorRotationsPerAzimuthRotation`): Same, as a single reduction. `0` disables coupling compensation.
* **[`withAbsoluteEncoder(Object absoluteEncoder)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withAbsoluteEncoder%28java.lang.Object%29)** (`absoluteEncoder`): Same-vendor absolute encoder object for the azimuth [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html).
* **[`withAbsoluteEncoder(Supplier<Angle> locationProvider)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withAbsoluteEncoder%28java.util.function.Supplier%29)** (`locationProvider`): Cross-vendor absolute encoder angle supplier.
* **[`withAbsoluteEncoder(DoubleSupplier rotationSupplier)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withAbsoluteEncoder%28java.util.function.DoubleSupplier%29)** (`rotationSupplier`): Cross-vendor absolute encoder angle supplier, in rotations.
* **[`withAbsoluteEncoder(Object absoluteEncoder, Supplier<Angle> locationProvider)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withAbsoluteEncoder%28java.lang.Object,java.util.function.Supplier%29)** (`absoluteEncoder`: vendor object, `locationProvider`): Cross-vendor angle supplier, and keeps the encoder object so [`SwerveModule.getAbsoluteEncoder()`](swerve-module.md#state) can return it. For example, `.withAbsoluteEncoder(cancoder, cancoder.getAbsolutePosition().asSupplier())`.
* **[`withAbsoluteEncoderGearing(GearBox gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withAbsoluteEncoderGearing%28yams.core.gearing.GearBox%29)** (`gearing`): Gearing between the absolute encoder shaft and the azimuth mechanism, if not 1:1.
* **[`withAbsoluteEncoderOffset(Angle offset)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withAbsoluteEncoderOffset%28org.wpilib.units.measure.Angle%29)** (`offset`): Absolute encoder reading when the module is at its forward (zero) position, bevel left.
* **[`withLocation(Translation2d location)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withLocation%28org.wpilib.math.geometry.Translation2d%29)** (`location`: module position on chassis): Module position relative to robot center, in meters. Used in kinematics calculations.
* **[`withLocation(Distance front, Distance left)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withLocation%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29)** (`front`, `left`): Module position through separate forward/left distances.
* **[`withLocation(Distance distance, Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withLocation%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29)** (`distance`, `angle`): Module position through polar coordinates from the center of rotation.
* **[`withDistanceFromCenterOfRotation(Distance front, Distance left)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withDistanceFromCenterOfRotation%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29)** (`front`, `left`): Equivalent to [`withLocation(Distance, Distance)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withLocation%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29).
* **[`withWheelRadius(Distance radius)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withWheelRadius%28org.wpilib.units.measure.Distance%29)** (`radius`: wheel radius): Drive wheel radius used for velocity and position conversion.
* **[`withWheelDiameter(Distance diameter)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withWheelDiameter%28org.wpilib.units.measure.Distance%29)** (`diameter`): Drive wheel diameter used for velocity and position conversion.
* **[`withVelocityDeadband(LinearVelocity speed)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withVelocityDeadband%28org.wpilib.units.measure.LinearVelocity%29)** (`speed`): Below this speed, the module holds its current azimuth instead of tracking.
* **[`withOptimization(boolean swerveModuleStateOptimization)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withOptimization%28boolean%29)** (`swerveModuleStateOptimization`): Enables/disables state optimization (turn the wheel around and reverse the drive when that is the shorter way to the requested angle). [`SwerveDriveConfig.withModuleStateOptimization(boolean)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withModuleStateOptimization%28boolean%29) overrides it for every module.
* **[`withTelemetry(String telemetryName, TelemetryVerbosity telemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29)** (`telemetryName`, `telemetryVerbosity`): NetworkTables key prefix and verbosity for this module's own fields (absolute encoder angle, `SwerveModuleVelocity`).
* **[`withTelemetry(String telemetryName, SwerveModuleTelemetryConfig telemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveModuleTelemetryConfig%29)** (`telemetryName`, `telemetryConfig`): NetworkTables key prefix plus an explicit [`SwerveModuleTelemetryConfig`](swerve-module.md), taking precedence over [`withTelemetry(String, TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveModuleTelemetryConfig%29).

{% hint style="info" %}
`withAbsoluteEncoderOffset` must be calibrated per module. An incorrect offset causes the module to drive at an angle on startup until [`seedAzimuthEncoder()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#seedAzimuthEncoder%28%29) corrects it.
{% endhint %}

***

## State helpers

[`SwerveModule`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html) uses these to turn a requested `SwerveModuleVelocity` into what it sends to the motors. You rarely call them yourself.

* **[`getOptimizedState(SwerveModuleVelocity state)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#getOptimizedState%28org.wpilib.math.kinematics.SwerveModuleVelocity%29)** (returns `SwerveModuleVelocity`): Applies the velocity deadband, optimization and cosine compensation, measuring the wheel with the azimuth motor.
* **[`getOptimizedState(SwerveModuleVelocity state, SwerveModuleVelocityWithAzimuth measured)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#getOptimizedState%28org.wpilib.math.kinematics.SwerveModuleVelocity,yams.core.mechanisms.swerve.SwerveModuleVelocityWithAzimuth%29)** (returns `SwerveModuleVelocity`): Same, against a given measured state.
* **[`getLockedState(Rotation2d angle, SwerveModuleVelocityWithAzimuth measured)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#getLockedState%28org.wpilib.math.geometry.Rotation2d,yams.core.mechanisms.swerve.SwerveModuleVelocityWithAzimuth%29)** (returns `SwerveModuleVelocity`): Zero-speed state that turns the wheel to `angle` without driving it, as for locking the drive in place. Unlike `getOptimizedState`, the velocity deadband does not hold the wheel where it is. With optimization enabled the wheel turns to whichever of `angle` and its opposite is nearer. Used by [`SwerveModule.setAzimuthAngle(Rotation2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setAzimuthAngle%28org.wpilib.math.geometry.Rotation2d%29) and [`SwerveDrive.lockPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#lockPose%28%29).
* **[`getCosineCompensationScalar(Rotation2d desiredAngle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#getCosineCompensationScalar%28org.wpilib.math.geometry.Rotation2d%29)** (returns `double`): Cosine compensation factor from 0 to 1 against the current azimuth angle, or 1 if cosine compensation is disabled.

***

## DataLog telemetry

[`SwerveModuleConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html) has no `withDataLogName(String)` method: DataLog output is configured on a [`SwerveModuleTelemetryConfig`](swerve-module.md) and wired in through [`withTelemetry(String, SwerveModuleTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveModuleTelemetryConfig%29):

```java
SwerveModuleConfig frontLeftConfig = new SwerveModuleConfig(driveMotor, azimuthMotor)
    .withWheelRadius(Inches.of(2))
    .withLocation(new Translation2d(0.298, 0.298))
    .withAbsoluteEncoderOffset(Degrees.of(45.2))
    .withTelemetry("FrontLeft", new SwerveModuleTelemetryConfig(TelemetryVerbosity.HIGH)
        .withDataLogName("swerve/frontLeft"));  // logs this module's absolute encoder angle and state
```

{% hint style="warning" %}
This DataLog name is independent of the drive-level one configured through [`SwerveDriveConfig.withTelemetry(String name, SwerveDriveTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29) (neither cascades to the other) and does **not** cascade to this module's drive/azimuth motors. To get field-level DataLog control (or a DataLog name) on the drive or azimuth motor itself, configure that motor's own [`SmartMotorControllerConfig.withTelemetry(name, SmartMotorControllerTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SmartMotorControllerTelemetryConfig%29) before constructing the [`SwerveModule`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html); see [SmartMotorControllerTelemetryConfig](../motor-controllers/smart-motor-controller-telemetry-config.md).
{% endhint %}

***

## Example

A typical use:

```java
SwerveModuleConfig frontLeft = new SwerveModuleConfig(driveMotor, azimuthMotor)
    .withWheelRadius(Inches.of(2))
    .withLocation(new Translation2d(0.298, 0.298))
    .withAbsoluteEncoderOffset(Degrees.of(45.2))
    .withTelemetry("FrontLeft", new SwerveModuleTelemetryConfig(TelemetryVerbosity.HIGH)
        .withDataLogName("swerve/frontLeft"));
```

***

## See also

* [C++ SwerveModuleConfig](../../c++-reference/swerve/swerve-module-config.md)
* [SwerveModule](swerve-module.md)
* [SwerveDriveConfig](swerve-drive-config.md)
