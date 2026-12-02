# SwerveModule

**Package:** `yams.core.mechanisms.swerve`\
**Javadoc:** [`SwerveModule`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html)

Represents one swerve module: a drive motor and an azimuth (steering) motor. You construct one [`SwerveModule`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html) per corner and pass them to the [`SwerveDriveConfig`](swerve-drive-config.md); [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html) then manages them. The same class is used with Commands v2 and Commands v3.

## Constructor

```java
SwerveModule(SwerveModuleConfig config)
```

| Parameter | Type                 | Description                                                                |
| --------- | -------------------- | -------------------------------------------------------------------------- |
| `config`  | [`SwerveModuleConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html) | Module-level configuration including motors, encoder offset, and location. |

***

## State

| Method                         | Returns                           | Description                                                                                                                                  |
| ------------------------------ | --------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------- |
| [`getState()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#getState%28%29)                   | [`SwerveModuleVelocityWithAzimuth`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModuleVelocityWithAzimuth.html) | Current drive velocity and azimuth angle, plus how fast the azimuth is turning (`azimuthVelocity`). Extends WPILib's `SwerveModuleVelocity`. |
| [`getPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#getPosition%28%29)                | `SwerveModulePosition`            | Integrated drive distance and azimuth angle.                                                                                                 |
| [`getName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#getName%28%29)                    | `String`                          | Module name as set in config.                                                                                                                |
| [`getConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#getConfig%28%29)                  | [`SwerveModuleConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html)              | The configuration this module was constructed with.                                                                                          |
| [`getRawAbsoluteEncoderAngle()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#getRawAbsoluteEncoderAngle%28%29) | `Angle`                           | Absolute encoder angle with no offset applied.                                                                                               |
| [`getDriveMotorController()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#getDriveMotorController%28%29)    | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html)            | The drive motor.                                                                                                                             |
| [`getAzimuthMotorController()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#getAzimuthMotorController%28%29)  | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html)            | The azimuth motor.                                                                                                                           |

***

## Control

| Method                                                                     | Returns                | Description                                                                                                                                                                                                                                                                                                                                                                      |
| -------------------------------------------------------------------------- | ---------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`setSwerveModuleState(SwerveModuleVelocity state)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setSwerveModuleState%28org.wpilib.math.kinematics.SwerveModuleVelocity%29)                         | `SwerveModuleVelocity` | Commands a drive speed and azimuth angle. Returns the optimized state actually sent.                                                                                                                                                                                                                                                                                             |
| [`setSwerveModuleState(SwerveModuleVelocity state, boolean force)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setSwerveModuleState%28org.wpilib.math.kinematics.SwerveModuleVelocity,boolean%29) | `SwerveModuleVelocity` | Same, optionally forcing the speed through: forced, the velocity deadband and cosine compensation are skipped (see [`SwerveModuleConfig.getOptimizedState(state, measured, force)`](swerve-module-config.md#state-helpers)). A wheel asked for no speed holds its angle. |
| [`setSwerveModuleState(SwerveModuleVelocity state, Force feedforwardForce)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setSwerveModuleState%28org.wpilib.math.kinematics.SwerveModuleVelocity,org.wpilib.units.measure.Force%29) | `SwerveModuleVelocity` | Same, plus a drive-wheel feedforward `Force` applied on top (e.g. from a PathPlanner setpoint generator). The force is reversed when optimization turns the wheel around and scaled by cosine compensation when enabled.                                                                                                                                                         |
| [`setAzimuthAngle(Rotation2d angle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setAzimuthAngle%28org.wpilib.math.geometry.Rotation2d%29)                                        | `SwerveModuleVelocity` | Turns the wheel to `angle` without driving it, as for locking the drive in place or tuning the azimuth motor. Unlike `setSwerveModuleState`, the velocity deadband does not hold the wheel where it is (see [`SwerveModuleConfig.getLockedState(...)`](swerve-module-config.md#state-helpers)). Used by [`SwerveDrive.lockPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#lockPose%28%29) and [`SwerveDrive.setAzimuthAngles(Rotation2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setAzimuthAngles%28org.wpilib.math.geometry.Rotation2d%29). |
| [`getCouplingVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#getCouplingVelocity%28%29)                                                    | `LinearVelocity`       | The wheel velocity the drive encoder reads because the azimuth is turning, which a drive held still must be commanded to.                                                                                                                                                                                                                                                        |
| [`seedAzimuthEncoder()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#seedAzimuthEncoder%28%29)                                                     | `void`                 | Reads the absolute encoder and seeds the relative encoder to match. Call on robot enable.                                                                                                                                                                                                                                                                                        |

***

## Lifecycle

| Method              | Returns | Description                                                                                       |
| ------------------- | ------- | ------------------------------------------------------------------------------------------------- |
| [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#updateTelemetry%28%29) | `void`  | Publishes module state and encoder readings to NetworkTables, and updates both motors' telemetry. |
| [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#simIterate%28%29)      | `void`  | Advances module simulation by one loop iteration.                                                 |

`simIterate()` and `updateTelemetry()` hold the module's lock, so `simIterate()` can run from its own thread, such as a `Notifier` stepping the simulation every millisecond, while the robot loop runs `updateTelemetry()`. The motor controllers are not thread safe: setpoints and getters go straight to them, without the lock.

***

## Telemetry and DataLog

[`setupTelemetry(String mechName)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setupTelemetry%28java.lang.String%29) wires up this module's telemetry under `Mechanisms/<mechName>/modules/<moduleName>`; [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html) calls it automatically for every module during its own construction, so you don't normally call it yourself. [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#updateTelemetry%28%29) then publishes this module's `SwerveModuleVelocity` and absolute encoder angle to NetworkTables at the verbosity from [`SwerveModuleConfig.getTelemetryVerbosity()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#getTelemetryVerbosity%28%29), or from an explicit [`SwerveModuleTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html) passed via [`SwerveModuleConfig.withTelemetry(name, SwerveModuleTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveModuleTelemetryConfig%29); see [SwerveModuleConfig](swerve-module-config.md#datalog-telemetry) for how to additionally record fields to a WPILib DataLog. For field-level control (or a DataLog name) on the drive/azimuth motors themselves, configure each motor's own [`SmartMotorControllerConfig.withTelemetry(name, SmartMotorControllerTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SmartMotorControllerTelemetryConfig%29).

{% hint style="warning" %}
[`SwerveModuleConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html) has no `withDataLogName(String)` method: [`setupTelemetry(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setupTelemetry%28java.lang.String%29) only consults the [`SwerveModuleTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveModuleTelemetryConfig.html)'s own, separate DataLog name. Use [`SwerveModuleConfig.withTelemetry(name, new SwerveModuleTelemetryConfig().withDataLogName(...))`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveModuleTelemetryConfig%29) instead; see [SwerveModuleConfig](swerve-module-config.md#datalog-telemetry).
{% endhint %}

***

## See also

* [SwerveModuleConfig](swerve-module-config.md)
* [C++ SwerveModule](../../c++-reference/swerve/swerve-module.md)
