# SwerveDriveConfig

**Package (robot code):** `yams.commands2.config` (Commands v2) or `yams.commands3.config` (Commands v3)\
**Extends:** `yams.core.mechanisms.config.SwerveDriveConfig<SwerveDriveConfig>`\
**C++ equivalent:** [C++ SwerveDriveConfig](../../c++-reference/swerve/swerve-drive-config.md)\
**Javadoc:** [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html) (Commands v2), [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SwerveDriveConfig.html) (Commands v3)

Configures a complete swerve drivetrain. Takes the owning `Subsystem` (Commands v2) or `Mechanism` (Commands v3) and a varargs array of [`SwerveModule`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html) objects, one per module. All builder methods live on the shared `yams.core` base class, so they are the same in both frameworks; only the constructor and the subsystem/mechanism binding differ.

## Constructor

{% tabs %}
{% tab title="Commands v2" %}
```java
import yams.commands2.config.SwerveDriveConfig;

SwerveDriveConfig(Subsystem swerveSubsystem, SwerveModule... modules)
```

| Parameter         | Type              | Description                                                                                          |
| ----------------- | ----------------- | ---------------------------------------------------------------------------------------------------- |
| `swerveSubsystem` | `Subsystem`       | The subsystem that owns this drivetrain. Used for command requirements.                              |
| `modules`         | `SwerveModule...` | One module per corner, in the order: front-left, front-right, back-left, back-right (by convention). |

Use the no-arg constructor plus [`withSubsystem(Subsystem)`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html#withSubsystem%28org.wpilib.command2.Subsystem%29) and [`withModules(SwerveModule...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withModules%28yams.core.mechanisms.swerve.SwerveModule...%29) when the modules aren't available yet at construction time. [`getSubsystem()`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html#getSubsystem%28%29) returns the subsystem.
{% endtab %}

{% tab title="Commands v3" %}
```java
import yams.commands3.config.SwerveDriveConfig;

SwerveDriveConfig(Mechanism swerveMechanism, SwerveModule... modules)
```

| Parameter         | Type              | Description                                                                                          |
| ----------------- | ----------------- | ---------------------------------------------------------------------------------------------------- |
| `swerveMechanism` | `Mechanism`       | The mechanism that owns this drivetrain. Used for command requirements.                              |
| `modules`         | `SwerveModule...` | One module per corner, in the order: front-left, front-right, back-left, back-right (by convention). |

Use the no-arg constructor plus [`withMechanism(Mechanism)`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SwerveDriveConfig.html#withMechanism%28org.wpilib.command3.Mechanism%29) and [`withModules(SwerveModule...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withModules%28yams.core.mechanisms.swerve.SwerveModule...%29) when the modules aren't available yet at construction time. [`getMechanism()`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SwerveDriveConfig.html#getMechanism%28%29) returns the mechanism.
{% endtab %}
{% endtabs %}

All builder methods return [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html) for chaining.

***

## Builder methods

| Method                                                                                          | Parameters                                     | Description                                                                                                                                                                                                                                                                                            |
| ----------------------------------------------------------------------------------------------- | ---------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [`withSubsystem(Subsystem subsystem)`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html#withSubsystem%28org.wpilib.command2.Subsystem%29) (v2) / [`withMechanism(Mechanism mechanism)`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SwerveDriveConfig.html#withMechanism%28org.wpilib.command3.Mechanism%29) (v3)           | `subsystem` / `mechanism`                      | Sets the owner (use with the no-arg constructor).                                                                                                                                                                                                                                                      |
| [`withModules(SwerveModule... modules)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withModules%28yams.core.mechanisms.swerve.SwerveModule...%29)                                                          | `modules`                                      | Sets the swerve modules for the drive.                                                                                                                                                                                                                                                                 |
| [`withRotation(Supplier<Rotation3d> rotation)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withRotation%28java.util.function.Supplier%29)                                                   | `rotation`: attitude supplier                  | **Required** (or `withGyro`). The robot's rotation from the gyro, as its attitude, e.g. `pigeon::getRotation3d`. Its yaw is the heading for field-relative control and odometry; its roll and pitch are used by anti-tipping.                                                                          |
| [`withGyro(Supplier<Rotation3d> gyro)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyro%28java.util.function.Supplier%29)                                                           | `gyro`: attitude supplier                      | Same as `withRotation`.                                                                                                                                                                                                                                                                                |
| [`withGyroHeadingAxis(GyroAxis axis)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroHeadingAxis%28yams.core.mechanisms.config.enums.GyroAxis%29)                                                            | `axis`                                         | Which gyro axis points up through the robot. Defaults to `GyroAxis.YAW`. See [Gyro](swerve-drive-config.md#gyro).                                                                                                                                                                                      |
| [`withGyroInverted(boolean inverted)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroInverted%28boolean%29)                                                            | `inverted`                                     | Negates the heading when `true`.                                                                                                                                                                                                                                                                       |
| [`withGyroVelocity(Supplier<AngularVelocity> supplier)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroVelocity%28java.util.function.Supplier%29)                                          | `supplier`                                     | Supplies gyro angular velocity. Used for angular-velocity skew correction.                                                                                                                                                                                                                             |
| [`withAntiTipping(LinearVelocity kP, Angle tippingThreshold, LinearVelocity maxCorrectionSpeed)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withAntiTipping%28org.wpilib.units.measure.LinearVelocity,org.wpilib.units.measure.Angle,org.wpilib.units.measure.LinearVelocity%29) | `kP`, `tippingThreshold`, `maxCorrectionSpeed` | Drives the robot back under itself once its pitch or roll (from the gyro) passes `tippingThreshold`, using WPILib's `AntiTipping`. The correction is added to every robot-relative chassis velocity. Throws `IllegalArgumentException` for non-positive speeds or a threshold outside 0 to 90 degrees. |
| [`withAntiTipping(AntiTipping antiTipping)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withAntiTipping%28org.wpilib.math.controller.AntiTipping%29)                                                      | `antiTipping`                                  | Same, with a prebuilt `org.wpilib.math.controller.AntiTipping`.                                                                                                                                                                                                                                        |
| [`withStartingPose(Pose2d pose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withStartingPose%28org.wpilib.math.geometry.Pose2d%29)                                                                 | `pose`                                         | Initial odometry pose. Defaults to the origin.                                                                                                                                                                                                                                                         |
| [`withMaximumChassisSpeed(LinearVelocity speed, AngularVelocity rotSpeed)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withMaximumChassisSpeed%28org.wpilib.units.measure.LinearVelocity,org.wpilib.units.measure.AngularVelocity%29)                       | `speed`, `rotSpeed`                            | Maximum translational and rotational speeds used for wheel-speed desaturation. Also the starting maximum of every [`SwerveInputStream`](swerve-input-stream.md).                                                                                                                                       |
| [`withMaximumModuleSpeed(LinearVelocity speed)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withMaximumModuleSpeed%28org.wpilib.units.measure.LinearVelocity%29)                                                  | `speed`                                        | Maximum module speed used for wheel-speed desaturation.                                                                                                                                                                                                                                                |
| [`withModuleStateOptimization(boolean enabled)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withModuleStateOptimization%28boolean%29)                                                  | `enabled`                                      | Overrides every module's [`SwerveModuleConfig.withOptimization(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withOptimization%28boolean%29). Takes effect immediately on modules already in the config, so it can be toggled on a running drive via [`drive.getConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#getConfig%28%29).                                                                                                       |
| [`withCenterOfRotation(Translation2d centerOfRotation)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withCenterOfRotation%28org.wpilib.math.geometry.Translation2d%29)                                          | `centerOfRotation`                             | Overrides the chassis center of rotation (default is the robot center).                                                                                                                                                                                                                                |
| [`withCenterOfRotation(Distance forward, Distance left)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withCenterOfRotation%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29)                                         | `forward`, `left`                              | Overrides the center of rotation via forward/left distances.                                                                                                                                                                                                                                           |
| [`withDiscretizationTime(Time dt)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withDiscretizationTime%28org.wpilib.units.measure.Time%29)                                                               | `dt`                                           | Discretization timestep used to compensate for `ChassisVelocities` skew.                                                                                                                                                                                                                               |
| [`withSimDiscretizationTime(Time dt)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withSimDiscretizationTime%28org.wpilib.units.measure.Time%29)                                                            | `dt`                                           | Discretization timestep used only in simulation. Falls back to `withDiscretizationTime` if unset.                                                                                                                                                                                                      |
| [`withGyroAngularVelocityScaleFactor(double scaleFactor)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withGyroAngularVelocityScaleFactor%28double%29)                                        | `scaleFactor`                                  | Scale factor `[0, 1]` applied to gyro angular velocity for skew correction on the real robot.                                                                                                                                                                                                          |
| [`withSimGyroAngularVelocityScaleFactor(double scaleFactor)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withSimGyroAngularVelocityScaleFactor%28double%29)                                     | `scaleFactor`                                  | Scale factor used only in simulation. Falls back to `withGyroAngularVelocityScaleFactor` if unset.                                                                                                                                                                                                     |
| [`withTranslationController(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTranslationController%28org.wpilib.math.controller.PIDController%29)                                           | `controller`                                   | PID controller for autonomous translation corrections (`driveToPose`).                                                                                                                                                                                                                                 |
| [`withRotationController(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withRotationController%28org.wpilib.math.controller.PIDController%29)                                              | `controller`                                   | PID controller for autonomous rotation corrections (`driveToPose`, and the heading, aim and translation-only modes of [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html)).                                                                                                                                                            |
| [`withSimTranslationController(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withSimTranslationController%28org.wpilib.math.controller.PIDController%29)                                        | `controller`                                   | Translation controller used only in simulation. Falls back to `withTranslationController` if unset.                                                                                                                                                                                                    |
| [`withSimRotationController(PIDController controller)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withSimRotationController%28org.wpilib.math.controller.PIDController%29)                                           | `controller`                                   | Rotation controller used only in simulation. Falls back to `withRotationController` if unset.                                                                                                                                                                                                          |
| [`withTelemetry(String name, TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29)                                      | `name`, `verbosity`                            | Sets the telemetry name (NetworkTables/DataLog prefix, defaults to `"swerve"`) and verbosity for drive-level fields (pose, gyro, chassis speeds, module states, auto-align PID gains) in one call.                                                                                                     |
| [`withTelemetry(String name, SwerveDriveTelemetryConfig telemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29)                        | `name`, `telemetryConfig`                      | Sets the telemetry name and configures telemetry with an explicit [`SwerveDriveTelemetryConfig`](swerve-drive.md#telemetry-and-datalog), taking precedence over the verbosity-based overload.                                                                                                             |

{% hint style="info" %}
Both overloads require a name; there is no name-less [`withTelemetry(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29) or standalone `withTelemetryName(...)` on [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html) (unlike, say, [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html)).
{% endhint %}

{% hint style="info" %}
`withRotation` (or `withGyro`, which calls it) is required. On a real robot, constructing a [`SwerveDrive`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html) without it throws `IllegalStateException`.
{% endhint %}

***

## Gyro

`withRotation` (or `withGyro`) takes the gyro's full attitude as a `Rotation3d` supplier (most gyros expose one, e.g. `Pigeon2.getRotation3d()`).

{% hint style="warning" %}
The [`SwerveDrive`](swerve-drive.md) calls the gyro supplier while holding its lock. Keep the supplier fast, and never let it wait on another thread. If it waits for a lock, or a result, from a thread that is itself waiting to use the drive, such as a vision thread calling `addVisionMeasurement(...)`, the two lock up. Read the gyro's latest value instead, as `pigeon::getRotation3d` does.
{% endhint %}

[`GyroAxis`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/enums/GyroAxis.html) ([`yams.core.mechanisms.config.enums.GyroAxis`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/enums/GyroAxis.html)) says which axis of the gyro points up through the robot, so a gyro mounted on its side still reads the robot's heading:

| Value   | Meaning                                                                                                                                |
| ------- | -------------------------------------------------------------------------------------------------------------------------------------- |
| `YAW`   | The gyro's Z axis points up (mounted flat). The default.                                                                               |
| `ROLL`  | The gyro's X axis points up: the robot turning shows up as the gyro's roll. The gyro's Y axis is taken to point to the robot's left.   |
| `PITCH` | The gyro's Y axis points up: the robot turning shows up as the gyro's pitch. The gyro's X axis is taken to point to the robot's front. |

[`GyroAxis.toRobotAttitude(Rotation3d gyroAttitude)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/enums/GyroAxis.html#toRobotAttitude%28org.wpilib.math.geometry.Rotation3d%29) rotates the gyro's attitude into the robot frame; [`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html) calls it for you before reading the heading and the tilt. `withGyroInverted` applies to the resulting heading. There is no gyro offset: the pose estimator keeps the offset between the gyro and the pose, so set the robot's heading with the starting pose, [`SwerveDrive.resetOdometry(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29) or [`zeroOdometryHeading()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroOdometryHeading%28%29).

| Getter                | Returns      | Description                                                                                                                                                                                                                                                                           |
| --------------------- | ------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#getGyroRotation3d%28%29) | `Rotation3d` | The robot's attitude: the gyro attitude rotated into the robot frame for the configured [`GyroAxis`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/enums/GyroAxis.html), with the inversion applied to its yaw. The yaw is the heading, wrapped to +/-180 degrees; roll and pitch are the robot's tilt. Throws `IllegalStateException` if no gyro was set. |

{% hint style="warning" %}
`getGyroAngle()` was removed. Use [`getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#getGyroRotation3d%28%29) (on the config or on [`SwerveDrive`](swerve-drive.md#gyro), which also handles simulation), e.g. [`getGyroRotation3d().toRotation2d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#getGyroRotation3d%28%29) for a `Rotation2d` heading. `withGyro` now takes a `Supplier<Rotation3d>` instead of a `Supplier<Angle>`.
{% endhint %}

```java
// Pigeon 2 mounted on its side, so the robot turning is the gyro's pitch.
SwerveDriveConfig config = new SwerveDriveConfig(this, fl, fr, bl, br)
    .withGyro(pigeon::getRotation3d)
    .withGyroHeadingAxis(GyroAxis.PITCH);
```

***

## DataLog telemetry

[`SwerveDriveConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SwerveDriveConfig.html) itself has no `withDataLogName(...)` method: DataLog output is configured on a [`SwerveDriveTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html) (`yams.core.telemetry`) and wired in via [`withTelemetry(String name, SwerveDriveTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29):

```java
SwerveDriveConfig config = new SwerveDriveConfig(this, frontLeft, frontRight, backLeft, backRight)
    .withGyro(m_gyro::getRotation3d)
    .withTelemetry("swerve", new SwerveDriveTelemetryConfig(TelemetryVerbosity.HIGH)
        .withDataLogName("swerve"));  // logs pose, gyro, chassis speeds, module states
```

[`SwerveDriveTelemetryConfig(TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#%3Cinit%3E%28yams.core.telemetry.enums.TelemetryVerbosity%29) is shorthand for [`new SwerveDriveTelemetryConfig().withTelemetryVerbosity(verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#%3Cinit%3E%28yams.core.telemetry.enums.TelemetryVerbosity%29).

{% hint style="warning" %}
[`withTelemetry(name, SwerveDriveTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29) replaces the default field selection entirely; if you pass a config, call `withTelemetryVerbosity(...)` (or the individual `with*()` field methods) on it yourself, since a bare [`new SwerveDriveTelemetryConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SwerveDriveTelemetryConfig.html#%3Cinit%3E%28%29) has every field disabled. This DataLog name does **not** cascade to the modules passed to the constructor, or to those modules' drive/azimuth motors. Each [`SwerveModuleConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html) needs its own telemetry setup (see [SwerveModuleConfig](swerve-module-config.md#datalog-telemetry)), and each motor's [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html) needs its own [`withTelemetry(name, SmartMotorControllerTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveDriveConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SwerveDriveTelemetryConfig%29) for field-level control and its own DataLog name.
{% endhint %}

***

## Example

{% tabs %}
{% tab title="Commands v2" %}
```java
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;

// Inside a SubsystemBase constructor.
SwerveDriveConfig config = new SwerveDriveConfig(this, frontLeft, frontRight, backLeft, backRight)
    .withGyro(m_gyro::getRotation3d)
    .withMaximumChassisSpeed(MetersPerSecond.of(4.5), RadiansPerSecond.of(Math.PI * 2))
    .withTranslationController(new PIDController(1, 0, 0))
    .withRotationController(new PIDController(1, 0, 0))
    .withTelemetry("swerve", new SwerveDriveTelemetryConfig(TelemetryVerbosity.HIGH)
        .withDataLogName("swerve"));
SwerveDrive drive = new SwerveDrive(config);
```
{% endtab %}

{% tab title="Commands v3" %}
```java
import yams.commands3.config.SwerveDriveConfig;
import yams.commands3.swerve.SwerveDrive;

// Inside a Mechanism constructor.
SwerveDriveConfig config = new SwerveDriveConfig(this, frontLeft, frontRight, backLeft, backRight)
    .withGyro(m_gyro::getRotation3d)
    .withMaximumChassisSpeed(MetersPerSecond.of(4.5), RadiansPerSecond.of(Math.PI * 2))
    .withTranslationController(new PIDController(1, 0, 0))
    .withRotationController(new PIDController(1, 0, 0))
    .withTelemetry("swerve", new SwerveDriveTelemetryConfig(TelemetryVerbosity.HIGH)
        .withDataLogName("swerve"));
SwerveDrive drive = new SwerveDrive(config);
```
{% endtab %}
{% endtabs %}

***

## See also

* [C++ SwerveDriveConfig](../../c++-reference/swerve/swerve-drive-config.md)
* [SwerveDrive](swerve-drive.md)
* [SwerveModuleConfig](swerve-module-config.md)
