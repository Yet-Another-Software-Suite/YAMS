---
icon: car-side
---

# Swerve Drive

This page explains how [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) works and how it is built. The pages under it go deeper: see [The rest of the drive](#the-rest-of-the-drive). Every [`SwerveDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config) option, with a graphic and an example, is on the [SwerveDriveConfig](../../reference/mechanism-configs/swerve-drive-config.md) page under this one. To build one from scratch, follow the [Swerve Drive tutorial](../../tutorials/swerve-drive/).

## How a swerve drive works

<figure><img src="../../.gitbook/assets/mech-swerve-how.png" alt="A flow diagram. You ask for a ChassisVelocities with vx, vy and omega. The kinematics, built from the module locations, turn it into four module states, a speed and an angle each. Odometry combines wheel travel and the gyro into the robot&#x27;s pose, which feeds field relative driving, auto-align and paths."><figcaption><p>From one chassis velocity to four wheels, and back to a pose.</p></figcaption></figure>

You tell the drive how the whole robot should move, as a `ChassisVelocities`: forward speed, sideways speed and turn rate. The drive's kinematics, built from where each module is, turn that into a speed and an angle for every wheel. Each [swerve module](swerve-module.md) then steers and drives its own wheel.

Going the other way, the drive adds up how far each wheel has rolled and combines it with the gyro to estimate where the robot is on the field. That pose is what makes field relative driving, auto-align and path following possible.

## Why `SwerveDrive` is different from other mechanisms

Every other mechanism in YAMS ([`Arm`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm), [`Elevator`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator), [`Pivot`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot), [`FlyWheel`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel)) wraps a single [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller). [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) is a mechanism made of mechanisms: it owns an array of [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module)s, and each [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) owns two [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller)s of its own (drive and azimuth). [`SwerveDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config) is where the two levels meet: you build each [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) (and its own [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config)) first, then hand the finished modules to [`SwerveDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config), which derives the robot's kinematics automatically from where you told each module it physically sits.

## Basic swerve config

Here is the shape of a four-module config, condensed from the [tutorial](../../tutorials/swerve-drive/). The modules are passed front left, front right, back left, back right. The kinematics come from each module's location, so that order is not what makes the robot drive, but arrays such as [`getModuleStates()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose) and the feedforward `Force[]` use the same order.

Robot code imports [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config), [`SwerveDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config), [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) and [`SwerveInputStream`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream) from the command framework package that matches your vendordep, and everything else from `yams.core`:

{% tabs %}
{% tab title="Commands v2" %}
```java
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;
import yams.commands2.swerve.SwerveInputStream;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.SwerveModuleConfig;
import yams.core.mechanisms.swerve.SwerveModule;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
```
{% endtab %}

{% tab title="Commands v3" %}
```java
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.config.SwerveDriveConfig;
import yams.commands3.swerve.SwerveDrive;
import yams.commands3.swerve.SwerveInputStream;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.SwerveModuleConfig;
import yams.core.mechanisms.swerve.SwerveModule;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
```

In Commands v3, `this` is your `Mechanism` instead of a `Subsystem`.
{% endtab %}
{% endtabs %}

A fragment for your subsystem's or mechanism's constructor. `driveMotor`, `azimuthMotor`, `encoder` and `gyro` are your hardware objects, and the gains are placeholders:

```java
SmartMotorControllerConfig driveCfg = new SmartMotorControllerConfig(this)
      .withWheelDiameter(Inches.of(4))
      .withGearing(new MechanismGearing(6.75))
      .withClosedLoopController(0.3, 0, 0)
      .withFeedforward(new SimpleMotorFeedforward(0, 0.85))
      .withStatorCurrentLimit(Amps.of(40))
      .withTelemetry("driveMotor", TelemetryVerbosity.HIGH);

SmartMotorControllerConfig azimuthCfg = new SmartMotorControllerConfig(this)
      .withClosedLoopController(4, 0, 0)
      .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
      .withGearing(new MechanismGearing(12.8))
      .withStatorCurrentLimit(Amps.of(20))
      .withTelemetry("angleMotor", TelemetryVerbosity.HIGH);

SmartMotorController driveSMC   = new SparkWrapper(driveMotor,   DCMotor.getNEO(1), driveCfg);
SmartMotorController azimuthSMC = new SparkWrapper(azimuthMotor, DCMotor.getNEO(1), azimuthCfg);

SwerveModuleConfig moduleConfig = new SwerveModuleConfig(driveSMC, azimuthSMC)
      .withAbsoluteEncoder(encoder.getAbsolutePosition().asSupplier())
      .withAbsoluteEncoderOffset(Degrees.of(64.2)) // this module's own reading, wheel forward
      .withLocation(Meters.of(0.3), Meters.of(0.3)) // front, left, from robot center
      .withOptimization(true)
      .withTelemetry("frontleft", TelemetryVerbosity.HIGH);

SwerveModule fl = new SwerveModule(moduleConfig);
// ...repeat for fr, bl, br with their own locations...

SwerveDriveConfig config = new SwerveDriveConfig(this, fl, fr, bl, br)
      .withGyro(gyro::getRotation3d) // e.g. a Pigeon2 or the SystemCore's OnboardIMU
      .withMaximumChassisSpeed(MetersPerSecond.of(4.5), DegreesPerSecond.of(360))
      .withTranslationController(new PIDController(1.0, 0, 0))
      .withRotationController(new PIDController(1.0, 0, 0))
      .withStartingPose(new Pose2d());

SwerveDrive drive = new SwerveDrive(config);
```

## Module location drives the kinematics

[`SwerveModuleConfig.withLocation(front, left)`](../../reference/mechanism-configs/swerve-module-config.md#withlocation) is not just bookkeeping. [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) builds its `SwerveDriveKinematics` directly from the locations of every module you pass it, so the drive and rotate math is always right for your chassis without you ever constructing a `SwerveDriveKinematics` yourself.

{% hint style="warning" %}
Every module needs its location set before it's handed to [`SwerveDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config). A missing or wrong location silently produces incorrect kinematics rather than a compile error, so double check trackwidth/wheelbase math when a robot doesn't drive straight.
{% endhint %}

The [`withOptimization(true)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) seen in the config above is a per-module flag, not a drive-level one. See [Optimization and Cosine Compensation](swerve-module.md#optimization-and-cosine-compensation) on the Swerve Module page for what it (and its counterpart [`withCosineCompensation`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) actually does.

## Setting up a swerve drive on a real robot

Setting the encoder offsets, checking every direction, tuning the modules and the first drive on the ground are steps in a tutorial now: see [Step 5: On the real robot](../../tutorials/swerve-drive/real-robot.md). It ends with the speed limits, the drift corrections and auto-align, in the order to do them.

## The rest of the drive

| Page | What it covers |
| --- | --- |
| [Driving](driving.md) | The commands, the driving functions, field and robot relative speeds, driving from a controller, locking the wheels, and asking the drive where it is. |
| [The gyro](gyro.md) | Giving the drive its gyro, inverting it, gyros mounted on their side, and reading the heading. |
| [Auto-align and paths](auto-align-and-paths.md) | Driving to a pose, and following PathPlanner paths with feedforward forces. |
| [Telemetry and tuning](telemetry-and-tuning.md) | What the drive and its modules publish at each verbosity, and the live tuning keys. |
| [Swerve Module](swerve-module.md) | One module: its absolute encoder, optimization, velocity deadband and coupling. |

## Code reference

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/SwerveSubsystem.java" %}
