---
icon: gear
---

# Swerve Module

Every [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config) option, with a graphic and an example, is on the [SwerveModuleConfig](../../reference/mechanism-configs/swerve-module-config.md) page under this one.

## How a swerve module works

<figure><img src="../../.gitbook/assets/mech-module-how.png" alt="A swerve module seen from above, with its speed along the wheel and its angle. The drive motor uses velocity control to set how fast the wheel rolls. The azimuth motor uses position control with wrapping to set which way the wheel points. An absolute encoder tells the azimuth where the wheel is at startup. The module&#x27;s state is a SwerveModuleVelocity, a speed and an angle."><figcaption><p>One module is a drive motor, an azimuth motor and an absolute encoder.</p></figcaption></figure>

A module has one job: make its wheel roll at a speed, pointing at an angle. The drive motor runs velocity control for the speed, and the azimuth motor runs position control for the angle. An absolute encoder tells the azimuth which way the wheel points when the robot turns on, because the azimuth motor's own encoder starts at zero wherever the wheel happens to be.

Both motors are ordinary [`SmartMotorController`s](../../reference/editor/), each with its own [`SmartMotorControllerConfig`](../../reference/editor/config/), so everything about gearing, gains and current limits applies to them unchanged.

## Commands v2, Commands v3 and functions

A [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) has no commands of its own, and is the same class in Commands v2 and Commands v3: `yams.core.mechanisms.swerve.SwerveModule`. The only difference is the package its two motor configs come from, `yams.commands2.config` or `yams.commands3.config`. The [`SwerveDrive`](driving.md#commands) is what you command, and it sets each module for you.

You rarely call a module directly, but these are the functions it has:

| Function                                                   | What it does                                                                                                                                                                                                             |
| ---------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [`setSwerveModuleState(SwerveModuleVelocity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#control)               | Set the wheel's speed and angle. The [optimization, cosine compensation and velocity deadband](../../reference/mechanism-configs/swerve-module-config.md) are applied first. An overload adds a drive feedforward force. |
| [`setAzimuthAngle(Rotation2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#control)                              | Turn the wheel to an angle without driving it.                                                                                                                                                                           |
| [`getState()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#state)                                               | The wheel's current speed and angle, and how fast the azimuth is turning.                                                                                                                                                |
| [`getPosition()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#state)                                            | How far the wheel has rolled, and its angle. Used for odometry.                                                                                                                                                          |
| [`seedAzimuthEncoder()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#control)                                     | Set the azimuth motor's encoder from the absolute encoder.                                                                                                                                                               |
| [`getRawAbsoluteEncoderAngle()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#state)                             | The absolute encoder's reading with no offset, for [finding the offset](../../reference/mechanism-configs/swerve-module-config.md#withabsoluteencoderoffset).                                                            |
| [`getDriveMotorController()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#state), [`getAzimuthMotorController()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#state) | The two motors, for anything YAMS does not wrap.                                                                                                                                                                         |

[`SwerveDrive.updateTelemetry()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#lifecycle) and [`SwerveDrive.simIterate()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#lifecycle) update every module, so you do not call those on a module yourself.

See [Swerve Drive](./) first for how modules fit into the drive as a whole. This page goes deeper on [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) and [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config) themselves.

Both are in `yams.core` and are shared by Commands v2 and Commands v3, so the imports are the same whichever vendordep you use:

```java
import yams.core.mechanisms.config.SwerveModuleConfig;
import yams.core.mechanisms.swerve.SwerveModule;
```

Module states are WPILib 2027 `SwerveModuleVelocity`s (the 2027 name for `SwerveModuleState`).

## Setting up a module on a real robot

Finding each module's absolute encoder offset, checking which way the motors turn and tuning the azimuth and drive motors are steps in a tutorial now: see [Step 5: On the real robot](../../tutorials/swerve-drive/real-robot.md).

## A fully configured module

Here's every [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config) option from this page in one place. The sections below explain each call, and [SwerveModuleConfig](../../reference/mechanism-configs/swerve-module-config.md) has one section per option:

```java
SwerveModuleConfig moduleConfig = new SwerveModuleConfig(driveSMC, azimuthSMC)
      .withAbsoluteEncoder(encoder.getAbsolutePosition().asSupplier())
      .withAbsoluteEncoderOffset(Rotations.of(0.25))
      .withAbsoluteEncoderGearing(new GearBox(new double[]{1.5}))
      .withLocation(Meters.of(0.3), Meters.of(0.3))
      .withOptimization(true)
      .withCosineCompensation(true)
      .withVelocityDeadband(MetersPerSecond.of(0.05))
      .withTelemetry("frontleft", TelemetryVerbosity.HIGH);

SwerveModule fl = new SwerveModule(moduleConfig);
```

{% hint style="info" %}
[`withWheelRadius(Distance)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) also exist on [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config), but the source recommends setting wheel size on the drive motor's [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) instead (see [Swerve Drive's Basic Swerve Config](./#basic-swerve-config)), so they're left out above.
{% endhint %}

## Two motors, one module

A [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) pairs exactly two [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller)s: a drive motor (velocity control, drives the wheel) and an azimuth motor (position control, steers the wheel). [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config)'s constructor takes both directly:

```java
SwerveModuleConfig moduleConfig = new SwerveModuleConfig(driveSMC, azimuthSMC);
SwerveModule fl = new SwerveModule(moduleConfig);
```

See [Swerve Drive's Basic Swerve Config](./#basic-swerve-config) for a full worked example with the rest of the chain filled in.

{% hint style="info" %}
There's also a no-arg `SwerveModuleConfig()` constructor paired with [`withSmartMotorController(drive, azimuth)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods), for cases where the config needs to exist before both motor controllers are ready. Calling [`withSmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) twice on the same config throws an `IllegalStateException`, it's meant to be set exactly once.
{% endhint %}

```java
SwerveModuleConfig moduleConfig = new SwerveModuleConfig();
moduleConfig.withSmartMotorController(driveSMC, azimuthSMC);
```

## Absolute encoder wiring

Unlike an [`Arm`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm) or [`Elevator`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator), a swerve azimuth motor has no safe "starting position" to assume, the wheel could be facing any direction when the robot powers on. That's why [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) reads the absolute encoder and seeds the azimuth motor's relative encoder from it at construction time ([`seedAzimuthEncoder()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#control), rather than requiring a homing routine.

[`SwerveModuleConfig.withAbsoluteEncoder(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) has two forms:

* Pass a same-vendor absolute encoder object directly, and YAMS wires it into the azimuth [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) as an external feedback encoder. The azimuth config must also have [`withUseExternalFeedbackEncoder(true)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-external-encoder).
* Pass a `Supplier<Angle>` (or `DoubleSupplier`) for any other absolute encoder, such as a CANcoder read through its own API on a non-CTRE azimuth motor.

A CANcoder feeding a `TalonFXWrapper` azimuth motor is same-vendor, so it can be passed directly. The azimuth motor's closed loop then runs on the CANcoder, so its config needs [`withUseExternalFeedbackEncoder(true)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-external-encoder). Without it, `new SwerveModule(...)` throws a `SmartMotorControllerConfigurationException` (`External encoder cannot be used without external feedback`).

```java
CANBus canBus = new CANBus(CANPort.CAN_S0);
CANcoder canCoder = new CANcoder(3, canBus);

SmartMotorControllerConfig azimuthCfg = new SmartMotorControllerConfig(this)
      .withClosedLoopController(4, 0, 0)
      .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
      .withGearing(new MechanismGearing(12.8))
      // Required with a same-vendor absolute encoder: SwerveModule throws without it.
      .withUseExternalFeedbackEncoder(true);
SmartMotorController azimuthSMC = new TalonFXWrapper(new TalonFX(2, canBus), DCMotor.getKrakenX60(1), azimuthCfg);

SwerveModuleConfig moduleConfig = new SwerveModuleConfig(driveSMC, azimuthSMC)
      .withAbsoluteEncoder(canCoder)
      .withAbsoluteEncoderOffset(Rotations.of(0.25)); // the encoder's reading with the wheel forward, bevel left

// withAbsoluteEncoder and withAbsoluteEncoderOffset change azimuthCfg, so apply it again.
azimuthSMC.applyConfig(azimuthCfg);
```

You can also set the external encoder inside the azimuth config yourself, which also lets you set its other options. [`withExternalEncoderZeroOffset(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) is read back with `getExternalEncoderZeroOffset()` (formerly `getZeroOffset()`).

```java
SmartMotorControllerConfig azimuthCfg = new SmartMotorControllerConfig(this)
      .withExternalEncoder(canCoder)
      .withExternalEncoderZeroOffset(Rotations.of(0.25))
      .withExternalEncoderInverted(true)
      .withClosedLoopController(50, 0, 0.5)
      .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
      .withUseExternalFeedbackEncoder(true);

SmartMotorController azimuthSMC = new TalonFXWrapper(new TalonFX(2, canBus), DCMotor.getKrakenX60(1), azimuthCfg);

SwerveModuleConfig moduleConfig = new SwerveModuleConfig(driveSMC, azimuthSMC);
```

[`withContinuousWrapping`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) makes the CANcoder read -180° to 180° and lets the azimuth take the shortest way round. [`withUseExternalFeedbackEncoder(true)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-external-encoder) makes the azimuth's closed-loop controller run on the absolute encoder all the time. Whenever the azimuth config has an external encoder, [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) requires it, and throws if it is missing. To read an absolute encoder only once at startup and run the closed loop on the motor's own encoder, use the `Supplier<Angle>` form below instead: the module seeds the motor's encoder from it with [`seedAzimuthEncoder()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#control).

A CANcoder feeding a REV azimuth motor is a different vendor, so it goes through the `Supplier<Angle>` form instead:

```java
.withAbsoluteEncoder(canCoder.getAbsolutePosition().asSupplier())
.withAbsoluteEncoderOffset(Rotations.of(0.25)) // bevel-left zero offset
```

`getAbsoluteEncoderAngle()` returns the angle with gearing and offset applied, the value actually used for seeding and optimization. [`getRawAbsoluteEncoderAngle()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#state) returns the same reading with no offset or gearing conversion applied, and the module publishes it as `encoder`: that raw reading, taken with the wheel forward and the bevel gear left, is the offset. [Step 5: On the real robot](../../tutorials/swerve-drive/real-robot.md#set-the-absolute-encoder-offsets) walks through it.

```java
Angle angle = moduleConfig.getAbsoluteEncoderAngle();
Angle raw = moduleConfig.getRawAbsoluteEncoderAngle().get();
```

## Optimization and cosine compensation

Two [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config) flags exist purely to make a module track its setpoint more efficiently:

* [`withOptimization(true)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) optimizes each state like WPILib's `SwerveModuleVelocity.optimize(...)`, so a module never rotates more than 90 degrees to reach a target heading (it reverses the drive direction instead of steering the long way around). [`SwerveDriveConfig.withModuleStateOptimization(boolean)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods) overrides this flag on every module of a drive at once, even while it is running.
* [`withCosineCompensation(true)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) scales the commanded drive velocity by the cosine of the angle error between the module's current heading and its desired heading, so a module that hasn't finished rotating yet doesn't also try to drive at full speed in the wrong direction.

```java
moduleConfig.withOptimization(true)
            .withCosineCompensation(true);
```

Both are safe to leave enabled for essentially every swerve module; they exist as flags mainly so you can disable them while debugging module behavior in isolation. [`SwerveModuleConfig.getOptimizedState(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#state-helpers) is what [`SwerveModule.setSwerveModuleState(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#control) calls every loop to apply both before commanding the motors.

### The flip-decision feedback loop

When optimization is enabled, the module decides every loop whether to flip 180 degrees (and reverse the drive) or steer straight to the target.

Kinematics recomputes the raw desired angle from scratch every loop with no memory of a prior flip, and a wheel that is still turning can sit near 90 degrees from both orientations of a target that keeps moving, such as a path starting off in a new direction. Choosing by the measured angle alone would reverse the wheel back and forth. [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config) therefore remembers `lastCommandedAngle`, the orientation it last actually sent, and keeps that orientation unless the other one is better by more than 30 degrees of hysteresis (see `SwerveModuleVelocityWithAzimuth.optimize(...)`. That avoids the module chattering between two headings.

## Velocity deadband

[`SwerveModuleConfig.withVelocityDeadband(LinearVelocity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) sets a wheel speed at or below which the module stops and holds its current angle, instead of steering to the angle the kinematics ask for. The default is 0.1 m/s.

<figure><img src="../../.gitbook/assets/swerve-velocity-deadband.gif" alt="Animation of a wheel whose requested speed sweeps from 0 to 0.3 meters per second and back. While the request is inside the 0.1 meters per second deadband the commanded speed is zero and the wheel is stopped. Above it the commanded speed equals the request"><figcaption><p>Requested and commanded wheel speed with the default 0.1 m/s deadband.</p></figcaption></figure>

**Why it exists.** When the driver lets go of the stick the requested speed is nearly zero, and the direction of a nearly zero velocity is mostly noise. Without the deadband every module would keep steering to chase that noise, which looks like constant, pointless wheel chatter.

**What it costs.** The robot cannot move slower than the deadband:

| Requested wheel speed    | What the module does                       |
| ------------------------ | ------------------------------------------ |
| Above the deadband       | Drives at that speed and steers normally.  |
| At or below the deadband | Stops, and holds the angle it already has. |

That matters whenever the robot is meant to creep:

* **Lining up slowly by hand.** Gentle stick pushes do nothing until the request passes the deadband, then the robot starts with a small jump.
* **The end of auto-align or a path.** As a PID closes in on its target it asks for smaller and smaller speeds. Once they drop inside the deadband the wheels stop, and the robot can settle a little short of the target.
* **Slow turns.** Wheels closer to the center of rotation move slower, so they can fall inside the deadband while the others keep driving.

If the robot stops short or will not creep, lower the deadband. If the wheels twitch at rest, raise it. Pass `null` to turn it off and always steer.

```java
moduleConfig.withVelocityDeadband(MetersPerSecond.of(0.05));
```

The deadband does not apply when the drive locks its wheels with [`lockPose()`](driving.md#locking-the-wheels-x-pattern): [`SwerveModule.setAzimuthAngle(Rotation2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#control) uses [`SwerveModuleConfig.getLockedState(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#state-helpers), which turns the wheel to the lock angle at zero speed instead of holding it where it is. Azimuth [live tuning](../../how-to-tuning/live-tuning/swerve-drive.md) turns the wheels the same way, through [`SwerveDrive.setAzimuthAngles(Rotation2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving).

## Steer to drive coupling

On most modules the drive gearing turns the wheel when the azimuth rotates, even with the drive motor still, so steering alone would drive the wheel and skew its speed and odometry. [`withCouplingRatio(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) compensates for this the same way the CTRE swerve API does: the drive setpoint includes the motion steering causes, and that motion is removed from the measured wheel speed and distance.

```java
moduleConfig.withCouplingRatio(3.5); // drive motor rotations per azimuth rotation, e.g. kCoupleRatio from CTRE Tuner X
```

[`withCouplingRatio(GearBox)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) takes the same ratio as a [`GearBox`](https://yams.yassrobotics.com/api-reference/java-reference/gearing/gearbox) from the drive motor (input) to the azimuth (output). A ratio of `0` disables compensation.

## Module telemetry

Each module publishes its raw absolute encoder angle and its state under the drive's table: see [Module telemetry](telemetry-and-tuning.md#module-telemetry).

## How SwerveDrive uses each module

[`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) computes one `SwerveModuleVelocity[]` per loop from the requested `ChassisVelocities` via kinematics, then calls [`setSwerveModuleState(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#control) on each module. That call is also where [optimization and cosine compensation](swerve-module.md#optimization-and-cosine-compensation) are actually applied, so the state [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) asked for and the state a module actually drives to can differ slightly by design.

## Code reference

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/SwerveSubsystem.java" %}
