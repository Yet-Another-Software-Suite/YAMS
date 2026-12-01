---
icon: arrow-up-right-dots
---

# Upgrading from 2026 to 2027

YAMS 2027 is built on WPILib 2027 (`2027_alpha7`) and runs on the SystemCore. Code written for 2026 YAMS won't compile until it's updated, but most of the work is changing imports. Go through the steps in order, and build after each one.

## Steps

{% stepper %}
{% step %}
### Install WPILib 2027

Install the WPILib 2027 (`2027_alpha7`) release, which comes with Java 25, and open your project with it. Then install the 2027 builds of your vendor libraries: Phoenix 6 `26.70` alpha, REVLib 2027 and ThriftyLib 2027.

New 2027 projects put robot code in the `first.robot` package, with `first/Main.java` starting `first.robot.Robot`. The examples in these docs do too.

**Check it:** a new, empty 2027 project builds.
{% endstep %}

{% step %}
### Swap the YAMS vendordep

The 2026 vendordep (`yams.json`) doesn't work with WPILib 2027. Delete it from your project's `vendordeps` folder, then install **one** of these, for the command framework your robot uses:

| Command framework | Vendordep URL |
| --- | --- |
| Commands v2 | `https://cdn.yassrobotics.com/yams_commands2.json` |
| Commands v3 | `https://cdn.yassrobotics.com/yams_commands3.json` |

The two can't be installed together. C++ projects use the Commands v2 one, since WPILib has no C++ Commands v3. See [Installation](../#installation) for online and offline installs. If your `build.gradle` still points at the old `yet-another-software-suite.github.io` maven URL, change it to `https://cdn.yassrobotics.com/`.

**Check it:** `vendordeps/` has exactly one `yams_commands*.json`.
{% endstep %}

{% step %}
### Fix the WPILib imports

WPILib's packages now start with `org.wpilib` instead of `edu.wpi.first`. Use your editor's find and replace across the project, in this order:

1. Replace `edu.wpi.first.wpilibj2.command` with `org.wpilib.command2`.
2. Replace `edu.wpi.first.` with `org.wpilib.`.
3. Rename `ChassisSpeeds` to `ChassisVelocities`, and `SwerveModuleState` to `SwerveModuleVelocity`.

Build. A few classes moved to a different package too, so their imports still show red. For each one, delete the import, then click the class name and use VS Code's quick fix (**Ctrl+.**, or **Cmd+.** on macOS) to import it from its new place. The common ones:

| Class | 2027 import |
| --- | --- |
| `DCMotor` | `org.wpilib.math.system.DCMotor` |
| `Matrix`, `VecBuilder` | `org.wpilib.math.linalg.Matrix`, `org.wpilib.math.linalg.VecBuilder` |
| `Timer` | `org.wpilib.system.Timer` |
| `Trigger` | `org.wpilib.command2.button.Trigger` |

Some vendor constructors now take a CAN bus too, for example `new TalonFX(1, new CANBus(CANPort.CAN_S0))` and `new SparkMax(CANPorts.fromBusId(1), 2, MotorType.kBrushless)`.

**Check it:** no `edu.wpi.first` imports are left.
{% endstep %}

{% step %}
### Fix the YAMS imports

YAMS is now split into `yams.core`, which works with any command framework, and `yams.commands2` (or `yams.commands3`), which holds the classes that create commands. Two rules cover every import:

1. **Add `.core` after `yams`**: replace `import yams.` with `import yams.core.`. For example, `yams.motorcontrollers.local.SparkWrapper` becomes `yams.core.motorcontrollers.local.SparkWrapper`, and `yams.mechanisms.config.ArmConfig` becomes `yams.core.mechanisms.config.ArmConfig`.
2. **Then import these from `yams.commands2`** (or `yams.commands3`) instead:

| Classes | Import from |
| --- | --- |
| `Arm`, `Elevator`, `Pivot`, `FlyWheel`, `DifferentialMechanism`, `DoubleJointedArm` | `yams.commands2.mechanisms` |
| `SmartMotorControllerConfig`, `SwerveDriveConfig` | `yams.commands2.config` |
| `SwerveDrive`, `SwerveInputStream` | `yams.commands2.swerve` |

`yams.core` has classes with the same names, but they can't create commands, so always import these ones from `yams.commands2`.

Three enums that were inside `SmartMotorControllerConfig` have their own files now: `ControlMode` and `MotorMode` are in `yams.core.motorcontrollers.enums`, and `TelemetryVerbosity` is in `yams.core.telemetry.enums`.

For example, an arm subsystem's imports:

```java
// Before (2026)
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import yams.mechanisms.config.ArmConfig;
import yams.mechanisms.positional.Arm;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.local.SparkWrapper;
```

```java
// After (2027, Commands v2)
import org.wpilib.command2.SubsystemBase;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.Arm;
import yams.core.mechanisms.config.ArmConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
```

**Commands v3:** use `yams.commands3` in place of `yams.commands2`. The class that owns a mechanism implements `org.wpilib.command3.Mechanism` instead of extending `SubsystemBase`, and passes itself to `new SmartMotorControllerConfig(this)` the same way. Method names and arguments are the same in both.

**Check it:** no imports from `yams.` without `core`, `commands2` or `commands3` are left.
{% endstep %}

{% step %}
### Fix the API changes

Build again. The errors left are YAMS methods that changed. Most robots only hit the ones in [Every robot](#every-robot) below. The other groups only matter if your robot uses that feature.

**Check it:** the project builds.
{% endstep %}

{% step %}
### Run it in simulation

Run **WPILib: Simulate Robot Code**, enable the robot and run each mechanism once.

**Check it:** every mechanism moves the way it did in 2026.
{% endstep %}
{% endstepper %}

{% hint style="info" %}
**C++:** WPILib 2027 uses `wpi::` namespaces (for example `wpi::units::turn_t`, `wpi::math::Rotation2d`, `wpi::cmd::Trigger`) instead of `frc::`, `frc2::` and `units::`. YAMS's C++ include paths (`yams/mechanisms/positional/Arm.hpp`, ...) and `yams::` namespaces didn't change.
{% endhint %}

## API changes

### Every robot

#### Mechanisms take the `SmartMotorController` as a second argument

`.withSmartMotorController(...)` on the mechanism config is gone. Pass the [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller) to the mechanism's constructor instead. This is the same for [`Arm`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm), [`Elevator`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator), [`Pivot`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot) and [`FlyWheel`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel).

```java
// Before (2026)
FlyWheel flywheel = new FlyWheel(config.withSmartMotorController(smc));

// After (2027)
FlyWheel flywheel = new FlyWheel(config, smc);
```

#### Mass and starting position moved to the motor config

`withMass(...)` and `withStartingPosition(...)` were removed from the mechanism configs ([`ArmConfig`](https://yams.yassrobotics.com/api-reference/java-reference/config/arm-config), [`ElevatorConfig`](https://yams.yassrobotics.com/api-reference/java-reference/config/elevator-config), [`FlyWheelConfig`](https://yams.yassrobotics.com/api-reference/java-reference/config/flywheel-config)). Set them on the [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config) instead. Mass becomes a moment of inertia, from the length (or diameter) and weight:

```java
// Before (2026)
ArmConfig config = new ArmConfig()
    .withHardLimits(Degrees.of(-180), Degrees.of(180))
    .withMass(Pounds.of(8))
    .withStartingPosition(Degrees.of(-180));

// After (2027)
SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
    // ...
    .withMomentOfInertia(Inches.of(30), Pounds.of(8)) // the arm's length and weight
    .withStartingPosition(Degrees.of(-180));

ArmConfig config = new ArmConfig()
    .withHardLimits(Degrees.of(-180), Degrees.of(180));
```

For a flywheel, use its diameter as the length. If you know the moment of inertia from CAD, pass it directly: `.withMomentOfInertia(MomentOfInertia)`.

#### Renamed: `isNear` Trigger and `withIdleMode`

| 2026 | 2027 |
| --- | --- |
| `arm.isNear(angle, tolerance)` used as a `Trigger` | [`arm.near(angle, tolerance)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#triggers) |
| `.withIdleMode(MotorMode.BRAKE)` | [`.withZeroPower(MotorMode.BRAKE)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-motor-settings) |

[`isNear(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm#state-queries) still exists as a `boolean` check, for use outside a command. In C++ the Trigger factory is still `IsNear(...)`, and `withIdleMode` is `WithZeroPower`.

### Encoders

#### Renamed getters

| 2026 | 2027 (Java) | 2027 (C++) |
| --- | --- | --- |
| `getZeroOffset()` | `getExternalEncoderZeroOffset()` | `GetExternalEncoderZeroOffset()` |
| `getExternalEncoderPosition()` | `getExternalEncoderMechanismPosition()` | `GetExternalEncoderMechanismPosition()` |
| `getExternalEncoderVelocity()` | `getExternalEncoderMechanismVelocity()` | `GetExternalEncoderMechanismVelocity()` |
| (new) | `getRelativeMechanismPosition()` | `GetRelativeMechanismPosition()` |
| (new) | `getRelativeMechanismVelocity()` | `GetRelativeMechanismVelocity()` |

* `getMechanismPosition()` and `getMechanismVelocity()` are unchanged: they read the external encoder when [`withUseExternalFeedbackEncoder(true)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-external-encoder) is set, otherwise the motor's own encoder.
* The external encoder getters return an empty `Optional` when no external encoder is attached.
* The TalonFX wrapper now applies [`withExternalEncoderZeroOffset(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) only to the external encoder, not the motor's own.

#### Discontinuity point replaced by wrapping

`withExternalEncoderDiscontinuityPoint(...)` is gone. Set the range the encoder reads with [`withWrapping(min, max)`](../reference/editor/config/encoders.md#withwrapping), or with [`withContinuousWrapping(min, max)`](../reference/editor/config/closed-loop-control.md#withcontinuouswrapping) to also make the closed loop take the shortest path:

```java
// Before (2026)
.withExternalEncoderDiscontinuityPoint(Rotations.of(0.5))

// After (2027): the encoder reads [-0.5, 0.5) rotations
.withWrapping(Rotations.of(-0.5), Rotations.of(0.5))
```

`getContinuousWrapping()` and `getContinuousWrappingMin()` are now `getWrappingMax()` and `getWrappingMin()`, with `isWrappingContinuous()` (`GetWrappingMax`, `GetWrappingMin` and `IsWrappingContinuous` in C++). Continuous wrapping can't be combined with soft limits; [`withWrapping`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) can.

### Live tuning

Live tuning is still automatic when a motor's telemetry is `TelemetryVerbosity.HIGH`: YAMS mechanisms, and [`setupTelemetry()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#telemetry) with no arguments, register the "Live Tuning" command for you. Nothing changes unless you call [`setupTelemetry(NetworkTable, NetworkTable)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#telemetry) yourself. Then call [`setupLiveTuning()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-subsystem-mechanism-and-telemetry) after it:

```java
motor.setupTelemetry(telemetryTable, tuningTable);
motorConfig.setupLiveTuning();
```

Tunable values are in degrees and RPM (meters and meters per second for linear mechanisms). See [Live tuning](../how-to-tuning/live-tuning/).

### Motor controllers

* **Thrifty Nova:** a PID, and a trapezoidal position profile with its feedforward, now run on the Nova itself. Then only `SLOT_0` and `SLOT_1` exist, soft limits need both limits, and the temperature cutoff, closed loop maximum voltage, feedback synchronization threshold and control period are rejected. Other loops still run on the SystemCore. See [Where the loop runs](../reference/editor/config/closed-loop-control.md#where-the-loop-runs).
* **FIRST A301 (new):** [`A301Wrapper`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/a301-wrapper) drives it, with no `DCMotor`: `new A301Wrapper(new A301(CANPorts.fromBusId(1), 20), config)`. Its loop always runs on the SystemCore, and [`withGearing`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-gearing-and-measurement) includes its own gearbox. The [feature matrix](../reference/editor/feature-matrix.md#first-a301-a301wrapper) lists what it supports.

### EasyCRT

`EasyCRTConfig` is gone. [`EasyCRT`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt) now takes the three tooth counts and the two readings, and works out its own tolerance:

```java
// Before (2026)
EasyCRTConfig config = new EasyCRTConfig(encoderA::get, encoderB::get)
    .withCommonDriveGear(1.0, 100, 19, 21)
    .withAbsoluteEncoderOffsets(offsetA, offsetB)
    .withMechanismRange(Rotations.of(-1.5), Rotations.of(1.5))
    .withMatchTolerance(Rotations.of(0.006));
Optional<Angle> angle = new EasyCRT(config).getAngleOptional();

// After (2027)
Optional<Angle> angle = new EasyCRT(100, 19, 21).solve(encoderA.get(), encoderB.get());
```

* Offsets and inversion are set on the encoders now, or applied to the readings before you pass them in.
* [`solve(a, b)`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods) assumes travel centered on zero. Use [`solve(a, b, min, max)`](https://yams.yassrobotics.com/api-reference/java-reference/units/easy-crt#methods) otherwise.
* The result is the angle of the gear both pinions mesh with. If your mechanism is geared to that gear (the old `commonRatio`), divide by the ratio.
* The status, error and iteration getters and the gear recommender are gone. [EasyCRT](../understanding/easycrt/README.md) shows how to choose gears and check your margin.
* C++ changed the same way: `EasyCRT{100, 19, 21}.Solve(a, b)`.

### Swerve drive (Java)

* [`withGyro(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods) takes the gyro's full rotation, a `Supplier<Rotation3d>`: `.withGyro(pigeon::getRotation3d)`.
* `getGyroAngle()` is gone. Use [`drive.getGyroRotation3d().toRotation2d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro) for the heading, which wraps at ±180°.
* A gyro mounted on its side: add `.withGyroHeadingAxis(GyroAxis.ROLL)` or `GyroAxis.PITCH` (`yams.core.mechanisms.config.enums.GyroAxis`).
* Swerve methods take `ChassisVelocities` and `SwerveModuleVelocity`, for example [`drive.setRobotRelativeChassisSpeeds(ChassisVelocities)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving).
* [`lockPose()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving) now points every module at the robot's center (the X pattern) and holds it.
* [`SwerveInputStream`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream) can publish telemetry and live tuning values with `.withTelemetry(name, verbosity)`. See [Swerve Input Stream](../reference/swerve-input-stream/).

The C++ swerve API still uses `GetGyroAngle()`, and has no [`GyroAxis`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/gyro-axis) yet.
