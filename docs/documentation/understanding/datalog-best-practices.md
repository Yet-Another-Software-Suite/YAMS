---
icon: database
---

# DataLog best practices

{% hint style="info" %}
Using DataLog will increase your storage usage on the SystemCore and could have negative consequences if left unmanaged. Review [WPILib's DataLog documentation](https://docs.wpilib.org/en/stable/docs/software/telemetry/datalog.html#custom-data-logging-using-datalog) for more information.
{% endhint %}

Every YAMS telemetry field is published to NetworkTables by default. You can also add any field to a WPILib `DataLog`: the file AdvantageScope reads offline, which WPILib's `DataLogManager` saves to a USB drive or the SystemCore's storage during a match.

This page covers how to control both separately. It also covers the one place where the rules are different: [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive).

## The two knobs: NetworkTables and DataLog

For any single-motor mechanism ([`Arm`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm), [`Elevator`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator), [`Pivot`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot), [`FlyWheel`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel), [`DifferentialMechanism`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/differential-mechanism), [`DoubleJointedArm`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/double-jointed-arm)) telemetry is controlled per motor controller with [`SmartMotorControllerTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config):

```java
SmartMotorControllerTelemetryConfig telemetryConfig = new SmartMotorControllerTelemetryConfig()
    .withTelemetryVerbosity(TelemetryVerbosity.LOW)
    .withStatorCurrent()
    .withTemperature()
    .withDataLogName("motors/shooter")   // log the fields above to DataLog...
    .withoutNetworkTables();             // ...and don't publish them to NT4

SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
    .withClosedLoopController(4, 0, 0)
    .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
    .withTelemetry("ShooterMotor", telemetryConfig);
```

* [`withDataLogName(name)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels) turns on DataLog for every field enabled on that config, under the given prefix.
* [`withoutNetworkTables()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels) (or [`withNetworkTables(false)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels)) stops those fields from being published to NT4 at all. You can freely enable DataLog, NetworkTables, both, or neither, they're independent toggles.
* Which fields get logged is controlled the same way for both destinations, there's only one set of enabled fields, per [`withTelemetryVerbosity()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels) and the individual `with*()` methods described in [Telemetry](telemetry.md).

{% hint style="success" %}
Set a DataLogName for competition matches. It costs almost nothing to add and gives you a full record to review between matches, often the difference between guessing why a mechanism stalled and knowing exactly why.
{% endhint %}

## Choosing what to log

Every field is off by default. [`withTelemetryVerbosity()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels) gives you a preset (`LOW` → `MID` → `HIGH`, each including everything below it), so you don't have to turn on dozens of fields by hand. Then add or remove single fields as needed.

A few guidelines:

* **Don't just reach for `HIGH` everywhere.** `HIGH` includes PID gains, feedforward gains, current limits, and every boolean status flag, useful while tuning, but mostly redundant once a mechanism is dialed in. Prefer `LOW` or `MID` plus the handful of fields you actually watch (current, temperature, setpoint and position) for a competition build.
* **Prune before you log, not after.** DataLog files only grow, there's no way to selectively remove a field after the fact without re-recording. Decide what you need before the match, not while reviewing the log afterward.
* **DataLog is not a substitute for NetworkTables during development.** Live tools (Elastic, Shuffleboard, AdvantageScope in live mode) read NT4, not DataLog. Keep NetworkTables on while you're actively tuning, and consider disabling it only for fields you truly don't need live, once you're locking in a competition build.

Need to flip a field that doesn't have its own `with*()` method, or several fields at once? [`withCustom(field, value)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-custom-escape-hatch) takes any `BooleanTelemetryField` or `DoubleTelemetryField` (or an array of either) plus a boolean, and turns them on or off:

```java
SmartMotorControllerTelemetryConfig telemetryConfig = new SmartMotorControllerTelemetryConfig()
    .withTelemetryVerbosity(TelemetryVerbosity.LOW)
    .withCustom(new SmartMotorControllerTelemetry.DoubleTelemetryField[]{
        SmartMotorControllerTelemetry.DoubleTelemetryField.SupplyCurrent,
        SmartMotorControllerTelemetry.DoubleTelemetryField.StatorCurrentLimit
    }, true);
```

## Enabling/disabling NetworkTables conditionally

[`withNetworkTables(boolean)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels) takes a plain boolean, read once when the config is built, so drive it from a constant you set before you deploy:

```java
// Constants.java: set to true before you deploy for matches.
public static final boolean COMPETITION = false;

SmartMotorControllerTelemetryConfig telemetryConfig = new SmartMotorControllerTelemetryConfig()
    .withTelemetryVerbosity(TelemetryVerbosity.LOW)
    .withDataLogName("motors/shooter")
    .withNetworkTables(!Constants.COMPETITION);
```

This keeps full NT4 telemetry for pit testing and practice, and drops NT4 traffic (while still writing to DataLog) in the code you deploy for matches.

{% hint style="warning" %}
`RobotState.isFMSAttached()` does not work here. The config is built when the robot code starts, before the field connects, so it reads `false` and NetworkTables stays on in every match.
{% endhint %}

## Swerve drive is different

{% hint style="warning" %}
[`SwerveDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config) and [`SwerveModuleConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config) **don't** use [`SmartMotorControllerTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config). They have their own: [`SwerveDriveTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config) and [`SwerveModuleTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config).

* They work the same way: a verbosity preset plus single `with*()` fields, [`withoutNetworkTables()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels), and [`withDataLogName(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels).
* The DataLog name for the drive's fields (pose, gyro, chassis speeds, module states) and a module's absolute encoder angle has to go through the telemetry config. Neither `SwerveDriveConfig` nor `SwerveModuleConfig` has its own `withDataLogName(...)`.
{% endhint %}

[`SwerveDriveConfig.withTelemetry(name, TelemetryVerbosity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config#builder-methods) and [`SwerveModuleConfig.withTelemetry(name, TelemetryVerbosity)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) pick a verbosity preset, the same way a single-motor mechanism does. Both always take the telemetry name first: there's no version without a name.

For more control, give [`withTelemetry(name, ...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-subsystem-mechanism-and-telemetry) a [`SwerveDriveTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config) or [`SwerveModuleTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-telemetry-config) instead of a plain `TelemetryVerbosity`. That lets you turn on single fields, turn off NetworkTables, or set a DataLog name for the drive and module fields (pose, gyro, chassis speeds, module states, absolute encoder angle).

You can still send this to DataLog:

```java
SwerveDriveConfig driveConfig = new SwerveDriveConfig(this, frontLeft, frontRight, backLeft, backRight)
    .withGyro(gyro::getRotation3d)
    .withTelemetry("swerve", new SwerveDriveTelemetryConfig(TelemetryVerbosity.HIGH)
        .withDataLogName("swerve"));                 // logs pose, gyro, chassis speeds, module states

SwerveModuleConfig frontLeftConfig = new SwerveModuleConfig(driveMotorFL, azimuthMotorFL)
    .withWheelRadius(Meters.of(0.0508))
    .withLocation(new Translation2d(0.381, 0.381))
    .withTelemetry("FrontLeft", new SwerveModuleTelemetryConfig(TelemetryVerbosity.HIGH)
        .withDataLogName("swerve/frontLeft"));       // logs this module's absolute encoder angle (+ state at HIGH)
```

`new SwerveDriveTelemetryConfig(TelemetryVerbosity.HIGH)`/`new SwerveModuleTelemetryConfig(TelemetryVerbosity.HIGH)` are shorthand constructors for `new SwerveDriveTelemetryConfig().withTelemetryVerbosity(TelemetryVerbosity.HIGH)` and the module equivalent. Each module's DataLog name is independent of the drive's [`SwerveDriveTelemetryConfig.withDataLogName(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config#builder-methods-output-channels) above, set it separately per module if you want per-module DataLog prefixes.

{% hint style="info" %}
Neither the drive's nor a module's DataLog name cascades to the drive/azimuth motors that make up that module. Setting one does not log the other, and neither logs the motors.
{% endhint %}

### Getting granular fields out of a swerve module's motors

The drive and azimuth motors of a [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module) are still ordinary [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller)s inside. For field-level control (or a DataLog name) on just the drive motor or just the azimuth motor, set it on that motor's own [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config), before you build the `SwerveModule`, just like a standalone motor:

```java
SmartMotorControllerTelemetryConfig driveTelemetry = new SmartMotorControllerTelemetryConfig()
    .withStatorCurrent()
    .withTemperature()
    .withDataLogName("swerve/frontLeft/drive");

SmartMotorControllerConfig driveMotorConfig = new SmartMotorControllerConfig(this)
    .withClosedLoopController(0.1, 0.0, 0.0)
    .withGearing(new MechanismGearing(GearBox.fromReductionStages(6.75)))
    .withTelemetry("driveMotor", driveTelemetry);

SmartMotorController driveMotorFL = new TalonFXWrapper(new TalonFX(10, new CANBus(CANPort.CAN_S0)), DCMotor.getKrakenX60(1), driveMotorConfig);
```

This gives you the same fine-grained control (and independent DataLog name) on that one motor that you'd get on any other mechanism's motor, it's only the swerve-level pose/gyro/chassis-speed/encoder fields that are all-or-nothing per verbosity level.

## Related pages

* [Telemetry](telemetry.md)
* [Swerve Drive](../tutorials/swerve-drive/)
* [How do I view my DataLog in AdvantageScope?](../how-to-simulation-and-logging/how-do-i-view-my-datalog-in-advantagescope.md)
