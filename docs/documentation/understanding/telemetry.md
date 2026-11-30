---
icon: hand-pointer
---

# Telemetry

Telemetry is what YAMS tells you about your mechanisms while the code runs: where each one is, where it was asked to go, and what its motors are doing. You watch it live on a dashboard, and you can record it to look at after a match.

## Where to find your mechanism's values

While the code runs, YAMS publishes to NetworkTables, which dashboards such as AdvantageScope and Elastic read. It uses two tables, and nothing goes under `NT:/SmartDashboard`.

<figure><img src="../.gitbook/assets/telemetry-tree.png" alt="Two NetworkTables trees for an elevator named Elevator with a motor named ElevatorMotor. Under NT Mechanisms are the read-only values such as mechanism/position and motor/outputVoltage. Under NT Tuning are the editable values such as closedloop/feedback/kP, and the Live Tuning command"><figcaption><p>An elevator named <code>Elevator</code> with a motor named <code>ElevatorMotor</code>.</p></figcaption></figure>

| Table            | Holds                                   | Path                                       |
| ---------------- | --------------------------------------- | ------------------------------------------ |
| `NT:/Mechanisms` | What the mechanism is doing. Read-only. | `NT:/Mechanisms/<Mechanism>/<Motor>/<key>` |
| `NT:/Mechanisms` | The mechanism's `Mechanism2d`           | `NT:/Mechanisms/<Mechanism>/mechanism`     |
| `NT:/Tuning`     | Values you can edit                     | `NT:/Tuning/<Mechanism>/<Motor>/<key>`     |
| `NT:/Tuning`     | The `Live Tuning` command               | `NT:/Tuning/<Subsystem>/Live Tuning`       |

`<Mechanism>` and `<Motor>` are the telemetry names given to [`withTelemetry(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-subsystem-mechanism-and-telemetry) on the mechanism config and on the [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config). `<Subsystem>` is the subsystem's [`getName()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#telemetry) in Commands v2 (its class name by default), or the Commands v3 `Mechanism`'s name. For the `ArmSubsystem` in the [Arm tutorial](../tutorials/arm/), that is `NT:/Mechanisms/Arm/ArmMotor/...`, `NT:/Tuning/Arm/ArmMotor/...` and `NT:/Tuning/ArmSubsystem/Live Tuning`. See [Live tuning](../how-to-tuning/live-tuning/) for how to use the tunable side.

## The Mechanism2d window

Every mechanism draws itself in a `Mechanism2d`, at `NT:/Mechanisms/<Mechanism>/mechanism`. It is the window you open in the Sim GUI or AdvantageScope in the tutorials' "Simulate it" step. In simulation the mechanism publishes it again on every [`simIterate()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller#simulation), so the drawing moves with the mechanism. It is published on the real robot too, but everything it shows is also in the numeric values, so you don't need it there.

<figure><img src="../.gitbook/assets/telemetry-mechanism2d.png" alt="The Sim GUI window /Mechanisms/Arm/mechanism for the Arm tutorial&#x27;s arm, at its starting angle of minus 5 degrees. The arm is an orange line from the center of the window to its right edge, with a thinner white setpoint line on top of it. An enlarged view of the pivot shows four short lines: green and pink above the arm for the upper hard and soft limits, and yellow and red below it for the lower soft and hard limits."><figcaption><p>The Arm tutorial's arm in the Sim GUI, with the pivot enlarged on the right.</p></figcaption></figure>

Besides the mechanism itself, it draws a white line for the setpoint and short lines at its limits:

| Color  | Shows                |
| ------ | -------------------- |
| White  | The setpoint         |
| Green  | The upper hard limit |
| Red    | The lower hard limit |
| Pink   | The upper soft limit |
| Yellow | The lower soft limit |

Use them to see at a glance whether the mechanism is heading where you asked, and how close it is to its limits.

{% embed url="https://docs.wpilib.org/en/stable/docs/software/dashboards/glass/mech2d-widget.html" %}

## Choosing what a motor publishes

There are two ways to choose: pick a verbosity level, or pick the fields yourself.

### Verbosity levels

[`withTelemetry(name, TelemetryVerbosity)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-subsystem-mechanism-and-telemetry) is the quick way. Each level includes the one before it.

<figure><img src="../.gitbook/assets/telemetry-verbosity.png" alt="Three nested boxes. The outer box is HIGH, which contains MID, which contains LOW. LOW publishes positions and velocities. MID is everything in LOW plus the output voltage and the stator and supply currents. HIGH is everything in MID plus everything tunable: gains, limits and ramp rates, the motor temperature, status booleans and the Live Tuning command"><figcaption><p>HIGH includes MID, and MID includes LOW.</p></figcaption></figure>

| Level  | Adds                                                                                                                                                                                                        | Good for                                              |
| ------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------- |
| `LOW`  | Positions, velocities and accelerations (`mechanism/*`, `measurement/*`, `rotor/*`, and `externalencoder/*` when there is an external encoder), the setpoints (`closedloop/setpoint/*`) and the active slot | Competition, where you only need to see what happened |
| `MID`  | `motor/outputVoltage`, `current/stator`, `current/supply`                                                                                                                                                   | Checking power draw                                   |
| `HIGH` | Every tunable value, `motor/temperature`, `closedloop/period`, the status booleans, and the `Live Tuning` command                                                                                           | Tuning and development                                |

### Choosing fields yourself

Build a [`SmartMotorControllerTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config) and enable only what you want:

A fragment from an arm subsystem:

```java
SmartMotorControllerTelemetryConfig motorTelemetryConfig = new SmartMotorControllerTelemetryConfig()
          .withMechanismPosition()
          .withRotorPosition()
          .withMechanismLowerLimit()
          .withMechanismUpperLimit();

SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
      .withClosedLoopController(4, 0, 0)
      .withTrapezoidalProfile(DegreesPerSecond.of(180), DegreesPerSecondPerSecond.of(90))
      .withSoftLimits(Degrees.of(-30), Degrees.of(100))
      .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
      .withZeroPower(MotorMode.BRAKE)
      .withTelemetry("ArmMotor", motorTelemetryConfig);
```

[`withCustom(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-custom-escape-hatch) covers everything else. Use it for a field with no `with*()` method of its own, or to switch several fields in one call. It takes a `BooleanTelemetryField` or `DoubleTelemetryField`, or an array of either, and a boolean:

```java
SmartMotorControllerTelemetryConfig motorTelemetryConfig = new SmartMotorControllerTelemetryConfig()
          .withTelemetryVerbosity(TelemetryVerbosity.LOW)
          .withCustom(SmartMotorControllerTelemetry.DoubleTelemetryField.SupplyCurrent, true)
          .withCustom(new SmartMotorControllerTelemetry.BooleanTelemetryField[]{
              SmartMotorControllerTelemetry.BooleanTelemetryField.MotorInversion,
              SmartMotorControllerTelemetry.BooleanTelemetryField.EncoderInversion
          }, false);
```

In C++ the methods are `WithCustom(field, enabled)` and `WithCustom(std::vector, enabled)`. The Java classes are in `yams.core.telemetry`, and `TelemetryVerbosity` is in `yams.core.telemetry.enums`.

The [`SmartMotorControllerTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config) lists every method.

## Recording a match to a DataLog

NetworkTables only shows what is happening now. To look back at a match afterwards, also send the same values to a DataLog file on the SystemCore.

<figure><img src="../.gitbook/assets/telemetry-flow.png" alt="Your mechanism feeds MechanismTelemetry, which publishes the same values to NetworkTables, live and on by default and read by dashboards, and to a DataLog file, enabled with withDataLogName and opened in AdvantageScope after the match"><figcaption><p>One set of values, two places to send them.</p></figcaption></figure>

| Destination         | On by default? | Turn it on or off with                | Use it for                   |
| ------------------- | -------------- | ------------------------------------- | ---------------------------- |
| NetworkTables (NT4) | Yes            | [`withoutNetworkTables()`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels) turns it off | Watching and tuning live     |
| DataLog file        | No             | [`withDataLogName(name)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config#builder-methods-output-channels) turns it on   | Reviewing a match afterwards |

Both are set on [`SmartMotorControllerTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config). `MechanismTelemetry` does the work: every mechanism, and every [`SwerveModule`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module), owns one, and it sends the same values to both destinations.

To record the arm from the [Arm tutorial](../tutorials/arm/), give its motor a telemetry config with a DataLog name, in place of the `TelemetryVerbosity` it was given:

{% tabs %}
{% tab title="Java" %}
```java
// What the arm motor publishes: the MID fields, live and to a DataLog.
SmartMotorControllerTelemetryConfig armMotorTelemetry = new SmartMotorControllerTelemetryConfig()
    .withTelemetryVerbosity(TelemetryVerbosity.MID)
    .withDataLogName("Arm/ArmMotor");

SmartMotorControllerConfig smcConfig = new SmartMotorControllerConfig(this)
    // ... the rest of the config from the tutorial
    .withTelemetry("ArmMotor", armMotorTelemetry);
```

[`SmartMotorControllerTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-telemetry-config) is in `yams.core.telemetry`.
{% endtab %}

{% tab title="C++" %}
```cpp
// What the arm motor publishes: the MID fields, live and to a DataLog.
yams::telemetry::SmartMotorControllerTelemetryConfig armMotorTelemetry;
armMotorTelemetry
    .WithTelemetryVerbosity(Cfg::TelemetryVerbosity::MID)
    .WithDataLogName("Arm/ArmMotor");

m_smcConfig
    // ... the rest of the config from the tutorial
    .WithTelemetry("ArmMotor", armMotorTelemetry);
```
{% endtab %}
{% endtabs %}

Every field the config turns on is then also written to the DataLog under `Arm/ArmMotor`. Only the values you read are logged; the values you can type under `NT:/Tuning` are not. To log during matches without filling NetworkTables, add `.withoutNetworkTables()` to the telemetry config. Live tuning then has nothing to edit, so leave it off while you tune.

{% hint style="success" %}
Set a DataLog name for competition matches. It is one line, and it means you can see what actually happened on the field.
{% endhint %}

{% hint style="info" %}
A DataLog uses storage on the SystemCore, and logging everything fills it quickly. Log only what you need. See the [WPILib DataLog docs](https://docs.wpilib.org/en/stable/docs/software/telemetry/datalog.html#custom-data-logging-using-datalog).
{% endhint %}

* [DataLog Best Practices](datalog-best-practices.md): choosing what to log, and how it works for [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive).
* [How do I view my DataLog in AdvantageScope?](../how-to-simulation-and-logging/how-do-i-view-my-datalog-in-advantagescope.md): a step by step walkthrough.

## Swerve drive telemetry

A swerve drive publishes its pose, chassis velocities and module states as NT4 structs, and has its own telemetry configs for the drive and its modules. [Telemetry and tuning](swerve-drive/telemetry-and-tuning.md), under Swerve Drive, covers what it publishes at each verbosity, how to set it up, and how it differs from a motor's telemetry.

## Mecanum drive telemetry

A mecanum drive publishes the same kind of structs as a swerve drive: its pose, chassis velocities and wheel velocities, with `MecanumDriveTelemetryConfig` in place of [`SwerveDriveTelemetryConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-telemetry-config). Each wheel motor publishes its own telemetry under the drive's `motors` table.

The drive publishes under `NT:/Mechanisms/<name>`:

| Key                                                   | Verbosity | What it is                                                            |
| ----------------------------------------------------- | --------- | --------------------------------------------------------------------- |
| `pose`, `rotation`, `gyro`                            | `LOW`     | The pose estimate, its rotation and the gyro's heading. `gyro` is left out on a robot with no gyro, whose three odometry pods measure the heading. |
| `chassis/desired`, `chassis/current`                  | `LOW`     | The robot relative speed asked for and the measured one.              |
| `wheels/desired`, `wheels/current`                    | `LOW`     | Every wheel's velocity asked for and measured, as a `MecanumDriveWheelVelocities`. |
| `maxWheelVelocity`                                    | `LOW`     | The maximum wheel speed, if set.                                      |
| `chassis/field`, `wheels/positions`                   | `MID`     | The field relative speed and the distance each wheel has driven.      |
| `field`                                               | any       | A `Field2d` with the robot.                            |
| `motors/<motor>/...`                                  | the motor's own | Each wheel motor's telemetry, by the name given to its [`withTelemetry(...)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-subsystem-mechanism-and-telemetry). |

At `HIGH` verbosity the drive also publishes the live tuning keys: see [Tune a mecanum drive](../how-to-tuning/live-tuning/mecanum-drive.md). For a robot driven open loop, `wheels/desired` is the duty cycles times the maximum wheel speed, or 0 without one.

To choose each field yourself, pass a `MecanumDriveTelemetryConfig` to [`withTelemetry(name, config)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#telemetry). It has `withPose()`, `withRotation()`, `withGyro()`, `withCurrentWheelVelocities()`, `withDesiredWheelVelocities()`, `withWheelPositions()`, the chassis speed fields and `withDataLogName(...)`, and works the same way as the [swerve drive telemetry config](swerve-drive/telemetry-and-tuning.md#using-swervedrivetelemetryconfig-directly).

## Units

Values you read under `NT:/Mechanisms` are in rotations and rotations per second, or meters and meters per second for a mechanism with a circumference. Values you type under `NT:/Tuning` are in degrees and RPM, or meters. AdvantageScope can show any value in other units: right-click it in a graph legend and choose **Convert Units...**.

[Live tuning keys and units](../reference/keys-and-units.md#units-of-each-key) lists the unit of every key.

## Next

* Watch your mechanism while you tune it: [Step 5: Tune it](../tutorials/arm/tune.md)
* Review a match afterwards: [How do I view my DataLog in AdvantageScope?](../how-to-simulation-and-logging/how-do-i-view-my-datalog-in-advantagescope.md)
