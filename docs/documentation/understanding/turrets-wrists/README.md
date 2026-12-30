---
icon: rotate
---

# Turrets/Wrists

Turrets and wrists are both a [`Pivot`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot) in YAMS: a mechanism that turns to an angle. A [`Pivot`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot) is different from an [`Arm`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/arm) because it does not account for gravity.

## How a pivot works

<figure><img src="../../.gitbook/assets/mech-pivot-vs-arm.png" alt="Two panels. An Arm accounts for gravity: it swings up and down, needs kG to hold and uses ArmFeedforward. A Pivot does not account for gravity: it is for a vertical axis or a balanced wrist, has no kG and uses SimpleMotorFeedforward."><figcaption><p>An Arm accounts for gravity. A Pivot does not.</p></figcaption></figure>

A pivot is controlled exactly like an arm, with one difference: a [`Pivot`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot) does not account for gravity. It has no `kG`, its simulation applies no gravity, and it uses [`SimpleMotorFeedforward`](../../reference/editor/config/feedforward.md#withfeedforward) where an arm uses `ArmFeedforward`.

That is the right model for a turret, which turns about a vertical axis, and for a wrist balanced about its shaft. Neither needs voltage just to stay where it is. It also makes a pivot simpler to tune.

If your mechanism needs voltage to hold itself up, it needs gravity accounted for: use an [Arm](../arms/README.md).

## Create a pivot

This is the shape of a turret class, not a complete file: the imports and the motor controller object (`spark`, a `SparkMax`) are left out. The [Arm tutorial](../../tutorials/arm/mechanism.md) builds a complete mechanism file the same way. The code is the same for Commands v2 and Commands v3 except for the package you import from and the class that owns the mechanism.

{% tabs %}
{% tab title="Commands v2" %}
For example:

```java
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.Pivot;

public class TurretSubsystem extends SubsystemBase
{
  private final SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
      .withControlMode(ControlMode.CLOSED_LOOP)
      .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
      .withClosedLoopController(4, 0, 0)
      .withFeedforward(new SimpleMotorFeedforward(0.1, 0.5, 0)) // kS, kV, kA: no kG on a pivot
      .withTrapezoidalProfile(DegreesPerSecond.of(180), DegreesPerSecondPerSecond.of(90))
      .withSoftLimits(Degrees.of(-170), Degrees.of(170))
      .withStartingPosition(Degrees.of(0))
      .withMomentOfInertia(Meters.of(0.25), Pounds.of(4))
      .withStatorCurrentLimit(Amps.of(40))
      .withZeroPower(MotorMode.BRAKE)
      .withTelemetry("TurretMotor", TelemetryVerbosity.HIGH);
  private final SmartMotorController motor = new SparkWrapper(spark, DCMotor.getNeo(1), motorConfig);
  private final PivotConfig config = new PivotConfig()
      .withHardLimits(Degrees.of(-180), Degrees.of(180))
      .withTelemetry("Turret", TelemetryVerbosity.HIGH);
  private final Pivot pivot = new Pivot(config, motor); // the YAMS Pivot inside the turret

  @Override
  public void periodic()
  {
    pivot.updateTelemetry(); // every loop
  }

  @Override
  public void simulationPeriodic()
  {
    pivot.simIterate(); // every loop, in simulation
  }
}
```

`this` is the `Subsystem`. The scheduler calls `periodic()` and `simulationPeriodic()` for you.
{% endtab %}

{% tab title="Commands v3" %}
For example:

```java
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.Pivot;

public class TurretMechanism implements Mechanism
{
  private final SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
      .withControlMode(ControlMode.CLOSED_LOOP)
      .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
      .withClosedLoopController(4, 0, 0)
      .withFeedforward(new SimpleMotorFeedforward(0.1, 0.5, 0)) // kS, kV, kA: no kG on a pivot
      .withTrapezoidalProfile(DegreesPerSecond.of(180), DegreesPerSecondPerSecond.of(90))
      .withSoftLimits(Degrees.of(-170), Degrees.of(170))
      .withStartingPosition(Degrees.of(0))
      .withMomentOfInertia(Meters.of(0.25), Pounds.of(4))
      .withStatorCurrentLimit(Amps.of(40))
      .withZeroPower(MotorMode.BRAKE)
      .withTelemetry("TurretMotor", TelemetryVerbosity.HIGH);
  private final SmartMotorController motor = new SparkWrapper(spark, DCMotor.getNeo(1), motorConfig);
  private final PivotConfig config = new PivotConfig()
      .withHardLimits(Degrees.of(-180), Degrees.of(180))
      .withTelemetry("Turret", TelemetryVerbosity.HIGH);
  private final Pivot pivot = new Pivot(config, motor); // the YAMS Pivot inside the turret

  public void periodic()
  {
    pivot.updateTelemetry(); // every loop
  }

  public void simulationPeriodic()
  {
    pivot.simIterate(); // every loop, in simulation
  }
}
```

`this` is the Commands v3 `Mechanism`. A `Mechanism` has no periodic hook, so call `periodic()` yourself from `Robot.robotPeriodic()`, and run `simulationPeriodic()` in its own `Notifier`, started from `Robot.simulationStart()`. [Where the tutorials put things](../../tutorials/project-setup/#where-the-tutorials-put-things) shows both.
{% endtab %}
{% endtabs %}

The options in `motorConfig` are explained in [SmartMotorControllerConfig](../../reference/editor/config/), and the options in `config` in [PivotConfig](../../reference/mechanism-configs/pivot-config.md).

In the rest of your code, `turret` is the `TurretSubsystem` (or `TurretMechanism`), and `pivot` is the YAMS [`Pivot`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot) inside it.

{% hint style="info" %}
The gains (`kP` of 4, `kS` of 0.1, `kV` of 0.5) and the profile are placeholders. In simulation the turret should turn to its target and stop there, perhaps with some overshoot. On your robot they need tuning: tune them with [How do I configure and tune a pivot?](../../how-to-mechanisms/how-do-i-configure-and-tune-a-pivot.md).
{% endhint %}

## Control a pivot

A pivot takes `Angle` targets: [`pivot.setAngle(Degrees.of(90))`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot#command-factories) goes to 90° and holds it, [`pivot.runTo(Degrees.of(90), Degrees.of(1))`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot#command-factories) ends when it gets there, and [`pivot.getAngle()`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot#state-queries) reads where it is. [Mechanism commands and setpoints](../../reference/controlling-a-mechanism.md) lists every command, setpoint function and check, and [When mechanism commands end](../run-vs-runto.md) explains how they work with a default command.

To track a moving target, give [`setAngle`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot#command-factories) (or [`run`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot#command-factories)) a `Supplier<Angle>`. It follows the supplier every loop, and never ends. [`runTo`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot#command-factories) with a supplier also follows it, but ends as soon as the turret catches up, so it's not for tracking.

## Moment of inertia

How heavy the pivot is to turn is set on the motor config with [`withMomentOfInertia`](../../reference/editor/config/simulation.md#withmomentofinertia). It only matters in simulation, where it also decides the current the pivot draws from the [battery simulation](../battery-simulation.md).

## PivotConfig options

Every [`PivotConfig`](https://yams.yassrobotics.com/api-reference/java-reference/config/pivot-config) option is on the [PivotConfig](../../reference/mechanism-configs/pivot-config.md) page under this one, with a graphic and an example for each. Options shared by every mechanism are in [Shared options](../../reference/mechanism-configs/shared-options.md).

A [`Pivot`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/pivot) needs its hard limits and a starting position before it can be created in simulation: see [what simulation needs](../../reference/mechanism-configs/#what-simulation-needs).

## More on the pivot

* **[Turrets and wrists compared](turret-or-wrist.md):** How a turret and a wrist differ in their angle, limits and moves.
* **[How do I configure and tune a pivot?](../../how-to-mechanisms/how-do-i-configure-and-tune-a-pivot.md):** The configuration steps in order, and what is different about tuning a pivot.

## Code reference

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/TurretSubsystem.java" %}

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands3/simple_robot-2027/src/main/java/first/robot/mechanisms/TurretMechanism.java" %}
