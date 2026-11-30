---
icon: fan
---

# Flywheels/Intakes

A shooter is a [`FlyWheel`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel) in YAMS, and so is anything else that spins: rollers, intakes, feeders and indexers.

## How a flywheel works

<figure><img src="../../.gitbook/assets/mech-flywheel-how.png" alt="A graph of flywheel speed against time. It spins up to the speed you asked for, sits inside a tolerance band where it is ready to shoot, drops when a game piece goes through, and recovers back into the band."><figcaption><p>A flywheel holds a speed.</p></figcaption></figure>

Where an arm or an elevator goes to a position, a flywheel goes to a speed. Most of the voltage comes from the `kV` term of [`SimpleMotorFeedforward`](../../reference/editor/config/feedforward.md#withfeedforward), which is the voltage that speed needs, and a small `kP` corrects what is left and brings the wheel back after a game piece slows it.

A roller that only ever needs a voltage is still a [`FlyWheel`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel): put its motor in [`ControlMode.OPEN_LOOP`](../../reference/editor/config/motor-basics.md#withcontrolmode) and drive it with [`set`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#set-double-dutycycle) or [`setVoltage`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#setvoltage-voltage-volts), as in [Intakes, rollers and feeders](intakes-rollers-feeders.md).

## Creating a flywheel

This is the shape of a shooter class, not a complete file: the imports and the motor controller object (`spark`, a `SparkMax`) are left out. [Step 2 of the Shooter/FlyWheels tutorial](../../tutorials/shooter-flywheels/mechanism.md) builds the complete file. The code is the same for Commands v2 and Commands v3 except for the package you import from and the class that owns the mechanism.

{% tabs %}
{% tab title="Commands v2" %}
```java
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.FlyWheel;

public class ShooterSubsystem extends SubsystemBase
{
  private final SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
      .withControlMode(ControlMode.CLOSED_LOOP)
      .withGearing(new MechanismGearing(1))
      .withClosedLoopController(0.1, 0, 0)
      .withFeedforward(new SimpleMotorFeedforward(0.1, 0.12, 0.01))
      .withMomentOfInertia(Inches.of(4), Pounds.of(1))
      .withStatorCurrentLimit(Amps.of(40))
      .withZeroPower(MotorMode.COAST)
      .withTelemetry("ShooterMotor", TelemetryVerbosity.HIGH);
  private final SmartMotorController motor = new SparkWrapper(spark, DCMotor.getNEO(1), motorConfig);
  private final FlyWheelConfig config = new FlyWheelConfig()
      .withDiameter(Inches.of(4))
      .withTelemetry("Shooter", TelemetryVerbosity.HIGH);
  private final FlyWheel flywheel = new FlyWheel(config, motor); // the YAMS FlyWheel inside the shooter

  @Override
  public void periodic()
  {
    flywheel.updateTelemetry(); // every loop
  }

  @Override
  public void simulationPeriodic()
  {
    flywheel.simIterate(); // every loop, in simulation
  }
}
```

`this` is the `Subsystem`. The scheduler calls `periodic()` and `simulationPeriodic()` for you.
{% endtab %}

{% tab title="Commands v3" %}
```java
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mechanisms.FlyWheel;

public class ShooterMechanism implements Mechanism
{
  private final SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
      .withControlMode(ControlMode.CLOSED_LOOP)
      .withGearing(new MechanismGearing(1))
      .withClosedLoopController(0.1, 0, 0)
      .withFeedforward(new SimpleMotorFeedforward(0.1, 0.12, 0.01))
      .withMomentOfInertia(Inches.of(4), Pounds.of(1))
      .withStatorCurrentLimit(Amps.of(40))
      .withZeroPower(MotorMode.COAST)
      .withTelemetry("ShooterMotor", TelemetryVerbosity.HIGH);
  private final SmartMotorController motor = new SparkWrapper(spark, DCMotor.getNEO(1), motorConfig);
  private final FlyWheelConfig config = new FlyWheelConfig()
      .withDiameter(Inches.of(4))
      .withTelemetry("Shooter", TelemetryVerbosity.HIGH);
  private final FlyWheel flywheel = new FlyWheel(config, motor); // the YAMS FlyWheel inside the shooter

  public void periodic()
  {
    flywheel.updateTelemetry(); // every loop
  }

  public void simulationPeriodic()
  {
    flywheel.simIterate(); // every loop, in simulation
  }
}
```

`this` is the Commands v3 `Mechanism`. A `Mechanism` has no periodic hook, so call `periodic()` yourself from `Robot.robotPeriodic()`, and run `simulationPeriodic()` in its own `Notifier`, started from `Robot.simulationInit()`. [Where the tutorials put things](../../tutorials/project-setup/#where-the-tutorials-put-things) shows both.
{% endtab %}
{% endtabs %}

The options in `motorConfig` are explained in [SmartMotorControllerConfig](../../reference/editor/config/), and the options in `config` in [FlyWheelConfig](../../reference/mechanism-configs/flywheel-config.md).

In the rest of your code, `shooter` is the `ShooterSubsystem` (or `ShooterMechanism`), and `flywheel` is the YAMS [`FlyWheel`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel) inside it.

{% hint style="info" %}
The gains (`kP` of 0.1, `kS` of 0.1, `kV` of 0.12) are placeholders. In simulation the wheel should spin up close to the speed you ask for, perhaps settling a little under or over it. On your robot they will be wrong: the [Shooter/FlyWheels tutorial](../../tutorials/shooter-flywheels/tune.md) finds the real ones.
{% endhint %}

## Controlling a flywheel

A flywheel takes speed targets: [`flywheel.run(RPM.of(3000))`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#run-supplier-less-than-t-greater-than-velocity) spins at 3000 RPM until interrupted, [`flywheel.runTo(RPM.of(3000), RPM.of(100))`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#runto-angularvelocity-velocity-angularvelocity-tolerance) ends once it is at speed, and [`flywheel.getSpeed()`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#state-queries) reads how fast it is going. [Controlling a mechanism](../../reference/controlling-a-mechanism.md) lists every command, setpoint function and check, and [When mechanism commands end](../run-vs-runto.md) explains how they work with a default command.

A shooter subsystem usually wraps them in a few command factories:

{% tabs %}
{% tab title="Commands v2" %}
```java
// In ShooterSubsystem
public Command spin(AngularVelocity speed)
{
  return flywheel.run(speed); // holds the speed, never ends
}

public Command spinUp(AngularVelocity speed)
{
  return flywheel.runTo(speed, RPM.of(100)); // ends once it is at speed
}

public Command stop()
{
  return flywheel.set(0); // closed loop off, output 0: the wheel coasts down
}

public Trigger atSpeed(AngularVelocity speed)
{
  return flywheel.near(speed, RPM.of(100));
}

// In RobotContainer
shooter.setDefaultCommand(shooter.stop());
```
{% endtab %}

{% tab title="Commands v3" %}
```java
// In ShooterMechanism
public Command spin(AngularVelocity speed)
{
  return flywheel.run(speed); // holds the speed, never ends
}

public Command spinUp(AngularVelocity speed)
{
  return flywheel.runTo(speed, RPM.of(100)); // ends once it is at speed
}

public Command stop()
{
  return run(coroutine -> coroutine.await(flywheel.set(0))) // closed loop off, output 0
      .withPriority(Command.LOWEST_PRIORITY)                // so any other command can take over
      .named("Shooter Stop");
}

public Trigger atSpeed(AngularVelocity speed)
{
  return flywheel.near(speed, RPM.of(100));
}

// In Robot
shooter.setDefaultCommand(shooter.stop());
```
{% endtab %}
{% endtabs %}

Make [`set(0)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#set-double-dutycycle) the default command, not [`run(RPM.of(0))`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#run-supplier-less-than-t-greater-than-velocity). A speed of zero is a closed loop target, so the motor would brake the wheel to a stop against its momentum, drawing current to do it. [`set(0)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel#set-double-dutycycle) turns the closed loop off and lets the wheel coast down, with `MotorMode.COAST`.

## Shooting

A shot is two flywheels working together: the shooter spins up, and a feeder pushes the game piece in once the shooter is at speed. Gate the feeder on the shooter's `atSpeed` trigger:

```java
// In RobotContainer (Commands v2) or Robot (Commands v3).
// feeder is a roller subsystem with a feed() command, as in the next section.
controller.rightTrigger().whileTrue(shooter.spin(RPM.of(3000)));
controller.rightTrigger().and(shooter.atSpeed(RPM.of(3000))).whileTrue(feeder.feed());
```

While the trigger is held the shooter holds 3000 RPM, and the feeder only runs while the shooter is within 100 RPM of it. On release, both default commands take over. [How do I shoot with a shooter?](../../how-to-mechanisms/how-to-shoot-with-a-shooter.md) walks through it, and [Double FlyWheel](../../tutorials/double-flywheel/) covers two wheels spinning at different speeds.

## When a flywheel will not reach its speed

A flywheel that reaches low speeds but not high ones, or that slows down more with every shot, is usually short of power and not badly tuned: see [when tuning does not help](../../tutorials/troubleshooting.md#when-tuning-does-not-help).

## FlyWheelConfig options

Every [`FlyWheelConfig`](https://yams.yassrobotics.com/api-reference/java-reference/config/flywheel-config) option is on the [FlyWheelConfig](../../reference/mechanism-configs/flywheel-config.md) page under this one, with a graphic and an example for each. Options shared by every mechanism are in [Shared options](../../reference/mechanism-configs/shared-options.md).

A [`FlyWheel`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel) needs nothing on its config to be simulated. Its [moment of inertia](../../reference/editor/config/simulation.md#withmomentofinertia) is on the motor config.

## More on the flywheel

| Page | What it covers |
| --- | --- |
| [Shooting on the move](shooting-on-the-move.md) | Leading the target while the robot drives, and what the Swerve Input Stream does. |
| [Intakes, rollers and feeders](intakes-rollers-feeders.md) | Rollers that only need a voltage, as an open loop [`FlyWheel`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/flywheel). |
| [Configure and tune a flywheel](configure-and-tune.md) | The configuration steps in order, and what is different about tuning a flywheel. |

## Code reference

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/ShooterSubsystem.java" %}

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands3/simple_robot-2027/src/main/java/first/robot/mechanisms/ShooterMechanism.java" %}
