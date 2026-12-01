---
description: >-
  Every command, setpoint function and position check on an Arm, Pivot, Elevator
  and FlyWheel, side by side.
icon: gamepad
---

# Controlling a mechanism

An [`Arm`](../../api-reference/java-reference/mechanisms/arm.md), a [`Pivot`](../../api-reference/java-reference/mechanisms/pivot.md), an [`Elevator`](../../api-reference/java-reference/mechanisms/elevator.md) and a [`FlyWheel`](../../api-reference/java-reference/mechanisms/flywheel.md) are controlled the same way. This page lists what each one gives you, in one table per job, so the mechanism pages do not have to repeat it. If you have not built a mechanism yet, start with the [Arm tutorial](../tutorials/arm/).

Each column uses the mechanism's own unit:

| Mechanism  | A target is a                         | For example                                 |
| ---------- | ------------------------------------- | ------------------------------------------- |
| [`Arm`](../../api-reference/java-reference/mechanisms/arm.md)      | `Angle`                               | `Degrees.of(45)`                            |
| [`Pivot`](../../api-reference/java-reference/mechanisms/pivot.md)    | `Angle`                               | `Degrees.of(90)`                            |
| [`Elevator`](../../api-reference/java-reference/mechanisms/elevator.md) | `Distance`                            | `Meters.of(1.2)`                            |
| [`FlyWheel`](../../api-reference/java-reference/mechanisms/flywheel.md) | `AngularVelocity` or `LinearVelocity` | `RPM.of(3000)`, or `MetersPerSecond.of(16)` |

## How a command reaches the motor

<figure><img src="../.gitbook/assets/mech-flow.png" alt="A flow diagram. A command such as arm.run or arm.runTo gives a setpoint to the mechanism, which gives it to the SmartMotorController. The controller runs the profile, PID, feedforward and limits and sends volts to the motor, and reads back the encoder position and velocity. updateTelemetry is called every loop to publish values and draw the mechanism. simIterate is called every loop in simulation to step the physics."><figcaption><p>The same chain runs every mechanism.</p></figcaption></figure>

A YAMS mechanism is a thin layer over one [`SmartMotorController`](editor/). The mechanism knows what it is (its length, its hard stops, how to simulate it) and turns your commands into setpoints. The [`SmartMotorController`](../../api-reference/java-reference/motor-controllers/smart-motor-controller.md) does the closed loop control: the motion profile, PID and feedforward. That loop runs either on the motor controller itself or on the SystemCore, depending on the motor controller and the options you chose: [Where the loop runs](editor/config/closed-loop-control.md#where-the-loop-runs) lists which.

You do not have to manage that loop. Every closed loop command and setpoint function starts the loop when it begins, and every open loop one (a duty cycle or a voltage) stops it. So you can switch between [`set(0)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) and [`runTo(...)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) freely.

Keep one mechanism per subsystem (or Commands v3 `Mechanism`), so live tuning and command requirements stay simple.

## Commands

Every command below has the same name in Commands v2 and Commands v3, and requires the mechanism's subsystem, so two commands never fight over the motor.

| Job                                    | [`Arm`](../../api-reference/java-reference/mechanisms/arm.md), [`Pivot`](../../api-reference/java-reference/mechanisms/pivot.md)                                         | [`Elevator`](../../api-reference/java-reference/mechanisms/elevator.md)                                                 | [`FlyWheel`](../../api-reference/java-reference/mechanisms/flywheel.md)                                                                         | Ends                                                                                       |
| -------------------------------------- | ------------------------------------------------------ | ---------------------------------------------------------- | ---------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------ |
| Go to a target and hold it             | [`setAngle(Angle)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories), [`run(Angle)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories)                        | [`setHeight(Distance)`](../../api-reference/java-reference/mechanisms/elevator.md#command-factories), [`run(Distance)`](../../api-reference/java-reference/mechanisms/elevator.md#command-factories)                     | [`run(AngularVelocity)`](../../api-reference/java-reference/mechanisms/flywheel.md#run-supplier-less-than-t-greater-than-velocity), [`run(LinearVelocity)`](../../api-reference/java-reference/mechanisms/elevator.md#command-factories)\*                                    | Never, until interrupted.                                                                  |
| Go to a target, then end               | [`runTo(Angle, Angle tolerance)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories)                        | [`runTo(Distance, Distance tolerance)`](../../api-reference/java-reference/mechanisms/elevator.md#command-factories)                      | [`runTo(AngularVelocity, AngularVelocity tolerance)`](../../api-reference/java-reference/mechanisms/flywheel.md#runto-angularvelocity-velocity-angularvelocity-tolerance), or the `LinearVelocity` one\* | When the mechanism has been within the tolerance for 0.1 s.                                |
| Follow a target that changes, forever  | [`setAngle(Supplier<Angle>)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories), [`run(Supplier<Angle>)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories)    | [`setHeight(Supplier<Distance>)`](../../api-reference/java-reference/mechanisms/elevator.md#command-factories), [`run(Supplier<Distance>)`](../../api-reference/java-reference/mechanisms/elevator.md#command-factories) | [`run(Supplier<...>)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) of either kind of velocity\*                                  | Never, until interrupted.                                                                  |
| Follow a target that changes, then end | [`runTo(Supplier<Angle>, Angle tolerance)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories)              | [`runTo(Supplier<Distance>, Distance tolerance)`](../../api-reference/java-reference/mechanisms/elevator.md#command-factories)            | [`runTo(Supplier<AngularVelocity>, ...)`](../../api-reference/java-reference/mechanisms/flywheel.md#runto-angularvelocity-velocity-angularvelocity-tolerance), or the `LinearVelocity` one\*             | When the mechanism has been within the tolerance of the supplier's latest value for 0.1 s. |
| Output a duty cycle, from -1 to 1      | [`set(double)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories), [`set(Supplier<Double>)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories)                 | the same                                                   | the same                                                                           | Never, until interrupted.                                                                  |
| Output a voltage                       | [`setVoltage(Voltage)`](../../api-reference/java-reference/motor-controllers/smart-motor-controller.md#control), [`setVoltage(Supplier<Voltage>)`](../../api-reference/java-reference/motor-controllers/smart-motor-controller.md#control) | the same                                                   | the same                                                                           | Never, until interrupted.                                                                  |

\* A `LinearVelocity` is the speed of the wheel's surface, and needs [`withDiameter`](mechanism-configs/flywheel-config.md#withdiameter) on the [`FlyWheelConfig`](../../api-reference/java-reference/config/flywheel-config.md). A flywheel has no [`setAngle`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) or [`setHeight`](../../api-reference/java-reference/mechanisms/elevator.md#command-factories): [`run`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) is its command that holds.

[`setAngle`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) and [`run`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) are the same command with two names, and so are [`setHeight`](../../api-reference/java-reference/mechanisms/elevator.md#command-factories) and [`run`](../../api-reference/java-reference/mechanisms/arm.md#command-factories). Both supplier versions read the supplier every loop: [`run(Supplier)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) follows it until something interrupts it, and [`runTo(Supplier, tolerance)`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) follows it until the mechanism catches up with the latest value.

[`set`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) and [`setVoltage`](../../api-reference/java-reference/motor-controllers/smart-motor-controller.md#control) stop the closed loop when they start and start it again when they end. If the mechanism had a closed loop setpoint before, it goes back to driving toward that setpoint.

When a command ends, the motor keeps its last request. [When mechanism commands end](../understanding/run-vs-runto.md) explains what that means for [`runTo`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) and your default command.

## Setpoint functions

The commands are built on plain functions that set the target and return at once. Use them when something other than a ready-made command decides the target: your own command, an AdvantageKit IO class or a state machine. [How do I write my own mechanism command?](../how-to-mechanisms/how-do-i-write-my-own-mechanism-command.md) shows each.

| Function                                         | [`Arm`](../../api-reference/java-reference/mechanisms/arm.md), [`Pivot`](../../api-reference/java-reference/mechanisms/pivot.md)                                                                                                                               | [`Elevator`](../../api-reference/java-reference/mechanisms/elevator.md)                                                                 | [`FlyWheel`](../../api-reference/java-reference/mechanisms/flywheel.md)                                                                                                          |
| ------------------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `setMechanismPositionSetpoint(Angle)`            | Go to this angle.                                                                                                                            | Turn the drum to this angle. Rarely what you want: use the `Distance` one. | Not for a flywheel.                                                                                                 |
| `setMeasurementPositionSetpoint(Distance)`       | Only with a [circumference](editor/config/gearing-and-units.md#withmechanismcircumference) set, which an arm or pivot usually does not have. | Go to this height.                                                         | Not for a flywheel.                                                                                                 |
| `setMechanismVelocitySetpoint(AngularVelocity)`  | Turn at this speed. Rarely wanted on a positional mechanism.                                                                                 | The same.                                                                  | Spin at this speed.                                                                                                 |
| `setMeasurementVelocitySetpoint(LinearVelocity)` | Only with a circumference set.                                                                                                               | Move at this speed.                                                        | Spin so the surface moves at this speed. Needs [`withDiameter`](mechanism-configs/flywheel-config.md#withdiameter). |
| `setVoltageSetpoint(Voltage)`                    | Output this voltage.                                                                                                                         | The same.                                                                  | The same.                                                                                                           |
| `setDutyCycleSetpoint(double)`                   | Output this duty cycle, from -1 to 1.                                                                                                        | The same.                                                                  | The same.                                                                                                           |
| Read the current target                          | [`getMechanismSetpoint()`](../../api-reference/java-reference/mechanisms/arm.md#state-queries), an `Optional<Angle>`                                                                                               | [`getMeasurementSetpoint()`](../../api-reference/java-reference/mechanisms/elevator.md#state-queries), an `Optional<Distance>`                        | [`getMechanismSetpointVelocity()`](../../api-reference/java-reference/mechanisms/flywheel.md#state-queries), an `Optional<AngularVelocity>`                                                    |

A position or velocity setpoint function starts the closed loop if it was stopped. A voltage or duty cycle one stops it. A `Distance` or `LinearVelocity` function called without a circumference throws a `SmartMotorControllerConfigurationException` (a `FlyWheelConfigurationException` on a flywheel with no diameter).

{% hint style="warning" %}
The setpoint functions do not require the subsystem, so nothing stops two callers fighting over the target. Prefer the commands unless you need these.
{% endhint %}

## Asking where it is

<figure><img src="../.gitbook/assets/mech-triggers.png" alt="A number line from minus 30 to 120 degrees with a mechanism at 72 degrees. near 80 within 10 is true. between 0 and 60 is false. gte 45 is true. lte 45 is false. max and min, at the ends of the travel, are false. Each is a Trigger, and the is functions such as isNear give the same answers as booleans."><figcaption><p>The same questions as Triggers or as booleans.</p></figcaption></figure>

Each question comes as a `Trigger`, to bind a command to, and as a `boolean`, for an `if` statement.

| As a `Trigger`             | As a `boolean`                 | True when                                                                      | On                         |
| -------------------------- | ------------------------------ | ------------------------------------------------------------------------------ | -------------------------- |
| [`near(target, within)`](../../api-reference/java-reference/mechanisms/arm.md#triggers)     | [`isNear(target, within)`](../../api-reference/java-reference/mechanisms/arm.md#state-queries)       | The mechanism is within `within` of `target`.                                  | All four                   |
| [`between(start, end)`](../../api-reference/java-reference/mechanisms/arm.md#triggers)      | [`isBetween(start, end)`](../../api-reference/java-reference/mechanisms/arm.md#state-queries)        | The mechanism is between the two.                                              | All four                   |
| [`gte(value)`](../../api-reference/java-reference/mechanisms/arm.md#triggers), [`lte(value)`](../../api-reference/java-reference/mechanisms/arm.md#triggers) | [`isGte(value)`](../../api-reference/java-reference/mechanisms/arm.md#state-queries), [`isLte(value)`](../../api-reference/java-reference/mechanisms/arm.md#state-queries) | The mechanism is at or above, or at or below, the value.                       | All four                   |
| [`max()`](../../api-reference/java-reference/mechanisms/arm.md#triggers), [`min()`](../../api-reference/java-reference/mechanisms/arm.md#triggers)           | [`isAtMax()`](../../api-reference/java-reference/mechanisms/arm.md#state-queries), [`isAtMin()`](../../api-reference/java-reference/mechanisms/arm.md#state-queries)       | The mechanism is at its soft limit, or its hard limit if no soft limit is set. | [`Arm`](../../api-reference/java-reference/mechanisms/arm.md), [`Pivot`](../../api-reference/java-reference/mechanisms/pivot.md), [`Elevator`](../../api-reference/java-reference/mechanisms/elevator.md) |

A flywheel has no [`max()`](../../api-reference/java-reference/mechanisms/arm.md#triggers) or [`min()`](../../api-reference/java-reference/mechanisms/arm.md#triggers), because it has no end to its travel. Its questions take an `AngularVelocity`.

To read the value itself:

| Mechanism      | Current value                                                 |
| -------------- | ------------------------------------------------------------- |
| [`Arm`](../../api-reference/java-reference/mechanisms/arm.md), [`Pivot`](../../api-reference/java-reference/mechanisms/pivot.md) | [`getAngle()`](../../api-reference/java-reference/mechanisms/arm.md#state-queries)                                                  |
| [`Elevator`](../../api-reference/java-reference/mechanisms/elevator.md)     | [`getHeight()`](../../api-reference/java-reference/mechanisms/elevator.md#state-queries), and [`getVelocity()`](../../api-reference/java-reference/mechanisms/elevator.md#state-queries) for its speed              |
| [`FlyWheel`](../../api-reference/java-reference/mechanisms/flywheel.md)     | [`getSpeed()`](../../api-reference/java-reference/mechanisms/flywheel.md#state-queries), and [`getLinearVelocity()`](../../api-reference/java-reference/mechanisms/flywheel.md#state-queries) for the surface speed |

```java
// Fragment: arm and intake are fields of your RobotContainer (Commands v2)
arm.near(Degrees.of(80), Degrees.of(2)).onTrue(intake.eject());
if (arm.isNear(Degrees.of(0), Degrees.of(2))) { /* stowed */ }
```

## Next

[When mechanism commands end](../understanding/run-vs-runto.md) explains how to choose between [`run`](../../api-reference/java-reference/mechanisms/arm.md#command-factories), [`runTo`](../../api-reference/java-reference/mechanisms/arm.md#command-factories) and [`set`](../../api-reference/java-reference/mechanisms/arm.md#command-factories), and how they work with a default command.
