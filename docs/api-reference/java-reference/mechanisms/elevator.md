# Elevator

**Package:** `yams.commands2.mechanisms` (Commands v2) or `yams.commands3.mechanisms` (Commands v3)\
**Extends:** [`yams.core.mechanisms.positional.Elevator`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html) (which extends [`SmartPositionalMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/SmartPositionalMechanism.html))\
**Implements:** [`CommandMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html)\
**Javadoc:** [`Elevator`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html) (Commands v2), [`Elevator`](https://javadocs.yassrobotics.com/yams/yams/commands3/mechanisms/Elevator.html) (Commands v3)

Controls a linear elevator mechanism. Position is expressed as carriage height above the zero reference point.

Robot code imports [`Elevator`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html) from `yams.commands2.mechanisms` (or `yams.commands3.mechanisms`). The base class [`yams.core.mechanisms.positional.Elevator`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html) holds the state, simulation and telemetry. Its constructor is protected, so it is not constructed directly.

```java
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.Elevator;
import yams.core.mechanisms.config.ElevatorConfig;
```

## Constructor

```java
Elevator(ElevatorConfig config, SmartMotorController smc)
```

| Name     | Type                   | Description                                       |
| -------- | ---------------------- | ------------------------------------------------- |
| `config` | [`ElevatorConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html)       | Elevator geometry, limits, and control parameters |
| `smc`    | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | Configured motor controller driving the elevator  |

The commands require the `Subsystem` (Commands v2) or `Mechanism` (Commands v3) passed to the [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html) constructor, so build the motor controller with [`yams.commands2.config.SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html) or [`yams.commands3.config.SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SmartMotorControllerConfig.html) to match the [`Elevator`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html) you import. The [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html) must set [`withMechanismCircumference(Distance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMechanismCircumference%28org.wpilib.units.measure.Distance%29) so heights can be converted to motor rotations.

In simulation the constructor throws [`ElevatorConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ElevatorConfigurationException.html) if `ElevatorConfig.withCarriageWeight` or `ElevatorConfig.withHardLimits` is missing, and [`SmartMotorControllerConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SmartMotorControllerConfigurationException.html) if `SmartMotorControllerConfig.withStartingPosition` is not set or is outside the hard limits. See [ElevatorConfig](../config/elevator-config.md) and [SmartMotorControllerConfig](../motor-controllers/smart-motor-controller-config.md).

## State queries

These come from [`yams.core.mechanisms.positional.Elevator`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html) and work outside of commands.

| Method                                     | Returns                | Description                                                                      |
| ------------------------------------------ | ---------------------- | -------------------------------------------------------------------------------- |
| [`getHeight()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getHeight%28%29)                              | `Distance`             | Current carriage height from the encoder                                         |
| [`getVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getVelocity%28%29)                            | `LinearVelocity`       | Current carriage velocity                                                        |
| [`getMeasurementSetpoint()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getMeasurementSetpoint%28%29)                 | `Optional<Distance>`   | The closed loop position setpoint as a height, if there is one                   |
| [`isNear(Distance height, Distance within)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isNear%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29) | `boolean`              | `true` when the current height is within `within` of `height`                    |
| [`isGte(Distance height)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isGte%28org.wpilib.units.measure.Distance%29)                   | `boolean`              | `true` when the current height is greater than or equal to `height`              |
| [`isLte(Distance height)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isLte%28org.wpilib.units.measure.Distance%29)                   | `boolean`              | `true` when the current height is less than or equal to `height`                 |
| [`isBetween(Distance start, Distance end)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isBetween%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29)  | `boolean`              | `true` when the current height is in `[start, end]`                              |
| [`isAtMax()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isAtMax%28%29)                                | `boolean`              | `true` at or above the upper soft limit if set, otherwise the maximum hard limit |
| [`isAtMin()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isAtMin%28%29)                                | `boolean`              | `true` at or below the lower soft limit if set, otherwise the minimum hard limit |
| [`getConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getConfig%28%29)                              | [`ElevatorConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html)       | The [`ElevatorConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html) used to build this elevator                                 |
| [`getMotorController()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getMotorController%28%29)                     | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | The underlying motor controller                                                  |

[`isAtMax()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isAtMax%28%29) and [`isAtMin()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isAtMin%28%29) throw [`ElevatorConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ElevatorConfigurationException.html) when neither a soft limit nor a hard limit is configured.

## Command factories

Commands that run indefinitely must be interrupted or composed with a terminating condition.

| Method                                                 | Returns   | Description                                                                     |
| ------------------------------------------------------ | --------- | ------------------------------------------------------------------------------- |
| [`setHeight(Distance height)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#setHeight%28org.wpilib.units.measure.Distance%29)                           | `Command` | Holds `height` using closed loop control; runs indefinitely                     |
| [`setHeight(Supplier<Distance> height)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#setHeight%28java.util.function.Supplier%29)                 | `Command` | Holds the supplied height, re-evaluated each loop; runs indefinitely            |
| [`run(Distance height)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#run%28org.wpilib.units.measure.Distance%29)                                 | `Command` | Same as [`setHeight(Distance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#setHeight%28org.wpilib.units.measure.Distance%29)                                                   |
| [`run(Supplier<Distance> height)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#run%28java.util.function.Supplier%29)                       | `Command` | Same as [`setHeight(Supplier<Distance>)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#setHeight%28org.wpilib.units.measure.Distance%29)                                         |
| [`runTo(Distance height, Distance tolerance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#runTo%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29)           | `Command` | Sets the target and ends once within `tolerance` (debounced 0.1 s)              |
| [`runTo(Supplier<Distance> height, Distance tolerance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#runTo%28java.util.function.Supplier,org.wpilib.units.measure.Distance%29) | `Command` | Reads the supplier once at start, then behaves like [`runTo(Distance, Distance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#runTo%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29) |
| [`set(double dutycycle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html#set%28double%29)                                | `Command` | Open loop duty cycle; runs indefinitely                                         |
| [`set(Supplier<Double> dutycycle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html#set%28java.util.function.Supplier%29)                      | `Command` | Open loop duty cycle from a supplier; re-evaluated each loop                    |
| [`setVoltage(Voltage volts)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html#setVoltage%28org.wpilib.units.measure.Voltage%29)                            | `Command` | Open loop fixed voltage; runs indefinitely                                      |
| [`setVoltage(Supplier<Voltage> volts)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html#setVoltage%28java.util.function.Supplier%29)                  | `Command` | Open loop voltage from a supplier; re-evaluated each loop                       |

`set` and `setVoltage` come from the [`CommandMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html) interface. They stop the closed loop controller while running and restart it when the command ends.

### `setHeight`

```java
public Command setHeight(Distance height)
public Command setHeight(Supplier<Distance> height)
```

| Name     | Type                              | Description                     |
| -------- | --------------------------------- | ------------------------------- |
| `height` | `Distance` / `Supplier<Distance>` | Desired carriage height to hold |

Returns `Command`.

### `runTo`

```java
public Command runTo(Distance height, Distance tolerance)
public Command runTo(Supplier<Distance> height, Distance tolerance)
```

| Name        | Type                              | Description                                       |
| ----------- | --------------------------------- | ------------------------------------------------- |
| `height`    | `Distance` / `Supplier<Distance>` | Desired carriage height                           |
| `tolerance` | `Distance`                        | Acceptable height error for the command to finish |

Returns `Command`.

### `set`

```java
public Command set(double dutycycle)
public Command set(Supplier<Double> dutycycle)
```

| Name        | Type                          | Description                   |
| ----------- | ----------------------------- | ----------------------------- |
| `dutycycle` | `double` / `Supplier<Double>` | Motor duty cycle in `[-1, 1]` |

Returns `Command`.

### `setVoltage`

```java
public Command setVoltage(Voltage volts)
public Command setVoltage(Supplier<Voltage> volts)
```

| Name    | Type                            | Description    |
| ------- | ------------------------------- | -------------- |
| `volts` | `Voltage` / `Supplier<Voltage>` | Voltage output |

Returns `Command`.

## Triggers

| Method                                   | Returns   | Description                                                         |
| ---------------------------------------- | --------- | ------------------------------------------------------------------- |
| [`near(Distance height, Distance within)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#near%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29) | `Trigger` | Active when the current height is within `within` of `height`       |
| [`gte(Distance height)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#gte%28org.wpilib.units.measure.Distance%29)                   | `Trigger` | Active when the current height is greater than or equal to `height` |
| [`lte(Distance height)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#lte%28org.wpilib.units.measure.Distance%29)                   | `Trigger` | Active when the current height is less than or equal to `height`    |
| [`between(Distance start, Distance end)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#between%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29)  | `Trigger` | Active when the current height is in `[start, end]`                 |
| [`max()`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#max%28%29)                                  | `Trigger` | Active while [`isAtMax()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isAtMax%28%29) is `true`                                  |
| [`min()`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#min%28%29)                                  | `Trigger` | Active while [`isAtMin()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isAtMin%28%29) is `true`                                  |

{% hint style="info" %}
The [`isNear(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isNear%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29) Trigger factory was renamed to [`near(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#near%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29). [`isNear(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#isNear%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29) still exists, but returns a `boolean` (see [State Queries](elevator.md#state-queries)).
{% endhint %}

```java
elevator.near(Meters.of(1.2), Inches.of(1)).onTrue(arm.setAngle(Degrees.of(45)));
```

## Commands v2 and Commands v3

Both packages have the same method names and parameters. The difference is the return types and what the commands require:

|                | Commands v2 ([`yams.commands2.mechanisms.Elevator`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html))            | Commands v3 ([`yams.commands3.mechanisms.Elevator`](https://javadocs.yassrobotics.com/yams/yams/commands3/mechanisms/Elevator.html))            |
| -------------- | ------------------------------------------------------------- | ------------------------------------------------------------- |
| `Command` type | `org.wpilib.command2.Command`                                 | `org.wpilib.command3.Command`                                 |
| `Trigger` type | `org.wpilib.command2.button.Trigger`                          | `org.wpilib.command3.Trigger`                                 |
| Requirement    | The `Subsystem` from [`getSubsystem()`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Elevator.html#getSubsystem%28%29)                         | The `Mechanism` from [`getMechanism()`](https://javadocs.yassrobotics.com/yams/yams/commands3/mechanisms/Elevator.html#getMechanism%28%29)                         |
| Motor config   | `yams.commands2.config.SmartMotorControllerConfig(Subsystem)` | `yams.commands3.config.SmartMotorControllerConfig(Mechanism)` |

In Commands v3 the commands are coroutines, so your own commands can `await` or `fork` them:

```java
public Command hold(Distance height)
{
  return run(coroutine -> coroutine.await(m_elevator.setHeight(height)))
      .withPriority(Command.LOWEST_PRIORITY)
      .named("Elevator Hold");
}
```

## Visualization and simulation

| Method                                       | Returns                | Description                                                                                                                                                                                                                                                                                                                               |
| -------------------------------------------- | ---------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`getMechanismLigament()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/SmartPositionalMechanism.html#getMechanismLigament%28%29)                     | `MechanismLigament2d`  | The ligament used in the Mechanism2d visualization (simulation only)                                                                                                                                                                                                                                                                      |
| [`getMechanismRoot()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/SmartPositionalMechanism.html#getMechanismRoot%28%29)                         | `MechanismRoot2d`      | The root of the Mechanism2d visualization (simulation only)                                                                                                                                                                                                                                                                               |
| [`getMechanismWindow()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getMechanismWindow%28%29)                       | `Mechanism2d`          | The Mechanism2d window (simulation only)                                                                                                                                                                                                                                                                                                  |
| [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getPose3d%28%29)                                | `Pose3d`               | The carriage, moved by its height along the elevator's angle, relative to the robot, from its [`MechanismPositionConfig`](../config/mechanism-position-config.md). Works on the robot and in simulation                                                                                                                                   |
| [`getCascadePose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getCascadePose3d%28%29)                         | `List<Pose3d>`         | Each moving stage's pose for a cascade elevator, whose stages all move at once, each by its share of the carriage's height. From the stage nearest the fixed stage to the carriage, which is [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getPose3d%28%29). Needs 2 or more stages from [`ElevatorConfig.withStages(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withStages%28org.wpilib.units.measure.Distance...%29), or throws [`ElevatorConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ElevatorConfigurationException.html)                      |
| [`getContinuousPose3d(boolean carriageFirst)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getContinuousPose3d%28boolean%29) | `List<Pose3d>`         | Each moving stage's pose for a continuous elevator, whose stages move one at a time. `true`: the carriage moves the whole of its travel first, then the stage below it, and so on. `false`: the stage nearest the fixed stage moves first, and the carriage last. In the same order and with the same requirement as [`getCascadePose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getCascadePose3d%28%29) |
| [`getMotor()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/SmartPositionalMechanism.html#getMotor%28%29)                                 | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | The underlying motor controller                                                                                                                                                                                                                                                                                                           |
| [`getName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getName%28%29)                                  | `String`               | The elevator telemetry name                                                                                                                                                                                                                                                                                                               |
| [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#simIterate%28%29)                               | `void`                 | Advances the elevator physics simulation by one loop and updates the visualization                                                                                                                                                                                                                                                        |
| [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#updateTelemetry%28%29)                          | `void`                 | Publishes current state to NetworkTables                                                                                                                                                                                                                                                                                                  |
| [`visualizationUpdate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#visualizationUpdate%28%29)                      | `void`                 | Syncs the Mechanism2d ligaments with the current height and setpoint, and logs the Mechanism2d again so it moves in the Sim GUI and dashboards                                                                                                                                                                                            |

`simIterate()` and `updateTelemetry()` hold the elevator's lock, so `simIterate()` can run from its own thread, such as a `Notifier` stepping the simulation every millisecond, while the robot loop runs `updateTelemetry()`. The motor controllers are not thread safe: setpoints and getters go straight to them, without the lock.

[`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#simIterate%28%29) uses `ElevatorSim` internally, with the drum radius derived from the [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html) mechanism circumference. Gravity is simulated unless [`ElevatorConfig.withHorizontalElevator()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withHorizontalElevator%28%29) is set.

Call [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#updateTelemetry%28%29) from `periodic()` and [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#simIterate%28%29) from `simulationPeriodic()`. [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#simIterate%28%29) already calls [`visualizationUpdate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#visualizationUpdate%28%29).

## Examples

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/ElevatorSubsystem.java" %}

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/ExponentiallyProfiledElevatorSubsystem.java" %}

Commands v3:

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands3/simple_robot-2027/src/main/java/first/robot/mechanisms/ElevatorMechanism.java" %}

## See also

* [ElevatorConfig](../config/elevator-config.md)
* [SmartMotorControllerConfig](../motor-controllers/smart-motor-controller-config.md)
* [C++ Elevator](../../c++-reference/mechanisms/elevator.md)
