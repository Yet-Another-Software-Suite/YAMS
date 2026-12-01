# Arm

**Package:** `yams.commands2.mechanisms` (Commands v2) or `yams.commands3.mechanisms` (Commands v3)\
**Extends:** [`yams.core.mechanisms.positional.Arm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html) (which extends [`SmartPositionalMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/SmartPositionalMechanism.html))\
**Implements:** [`CommandMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html)\
**Javadoc:** [`Arm`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html) (Commands v2), [`Arm`](https://javadocs.yassrobotics.com/yams/yams/commands3/mechanisms/Arm.html) (Commands v3)

Controls a single-jointed arm rotating in the XZ plane (gravity-affected rotation). For a turret or shooter hood rotating in the XY plane, use [Pivot](pivot.md) instead. For a double-jointed arm, see [DoubleJointedArm](double-jointed-arm.md).

Robot code imports [`Arm`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html) from `yams.commands2.mechanisms` (or `yams.commands3.mechanisms`). The base class [`yams.core.mechanisms.positional.Arm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html) holds the state, simulation and telemetry. Its constructor is protected, so it is not constructed directly.

```java
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.Arm;
import yams.core.mechanisms.config.ArmConfig;
```

## Constructor

```java
Arm(ArmConfig config, SmartMotorController smc)
```

| Name     | Type                   | Description                                       |
| -------- | ---------------------- | ------------------------------------------------- |
| `config` | [`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html)            | Arm geometry, limits, and control parameters      |
| `smc`    | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | Configured motor controller driving the arm joint |

The commands require the `Subsystem` (Commands v2) or `Mechanism` (Commands v3) passed to the [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html) constructor, so build the motor controller with [`yams.commands2.config.SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands2/config/SmartMotorControllerConfig.html) or [`yams.commands3.config.SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/commands3/config/SmartMotorControllerConfig.html) to match the [`Arm`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html) you import.

In simulation the constructor throws [`ArmConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ArmConfigurationException.html) if `ArmConfig.withLength` or `ArmConfig.withHardLimits` is missing, if neither `SmartMotorControllerConfig.withStartingPosition` nor an external encoder zero offset is set, or if the starting position is outside the hard limits. See [ArmConfig](../config/arm-config.md) and [SmartMotorControllerConfig](../motor-controllers/smart-motor-controller-config.md).

## State queries

These come from [`yams.core.mechanisms.positional.Arm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html) and work outside of commands.

| Method                              | Returns                | Description                                                                    |
| ----------------------------------- | ---------------------- | ------------------------------------------------------------------------------ |
| [`getAngle()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#getAngle%28%29)                        | `Angle`                | Current mechanism angle from the encoder                                       |
| [`isNear(Angle angle, Angle within)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isNear%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) | `boolean`              | `true` when the current angle is within `within` of `angle`                    |
| [`isGte(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isGte%28org.wpilib.units.measure.Angle%29)                | `boolean`              | `true` when the current angle is greater than or equal to `angle`              |
| [`isLte(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isLte%28org.wpilib.units.measure.Angle%29)                | `boolean`              | `true` when the current angle is less than or equal to `angle`                 |
| [`isBetween(Angle start, Angle end)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isBetween%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) | `boolean`              | `true` when the current angle is in `[start, end]`                             |
| [`isAtMax()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isAtMax%28%29)                         | `boolean`              | `true` at or above the upper soft limit if set, otherwise the upper hard limit |
| [`isAtMin()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isAtMin%28%29)                         | `boolean`              | `true` at or below the lower soft limit if set, otherwise the lower hard limit |
| [`getArmConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#getArmConfig%28%29)                    | [`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html)            | The [`ArmConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ArmConfig.html) used to build this arm                                         |
| [`getMotorController()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getMotorController%28%29)              | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | The underlying motor controller                                                |
| [`getMechanismSetpoint()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getMechanismSetpoint%28%29)            | `Optional<Angle>`      | The current closed loop position setpoint, if any                              |

[`isAtMax()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isAtMax%28%29) and [`isAtMin()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isAtMin%28%29) throw [`ArmConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ArmConfigurationException.html) when neither a soft limit nor a hard limit is configured.

## Command factories

Commands that run indefinitely must be interrupted or composed with a terminating condition.

| Method                                          | Returns   | Description                                                               |
| ----------------------------------------------- | --------- | ------------------------------------------------------------------------- |
| [`setAngle(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#setAngle%28org.wpilib.units.measure.Angle%29)                         | `Command` | Holds `angle` using closed loop control; runs indefinitely                |
| [`setAngle(Supplier<Angle> angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#setAngle%28java.util.function.Supplier%29)               | `Command` | Holds the supplied angle, re-evaluated each loop; runs indefinitely       |
| [`run(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#run%28org.wpilib.units.measure.Angle%29)                              | `Command` | Same as [`setAngle(Angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#setAngle%28org.wpilib.units.measure.Angle%29)                                                 |
| [`run(Supplier<Angle> angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#run%28java.util.function.Supplier%29)                    | `Command` | Same as [`setAngle(Supplier<Angle>)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#setAngle%28org.wpilib.units.measure.Angle%29)                                       |
| [`runTo(Angle angle, Angle tolerance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#runTo%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)           | `Command` | Sets the target and ends once within `tolerance` (debounced 0.1 s)        |
| [`runTo(Supplier<Angle> angle, Angle tolerance)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#runTo%28java.util.function.Supplier,org.wpilib.units.measure.Angle%29) | `Command` | Reads the supplier once at start, then behaves like [`runTo(Angle, Angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#runTo%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) |
| [`set(double dutycycle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html#set%28double%29)                         | `Command` | Open loop duty cycle; runs indefinitely                                   |
| [`set(Supplier<Double> dutycycle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html#set%28java.util.function.Supplier%29)               | `Command` | Open loop duty cycle from a supplier; re-evaluated each loop              |
| [`setVoltage(Voltage volts)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html#setVoltage%28org.wpilib.units.measure.Voltage%29)                     | `Command` | Open loop fixed voltage; runs indefinitely                                |
| [`setVoltage(Supplier<Voltage> volts)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html#setVoltage%28java.util.function.Supplier%29)           | `Command` | Open loop voltage from a supplier; re-evaluated each loop                 |

`set` and `setVoltage` come from the [`CommandMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/CommandMechanism.html) interface. They stop the closed loop controller while running and restart it when the command ends.

### `setAngle`

```java
public Command setAngle(Angle angle)
public Command setAngle(Supplier<Angle> angle)
```

| Name    | Type                        | Description               |
| ------- | --------------------------- | ------------------------- |
| `angle` | `Angle` / `Supplier<Angle>` | Desired arm angle to hold |

Returns `Command`.

### `runTo`

```java
public Command runTo(Angle angle, Angle tolerance)
public Command runTo(Supplier<Angle> angle, Angle tolerance)
```

| Name        | Type                        | Description                                        |
| ----------- | --------------------------- | -------------------------------------------------- |
| `angle`     | `Angle` / `Supplier<Angle>` | Desired arm angle                                  |
| `tolerance` | `Angle`                     | Acceptable angular error for the command to finish |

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

| Method                            | Returns   | Description                                                       |
| --------------------------------- | --------- | ----------------------------------------------------------------- |
| [`near(Angle angle, Angle within)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#near%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) | `Trigger` | Active when the current angle is within `within` of `angle`       |
| [`gte(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#gte%28org.wpilib.units.measure.Angle%29)                | `Trigger` | Active when the current angle is greater than or equal to `angle` |
| [`lte(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#lte%28org.wpilib.units.measure.Angle%29)                | `Trigger` | Active when the current angle is less than or equal to `angle`    |
| [`between(Angle start, Angle end)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#between%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) | `Trigger` | Active when the current angle is in `[start, end]`                |
| [`max()`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#max%28%29)                           | `Trigger` | Active while [`isAtMax()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isAtMax%28%29) is `true`                                |
| [`min()`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#min%28%29)                           | `Trigger` | Active while [`isAtMin()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isAtMin%28%29) is `true`                                |

{% hint style="info" %}
The [`isNear(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isNear%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) Trigger factory was renamed to [`near(...)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#near%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29). [`isNear(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#isNear%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) still exists, but returns a `boolean` (see [State Queries](arm.md#state-queries)).
{% endhint %}

```java
arm.near(Degrees.of(80), Degrees.of(2)).onTrue(shooter.run(RPM.of(3000)));
```

## Commands v2 and Commands v3

Both packages have the same method names and parameters. The difference is the return types and what the commands require:

|                | Commands v2 ([`yams.commands2.mechanisms.Arm`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html))                 | Commands v3 ([`yams.commands3.mechanisms.Arm`](https://javadocs.yassrobotics.com/yams/yams/commands3/mechanisms/Arm.html))                 |
| -------------- | ------------------------------------------------------------- | ------------------------------------------------------------- |
| `Command` type | `org.wpilib.command2.Command`                                 | `org.wpilib.command3.Command`                                 |
| `Trigger` type | `org.wpilib.command2.button.Trigger`                          | `org.wpilib.command3.Trigger`                                 |
| Requirement    | The `Subsystem` from [`getSubsystem()`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/Arm.html#getSubsystem%28%29)                         | The `Mechanism` from [`getMechanism()`](https://javadocs.yassrobotics.com/yams/yams/commands3/mechanisms/Arm.html#getMechanism%28%29)                         |
| Motor config   | `yams.commands2.config.SmartMotorControllerConfig(Subsystem)` | `yams.commands3.config.SmartMotorControllerConfig(Mechanism)` |

In Commands v3 the commands are coroutines, so your own commands can `await` or `fork` them:

```java
public Command pickUp()
{
  return run(coroutine -> {
    // The forked hold is a child of this command, so it ends as soon as the beam break trips.
    coroutine.fork(arm.setAngle(PICKUP_ANGLE));
    coroutine.waitUntil(this::getBeamBreak);
  }).named("Arm Pick Up");
}
```

## Visualization and simulation

| Method                   | Returns                | Description                                                                                                                                                                    |
| ------------------------ | ---------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [`getMechanismLigament()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/SmartPositionalMechanism.html#getMechanismLigament%28%29) | `MechanismLigament2d`  | The ligament used in the Mechanism2d visualization (simulation only)                                                                                                           |
| [`getMechanismRoot()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/SmartPositionalMechanism.html#getMechanismRoot%28%29)     | `MechanismRoot2d`      | The root of the Mechanism2d visualization (simulation only)                                                                                                                    |
| [`getMechanismWindow()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getMechanismWindow%28%29)   | `Mechanism2d`          | The Mechanism2d window (simulation only)                                                                                                                                       |
| [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#getPose3d%28%29)            | `Pose3d`               | The arm's axis, turned to its angle, relative to the robot, from its [`MechanismPositionConfig`](../config/mechanism-position-config.md). Works on the robot and in simulation |
| [`getMotor()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/SmartPositionalMechanism.html#getMotor%28%29)             | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | The underlying motor controller                                                                                                                                                |
| [`getName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#getName%28%29)              | `String`               | The arm telemetry name                                                                                                                                                         |
| [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#simIterate%28%29)           | `void`                 | Advances the arm physics simulation by one loop and updates the visualization                                                                                                  |
| [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#updateTelemetry%28%29)      | `void`                 | Publishes current state to NetworkTables                                                                                                                                       |
| [`visualizationUpdate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#visualizationUpdate%28%29)  | `void`                 | Syncs the Mechanism2d ligaments with the current angle and setpoint, and logs the Mechanism2d again so it moves in the Sim GUI and dashboards                                  |

`simIterate()` and `updateTelemetry()` hold the arm's lock, so `simIterate()` can run from its own thread, such as a `Notifier` stepping the simulation every millisecond, while the robot loop runs `updateTelemetry()`. The motor controllers are not thread safe: setpoints and getters go straight to them, without the lock.

Call [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#updateTelemetry%28%29) from `periodic()` and [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#simIterate%28%29) from `simulationPeriodic()`. [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#simIterate%28%29) already calls [`visualizationUpdate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html#visualizationUpdate%28%29).

## Examples

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/ArmSubsystem.java#L50-L85" %}

Commands v3:

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands3/simple_robot-2027/src/main/java/first/robot/mechanisms/ArmMechanism.java" %}

## See also

* [ArmConfig](../config/arm-config.md)
* [SmartMotorControllerConfig](../motor-controllers/smart-motor-controller-config.md)
* [DoubleJointedArm](double-jointed-arm.md)
* [C++ Arm](../../c++-reference/mechanisms/arm.md)
