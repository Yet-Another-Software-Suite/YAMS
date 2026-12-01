# DifferentialMechanism

**Package:** `yams.commands2.mechanisms` (Commands v2) or `yams.commands3.mechanisms` (Commands v3)\
**Extends:** [`yams.core.mechanisms.positional.DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html) (which extends [`SmartPositionalMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/SmartPositionalMechanism.html))\
**Javadoc:** [`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/DifferentialMechanism.html) (Commands v2), [`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands3/mechanisms/DifferentialMechanism.html) (Commands v3)

[`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/DifferentialMechanism.html) mixes two motor outputs to produce independent tilt and twist motion. For a position target, the left motor goes to `tilt + twist * twistRatio` and the right motor to `tilt - twist * twistRatio`, where `twistRatio` is the twist gearing from the [`DifferentialMechanismConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html). This is common in wrist mechanisms that need to tilt and rotate simultaneously.

Unlike other mechanisms, [`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/DifferentialMechanism.html) takes a [`DifferentialMechanismConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html) that already holds both motor controllers.

Robot code imports [`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/DifferentialMechanism.html) from `yams.commands2.mechanisms` (or `yams.commands3.mechanisms`). The base class [`yams.core.mechanisms.positional.DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html) holds the state, simulation and telemetry. Its constructor is protected, so it is not constructed directly.

```java
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.DifferentialMechanism;
import yams.core.mechanisms.config.DifferentialMechanismConfig;
```

**See also:** [DifferentialMechanismConfig](../config/differential-mechanism-config.md)

***

## Constructor

```java
DifferentialMechanism(DifferentialMechanismConfig diffConfig)
```

| Parameter    | Type                          | Description                                                                                                  |
| ------------ | ----------------------------- | ------------------------------------------------------------------------------------------------------------ |
| `diffConfig` | [`DifferentialMechanismConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html) | Configuration containing both motor controllers, gearing, and starting positions for the tilt and twist axes |

Throws [`DifferentialMechanismConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/DifferentialMechanismConfigurationException.html) if the starting tilt or twist angle or the length is not set, if the two motor controller configs were built with different `Subsystem`s (Commands v2) or `Mechanism`s (Commands v3), or, in simulation, if the moment of inertia is missing.

***

## State queries

These come from [`yams.core.mechanisms.positional.DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html) and work outside of commands.

| Method                             | Returns                       | Description                                                                                          |
| ---------------------------------- | ----------------------------- | ---------------------------------------------------------------------------------------------------- |
| [`getTiltPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#getTiltPosition%28%29)                | `Angle`                       | Current tilt angle (from the configured tilt supplier if set, otherwise computed from both motors)   |
| [`getTwistPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#getTwistPosition%28%29)               | `Angle`                       | Current twist angle (from the configured twist supplier if set, otherwise computed from both motors) |
| [`getLeftMotorController()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#getLeftMotorController%28%29)         | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html)        | Left motor controller                                                                                |
| [`getRightMotorController()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#getRightMotorController%28%29)        | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html)        | Right motor controller                                                                               |
| [`getDifferentialMechanismConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#getDifferentialMechanismConfig%28%29) | [`DifferentialMechanismConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html) | The config used to build this mechanism                                                              |

[`isAtMax()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#isAtMax%28%29) and [`isAtMin()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#isAtMin%28%29) are not supported and always throw a `RuntimeException`.

***

## Command factories

### [`setPosition(Angle tilt, Angle twist)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/DifferentialMechanism.html#setPosition%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)

```java
public Command setPosition(Angle tilt, Angle twist)
public Command setPosition(Supplier<Angle> tilt, Supplier<Angle> twist)
```

Drives to target tilt and twist angles simultaneously. Supplier overloads are re-evaluated each loop. Runs indefinitely until interrupted.

| Name    | Type                        | Description         |
| ------- | --------------------------- | ------------------- |
| `tilt`  | `Angle` / `Supplier<Angle>` | Desired tilt angle  |
| `twist` | `Angle` / `Supplier<Angle>` | Desired twist angle |

**Returns:** `Command`: runs until interrupted.

***

### [`run(Angle tilt, Angle twist)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/DifferentialMechanism.html#run%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)

```java
public Command run(Angle tilt, Angle twist)
public Command run(Supplier<Angle> tilt, Supplier<Angle> twist)
```

Same as `setPosition` with the same arguments.

**Returns:** `Command`: runs until interrupted.

***

### [`set(double twist, double tilt)`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/DifferentialMechanism.html#set%28double,double%29)

```java
public Command set(double twist, double tilt)
```

Open loop duty cycle. Note the argument order: twist first, then tilt. The left motor gets `tilt - twist` and the right motor `tilt + twist`. The closed loop controllers are stopped while it runs and restarted when it ends.

| Name    | Type     | Description      |
| ------- | -------- | ---------------- |
| `twist` | `double` | Twist duty cycle |
| `tilt`  | `double` | Tilt duty cycle  |

**Returns:** `Command`: runs until interrupted.

***

## Triggers

[`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/DifferentialMechanism.html) has no Trigger factories. Wrap the state queries in a `Trigger` yourself:

```java
new Trigger(() -> diffy.getTiltPosition().isNear(Degrees.of(45), Degrees.of(2)))
    .onTrue(intake.set(0.5));
```

***

## Commands v2 and Commands v3

Both packages have the same method names and parameters. Commands v2 returns `org.wpilib.command2.Command` and requires the shared `Subsystem` ([`getSubsystem()`](https://javadocs.yassrobotics.com/yams/yams/commands2/mechanisms/DifferentialMechanism.html#getSubsystem%28%29)); Commands v3 returns `org.wpilib.command3.Command` and requires the shared `Mechanism` ([`getMechanism()`](https://javadocs.yassrobotics.com/yams/yams/commands3/mechanisms/DifferentialMechanism.html#getMechanism%28%29)). In Commands v3, use `org.wpilib.command3.Trigger` in the example above.

***

## Visualization & simulation

| Method                  | Returns       | Description                                                                                                                                                          |
| ----------------------- | ------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#simIterate%28%29)          | `void`        | Advances mechanism physics simulation one loop and updates the visualization; call in `simulationPeriodic()`                                                         |
| [`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#updateTelemetry%28%29)     | `void`        | Publishes current state to NetworkTables; call in `periodic()`                                                                                                       |
| [`visualizationUpdate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#visualizationUpdate%28%29) | `void`        | Updates the Mechanism2d visualization (called by [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#simIterate%28%29)), and logs the Mechanism2d again so it moves in the Sim GUI and dashboards                           |
| [`getMechanismWindow()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getMechanismWindow%28%29)  | `Mechanism2d` | The Mechanism2d window (simulation only)                                                                                                                             |
| [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#getPose3d%28%29)           | `Pose3d`      | The mechanism's axis, tilted, then twisted about its own length, relative to the robot, from its [`MechanismPositionConfig`](../config/mechanism-position-config.md) |
| [`getName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html#getName%28%29)             | `String`      | The mechanism telemetry name                                                                                                                                         |

`simIterate()` and `updateTelemetry()` hold the differential mechanism's lock, so `simIterate()` can run from its own thread, such as a `Notifier` stepping the simulation every millisecond, while the robot loop runs `updateTelemetry()`. The motor controllers are not thread safe: setpoints and getters go straight to them, without the lock.

***

## Examples

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/DiffyMechSubsystem.java" %}

Commands v3:

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands3/simple_robot-2027/src/main/java/first/robot/mechanisms/DiffyMechanism.java" %}
