---
icon: elevator
---

# ElevatorConfig

An elevator moves a carriage along a line. The [Elevators](../../understanding/elevators/README.md) page shows a complete elevator.

[`ElevatorConfig`](https://yams.yassrobotics.com/api-reference/java-reference/config/elevator-config) has the [shared options](shared-options.md) and four of its own.

## `withCarriageWeight`

Everything the motor lifts: the carriage, whatever is mounted on it, and a game piece if it carries one.

<figure><img src="../../.gitbook/assets/mech-elevator-carriage.png" alt="Two carriages, one of 8 pounds and one of 20 pounds, and a graph of simulated height. With the same gains the 8 pound carriage reaches the setpoint quickly, and the 20 pound carriage rises more slowly and sags below it."><figcaption><p>The same gains on a light and a heavy carriage.</p></figcaption></figure>

For example:

```java
new ElevatorConfig().withCarriageWeight(Pounds.of(16));
```

**Used in:** simulation only. **Required** for an [`Elevator`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator) to be created in simulation.

## `withAngle`

The angle the elevator is drawn at. The default is 90°, straight up.

<figure><img src="../../.gitbook/assets/mech-elevator-angle.png" alt="Three elevators. A vertical elevator, the default at 90 degrees, has gravity simulated. A slanted elevator set with withAngle at 50 degrees is drawn slanted but still simulated with full gravity. A horizontal slide, set with an angle of 0 and withHorizontalElevator, has no gravity simulated."><figcaption><p>withAngle sets the drawing. withHorizontalElevator turns gravity off.</p></figcaption></figure>

For example:

```java
new ElevatorConfig().withAngle(Degrees.of(50));
```

{% hint style="warning" %}
[`withAngle`](https://yams.yassrobotics.com/api-reference/java-reference/config/elevator-config#builder-methods) only changes the drawing, and the direction [`getPose3d()`](../../how-to-simulation-and-logging/how-do-i-show-my-mechanisms-on-a-3d-robot-model/) moves the carriage in. It does not reduce the gravity the simulation applies: a slanted elevator is simulated with full gravity, as if it were vertical.
{% endhint %}

**Used in:** simulation only.

## `withHorizontalElevator`

Turns gravity off in the simulation, for a linear slide that moves level with the ground.

For example:

```java
new ElevatorConfig()
    .withAngle(Degrees.of(0))
    .withHorizontalElevator();
```

A slide with no gravity needs no `kG`, so it needs [different simulation gains](../editor/config/simulation.md#withsimclosedloopcontroller-and-withsimfeedforward) from a vertical elevator.

**Used in:** simulation only.

## `withStages`

How far each moving stage travels relative to the stage below it, from the stage nearest the fixed stage to the carriage (the last one). Give one height for each stage that moves: the number of heights is the number of stages.

[`Elevator.getCascadePose3d()`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator#visualization-and-simulation) and [`getContinuousPose3d(carriageFirst)`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator#visualization-and-simulation) use them to give each stage's pose, to show the stages on an AdvantageScope robot model. See [How do I show an elevator's stages on a 3D robot model?](../../how-to-simulation-and-logging/how-do-i-show-my-mechanisms-on-a-3d-robot-model/how-do-i-show-an-elevators-stages-on-a-3d-robot-model.md).

For example:

```java
new ElevatorConfig()
    // Two stages that each travel 0.6 m, then a carriage that travels 0.5 m.
    .withStages(Meters.of(0.6), Meters.of(0.6), Meters.of(0.5));
```

1 stage, an elevator with only a carriage, is valid, but has no stage poses: both methods need 2 or more stages. [`withStages`](https://yams.yassrobotics.com/api-reference/java-reference/config/elevator-config#builder-methods) throws for no heights, or a height that is not positive.

The stages carry the carriage from the bottom to the top, so they also give the elevator's height. Without [`withHardLimits`](shared-options.md#withhardlimits), the elevator goes from 0 to the stage heights' total, which [`getStageHeightTotal()`](https://yams.yassrobotics.com/api-reference/java-reference/config/elevator-config#getters) returns. With hard limits as well, the stage heights must add up to the maximum height, or the [`Elevator`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator) throws an `ElevatorConfigurationException` saying how far apart they are.

For example:

```java
new ElevatorConfig()
    // 0 m to 1.7 m, from the stages. No withHardLimits needed.
    .withStages(Meters.of(0.6), Meters.of(0.6), Meters.of(0.5));
```

{% hint style="info" %}
[`withStages`](https://yams.yassrobotics.com/api-reference/java-reference/config/elevator-config#builder-methods) does not change the gearing. A cascading elevator also needs [`withCascadingElevatorStages`](../editor/config/gearing-and-units.md#withcascadingelevatorstages) on its motor config, so the carriage's height is right: see [how the stages are rigged](../../understanding/elevators/kinds.md#how-the-stages-are-rigged).
{% endhint %}

**Used in:** the stage poses. With no hard limits, also the elevator's height range: in simulation, and on the real robot for [`max()`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator#triggers), [`min()`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator#triggers), [`isAtMax()`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator#state-queries) and [`isAtMin()`](https://yams.yassrobotics.com/api-reference/java-reference/mechanisms/elevator#state-queries) when no soft limit is set.

## What else an elevator needs

| For                        | Use                                                                                                                                      |
| -------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| The physical stops         | [`withHardLimits`](shared-options.md#withhardlimits) on [`ElevatorConfig`](https://yams.yassrobotics.com/api-reference/java-reference/config/elevator-config)                                                                 |
| The limits the motor obeys | [`withSoftLimits`](../editor/config/limits-and-protection.md#withsoftlimits) on the motor config                                         |
| Heights in meters          | [`withDrumRadius` or `withMechanismCircumference`](../editor/config/gearing-and-units.md#withmechanismcircumference) on the motor config |
| A cascading elevator       | [`withCascadingElevatorStages`](../editor/config/gearing-and-units.md#withcascadingelevatorstages)                                       |
| Holding against gravity    | [`ElevatorFeedforward`](../editor/config/feedforward.md#withfeedforward) with `kG`                                                       |
| A constant force spring    | [Elevators with a constant force spring](../../how-to-tuning/live-tuning/#elevators-with-a-constant-force-spring)                        |

## Code reference

* [`ElevatorConfig`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/config/ElevatorConfig.java)
* [`Elevator`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/positional/Elevator.java)
