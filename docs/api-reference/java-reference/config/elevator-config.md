# ElevatorConfig

**Package:** `yams.core.mechanisms.config`\
**Javadoc:** [`ElevatorConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html)

[`ElevatorConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html) configures a linear elevator mechanism. All builder methods return the [`ElevatorConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html) instance for chaining.

See also: [Elevator](../mechanisms/elevator.md)

***

## Constructor

```java
ElevatorConfig()
ElevatorConfig clone()  // Deep copy
```

***

## Builder methods

* **[`withCarriageWeight(Mass mass)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withCarriageWeight%28org.wpilib.units.measure.Mass%29)** (`mass`: carriage mass): **Required for simulation.** Used by `ElevatorSim` to model gravity. [`Elevator`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html) throws [`ElevatorConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ElevatorConfigurationException.html) in simulation without it.
* **[`withHardLimits(Distance min, Distance max)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withHardLimits%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29)** (`min`: bottom limit, `max`: top limit): **Required for simulation**, unless the stages are set with [`withStages(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withStages%28org.wpilib.units.measure.Distance...%29), which give the height from 0 to the stage heights' total. Sets the physical height range used by `ElevatorSim` and the Mechanism2d visualization. For limits enforced by the motor controller, use [`SmartMotorControllerConfig.withSoftLimits(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withSoftLimits%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29).
* **[`withAngle(Angle angle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withAngle%28org.wpilib.units.measure.Angle%29)** (`angle`: angle from horizontal): The elevator's angle in its movement plane, which the carriage moves along, for the visualization and [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getPose3d%28%29). Defaults to 90 degrees (vertical). Optional.
* **[`withHorizontalElevator()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withHorizontalElevator%28%29)**: Disables gravity simulation. Useful for horizontal linear sliders. Optional.
* **[`withStages(Distance... stageHeights)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withStages%28org.wpilib.units.measure.Distance...%29)** (`stageHeights`: each moving stage's travel, the carriage last): the elevator's moving stages, for [`Elevator.getCascadePose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getCascadePose3d%28%29) and [`getContinuousPose3d(boolean)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html#getContinuousPose3d%28boolean%29). Optional.
  * Give one height for each stage that moves: how far it travels relative to the stage below it.
  * List them from the stage nearest the fixed stage to the carriage. 1 stage (an elevator with only a carriage) is valid.
  * The heights must add up to the maximum height from [`withHardLimits(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withHardLimits%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Distance%29), or the [`Elevator`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html) throws [`ElevatorConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/ElevatorConfigurationException.html). Without hard limits, they set the height.
  * Throws `IllegalArgumentException` for no heights, or a height that isn't positive.
* **[`withTelemetry(String name, TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29)** (`name`: NT key prefix, `verbosity`: `LOW`/`MID`/`HIGH`): Enables NetworkTables telemetry for this mechanism. Optional.
* **[`withSimColor(Color8Bit color)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withSimColor%28org.wpilib.util.Color8Bit%29)** (`color`: RGB color): Sets the Mechanism2d visualization color. Optional; defaults to orange.
* **[`withMechanismPositionConfig(MechanismPositionConfig config)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withMechanismPositionConfig%28yams.core.mechanisms.config.MechanismPositionConfig%29)** (`config`: position config): Where the mechanism is on the robot, for [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getPose3d%28%29), and the plane it moves in. See [MechanismPositionConfig](mechanism-position-config.md). Optional.

> **Note:** Drum radius (spool size) is configured on [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html) through `.withDrumRadius(Distance radius)`, `.withDrumRadius(Distance chainPitch, int teeth)` or `.withMechanismCircumference(Distance)`. Cascading elevator stages are configured through [`SmartMotorControllerConfig.withCascadingElevatorStages(int stages)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withCascadingElevatorStages%28int%29). The starting height is set with [`SmartMotorControllerConfig.withStartingPosition(Distance)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withStartingPosition%28org.wpilib.units.measure.Angle%29) and must lie within the hard limits in simulation.

***

## Getters

* **[`getTelemetryName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getTelemetryName%28%29)** (returns `Optional<String>`): The configured NT prefix, or empty if telemetry is not set.
* **[`getTelemetryVerbosity()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getTelemetryVerbosity%28%29)** (returns `Optional<TelemetryVerbosity>`): The configured verbosity, or empty.
* **[`getCarriageMass()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getCarriageMass%28%29)** (returns `Optional<Mass>`): The carriage mass, or empty if not configured.
* **[`getMinimumHeight()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getMinimumHeight%28%29)** (returns `Optional<Distance>`): Lower hard limit, or 0 when the stages are set without hard limits, or empty.
* **[`getMaximumHeight()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getMaximumHeight%28%29)** (returns `Optional<Distance>`): Upper hard limit, or the stage heights' total when the stages are set without hard limits, or empty.
* **[`getAngle()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getAngle%28%29)** (returns `Angle`): The elevator angle. Defaults to 90 degrees.
* **[`getIsElevatorHorizontal()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getIsElevatorHorizontal%28%29)** (returns `boolean`): `true` if [`withHorizontalElevator()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withHorizontalElevator%28%29) was called.
* **[`getStages()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getStages%28%29)** (returns `OptionalInt`): The number of moving stages, one for each height, or empty if [`withStages(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#withStages%28org.wpilib.units.measure.Distance...%29) was not called.
* **[`getStageHeights()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getStageHeights%28%29)** (returns `List<Distance>`): Each moving stage's travel, or an empty list.
* **[`getStageHeightTotal()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getStageHeightTotal%28%29)** (returns `Optional<Distance>`): How far the stages travel together, the sum of the stage heights, or empty.
* **[`getSimColor()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getSimColor%28%29)** (returns `Color8Bit`): The visualization color. Defaults to orange.
* **[`getMechanismPositionConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/ElevatorConfig.html#getMechanismPositionConfig%28%29)** (returns [`MechanismPositionConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/MechanismPositionConfig.html)): The position/plane configuration.

***

## Example

A typical use:

```java
ElevatorConfig config = new ElevatorConfig()
    .withCarriageWeight(Kilograms.of(4.5))
    .withHardLimits(Meters.of(0.0), Meters.of(1.2))
    .withTelemetry("Elevator", TelemetryVerbosity.HIGH);
```

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/ElevatorSubsystem.java#L82-L89" %}
