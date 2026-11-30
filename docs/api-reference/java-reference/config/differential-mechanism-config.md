# DifferentialMechanismConfig

**Package:** `yams.core.mechanisms.config`\
**Javadoc:** [`DifferentialMechanismConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html)

[`DifferentialMechanismConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html) configures a two-motor differential mechanism. Unlike the other config classes, it holds the two motor controllers. Supply them in the constructor, or with [`withSmartMotorControllers(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withSmartMotorControllers%28yams.core.motorcontrollers.SmartMotorController,yams.core.motorcontrollers.SmartMotorController%29) once; they cannot be replaced after they are set.

All builder methods return the [`DifferentialMechanismConfig`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html) instance for chaining.

See also: [DifferentialMechanism](../mechanisms/differential-mechanism.md)

***

## Constructor

```java
DifferentialMechanismConfig(SmartMotorController left, SmartMotorController right)
DifferentialMechanismConfig()  // call withSmartMotorControllers(...) before use
DifferentialMechanismConfig clone()  // Copy
```

| Parameter | Type                   | Description                                                                        |
| --------- | ---------------------- | ---------------------------------------------------------------------------------- |
| `left`    | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | The "left" motor. Its output mixes with the right motor to produce tilt and twist. |
| `right`   | [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) | The "right" motor.                                                                 |

Both motor controllers, a starting tilt and twist, and a length are **required** before the config is used by a [`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html); it throws [`DifferentialMechanismConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/DifferentialMechanismConfigurationException.html) otherwise. The default movement plane is XY.

***

## Builder methods

| Method                                                                             | Parameters                                             | Description                                                                                                                                               |
| ---------------------------------------------------------------------------------- | ------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`withSmartMotorControllers(SmartMotorController left, SmartMotorController right)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withSmartMotorControllers%28yams.core.motorcontrollers.SmartMotorController,yams.core.motorcontrollers.SmartMotorController%29) | `left`, `right`: motor controllers                     | Sets the motor controllers when the no-argument constructor was used. Throws [`DifferentialMechanismConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/DifferentialMechanismConfigurationException.html) if they are already set.       |
| [`withStartingPosition(Angle tilt, Angle twist)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withStartingPosition%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29)                                    | `tilt`, `twist`: starting angles                       | **Required** (or set both individually below). Seeds both encoders with an initial tilt and twist.                                                        |
| [`withTiltStartingPosition(Angle startingPosition)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withTiltStartingPosition%28org.wpilib.units.measure.Angle%29)                                 | `startingPosition`: starting tilt angle                | Seeds the tilt encoder with an initial position. A tilt starting position is required.                                                                    |
| [`withTwistStartingPosition(Angle startingPosition)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withTwistStartingPosition%28org.wpilib.units.measure.Angle%29)                                | `startingPosition`: starting twist angle               | Seeds the twist encoder with an initial position. A twist starting position is required.                                                                  |
| [`withAngleSuppliers(Supplier<Angle> twistSupplier, Supplier<Angle> tiltSupplier)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withAngleSuppliers%28java.util.function.Supplier,java.util.function.Supplier%29)  | absolute angle suppliers                               | Supplies absolute encoder readings for twist and tilt. Optional.                                                                                          |
| [`withGearing(MechanismGearing gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withGearing%28yams.core.gearing.MechanismGearing%29)                                            | `gearing`: bevel gearing                               | Twist gearing when the bevel gears are not 1:1, separate from the motor gearing. Optional.                                                                |
| [`withLength(Distance length)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withLength%28org.wpilib.units.measure.Distance%29)                                                      | `length`: arm length                                   | **Required.** Sets the mechanism arm length, used to compute the end position (also set by [`withMOI(Distance, Mass)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withMOI%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Mass%29)).                                    |
| [`withMOI(Distance length, Mass weight)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withMOI%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Mass%29)                                            | `length`: arm length, `weight`: arm mass               | Sets the length and estimates the moment of inertia for simulation.                                                                                       |
| [`withMOI(MomentOfInertia MOI)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withMOI%28org.wpilib.units.measure.MomentOfInertia%29)                                                     | `MOI`: moment of inertia                               | Sets the moment of inertia for simulation directly. An MOI is required in simulation.                                                                     |
| [`withTelemetry(String name, TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.enums.TelemetryVerbosity%29)                         | `name`: NT key prefix, `verbosity`: `LOW`/`MID`/`HIGH` | Enables NetworkTables telemetry for this mechanism. Optional.                                                                                             |
| [`withSimColor(Color8Bit color)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withSimColor%28org.wpilib.util.Color8Bit%29)                                                    | `color`: RGB color                                     | Sets the Mechanism2d visualization color. Optional.                                                                                                       |
| [`withMechanismPositionConfig(MechanismPositionConfig config)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#withMechanismPositionConfig%28yams.core.mechanisms.config.MechanismPositionConfig%29)                      | `config`: position config                              | Where the mechanism is on the robot, for [`getPose3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/SmartMechanism.html#getPose3d%28%29), and the plane it moves in. See [MechanismPositionConfig](mechanism-position-config.md). Optional. |

Other methods: [`applyConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#applyConfig%28%29) reapplies both motor controller configs, and the getters [`getLeftMotorController()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getLeftMotorController%28%29), [`getRightMotorController()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getRightMotorController%28%29), [`getMOI()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getMOI%28%29), [`getLength()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getLength%28%29), [`getTwistGearing()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getTwistGearing%28%29), [`getStartingTiltAngle()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getStartingTiltAngle%28%29), [`getStartingTwistAngle()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getStartingTwistAngle%28%29), [`getTiltAngleSupplier()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getTiltAngleSupplier%28%29), [`getTwistAngleSupplier()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getTwistAngleSupplier%28%29), [`getTelemetryName()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getTelemetryName%28%29), [`getTelemetryVerbosity()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getTelemetryVerbosity%28%29), [`getSimColor()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getSimColor%28%29) and [`getMechanismPositionConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getMechanismPositionConfig%28%29). [`getTiltAngle(Angle left, Angle right)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getTiltAngle%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29), [`getTwistAngle(Angle left, Angle right)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getTwistAngle%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29), [`getLeftMechanismPosition(Angle tilt, Angle twist)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getLeftMechanismPosition%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) and [`getRightMechanismPosition(Angle tilt, Angle twist)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/DifferentialMechanismConfig.html#getRightMechanismPosition%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) convert between motor and tilt/twist positions.

***

## Example

```java
SmartMotorController leftSMC = new SparkWrapper(
    new SparkMax(CANPort.CAN_S0, 1, MotorType.kBrushless),
    DCMotor.getNEO(1),
    leftConfig
);
SmartMotorController rightSMC = new SparkWrapper(
    new SparkMax(CANPort.CAN_S0, 2, MotorType.kBrushless),
    DCMotor.getNEO(1),
    rightConfig
);

DifferentialMechanismConfig config = new DifferentialMechanismConfig(leftSMC, rightSMC)
    .withStartingPosition(Degrees.of(90), Degrees.of(0))
    .withMOI(Inches.of(12), Pounds.of(4))
    .withTelemetry("Wrist", TelemetryVerbosity.HIGH);
```

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/DiffyMechSubsystem.java#L64-L68" %}
