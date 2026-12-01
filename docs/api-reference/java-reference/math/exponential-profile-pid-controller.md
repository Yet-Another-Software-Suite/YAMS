# ExponentialProfilePIDController

**Package:** `yams.core.math`\
**Javadoc:** [`ExponentialProfilePIDController`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html)

[`ExponentialProfilePIDController`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html) wraps a `PIDController` with an `ExponentialProfile` to produce smooth, physically-motivated setpoints. The exponential profile models a first-order system response; unlike the trapezoidal profile, it does not have a constant-velocity segment, so it tends to feel more natural for arm and flywheel mechanisms.

## Constructors

```java
ExponentialProfilePIDController(PIDController controller, ExponentialProfile.Constraints constraints)
ExponentialProfilePIDController(double kP, double kI, double kD, ExponentialProfile.Constraints constraints)
```

## Constraints factory methods

These static methods produce `ExponentialProfile.Constraints` suited to specific mechanism types:

| Method                                                                                                                                    | Description                                                    |
| ----------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------- |
| [`static Constraints createElevatorConstraints(Voltage maxVolts, DCMotor motor, Mass mass, Distance drumRadius, MechanismGearing gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#createElevatorConstraints%28org.wpilib.units.measure.Voltage,org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Mass,org.wpilib.units.measure.Distance,yams.core.gearing.MechanismGearing%29) | Constraints for an elevator (linear system).                   |
| [`static Constraints createArmConstraints(Voltage maxVolts, DCMotor motor, MomentOfInertia moi, MechanismGearing gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#createArmConstraints%28org.wpilib.units.measure.Voltage,org.wpilib.math.system.DCMotor,org.wpilib.units.measure.MomentOfInertia,yams.core.gearing.MechanismGearing%29)                 | Constraints for an arm using MOI directly.                     |
| [`static Constraints createArmConstraints(Voltage maxVolts, DCMotor motor, Mass mass, Distance length, MechanismGearing gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#createArmConstraints%28org.wpilib.units.measure.Voltage,org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Mass,org.wpilib.units.measure.Distance,yams.core.gearing.MechanismGearing%29)          | Constraints for an arm; computes MOI from mass and length.     |
| [`static Constraints createFlywheelConstraints(Voltage maxVolts, DCMotor motor, MomentOfInertia moi, MechanismGearing gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#createFlywheelConstraints%28org.wpilib.units.measure.Voltage,org.wpilib.math.system.DCMotor,org.wpilib.units.measure.MomentOfInertia,yams.core.gearing.MechanismGearing%29)            | Constraints for a flywheel using MOI.                          |
| [`static Constraints createFlywheelConstraints(Voltage maxVolts, DCMotor motor, Mass mass, Distance radius, MechanismGearing gearing)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#createFlywheelConstraints%28org.wpilib.units.measure.Voltage,org.wpilib.math.system.DCMotor,org.wpilib.units.measure.Mass,org.wpilib.units.measure.Distance,yams.core.gearing.MechanismGearing%29)     | Constraints for a flywheel; computes MOI from mass and radius. |
| [`static Constraints createConstraints(Voltage maxVolts, AngularVelocity maxVelocity, AngularAcceleration maxAcceleration)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#createConstraints%28org.wpilib.units.measure.Voltage,org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.AngularAcceleration%29)                | Generic constraints from physical limits.                      |

## Control methods

| Method                                                                                    | Returns  | Description                                                                                                                |
| ----------------------------------------------------------------------------------------- | -------- | -------------------------------------------------------------------------------------------------------------------------- |
| [`calculate(double measurementPosition, double setpointPosition)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#calculate%28double,double%29)                          | `double` | Advances the profile by one timestep and returns PID output. The timestep is measured with a WPILib `Timer` between calls. |
| [`calculate(double measurementPosition, double setpointVelocity, double setpointPosition)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#calculate%28double,double,double%29) | `double` | Same, but also provides an explicit velocity setpoint for feedforward.                                                     |
| [`reset(State measurement)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#reset%28org.wpilib.math.trajectory.ExponentialProfile.State%29)                                                                | `void`   | Resets the profile and PID to the given state. Call on enable.                                                             |
| [`reset(double position, double velocity)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#reset%28double,double%29)                                                 | `void`   | Resets with position and velocity scalars.                                                                                 |

## State query methods

| Method                         | Returns                 | Description                                                                                                       |
| ------------------------------ | ----------------------- | ----------------------------------------------------------------------------------------------------------------- |
| [`atSetpoint()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#atSetpoint%28%29)                 | `boolean`               | True when the measurement is within the configured tolerance of the setpoint.                                     |
| [`getSetpoint()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getSetpoint%28%29)                | `double`                | The current profile position target.                                                                              |
| [`getCurrentState()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getCurrentState%28%29)            | `State`                 | The current profile state (position + velocity).                                                                  |
| [`getCurrentAngle()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getCurrentAngle%28%29)            | `Angle`                 | Current profile position as an `Angle`.                                                                           |
| [`getNextAngle()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getNextAngle%28%29)               | `Angle`                 | Next profile position (one timestep ahead).                                                                       |
| [`getCurrentVelocitySetpoint()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getCurrentVelocitySetpoint%28%29) | `AngularVelocity`       | Current velocity setpoint from the profile.                                                                       |
| [`getNextVelocitySetpoint()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getNextVelocitySetpoint%28%29)    | `AngularVelocity`       | Next velocity setpoint.                                                                                           |
| [`getNextState()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getNextState%28%29)               | `Optional<State>`       | The next profile state, or empty if not yet calculated.                                                           |
| [`getConstraints()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getConstraints%28%29)             | `Optional<Constraints>` | The configured constraints, or empty.                                                                             |
| [`getKv()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getKv%28%29)                      | `AngularVelocity`       | Velocity gain derived from the constraints (`-A/B`). Throws `IllegalStateException` if no constraints are set.    |
| [`getKa()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getKa%28%29)                      | `AngularAcceleration`   | Acceleration gain derived from the constraints (`1/B`). Throws `IllegalStateException` if no constraints are set. |

## PID tuning methods

| Method                                                            | Description                                         |
| ----------------------------------------------------------------- | --------------------------------------------------- |
| [`setTolerance(double tolerance)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#setTolerance%28double%29)                                  | Sets the position tolerance for [`atSetpoint()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#atSetpoint%28%29).     |
| [`getPositionTolerance()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getPositionTolerance%28%29)                                          | Returns the current tolerance.                      |
| [`getP()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getP%28%29), [`setP(double kP)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#setP%28double%29)                                       | Proportional gain.                                  |
| [`getI()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getI%28%29), [`setI(double kI)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#setI%28double%29)                                       | Integral gain.                                      |
| [`getD()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#getD%28%29), [`setD(double kD)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#setD%28double%29)                                       | Derivative gain.                                    |
| [`setConstraints(Constraints constraints)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#setConstraints%28org.wpilib.math.trajectory.ExponentialProfile.Constraints%29)                         | Updates the profile constraints at runtime.         |
| [`enableContinuousInput(double minimumInput, double maximumInput)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ExponentialProfilePIDController.html#enableContinuousInput%28double,double%29) | Enables continuous input (for wrapping mechanisms). |

## Example

```java
ExponentialProfile.Constraints constraints =
    ExponentialProfilePIDController.createArmConstraints(
        Volts.of(12),
        DCMotor.getNEO(1),
        Kilograms.of(2), Meters.of(0.5),
        new MechanismGearing(GearBox.fromTeeth(14, 72))
    );

ExponentialProfilePIDController controller =
    new ExponentialProfilePIDController(0.5, 0.0, 0.0, constraints);
controller.setTolerance(0.05); // radians
```

## Examples

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/ExponentiallyProfiledArmSubsystem.java#L75-L83" %}

{% @github-files/github-code-block url="https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/examples/commands2/simple_robot-2027/src/main/java/first/robot/subsystems/ExponentiallyProfiledElevatorSubsystem.java#L89-L94" %}
