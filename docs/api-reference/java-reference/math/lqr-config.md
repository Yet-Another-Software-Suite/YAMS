# LQRConfig

**Package:** `yams.core.math`\
**Javadoc:** [`LQRConfig`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html)

[`LQRConfig`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html) is a builder for `LinearSystemLoop` objects used by [`LQRController`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRController.html). It encapsulates the linear system model, Kalman filter, and LQR regulator into a single configurable object.

## Enum: [`LQRType`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.LQRType.html)

| Value      | Description                                |
| ---------- | ------------------------------------------ |
| `FLYWHEEL` | Single-state system (angular velocity)     |
| `ARM`      | Two-state system (angle, angular velocity) |
| `ELEVATOR` | Two-state system (position, velocity)      |

## Constructor

```java
LQRConfig(DCMotor motor, MechanismGearing gearing, MomentOfInertia moi)
```

All builder methods return the [`LQRConfig`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html) object for chaining.

## Builder methods

| Method                                                                                                                                                                                              | Parameters                 | Description                                                                      |
| --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------- | -------------------------------------------------------------------------------- |
| [`withRelms(Voltage relms)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withRelms%28org.wpilib.units.measure.Voltage%29)                                                                                                                                                                          | `relms`                    | Control effort cost. Higher values penalize voltage usage more.                  |
| [`withControlEffort(Voltage effort)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withControlEffort%28org.wpilib.units.measure.Voltage%29)                                                                                                                                                                 | `effort`                   | Alias for `withRelms`.                                                           |
| [`withMaxVoltage(Voltage voltage)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withMaxVoltage%28org.wpilib.units.measure.Voltage%29)                                                                                                                                                                   | `voltage`                  | Saturates the LQR output at this voltage.                                        |
| [`withMeasurementDelay(Time delay)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withMeasurementDelay%28org.wpilib.units.measure.Time%29)                                                                                                                                                                  | `delay`                    | Compensates for sensor latency.                                                  |
| [`withAggressiveness(double aggressiveness)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withAggressiveness%28double%29)                                                                                                                                                         | `aggressiveness`: 1 to 100 | Higher values make the controller more responsive (and potentially less stable). |
| [`withFlyWheel(AngularVelocity qelms, AngularVelocity modelTrust, AngularVelocity encoderTrust)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withFlyWheel%28org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.AngularVelocity%29)                                                                                                     | N/A                        | Configures state cost, model noise, and encoder noise for flywheel systems.      |
| [`withElevator(Distance qelmsPosition, LinearVelocity qelmsVelocity, Distance modelPositionTrust, LinearVelocity modelVelocityTrust, Distance encoderPositionTrust, Mass mass, Distance drumRadius)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withElevator%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.LinearVelocity,org.wpilib.units.measure.Distance,org.wpilib.units.measure.LinearVelocity,org.wpilib.units.measure.Distance,org.wpilib.units.measure.Mass,org.wpilib.units.measure.Distance%29) | N/A                        | Full elevator configuration with state costs and noise parameters.               |
| [`withArm(Angle qelmsPosition, AngularVelocity qelmsVelocity, Angle modelPositionTrust, AngularVelocity modelVelocityTrust, Angle encoderPositionTrust)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withArm%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.Angle,org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.Angle%29)                                             | N/A                        | Arm configuration with state costs and noise parameters.                         |

### Setting the values on their own

These replace the values `withFlyWheel`, `withArm` or `withElevator` set, so call them after it. They take SI units, as the getters below return them: rad/s for a flywheel, rad and rad/s for an arm, m and m/s for an elevator. Live tuning uses them to change one LQR value at a time.

| Method                                  | Parameters                                                 | Description                                                                                 |
| --------------------------------------- | ---------------------------------------------------------- | ------------------------------------------------------------------------------------------- |
| [`withQelms(double... qelms)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withQelms%28double...%29)            | One per modeled state: velocity, or position then velocity | State error tolerances.                                                                     |
| [`withModelStdDevs(double... stdDevs)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withModelStdDevs%28double...%29)   | One per modeled state                                      | The model's standard deviations.                                                            |
| [`withEncoderStdDevs(double... stdDevs)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#withEncoderStdDevs%28double...%29) | One                                                        | The encoder's standard deviation: velocity for a flywheel, position for an arm or elevator. |

Each throws an `IllegalArgumentException` if the number of values does not match the mechanism type or a value is not above 0, and a `NoSuchElementException` if no mechanism type has been configured yet.

{% hint style="info" %}
The qelms parameters ("Q elements") define how much you care about state error. Smaller qelms values mean the controller tolerates more error but uses less voltage. The rElms ("R elements") penalize control effort: larger values produce gentler outputs.
{% endhint %}

## Getters

| Method                                                          | Returns                             | Description                                                       |
| --------------------------------------------------------------- | ----------------------------------- | ----------------------------------------------------------------- |
| [`getType()`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getType%28%29)                                                     | [`LQRType`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.LQRType.html)                           | The configured mechanism type.                                    |
| [`getPeriod()`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getPeriod%28%29)                                                   | `Time`                              | The control loop period.                                          |
| [`getQelms()`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getQelms%28%29)                                                    | `double[]`                          | A copy of the state error tolerances, in SI units.                |
| [`getModelStdDevs()`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getModelStdDevs%28%29)                                             | `double[]`                          | A copy of the model's standard deviations, in SI units.           |
| [`getEncoderStdDevs()`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getEncoderStdDevs%28%29)                                           | `double[]`                          | A copy of the encoder's standard deviation, in SI units.          |
| [`getRelms()`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getRelms%28%29)                                                    | `Voltage`                           | The control effort tolerance.                                     |
| [`getMaxVoltage()`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getMaxVoltage%28%29)                                               | `Voltage`                           | The most voltage the loop outputs.                                |
| [`getSystem()`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getSystem%28%29)                                                   | `LinearSystem<?, ?, ?>`             | The computed linear system model.                                 |
| [`getKalmanFilter(LinearSystem<?, ?, ?> plant)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getKalmanFilter%28org.wpilib.math.system.LinearSystem%29)                  | `KalmanFilter<?, ?, ?>`             | Constructs and returns the Kalman observer.                       |
| [`getRegulator(LinearSystem<?, ?, ?> plant)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getRegulator%28org.wpilib.math.system.LinearSystem%29)                     | `LinearQuadraticRegulator<?, ?, ?>` | Constructs and returns the LQR regulator.                         |
| [`getLoop()`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getLoop%28%29)                                                     | `LinearSystemLoop<?, ?, ?>`         | Constructs and returns the full system loop (convenience method). |
| [`getLoop(LinearSystem, LinearQuadraticRegulator, KalmanFilter)`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html#getLoop%28org.wpilib.math.system.LinearSystem,org.wpilib.math.controller.LinearQuadraticRegulator,org.wpilib.math.estimator.KalmanFilter%29) | `LinearSystemLoop<?, ?, ?>`         | Constructs the loop from individually-provided components.        |

## See also

* [LQRController](lqr-controller.md)
* [C++ LQRConfig](../../c++-reference/math/lqr-config.md)
