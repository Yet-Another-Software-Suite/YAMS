# ADRCController

**Package:** `yams.core.math`\
**Javadoc:** [`ADRCController`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html)

[`ADRCController`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html) is an active disturbance rejection controller, written by FRC Team 8331. It treats every effect its model leaves out (friction, gravity, back-EMF, a low battery, an outside load) as one total disturbance, estimates it every step with an extended state observer, and cancels it. So it needs very little model knowledge: the system order and an approximate input gain, `b0`.

Most teams don't construct one: they describe it with an [`ADRCConfig`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCConfig.html), pass that to [`SmartMotorControllerConfig.withADRCController(...)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withADRCController%28yams.core.math.ADRCConfig%29), and the motor controller builds and runs it. Construct one yourself to run it in your own loop, like a WPILib `PIDController`. [ADRC controllers](https://yams.yassrobotics.com/documentation/understanding/adrc-controllers) explains how it works, and [ADRCConfig](https://yams.yassrobotics.com/documentation/reference/editor/adrc-config) lists every setting.

```java
ADRCController adrc = new ADRCController(new ADRCConfig()
    .withSystemOrder(SystemOrder.FIRST)
    .withSettlingTime(Seconds.of(0.2)));
// b0, used while the config leaves it unset, and the control period.
adrc.initialize(b0, Milliseconds.of(20));

// Every loop: clamp the output, and tell the observer what was applied last loop.
double volts = MathUtil.clamp(adrc.calculate(measurement, setpoint, appliedVoltage), -12, 12);
```

The controller does not limit or ramp its output. Clamp it to what the motor can apply, ramp it with a WPILib `SlewRateLimiter` if it needs one, and pass the voltage it really applied to `calculate`, so the observer does not mistake the clamp for a disturbance.

The plant order is 1 for a velocity loop (a flywheel), 2 for a position loop (an arm or elevator), and 3 or 4 for a mechanism whose measurement sits further behind the input. The observer is one order higher, and its last state is the disturbance estimate. The gains come from one closed-loop bandwidth, set by the config's settling time, and the observer's bandwidth is four times it.

## Constructor

```java
ADRCController(ADRCConfig config)
```

| Name     | Type         | Description                                                                         |
| -------- | ------------ | ----------------------------------------------------------------------------------- |
| `config` | [`ADRCConfig`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCConfig.html) | The config the controller reads every setting and gain from. Sets the plant order. |

Throws `IllegalArgumentException` if the config has no system order.

The controller keeps only its running state: the observer's estimate, its last outputs and the tracking differentiator. It reads everything else from the config, including the gains, which the config works out again when its settling time, bandwidth scale or `b0` changes. So a live tuned value takes effect on the next step. The system order, input delay and tracking differentiator are fixed by `initialize`.

## Setup

| Method                                | Returns | Description                                                                                                                                                                                                                          |
| ------------------------------------- | ------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [`initialize(double b0, Time period)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#initialize%28double,org.wpilib.units.measure.Time%29)  | `void`  | Gives the config the `b0` to use while it leaves `b0` unset, and the control period, works out the gains, and starts the observer and output at zero. Call it before the first step. Throws `IllegalArgumentException` if a value is not finite and positive, or the tracking differentiator cannot run at this period. |
| [`isInitialized()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#isInitialized%28%29)                     | `boolean` | Whether `initialize` has completed.                                                                                                                                                                                                |

Every method below throws `IllegalStateException` if the controller has not been initialized.

## Running a step

| Method                                                                         | Returns  | Description                                                                                                                                                                                                                                                                                       |
| ------------------------------------------------------------------------------ | -------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`calculate(double measurement, double setpoint)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#calculate%28double,double%29)                               | `double` | One control step. Returns the output, in the units of `b0`'s input, usually volts.                                                                                                                                                                                                              |
| [`calculate(double measurement, double setpoint, double appliedOutput)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#calculate%28double,double,double%29)         | `double` | One step, telling the observer what the actuator applied since the last one, such as the motor controller's measured voltage. A current limit, a low battery or a clamp can apply less than was asked for, and without this the observer takes the shortfall for a disturbance and winds up. A non-finite `appliedOutput` is ignored. |
| [`calculate(double measurement, Reference now, Reference next, double appliedOutput)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#calculate%28double,yams.core.math.ADRCController.Reference,yams.core.math.ADRCController.Reference,double%29) | `double` | One step on a moving setpoint, such as a motion profile's: the setpoint now and one control period from now. The controller follows the setpoint now and feeds forward how it moves over the period. See [ADRC and motion profiles](https://yams.yassrobotics.com/documentation/understanding/adrc-controllers/adrc-motion-profiles). |
| [[[`step(double reference, double output, double[] refDerivatives)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#step%28double,double,double[]%29)](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#step%28double,double,double[]%29)](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#step%28double,double,double[]%29)              | `double` | The step the `calculate` overloads run, with the reference's derivatives given directly. `refDerivatives` may be `null`, and only its first [`getSystemOrder()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getSystemOrder%28%29) entries are used. [`calculate(measurement, setpoint)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#calculate%28double,double%29) is [`step(setpoint, measurement, null)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#step%28double,double,double[]%29).                                     |

### `ADRCController.Reference`

```java
record Reference(double value, double rate)
static Reference still(double value)
```

A setpoint and how fast it is changing, in the loop's units and units per second: a position and its velocity, or for a velocity loop, a velocity and its acceleration. [`Reference.still(value)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.Reference.html#still%28double%29) is a setpoint standing still. When the config turns on a tracking differentiator, it replaces the rates with its own.

## Resetting

| Method                                    | Returns | Description                                                                                                                                                                                                 |
| ----------------------------------------- | ------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`reset(double measurement)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#reset%28double%29)               | `void`  | Starts the observer at a measurement, so enabling the controller does not look like a step from zero. The other states, the disturbance estimate and the output history start at zero. Throws `IllegalArgumentException` if `measurement` is not finite. |
| [[[`reset(double[] xhatInit, double uInit)`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#reset%28double[],double%29)](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#reset%28double[],double%29)](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#reset%28double[],double%29)  | `void`  | Starts the observer at a full state, `getSystemOrder() + 1` long, or at zero for `null`, and the output history at `uInit`. Throws `IllegalArgumentException` if `xhatInit` has the wrong length or `uInit` is not finite. |

The tracking differentiator, when on, starts at the measurement, or `xhatInit[0]`.

## Getters

| Method                         | Returns                            | Description                                                                                          |
| ------------------------------ | ---------------------------------- | ---------------------------------------------------------------------------------------------------- |
| [`getEstimatedDisturbance()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getEstimatedDisturbance%28%29)    | `double`                           | The estimated total disturbance. Divide by [`getB0()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getB0%28%29) to see it as an equivalent output, in volts.    |
| [`getEstimatedStates()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getEstimatedStates%28%29)         | `double[]`                         | The observer's estimates: the measurement, its derivatives, then the disturbance.                    |
| [`getLastOutput()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getLastOutput%28%29)              | `double`                           | The most recent output.                                                                              |
| [`getB0()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getB0%28%29)                      | `double`                           | The input gain the gains were worked out with: the config's, or the one given to `initialize`.       |
| [`getBandwidth()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getBandwidth%28%29)               | `double`                           | The closed-loop bandwidth the settling time and bandwidth scale give, in radians per second.         |
| [`getObserverBandwidth()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getObserverBandwidth%28%29)       | `double`                           | The observer bandwidth, four times the closed-loop bandwidth.                                        |
| [`getSettlingTime()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getSettlingTime%28%29)            | `Time`                             | The config's closed-loop settling time.                                                              |
| [`getBandwidthScale()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getBandwidthScale%28%29)          | `double`                           | The config's closed-loop bandwidth scale.                                                            |
| [`getTrackingDifferentiator()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getTrackingDifferentiator%28%29)  | `Optional<TrackingDifferentiator>` | The tracking differentiator the reference is smoothed with, if on.                                   |
| [`getSystemOrder()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getSystemOrder%28%29)             | `int`                              | The plant order, including the one a position loop chose.                                            |
| [`getControllerOrder()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getControllerOrder%28%29)         | `int`                              | The observer order, one more than the plant order.                                                   |
| [`getConfig()`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCController.html#getConfig%28%29)                  | [`ADRCConfig`](https://javadocs.yassrobotics.com/yams/yams/core/math/ADRCConfig.html)                       | The config the controller reads its settings and gains from.                                         |

## See also

* [ADRC controllers](https://yams.yassrobotics.com/documentation/understanding/adrc-controllers)
* [How do I use ADRC instead of PID?](https://yams.yassrobotics.com/documentation/how-to-tuning/how-do-i-use-adrc)
* [ADRCConfig](https://yams.yassrobotics.com/documentation/reference/editor/adrc-config)
* [LQRController](lqr-controller.md)
