# SparkWrapper

**Package:** `yams.core.motorcontrollers.local`\
**Extends:** [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html)\
**Javadoc:** [`SparkWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/SparkWrapper.html)

[`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html) implementation for REV SPARK MAX and SPARK FLEX controllers.

## Constructor

```java
SparkWrapper(SparkBase spark, DCMotor motor, SmartMotorControllerConfig<?> config)
```

`SparkBase` accepts `SparkMax` or `SparkFlex`. `config` is the [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html) from `yams.commands2.config` or `yams.commands3.config`. A vendor config passed with `withVendorConfig` must be a `SparkMaxConfig` for a `SparkMax` and a `SparkFlexConfig` for a `SparkFlex`.

## Supported hardware

| Hardware                    | `DCMotor` Model           |
| --------------------------- | ------------------------- |
| `SparkMax` with NEO         | `DCMotor.getNEO(1)`       |
| `SparkMax` with NEO 550     | `DCMotor.getNeo550(1)`    |
| `SparkFlex` with NEO Vortex | `DCMotor.getNeoVortex(1)` |

## Example

A typical use:

```java
SmartMotorControllerConfig config = new SmartMotorControllerConfig(this)
    .withMotorInverted(false)
    .withStatorCurrentLimit(Amps.of(40))
    .withClosedLoopController(0.2, 0.0, 0.0)
    .withWrapping(Rotations.of(-0.5), Rotations.of(0.5)); // the absolute encoder reads [-0.5, 0.5)

SmartMotorController motor = new SparkWrapper(
    new SparkMax(CANPort.CAN_S0, 3, MotorType.kBrushless),
    DCMotor.getNEO(1),
    config
);
```

## SPARK-specific notes

**Absolute encoder wrapping range.** Set where an absolute external encoder's reading wraps with [`withWrapping(min, max)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withWrapping%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29), or [`withContinuousWrapping(min, max)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withContinuousWrapping%28org.wpilib.units.measure.Angle,org.wpilib.units.measure.Angle%29) to also have the closed loop take the shortest path (see [Wrapping](smart-motor-controller-config.md#wrapping)). Without either, the encoder reads `[0, 1)`.

* `SparkAbsoluteEncoder`: any one rotation from `[-1, 0)` to `[0, 1)`, such as `Rotations.of(-0.5)` to `Rotations.of(0.5)`. YAMS sets REVLib's range offset to the middle of the range, `(min + max) / 2`.
* `DetachedEncoder`: `[-0.5, 0.5)` (zero centered) or `[0, 1)`.

Any other range throws [`SmartMotorControllerConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SmartMotorControllerConfigurationException.html). Whenever wrapping is set, the SPARK's `positionWrappingInputRange` is the wrapping range; `positionWrappingEnabled` is only turned on by `withContinuousWrapping`.

{% hint style="info" %}
Set the wrapping range when the mechanism must read across the point where `[0, 1)` wraps, such as an arm that works on both sides of zero. Without it, the encoder jumps from 1 to 0 rotations there.
{% endhint %}

**Supported external encoders:**

* the SPARK's absolute encoder (`SparkAbsoluteEncoder`)
* the SPARK MAX alternate encoder
* the SPARK Flex external encoder (quadrature, with counts per revolution from the vendor config)
* an encoder the SPARK reads over CAN (a REVLib `DetachedEncoder`)

{% hint style="warning" %}
**Simulation only:** a SPARK can't run a PID or trapezoidal profile on a `DetachedEncoder` yet, as REVLib doesn't simulate the encoder in Java. YAMS throws an `UnsupportedOperationException`. See [#365](https://github.com/Yet-Another-Software-Suite/YAMS/issues/365).

Until then, use `.withUseExternalFeedbackEncoder(RobotBase.isReal())`. The simulated SPARK then uses the motor's own encoder.

In simulation, the angle you read from a `DetachedEncoder` comes from YAMS, not the encoder. An alert says so.
{% endhint %}

**Configuration persistence.** YAMS applies the SPARK configuration on construction using `SparkBase.configure()`. Safe parameters are reset first when [`withResetPreviousConfig(true)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withResetPreviousConfig%28boolean%29) (the default). Settings are burned to flash with `PersistMode.kPersistParameters` only while the robot is disabled; configuration changes made while enabled are not persisted.

**Current limits.** `withStatorCurrentLimit` sets the SPARK's smart current limit. On a brushless motor, YAMS turns off the SPARK's secondary current limit, so set a stator current limit on every motor. To keep the secondary limit, call `secondaryCurrentLimit` on the config you pass to `withVendorConfig`.

**NEO 550 safety.** [`checkConfigSafety()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#checkConfigSafety%28%29) throws [`SmartMotorControllerConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SmartMotorControllerConfigurationException.html) if no stator current limit is set for a NEO 550, or if the limit exceeds 40A.

**MAXMotion.** When a trapezoidal profile is configured and the onboard SPARK closed loop controller is used, YAMS translates the profile to MAXMotion position and velocity control. When the closed loop runs on the SystemCore instead (for example with an exponential profile or an [LQR controller](../math/lqr-controller.md)), YAMS raises a `closed loop controller is running on the SystemCore` alert.

MAXMotion has no jerk limit, so `withTrapezoidalProfile(maxAcceleration, maxJerk)` throws `SmartMotorControllerConfigurationException` unless an LQR or ADRC is used.

**Simulation.** Uses `DCMotorSim` with the configured moment of inertia. The simulated SPARK closes its loop every 1ms (1 kHz), like the real SPARK, stepping through each `withSimulationPeriod` period. Because REVLib's MAXMotion simulation does not follow the profile, YAMS runs the trapezoidal profile in [`simIterate()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/SparkWrapper.html#simIterate%28%29) and has the simulated SPARK hold each point with position control. The [`SimSupplier`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SimSupplier.html) can be replaced at runtime through `setSimSupplier`.

## See also

* [SmartMotorController](smart-motor-controller.md)
* [SmartMotorControllerConfig](smart-motor-controller-config.md)
* [NovaWrapper](nova-wrapper.md)
* [A301Wrapper](a301-wrapper.md)
* [TalonFXWrapper](talonfx-wrapper.md)
