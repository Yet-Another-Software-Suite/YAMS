# SmartMotorControllerTelemetryConfig

**Package:** `yams.core.telemetry`\
**Javadoc:** [`SmartMotorControllerTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html)

Fine-grained telemetry configuration for a [SmartMotorController](smart-motor-controller.md). Every field is **disabled by default**. Opt-in using [`withTelemetryVerbosity()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withTelemetryVerbosity%28yams.core.telemetry.enums.TelemetryVerbosity%29) for a preset bundle, individual `with*()` methods for specific fields, or both to supplement a preset.

For most use-cases, passing a name and verbosity to [`SmartMotorControllerConfig.withTelemetry(String, TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SmartMotorControllerTelemetryConfig%29) is sufficient. Pass a [`SmartMotorControllerTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html) with [`SmartMotorControllerConfig.withTelemetry(String, SmartMotorControllerTelemetryConfig)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withTelemetry%28java.lang.String,yams.core.telemetry.SmartMotorControllerTelemetryConfig%29); this sets the verbosity to `HIGH`, so live tuning is registered for the motor. Use this class only when you need to override which specific fields are published or to route telemetry to DataLog instead of NetworkTables.

## Constructor

```java
SmartMotorControllerTelemetryConfig()
```

## Verbosity presets

[`withTelemetryVerbosity(TelemetryVerbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withTelemetryVerbosity%28yams.core.telemetry.enums.TelemetryVerbosity%29) enables a cumulative set of fields. Each higher level includes everything from the levels below it.

| Level  | Fields enabled                                                                                                                                                                                                                                        |
| ------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `LOW`  | Setpoint position/velocity, measurement position/velocity/acceleration, mechanism position/velocity/acceleration, rotor position/velocity, external encoder position/velocity, active closed loop slot                                                |
| `MID`  | Everything in LOW, plus: output voltage, stator current, supply current                                                                                                                                                                               |
| `HIGH` | Everything in MID, plus: all boolean status flags, tunable setpoints, PID gains (kP/kI/kD), or the LQR's values with an LQR, feedforward gains (kS/kV/kG/kA), setpoint feedforward force, current limits, ramp rates, limit values, motor temperature |

### LQR fields

With an [LQR](../math/lqr-controller.md) as the closed loop controller, `HIGH` publishes the LQR's values in place of kP, kI and kD. They are tunable, and only appear when the config has an LQR, and only the ones its type uses. They have no named builder method; enable them one by one with [`withCustom(DoubleTelemetryField, true)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField,boolean%29).

| [`DoubleTelemetryField`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetry.DoubleTelemetryField.html) | Key                               | Units                              | Used by       |
| ---------------------- | --------------------------------- | ---------------------------------- | ------------- |
| `LQRQelmsPosition`     | `closedloop/lqr/qelms/position`   | Degrees, or meters for an elevator | Arm, elevator |
| `LQRQelmsVelocity`     | `closedloop/lqr/qelms/velocity`   | RPM, or m/s for an elevator        | All           |
| `LQRRelms`             | `closedloop/lqr/relms`            | Volts                              | All           |
| `LQRModelPosition`     | `closedloop/lqr/model/position`   | Degrees, or meters for an elevator | Arm, elevator |
| `LQRModelVelocity`     | `closedloop/lqr/model/velocity`   | RPM, or m/s for an elevator        | All           |
| `LQREncoderPosition`   | `closedloop/lqr/encoder/position` | Degrees, or meters for an elevator | Arm, elevator |
| `LQREncoderVelocity`   | `closedloop/lqr/encoder/velocity` | RPM                                | Flywheel      |
| `LQRMaxVoltage`        | `closedloop/lqr/maxVoltage`       | Volts                              | All           |

They start at the values in the [`LQRConfig`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html). Live tuning a change rebuilds the LQR from all of them, keeping its state estimate; a value that is not above 0 leaves the LQR as it was, with a warning.

## Builder methods: Output channels

| Method                                                 | Description                                                                                         |
| ------------------------------------------------------ | --------------------------------------------------------------------------------------------------- |
| [`withDataLogName(String dataLogName)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withDataLogName%28java.lang.String%29)                  | Enables DataLog recording; writes all enabled fields to this prefix path (e.g. `"motors/shooter"`). |
| [`withNetworkTables(boolean enabled)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withNetworkTables%28boolean%29)                   | Enables or disables NT4 publishing. Default: `true`.                                                |
| [`withoutNetworkTables()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withoutNetworkTables%28%29)                               | Disables NT4 publishing. Useful during competition matches to reduce CAN/network load.              |
| [`withTelemetryVerbosity(TelemetryVerbosity verbosity)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withTelemetryVerbosity%28yams.core.telemetry.enums.TelemetryVerbosity%29) | Enables a preset bundle of fields (`LOW`, `MID`, or `HIGH`).                                        |

## Builder methods: Boolean fields

Each method enables a single boolean status flag. The flag is automatically suppressed if the motor controller or configuration does not support it.

| Method                      | What it logs                                                   |
| --------------------------- | -------------------------------------------------------------- |
| [`withMechanismLowerLimit()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withMechanismLowerLimit%28%29) | Whether the mechanism is at or past its lower soft limit.      |
| [`withMechanismUpperLimit()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withMechanismUpperLimit%28%29) | Whether the mechanism is at or past its upper soft limit.      |
| [`withTemperatureLimit()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withTemperatureLimit%28%29)    | Whether the motor is in an over-temperature condition.         |
| [`withVelocityControl()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withVelocityControl%28%29)     | Whether velocity closed loop mode is currently active.         |
| [`withElevatorFeedforward()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withElevatorFeedforward%28%29) | Whether an `ElevatorFeedforward` is in use.                    |
| [`withArmFeedforward()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withArmFeedforward%28%29)      | Whether an `ArmFeedforward` is in use.                         |
| [`withSimpleFeedforward()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withSimpleFeedforward%28%29)   | Whether a `SimpleMotorFeedforward` is in use.                  |
| [`withMotionProfile()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withMotionProfile%28%29)       | Whether a trapezoidal or exponential motion profile is active. |

## Builder methods: Numeric fields

Each method enables a single numeric (double) field.

| Method                      | What it logs                                                                                                                                                            |
| --------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`withSetpointPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withSetpointPosition%28%29)    | Current position setpoint in mechanism units (read-only; non-tunable).                                                                                                  |
| [`withSetpointVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withSetpointVelocity%28%29)    | Current velocity setpoint in mechanism units.                                                                                                                           |
| [`withSetpointForce()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withSetpointForce%28%29)       | Feedforward force last supplied to [`setVelocity(velocity, Force)`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html#setVelocity%28org.wpilib.units.measure.AngularVelocity,org.wpilib.units.measure.Force%29), in newtons (read-only; non-tunable; `0` when unset).                                                 |
| [`withClosedLoopPeriod()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withClosedLoopPeriod%28%29)    | How often the closed loop runs, `closedloop/period`, in seconds: 1 ms on the motor controller, or the closed loop control period on the SystemCore. Included at `HIGH`. |
| [`withOutputVoltage()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withOutputVoltage%28%29)       | Motor output voltage (V).                                                                                                                                               |
| [`withStatorCurrent()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withStatorCurrent%28%29)       | Stator (output) current (A).                                                                                                                                            |
| [`withTemperature()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withTemperature%28%29)         | Motor winding temperature (°C).                                                                                                                                         |
| [`withMeasurementPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withMeasurementPosition%28%29) | Linear position from mechanism circumference conversion (m). Only available when `withMechanismCircumference` is set.                                                   |
| [`withMeasurementVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withMeasurementVelocity%28%29) | Linear velocity in m/s. Only available when `withMechanismCircumference` is set.                                                                                        |
| [`withMechanismPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withMechanismPosition%28%29)   | Mechanism angular position (degrees).                                                                                                                                   |
| [`withMechanismVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withMechanismVelocity%28%29)   | Mechanism angular velocity (degrees/s).                                                                                                                                 |
| [`withRotorPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withRotorPosition%28%29)       | Raw rotor position (rotations).                                                                                                                                         |
| [`withRotorVelocity()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withRotorVelocity%28%29)       | Raw rotor velocity (rotations/s).                                                                                                                                       |

## Builder methods: Custom / escape hatch

[`withCustom(...)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField,boolean%29) is an escape hatch for enabling or disabling any [`BooleanTelemetryField`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetry.BooleanTelemetryField.html) or [`DoubleTelemetryField`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetry.DoubleTelemetryField.html) by value, without a dedicated `with*()` method. It's useful for fields that don't have a named builder method, or for bulk enabling/disabling several fields at once with an array. Both enums live on [`SmartMotorControllerTelemetry`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetry.html) (`SmartMotorControllerTelemetry.BooleanTelemetryField`, `SmartMotorControllerTelemetry.DoubleTelemetryField`).

| Method                                                      | Description                                                         |
| ----------------------------------------------------------- | ------------------------------------------------------------------- |
| [`withCustom(BooleanTelemetryField field, boolean value)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField,boolean%29)    | Enables (`true`) or disables (`false`) a single boolean field.      |
| [`withCustom(DoubleTelemetryField field, boolean value)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.DoubleTelemetryField,boolean%29)     | Enables (`true`) or disables (`false`) a single numeric field.      |
| [[[`withCustom(BooleanTelemetryField[] fields, boolean value)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField[],boolean%29)](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField[],boolean%29)](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField[],boolean%29) | Enables or disables every boolean field in the array with one call. |
| [[[`withCustom(DoubleTelemetryField[] fields, boolean value)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.DoubleTelemetryField[],boolean%29)](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.DoubleTelemetryField[],boolean%29)](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.DoubleTelemetryField[],boolean%29)  | Enables or disables every numeric field in the array with one call. |

```java
import yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField;
import yams.core.telemetry.SmartMotorControllerTelemetry.DoubleTelemetryField;

SmartMotorControllerTelemetryConfig telemetryCfg =
    new SmartMotorControllerTelemetryConfig()
        .withTelemetryVerbosity(TelemetryVerbosity.LOW)
        // enable one field that isn't part of LOW
        .withCustom(DoubleTelemetryField.SupplyCurrent, true)
        // disable a batch of fields at once
        .withCustom(new BooleanTelemetryField[]{
            BooleanTelemetryField.MotorInversion,
            BooleanTelemetryField.EncoderInversion
        }, false);
```

## Example

```java
import yams.core.telemetry.SmartMotorControllerTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;

// Start from a MID preset and add individual fields on top
SmartMotorControllerTelemetryConfig telemetryCfg =
    new SmartMotorControllerTelemetryConfig()
        .withTelemetryVerbosity(TelemetryVerbosity.MID)
        .withMechanismPosition()
        .withMechanismVelocity()
        .withTemperature()
        .withArmFeedforward()
        .withDataLogName("motors/shoulder")
        .withoutNetworkTables();   // log-only during matches

// Apply through the motor controller config
SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
    .withTelemetry("ShoulderMotor", telemetryCfg);
```

{% hint style="info" %}
Fields that are not applicable to the current motor controller or configuration are silently suppressed. For example, [`withStatorCurrent()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withStatorCurrent%28%29) is ignored on motor controllers that do not report stator current, and [`withMeasurementPosition()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withMeasurementPosition%28%29) is ignored unless [`withMechanismCircumference()`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html#withMechanismCircumference%28org.wpilib.units.measure.Distance%29) was set on the [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html).
{% endhint %}

{% hint style="info" %}
[`withTelemetryVerbosity()`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withTelemetryVerbosity%28yams.core.telemetry.enums.TelemetryVerbosity%29) is cumulative: calling it multiple times or combining it with individual field methods results in the union of all requested fields.
{% endhint %}

{% hint style="warning" %}
[`withCustom(...)`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html#withCustom%28yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField,boolean%29) is currently Java-only; the C++ port does not yet expose a `WithCustom(...)` escape hatch.
{% endhint %}

## Related pages

* [SmartMotorController](smart-motor-controller.md)
* [SmartMotorControllerConfig](smart-motor-controller-config.md)
* [SmartMotorControllerTelemetryConfig (C++)](../../c++-reference/motor-controllers/smart-motor-controller-telemetry-config.md)
