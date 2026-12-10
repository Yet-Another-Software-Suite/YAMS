# SmartMotorControllerTelemetryConfigTest

**Group:** [other](./)**Source:** `vendordep/src/test/java/yams/core/telemetry/SmartMotorControllerTelemetryConfigTest.java`

Checks the [`SmartMotorControllerTelemetryConfig`](https://javadocs.yassrobotics.com/yams/yams/core/telemetry/SmartMotorControllerTelemetryConfig.html) constructor that takes a `TelemetryVerbosity`. It turns on the same fields as `withTelemetryVerbosity(...)`, so a telemetry config can be written inline.

## Setup

* No motor controller. Each test reads which fields a config turns on.

## Tests

* **`constructorTurnsOnTheSameFieldsAsWithTelemetryVerbosity`**: For each verbosity, `new SmartMotorControllerTelemetryConfig(verbosity)` turns on exactly the fields `new SmartMotorControllerTelemetryConfig().withTelemetryVerbosity(verbosity)` does.
* **`constructorTurnsFieldsOn`**: `HIGH` in the constructor turns fields on, and the constructor without a verbosity leaves them all off.
* **`constructorChainsLikeTheBuilder`**: A config made with `MID` in the constructor takes `withDataLogName(...)` and `withoutNetworkTables()` after it.

## Run it

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.core.telemetry.SmartMotorControllerTelemetryConfigTest"
```
