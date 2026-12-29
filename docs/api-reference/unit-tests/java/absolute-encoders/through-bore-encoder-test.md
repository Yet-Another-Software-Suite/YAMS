# ThroughBoreEncoderTest

**Group:** [absolute-encoders](./)\
**Source:** `vendordep/src/test/java/yams/core/motorcontrollers/ThroughBoreEncoderTest.java`

Checks a REV Through Bore Encoder on a [`SparkWrapper`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/local/SparkWrapper.html) around a SPARK MAX and a SPARK Flex, in each way it can be connected. The SPARK and the encoder must be configured from the [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html), and in simulation the encoder must read the mechanism. Continuous wrapping with each connection is covered by [ContinuousWrappingTest](../continuous-wrapping/continuous-wrapping-test.md).

## Setup

* The three connections are:
  * **absolute:** the duty cycle output, on the SPARK's absolute encoder input
  * **quadrature:** on the SPARK MAX's alternate encoder or the SPARK Flex's external encoder input, using REVLib's Through Bore preset
  * **CAN:** a REVLib `DetachedEncoder`. The test uses a MAXSpline Encoder, REVLib's only detached encoder model.
* The absolute and CAN connections use continuous wrapping over -0.5 to 0.5 rotations.
* The parameterized cases cover SPARK MAX and SPARK Flex, each connection, with the SPARK closing its loop on the encoder ("feedback") or only reading it ("reporting"): 12 cases in all. A simulated SPARK does not support CAN feedback, which is 2 of them.
* The encoder is on the mechanism 1:1, behind 12:1 gearing, with a PID of kP 8.

## Tests

* **`detachedEncoderFeedbackIsUnsupportedInSimulation`**: A SPARK closing its loop on the encoder over CAN throws an `UnsupportedOperationException` in simulation, as REVLib does not simulate the encoder in Java yet ([#365](https://github.com/Yet-Another-Software-Suite/YAMS/issues/365)). 2 cases.
* **`configuresTheSparkAndTheEncoder`**: runs on the other 10 cases.
  * The SPARK's closed loop sensor is the primary encoder when reporting, and the absolute, or alternate or external, encoder when used for feedback.
  * **Absolute** sets the range offset to 0, and to 0.5 after applying wrapping over 0 to 1 rotation.
  * **Quadrature** has 8192 counts per revolution.
  * **CAN** is zero centered (but not after applying wrapping over 0 to 1 rotation).
* **`readsTheMechanism`**: In simulation, after 2 seconds of driving to 100°, the simulated mechanism, the mechanism reading, and the Through Bore Encoder reading are all within 5° of 100°. Runs on the same 10 cases.
* **`quadratureEncoderHasNoZeroOffset`**: A quadrature Through Bore Encoder used for feedback with a 30° zero offset throws [`SmartMotorControllerConfigurationException`](https://javadocs.yassrobotics.com/yams/yams/core/exceptions/SmartMotorControllerConfigurationException.html). Runs on SPARK MAX and SPARK Flex.

## Run it

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.core.motorcontrollers.ThroughBoreEncoderTest"
```
