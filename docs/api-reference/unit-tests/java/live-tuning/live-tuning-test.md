# LiveTuningTest

**Group:** [live-tuning](./)\
**Source:** `vendordep/src/test/java/yams/core/motorcontrollers/LiveTuningTest.java`

Checks live tuning on every motor controller wrapper and every tunable closed loop controller, for rotating and linear mechanisms. The tuning table must show the config's values, and values you enter there must be applied as given: the config holds them exactly, and the motor controller holds them in its own units.

## Setup

* Runs over SPARK MAX, SPARK Flex, TalonFX, TalonFXS, Nova and A301, each with PID, a trapezoidal profile and an exponential profile, each rotating and linear (36 cases).
* Each config has a 12:1 gearing, kP = 1.5, kI = 0.25, kD = 0.125 and a `SimpleMotorFeedforward(0.2, 0.75, 0.05)`. Linear cases add a 0.2 m circumference and a linear closed loop controller.
* Each device is reset to factory defaults before it is closed, since simulated devices keep their config for the rest of the run.

## Tests

* **`tuningUsesTheConfigsValues`**:
  * The tuning table shows the config's PID and feedforward gains, plus the profile's values:
    * a trapezoidal profile's max velocity and acceleration, in RPM and RPM per second (or m/s and m/s²)
    * an exponential profile's kV, kA and max input
  * After new values are entered and `applyTuningValues()` runs, the config holds exactly the new gains and profile values.
  * The device's kP is the entered kP in its own units:
    * on a SPARK, divided by 12 x the gear ratio
    * on a Talon, as given, converted from per meter to per rotation when linear
    * on the Nova and A301, as given, since their loop runs on the SystemCore

## Run it

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.core.motorcontrollers.LiveTuningTest"
```
