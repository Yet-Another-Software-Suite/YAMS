# MechanismConcurrencyTest

**Group:** [mechanism-concurrency](./)\
**Source:** `vendordep/src/test/java/yams/mechs/MechanismConcurrencyTest.java`

Checks that every mechanism's `simIterate()` can run from a `Notifier` stepping the simulation every millisecond, as a robot's simulation can, while the robot loop uses the mechanism. Each mechanism's `simIterate()` and `updateTelemetry()` hold the mechanism's lock. Without this test, a change that made them wait on each other the wrong way could hang a robot's simulation.

## Setup

* Each mechanism runs on SPARK MAXes with NEOs, open loop, on a 10:1 gearbox with 2 kg at 0.5 m, a 40 A stator limit and brake mode.
* A `Notifier` runs the mechanism's `simIterate()` every 1 ms. Meanwhile the robot loop runs 300 times: it sets each motor's duty cycle, alternating between 0.2 and -0.2, reads its position and velocity, runs `updateTelemetry()` and reads the mechanism's pose.
* Each test fails if the loop takes over 30 s, if the JVM finds deadlocked threads, if either thread throws, or if the `Notifier` never stepped.

## Tests

| Test                                 | What it checks                                                                                     |
| ------------------------------------ | -------------------------------------------------------------------------------------------------- |
| `armNeverLocksUp`                    | An [`Arm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Arm.html), 0.5 m long, with hard limits at -100° and 100°.  |
| `elevatorNeverLocksUp`               | An [`Elevator`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Elevator.html) up to 3 m, with a 16 lb carriage.          |
| `pivotNeverLocksUp`                  | A [`Pivot`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/Pivot.html) with hard limits at -100° and 150°.              |
| `flyWheelNeverLocksUp`               | A 4 inch [`FlyWheel`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/velocity/FlyWheel.html).                                     |
| `doubleJointedArmNeverLocksUp`       | A [`DoubleJointedArm`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DoubleJointedArm.html) with a 0.6 m lower arm and a 0.4 m upper arm, both motors driven. |
| `differentialMechanismNeverLocksUp`  | A 14 inch [`DifferentialMechanism`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/positional/DifferentialMechanism.html), both motors driven.                |

## Run it

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.mechs.MechanismConcurrencyTest"
```
