# FeedforwardTest

**Group:** [closed-loop-gains](./)\
**Source:** `vendordep/src/test/java/yams/core/motorcontrollers/FeedforwardTest.java`

Checks that kS, kV, kA and kG give the same voltage on every motor controller, in YAMS units:

* **kS and kG:** volts. An arm's kG is scaled by the cosine of its angle.
* **kV:** volts per mechanism rotation per second.
* **kA:** volts per rotation per second squared (per meter for a linear mechanism).

It also catches a gain sent twice, or left out, when a simulated SPARK follows a profile.

## Setup

* Every test runs on SPARK MAX, SPARK Flex, TalonFX, TalonFXS, Nova and A301, using the shared `ClosedLoopCases` helper. Velocity tests give the Nova a velocity profile, since it applies a feedforward to velocity control there.
* The mechanism has a 1000kg m² moment of inertia and kP, kI and kD are 0, so the voltage is the feedforward alone.
* Voltages are averaged over part of the run, with a tolerance of 5% plus 50 mV.

## Tests

* **`staticGainWithVelocityControl`**: Velocity control at 1 rotation per second with kS = 0.5 applies 0.5V.
* **`staticGainWhileFollowingAProfile`**: Following a slow trapezoidal profile toward 10 rotations with kS = 0.5 applies 0.5V, so kS is applied once.
* **`velocityGainWithVelocityControl`**: Velocity control at 1 rotation per second with kV = 1 applies 1V.
* **`velocityGainWhileFollowingAProfile`**: Following a profile at its 1 rotation per second cruise velocity with kV = 1 applies 1V.
* **`velocityGainWithVelocityControlAndAProfile`**: Velocity control toward 2 rotations per second with kV = 1 and a 1 rotation per second squared limit, with each form of a profile (a SPARK takes no jerk limit, so it only runs the maximum velocity and acceleration form). A profiled setpoint applies 0.6V on average from 0.4s to 0.8s. With a maximum velocity and acceleration, a Nova and an A301 go straight to the setpoint, so they apply 2V.
* **`accelerationGainWhileFollowingAProfile`**: Following a profile while it speeds up at 1 rotation per second squared with kA = 1 applies 1V.
* **`linearVelocityGain`**: With a 0.2m circumference and an `ElevatorFeedforward` kV of 5, velocity control at 0.1m/s applies 0.5V.
* **`elevatorGravity`**: Holding an elevator at 0m with kG = 0.8 applies 0.8V. Runs with and without a trapezoidal profile.
* **`armGravity`**: Holding an arm with kG = 1 applies kG x cos(angle). Runs at 60 and 150 degrees, each with and without a profile.

## Run it

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.core.motorcontrollers.FeedforwardTest"
```
