# FeedforwardProfileTest

**Group:** [closed-loop-profiles](./)\
**Source:** `vendordep/src/test/java/yams/core/motorcontrollers/FeedforwardProfileTest.java`

Checks that every motor controller follows a trapezoidal profile from each closed loop slot, given the same gains in YAMS units. Each feedforward is worked out from the simulated physics, so a feedforward in the right units keeps the mechanism on the profile with little left for kP to fix.

## Setup

* Uses the shared `ClosedLoopCases` helper: every slot of SPARK MAX, SPARK Flex, TalonFX, TalonFXS, Nova and A301.
* The slots that are not selected get four times the gains, so running another slot's gains, or a gain in the wrong units, pulls the mechanism off the profile.
* Each move holds the start for half a second, then runs for the profile's length plus one second. The mechanism must stay within four loops of travel at cruise velocity of the profile, and end within half that of the goal.
* The simulated battery is reset to 12V.

## Tests

* **`rotaryFollowsProfile`**: A rotating mechanism with no gravity (0.1kg m², `SimpleMotorFeedforward`, kP = 10) follows a 1 rotation per second, 4 rotations per second squared profile from 0 to 1.5 rotations.
* **`armFollowsProfile`**: an arm under gravity in a `SingleJointedArmSim` follows a profile from -30 to 90 degrees. The arm is 0.1kg m² and 0.5m long, with `ArmFeedforward` and kP = 10. The profile is 0.5 rotations per second and 2 rotations per second squared.
* **`elevatorFollowsProfile`**: A 10kg elevator with a 0.02m drum (`ElevatorFeedforward`, kP = 40) in an `ElevatorSim` follows a 0.4m/s, 1m/s² profile from 0.1m to 0.6m. Skipped for the A301, whose motor cannot lift it at that speed.

## Run it

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.core.motorcontrollers.FeedforwardProfileTest"
```
