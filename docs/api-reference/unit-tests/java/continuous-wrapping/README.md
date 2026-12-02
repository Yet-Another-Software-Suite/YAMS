# continuous-wrapping

Every motor controller, closed loop controller and attached encoder crossing the continuous wrapping point.

## Test classes

* **[ContinuousWrappingTest](continuous-wrapping-test.md)** (9 tests): how continuous wrapping picks the nearest setpoint, and how it sets each SPARK's onboard wrapping range. Every motor controller and encoder, under every closed loop controller, crosses the wrapping point the short way in simulation.

## Run the group

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.core.motorcontrollers.ContinuousWrappingTest"
```
