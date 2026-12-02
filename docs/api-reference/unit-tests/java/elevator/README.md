# elevator

An elevator and its motor controller on every motor controller, with and without motion profiles.

## Test classes

* **[ElevatorTest](elevator-test.md)** (5 tests): an elevator and its motor controller move under duty cycle and height commands, on all six motor controllers with three profile setups. Its measurement setpoint converts to drum rotations.

## Run the group

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.mechs.ElevatorTest"
```
