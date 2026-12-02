# arm

An arm and its motor controller on every motor controller, with and without motion profiles.

## Test classes

* **[ArmTest](arm-test.md)** (5 tests): an arm and its motor controller move under duty cycle and position commands, on all six motor controllers with three profile setups. An arm has no measurement setpoint.

## Run the group

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.mechs.ArmTest"
```
