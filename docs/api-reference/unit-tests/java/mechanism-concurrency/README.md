# mechanism-concurrency

Every mechanism's `simIterate()` on a `Notifier` while the robot loop runs `updateTelemetry()`: none lock up.

## Test classes

| Test class                                                   | Tests | What it checks                                                                                                                                                    |
| ------------------------------------------------------------ | ----- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [MechanismConcurrencyTest](mechanism-concurrency-test.md)     | 6     | Checks that an arm, elevator, pivot, flywheel, double jointed arm and differential mechanism never lock up with their simulation stepped from a 1 ms `Notifier`. |

## Run the group

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.mechs.MechanismConcurrencyTest"
```
