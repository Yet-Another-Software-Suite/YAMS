# zero-offsets

The external encoder zero offset on every absolute encoder, and how it moves the wrapping range.

## Test classes

* **[ZeroOffsetTest](zero-offset-test.md)** (3 tests): the external encoder zero offset:
  * reaches each absolute encoder, and is applied once and the right way round
  * a negative offset is stored as the same angle within one rotation
  * a SPARK, Nova or A301 without an absolute encoder rejects the offset, while a Talon ignores it
* **[ZeroOffsetWrappingTest](zero-offset-wrapping-test.md)** (1 test): Checks that the wrapping range moves with the zero offset on every absolute encoder, across 40 cases.

## Run the group

From the `vendordep` folder:

```bash
./gradlew test --tests "yams.core.motorcontrollers.ZeroOffsetTest" \
  --tests "yams.core.motorcontrollers.ZeroOffsetWrappingTest"
```
