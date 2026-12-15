# LQRControllerTest

**Group:** [other](./)\
**Source:** `vendordep/src/test/native/cpp/LQRControllerTest.cpp`\
**Tags:** `[LQRConfig]`, `[LQRController]`

Checks [`LQRConfig`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRConfig.html) and [`LQRController`](https://javadocs.yassrobotics.com/yams/yams/core/math/LQRController.html), the linear quadratic regulator YAMS can use as a closed loop controller. The tests check the config's accessors and that the controller's output points the right way and stays within the voltage limit. No hardware or simulation is used.

## Setup

* Three configs, each on one NEO: a flywheel (MOI 0.00233kg·m², 1:1), an arm (MOI 0.5kg·m², 50:1) and an elevator (5kg, 0.0254m drum radius, 10:1). Each sets its Q and R elements and its state and measurement standard deviations.

## Tests

* **`LQRConfig.FlywheelSystemSetsType`**: `WithFlywheelSystem` makes the type `FLYWHEEL`.
* **`LQRConfig.ArmSystemSetsType`**: `WithArmSystem` makes the type `ARM`.
* **`LQRConfig.ElevatorSystemSetsType`**: `WithElevatorSystem` makes the type `ELEVATOR`.
* **`LQRConfig.DefaultPeriodIs20ms`**: The default period is 20ms.
* **`LQRConfig.WithPeriodStored`**: `WithPeriod(10 ms)` sets the period to 10ms.
* **`LQRConfig.DefaultMaxVoltageIs12V`**: The default maximum voltage is 12V.
* **`LQRConfig.WithMaxVoltageStored`**: `WithMaxVoltage(9 V)` sets the maximum voltage to 9V.
* **`LQRConfig.FlywheelGetLoopIsLoop1`**: A flywheel config's `GetLoop()` holds a one state loop.
* **`LQRConfig.ArmGetLoopIsLoop2`**: An arm config's `GetLoop()` holds a two state loop.
* **`LQRConfig.ElevatorGetLoopIsLoop2`**: An elevator config's `GetLoop()` holds a two state loop.
* **`LQRController.FlywheelGetType`**: A controller built from a flywheel config reports `FLYWHEEL`.
* **`LQRController.ArmGetType`**: A controller built from an arm config reports `ARM`.
* **`LQRController.ElevatorGetType`**: A controller built from an elevator config reports `ELEVATOR`.
* **`LQRController.GetConfigIsPresent`**: `GetConfig()` returns a config.
* **`LQRController.GetConfigPreservesType`**: The config `GetConfig()` returns keeps the `ARM` type.
* **`LQRController.Flywheel_BelowSetpoint_PositiveOutput`**: At 0rad/s with a 200rad/s setpoint, the output is positive.
* **`LQRController.Flywheel_AboveSetpoint_NegativeOutput`**: After a few loops at 300rad/s, a 100rad/s setpoint gives a negative output.
* **`LQRController.Flywheel_ClampedToMaxVoltage`**: A huge setpoint gives at most 12V.
* **`LQRController.Flywheel_OutputIsFinite`**: The output for a 100rad/s setpoint is a finite number.
* **`LQRController.Flywheel_ResetToSetpoint_ReducesOutput`**: A controller reset to the 100rad/s setpoint gives a smaller output than one that starts from 0.
* **`LQRController.Arm_BelowSetpoint_PositiveOutput`**: At 0rad with a 1rad setpoint, the output is positive.
* **`LQRController.Arm_AboveSetpoint_NegativeOutput`**: At 2rad with a 1rad setpoint, the output is negative.
* **`LQRController.Arm_ClampedToMaxVoltage`**: A 1000rad setpoint gives at most 12V.
* **`LQRController.Arm_OutputIsFinite`**: The output for a 0.5rad setpoint is a finite number.
* **`LQRController.Arm_ResetToSetpoint_ReducesOutput`**: An arm reset to its 1rad setpoint gives a smaller output than one reset to 0rad.
* **`LQRController.Elevator_BelowSetpoint_PositiveOutput`**: At 0m with a 0.5m setpoint, the output is positive.
* **`LQRController.Elevator_AboveSetpoint_NegativeOutput`**: At 1m with a 0.5m setpoint, the output is negative.
* **`LQRController.Elevator_ClampedToMaxVoltage`**: A 10000m setpoint gives at most 12V.
* **`LQRController.Elevator_OutputIsFinite`**: The output for a 0.5m setpoint is a finite number.
* **`LQRController.Elevator_ResetAffectsDirection`**: On one controller, resetting to 0m and then to 1m with a 0.5m setpoint gives a positive and then a negative output.
* **`LQRController.LinearFlywheel_BelowSetpoint_PositiveOutput`**: The flywheel controller given linear speeds, at 0m/s with a 5m/s setpoint, gives a positive output.
* **`LQRController.LinearFlywheel_ClampedToMaxVoltage`**: A huge linear speed setpoint gives at most 12V.
* **`LQRController.LinearFlywheel_OutputIsFinite`**: The output for a 5m/s setpoint is a finite number.
* **`LQRController.UpdateConfig_ChangesType`**: `UpdateConfig` with an arm config changes a flywheel controller's type to `ARM`.
* **`LQRController.UpdateConfig_NewMaxVoltageRespected`**: After `UpdateConfig` with a 6V maximum, a huge setpoint gives at most 6V.

## Run it

From the `vendordep` folder:

```bash
./gradlew catchTests "-PcatchFilter=[LQRConfig],[LQRController]"
```
