# MecanumWheel

**Package:** `yams.core.mechanisms.mecanum`

One wheel of a [`MecanumDrive`](mecanum-drive.md): a drive motor, a `SmartMotorController` run with closed loop velocity control, or open loop at a duty cycle or voltage. Build one per corner from a [`MecanumWheelConfig`](mecanum-wheel-config.md).

```java
MecanumWheel frontLeft = new MecanumWheel(new MecanumWheelConfig(frontLeftMotor)
    .withWheelDiameter(Inches.of(6))
    .withLocation(Inches.of(12), Inches.of(11))
    .withTelemetry("FrontLeft", TelemetryVerbosity.HIGH));
```

The constructor throws `IllegalArgumentException` if the config has no telemetry name or no location.

| Method                                                | Returns                | Description                                                                                                       |
| ----------------------------------------------------- | ---------------------- | ----------------------------------------------------------------------------------------------------------------- |
| `setVelocity(LinearVelocity velocity)`                | `void`                 | Drives at a velocity with the closed loop controller, starting it again if open loop driving stopped it.          |
| `setVelocity(LinearVelocity velocity, Force feedforwardForce)` | `void`        | Same, plus a feedforward force at the wheel.                                                                      |
| `setDutyCycle(double dutyCycle)`                      | `void`                 | Drives open loop at a duty cycle in [-1, 1], stopping a closed loop controller run on the SystemCore first.       |
| `setVoltage(Voltage voltage)`                         | `void`                 | Drives open loop at a voltage.                                                                                    |
| `isOpenLoop()`                                        | `boolean`              | Whether the wheel was last driven open loop.                                                                      |
| `getVelocity()`                                       | `LinearVelocity`       | Measured wheel velocity.                                                                                          |
| `getDistance()`                                       | `Distance`             | Distance the wheel has driven.                                                                                    |
| `getDriveMotorController()`                           | `SmartMotorController` | The drive motor.                                                                                                  |
| `getName()` / `getConfig()`                           |                        | Telemetry name and config.                                                                                        |
