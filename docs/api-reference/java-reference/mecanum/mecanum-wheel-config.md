# MecanumWheelConfig

**Package:** `yams.core.mechanisms.config`

Configures a [`MecanumWheel`](mecanum-wheel.md). Every `with...` method returns the config, for chaining.

| Method                                                    | Description                                                                                                         |
| --------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `MecanumWheelConfig(SmartMotorController drive)`          | The wheel's drive motor. Configure it for closed loop velocity control, with a PID and a feedforward.               |
| `withSmartMotorController(SmartMotorController drive)`    | Set the drive motor, with the no argument constructor.                                                              |
| `withWheelDiameter(Distance)` / `withWheelRadius(Distance)` | Sets the drive motor's mechanism circumference, so its position and velocity are distances. Required unless the motor's config already has one. |
| `withLocation(Distance front, Distance left)`             | Where the wheel is from the robot's center. Also `withLocation(Translation2d)` and `withLocation(Distance, Angle)`. Required. |
| `withTelemetry(String name, TelemetryVerbosity verbosity)` | Telemetry name, required, and verbosity: `LOW` publishes `velocity`, `HIGH` adds `distance`.                     |
| `withTelemetry(String name, MecanumWheelTelemetryConfig config)` | Choose each field with a `MecanumWheelTelemetryConfig`.                                                     |
