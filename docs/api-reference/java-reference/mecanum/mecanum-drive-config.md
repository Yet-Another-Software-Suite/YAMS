# MecanumDriveConfig

**Package (robot code):** `yams.commands2.config` (Commands v2) or `yams.commands3.config` (Commands v3)\
**Extends:** `yams.core.mechanisms.config.MecanumDriveConfig`

Configures a [`MecanumDrive`](mecanum-drive.md): its four wheels, gyro, speed limits, drive to pose controllers and telemetry. Every `with...` method returns the config, for chaining.

```java
MecanumDriveConfig config = new MecanumDriveConfig(this, frontLeft, frontRight, rearLeft, rearRight)
    .withGyro(gyro::getRotation3d)
    .withMaximumChassisSpeed(MetersPerSecond.of(3.5), DegreesPerSecond.of(360))
    .withMaximumWheelSpeed(MetersPerSecond.of(4))
    .withTranslationController(new PIDController(2, 0, 0))
    .withRotationController(new PIDController(4, 0, 0))
    .withTelemetry("Drive", TelemetryVerbosity.HIGH);
MecanumDrive drive = new MecanumDrive(config);
```

## Constructors

| Constructor                                                         | Description                                                                                         |
| ------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------- |
| `MecanumDriveConfig(Subsystem subsystem, MecanumWheel... wheels)`   | Commands v2. The four wheels in FL, FR, RL, RR order.                                               |
| `MecanumDriveConfig(Mechanism mechanism, MecanumWheel... wheels)`   | Commands v3.                                                                                        |
| `MecanumDriveConfig()`                                              | Set the wheels with `withWheels(...)` and the `Subsystem` or `Mechanism` with `withSubsystem(...)` or `withMechanism(...)`. |

## Wheels and speeds

| Method                                                                          | Description                                                                                                                         |
| ------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------- |
| `withWheels(MecanumWheel... wheels)`                                            | The four wheels, FL, FR, RL, RR.                                                                                                    |
| `withMaximumWheelSpeed(LinearVelocity speed)`                                   | The fastest a wheel may be asked to go. Wheel velocities are scaled down together to stay under it, keeping the direction of travel. |
| `withMaximumChassisSpeed(LinearVelocity speed, AngularVelocity angularVelocity)` | The chassis' maximum speeds, used with the maximum wheel speed to desaturate, and by `SwerveInputStream` for full stick.            |
| `withCenterOfRotation(Translation2d center)` / `withCenterOfRotation(Distance forward, Distance left)` | Rotate about a point other than the robot's center.                                         |
| `withStartingPose(Pose2d pose)`                                                 | The pose odometry starts at.                                                                                                        |

## Gyro

| Method                                                    | Description                                                                                                         |
| --------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `withGyro(Supplier<Rotation3d> gyro)` / `withRotation(...)` | The robot's attitude, such as `pigeon::getRotation3d`. Required on a real robot.                                  |
| `withGyroVelocity(Supplier<AngularVelocity> velocity)`    | The gyro's yaw rate, for the angular velocity skew correction. Derived from the heading when not set.               |
| `withGyroHeadingAxis(GyroAxis axis)`                      | Which gyro axis points up through the robot, for a gyro mounted on its side.                                         |
| `withGyroInverted(boolean inverted)`                      | Invert the heading.                                                                                                 |

## Chassis speed corrections

Applied, in this order, to every robot relative chassis speed.

| Method                                                                                              | Description                                                                                                       |
| --------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| `withAntiTipping(LinearVelocity kP, Angle tippingThreshold, LinearVelocity maxCorrectionSpeed)` / `withAntiTipping(AntiTipping)` | Drive back under the robot when it starts to tip, with WPILib's `AntiTipping`.             |
| `withGyroAngularVelocityScaleFactor(double scale)` / `withSimGyroAngularVelocityScaleFactor(double scale)` | Correct the drift that grows with how fast the robot turns.                                               |
| `withDiscretizationTime(Time dt)` / `withSimDiscretizationTime(Time dt)`                            | Discretize the chassis speeds over a loop.                                                                        |

## Drive to pose

| Method                                                                                 | Description                                                                                         |
| -------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------- |
| `withTranslationController(PIDController)` / `withSimTranslationController(PIDController)` | Translation controller, in meters. The simulation one is used in simulation when set.           |
| `withRotationController(PIDController)` / `withSimRotationController(PIDController)`   | Rotation controller, in radians, made continuous. Also used by `SwerveInputStream`'s heading control. |

## Telemetry

| Method                                                              | Description                                                                 |
| ------------------------------------------------------------------- | --------------------------------------------------------------------------- |
| `withTelemetry(String name, TelemetryVerbosity verbosity)`          | Telemetry name (default `mecanum`) and verbosity (default `HIGH`).          |
| `withTelemetry(String name, MecanumDriveTelemetryConfig config)`    | Choose each field with a `MecanumDriveTelemetryConfig`.                     |
