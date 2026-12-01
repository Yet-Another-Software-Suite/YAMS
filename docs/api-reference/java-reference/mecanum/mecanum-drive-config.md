# MecanumDriveConfig

**Package (robot code):** `yams.commands2.config` (Commands v2) or `yams.commands3.config` (Commands v3)\
**Extends:** `yams.core.mechanisms.config.MecanumDriveConfig`

Configures a [`MecanumDrive`](mecanum-drive.md): its four wheel motors and their locations, gyro, speed limits, drive to pose controllers and telemetry. Every `with...` method returns the config, for chaining.

```java
MecanumDriveConfig config = MecanumDriveConfig.create(this,
        frontLeftMotor, new Translation2d(Inches.of(7), Inches.of(7)),
        frontRightMotor, new Translation2d(Inches.of(7), Inches.of(-7)),
        backLeftMotor, new Translation2d(Inches.of(-7), Inches.of(7)),
        backRightMotor, new Translation2d(Inches.of(-7), Inches.of(-7)))
    .withWheelDiameter(Millimeters.of(104))
    .withGyro(gyro::getRotation3d)
    .withMaximumChassisSpeed(MetersPerSecond.of(2.5), DegreesPerSecond.of(360))
    .withMaximumWheelSpeed(MetersPerSecond.of(2.5))
    .withTranslationController(new PIDController(4, 0, 0))
    .withRotationController(new PIDController(4, 0, 0))
    .withTelemetry("Drive", TelemetryVerbosity.HIGH);
MecanumDrive drive = new MecanumDrive(config);
```

## Constructors

Each wheel is its motor and its location from the robot's center (X forward, Y left), in FL, FR, BL, BR order. The wheels are fixed once the config is made: `getWheels()` returns them as an unmodifiable `List<Pair<SmartMotorController, Translation2d>>`. `this` is the `Subsystem` (Commands v2) or `Mechanism` (Commands v3).

| Constructor or factory                                                                                                    | Description                                                         |
| ------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------- |
| `MecanumDriveConfig(Subsystem subsystem, Pair<SmartMotorController, Translation2d> frontLeft, frontRight, backLeft, backRight)` | Commands v2. Each wheel as `Pair.of(motor, location)`.     |
| `MecanumDriveConfig(Mechanism mechanism, Pair<SmartMotorController, Translation2d> frontLeft, frontRight, backLeft, backRight)` | Commands v3.                                               |
| `static create(Subsystem or Mechanism, SmartMotorController frontLeft, Translation2d frontLeftLocation, ... backRight, backRightLocation)` | The same, with each motor followed by its location.  |

Each wheel is one [`SmartMotorController`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorController.html). A gearbox with two motors adds the second as a follower in the first motor's [`SmartMotorControllerConfig`](https://javadocs.yassrobotics.com/yams/yams/core/motorcontrollers/SmartMotorControllerConfig.html).

## Wheels and speeds

| Method                                                                          | Description                                                                                                                         |
| ------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------- |
| `withWheelDiameter(Distance diameter)` / `withWheelRadius(Distance radius)`     | Sets every wheel motor's mechanism circumference, so its position and velocity are wheel distance and speed.                       |
| `withMaximumWheelSpeed(LinearVelocity speed)`                                   | The fastest a wheel may be asked to go. Wheel velocities are scaled down together to stay under it, keeping the direction of travel. |
| `withMaximumChassisSpeed(LinearVelocity speed, AngularVelocity angularVelocity)` | The chassis' maximum speeds, used with the maximum wheel speed to desaturate, and by [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html) for full stick.            |
| `withCenterOfRotation(Translation2d center)` / `withCenterOfRotation(Distance forward, Distance left)` | Rotate about a point other than the robot's center.                                         |
| `withStartingPose(Pose2d pose)`                                                 | The pose odometry starts at.                                                                                                        |

## Gyro

| Method                                                    | Description                                                                                                         |
| --------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `withGyro(Supplier<Rotation3d> gyro)` / `withRotation(...)` | The robot's attitude, such as `pigeon::getRotation3d`. Required on a real robot.                                  |
| `withGyroVelocity(Supplier<AngularVelocity> velocity)`    | The gyro's yaw rate, for the angular velocity skew correction. Derived from the heading when not set.               |
| `withGyroHeadingAxis(GyroAxis axis)`                      | Which gyro axis points up through the robot, for a gyro mounted on its side.                                         |
| `withGyroInverted(boolean inverted)`                      | Invert the heading.                                                                                                 |

{% hint style="warning" %}
The [`MecanumDrive`](mecanum-drive.md) calls the gyro supplier, and reads the odometry pods' encoders, while holding its lock. Keep them fast, and never let them wait on another thread. If one waits for a lock, or a result, from a thread that is itself waiting to use the drive, such as a vision thread calling `addVisionMeasurement(...)`, the two lock up. Read the gyro's latest value instead, as `pigeon::getRotation3d` does.
{% endhint %}

## Odometry pods

| Method                                    | Description                                                                                                                                                       |
| ----------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `withOdometryPods(OdometryPods pods)`     | Track the pose with [odometry pods](odometry-pods.md) instead of the wheels. With `twoPods` the heading comes from the gyro; with `threePods` the pods measure it. In simulation the drive simulates the pods. |
| `getOdometryPods()`                       | The pods, as an `Optional<OdometryPods>`.                                                                                                                          |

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
| `withRotationController(PIDController)` / `withSimRotationController(PIDController)`   | Rotation controller, in radians, made continuous. Also used by [`SwerveInputStream`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveInputStream.html)'s heading control. |

## Telemetry

| Method                                                              | Description                                                                 |
| ------------------------------------------------------------------- | --------------------------------------------------------------------------- |
| `withTelemetry(String name, TelemetryVerbosity verbosity)`          | Telemetry name (default `mecanum`) and verbosity (default `HIGH`).          |
| `withTelemetry(String name, MecanumDriveTelemetryConfig config)`    | Choose each field with a `MecanumDriveTelemetryConfig`.                     |
