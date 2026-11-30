---
icon: arrows-up-down-left-right
---

# MecanumDriveConfig

[`MecanumDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config) describes the whole mecanum drive: its four wheel motors and where each wheel is, the gyro, speed limits and the drive to pose controllers. How each motor behaves, its gearing, gains and current limit, is on its own [`SmartMotorControllerConfig`](../editor/config/). The [Mecanum Drive](../../understanding/mecanum-drive.md) page shows a complete drive.

Every option on this page is used on the real robot and in simulation unless it says otherwise. Options with a `withSim...` twin use that value in simulation instead, when it is set.

## The wheels

### The motors and their locations

<figure><img src="../../.gitbook/assets/mech-mecanum-locations.png" alt="A robot seen from above with X forward and Y left from its center. The front left wheel is at 7, 7 inches, the front right at 7, minus 7, the back left at minus 7, 7 and the back right at minus 7, minus 7. Beside it, MecanumDriveConfig.create takes each wheel&#x27;s motor followed by a Translation2d of its location."><figcaption><p>Each wheel's motor and its location, on an FTC drive with its wheels 14 inches apart.</p></figcaption></figure>

Each wheel is given to the config as its motor and where it is from the center of the robot, X forward and Y left, in front left, front right, back left, back right order. The drive's kinematics are built from the locations.

[`MecanumDriveConfig.create`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#constructors) takes each motor followed by its location:

```java
MecanumDriveConfig config = MecanumDriveConfig.create(this,
    frontLeft, new Translation2d(Inches.of(7), Inches.of(7)),
    frontRight, new Translation2d(Inches.of(7), Inches.of(-7)),
    backLeft, new Translation2d(Inches.of(-7), Inches.of(7)),
    backRight, new Translation2d(Inches.of(-7), Inches.of(-7)));
```

The constructor takes the same thing as a `Pair` per wheel:

```java
MecanumDriveConfig config = new MecanumDriveConfig(this,
    Pair.of(frontLeft, new Translation2d(Inches.of(7), Inches.of(7))),
    Pair.of(frontRight, new Translation2d(Inches.of(7), Inches.of(-7))),
    Pair.of(backLeft, new Translation2d(Inches.of(-7), Inches.of(7))),
    Pair.of(backRight, new Translation2d(Inches.of(-7), Inches.of(-7))));
```

`this` is your `Subsystem` in Commands v2, or your `Mechanism` in Commands v3. On a rectangular drive the locations are half the wheelbase forward or back, and half the track width left or right.

Each wheel is one [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller). If a wheel's gearbox has two motors, add the second as a [follower](../editor/config/followers.md) of the first. Configure each motor for closed loop velocity control, with a PID and a feedforward, if you will drive closed loop. Open loop driving needs neither.

The constructor of [`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) throws an `IllegalArgumentException` if a wheel has no motor or no location. The wheels can't be changed once the config is made, and `clone()` keeps them.

### `withWheelDiameter`

The wheel size, set as the mechanism circumference of all four motors, so their positions and velocities are the distance and speed of the wheel's rim. [`withWheelRadius`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#wheels-and-speeds) takes the radius instead.

```java
config.withWheelDiameter(Millimeters.of(104));
```

Without it, or a [circumference](../editor/config/gearing-and-units.md#withmechanismcircumference) on each motor's own config, the drive throws a `SmartMotorControllerConfigurationException` when it is created, because it can't turn wheel rotations into meters.

## The gyro

| Option                                        | What it does                                                                                                                                                                                 |
| --------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`withGyro(Supplier<Rotation3d>)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro)              | Supplies the robot's rotation from the gyro, as its attitude. Its yaw is the heading. Required on the real robot, unless three [odometry pods](#odometry-pods) measure the heading: the drive throws an `IllegalStateException` without it. |
| [`withRotation(Supplier<Rotation3d>)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro)          | Same as [`withGyro`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro).                                                                                                                                                                          |
| [`withGyroInverted(boolean)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro)                   | Flips the heading, for a gyro that reads clockwise as positive.                                                                                                                              |
| [`withGyroHeadingAxis(GyroAxis)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro)               | Chooses which axis is the heading, for a gyro mounted on its side.                                                                                                                           |
| [`withGyroVelocity(Supplier<AngularVelocity>)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro) | Supplies the turn rate, used by [`withGyroAngularVelocityScaleFactor`](mecanum-drive-config.md#withgyroangularvelocityscalefactor). Without it the turn rate is estimated from the heading. |

```java
// The SystemCore's built in IMU, mounted flat.
OnboardIMU gyro = new OnboardIMU(MountOrientation.FLAT);

config.withGyro(gyro::getRotation3d)
      .withGyroVelocity(() -> RadiansPerSecond.of(gyro.getGyroRateZ()));
```

[How do I use a gyro mounted on its side?](../../how-to-motor-controllers-and-sensors/how-do-i-use-a-gyro-mounted-on-its-side.md) covers [`withGyroHeadingAxis`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro).

In simulation the heading comes from the simulated wheels, not from the gyro supplier.

## Odometry pods

### `withOdometryPods`

Tracks the pose with odometry pods instead of the mecanum wheels. Odometry pods are unpowered wheels with encoders, so they don't slip the way mecanum wheels do. Each pod is its WPILib `Encoder`, set up to read meters, and where the pod touches the floor from the robot's center.

| Pods                                                                       | Heading from                  |
| -------------------------------------------------------------------------- | ----------------------------- |
| [`OdometryPods.twoPods(xEncoder, xLocation, yEncoder, yLocation)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/odometry-pods#factories)           | The gyro set with [`withGyro`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro). |
| [`OdometryPods.threePods(leftEncoder, leftLocation, rightEncoder, rightLocation, yEncoder, yLocation)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/odometry-pods#factories) | The pods. |

```java
config.withOdometryPods(OdometryPods.twoPods(
    xEncoder, new Translation2d(Inches.of(0), Inches.of(3)),
    yEncoder, new Translation2d(Inches.of(-4), Inches.of(0))));
```

[How do I set up odometry pods?](../../how-to-motor-controllers-and-sensors/how-do-i-set-up-odometry-pods.md) covers wiring the encoders to the SystemCore's DIO ports, and setting their distance per pulse, rate window, direction and encoding type. In simulation, YAMS moves the encoders with `EncoderSim`.

## Speed limits

<figure><img src="../../.gitbook/assets/mech-mecanum-desaturation.png" alt="Two bar charts of the four wheel speeds for driving forward at 2 meters per second, left at 0.5 and turning at 1.5 radians per second. As asked for, the front right wheel needs 3.03 meters per second, above the 2.5 maximum. With withMaximumWheelSpeed of 2.5 all four are slowed by the same factor, so the front right is at 2.5."><figcaption><p>Wheel speeds before and after they are limited.</p></figcaption></figure>

```java
config.withMaximumWheelSpeed(MetersPerSecond.of(2.5))
      .withMaximumChassisSpeed(MetersPerSecond.of(2.5), DegreesPerSecond.of(360));
```

| Option                    | What it does                                                                                                        |
| ------------------------- | ------------------------------------------------------------------------------------------------------------------- |
| [`withMaximumWheelSpeed`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#wheels-and-speeds)   | The fastest a wheel can go. When a move needs more, every wheel is slowed by the same factor.                       |
| [`withMaximumChassisSpeed`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#wheels-and-speeds) | The fastest the robot should drive and turn. With both set, the slowdown also keeps the mix of driving and turning. |

Without [`withMaximumWheelSpeed`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#wheels-and-speeds) nothing is limited, and wheels asked to go too fast each fall short by a different amount, which bends the robot's path. A wheel's top speed is its motor's free speed divided by the gear ratio, times the wheel's circumference: an A301 through its 27:1 gearbox on a 104 mm wheel tops out at about 2.7 m/s.

These limit closed loop driving. Open loop driving is limited by the duty cycle instead, with [`setMaxOutput`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop). The maximum wheel speed is also what turns open loop duty cycles into the `wheels/desired` telemetry.

[`withMaximumChassisSpeed`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#wheels-and-speeds) is also the starting value for a [`SwerveInputStream`](../swerve-input-stream/#velocity-limits)'s maximum velocities.

## Drive to pose controllers

```java
config.withTranslationController(new PIDController(4, 0, 0))
      .withRotationController(new PIDController(4, 0, 0));
```

The translation controller takes meters from the target and outputs how fast to drive there. The rotation controller takes radians from the target heading and outputs how fast to turn, and wraps at 180 degrees for you.

They are used by [`driveToPose`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#commands) and by the heading, aim and translation-only modes of a [`SwerveInputStream`](../swerve-input-stream/swerve-input-stream-aim.md#modes-are-chosen-automatically), which throw a `MecanumDriveConfigurationException` if no rotation controller is set. Normal driving does not use them. With both set, the drive publishes its [live tuning command](../../how-to-tuning/live-tuning/mecanum-drive.md).

[`withSimTranslationController`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#drive-to-pose) and [`withSimRotationController`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#drive-to-pose) give different gains for simulation only. The gains above were found in simulation for a 30 lb FTC robot with A301 wheel motors: [Gains from simulation](../../understanding/mecanum-drive.md#gains-from-simulation) has them for an A301 and a NEO 550 drive.

## Driving corrections

These change the speed asked for before it goes to the wheels, for closed loop driving only.

### `withDiscretizationTime`

Corrects the path of a robot that is driving and turning at the same time, which otherwise drifts to one side.

```java
config.withDiscretizationTime(Milliseconds.of(20)); // the robot's loop time
```

[`withSimDiscretizationTime`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#chassis-speed-corrections) sets a different value for simulation.

### `withGyroAngularVelocityScaleFactor`

A second correction for the same drift, using how fast the gyro says the robot is turning. It is a number from 0 to 1, found by experiment: drive in a straight line while spinning and adjust it until the drift is smallest.

```java
config.withGyroVelocity(() -> RadiansPerSecond.of(gyro.getGyroRateZ()))
      .withGyroAngularVelocityScaleFactor(0.1);
```

It needs a gyro: without [`withGyroVelocity(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro) it reads the gyro set with [`withGyro(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro), and throws an `IllegalStateException` if that is not set either. [`withSimGyroAngularVelocityScaleFactor`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#chassis-speed-corrections) sets a different value for simulation.

### `withAntiTipping`

Drives the robot back under itself when it starts to tip.

```java
config.withAntiTipping(MetersPerSecond.of(2), Degrees.of(8), MetersPerSecond.of(1));
//                     kP                     threshold      maximum correction
```

Set the threshold a few degrees above the most the robot tilts in normal driving. It reads pitch and roll from the gyro, so it needs [`withGyro`](mecanum-drive-config.md#the-gyro).

### `withCenterOfRotation`

The point the robot spins around. The default is the center of the robot.

```java
config.withCenterOfRotation(Inches.of(7), Inches.of(7)); // forward, left: spin around the front left wheel
```

## Start and telemetry

### `withStartingPose`

Where on the field the robot starts. The default is `new Pose2d()`. An autonomous routine or a vision measurement usually replaces it.

```java
config.withStartingPose(new Pose2d(2, 4, Rotation2d.fromDegrees(180)));
```

### `withTelemetry`

Names the drive and chooses what it publishes. The default name is `mecanum`.

```java
config.withTelemetry("mecanum", TelemetryVerbosity.HIGH);
```

[`withTelemetry(name, MecanumDriveTelemetryConfig)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#telemetry) chooses each field yourself. [Mecanum drive telemetry](../../understanding/telemetry.md#mecanum-drive-telemetry) lists what each level publishes, and [Tune a mecanum drive](../../how-to-tuning/live-tuning/mecanum-drive.md) needs `HIGH`.

## Code reference

* [`MecanumDriveConfig`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/config/MecanumDriveConfig.java)
* [`MecanumDrive`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/mecanum/MecanumDrive.java)
