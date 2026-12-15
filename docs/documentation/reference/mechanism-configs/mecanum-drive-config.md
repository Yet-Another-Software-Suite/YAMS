---
icon: arrows-up-down-left-right
---

# MecanumDriveConfig

[`MecanumDriveConfig`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md) describes the whole mecanum drive: its four wheel motors and where each wheel is, the gyro, speed limits and the drive to pose controllers. How each motor behaves, its gearing, gains and current limit, is on its own [`SmartMotorControllerConfig`](../editor/config/). The [Mecanum Drive](../../understanding/mecanum-drive.md) page shows a complete drive.

Every option on this page is used on the real robot and in simulation unless it says otherwise. Options with a `withSim...` twin use that value in simulation instead, when it is set.

## The wheels

### The motors and their locations

<figure><img src="../../.gitbook/assets/mech-mecanum-locations.png" alt="A robot seen from above with X forward and Y left from its center. The front left wheel is at 7, 7 inches, the front right at 7, minus 7, the back left at minus 7, 7 and the back right at minus 7, minus 7. Beside it, MecanumDriveConfig.create takes each wheel&#x27;s motor followed by a Translation2d of its location."><figcaption><p>Each wheel's motor and its location, on an FTC drive with its wheels 14 inches apart.</p></figcaption></figure>

Each wheel is given to the config as its motor, and where it is from the center of the robot, X forward and Y left. Give them in front left, front right, back left, back right order. The drive's kinematics are built from the locations.

[`MecanumDriveConfig.create`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#constructors) takes each motor followed by its location. Click an ⓘ for what a value is:

<pre class="language-java"><code class="lang-java">MecanumDriveConfig config = MecanumDriveConfig.create(this,
    frontLeft, new Translation2d(<a data-footnote-ref href="#user-content-fn-1" title="note">Inches.of(7)</a>, <a data-footnote-ref href="#user-content-fn-2" title="note">Inches.of(7)</a>),
    frontRight, new Translation2d(Inches.of(7), Inches.of(-7)),
    backLeft, new Translation2d(Inches.of(-7), Inches.of(7)),
    backRight, new Translation2d(Inches.of(-7), Inches.of(-7)));
</code></pre>

The constructor takes the same thing as a `Pair` per wheel:

<pre class="language-java"><code class="lang-java">MecanumDriveConfig config = new MecanumDriveConfig(this,
    Pair.of(frontLeft, new Translation2d(<a data-footnote-ref href="#user-content-fn-1" title="note">Inches.of(7)</a>, <a data-footnote-ref href="#user-content-fn-2" title="note">Inches.of(7)</a>)),
    Pair.of(frontRight, new Translation2d(Inches.of(7), Inches.of(-7))),
    Pair.of(backLeft, new Translation2d(Inches.of(-7), Inches.of(7))),
    Pair.of(backRight, new Translation2d(Inches.of(-7), Inches.of(-7))));
</code></pre>

`this` is your `Subsystem` in Commands v2, or your `Mechanism` in Commands v3.

Each wheel is one [`SmartMotorController`](../../../api-reference/java-reference/motor-controllers/smart-motor-controller.md). If a wheel's gearbox has two motors, add the second as a [follower](../editor/config/followers.md) of the first. Configure each motor for closed loop velocity control, with a PID and a feedforward, if you drive closed loop. Open loop driving needs neither.

The constructor of [`MecanumDrive`](../../../api-reference/java-reference/mecanum/mecanum-drive.md) throws an `IllegalArgumentException` if a wheel has no motor or no location. The wheels can't be changed once the config is made, and `clone()` keeps them.

### `withWheelDiameter`

The wheel size, set as the mechanism circumference of all four motors, so their positions and velocities are the distance and speed of the wheel's rim. [`withWheelRadius`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#wheels-and-speeds) takes the radius instead.

For example:

<pre class="language-java"><code class="lang-java">config.withWheelDiameter(Millimeters.of(104));
</code></pre>

Without it, or a [circumference](../editor/config/gearing-and-units.md#withmechanismcircumference) on each motor's own config, the drive throws a `SmartMotorControllerConfigurationException` when it is created, because it can't turn wheel rotations into meters.

## The gyro

* **[`withGyro(Supplier<Rotation3d>)`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro)**: Supplies the robot's rotation from the gyro, as its attitude. Its yaw is the heading. Required on the real robot, unless three [odometry pods](#odometry-pods) measure the heading: the drive throws an `IllegalStateException` without it.
* **[`withRotation(Supplier<Rotation3d>)`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro)**: Same as [`withGyro`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro).
* **[`withGyroInverted(boolean)`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro)**: Flips the heading, for a gyro that reads clockwise as positive.
* **[`withGyroHeadingAxis(GyroAxis)`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro)**: Chooses which axis is the heading, for a gyro mounted on its side.
* **[`withGyroVelocity(Supplier<AngularVelocity>)`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro)**: Supplies the turn rate, used by [`withGyroAngularVelocityScaleFactor`](mecanum-drive-config.md#withgyroangularvelocityscalefactor). Without it the turn rate is estimated from the heading.

For example:

```java
// The SystemCore's built in IMU, mounted flat.
OnboardIMU gyro = new OnboardIMU(MountOrientation.FLAT);

config.withGyro(gyro::getRotation3d)
      .withGyroVelocity(() -> RadiansPerSecond.of(gyro.getGyroRateZ()));
```

[How do I use a gyro mounted on its side?](../../how-to-motor-controllers-and-sensors/how-do-i-use-a-gyro-mounted-on-its-side.md) covers [`withGyroHeadingAxis`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro).

In simulation the heading comes from the simulated wheels, not from the gyro supplier.

## Odometry pods

### `withOdometryPods`

Tracks the pose with odometry pods instead of the mecanum wheels. Odometry pods are unpowered wheels with encoders, so they don't slip the way mecanum wheels do. Each pod is its WPILib `Encoder`, set up to read meters, and where the pod touches the floor from the robot's center.

| Pods                                                                       | Heading from                  |
| -------------------------------------------------------------------------- | ----------------------------- |
| [`OdometryPods.twoPods(xEncoder, xLocation, yEncoder, yLocation)`](../../../api-reference/java-reference/mecanum/odometry-pods.md#factories)           | The gyro set with [`withGyro`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro). |
| [`OdometryPods.threePods(leftEncoder, leftLocation, rightEncoder, rightLocation, yEncoder, yLocation)`](../../../api-reference/java-reference/mecanum/odometry-pods.md#factories) | The pods. |

For example:

```java
config.withOdometryPods(OdometryPods.twoPods(
    xEncoder, new Translation2d(Inches.of(0), Inches.of(3)),
    yEncoder, new Translation2d(Inches.of(-4), Inches.of(0))));
```

[How do I set up odometry pods?](../../how-to-motor-controllers-and-sensors/how-do-i-set-up-odometry-pods.md) covers wiring the encoders to the SystemCore's DIO ports, and setting their distance per pulse, rate window, direction and encoding type. In simulation, YAMS moves the encoders with `EncoderSim`.

## Speed limits

<figure><img src="../../.gitbook/assets/mech-mecanum-desaturation.png" alt="Two bar charts of the four wheel speeds for driving forward at 2 meters per second, left at 0.5 and turning at 1.5 radians per second. As asked for, the front right wheel needs 3.03 meters per second, above the 2.5 maximum. With withMaximumWheelSpeed of 2.5 all four are slowed by the same factor, so the front right is at 2.5."><figcaption><p>Wheel speeds before and after they are limited.</p></figcaption></figure>

For example, click an ⓘ for what each value is:

<pre class="language-java"><code class="lang-java">config.<a data-footnote-ref href="#user-content-fn-3" title="note">withMaximumWheelSpeed</a>(MetersPerSecond.of(2.5))
      .<a data-footnote-ref href="#user-content-fn-4" title="note">withMaximumChassisSpeed</a>(MetersPerSecond.of(2.5), <a data-footnote-ref href="#user-content-fn-5" title="note">DegreesPerSecond.of(360)</a>);
</code></pre>

Without [`withMaximumWheelSpeed`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#wheels-and-speeds) nothing is limited. Wheels asked to go too fast each fall short by a different amount, which bends the robot's path. A wheel's top speed is its motor's free speed divided by the gear ratio, times the wheel's circumference. An A301 through its 27:1 gearbox on a 104 mm wheel tops out at about 2.7 m/s.

These limit closed loop driving. Open loop driving is limited by the duty cycle instead, with [`setMaxOutput`](../../../api-reference/java-reference/mecanum/mecanum-drive.md#drive-open-loop). The maximum wheel speed is also what turns open loop duty cycles into the `wheels/desired` telemetry.

[`withMaximumChassisSpeed`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#wheels-and-speeds) is also the starting value for a [`SwerveInputStream`](../swerve-input-stream/#velocity-limits)'s maximum velocities.

## Drive to pose controllers

For example:

```java
config.withTranslationController(new PIDController(4, 0, 0))
      .withRotationController(new PIDController(4, 0, 0));
```

The translation controller takes meters from the target and outputs how fast to drive there. The rotation controller takes radians from the target heading and outputs how fast to turn, and wraps at 180 degrees for you.

They are used by [`driveToPose`](../../../api-reference/java-reference/mecanum/mecanum-drive.md#commands) and by the heading, aim and translation-only modes of a [`SwerveInputStream`](../swerve-input-stream/swerve-input-stream-aim.md#modes-are-chosen-automatically), which throw a `MecanumDriveConfigurationException` if no rotation controller is set. Normal driving does not use them. With both set, the drive publishes its [live tuning command](../../how-to-tuning/live-tuning/mecanum-drive.md).

[`withSimTranslationController`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#drive-to-pose) and [`withSimRotationController`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#drive-to-pose) give different gains for simulation only. The gains above were found in simulation for a 30 lb FTC robot with A301 wheel motors: [Gains from simulation](../../understanding/mecanum-drive.md#gains-from-simulation) has them for an A301 and a NEO 550 drive.

## Driving corrections

These change the speed asked for before it goes to the wheels, for closed loop driving only.

### `withDiscretizationTime`

Corrects the path of a robot that is driving and turning at the same time, which otherwise drifts to one side.

For example:

<pre class="language-java"><code class="lang-java">config.withDiscretizationTime(Milliseconds.of(20)); // the robot's loop time
</code></pre>

[`withSimDiscretizationTime`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#chassis-speed-corrections) sets a different value for simulation.

### `withGyroAngularVelocityScaleFactor`

A second correction for the same drift, using how fast the gyro says the robot is turning. It is a number from 0 to 1, found by experiment: drive in a straight line while spinning and adjust it until the drift is smallest.

For example:

<pre class="language-java"><code class="lang-java">config.withGyroVelocity(() -&gt; RadiansPerSecond.of(gyro.getGyroRateZ()))
      .withGyroAngularVelocityScaleFactor(0.1);
</code></pre>

It needs a gyro: without [`withGyroVelocity(...)`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro) it reads the gyro set with [`withGyro(...)`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#gyro), and throws an `IllegalStateException` if that is not set either. [`withSimGyroAngularVelocityScaleFactor`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#chassis-speed-corrections) sets a different value for simulation.

### `withAntiTipping`

Drives the robot back under itself when it starts to tip.

For example, click an ⓘ for what each value is:

<pre class="language-java"><code class="lang-java">config.withAntiTipping(<a data-footnote-ref href="#user-content-fn-6" title="note">MetersPerSecond.of(2)</a>, <a data-footnote-ref href="#user-content-fn-7" title="note">Degrees.of(8)</a>, <a data-footnote-ref href="#user-content-fn-8" title="note">MetersPerSecond.of(1)</a>);
</code></pre>

It reads pitch and roll from the gyro, so it needs [`withGyro`](mecanum-drive-config.md#the-gyro).

### `withCenterOfRotation`

The point the robot spins around. The default is the center of the robot.

For example:

<pre class="language-java"><code class="lang-java">config.withCenterOfRotation(Inches.of(7), Inches.of(7)); // forward, left: spin around the front left wheel
</code></pre>

## Start and telemetry

### `withStartingPose`

Where on the field the robot starts. The default is `new Pose2d()`. An autonomous routine or a vision measurement usually replaces it.

For example:

```java
config.withStartingPose(new Pose2d(2, 4, Rotation2d.fromDegrees(180)));
```

### `withTelemetry`

Names the drive and chooses what it publishes. The default name is `mecanum`.

For example:

```java
config.withTelemetry("mecanum", TelemetryVerbosity.HIGH);
```

[`withTelemetry(name, MecanumDriveTelemetryConfig)`](../../../api-reference/java-reference/mecanum/mecanum-drive-config.md#telemetry) chooses each field yourself. [Mecanum drive telemetry](../../understanding/telemetry.md#mecanum-drive-telemetry) lists what each level publishes, and [How do I tune a mecanum drive?](../../how-to-tuning/live-tuning/mecanum-drive.md) needs `HIGH`.

## Code reference

* [`MecanumDriveConfig`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/config/MecanumDriveConfig.java)
* [`MecanumDrive`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/mecanum/MecanumDrive.java)

[^1]: How far forward of the robot's center the wheel is (+X). Negative is behind.

    **Units:** any length unit

    On a rectangular drive, half the wheelbase.

[^2]: How far left of the robot's center the wheel is (+Y). Negative is to the right.

    **Units:** any length unit

    On a rectangular drive, half the track width.

[^3]: The fastest a wheel can go.

    **Units:** any linear velocity unit

    When a move needs more, every wheel is slowed by the same factor.

[^4]: The fastest the robot should drive and turn.

    With both set, the slowdown also keeps the mix of driving and turning.

[^5]: About one turn a second, 360 degrees per second, suits most mecanum drives.

[^6]: kP: the correction speed is kP times the sine of the tilt.

    **Units:** meters per second

    2 m/s gives about 0.28 m/s at 8 degrees.

[^7]: The tilt where the correction starts.

    **Units:** any angle unit, between 0 and 90 degrees

    A few degrees above the most the robot tilts in normal driving.

[^8]: The fastest the correction ever drives.

    **Units:** meters per second
