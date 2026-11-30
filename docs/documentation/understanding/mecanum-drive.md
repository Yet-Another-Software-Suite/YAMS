---
icon: car-side
---

# Mecanum Drive

This page explains how `MecanumDrive` works and what it can do. Every `MecanumDriveConfig` option is on the [MecanumDriveConfig](../reference/mechanism-configs/mecanum-drive-config.md) page.

## How a mecanum drive works

<figure><img src="../.gitbook/assets/mech-mecanum-how.png" alt="A flow diagram. You ask for a ChassisVelocities with vx, vy and omega. The kinematics, built from the wheel locations, turn it into four wheel speeds, one per motor, with no steering. Odometry combines wheel travel and the gyro into the robot&#x27;s pose, which feeds field relative driving, drive to pose and paths."><figcaption><p>From one chassis velocity to four wheels, and back to a pose.</p></figcaption></figure>

A mecanum wheel has rollers set at 45 degrees around its rim. Each wheel pushes the robot both forward and sideways, so by spinning the four wheels at different speeds the robot can drive in any direction and turn at the same time, without steering anything.

You tell the drive how the whole robot should move, as a `ChassisVelocities`: forward speed, sideways speed and turn rate. The drive's kinematics, WPILib's `MecanumDriveKinematics` built from where each wheel is, turn that into a speed for every wheel. Going the other way, the drive adds up how far each wheel has rolled and combines it with the gyro to estimate where the robot is on the field, with WPILib's `MecanumDrivePoseEstimator`. That pose is what makes field relative driving, drive to pose and path following possible.

Every wheel needs its own motor. To strafe left, the front left and back left wheels turn opposite ways, so the two wheels on a side can't share one motor the way a tank drive's can.

<figure><img src="../.gitbook/assets/mech-mecanum-directions.png" alt="Three robots seen from above with the front up. Forward: every wheel spins forward. Strafe left: the front left and back right wheels spin back, the front right and back left forward. Turn counterclockwise: the left wheels spin back and the right wheels forward."><figcaption><p>Which way each wheel spins to drive forward, strafe left and turn.</p></figcaption></figure>

Mecanum drives are most common on FTC robots, which weigh 30 lb or less. The examples on this page are for one: four FIRST A301s on their 27:1 gearbox, 104 mm wheels, and the wheels 14 inches apart each way.

## Why `MecanumDrive` is simpler than `SwerveDrive`

A swerve module steers and drives, so `SwerveDrive` is built from `SwerveModule`s, each with two motors and its own config. A mecanum wheel only drives, so `MecanumDrive` takes the four wheel motors straight away: one `SmartMotorController` per wheel. If a wheel's gearbox has two motors, add the second as a [follower](../reference/editor/config/followers.md) of the first, in that motor's `SmartMotorControllerConfig`.

The wheels are always in front left, front right, back left, back right order (FL, FR, BL, BR), the order WPILib's `MecanumDriveKinematics` takes them in. X is forward, Y is left and counterclockwise rotation is positive. Each wheel is given as its motor and its location from the robot's center:

<figure><img src="../.gitbook/assets/mech-mecanum-locations.png" alt="A robot seen from above with X forward and Y left from its center. The front left wheel is at 7, 7 inches, the front right at 7, minus 7, the back left at minus 7, 7 and the back right at minus 7, minus 7. Beside it, MecanumDriveConfig.create takes each wheel&#x27;s motor followed by a Translation2d of its location."><figcaption><p>Each wheel's motor and location.</p></figcaption></figure>

### No X-lock

A swerve drive can turn its wheels into an X so the robot resists being pushed (`SwerveDrive.lockPose()`). A mecanum wheel can't steer, so `MecanumDrive` has no X-lock. To hold the robot still, `stop()` holds every wheel at 0 m/s with its closed loop, and `driveToPose(drive.getPose())` drives the robot back to where it was if it is pushed.

## Basic mecanum config

Robot code imports `SmartMotorControllerConfig`, `MecanumDriveConfig` and `MecanumDrive` from the command framework package that matches your vendordep, and everything else from `yams.core`:

{% tabs %}
{% tab title="Commands v2" %}
```java
import com.revrobotics.spark.A301;
import com.revrobotics.util.CANPorts;
import yams.commands2.config.MecanumDriveConfig;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mecanum.MecanumDrive;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.A301Wrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
```
{% endtab %}

{% tab title="Commands v3" %}
```java
import com.revrobotics.spark.A301;
import com.revrobotics.util.CANPorts;
import yams.commands3.config.MecanumDriveConfig;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mecanum.MecanumDrive;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.A301Wrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
```

In Commands v3, `this` is your `Mechanism` instead of a `Subsystem`.
{% endtab %}
{% endtabs %}

A fragment for your subsystem's or mechanism's constructor, for the FTC robot above. `gyro` is your gyro. The gains were found in simulation: see [Gains from simulation](#gains-from-simulation).

```java
SmartMotorController frontLeft = new A301Wrapper(new A301(CANPorts.fromBusId(1), 1), wheelConfig("frontLeft"));
SmartMotorController frontRight = new A301Wrapper(new A301(CANPorts.fromBusId(1), 2), wheelConfig("frontRight"));
SmartMotorController backLeft = new A301Wrapper(new A301(CANPorts.fromBusId(1), 3), wheelConfig("backLeft"));
SmartMotorController backRight = new A301Wrapper(new A301(CANPorts.fromBusId(1), 4), wheelConfig("backRight"));

// Each wheel's motor, then its location from the robot's center: X forward, Y left.
MecanumDriveConfig config = MecanumDriveConfig.create(this,
        frontLeft, new Translation2d(Inches.of(7), Inches.of(7)),
        frontRight, new Translation2d(Inches.of(7), Inches.of(-7)),
        backLeft, new Translation2d(Inches.of(-7), Inches.of(7)),
        backRight, new Translation2d(Inches.of(-7), Inches.of(-7)))
    .withWheelDiameter(Millimeters.of(104))
    .withGyro(gyro::getRotation3d) // e.g. the SystemCore's OnboardIMU
    .withMaximumWheelSpeed(MetersPerSecond.of(2.5))
    .withMaximumChassisSpeed(MetersPerSecond.of(2.5), DegreesPerSecond.of(360))
    .withTranslationController(new PIDController(4, 0, 0))
    .withRotationController(new PIDController(4, 0, 0))
    .withTelemetry("mecanum", TelemetryVerbosity.HIGH);

MecanumDrive drive = new MecanumDrive(config);
```

With the helper for the four wheel motors, which are built the same:

```java
private SmartMotorControllerConfig wheelConfig(String name) {
  return new SmartMotorControllerConfig(this)
      .withGearing(new MechanismGearing(27)) // the A301's 27:1 gearbox
      .withClosedLoopController(4, 0, 0)
      .withFeedforward(new SimpleMotorFeedforward(0, 1.44))
      // For simulation: a quarter of a 30 lb robot at the 104 mm wheel's radius.
      .withMomentOfInertia(KilogramSquareMeters.of(0.0092))
      .withZeroPower(MotorMode.BRAKE)
      .withTelemetry(name, TelemetryVerbosity.HIGH);
}
```

An A301 has no current limits. On its 27:1 gearbox, a 104 mm wheel tops out at about 2.7 m/s, so `withMaximumWheelSpeed` is set a little under that.

{% hint style="info" %}
The `ftc_robot` example ([Commands v2](../../../examples/commands2/ftc_robot), [Commands v3](../../../examples/commands3/ftc_robot)) is this drive in a complete FTC robot, with an intake and a flywheel, every motor an A301. It runs in simulation.
{% endhint %}

Invert a motor in its own config if it spins backward when driven forward. On most mecanum drives the right side motors are inverted.

## Closed loop and open loop

The drive can run its wheels two ways, and switches between them on its own:

| Way         | You give it                                | The wheels                                                                                                   |
| ----------- | ------------------------------------------ | ------------------------------------------------------------------------------------------------------------ |
| Closed loop | A `ChassisVelocities`, in meters per second and radians per second | Run at a velocity with each motor's PID and feedforward, so the robot drives at the speed asked for, whatever the battery voltage. |
| Open loop   | Three numbers from -1 to 1, as from a joystick | Run at a duty cycle, like WPILib's `MecanumDrive`. No gains needed, but the speed changes with the battery and the load.   |

Closed loop is what you want for autonomous, paths, drive to pose and anything that needs a known speed. Open loop is a good way to drive a new robot before its motors are tuned.

Open loop works the same way as WPILib's `MecanumDrive.driveCartesian`: x and y are clamped to [-1, 1] and given a 0.02 deadband, the duty cycles are scaled down together if any is above 1, then multiplied by the maximum output. `setDeadband` and `setMaxOutput` change those. Y is left positive and counterclockwise rotation is positive, the same as closed loop driving.

{% hint style="info" %}
An A301 always runs its closed loop on the SystemCore, and a Thrifty Nova can too, instead of on the motor controller. Before driving open loop, the drive stops those closed loops, so they can't overwrite the duty cycle on their next loop. The next closed loop command starts them again. You don't need to do anything for this.
{% endhint %}

## Commands

`MecanumDrive` has the same commands in Commands v2 and Commands v3. `drive` and `driveFieldRelative` are closed loop when given `ChassisVelocities`, and open loop when given three axes.

| Command or function                                    | What it does                                                                                                                                                  |
| ------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `drive(Supplier<ChassisVelocities>)`                   | Closed loop, **robot relative**, until interrupted.                                                                                                           |
| `driveFieldRelative(Supplier<ChassisVelocities>)`      | Closed loop, **field relative**, until interrupted.                                                                                                           |
| `drive(DoubleSupplier x, y, rotation)`                 | Open loop, robot relative: `driveCartesian(x, y, rotation)` every loop. Each axis is from -1 to 1.                                                            |
| `driveFieldRelative(DoubleSupplier x, y, rotation)`    | Open loop, field relative: `driveCartesian(x, y, rotation, heading)` every loop.                                                                              |
| `driveToPose(Pose2d)`                                  | Drives to a pose with the [drive to pose controllers](../reference/mechanism-configs/mecanum-drive-config.md#drive-to-pose-controllers) until interrupted, then stops. |
| `driveToPose(Pose2d, Distance, Angle)`                 | The same, ending once the robot is within the tolerances.                                                                                                     |
| `isNear(Pose2d, Distance, Angle)`                      | Whether the robot is within the tolerances of a pose.                                                                                                         |
| `stop()`                                               | Commands zero speed, closed loop.                                                                                                                             |

A [`SwerveInputStream`](../reference/swerve-input-stream/) drives a `MecanumDrive` too, with the same deadbands, scaling and heading modes as on a swerve drive: `SwerveInputStream.of(drive, x, y, rotation)`.

These are outlines of the class: `config` is the `MecanumDriveConfig` from above.

{% tabs %}
{% tab title="Commands v2" %}
```java
public class MecanumSubsystem extends SubsystemBase {
  private final MecanumDrive drive = new MecanumDrive(config);

  // Closed loop, field relative, from a SwerveInputStream.
  public Command driveFieldRelative(SwerveInputStream input) {
    return drive.driveFieldRelative(input);
  }

  // Open loop, field relative, straight from the sticks.
  public Command driveOpenLoop(CommandXboxController controller) {
    return drive.driveFieldRelative(
        () -> -controller.getLeftY(), () -> -controller.getLeftX(), () -> -controller.getRightX());
  }

  @Override
  public void periodic() {
    drive.updateTelemetry(); // also updates the pose estimate
  }

  @Override
  public void simulationPeriodic() {
    drive.simIterate();
  }
}
```
{% endtab %}

{% tab title="Commands v3" %}
```java
public class MecanumMechanism implements Mechanism {
  private final MecanumDrive drive = new MecanumDrive(config);

  // Closed loop, field relative, from a SwerveInputStream.
  public Command driveFieldRelative(SwerveInputStream input) {
    return drive.driveFieldRelative(input);
  }

  // Open loop, field relative: forward, left and counterclockwise, each from -1 to 1.
  public Command driveOpenLoop(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier turn) {
    return drive.driveFieldRelative(forward, left, turn);
  }

  public void periodic() { // call from Robot.robotPeriodic()
    drive.updateTelemetry(); // also updates the pose estimate
  }

  public void simulationPeriodic() { // Robot.simulationInit() runs this in its own Notifier
    drive.simIterate();
  }
}
```
{% endtab %}
{% endtabs %}

{% hint style="warning" %}
`updateTelemetry()` is what updates the pose estimate, so it must be called every loop even if you do not look at the telemetry.
{% endhint %}

A joystick's forward is negative Y and its right is positive X, so the sticks are negated: pushing forward drives forward, pushing left strafes left, and pushing the right stick left turns counterclockwise.

## Driving the wheels yourself

For anything the commands don't cover, the drive has these functions. Call them from your own command.

| Function                                                     | Loop   | What it does                                                                                                |
| ------------------------------------------------------------ | ------ | ----------------------------------------------------------------------------------------------------------- |
| `setRobotRelativeChassisSpeeds(ChassisVelocities)`           | Closed | Drives at a robot relative speed. An overload takes a feedforward `Force[]`, one per wheel, from a path planner. |
| `setFieldRelativeChassisSpeeds(ChassisVelocities)`           | Closed | Drives at a field relative speed.                                                                           |
| `setWheelVelocities(MecanumDriveWheelVelocities)`            | Closed | Drives each wheel at its own velocity.                                                                      |
| `driveCartesian(x, y, rotation)` and `driveCartesian(x, y, rotation, gyroAngle)` | Open | As WPILib's `MecanumDrive.driveCartesian`.                                                     |
| `drivePolar(magnitude, angle, rotation)`                     | Open   | As WPILib's `MecanumDrive.drivePolar`.                                                                      |
| `setWheelDutyCycles(fl, fr, rl, rr)`                         | Open   | Drives each wheel at its own duty cycle.                                                                    |
| `setWheelVoltages(fl, fr, rl, rr)`                           | Open   | Drives each wheel at its own voltage, as for characterizing the drive.                                     |
| `stopMotor()`                                                | Open   | Sets every duty cycle to 0.                                                                                 |

`MecanumDrive.driveCartesianIK(x, y, rotation)` returns the four duty cycles `driveCartesian` would use, without driving anything.

## Speed limits

<figure><img src="../.gitbook/assets/mech-mecanum-desaturation.png" alt="Two bar charts of the four wheel speeds for driving forward at 2 meters per second, left at 0.5 and turning at 1.5 radians per second. As asked for, the front right wheel needs 3.03 meters per second, above the 2.5 maximum. With withMaximumWheelSpeed of 2.5 all four are slowed by the same factor, so the front right is at 2.5."><figcaption><p>Wheel speeds before and after they are limited.</p></figcaption></figure>

When a move asks a wheel to go faster than [`withMaximumWheelSpeed`](../reference/mechanism-configs/mecanum-drive-config.md#speed-limits), every wheel is slowed by the same factor, so the robot still drives in the direction asked for, just slower. Driving diagonally while turning is where this happens most: the wheels that both drive and turn the robot add the two speeds together.

## Gains from simulation

The gains in the example were found by driving the drive in simulation and changing one gain at a time, the way [Tune a mecanum drive](../how-to-tuning/live-tuning/mecanum-drive.md) does on a real robot. The robot weighs 30 lb, has 104 mm wheels 14 inches apart each way, and each motor's moment of inertia is a quarter of the robot's mass at the wheel's radius.

| Wheel motors                        | Wheel kV | Wheel kP | Translation P | Rotation P |
| ----------------------------------- | -------- | -------- | ------------- | ---------- |
| FIRST A301, 27:1 gearbox            | 1.44     | 4        | 4             | 4          |
| NEO 550 on a SPARK MAX, 20:1, 30 A  | 1.31     | 1        | 6             | 6          |

kV is 12 V divided by the wheel's free speed in rotations per second: an A301 turns 13,500 RPM, so 8.33 wheel rotations per second through 27:1. kV and kP are in volts per wheel rotation per second. kS is 0, because the simulation has no friction: find it on the real robot.

<figure><img src="../.gitbook/assets/live-tuning-mecanum-drive.png" alt="A graph of wheel speed against time for the A301 drive asked for 1.5 meters per second. With kP 0 the wheels reach the setpoint in about 0.8 seconds, with kP 1 in about 0.5 seconds, and with kP 4 in under 0.3 seconds without overshooting."><figcaption><p>The A301 wheels with kV 1.44 and three values of kP.</p></figcaption></figure>

<figure><img src="../.gitbook/assets/mecanum-drive-to-pose-tuning.png" alt="A graph of distance driven against time for drive to pose 1 meter ahead. With translation P 1.5 the robot takes over 2 seconds; with 4 it settles in 0.8 seconds; with 8 it overshoots to 1.08 meters and comes back."><figcaption><p>Drive to pose with three translation gains.</p></figcaption></figure>

These are a starting point. Friction, a heavier robot and worn rollers change them: tune again on the real robot.

## Odometry, vision and simulation

Call `updateTelemetry()` every loop: it updates the pose estimate from the wheels and the gyro, or from [odometry pods](#odometry-pods) if the robot has them, as well as the telemetry. `getPose()` returns the estimate, `resetOdometry(pose)` moves it, and `zeroGyro()` makes the robot's current heading the field's forward.

Vision measurements are added with `addVisionMeasurement(pose, timestamp)`, or with standard deviations, as for WPILib's `MecanumDrivePoseEstimator`.

In simulation, call `simIterate()` every loop. Each wheel motor is simulated from its `DCMotor` and gearing, and the robot's heading comes from the simulated wheels instead of the gyro, so the drive works without a gyro in simulation.

## Odometry pods

Mecanum wheels slip, most of all when strafing, so a pose worked out from them drifts. FTC robots usually add odometry pods, also called dead wheels: small unpowered omni wheels sprung against the floor, each with an encoder. Nothing drives them, so they don't slip, and they read where the robot really went. With pods set, the drive works out its pose from them instead of from its wheels. The wheels still drive the robot.

### Two pods

Most robots have two pods. One reads forward (X) travel and the other reads left (Y) travel, and the heading comes from the gyro.

<figure><img src="../.gitbook/assets/mech-mecanum-odometry-pods.png" alt="A robot seen from above with an X pod 3 inches left of the center, reading forward, and a Y pod 4 inches behind the center, reading left. Beside it, the OdometryPods.twoPods call that describes them: each pod's Encoder and location."><figcaption><p>Each pod is its encoder and where it touches the floor.</p></figcaption></figure>

### Setting up each pod's encoder

A pod's encoder is a relative quadrature encoder. Its A and B signal wires go to two DIO ports on the SystemCore, and WPILib's `Encoder` reads them. YAMS reads each pod's `getDistance()` in meters, so set up each `Encoder` first:

```java
import org.wpilib.hardware.discrete.CounterBase.EncodingType;
import org.wpilib.hardware.rotation.Encoder;

// The pods' wheel diameter, and the encoder's rated pulses per revolution.
private static final Distance POD_WHEEL_DIAMETER = Millimeters.of(32);
private static final double POD_PULSES_PER_REVOLUTION = 500;

// A on DIO 0, B on DIO 1. false: not reversed. X4: count every edge.
private final Encoder xEncoder = new Encoder(0, 1, false, EncodingType.X4);
// A on DIO 2, B on DIO 3, reversed because this pod counts down when the robot moves left.
private final Encoder yEncoder = new Encoder(2, 3, true, EncodingType.X4);

// In the constructor:
for (Encoder encoder : new Encoder[] {xEncoder, yEncoder}) {
  // Meters the pod's wheel rolls per pulse.
  encoder.setDistancePerPulse(Math.PI * POD_WHEEL_DIAMETER.in(Meters) / POD_PULSES_PER_REVOLUTION);
  encoder.setRateWindow(20); // milliseconds
}
```

Each setting:

| Setting                        | What to set                                                                                                                                                                                                                                                           |
| ------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| The DIO ports                  | The `Encoder`'s first two arguments: the ports its A and B wires are plugged into.                                                                                                                                                                                   |
| Reverse direction              | The X pod must count up when the robot moves forward, and the Y pod when it moves left. Push the robot by hand and watch `getDistance()`. If a pod counts the wrong way, pass `true` as the third argument, or call `setReverseDirection(true)`.                       |
| Encoding type                  | `EncodingType.X4`, the default, counts the rising and falling edges of both signals, for four times the resolution of `X1`. Use it unless the encoder's signals are too noisy for it. Distance per pulse stays the same for any encoding type: WPILib accounts for it. |
| Distance per pulse             | The pod wheel's circumference in meters over the encoder's rated pulses per revolution, also called cycles per revolution. Measure the pod wheel's diameter, since pod wheels come in different sizes. A datasheet that gives counts per revolution with every edge counted, as FTC's "ticks per revolution" do, means four times the pulses: divide it by 4. |
| Rate window                    | How many milliseconds `getRate()` averages over, from 5 to 255. The default is 50. A shorter window follows speed changes sooner but is noisier. YAMS reads only the distance, so this matters for your own use of `getRate()`, such as logging.                    |

To check the distance per pulse, push the robot forward 1 meter along a tape measure: the X pod's `getDistance()` should read close to 1.

### Setting up the pods

Give the drive each pod's `Encoder` and where the pod's wheel touches the floor, from the robot's center (X forward, Y left), as a `Translation2d`:

```java
import yams.core.mechanisms.mecanum.OdometryPods;

config.withOdometryPods(OdometryPods.twoPods(
    xEncoder, new Translation2d(Inches.of(0), Inches.of(3)),
    yEncoder, new Translation2d(Inches.of(-4), Inches.of(0))));
```

The location matters because a pod that is off the robot's center rolls when the robot turns in place. The drive takes that roll out using the pod's location and how far the gyro turned, so only real travel moves the pose. To check the locations, spin the robot in place a few times: the pose should stay where it started. If it drifts in a circle, measure the pods again.

### Three pods

Some robots have three pods: two reading forward on either side of the center, and one reading left. They measure the heading themselves, from how differently the two forward pods roll, so odometry doesn't use the gyro. The further apart the forward pods are, the more precise the heading. Set up each encoder the same way.

```java
config.withOdometryPods(OdometryPods.threePods(
    leftEncoder, new Translation2d(Inches.of(0), Inches.of(6)),
    rightEncoder, new Translation2d(Inches.of(0), Inches.of(-6)),
    yEncoder, new Translation2d(Inches.of(-4), Inches.of(0))));
```

`threePods` throws an `IllegalArgumentException` if the two forward pods are the same distance from the center sideways, since then they can't see the robot turn.

### What changes with pods

`getPose()`, `resetOdometry(pose)`, `zeroGyro()`, vision measurements and drive to pose all work the same, on the pose from the pods. `getRobotRelativeSpeed()` still comes from the wheels.

In simulation, YAMS moves each pod's encoder with WPILib's `EncoderSim`, by how far its spot on the simulated robot moved, and sets its rate. The encoders count as they would on the robot, so `getDistance()` and `getRate()` work in simulation too.

## Telemetry

The drive publishes under `NT:/Mechanisms/<name>`:

| Key                                                   | Verbosity | What it is                                                            |
| ----------------------------------------------------- | --------- | --------------------------------------------------------------------- |
| `pose`, `rotation`, `gyro`                            | `LOW`     | The pose estimate, its rotation and the gyro's heading.               |
| `chassis/desired`, `chassis/current`                  | `LOW`     | The robot relative speed asked for and the measured one.              |
| `wheels/desired`, `wheels/current`                    | `LOW`     | Every wheel's velocity asked for and measured, as a `MecanumDriveWheelVelocities`. |
| `maxWheelVelocity`                                    | `LOW`     | The maximum wheel speed, if set.                                      |
| `chassis/field`, `wheels/positions`                   | `MID`     | The field relative speed and the distance each wheel has driven.      |
| `field`                                               | any       | A `Field2d` with the robot.                            |
| `motors/<motor>/...`                                  | the motor's own | Each wheel motor's telemetry, by the name given to its `withTelemetry(...)`. |

At `HIGH` verbosity the drive also publishes the live tuning keys: see [Tune a mecanum drive](../how-to-tuning/live-tuning/mecanum-drive.md). For a robot driven open loop, `wheels/desired` is the duty cycles times the maximum wheel speed, or 0 without one.

To choose each field yourself, pass a `MecanumDriveTelemetryConfig` to `withTelemetry(name, config)`. It has `withPose()`, `withRotation()`, `withGyro()`, `withCurrentWheelVelocities()`, `withDesiredWheelVelocities()`, `withWheelPositions()`, the chassis speed fields and `withDataLogName(...)`, and works the same way as the [swerve drive telemetry config](telemetry.md#swerve-drive-telemetry).

## Code reference

* [`MecanumDrive`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/mecanum/MecanumDrive.java)
* [`MecanumDriveConfig`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/config/MecanumDriveConfig.java)
* [`OdometryPods`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/mecanum/OdometryPods.java)
* [`MecanumDriveTelemetryConfig`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/telemetry/MecanumDriveTelemetryConfig.java)
