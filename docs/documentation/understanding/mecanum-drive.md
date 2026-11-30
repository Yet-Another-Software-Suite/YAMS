---
icon: car-side
---

# Mecanum Drive

This page explains how [`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) works and what it can do. Every [`MecanumDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config) option is on the [MecanumDriveConfig](../reference/mechanism-configs/mecanum-drive-config.md) page.

## How a mecanum drive works

<figure><img src="../.gitbook/assets/mech-mecanum-how.png" alt="A flow diagram. You ask for a ChassisVelocities with vx, vy and omega. The kinematics, built from the wheel locations, turn it into four wheel speeds, one per motor, with no steering. Odometry combines wheel travel and the gyro into the robot&#x27;s pose, which feeds field relative driving, drive to pose and paths."><figcaption><p>From one chassis velocity to four wheels, and back to a pose.</p></figcaption></figure>

A mecanum wheel has rollers set at 45 degrees around its rim. Each wheel pushes the robot both forward and sideways, so by spinning the four wheels at different speeds the robot can drive in any direction and turn at the same time, without steering anything.

You tell the drive how the whole robot should move, as a `ChassisVelocities`: forward speed, sideways speed and turn rate. The drive's kinematics, WPILib's `MecanumDriveKinematics` built from where each wheel is, turn that into a speed for every wheel. Going the other way, the drive adds up how far each wheel has rolled and combines it with the gyro to estimate where the robot is on the field, with WPILib's `MecanumDrivePoseEstimator`. That pose is what makes field relative driving, drive to pose and path following possible.

Every wheel needs its own motor. To strafe left, the front left and back left wheels turn opposite ways, so the two wheels on a side can't share one motor the way a tank drive's can.

<figure><img src="../.gitbook/assets/mech-mecanum-directions.png" alt="Three robots seen from above with the front up. Forward: every wheel spins forward. Strafe left: the front left and back right wheels spin back, the front right and back left forward. Turn counterclockwise: the left wheels spin back and the right wheels forward."><figcaption><p>Which way each wheel spins to drive forward, strafe left and turn.</p></figcaption></figure>

Mecanum drives are most common on FTC robots, which weigh 30 lb or less. The examples on this page are for one: four FIRST A301s on their 27:1 gearbox, 104 mm wheels, and the wheels 14 inches apart each way.

## The wheels

[`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) takes one [`SmartMotorController`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller) per wheel. If a wheel's gearbox has two motors, add the second as a [follower](../reference/editor/config/followers.md) of the first, in that motor's [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config).

The wheels are always in front left, front right, back left, back right order (FL, FR, BL, BR), the order WPILib's `MecanumDriveKinematics` takes them in. X is forward, Y is left and counterclockwise rotation is positive. Each wheel is given as its motor and its location from the robot's center:

<figure><img src="../.gitbook/assets/mech-mecanum-locations.png" alt="A robot seen from above with X forward and Y left from its center. The front left wheel is at 7, 7 inches, the front right at 7, minus 7, the back left at minus 7, 7 and the back right at minus 7, minus 7. Beside it, MecanumDriveConfig.create takes each wheel&#x27;s motor followed by a Translation2d of its location."><figcaption><p>Each wheel's motor and location.</p></figcaption></figure>

## Basic mecanum config

Robot code imports [`SmartMotorControllerConfig`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config), [`MecanumDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config) and [`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) from the command framework package that matches your vendordep, the rest of YAMS from `yams.core`, and the units, controllers and geometry from WPILib:

{% tabs %}
{% tab title="Commands v2" %}
```java
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Millimeters;

import com.revrobotics.spark.A301;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Translation2d;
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
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Millimeters;

import com.revrobotics.spark.A301;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Translation2d;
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

A fragment for your subsystem's or mechanism's constructor, for the FTC robot above. `gyro` is your gyro, and the A301s are on the MotionCore's first CAN port, `CANPort.CAN_D0`. The gains were found in simulation: see [Gains from simulation](#gains-from-simulation).

```java
SmartMotorController frontLeft = new A301Wrapper(new A301(CANPort.CAN_D0, 1), wheelConfig("frontLeft"));
SmartMotorController frontRight = new A301Wrapper(new A301(CANPort.CAN_D0, 2), wheelConfig("frontRight"));
SmartMotorController backLeft = new A301Wrapper(new A301(CANPort.CAN_D0, 3), wheelConfig("backLeft"));
SmartMotorController backRight = new A301Wrapper(new A301(CANPort.CAN_D0, 4), wheelConfig("backRight"));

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

An A301 has no current limits. On its 27:1 gearbox, a 104 mm wheel tops out at about 2.7 m/s, so [`withMaximumWheelSpeed`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#wheels-and-speeds) is set a little under that.

{% hint style="info" %}
The `ftc_robot` example ([Commands v2](../../../examples/commands2/ftc_robot), [Commands v3](../../../examples/commands3/ftc_robot)) is this drive in a complete FTC robot, with an intake and a flywheel, every motor an A301. It runs in simulation.
{% endhint %}

If a motor spins backward when driven forward, invert it in its own config with [`withMotorInverted(true)`](https://yams.yassrobotics.com/api-reference/java-reference/motor-controllers/smart-motor-controller-config#builder-methods-motor-settings). On most mecanum drives the right side motors are inverted.

## Closed loop and open loop

The drive can run its wheels two ways, and switches between them on its own:

| Way         | You give it                                | The wheels                                                                                                   |
| ----------- | ------------------------------------------ | ------------------------------------------------------------------------------------------------------------ |
| Closed loop | A `ChassisVelocities`, in meters per second and radians per second | Run at a velocity with each motor's PID and feedforward, so the robot drives at the speed asked for, whatever the battery voltage. |
| Open loop   | Three numbers from -1 to 1, as from a joystick | Run at a duty cycle, a fraction of full power from -1 to 1, like WPILib's [`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive). No gains needed, but the speed changes with the battery and the load.   |

Closed loop is what you want for autonomous, paths, drive to pose and anything that needs a known speed. Open loop is a good way to drive a new robot before its motors are tuned.

Open loop works the same way as WPILib's [`MecanumDrive.driveCartesian`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop): x and y are clamped to [-1, 1] and given a 0.02 deadband, the duty cycles are scaled down together if any is above 1, then multiplied by the maximum output. [`setDeadband`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop) and [`setMaxOutput`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop) change those. Y is left positive and counterclockwise rotation is positive, the same as closed loop driving.

{% hint style="info" %}
An A301 always runs its closed loop on the SystemCore, and a Thrifty Nova can too, instead of on the motor controller. Before driving open loop, the drive stops those closed loops, so they can't overwrite the duty cycle on their next loop. The next closed loop command starts them again. You don't need to do anything for this.
{% endhint %}

## Commands

[`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) has the same commands in Commands v2 and Commands v3. [`drive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#commands) and [`driveFieldRelative`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#commands) are closed loop when given `ChassisVelocities`, and open loop when given three axes.

| Command or function                                    | What it does                                                                                                                                                  |
| ------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`drive(Supplier<ChassisVelocities>)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#commands)                   | Closed loop, **robot relative**, until interrupted.                                                                                                           |
| [`driveFieldRelative(Supplier<ChassisVelocities>)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#commands)      | Closed loop, **field relative**, until interrupted.                                                                                                           |
| [`drive(DoubleSupplier x, y, rotation)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#commands)                 | Open loop, robot relative: [`driveCartesian(x, y, rotation)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop) every loop. Each axis is from -1 to 1.                                                            |
| [`driveFieldRelative(DoubleSupplier x, y, rotation)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#commands)    | Open loop, field relative: [`driveCartesian(x, y, rotation, heading)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop) every loop.                                                                              |
| [`driveToPose(Pose2d)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#commands)                                  | Drives to a pose with the [drive to pose controllers](../reference/mechanism-configs/mecanum-drive-config.md#drive-to-pose-controllers) until interrupted, then stops. |
| [`driveToPose(Pose2d, Distance, Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#commands)                 | The same, ending once the robot is within the tolerances.                                                                                                     |
| [`isNear(Pose2d, Distance, Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#auto-align-drive-to-pose)                      | Whether the robot is within the tolerances of a pose.                                                                                                         |
| [`stop()`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-closed-loop)                                               | Commands zero speed, closed loop.                                                                                                                             |

A [`SwerveInputStream`](../reference/swerve-input-stream/) drives a [`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) too, with the same deadbands, scaling and heading modes as on a swerve drive: [`SwerveInputStream.of(drive, x, y, rotation)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream).

These are outlines of the class: `config` is the [`MecanumDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config) from above.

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
[`updateTelemetry()`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#telemetry-and-simulation) is what updates the pose estimate, so it must be called every loop even if you do not look at the telemetry.
{% endhint %}

A joystick's forward is negative Y and its right is positive X, so the sticks are negated: pushing forward drives forward, pushing left strafes left, and pushing the right stick left turns counterclockwise.

## Driving the wheels yourself

For anything the commands don't cover, call the drive's functions from your own command: closed loop [`setRobotRelativeChassisSpeeds`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-closed-loop), [`setFieldRelativeChassisSpeeds`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-closed-loop) and [`setWheelVelocities`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-closed-loop), or open loop [`driveCartesian`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop), [`drivePolar`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop), [`setWheelDutyCycles`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop) and [`setWheelVoltages`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#driving-open-loop), as WPILib's [`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) does. [MecanumDrive](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive) in the API reference lists them all.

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

Call [`updateTelemetry()`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#telemetry-and-simulation) every loop: it updates the pose estimate from the wheels and the gyro, or from [odometry pods](#odometry-pods) if the robot has them, as well as the telemetry. [`getPose()`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#odometry-and-vision) returns the estimate, [`resetOdometry(pose)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#odometry-and-vision) moves it, and [`zeroGyro()`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#gyro) makes the robot's current heading the field's forward.

Vision measurements are added with [`addVisionMeasurement(pose, timestamp)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#odometry-and-vision), or with standard deviations, as for WPILib's `MecanumDrivePoseEstimator`.

In simulation, call [`simIterate()`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#telemetry-and-simulation) every loop. Each wheel motor is simulated from its `DCMotor` and gearing, and the robot's heading comes from the simulated wheels instead of the gyro, so the drive works without a gyro in simulation.

## Odometry pods

Mecanum wheels slip, most of all when strafing, so a pose worked out from them drifts. FTC robots usually add odometry pods, also called dead wheels: small unpowered omni wheels sprung against the floor, each with an encoder. Nothing drives them, so they don't slip, and they read where the robot really went. With pods set with [`withOdometryPods(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#odometry-pods), the drive works out its pose from them instead of from its wheels. The wheels still drive the robot, and [`getRobotRelativeSpeed()`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#odometry-and-vision) still comes from them.

Each pod is a WPILib `Encoder` reading meters, and where the pod touches the floor. Most robots have two: one reading forward (X), one reading left (Y), with the heading from the gyro. Three pods, two reading forward on either side of the center, measure the heading themselves. A pod that is off center rolls when the robot turns in place, and the drive takes that out using the pod's location.

[`getPose()`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#odometry-and-vision), [`resetOdometry(pose)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#odometry-and-vision), [`zeroGyro()`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive#gyro), vision measurements and drive to pose all work the same on the pose from the pods. In simulation, YAMS moves each pod's encoder with WPILib's `EncoderSim`.

[How do I set up odometry pods?](../how-to-motor-controllers-and-sensors/how-do-i-set-up-odometry-pods.md) walks through wiring the encoders, setting them up and checking the pose on the robot.

## Telemetry

The drive publishes its pose, the gyro's heading, its chassis and wheel speeds and a `Field2d` under `NT:/Mechanisms/<name>`, and each wheel motor's own telemetry under `motors/<motor>`. [Mecanum drive telemetry](telemetry.md#mecanum-drive-telemetry) lists every key and its verbosity. At `HIGH` verbosity the drive also publishes the live tuning keys: see [Tune a mecanum drive](../how-to-tuning/live-tuning/mecanum-drive.md).

## Code reference

* [`MecanumDrive`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/mecanum/MecanumDrive.java)
* [`MecanumDriveConfig`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/config/MecanumDriveConfig.java)
* [`OdometryPods`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/mecanum/OdometryPods.java)
* [`MecanumDriveTelemetryConfig`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/telemetry/MecanumDriveTelemetryConfig.java)
