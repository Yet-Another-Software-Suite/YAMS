---
icon: car-side
---

# Mecanum Drive

This page explains how `MecanumDrive` works and what it can do. Every `MecanumDriveConfig` option is on the [MecanumDriveConfig](../reference/mechanism-configs/mecanum-drive-config.md) page.

## How a mecanum drive works

A mecanum wheel has rollers set at 45 degrees around its rim. Each wheel pushes the robot both forward and sideways, so by spinning the four wheels at different speeds the robot can drive in any direction and turn at the same time, without steering anything.

You tell the drive how the whole robot should move, as a `ChassisVelocities`: forward speed, sideways speed and turn rate. The drive's kinematics, WPILib's `MecanumDriveKinematics` built from where each wheel is, turn that into a speed for every wheel. Going the other way, the drive adds up how far each wheel has rolled and combines it with the gyro to estimate where the robot is on the field, with WPILib's `MecanumDrivePoseEstimator`. That pose is what makes field relative driving, drive to pose and path following possible.

Every wheel needs its own motor. To strafe left, the front left and rear left wheels turn opposite ways, so the two wheels on a side can't share one motor the way a tank drive's can.

## Why `MecanumDrive` is simpler than `SwerveDrive`

A swerve module steers and drives, so `SwerveDrive` is built from `SwerveModule`s, each with two motors and its own config. A mecanum wheel only drives, so `MecanumDrive` takes the four wheel motors straight away: one `SmartMotorController` per wheel. If a wheel's gearbox has two motors, add the second as a [follower](../reference/editor/config/followers.md) of the first, in that motor's `SmartMotorControllerConfig`.

The wheels are always in front left, front right, rear left, rear right order (FL, FR, RL, RR), the order WPILib's `MecanumDriveKinematics` takes them in. X is forward, Y is left and counterclockwise rotation is positive.

## Basic mecanum config

Robot code imports `SmartMotorControllerConfig`, `MecanumDriveConfig` and `MecanumDrive` from the command framework package that matches your vendordep, and everything else from `yams.core`:

{% tabs %}
{% tab title="Commands v2" %}
```java
import yams.commands2.config.MecanumDriveConfig;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mecanum.MecanumDrive;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
```
{% endtab %}

{% tab title="Commands v3" %}
```java
import yams.commands3.config.MecanumDriveConfig;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mecanum.MecanumDrive;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
```

In Commands v3, `this` is your `Mechanism` instead of a `Subsystem`.
{% endtab %}
{% endtabs %}

A fragment for your subsystem's or mechanism's constructor. `frontLeftSpark` and the others are your motor controllers, `gyro` is your gyro, and the gains are placeholders:

```java
SmartMotorController frontLeft = new SparkWrapper(frontLeftSpark, DCMotor.getNEO(1), wheelConfig("frontLeft"));
SmartMotorController frontRight = new SparkWrapper(frontRightSpark, DCMotor.getNEO(1), wheelConfig("frontRight"));
SmartMotorController rearLeft = new SparkWrapper(rearLeftSpark, DCMotor.getNEO(1), wheelConfig("rearLeft"));
SmartMotorController rearRight = new SparkWrapper(rearRightSpark, DCMotor.getNEO(1), wheelConfig("rearRight"));

// Each wheel's motor, then its location from the robot's center: X forward, Y left.
MecanumDriveConfig config = MecanumDriveConfig.create(this,
        frontLeft, new Translation2d(Inches.of(12), Inches.of(11)),
        frontRight, new Translation2d(Inches.of(12), Inches.of(-11)),
        rearLeft, new Translation2d(Inches.of(-12), Inches.of(11)),
        rearRight, new Translation2d(Inches.of(-12), Inches.of(-11)))
    .withWheelDiameter(Inches.of(6))
    .withGyro(gyro::getRotation3d) // e.g. a Pigeon2 or the SystemCore's OnboardIMU
    .withMaximumChassisSpeed(MetersPerSecond.of(3.5), DegreesPerSecond.of(360))
    .withMaximumWheelSpeed(MetersPerSecond.of(4))
    .withTranslationController(new PIDController(2, 0, 0))
    .withRotationController(new PIDController(4, 0, 0))
    .withTelemetry("mecanum", TelemetryVerbosity.HIGH);

MecanumDrive drive = new MecanumDrive(config);
```

With the helper for the four wheel motors, which are built the same:

```java
private SmartMotorControllerConfig wheelConfig(String name) {
  return new SmartMotorControllerConfig(this)
      .withGearing(new MechanismGearing(10.71))
      .withClosedLoopController(0.4, 0, 0)
      .withFeedforward(new SimpleMotorFeedforward(0, 1.36))
      .withStatorCurrentLimit(Amps.of(40))
      .withTelemetry(name, TelemetryVerbosity.HIGH);
}
```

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
Some motor controllers, such as the Thrifty Nova, can run their closed loop on the SystemCore instead of on the controller. Before driving open loop, the drive stops those closed loops, so they can't overwrite the duty cycle on their next loop. The next closed loop command starts them again. You don't need to do anything for this.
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

When a move asks a wheel to go faster than [`withMaximumWheelSpeed`](../reference/mechanism-configs/mecanum-drive-config.md#speed-limits), every wheel is slowed by the same factor, so the robot still drives in the direction asked for, just slower. Driving diagonally while turning is where this happens most: the wheels that both drive and turn the robot add the two speeds together.

## Odometry, vision and simulation

Call `updateTelemetry()` every loop: it updates the pose estimate from the wheels and the gyro, as well as the telemetry. `getPose()` returns the estimate, `resetOdometry(pose)` moves it, and `zeroGyro()` makes the robot's current heading the field's forward.

Vision measurements are added with `addVisionMeasurement(pose, timestamp)`, or with standard deviations, as for WPILib's `MecanumDrivePoseEstimator`.

In simulation, call `simIterate()` every loop. Each wheel motor is simulated from its `DCMotor` and gearing, and the robot's heading comes from the simulated wheels instead of the gyro, so the drive works without a gyro in simulation.

## Telemetry

The drive publishes under `NT:/Mechanisms/<name>`:

| Key                                                   | Verbosity | What it is                                                            |
| ----------------------------------------------------- | --------- | --------------------------------------------------------------------- |
| `pose`, `rotation`, `gyro`                            | `LOW`     | The pose estimate, its rotation and the gyro's heading.               |
| `chassis/desired`, `chassis/current`                  | `LOW`     | The robot relative speed asked for and the measured one.              |
| `wheels/desired`, `wheels/current`                    | `LOW`     | Every wheel's velocity asked for and measured, as a `MecanumDriveWheelVelocities`. |
| `maxWheelVelocity`                                    | `LOW`     | The maximum wheel speed, if set.                                      |
| `chassis/field`, `wheels/positions`                   | `MID`     | The field relative speed and the distance each wheel has driven.      |
| `field`                                               | any       | A `Field2d` with the robot and its wheels.                            |
| `motors/<motor>/...`                                  | the motor's own | Each wheel motor's telemetry, by the name given to its `withTelemetry(...)`. |

At `HIGH` verbosity the drive also publishes the live tuning keys: see [Tune a mecanum drive](../how-to-tuning/live-tuning/mecanum-drive.md). For a robot driven open loop, `wheels/desired` is the duty cycles times the maximum wheel speed, or 0 without one.

To choose each field yourself, pass a `MecanumDriveTelemetryConfig` to `withTelemetry(name, config)`. It has `withPose()`, `withRotation()`, `withGyro()`, `withCurrentWheelVelocities()`, `withDesiredWheelVelocities()`, `withWheelPositions()`, the chassis speed fields and `withDataLogName(...)`, and works the same way as the [swerve drive telemetry config](telemetry.md#swerve-drive-telemetry).

## Code reference

* [`MecanumDrive`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/mecanum/MecanumDrive.java)
* [`MecanumDriveConfig`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/mechanisms/config/MecanumDriveConfig.java)
* [`MecanumDriveTelemetryConfig`](https://github.com/Yet-Another-Software-Suite/YAMS/blob/master/yams/java/yams/core/telemetry/MecanumDriveTelemetryConfig.java)
