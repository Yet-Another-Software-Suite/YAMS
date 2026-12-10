---
icon: steering-wheel
---

# Drive commands and functions

This page covers how to drive a [`SwerveDrive`](./):

* its commands, and the functions they're built on
* field and robot relative speeds
* driving from a controller, and locking the wheels
* what the drive can tell you about itself

`config` in the examples is the [`SwerveDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config) from [Basic swerve config](./#basic-swerve-config).

## Commands

[`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) has the same commands and functions in Commands v2 and Commands v3.

| Command or function                    | Commands v2 | Commands v3 | What it does                                                                                                                                                                 |
| -------------------------------------- | ----------- | ----------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`drive(Supplier<ChassisVelocities>)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#commands)   | ✅           | ✅           | Drives with **robot relative** speeds until interrupted.                                                                                                                     |
| [`driveToPose(Pose2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#commands)                  | ✅           | ✅           | Drives to a pose until interrupted, then stops the drive. See [Auto-align](auto-align-and-paths.md#auto-align). |
| [`driveToPose(Pose2d, Distance, Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#commands) | ✅           | ✅           | The same, ending once the robot is within the tolerances.                                                                                                                    |
| [`isNear(Pose2d, Distance, Angle)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#commands)      | ✅           | ✅           | Whether the robot is within the tolerances of a pose.                                                                                                                        |
| [`stop()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#commands)                               | ✅           | ✅           | Commands zero speed.                                                                                                                                                         |

Field relative driving from a controller is a command you write around a [`SwerveInputStream`](../../reference/swerve-input-stream/). These are outlines of the class: `config` is the [`SwerveDriveConfig`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive-config) from above.

{% tabs %}
{% tab title="Commands v2" %}
For example:

```java
public class SwerveSubsystem extends SubsystemBase
{
  private final SwerveDrive drive = new SwerveDrive(config);

  public Command driveFieldRelative(SwerveInputStream input)
  {
    return run(() -> drive.setFieldRelativeChassisSpeeds(input.get()));
  }

  @Override
  public void periodic()
  {
    drive.updateTelemetry(); // also updates the pose estimate
  }

  @Override
  public void simulationPeriodic()
  {
    drive.simIterate();
  }
}
```
{% endtab %}

{% tab title="Commands v3" %}
```java
public class SwerveMechanism implements Mechanism
{
  private final SwerveDrive drive = new SwerveDrive(config);

  public Command driveFieldRelative(SwerveInputStream input)
  {
    return run(coroutine -> {
      while (true)
      {
        drive.setFieldRelativeChassisSpeeds(input.get());
        coroutine.yield();
      }
    }).named("Drive");
  }

  public void periodic() // call from Robot.robotPeriodic()
  {
    drive.updateTelemetry(); // also updates the pose estimate
  }

  public void simulationPeriodic() // Robot.simulationInit() runs this in its own Notifier
  {
    drive.simIterate();
  }
}
```
{% endtab %}
{% endtabs %}

{% hint style="warning" %}
[`updateTelemetry()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#lifecycle) is what updates the pose estimate, so it must be called every loop even if you do not look at the telemetry.
{% endhint %}

## Drive functions

These set what the drive does and return at once. They are what the commands above are built on.

* **[`setFieldRelativeChassisSpeeds(ChassisVelocities)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving)**: Drive with speeds measured against the field. This is what a [`SwerveInputStream`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream) gives you.
* **[`setRobotRelativeChassisSpeeds(ChassisVelocities)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving)**: Drive with speeds measured against the robot. An overload adds a feedforward force per module, for path followers.
* **[`setSwerveModuleStates(SwerveModuleVelocity[])`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving)**: Set every module directly, skipping the kinematics.
* **[`lockPose()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving)**: Turn the wheels into an X so the robot is hard to push.
* **[`resetOdometry(Pose2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)**: Tell the drive where it is. The gyro keeps its reading.
* **[`zeroOdometryHeading()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro)**: Make the direction the robot faces now the new zero heading.
* **[`addVisionMeasurement(Pose2d, double)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)**: Correct the pose estimate with a vision measurement.

## Field relative and robot relative speeds

Inside, [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) always drives the modules with robot-relative speeds.

* [`setFieldRelativeChassisSpeeds`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving) turns the requested speeds into the robot's frame with [`getRotation()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro): the robot's rotation from odometry (the heading of [`getPose()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)). Then it uses the same code as robot-relative callers.
* [`getFieldRelativeSpeed()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose), driving to a pose, and [`SwerveInputStream`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream)'s heading control use the same rotation. So a vision correction to the pose's heading also corrects which way "forward" is. Without vision, it's the gyro's heading.
* [`resetOdometry(pose)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose) and [`zeroOdometryHeading()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro) reset that rotation and leave the gyro alone. The pose estimator keeps the offset between the two.

For example:

```java
drive.setFieldRelativeChassisSpeeds(new ChassisVelocities(1.0, 0, 0));
```

{% hint style="info" %}
[`SwerveInputStream`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream) is the recommended way to turn raw joystick axes into a field-relative `ChassisVelocities` supplier. It handles deadbanding, axis cubing and alliance-relative flipping, so you don't have to write that math by hand. See [Swerve Input Stream](../../reference/swerve-input-stream/) for the full picture, or the [tutorial](../../tutorials/swerve-drive/) for a worked example.
{% endhint %}

A Commands v2 fragment, in the subsystem's constructor. `controller` is a `CommandGamepad`:

```java
SwerveInputStream input =
    SwerveInputStream.of(drive, () -> -controller.getLeftY(), () -> -controller.getLeftX())
        .withControllerRotationAxis(() -> -controller.getRightX());
// SwerveInputStream output is field relative.
setDefaultCommand(run(() -> drive.setFieldRelativeChassisSpeeds(input.get())));
```

## Lock the wheels (X pattern)

[`SwerveDrive.lockPose()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving) turns every wheel to point at the robot center (each module's angle from its [`withLocation(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods) without driving it. On a rectangular chassis the four wheels form an X, so the robot resists being pushed. Call it every loop for as long as the lock should hold:

{% tabs %}
{% tab title="Commands v2" %}
```java
public Command lockPose() {
  return run(drive::lockPose).withName("Lock Pose");
}
```
{% endtab %}

{% tab title="Commands v3" %}
```java
public Command lock() {
  return run(coroutine -> {
    while (true) {
      drive.lockPose();
      coroutine.yield();
    }
  }).named("Swerve Lock");
}
```
{% endtab %}
{% endtabs %}

In Java, each module is locked through [`SwerveModule.setAzimuthAngle(Rotation2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module#control), which uses [`SwerveModuleConfig.getLockedState(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#state-helpers).

* Unlike a normal zero-speed state, the lock skips the module's [velocity deadband](swerve-module.md#velocity-deadband), which would otherwise hold the wheels where they are. So the wheels actually turn into the X.
* With optimization on, each wheel turns to whichever is nearer, the lock angle or its opposite, since both hold the robot the same way.
* C++ `LockPose()` does the same through `SwerveModule::SetAzimuthAngle(...)`.

To turn every module to exactly one angle without driving, as the azimuth live tuning does, send zero speed states with `force` set to `true` through [`setSwerveModuleStates(states, true)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving) (C++ `SetSwerveModuleStates(states, true)`). Forced states skip optimization and the velocity deadband.

{% hint style="info" %}
[`lockPose()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#driving) is not compatible with AdvantageKit, like the other [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) methods that command the modules directly.
{% endhint %}

## Where the robot is

* **[`getPose()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)**: The estimated position and heading on the field.
* **[`getRobotRelativeSpeed()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose), [`getFieldRelativeSpeed()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)**: How the robot is moving now.
* **[`getModuleStates()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose), [`getModulePositions()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)**: Each wheel's speed and angle, and how far it has rolled.
* **[`getRotation()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro)**: The robot's rotation from odometry, the heading of [`getPose()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose).
* **[`getGyroRotation3d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro)**: The robot's attitude from the gyro.
* **[`getDistanceFromPose(Pose2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#auto-align-drive-to-pose), [`getAngleDifferenceFromPose(Pose2d)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#auto-align-drive-to-pose)**: How far the robot is from a pose.
* **[`getField2d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)**: The `Field2d` the drive publishes its pose to. Use this one instead of making your own.
