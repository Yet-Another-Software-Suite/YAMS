---
icon: steering-wheel
---

# Driving

This page covers how to drive a [`SwerveDrive`](./): its commands, the functions they are built on, field and robot relative speeds, driving from a controller, locking the wheels, and what the drive can tell you about itself. `config` in the examples is the `SwerveDriveConfig` from [Basic swerve config](./#basic-swerve-config).

## Commands

`SwerveDrive` has the same commands and functions in Commands v2 and Commands v3.

| Command or function                    | Commands v2 | Commands v3 | What it does                                                                                                                                                                 |
| -------------------------------------- | ----------- | ----------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`drive(Supplier<ChassisVelocities>)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#drive%28java.util.function.Supplier%29)   | ✅           | ✅           | Drives with **robot relative** speeds until interrupted.                                                                                                                     |
| [`driveToPose(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d%29)                  | ✅           | ✅           | Drives to a pose until interrupted, then stops the drive. See [Auto-align](auto-align-and-paths.md#auto-align). |
| [`driveToPose(Pose2d, Distance, Angle)`](https://javadocs.yassrobotics.com/yams/yams/commands2/swerve/SwerveDrive.html#driveToPose%28org.wpilib.math.geometry.Pose2d,org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29) | ✅           | ✅           | The same, ending once the robot is within the tolerances.                                                                                                                    |
| [`isNear(Pose2d, Distance, Angle)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#isNear%28org.wpilib.math.geometry.Pose2d,org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29)      | ✅           | ✅           | Whether the robot is within the tolerances of a pose.                                                                                                                        |
| [`stop()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#stop%28%29)                               | ✅           | ✅           | Commands zero speed.                                                                                                                                                         |

Field relative driving from a controller is a command you write around a [`SwerveInputStream`](../../reference/swerve-input-stream/). These are outlines of the class: `config` is the `SwerveDriveConfig` from above.

{% tabs %}
{% tab title="Commands v2" %}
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
[`updateTelemetry()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#updateTelemetry%28%29) is what updates the pose estimate, so it must be called every loop even if you do not look at the telemetry.
{% endhint %}

## Driving functions

These set what the drive does and return at once. They are what the commands above are built on.

| Function                                           | What it does                                                                                                       |
| -------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------ |
| [`setFieldRelativeChassisSpeeds(ChassisVelocities)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setFieldRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29) | Drive with speeds measured against the field. This is what a `SwerveInputStream` gives you.                        |
| [`setRobotRelativeChassisSpeeds(ChassisVelocities)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setRobotRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29) | Drive with speeds measured against the robot. An overload adds a feedforward force per module, for path followers. |
| [`setSwerveModuleStates(SwerveModuleVelocity[])`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setSwerveModuleStates%28org.wpilib.math.kinematics.SwerveModuleVelocity[]%29)    | Set every module directly, skipping the kinematics.                                                                |
| [`lockPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#lockPose%28%29)                                       | Turn the wheels into an X so the robot is hard to push.                                                            |
| [`resetOdometry(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29)                            | Tell the drive where it is. The gyro keeps its reading.                                                            |
| [`zeroOdometryHeading()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroOdometryHeading%28%29), or [`zeroGyro()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroGyro%28%29)           | Make the direction the robot faces now the new zero heading.                                                       |
| [`addVisionMeasurement(Pose2d, double)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#addVisionMeasurement%28org.wpilib.math.geometry.Pose2d,double%29)             | Correct the pose estimate with a vision measurement.                                                               |

## Field relative and robot relative speeds

Internally, `SwerveDrive` always drives the modules with robot-relative speeds. [`setFieldRelativeChassisSpeeds`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setFieldRelativeChassisSpeeds%28org.wpilib.math.kinematics.ChassisVelocities%29) rotates the requested speeds into the robot frame with [`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29), the robot's rotation from odometry (the heading of [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29)), then hands them to the same code path robot-relative callers use. [`getFieldRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getFieldRelativeSpeed%28%29), driving to a pose and `SwerveInputStream`'s heading control use the same rotation, so a vision correction to the pose's heading also corrects which way "forward" is. Without vision, it's the gyro's heading. [`resetOdometry(pose)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#resetOdometry%28org.wpilib.math.geometry.Pose2d%29) and [`zeroOdometryHeading()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroOdometryHeading%28%29) (or [`zeroGyro()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#zeroGyro%28%29)) reset that rotation and leave the gyro alone: the pose estimator keeps the offset between the two.

```java
drive.setFieldRelativeChassisSpeeds(new ChassisVelocities(1.0, 0, 0));
```

{% hint style="info" %}
`SwerveInputStream` is the recommended way to turn raw joystick axes into a field-relative `ChassisVelocities` supplier; it handles deadbanding, axis cubing, and alliance-relative flipping so you don't have to write that math by hand. See [Swerve Input Stream](../../reference/swerve-input-stream/) for the full picture, or the [tutorial](../../tutorials/swerve-drive/) for a worked example.
{% endhint %}

A Commands v2 fragment, in the subsystem's constructor. `controller` is a `CommandGamepad`:

```java
SwerveInputStream input =
    SwerveInputStream.of(drive, () -> -controller.getLeftY(), () -> -controller.getLeftX())
        .withControllerRotationAxis(() -> -controller.getRightX());
// SwerveInputStream output is field relative.
setDefaultCommand(run(() -> drive.setFieldRelativeChassisSpeeds(input.get())));
```

## Locking the wheels (X pattern)

[`SwerveDrive.lockPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#lockPose%28%29) turns every wheel to point at the robot center (each module's angle from its [`withLocation(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#withLocation%28org.wpilib.units.measure.Distance,org.wpilib.units.measure.Angle%29)) without driving it. On a rectangular chassis the four wheels form an X, so the robot resists being pushed. Call it every loop for as long as the lock should hold:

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

In Java each module is locked through [`SwerveModule.setAzimuthAngle(Rotation2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveModule.html#setAzimuthAngle%28org.wpilib.math.geometry.Rotation2d%29), which uses [`SwerveModuleConfig.getLockedState(...)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/config/SwerveModuleConfig.html#getLockedState%28org.wpilib.math.geometry.Rotation2d,yams.core.mechanisms.swerve.SwerveModuleVelocityWithAzimuth%29). Unlike a normal zero-speed module state, the lock skips the module's [velocity deadband](swerve-module.md#velocity-deadband), which would otherwise hold the wheels where they are, so the wheels actually turn into the X. With optimization enabled each wheel turns to whichever of the lock angle and its opposite is nearer, since both hold the robot the same way. C++ `LockPose()` does the same through `SwerveModule::SetAzimuthAngle(...)`. To turn every module to one angle without driving, as the azimuth live tuning does, use [`setAzimuthAngles(Rotation2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#setAzimuthAngles%28org.wpilib.math.geometry.Rotation2d%29) (C++ `SetAzimuthAngles(...)`).

{% hint style="info" %}
[`lockPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#lockPose%28%29) is not compatible with AdvantageKit, like the other `SwerveDrive` methods that command the modules directly.
{% endhint %}

## Asking where it is

| Function                                                            | Returns                                                                                 |
| ------------------------------------------------------------------- | --------------------------------------------------------------------------------------- |
| [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29)                                                         | The estimated position and heading on the field.                                        |
| [`getRobotRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRobotRelativeSpeed%28%29), [`getFieldRelativeSpeed()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getFieldRelativeSpeed%28%29)                | How the robot is moving now.                                                            |
| [`getModuleStates()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModuleStates%28%29), [`getModulePositions()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getModulePositions%28%29)                         | Each wheel's speed and angle, and how far it has rolled.                                |
| [`getRotation()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getRotation%28%29)                                                     | The robot's rotation from odometry, the heading of [`getPose()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getPose%28%29).                         |
| [`getGyroRotation3d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getGyroRotation3d%28%29)                                               | The robot's attitude from the gyro.                                                     |
| [`getDistanceFromPose(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getDistanceFromPose%28org.wpilib.math.geometry.Pose2d%29), [`getAngleDifferenceFromPose(Pose2d)`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getAngleDifferenceFromPose%28org.wpilib.math.geometry.Pose2d%29) | How far the robot is from a pose.                                                       |
| [`getField2d()`](https://javadocs.yassrobotics.com/yams/yams/core/mechanisms/swerve/SwerveDrive.html#getField2d%28%29)                                                      | The `Field2d` the drive publishes its pose to. Use this one instead of making your own. |
