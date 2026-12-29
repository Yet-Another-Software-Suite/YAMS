---
description: >-
  Why driving over a bump or up a ramp throws off a swerve robot's position,
  how the gyro's roll and pitch can correct it, and the example robot that
  does it.
icon: gauge-high
---

# Tilt-scaled odometry

**The idea:** when the robot drives over a field bump, a cable protector, or up a ramp, its wheels count more distance than the robot really covers. A camera's position estimate can jump too. The gyro measures how far the robot is tilted. Use that to shrink the wheel distances, and to ignore the camera while the robot is tilted.

Odometry is the robot working out where it is by adding up how far each wheel has turned. It treats the field as flat.

* On a 15 degree ramp, a wheel that rolls 1m along the ramp only moves the robot about 0.97m across the field. So the position estimate runs ahead.
* A wheel spinning in the air while the robot bounces over a bump moves the robot nowhere at all.

This page is a reference: the two ways the example shrinks the wheel distances, and which YAMS call gives it each input. The [`tilt_scaled_odometry` example](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/tilt_scaled_odometry) in the YAMS repository puts it together, in Java with Commands v2 and [Commands v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/tilt_scaled_odometry). [The tilt-scaled odometry example](the-example.md) shows which file does what.

None of this is part of YAMS itself: the scaling is plain robot code that reads the drive, so you can copy it into any swerve robot.

## Words this page uses

* **Pose:** where the robot is on the field and which way it faces, as a WPILib `Pose2d` (X, Y and a heading).
* **Pose estimator:** a WPILib class, here `SwerveDrivePoseEstimator`. It keeps a pose up to date from the wheel distances and the gyro's heading, and blends in vision measurements when you give it some.
* **Vision measurement:** a pose worked out by a camera that sees an AprilTag, with the time the picture was taken. An AprilTag is one of the square black and white targets on the field.
* **Roll and pitch:** how far the robot is tipped sideways (roll) and nose up or down (pitch). Yaw, the third angle, is its heading.
* **Scale:** the number between 0 and 1 that the example multiplies each wheel's distance by. 1 trusts the wheels fully, 0 ignores them.

## Read these first

* **WPILib [Pose Estimators](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html)**: How `SwerveDrivePoseEstimator` adds up wheel distances, and how it blends in vision measurements.
* **WPILib [Translation, Rotation, and Pose](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/pose.html)**: The `Rotation3d` class the gyro's attitude comes in: roll, pitch and yaw.
* **[Spectrum 3847's `TiltState`](https://github.com/Spectrum3847/2026-FM-SystemCore/blob/main/src/main/java/frc/robot/subsystems/swerve/TiltState.java)**: A 2026 robot that tracks when it is crossing a field bump, to hold off vision and shots until it is level again.

## How tilted the robot is

The gyro reports roll (tipping sideways) and pitch (tipping nose up or down). The example combines them into one angle, how far the robot leans away from flat in any direction:

```
tilt = acos(cos(roll) × cos(pitch))
```

With no roll, that is just the pitch. Both ways of shrinking the wheel distances start from this angle.

## Choose a scaling mode

Each loop, the example multiplies how far each wheel moved since the last loop by a scale between 0 and 1. The two modes pick that scale differently:

* **`COSINE_PROJECTION`** uses `cos(tilt)`: 0.985 at 10 degrees, 0.966 at 15 degrees. This is the geometry of a wheel rolling up a slope with all four wheels on the ground: it gives the distance the robot really covers across the field. Use it for ramps and other smooth slopes. It is the example's default.
* **`LINEAR_TRUST_RAMP`** falls in a straight line from 1 at `FULL_TRUST_TILT` (2 degrees in the example) to 0 at `ZERO_TRUST_TILT` (25 degrees). That's 0.65 at 10 degrees and 0.43 at 15 degrees. It isn't geometry. It assumes a robot tilted that far over a sharp bump probably has a wheel in the air. It trusts the wheels less the more the robot tilts, so the pose doesn't drift before a camera corrects it.

`cos(tilt)` is exact when the robot drives straight up or down a slope. Driving across a slope, sideways to the way it falls, the wheels lose no distance, but the robot is still tilted, so the scale still shrinks them. For short ramps and bumps the error is small.

![Left graph: wheel distance scale against tilt angle from 0 to 30 degrees. The green cos(tilt) line stays above 0.86 the whole way, while the dashed blue linear trust ramp falls from 1 at 2 degrees to 0 at 25 degrees. Right graph: tilt over three seconds while crossing a bump, rising to about 16 degrees, with the time spent above the 10 degree line shaded where vision is ignored.](../../.gitbook/assets/tilt-scaled-odometry-modes.png)

## Ignore the camera while tilted

A camera that finds an AprilTag works out where the robot is on a flat field. Tilted, the camera points somewhere it does not expect, and the position it reports can jump by a long way. The example checks the tilt before it passes a vision measurement on, and drops it when the robot leans more than `MAX_VISION_TILT`, 10 degrees.

{% hint style="info" %}
The check uses the robot's tilt now, not when the camera took the picture. Most cameras report 20 to 40ms late, which is close enough. If yours is much slower, keep a short history of the gyro's `Rotation3d` in a WPILib `TimeInterpolatableBuffer`, and check the tilt at the picture's timestamp.
{% endhint %}

## How the ideas apply to YAMS

The example adds a second pose estimate beside the one YAMS keeps, so it needs no changes to YAMS. It reads everything it needs from the drive:

* **The robot's roll and pitch**
  * Read about it in: [Translation, Rotation, and Pose](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/pose.html)
  * In YAMS: [`drive.getGyroRotation3d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro) (see [The gyro](../../understanding/swerve-drive/gyro.md)), the gyro's full attitude. In simulation it has no tilt.
* **How far each wheel has rolled**
  * Read about it in: [Pose Estimators](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html)
  * In YAMS: [`drive.getModulePositions()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)
* **The robot's heading**
  * Read about it in: [Read the heading](../../understanding/swerve-drive/gyro.md#read-the-heading)
  * In YAMS: [`drive.getGyroRotation3d().toRotation2d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro), the gyro's own heading. Not [`drive.getRotation()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro): that is YAMS's estimated heading, which vision and [`zeroOdometryHeading()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro) change.
* **A pose estimate from the scaled wheel distances**
  * Read about it in: [The tilt-scaled odometry example](the-example.md)
  * In YAMS: The example's `TiltOdometryScaler` and its own `SwerveDrivePoseEstimator`

## Tune the YAMS side

| The advice | The setting in the example |
| --- | --- |
| Use the geometry on ramps, so the pose does not fall behind | `SCALING_MODE = ScalingMode.COSINE_PROJECTION` in `Constants.TiltConstants` |
| Trust the wheels less if they often leave the ground on bumps | `SCALING_MODE = ScalingMode.LINEAR_TRUST_RAMP`, with `FULL_TRUST_TILT = Degrees.of(2.0)` and `ZERO_TRUST_TILT = Degrees.of(25.0)` |
| Drop camera poses while tilted, before they pull the estimate off | `MAX_VISION_TILT = Degrees.of(10.0)`, which `shouldAcceptVision(attitude)` checks |
| Start the wheel distances over whenever the pose is reset | `resetOdometry(Pose2d)` in the drive subsystem calls `tiltScaler.reset(drive.getModulePositions())` |

## WPILib building blocks

| Page | Why it matters here |
| --- | --- |
| [Translation, Rotation, and Pose](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/pose.html) | `Rotation3d`'s `getX()` is the roll and `getY()` the pitch, both in radians. |
| [Pose Estimators](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html) | Giving `SwerveDrivePoseEstimator` the scaled wheel positions, and vision measurements only while level. |
