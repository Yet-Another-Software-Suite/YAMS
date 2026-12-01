---
description: >-
  Where to learn swerve wheel skid detection, which YAMS SwerveDrive getter
  supplies each input, and the example robot that puts them together.
icon: triangle-exclamation
---

# Swerve skid detection

**The idea:** notice when a swerve wheel slips on the carpet (during defense, after hitting a wall, or on a hard launch), and count it as rolling as far as the gripping wheels say it did, so the robot's idea of where it is on the field stays right.

The robot keeps track of where it is by adding up how far each wheel rolls. This is called odometry, and a pose estimator is the WPILib class that does it (and can mix in vision). A slipping wheel spins without moving the robot as far, so it pulls that estimate off until vision corrects it.

This page is a reference: where to learn the math, why the gyro's turn rate matters, and which public YAMS [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) getter supplies each input. The [`swerve_skid_detection` example](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/swerve_skid_detection) in the YAMS repository puts it all together, in Java with Commands v2 and [Commands v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/swerve_skid_detection). [The swerve skid detection example](the-example.md) shows which file does what, with a C++ version of the detector.

## Read these first

{% hint style="info" %}
The WPILib pages below are written for WPILib 2026. The ideas are the same in 2027, though some classes were renamed: `SwerveModuleState` is `SwerveModuleVelocity` (with `.velocity` instead of `.speed`), and `ChassisSpeeds` is `ChassisVelocities`.
{% endhint %}

| Source | Read it for |
| --- | --- |
| [Orbit 1690 Online Software Sessions](https://www.chiefdelphi.com/t/orbit-1690-online-software-sessions/467221) (Chief Delphi) | Where this method comes from: subtract the part of each wheel's velocity that comes from the robot turning, then compare what is left across all four wheels. |
| WPILib [Swerve Drive Kinematics](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-kinematics.html) | How module positions `(x, y)` and `SwerveModuleVelocity` vectors relate to chassis linear and angular velocity. |
| WPILib [Pose Estimators](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html) | How `SwerveDrivePoseEstimator` fuses wheel odometry with vision and why bad wheel deltas shift the pose estimate until vision corrects it. |

## Why the gyro's turn rate and the slowest wheel matter

When a swerve robot turns while it drives, each wheel moves at a different speed: the wheels on the outside of the turn go faster. That extra speed is the robot's turn rate, `ω` (omega, in radians per second), times the wheel's distance from the center. Subtract it from each wheel's measured velocity (for a wheel at `(x, y)`, the turning part is `(−ω·y, +ω·x)`), and what is left is the speed the robot is sliding across the field, its translational speed. On a robot with no slip, that is the same at every wheel. When a wheel breaks traction, its translational speed pulls away from the others, so the fastest wheel's speed divided by the slowest wheel's, the skid ratio, rises above `1.0`.

Two traps catch first attempts:

* **Never work out `ω` from the same wheels you are checking.** If you pass `kinematics.toChassisVelocities(states).omega` into the skid check, the slipping wheels bend the turn rate it calculates. On a 0.6 m square chassis driving straight at 1.0 m/s with both left wheels slipping to 1.6 m/s, the wheels report a turn of `−0.50 rad/s` that is not happening, and the ratio drops to `1.26`, below a `1.35` threshold, so the skid is missed. The gyro's real rate (`0 rad/s`) gives the true ratio of `1.60`.
* **Apply the low-speed cutoff (a deadband) to the slowest wheel, not the fastest.** The ratio divides by the slowest wheel's speed, so near zero a little encoder noise makes it huge. If you only check that the fastest wheel is above `0.10 m/s`, wheels at `0.12` and `0.08 m/s` give a false `1.50` ratio. Skipping the check until the slowest wheel is above `0.20 m/s` removes those false skids.

<figure><img src="../../.gitbook/assets/swerve-skid-detection-gyro-vs-wheels.png" alt="Left: the skid ratio for a slipping left pair, a solid green line from the gyro that crosses the 1.35 threshold and reaches 1.60, and a dashed red line from the wheel fit that stays under it at 1.26. Right: an illustrated skid ratio over 4 seconds that sits near 1.0, rises above 1.35 during a shove and falls back, with the deadband shaded at the start."><figcaption><p>Left: a 0.6 m square chassis at 1.0 m/s with its left wheels slipping. The wheel fit hides the skid below 1.35, while the gyro catches it at 1.60. Right: an illustration, not a recording from the example, of the skid ratio during a 4 second drive with a defensive shove. The slowest-wheel deadband hides the start, and while the ratio is above the threshold the slipping wheel's travel comes from the gripping wheels.</p></figcaption></figure>

## How the sources' ideas apply to YAMS

| Concept | Read about it in | In YAMS |
| --- | --- | --- |
| Measured speed and angle of each swerve module | [Swerve Drive Kinematics](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-kinematics.html) | [`drive.getModuleStates()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose) (`SwerveModuleVelocity[]`) on [Swerve Drive](../../understanding/swerve-drive/) |
| Cumulative wheel distance and angle for odometry | [Pose Estimators](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html) | [`drive.getModulePositions()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose) (`SwerveModulePosition[]`) |
| The robot's real turn rate `ω`, measured without the wheels | [Why the gyro's turn rate and the slowest wheel matter](#why-the-gyros-turn-rate-and-the-slowest-wheel-matter) | Your gyro's yaw rate (for example Pigeon2's `gyro.getAngularVelocityZWorld()`) |
| The gyro's own heading | [Swerve Drive](../../understanding/swerve-drive/) | [`drive.getGyroRotation3d().toRotation2d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro) (`Rotation2d`). Not [`drive.getRotation()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro): that is YAMS's estimated heading, which vision and [`zeroGyro()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro) change |
| Correcting only the slipping wheels, without changing YAMS | [The swerve skid detection example](the-example.md) | A separate `SkidDetector` and `SwerveDrivePoseEstimator`. Each slipping wheel is counted as rolling as far as the gripping wheels say it did. Holding its distance still would not work: the estimator would read that wheel as stopped and count about a quarter less travel with four wheels |

## Tuning the YAMS side

These are the settings in the example that go with each piece of advice:

| Advice from the sources | Setting in the example |
| --- | --- |
| Start with a high threshold, so normal acceleration does not look like a skid | `SKID_RATIO_THRESHOLD = 1.35` in `Constants.SkidConstants` |
| Do not let encoder noise at crawling speeds divide by almost zero | `MIN_MODULE_TRANSLATIONAL_SPEED = MetersPerSecond.of(0.20)` (applied to the **slowest** module) |
| Keep odometry moving when only one wheel slips | `SkidDetector.detect(...)` returns a `Result` whose `slippingModules()` says which wheels slip, and `correctSlippingDeltas(...)` gives each slipping wheel the travel the gripping wheels measured |
| Check your gyro's sign before trusting skid ratios | The yaw rate you pass to `detect(...)`: counterclockwise positive (`+Z` up), as in WPILib's [Coordinate System](https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html) |

## WPILib building blocks

These are the WPILib pages for the classes the example uses.

| Page | Why it matters here |
| --- | --- |
| [Coordinate System](https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html) | Which way X, Y and a positive (counterclockwise) turn point. |
| [Swerve Drive Kinematics](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-kinematics.html) | Module mounting coordinates and forward kinematics. |
| [Pose Estimators](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html) | Running your own `SwerveDrivePoseEstimator`, fed with the filtered wheel positions. |
