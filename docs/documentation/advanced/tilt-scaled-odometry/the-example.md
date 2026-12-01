---
description: >-
  The tilt_scaled_odometry example robot in the YAMS repository: which file
  scales the wheel distances and gates vision, how to run it, and how to make
  it yours.
icon: code
---

# The tilt-scaled odometry example

The [`tilt_scaled_odometry` example](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/tilt_scaled_odometry) in the YAMS repository is a swerve robot that keeps a second pose estimate beside the one YAMS keeps. Every loop, it reads the robot's tilt from the gyro, shrinks how far each wheel moved by a scale from `COSINE_PROJECTION` or `LINEAR_TRUST_RAMP`, and adds that to its own `SwerveDrivePoseEstimator`. It only accepts vision measurements while the robot leans less than 10 degrees. It comes in Java with Commands v2 and [Commands v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/tilt_scaled_odometry).

[Tilt-scaled odometry](./) explains the two modes and the vision check. This page connects them to the code: what each file does, and where each idea lives in it.

**It builds on:** the [Swerve Drive](../../tutorials/swerve-drive/) tutorial, whose drive it reuses.

{% hint style="info" %}
The example uses only the drive's public getters ([`getGyroRotation3d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro) and [`getModulePositions()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)), so it needs no changes to YAMS. The C++ port of YAMS has the same getters (`GetGyroRotation3d()` and `GetModulePositions()`), so the same approach works there too.
{% endhint %}

## Run it first

1. In the YAMS repository, generate the project from `examples`: `make tilt_scaled_odometry` for Commands v2, or `make commands3-tilt_scaled_odometry` for Commands v3. The [examples README](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples#readme) explains what that does.
2. Open the generated folder, `examples/generated/tilt_scaled_odometry` (or `commands3-tilt_scaled_odometry`), in VS Code, and run **WPILib: Simulate Robot Code**.
3. Connect a controller and enable teleop (for Commands v3, pick **Tilt Scaled Odometry Teleop**). Drive with the left stick and turn with the right stick.

Open AdvantageScope and add `NT:/Mechanisms/swerve/field` to a 2D field. It shows the robot and the `Tilt-Scaled Pose`. Graph these too:

* `NT:/TiltOdometry/TiltDeg`: the robot's tilt, in degrees.
* `NT:/TiltOdometry/Scale`: the scale the wheel distances were multiplied by, from 0 to 1.
* `NT:/TiltOdometry/VisionAllowed`: false while the tilt is over 10 degrees.

**What you should see:** in simulation the robot is always flat, because YAMS's simulated gyro has no roll or pitch. `TiltDeg` stays at 0, `Scale` at 1, `VisionAllowed` stays true, and the `Tilt-Scaled Pose` sits on top of the robot wherever you drive. That shows the wiring works. To see the scaling itself, run the example's tests: `TiltOdometryScalerTest` feeds the scaler a tilted gyro and checks, for example, that 2 m of wheel travel at 60 degrees of tilt adds 1 m to the pose.

## Where each idea is in the code

The file names are the Commands v2 ones. In Commands v3, `SwerveSubsystem` is `SwerveMechanism`, and what `RobotContainer` does is split between `Robot` and `opmodes/teleop/TiltScaledOdometryTeleop`. `TiltOdometryScaler` is the same file in both.

| Idea | Read about it in | In the example |
| --- | --- | --- |
| How tilted the robot is | [How tilted is the robot?](./#how-tilted-is-the-robot) | `TiltOdometryScaler.computeTiltAngle(Rotation3d)` |
| The scale for each mode | [Choosing a scaling mode](./#choosing-a-scaling-mode) | `TiltOdometryScaler.computeScale(Rotation3d)`, and `SCALING_MODE` in `Constants.TiltConstants` |
| Shrinking each wheel's distance since the last loop | [Choosing a scaling mode](./#choosing-a-scaling-mode) | `TiltOdometryScaler.scalePositions(Rotation3d, SwerveModulePosition[])` |
| The second pose estimate | [How the ideas apply to YAMS](./#how-the-ideas-apply-to-yams) | `updateTiltOdometry()` in `SwerveSubsystem`, called from `periodic()` |
| Ignoring the camera while tilted | [Ignoring the camera while tilted](./#ignoring-the-camera-while-tilted) | `TiltOdometryScaler.shouldAcceptVision(Rotation3d)`, used by `addVisionMeasurement(Pose2d, Time)` in `SwerveSubsystem` |
| Starting over when the pose is reset | [Tuning the YAMS side](./#tuning-the-yams-side) | `resetOdometry(Pose2d)` in `SwerveSubsystem` |

## Scaling the wheel distances

`TiltOdometryScaler` works out the tilt, picks the scale, and checks whether a vision measurement should be used. This is the heart of it:

{% tabs %}
{% tab title="Java" %}
{% code title="TiltOdometryScaler.java (fragment)" %}
```java
public static Angle computeTiltAngle(Rotation3d attitude) {
  Objects.requireNonNull(attitude, "attitude");
  double cosTilt = Math.cos(attitude.getX()) * Math.cos(attitude.getY());
  double clamped = Math.max(-1.0, Math.min(1.0, cosTilt));
  return Radians.of(Math.acos(clamped));
}

public double computeScale(Rotation3d attitude) {
  double tiltRad = computeTiltAngle(attitude).in(Radians);
  return switch (mode) {
    case COSINE_PROJECTION -> Math.max(0.0, Math.cos(tiltRad));
    case LINEAR_TRUST_RAMP -> {
      if (tiltRad <= fullTrustTiltRad) {
        yield 1.0;
      }
      if (tiltRad >= zeroTrustTiltRad) {
        yield 0.0;
      }
      yield 1.0 - (tiltRad - fullTrustTiltRad) / (zeroTrustTiltRad - fullTrustTiltRad);
    }
  };
}

public boolean shouldAcceptVision(Rotation3d attitude) {
  return computeTiltAngle(attitude).in(Radians) <= maxVisionTiltRad + 1e-9;
}
```
{% endcode %}

`scalePositions` remembers each wheel's distance from the last loop. It multiplies how far the wheel moved since then by the scale, and adds that to a running total, which it hands back as the wheel's position. The pose estimator only ever sees the scaled totals.
{% endtab %}

{% tab title="C++" %}
The example is Java only. This is the same part ported to the YAMS C++ port, as a starting point: it is not in the repository, and `ScalePositions` and `Reset` are left for you to port the same way.

{% code title="TiltOdometryScaler.hpp (fragment)" %}
```cpp
#pragma once

#include <algorithm>
#include <cmath>

#include <wpi/math/geometry/Rotation3d.hpp>
#include <wpi/units/angle.hpp>

enum class TiltScalingMode { CosineProjection, LinearTrustRamp };

class TiltOdometryScaler {
 public:
  TiltOdometryScaler(TiltScalingMode mode, wpi::units::radian_t fullTrustTilt,
                     wpi::units::radian_t zeroTrustTilt,
                     wpi::units::radian_t maxVisionTilt)
      : m_mode(mode),
        m_fullTrustRad(fullTrustTilt.value()),
        m_zeroTrustRad(zeroTrustTilt.value()),
        m_maxVisionRad(maxVisionTilt.value()) {}

  static wpi::units::radian_t ComputeTiltAngle(const wpi::math::Rotation3d& attitude) {
    const double cosTilt = std::cos(attitude.X().value()) * std::cos(attitude.Y().value());
    return wpi::units::radian_t{std::acos(std::clamp(cosTilt, -1.0, 1.0))};
  }

  double ComputeScale(const wpi::math::Rotation3d& attitude) const {
    const double tiltRad = ComputeTiltAngle(attitude).value();
    switch (m_mode) {
      case TiltScalingMode::CosineProjection:
        return std::max(0.0, std::cos(tiltRad));
      case TiltScalingMode::LinearTrustRamp:
        if (tiltRad <= m_fullTrustRad) return 1.0;
        if (tiltRad >= m_zeroTrustRad) return 0.0;
        return 1.0 - (tiltRad - m_fullTrustRad) / (m_zeroTrustRad - m_fullTrustRad);
    }
    return 1.0;
  }

  bool ShouldAcceptVision(const wpi::math::Rotation3d& attitude) const {
    return ComputeTiltAngle(attitude).value() <= m_maxVisionRad + 1e-9;
  }

 private:
  TiltScalingMode m_mode;
  double m_fullTrustRad;
  double m_zeroTrustRad;
  double m_maxVisionRad;
};
```
{% endcode %}
{% endtab %}
{% endtabs %}

## Wiring it into the drive

Every loop, the drive reads the gyro, scales the wheel positions, and updates its own pose estimator. Vision measurements go through the tilt check first:

{% tabs %}
{% tab title="Java, Commands v2" %}
{% code title="SwerveSubsystem.java (fragment)" %}
```java
public boolean addVisionMeasurement(Pose2d visionPose, Time timestamp) {
  if (!tiltScaler.shouldAcceptVision(drive.getGyroRotation3d())) {
    return false;
  }
  tiltPoseEstimator.addVisionMeasurement(visionPose, timestamp.in(Seconds));
  return true;
}

private void updateTiltOdometry() {
  Rotation3d attitude = drive.getGyroRotation3d();
  SwerveModulePosition[] scaled = tiltScaler.scalePositions(attitude, drive.getModulePositions());
  tiltPoseEstimator.update(attitude.toRotation2d(), scaled);
  // ... then publishes TiltDeg, Scale, VisionAllowed and the Tilt-Scaled Pose
}

@Override
public void periodic() {
  drive.updateTelemetry();
  updateTiltOdometry();
}
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
`SwerveMechanism` has the same `addVisionMeasurement` and `updateTiltOdometry` as the Commands v2 subsystem, and its own `periodic()` that runs them. A Commands v3 `Mechanism` has no periodic hook, so `Robot.robotPeriodic()` calls `drive.periodic()` before it runs the scheduler:

{% code title="Robot.java (fragment)" %}
```java
@Override
public void robotPeriodic() {
  drive.periodic();
  Scheduler.getDefault().run();
}
```
{% endcode %}
{% endtab %}
{% endtabs %}

The example has no camera, so nothing calls `addVisionMeasurement` yet. It returns whether the measurement was used, so you can log how many frames the tilt check drops.

The tilt-scaled estimator gets the gyro's own angle (`attitude.toRotation2d()`), not [`drive.getRotation()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro). That is YAMS's estimated heading, which vision and [`zeroGyro()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro) change, so the second estimate's heading would jump with them. The **Y** button (`zeroGyro()` on the subsystem) runs `zeroHeading()`, which zeroes the heading of both estimates.

## Make it yours

Do these on your robot, with the example's tilt check in your own drive subsystem.

{% stepper %}
{% step %}
### Check the gyro reads flat

Graph `TiltOdometry/TiltDeg` with the robot sitting on flat carpet. If your gyro is mounted on its side, set that up first with [How do I use a gyro mounted on its side?](../../how-to-motor-controllers-and-sensors/how-do-i-use-a-gyro-mounted-on-its-side.md)

**Check it:** `TiltDeg` reads close to 0, within a degree or so, and `Scale` reads 1.
{% endstep %}

{% step %}
### Pick your mode

Keep `COSINE_PROJECTION` in `Constants.TiltConstants` for ramps. Switch to `LINEAR_TRUST_RAMP` if your wheels often leave the ground over sharp bumps.

**Check it:** drive slowly up a ramp or over a bump. `TiltDeg` rises, and `Scale` drops below 1 while the robot is tilted: to about 0.97 at 15 degrees with `COSINE_PROJECTION`, or about 0.43 with `LINEAR_TRUST_RAMP`.
{% endstep %}

{% step %}
### Send your camera's poses through the tilt check

Call the subsystem's `addVisionMeasurement(Pose2d, Time)` with the pose and timestamp from your vision library (YALL, PhotonVision or Limelight), instead of adding them to a pose estimator yourself. Most libraries give the timestamp in seconds, so wrap it in `Seconds.of(...)`:

{% code title="Fragment: where your vision code gets a new pose" %}
```java
// visionPose and timestampSeconds come from your vision library.
boolean used = swerve.addVisionMeasurement(visionPose, Seconds.of(timestampSeconds));
```
{% endcode %}

**Check it:** with a camera seeing an AprilTag, `used` is true while the robot sits flat, and false while `TiltOdometry/VisionAllowed` is false.
{% endstep %}

{% step %}
### Reset both estimates together

When you set the robot's pose, such as at the start of autonomous, call the subsystem's `resetOdometry(Pose2d)`, which also calls `tiltScaler.reset(...)`. Resetting only the YAMS drive leaves the second estimate where it was. If you reset it yourself, pass the gyro's own angle ([`drive.getGyroRotation3d().toRotation2d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro)) to `resetPosition`, as `resetOdometry` does.

**Check it:** right after a reset, the robot and the `Tilt-Scaled Pose` sit on the same spot on the 2D field.
{% endstep %}
{% endstepper %}

## If it does not work

* **`TiltDeg` is not 0 while the robot sits on flat carpet.** The gyro is mounted at an angle, or its mount is not set up. Even 5 degrees of offset shrinks every wheel distance in `LINEAR_TRUST_RAMP`. See [How do I use a gyro mounted on its side?](../../how-to-motor-controllers-and-sensors/how-do-i-use-a-gyro-mounted-on-its-side.md)
* **The pose falls behind the robot on a long ramp.** You are using `LINEAR_TRUST_RAMP`, which scales by 0.43 at 15 degrees. Switch to `COSINE_PROJECTION`, which scales by 0.966.
* **`TiltDeg` stays at 0 in simulation.** That is expected: the simulated gyro has no tilt. See [Run it first](#run-it-first).
* **Something else.** See [Troubleshooting](../../tutorials/troubleshooting.md).
