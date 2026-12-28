---
description: >-
  The swerve_skid_detection example robot in the YAMS repository: which file
  does each part of the idea, how to run it, and how to make it yours.
icon: code
---

# The swerve skid detection example

The [`swerve_skid_detection` example](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/swerve_skid_detection) is a swerve robot that keeps a second, skid-filtered estimate of where it is on the field. It comes in Java with Commands v2 and [Commands v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/swerve_skid_detection).

* A `SkidDetector` checks the wheels every loop.
* A separate `SwerveDrivePoseEstimator` adds up how far each wheel rolled.
* While all four wheels grip, every wheel counts.
* When the skid ratio goes above `1.35`, each slipping wheel counts as rolling as far as the gripping wheels say. The estimate keeps moving at the robot's real speed.

[Swerve skid detection](./) is the reference for the ideas, and explains why the gyro's turn rate is needed. This page connects them to the code: what each file does, and where each idea lives in it.

**It builds on:** the [Swerve Drive](../../tutorials/swerve-drive/) tutorial, whose [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) setup and [`SwerveInputStream`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-input-stream) it reuses unchanged.

{% hint style="info" %}
The example only uses public [`SwerveDrive`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive) getters ([`getModuleStates()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose), [`getModulePositions()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose), [`getGyroRotation3d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro)), so YAMS itself does not change. The threshold and deadband are starting points, and the robot has only run in simulation. The C++ port of YAMS has the same getters (`GetModuleStates()`, `GetModulePositions()`, `GetGyroRotation3d()`), so the C++ tab in [Detect skids with the gyro's turn rate](#detect-skids-with-the-gyros-turn-rate) shows the same detector in C++. There is no C++ example robot.
{% endhint %}

## Run it first

{% stepper %}
{% step %}
### Generate the project

In the YAMS repository, generate the project from `examples`: `make swerve_skid_detection` for Commands v2, or `make commands3-swerve_skid_detection` for Commands v3. The [examples README](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples#readme) explains what that does.

**Check it:** the folder `examples/generated/swerve_skid_detection` (or `commands3-swerve_skid_detection`) exists.
{% endstep %}

{% step %}
### Start the simulation

Open the generated folder in VS Code, and run **WPILib: Simulate Robot Code**.

**Check it:** the simulation window opens and the robot program starts without errors in the terminal.
{% endstep %}

{% step %}
### Drive the robot

Connect a controller and enable teleop (for Commands v3, pick **Swerve Skid Teleop**). Drive with the left stick and turn with the right stick.

**Check it:** the robot moves on the field in the simulation window when you move the sticks.
{% endstep %}

{% step %}
### Graph the skid values

Open AdvantageScope and graph:

* `NT:/SkidDetection/Ratio`: the skid ratio, the fastest wheel's translational speed divided by the slowest's. It reads `1.0` while the wheels grip, and also whenever the slowest wheel is under `0.20 m/s`, because the check is skipped then.
* `NT:/SkidDetection/IsSkidding`: `true` while the ratio is above `1.35`.
* `NT:/SkidDetection/SlippingModuleCount`: how many wheels are slipping, so their travel comes from the gripping wheels in the filtered estimate.

Add `NT:/Mechanisms/swerve/field` to a 2D field. It shows the robot and the `Filtered Pose`.

**Check it:** `Ratio` stays at about `1.0` as you drive, and `Filtered Pose` sits on top of the robot.
{% endstep %}
{% endstepper %}

**What you should see:** simulated wheels never slip. So `Ratio` stays at about `1.0`, `IsSkidding` stays `false`, `SlippingModuleCount` stays at `0`, and `Filtered Pose` sits on top of the robot as it drives. The simulation shows the wiring works, not that a skid is caught.

* `SkidDetectorTest` checks the detecting itself. It feeds the detector two slipping left wheels, one slipping wheel, crawling speeds and random driving with no slip. It checks that a slipping wheel gets the gripping wheels' travel.
* To see a skid, try it on the robot: drive slowly into a wall, or have someone push the robot sideways while it drives. Watch `Ratio` jump above `1.35`.

In simulation, the example uses the drive's own turn rate ([`drive.getFieldRelativeSpeed().omega`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose)) in place of the gyro's, because the simulated Pigeon 2 does not report one. That is the wheel-fit turn rate the reference page warns about, and it is only safe because simulated wheels cannot slip. On the robot, `getGyroYawRate()` reads the Pigeon 2.

## Where each idea is in the code

The file names are the Commands v2 ones. In Commands v3, `SwerveSubsystem` is `mechanisms/SwerveMechanism`, `Robot.robotPeriodic()` calls its `periodic()`, and the bindings in `RobotContainer` are in `opmodes/teleop/SwerveSkidTeleop`. `SkidDetector` is the same file in both.

| Idea | Read about it in | In the example |
| --- | --- | --- |
| Translational speed of each wheel, using the gyro's turn rate | [Why the gyro's turn rate and the slowest wheel matter](./#why-the-gyros-turn-rate-and-the-slowest-wheel-matter) | `SkidDetector.detect(SwerveModuleVelocity[], AngularVelocity)` |
| The gyro's turn rate | [Why the gyro's turn rate and the slowest wheel matter](./#why-the-gyros-turn-rate-and-the-slowest-wheel-matter) | `getGyroYawRate()` in `SwerveSubsystem` |
| The slowest-wheel deadband | [Why the gyro's turn rate and the slowest wheel matter](./#why-the-gyros-turn-rate-and-the-slowest-wheel-matter) | The `minSpeed < minTranslationalSpeedMps` check in `SkidDetector.detect(...)` |
| Which wheels are slipping, so the gripping ones keep counting | [Tune the YAMS side](./#tune-the-yams-side) | The `medianSpeed` comparison in `detect(...)`, returned as `slippingModules()` in `SkidDetector.Result` |
| Giving a slipping wheel the gripping wheels' travel | [How the sources' ideas apply to YAMS](./#how-the-sources-ideas-apply-to-yams) | `SkidDetector.correctSlippingDeltas(...)` |
| The skid-filtered pose estimate | [How the sources' ideas apply to YAMS](./#how-the-sources-ideas-apply-to-yams) | `updateFilteredOdometry()` in `SwerveSubsystem`, read back with `getFilteredPose()` |
| The numbers | [Tune the YAMS side](./#tune-the-yams-side) | `MODULE_LOCATIONS`, `SKID_RATIO_THRESHOLD` and `MIN_MODULE_TRANSLATIONAL_SPEED` in `Constants.SkidConstants` |

## Detect skids with the gyro's turn rate

`detect(...)` works out each wheel's translational speed. It skips the check while the slowest wheel is under the deadband. Then it decides which wheels slip:

* A wheel slips when its speed is more than the threshold away from the median wheel speed.
* When two wheels slip together (both left wheels, say), the median lands between the two pairs, and no wheel is far enough from it. So instead it flags the wheels that are more than the threshold faster than the slowest one.

`updateFilteredOdometry()` runs every loop from `periodic()`:

1. It calls `detect(...)`.
2. Then `correctSlippingDeltas(...)` replaces each slipping wheel's new distance with the distance the gripping wheels say it rolled. It averages the gripping wheels' travel, takes out the turn the gyro measured, and works out how far the slipping wheel moved along the way it points.

Just skipping a slipping wheel wouldn't work: the pose estimator would read it as stopped, and count about a quarter less travel with four wheels.

The filtered estimator gets the gyro's own angle, [`drive.getGyroRotation3d().toRotation2d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro). It doesn't use [`drive.getRotation()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro), because that's YAMS's estimated heading, which vision and [`zeroOdometryHeading()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro) change.

{% tabs %}
{% tab title="Java, Commands v2" %}
In `SkidDetector.java`, the `detect` method:

{% code title="SkidDetector.java (detect method)" %}
```java
public Result detect(SwerveModuleVelocity[] moduleStates, AngularVelocity gyroYawRate) {
  Objects.requireNonNull(moduleStates, "moduleStates");
  Objects.requireNonNull(gyroYawRate, "gyroYawRate");
  if (moduleStates.length != moduleLocations.length) {
    throw new IllegalArgumentException(
        "Expected " + moduleLocations.length + " module states, got " + moduleStates.length);
  }

  double omegaRadPerSec = gyroYawRate.in(RadiansPerSecond);
  if (!Double.isFinite(omegaRadPerSec)) {
    return Result.noSkid(moduleLocations.length);
  }

  double[] transSpeeds = new double[moduleLocations.length];
  double minSpeed = Double.POSITIVE_INFINITY;
  double maxSpeed = 0.0;

  for (int i = 0; i < moduleLocations.length; i++) {
    double speedMps = moduleStates[i].velocity;
    double angleRad = moduleStates[i].angle.getRadians();
    if (!Double.isFinite(speedMps) || !Double.isFinite(angleRad)) {
      return Result.noSkid(moduleLocations.length);
    }
    double measVx = speedMps * Math.cos(angleRad);
    double measVy = speedMps * Math.sin(angleRad);
    Translation2d loc = moduleLocations[i];
    // Subtract pure rigid-body rotation: omega x r = (-omega * y, +omega * x).
    double transVx = measVx - (-omegaRadPerSec * loc.getY());
    double transVy = measVy - (omegaRadPerSec * loc.getX());
    double transSpeed = Math.hypot(transVx, transVy);
    transSpeeds[i] = transSpeed;
    if (transSpeed < minSpeed) {
      minSpeed = transSpeed;
    }
    if (transSpeed > maxSpeed) {
      maxSpeed = transSpeed;
    }
  }

  // Apply deadband to the slowest module so low-speed encoder noise cannot spike max / min.
  if (minSpeed < minTranslationalSpeedMps || minSpeed < MIN_DIVISOR_MPS) {
    return Result.noSkid(moduleLocations.length);
  }

  double ratio = maxSpeed / minSpeed;
  boolean isSkidding = ratio > skidRatioThreshold;
  boolean[] slipping = new boolean[moduleLocations.length];
  int slippingCount = 0;

  if (isSkidding) {
    double medianSpeed = median(transSpeeds);
    for (int i = 0; i < transSpeeds.length; i++) {
      double hi = Math.max(transSpeeds[i], medianSpeed);
      double lo = Math.max(MIN_DIVISOR_MPS, Math.min(transSpeeds[i], medianSpeed));
      if ((hi / lo) > skidRatioThreshold) {
        slipping[i] = true;
        slippingCount++;
      }
    }
    if (slippingCount == 0) {
      // Symmetric 2-vs-2 slip (e.g., both left wheels): flag the faster slipping pair.
      for (int i = 0; i < transSpeeds.length; i++) {
        if ((transSpeeds[i] / minSpeed) > skidRatioThreshold) {
          slipping[i] = true;
          slippingCount++;
        }
      }
    }
  }

  return new Result(ratio, isSkidding, slipping, slippingCount);
}
```
{% endcode %}

In `SkidDetector.java`, the `correctSlippingDeltas` method:

{% code title="SkidDetector.java (correctSlippingDeltas method)" %}
```java
public Distance[] correctSlippingDeltas(
    Distance[] deltas, Rotation2d[] moduleAngles, Angle headingChange, Result result) {
  Objects.requireNonNull(deltas, "deltas");
  Objects.requireNonNull(moduleAngles, "moduleAngles");
  Objects.requireNonNull(headingChange, "headingChange");
  Objects.requireNonNull(result, "result");
  int n = moduleLocations.length;
  if (deltas.length != n || moduleAngles.length != n) {
    throw new IllegalArgumentException("Expected " + n + " module deltas and angles.");
  }
  Distance[] corrected = deltas.clone();
  double headingChangeRadians = headingChange.in(Radians);
  if (result.slippingModuleCount() == 0 || !Double.isFinite(headingChangeRadians)) {
    return corrected;
  }
  double[] deltasMeters = new double[n];
  for (int i = 0; i < n; i++) {
    deltasMeters[i] = deltas[i].in(Meters);
  }

  // Chassis translation from the gripping modules: each one's travel minus the turn's share.
  double translationX = 0.0;
  double translationY = 0.0;
  int gripping = 0;
  for (int i = 0; i < n; i++) {
    if (result.isModuleSlipping(i)) {
      continue;
    }
    Translation2d loc = moduleLocations[i];
    translationX += deltasMeters[i] * moduleAngles[i].getCos() + headingChangeRadians * loc.getY();
    translationY += deltasMeters[i] * moduleAngles[i].getSin() - headingChangeRadians * loc.getX();
    gripping++;
  }
  if (gripping == 0) {
    return corrected;
  }
  translationX /= gripping;
  translationY /= gripping;

  // Each slipping module moved with the chassis: the translation plus the turn at its location,
  // measured along the way the wheel points.
  for (int i = 0; i < n; i++) {
    if (!result.isModuleSlipping(i)) {
      continue;
    }
    Translation2d loc = moduleLocations[i];
    double moduleX = translationX - headingChangeRadians * loc.getY();
    double moduleY = translationY + headingChangeRadians * loc.getX();
    corrected[i] =
        Meters.of(moduleX * moduleAngles[i].getCos() + moduleY * moduleAngles[i].getSin());
  }
  return corrected;
}
```
{% endcode %}

In `SwerveSubsystem.java`, the `updateFilteredOdometry` method:

{% code title="SwerveSubsystem.java (updateFilteredOdometry method)" %}
```java
private void updateFilteredOdometry() {
  lastSkidResult = skidDetector.detect(drive.getModuleStates(), getGyroYawRate());
  SwerveModulePosition[] rawPositions = drive.getModulePositions();
  Rotation2d gyroAngle = drive.getGyroRotation3d().toRotation2d();
  Distance[] deltas = new Distance[rawPositions.length];
  Rotation2d[] moduleAngles = new Rotation2d[rawPositions.length];
  for (int i = 0; i < rawPositions.length; i++) {
    deltas[i] = Meters.of(rawPositions[i].distance - lastRawPositions[i].distance);
    moduleAngles[i] = rawPositions[i].angle;
  }
  // A slipping wheel gets the travel the gripping wheels say it had, rather than its own (too far)
  // or none (which would read as stopped and undercount the robot's travel).
  Distance[] correctedDeltas =
      skidDetector.correctSlippingDeltas(
          deltas, moduleAngles, gyroAngle.minus(lastGyroAngle).getMeasure(), lastSkidResult);
  for (int i = 0; i < rawPositions.length; i++) {
    filteredPositions[i] =
        new SwerveModulePosition(
            filteredPositions[i].distance + correctedDeltas[i].in(Meters), rawPositions[i].angle);
    lastRawPositions[i] = new SwerveModulePosition(rawPositions[i].distance, rawPositions[i].angle);
  }
  lastGyroAngle = gyroAngle;
  filteredPoseEstimator.update(gyroAngle, filteredPositions);

  ratioPub.set(lastSkidResult.ratio());
  isSkiddingPub.set(lastSkidResult.isSkidding());
  slippingCountPub.set(lastSkidResult.slippingModuleCount());
  drive.getField2d().getObject("Filtered Pose").setPose(getFilteredPose());
}
```
{% endcode %}
{% endtab %}

{% tab title="Java, Commands v3" %}
`SkidDetector.java` is the same file as in Commands v2, and `updateFilteredOdometry()` in `SwerveMechanism` is the same method as in `SwerveSubsystem`. Only the commands differ: `driveFieldRelative(...)` is a coroutine.

Part of `SwerveMechanism.java`:

{% code title="SwerveMechanism.java (fragment)" %}
```java
public Command driveFieldRelative(Supplier<ChassisVelocities> speedsSupplier) {
  return run(coroutine -> {
    while (true) {
      drive.setFieldRelativeChassisSpeeds(speedsSupplier.get());
      coroutine.yield();
    }
  }).named("Field Oriented Drive");
}
```
{% endcode %}
{% endtab %}

{% tab title="C++" %}
This header is not part of the example robot: it is the `detect(...)` half of `SkidDetector.java`, for a C++ robot with four modules. Pass it `drive.GetModuleStates()` and your gyro's yaw rate. Port `correctSlippingDeltas(...)` from the Java tab the same way.

In `SkidDetector.hpp`:

{% code title="SkidDetector.hpp" %}
```cpp
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/velocity.hpp>

struct SkidResult {
  double ratio{1.0};
  bool isSkidding{false};
  std::array<bool, 4> slippingModules{false, false, false, false};
  int slippingCount{0};
};

class SkidDetector {
 public:
  SkidDetector(std::array<wpi::math::Translation2d, 4> locations,
               double ratioThreshold = 1.35,
               wpi::units::meters_per_second_t minTransSpeed = 0.20_mps)
      : m_locations(locations),
        m_ratioThreshold(ratioThreshold),
        m_minTransSpeedMps(minTransSpeed.value()) {}

  SkidResult Detect(const std::array<wpi::math::SwerveModuleVelocity, 4>& states,
                    wpi::units::radians_per_second_t gyroYawRate) const {
    const double omega = gyroYawRate.value();
    if (!std::isfinite(omega)) {
      return SkidResult{};
    }
    std::array<double, 4> trans{};
    double minSpeed = std::numeric_limits<double>::infinity();
    double maxSpeed = 0.0;

    for (std::size_t i = 0; i < 4; ++i) {
      const double speed = states[i].velocity.value();
      const double ang = states[i].angle.Radians().value();
      if (!std::isfinite(speed) || !std::isfinite(ang)) {
        return SkidResult{};
      }
      // Subtract pure rigid-body rotation: omega x r = (-omega * y, +omega * x).
      const double tx = speed * std::cos(ang) - (-omega * m_locations[i].Y().value());
      const double ty = speed * std::sin(ang) - (omega * m_locations[i].X().value());
      trans[i] = std::hypot(tx, ty);
      minSpeed = std::min(minSpeed, trans[i]);
      maxSpeed = std::max(maxSpeed, trans[i]);
    }

    // Apply deadband to the slowest module so low-speed encoder noise cannot spike max / min.
    if (minSpeed < m_minTransSpeedMps || minSpeed < kMinDivisorMps) {
      return SkidResult{};
    }

    SkidResult out;
    out.ratio = maxSpeed / minSpeed;
    out.isSkidding = out.ratio > m_ratioThreshold;
    if (out.isSkidding) {
      auto sorted = trans;
      std::sort(sorted.begin(), sorted.end());
      const double median = 0.5 * (sorted[1] + sorted[2]);
      for (std::size_t i = 0; i < 4; ++i) {
        const double hi = std::max(trans[i], median);
        const double lo = std::max(kMinDivisorMps, std::min(trans[i], median));
        if (hi / lo > m_ratioThreshold) {
          out.slippingModules[i] = true;
          out.slippingCount++;
        }
      }
      if (out.slippingCount == 0) {
        // Symmetric 2-vs-2 slip (both left wheels, say): flag the faster slipping pair.
        for (std::size_t i = 0; i < 4; ++i) {
          if (trans[i] / minSpeed > m_ratioThreshold) {
            out.slippingModules[i] = true;
            out.slippingCount++;
          }
        }
      }
    }
    return out;
  }

 private:
  static constexpr double kMinDivisorMps = 1e-6;
  std::array<wpi::math::Translation2d, 4> m_locations;
  double m_ratioThreshold;
  double m_minTransSpeedMps;
};
```
{% endcode %}
{% endtab %}
{% endtabs %}

## Make it yours

The threshold and deadband in the example are starting points. Change these for your robot, in this order:

{% stepper %}
{% step %}
### Match your module locations

Set `MODULE_LOCATIONS` in `Constants.SkidConstants` to the same `Translation2d` you give each module's [`SwerveModuleConfig.withLocation(...)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-module-config#builder-methods), in the same order (front left, front right, back left, back right).

**Check it:** drive straight and then spin in place on the robot. `Ratio` stays near `1.0` for both.
{% endstep %}

{% step %}
### Use your gyro's yaw rate

In `getGyroYawRate()`, return your gyro's yaw rate (for a Pigeon 2, `gyro.getAngularVelocityZWorld().getValue()`), counterclockwise positive. Never use `kinematics.toChassisVelocities(states).omega` on the robot.

**Check it:** spin the robot in place, counterclockwise seen from above. The yaw rate you return is positive, and `IsSkidding` stays `false`.
{% endstep %}

{% step %}
### Log before you filter

Drive hard on carpet with `NT:/SkidDetection/Ratio` graphed in AdvantageScope. Set `SKID_RATIO_THRESHOLD` just above the highest ratio you see during normal hard acceleration (usually between `1.30` and `1.45`).

**Check it:** drive the same way again, and `IsSkidding` stays `false`. Push the robot sideways while it drives, and `IsSkidding` turns `true`.
{% endstep %}

{% step %}
### Reset both estimates together

The example only resets the heading (`zeroHeading()`, on the zero gyro button). If you add a full reset (at the start of auto, for example), call [`drive.resetOdometry(pose)`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose), then `filteredPoseEstimator.resetPosition(drive.getGyroRotation3d().toRotation2d(), filteredPositions, pose)`. Always pass the gyro's own angle, as `zeroHeading()` does.

**Check it:** after the reset, the robot and `Filtered Pose` sit on the same spot on the 2D field.
{% endstep %}
{% endstepper %}

## If it did not work

* **`IsSkidding` turns true while the robot spins in place.** Your gyro's yaw rate has the wrong sign for WPILib (`+Z` up, counterclockwise positive). Negate the rate `getGyroYawRate()` returns.
* **`IsSkidding` flickers true at crawling speed.** Raise `MIN_MODULE_TRANSLATIONAL_SPEED`, from `0.20 m/s` to `0.30 m/s` for example.
* **`IsSkidding` turns true on every hard acceleration.** `SKID_RATIO_THRESHOLD` is too low for your robot: raise it as in [Log before you filter](#log-before-you-filter).
* **`Filtered Pose` drifts away from the robot during normal driving.** Check that `MODULE_LOCATIONS` is in the same order as [`drive.getModulePositions()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#odometry-and-pose): front left, front right, back left, back right.
* **Something else.** See [Troubleshooting](../../tutorials/troubleshooting.md).
