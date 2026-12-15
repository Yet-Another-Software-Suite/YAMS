---
description: >-
  The collision_jerk_detection example robot in the YAMS repository: which file
  does each part of the idea, how to run it, and how to tune it for your robot.
icon: code
---

# The collision and jerk detection example

The [`collision_jerk_detection` example](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/collision_jerk_detection) in the YAMS repository is a swerve robot that notices when it is hit. Every loop, it reads the Pigeon 2 gyro's attitude and acceleration, hands them to a `CollisionJerkMonitor`, and publishes what the monitor found to NetworkTables. The left stick drives and the right stick turns. It comes in Java with Commands v2 and [Commands v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/collision_jerk_detection).

[Collision and jerk detection](./) explains the idea and the words this page uses. This page connects it to the code: what each file does, and where each idea lives in it.

**It builds on:** the [Swerve Drive](../../tutorials/swerve-drive/) tutorial, whose drive it reuses.

{% hint style="info" %}
The thresholds in `Constants` are placeholders, and the robot has only run in simulation. Tune them on your robot as in [Tune it for your robot](#tune-it-for-your-robot). The example is Java only, but the monitor uses only WPILib geometry and units, so the same approach works in C++.
{% endhint %}

## Run it first

1. In the YAMS repository, generate the project from `examples`: `make collision_jerk_detection` for Commands v2, or `make commands3-collision_jerk_detection` for Commands v3. The [examples README](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples#readme) explains what that does.
2. Open the generated folder, `examples/generated/collision_jerk_detection` (or `commands3-collision_jerk_detection`), in VS Code, and run **WPILib: Simulate Robot Code**.
3. Connect a controller and enable teleop (for Commands v3, pick **Collision Jerk Detection**). Drive around with the sticks.

Open AdvantageScope and graph these:

* `NT:/Collision/LinearAccelGs`: the length of the linear acceleration, after gravity is subtracted.
* `NT:/Collision/JerkGsPerSecond`: the jerk the monitor compares with its threshold.
* `NT:/Collision/BumpedRecently` and `NT:/Collision/CollisionCount`: the latch, and how many hits it has counted.

The simulated Pigeon 2 doesn't feel the robot's acceleration. So in simulation the jerk stays near 0 and the count stays at 0, however you drive. Simulation only shows that the robot runs and publishes the values.

`CollisionJerkMonitorTest` checks the detecting itself. It feeds the monitor a 0.9 g side hit, smooth 1.2 g driving, a robot resting on a ramp, and readings that aren't numbers. To see a real hit, run it on a robot, as in [Tune it for your robot](#tune-it-for-your-robot).

## Where each idea is in the code

The file names are the Commands v2 ones. In Commands v3, `SwerveSubsystem` is `SwerveMechanism`, and the driving that `RobotContainer` sets up is in `opmodes/teleop/CollisionJerkTeleop`. `CollisionJerkMonitor` is the same file in both.

* **Subtracting gravity as a direction**
  * Read about it in: [Why checking the total acceleration fails](./#why-checking-the-total-acceleration-fails)
  * In the example: `CollisionJerkMonitor.removeGravity(...)`
* **Jerk, the threshold, the cooldown and the latch**
  * Read about it in: [How the monitor works](./#how-the-monitor-works)
  * In the example: `CollisionJerkMonitor.update(...)`
* **The thresholds and times**
  * Read about it in: [Tune it for your robot](#tune-it-for-your-robot).
  * In the example: `CollisionConstants` in `Constants`
* **Feeding the gyro into the monitor every loop**
  * Read about it in: [The monitor in the drive](#the-monitor-in-the-drive).
  * In the example: `periodic()` in `SwerveSubsystem` (in Commands v3, `SwerveMechanism.periodic()`, called from `Robot.robotPeriodic()`)
* **Checking the math without a robot**
  * Read about it in: [Why checking the total acceleration fails](./#why-checking-the-total-acceleration-fails)
  * In the example: `CollisionJerkMonitorTest` for the monitor, and `CollisionJerkDetectionTest`, which runs the whole robot in simulation and checks that driving counts no hits.

## The jerk check

After `removeGravity(...)` gives this loop's linear acceleration, `update(...)` compares it with last loop's. Click an ⓘ for what a line does:

<pre class="language-java" data-title="CollisionJerkMonitor.java (from update)"><code class="lang-java">double dtSeconds = nowSeconds - lastTimestampSeconds;
if (dtSeconds &gt;= MIN_DT_SECONDS) {
  // How much the acceleration changed since last loop, divided by the time between them.
  double <a data-footnote-ref href="#user-content-fn-1" title="note">jerkGsPerSec</a> = linearAccelGs.minus(lastLinearAccelGs).getNorm() / dtSeconds;
  lastJerkGsPerSecond = jerkGsPerSec;

  boolean cooldownElapsed =
      !hasLastCollision || (nowSeconds - lastCollisionTimestampSeconds) &gt;= <a data-footnote-ref href="#user-content-fn-2" title="note">collisionCooldownSeconds</a>;
  if (cooldownElapsed
      &amp;&amp; jerkGsPerSec &gt;= jerkThresholdGsPerSecond
      &amp;&amp; <a data-footnote-ref href="#user-content-fn-3" title="note">linearMagGs &gt;= minImpactLinearAccelGs</a>) {
    hasLastCollision = true;
    lastCollisionTimestampSeconds = nowSeconds;
    collisionCount++;
  }
}
</code></pre>

Before this, `update(...)` returns early, keeping `bumpedRecently` as it was, if any reading is `NaN` or infinite. After it, `bumpedRecently` is set to whether the last hit was within `bumpLatchDuration`.

## The monitor in the drive

The drive owns the gyro, so it feeds the monitor in its `periodic()` and publishes the results:

{% tabs %}
{% tab title="Java, Commands v2" %}
<pre class="language-java" data-title="SwerveSubsystem.java (fragment)"><code class="lang-java">@Override
public void periodic() {
  drive.updateTelemetry();
  collisionMonitor.update(
      Seconds.of(Timer.getTimestamp()),
      // The Pigeon 2's own attitude, in the same axes as its accelerations.
      gyro.getRotation3d(),
      <a data-footnote-ref href="#user-content-fn-4" title="note">Gs.of</a>(gyro.getAccelerationX().getValueAsDouble()),
      Gs.of(gyro.getAccelerationY().getValueAsDouble()),
      Gs.of(gyro.getAccelerationZ().getValueAsDouble()));

  linearAccelPub.set(collisionMonitor.getLastLinearAccelGs());
  jerkPub.set(collisionMonitor.getLastJerkGsPerSecond());
  bumpedPub.set(collisionMonitor.isBumpedRecently());
  collisionCountPub.set(collisionMonitor.getCollisionCount());
}
</code></pre>
{% endtab %}

{% tab title="Java, Commands v3" %}
A Commands v3 `Mechanism` has no periodic hook, so `Robot.robotPeriodic()` calls `drive.periodic()` before it runs the scheduler.

Part of `SwerveMechanism.java`:

<pre class="language-java" data-title="SwerveMechanism.java (fragment)"><code class="lang-java">public void periodic() {
  drive.updateTelemetry();
  collisionMonitor.update(
      Seconds.of(Timer.getTimestamp()),
      // The Pigeon 2's own attitude, in the same axes as its accelerations.
      gyro.getRotation3d(),
      <a data-footnote-ref href="#user-content-fn-4" title="note">Gs.of</a>(gyro.getAccelerationX().getValueAsDouble()),
      Gs.of(gyro.getAccelerationY().getValueAsDouble()),
      Gs.of(gyro.getAccelerationZ().getValueAsDouble()));

  linearAccelPub.set(collisionMonitor.getLastLinearAccelGs());
  jerkPub.set(collisionMonitor.getLastJerkGsPerSecond());
  bumpedPub.set(collisionMonitor.isBumpedRecently());
  collisionCountPub.set(collisionMonitor.getCollisionCount());
}
</code></pre>
{% endtab %}
{% endtabs %}

To use the result elsewhere, `getCollisionMonitor()` on the drive returns the monitor, and `new Trigger(swerve.getCollisionMonitor()::isBumpedRecently)` turns the latch into a trigger, for example to rumble the driver's controller.

## Tune it for your robot

Every number in `CollisionConstants` stands in for a measurement from your robot. Do this on the real robot, on carpet, with room to drive.

{% stepper %}
{% step %}
### Check the reading at rest

With the robot sitting still and flat, graph `Collision/LinearAccelGs`.

**Check it:** it reads close to 0 g. If it reads about 2 g, your IMU reports gravity as -1 g on Z: see [If it did not work](#if-it-did-not-work).
{% endstep %}

{% step %}
### Record hard driving

Drive full speed figure eights and hard stops, without hitting anything, while you log `Collision/JerkGsPerSecond`. Set `JERK_THRESHOLD_GS_PER_SECOND` comfortably above the highest jerk you saw. The example's 20 g/s is a placeholder.

**Check it:** drive the same way again, and `Collision/CollisionCount` stays where it started.
{% endstep %}

{% step %}
### Check a real hit

Drive slowly into a padded wall, then a little faster. If a hit is not counted, lower `JERK_THRESHOLD_GS_PER_SECOND` or `MIN_IMPACT_LINEAR_ACCEL_GS` (0.5 g in the example), and repeat the hard driving step to make sure driving still counts nothing.

**Check it:** each hit raises `Collision/CollisionCount` by one, and `Collision/BumpedRecently` turns true.
{% endstep %}

{% step %}
### Set the latch and the cooldown

* **`BUMP_LATCH_DURATION`** (0.6 seconds in the example): how long `BumpedRecently` stays true after a hit. Long enough for the driver to feel a rumble, or for a scoring sequence to wait for the robot to stop bouncing.
* **`COLLISION_COOLDOWN`** (0.25 seconds): keeps one hit that rattles for a few loops from counting twice.

**Check it:** one hit raises the count by exactly one, and `Collision/BumpedRecently` stays true for about the latch time.
{% endstep %}
{% endstepper %}

## If it did not work

* **`LinearAccelGs` reads about 2 g with the robot still on flat ground.** Your IMU reports gravity as -1 g on Z instead of +1 g, so subtracting +1 g doubles it. Negate the Z reading before passing it to `update(...)`.
* **`LinearAccelGs` isn't near 0 after you swap in your own gyro.** Give `update(...)` the attitude and the accelerations from the same IMU, in the same axes.
  * The example passes `gyro.getRotation3d()`, not [`drive.getGyroRotation3d()`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/swerve-drive#gyro).
  * Why: a gyro can be mounted on its side, with a [`GyroAxis`](https://yams.yassrobotics.com/api-reference/java-reference/swerve/gyro-axis) other than `YAW` (see [How do I use a gyro mounted on its side?](../../how-to-motor-controllers-and-sensors/how-do-i-use-a-gyro-mounted-on-its-side.md)). Then the drive's attitude is turned into the robot's axes, but the accelerations stay in the gyro's. Gravity would then be subtracted along the wrong axes.
* **Driving over a bump or a field element counts as a hit.** Going over a bump is a real up and down jerk. If you only want hits from walls and robots, compute the jerk from only the X and Y parts of the linear acceleration in `update(...)`.
* **The count never goes up in simulation.** That is expected: the simulated gyro does not feel the robot's acceleration. See [Run it first](#run-it-first).
* **Something else.** See [Troubleshooting](../../tutorials/troubleshooting.md).

[^1]: How fast the acceleration is changing: the jerk.

    **Units:** g per second

    A hit changes it sharply, smooth driving doesn't.

[^2]: After a hit, no new hit counts until the cooldown passes.

    One collision rattles for several loops, and should count once.

[^3]: A hit needs a real push as well as a sharp change.

    So a small rattle with a high jerk doesn't count.

[^4]: The Pigeon 2 reports its acceleration in g, so each reading goes in as `Gs.of(...)`.
