---
description: >-
  How a robot can tell it hit a wall or another robot without mistaking hard
  driving for a hit, and the example robot that does it with a Pigeon 2.
icon: burst
---

# Collision and jerk detection

**The idea:** notice the moment the robot hits a field wall or another robot, without mistaking hard driving for a hit.

Knowing that the robot was just hit is useful for pausing a fragile scoring sequence, trusting the wheel odometry less for a moment, or rumbling the driver's controller. This page is a reference: why the obvious check does not work, the idea that does, and where to read more. The [`collision_jerk_detection` example](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands2/collision_jerk_detection) in the YAMS repository puts it together, in Java with Commands v2 and [Commands v3](https://github.com/Yet-Another-Software-Suite/YAMS/tree/master/examples/commands3/collision_jerk_detection): a swerve robot with a Pigeon 2 gyro and a small `CollisionJerkMonitor` class that does the detecting. [The collision and jerk detection example](the-example.md) shows which file does what.

None of this is part of YAMS itself: the monitor is plain robot code that reads the gyro, so you can copy it into any robot.

## Words this page uses

* **Accelerometer:** the part of an IMU (a gyro that also measures acceleration, such as the Pigeon 2) that measures acceleration along its X, Y and Z axes, in g. One g is 9.81 m/s², the pull of gravity.
* **Body frame:** the robot's own axes. X points out the front of the robot, Y to its left and Z up, whichever way the robot faces or tilts.
* **Attitude:** which way the robot is facing and tilted, as a WPILib `Rotation3d`. The gyro reports it.
* **Linear acceleration:** how fast the robot's speed is changing, the acceleration you would expect from driving or a hit.
* **Jerk:** how fast the acceleration is changing, in g per second. Driving changes acceleration smoothly, so its jerk is small. A hit changes it in a single loop, so its jerk is large.
* **Latch:** a flag that turns on when a hit is detected and stays on for a short time afterward, so code that checks it a few loops later still sees it. In the example it is `bumpedRecently`.

## Why checking the total acceleration fails

An accelerometer sitting still on the floor does not read zero: it reads 1 g pointing up, because the floor is holding it up against gravity. Every reading is the robot's linear acceleration plus that 1 g.

A common shortcut is to take the length of the whole reading, subtract 1 g, and call anything over a threshold such as 0.5 g a collision. The math breaks both ways:

* **It misses side hits.** A 0.9 g hit from the side, on flat carpet, reads (0, 0.9, 1.0) g. The length of that is sqrt(0.9² + 1.0²) = 1.345 g, and 1.345 g minus 1 g is only 0.345 g: below the threshold, so the hit is **missed**.
* **It flags hard driving.** A smooth 1.2 g swerve acceleration reads (1.2, 0, 1.0) g. Its length is sqrt(1.2² + 1.0²) = 1.562 g, which leaves 0.562 g: above the threshold, so the robot **reports a hit** it never had.

The fix has two parts:

1. **Subtract gravity as a direction, not as a length.** Gravity always points down on the field. Using the gyro's attitude, the monitor works out which way "up" is in the robot's body frame, and subtracts 1 g along that direction from each axis. What is left is the true linear acceleration, even when the robot is tilted on a ramp. The 0.9 g side hit now reads 0.9 g.
2. **Look at jerk, not acceleration.** Hard driving and a hit can both reach 1 g, but driving gets there over many loops. The monitor compares each loop's linear acceleration with the last loop's: the change, divided by the time between them, is the jerk. Smooth 1.2 g driving peaks at about 3.8 g/s, while a 0.9 g hit that arrives within one 20 ms loop is 0.9 / 0.02 = 45 g/s.

<figure><img src="../../.gitbook/assets/collision-jerk-3d-gravity-subtraction.png" alt="Two graphs over 4 seconds. Left: during a 1.2 g drive, the naive check (red dashed) rises to 0.56 g and crosses its 0.5 g threshold, and during a 0.9 g side hit it reaches only 0.345 g, while the gravity-subtracted acceleration (blue) shows the full 1.2 g and 0.9 g. Right: jerk stays below 4 g/s during the drive and spikes to 45 g/s at the hit, well above the 20 g/s threshold, and the bumpedRecently latch stays on for 0.6 seconds after it."><figcaption><p>Left: subtracting gravity as a direction recovers the full 0.9 g side hit, which the naive check reads as 0.345 g, and does not flag the 1.2 g drive. Right: jerk separates the hit (45 g/s) from smooth 1.2 g driving (about 3.8 g/s).</p></figcaption></figure>

## How the monitor works

| Job | How the example does it |
| --- | --- |
| Find the true linear acceleration | `removeGravity(...)` turns the field's (0, 0, 1 g) into the body frame with the inverse of the gyro's attitude, `new Rotation3d(attitude.getQuaternion().inverse())`, and subtracts it from the accelerometer reading |
| Tell hits from hard driving | `update(...)` computes the jerk, the length of (this loop's linear acceleration minus last loop's) divided by the time between them, and counts a hit only when the jerk reaches `jerkThresholdGsPerSecond` and the linear acceleration reaches `minImpactLinearAccelGs` |
| Count one hit once | After a hit, no new hit is counted until `collisionCooldown` has passed, so one impact that rattles for a few loops counts once |
| Keep the latch on after a hit | `bumpedRecently` stays true for `bumpLatchDuration` after the last hit |
| Survive a bad gyro reading | A reading that is not a number (`NaN`) or infinite is ignored, and the latch keeps its value instead of turning off |
| Let you see which way the hit came from | `getLastLinearAccelVectorGs()` returns the last linear acceleration as a body frame vector, so you can tell a hit from the front from one from the side |

All of these numbers come in through `CollisionJerkMonitor.Config`, and the example sets them in `Constants`.

## Read these first

| Source | Read it for |
| --- | --- |
| Kauai Labs' [navX-MXP Collision Detection](https://pdocs.kauailabs.com/navx-mxp/examples/collision-detection/) example | The same jerk idea on a different IMU, with how to pick the threshold by recording your robot. |
| WPILib's [Transformations](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/geometry/transformations.html) | How `Rotation3d` and `Translation3d` turn a vector from one frame into another, which is how gravity gets into the body frame. |

## WPILib building blocks

| Class | Why it matters here |
| --- | --- |
| `Rotation3d` and `Translation3d` | The gyro's attitude, and the gravity and acceleration vectors it rotates. |
| `Timer.getTimestamp()` | The time of each reading in seconds, so the jerk divides by the real time between loops. |
| `LinearAcceleration` and `Time` (`org.wpilib.units.measure`) | The units `CollisionJerkMonitor.update(...)` takes, so a reading in g cannot be passed in as m/s² by mistake. |
