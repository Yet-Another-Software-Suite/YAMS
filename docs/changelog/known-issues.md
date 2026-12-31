---
description: Problems we know about, and what to do until they're fixed
icon: triangle-exclamation
---

# Known issues

Most of these are bugs in REVLib `2027.0.0-beta-1` that affect YAMS, and most are already reported to REV. If an issue comes from somewhere else, it says so.

**On a real robot, [update your SPARKs to firmware 27.0.2](#update-your-spark-firmware).** The other issues only affect simulated SPARKs, unless one says otherwise. Other motor controllers aren't affected.

## In your robot simulation

### A SPARK can't use a detached encoder for its closed loop

**What you see:** your simulation stops with an `UnsupportedOperationException` (C++ `std::runtime_error`).

**When:** a PID or trapezoidal profile uses an encoder the SPARK reads over CAN, such as a MAXSpline Encoder.

**What to do:** use the motor's own encoder in simulation, and the detached encoder on the real robot.

{% tabs %}
{% tab title="Java" %}
```java
.withUseExternalFeedbackEncoder(RobotBase.isReal())
```
{% endtab %}

{% tab title="C++" %}
```cpp
.WithUseExternalFeedbackEncoder(wpi::RobotBase::IsReal())
```
{% endtab %}
{% endtabs %}

In simulation, reading the detached encoder reads the motor's encoder instead. An alert reminds you. The angle wraps as a real encoder's does: a mechanism at -90° reads 270°, unless you set a wrapping range. A mechanism resting at 0° can jump between 0° and 360°. To avoid that, wrap from -180° to 180° with `withWrapping(Degrees.of(-180), Degrees.of(180))` (C++ `WithWrapping(-180_deg, 180_deg)`).

Follow it in [#365](https://github.com/Yet-Another-Software-Suite/YAMS/issues/365).

### An external encoder on a SPARK updates one loop late

**What you see:** right after the robot starts, or after `setEncoderPosition(...)`, the external encoder still reads its old angle.

**When:** you use an absolute or quadrature encoder on a SPARK, and read it before the next `simIterate()`.

**What to do:** call the mechanism's `simIterate()` in `simulationPeriodic()`, and read the encoder after it. The motor's own encoder doesn't wait for `simIterate()`.

This one isn't a REVLib bug. YAMS moves simulated external encoders only in `simIterate()`.

### A SPARK stops limiting current above 115A

**What you see:** a stalled or hard-pushing motor draws far more than your `withStatorCurrentLimit(...)`. With a 40A limit, a stalled NEO Vortex at full throttle reported 135A.

**When:** the current passes the SPARK's secondary current limit, 115A by default. One NEO can't draw that much, but one NEO Vortex or two NEOs can.

**What to do:** turn the secondary limit off in simulation, with a vendor config. Use `SparkMaxConfig` for a SPARK MAX.

{% tabs %}
{% tab title="Java" %}
```java
SparkFlexConfig sparkConfig = new SparkFlexConfig();
if (RobotBase.isSimulation()) {
  sparkConfig.secondaryCurrentLimit(0);
}
// Then add this to your motor's config:
.withVendorConfig(sparkConfig)
```
{% endtab %}

{% tab title="C++" %}
```cpp
rev::spark::SparkFlexConfig sparkConfig;
if (wpi::RobotBase::IsSimulation()) {
  sparkConfig.SecondaryCurrentLimit(0);
}
// Then add this to your motor's config:
.WithVendorConfig(&sparkConfig)
```
{% endtab %}
{% endtabs %}

Follow it in [#369](https://github.com/Yet-Another-Software-Suite/YAMS/issues/369).

### A SPARK doesn't limit negative current

**What you see:** a mechanism pushes harder in the negative direction than in the positive one. The SPARK's own `getOutputCurrent()` also reads 0A there.

**When:** the motor's current is negative, such as at -0.8 throttle. Positive current under 115A is limited correctly.

**What to do:** don't use the simulation to check how strong a mechanism is in the negative direction. Still set `withStatorCurrentLimit` for your real robot.

Follow it in [#369](https://github.com/Yet-Another-Software-Suite/YAMS/issues/369).

### A SPARK forgets a position set as the robot starts

**What you see:** the encoder starts at 0, not at the position you set.

**When:** your code calls `setPosition(...)` on the SPARK's own encoder as the robot starts.

**What to do:** use `withStartingPosition(...)` instead. It works in simulation.

Follow it in [#368](https://github.com/Yet-Another-Software-Suite/YAMS/issues/368).

## On a real robot

### Update your SPARK firmware

REV fixed three bugs in SPARK MAX and SPARK Flex firmware `27.0.2`. On older 2027 firmware, they can affect a SPARK that runs its own closed loop:

* **An arm settles above or below its setpoint.** With an `ArmFeedforward`, the SPARK works out gravity from the wrong angle. See [#367](https://github.com/Yet-Another-Software-Suite/YAMS/issues/367).
* **A mechanism speeds up too slowly, then runs past its setpoint.** This happens with `withTrapezoidalProfile(maxVelocity, maxAcceleration)` and no `withClosedLoopTolerance(...)`. See [#366](https://github.com/Yet-Another-Software-Suite/YAMS/issues/366).
* **An arm or elevator sags near its setpoint.** With `withClosedLoopTolerance(...)`, the SPARK drops the feedforward, kG included, once the mechanism is within the tolerance.

**What to do:**

1. Update every SPARK to `27.0.2` with the REV Hardware Client.
2. If you use a feedforward, check your kG again. A value tuned on older firmware can be wrong now.

We haven't tested `27.0.2` on a real SPARK yet. If you still see one of these, [tell us](https://github.com/Yet-Another-Software-Suite/YAMS/issues/new).

In simulation, YAMS already works around the first two. REVLib `2027.0.0-beta-1` still simulates the older firmware.

REV's release notes: [SPARK MAX](https://github.com/REVrobotics/REV-Software-Binaries/releases/tag/sm-27.0.2) and [SPARK Flex](https://github.com/REVrobotics/REV-Software-Binaries/releases/tag/sf-27.0.2).

## In your own unit tests

* **The tests crash Java:** this can happen when a test drops a SPARK it made. Keep every SPARK in a `static` list until the tests end. See [#370](https://github.com/Yet-Another-Software-Suite/YAMS/issues/370).
* **`getFeedbackSensor()` returns `kNoSensor` for a detached encoder:** only the reported value is wrong, and only in Java. See [#371](https://github.com/Yet-Another-Software-Suite/YAMS/issues/371).
* **Resetting a SPARK MAX throws an `IllegalStateException`:** this happens in Java after using its alternate encoder. The reset still works, so catch the exception. See [#372](https://github.com/Yet-Another-Software-Suite/YAMS/issues/372).

## In YAMS's own tests

This is only for people who work on YAMS. Some of its tests are flaky: they fail now and then, with no change to the code. We don't know why yet.

**What to do:** run the failed test group again. If the same test keeps failing, look for a real bug.

**Java, with a simulated TalonFX or TalonFXS:**

* **`VoltageLiveTuningTest`:** the first readings are 0V, not 1V.
* **`AbsoluteEncoderRangeTest`, `ZeroOffsetTest`, `ZeroOffsetWrappingTest` and `CANdiTest`:** the mechanism stays at 0° or stops at the wrong angle, or an encoder still has an old setting.
* **`ADRCClosedLoopTest`:** the pivot stops 1° to 3° from its goal.
* **`VendorSimulationTest`:** the voltage or the current limit doesn't match.
* **`FeedbackTest`:** the output is 0.
* **`MecanumDriveTest`:** a wheel doesn't turn as it should, so the drive goes the wrong way.

**Java, with a simulated SPARK MAX:**

* **`DoubleFlyWheelLiveTuningTest`** in the Commands v3 `double_flywheel` example: a wheel isn't at the speed it should be.

**C++:**

* **`TalonParity.CANcoderExternalEncoder`:** the CANcoder's reading is missing or too old.
* **`SwerveDriveTest.LockPoseSetsXPattern`:** a wheel is at the wrong angle.
* **`SwerveDriveTest.VoltageTuningRunsWithoutTheClosedLoop`:** a motor gets 0V, not 1V.
* **`PivotTest.PivotPositionPID` and `PivotTest.SMCPositionPID`:** the pivot doesn't move.

## Found something else?

[Report it on GitHub](https://github.com/Yet-Another-Software-Suite/YAMS/issues/new) with your motor controller, your vendor library version, and whether it happens in simulation or on a real robot.
