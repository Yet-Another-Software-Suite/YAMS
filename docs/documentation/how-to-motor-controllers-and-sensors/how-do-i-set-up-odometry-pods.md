---
icon: circle-dot
---

# How do I set up odometry pods?

**Goal:** track a mecanum drive's pose with odometry pods instead of its wheels, from wiring the encoders to checking the pose on the robot.

Odometry pods, also called dead wheels, are small unpowered omni wheels sprung against the floor, each with an encoder. Mecanum wheels slip, so a pose worked out from them drifts. Nothing drives a pod, so it doesn't slip. [Mecanum Drive](../understanding/mecanum-drive.md#odometry-pods) explains how the drive uses them.

## Before you start

* A working [`MecanumDrive`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive), as on the [Mecanum Drive](../understanding/mecanum-drive.md#basic-mecanum-config) page.
* A gyro set with [`withGyro(...)`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#gyro), for two pods. Three pods measure the heading themselves: see [Three pods](#three-pods).
* Each pod's encoder is a relative quadrature encoder, with an A and a B signal wire.
* The pod wheel's diameter, and the encoder's pulses per revolution from its datasheet.

Most robots have two pods: one reading forward (X) travel and one reading left (Y) travel.

<figure><img src="../.gitbook/assets/mech-mecanum-odometry-pods.png" alt="A robot seen from above with an X pod 3 inches left of the center, reading forward, and a Y pod 4 inches behind the center, reading left. Beside it, the OdometryPods.twoPods call that describes them: each pod's Encoder and location."><figcaption><p>Each pod is its encoder and where it touches the floor.</p></figcaption></figure>

## Set up the pods

{% stepper %}
{% step %}
### Wire the encoders

Plug each encoder's A and B wires into two DIO ports on the SystemCore. Write down which ports each pod uses.

**Check it:** each pod has its own two DIO ports, and no other device uses them.
{% endstep %}

{% step %}
### Create an `Encoder` for each pod

WPILib's `Encoder` reads a quadrature encoder. Its arguments are the A port, the B port, whether to reverse it, and the encoding type:

```java
import org.wpilib.hardware.discrete.CounterBase.EncodingType;
import org.wpilib.hardware.rotation.Encoder;

// A on DIO 0, B on DIO 1.
private final Encoder xEncoder = new Encoder(0, 1, false, EncodingType.X4);
// A on DIO 2, B on DIO 3.
private final Encoder yEncoder = new Encoder(2, 3, false, EncodingType.X4);
```

`EncodingType.X4`, the default, counts the rising and falling edges of both signals, for four times the resolution of `X1`. Use it unless the encoder's signals are too noisy for it.

**Check it:** the code builds and deploys, and pushing the robot by hand changes each encoder's `get()`.
{% endstep %}

{% step %}
### Set the distance per pulse

YAMS reads each pod's `getDistance()` in meters. The distance per pulse is the pod wheel's circumference in meters over the encoder's pulses per revolution. In your subsystem's or mechanism's constructor:

```java
// The pods' wheel diameter, and the encoder's rated pulses per revolution.
private static final Distance POD_WHEEL_DIAMETER = Millimeters.of(32);
private static final double POD_PULSES_PER_REVOLUTION = 500;

for (Encoder encoder : new Encoder[] {xEncoder, yEncoder}) {
  encoder.setDistancePerPulse(Math.PI * POD_WHEEL_DIAMETER.in(Meters) / POD_PULSES_PER_REVOLUTION);
}
```

Measure the pod wheel: pod wheels come in different sizes. Pulses per revolution are also called cycles per revolution. A datasheet that gives counts per revolution with every edge counted, as FTC's "ticks per revolution" do, means four times the pulses: divide it by 4. The distance per pulse is the same for any encoding type, because WPILib accounts for it.

**Check it:** push the robot forward 1 meter along a tape measure. The X pod's `getDistance()` reads close to 1.
{% endstep %}

{% step %}
### Check each pod's direction

The X pod must count up when the robot moves forward, and the Y pod when it moves left. Push the robot each way and watch `getDistance()`. For a pod that counts the wrong way, pass `true` as its third argument, `new Encoder(2, 3, true, EncodingType.X4)`, or call `setReverseDirection(true)`.

**Check it:** pushing forward makes the X pod count up, and pushing left makes the Y pod count up.
{% endstep %}

{% step %}
### Set the rate window

`getRate()` is the pod's speed in meters per second, averaged over the rate window: from 5 to 255 milliseconds, 50 by default. A shorter window follows speed changes sooner but is noisier. YAMS reads only the distance, so this matters for your own use of `getRate()`, such as logging.

```java
xEncoder.setRateWindow(20); // milliseconds
yEncoder.setRateWindow(20);
```

**Check it:** with the robot still, `getRate()` reads 0, and pushing it reads a steady speed.
{% endstep %}

{% step %}
### Give the pods to the drive

Measure where each pod's wheel touches the floor, from the robot's center (X forward, Y left), and give the drive each pod's `Encoder` and location:

```java
import yams.core.mechanisms.mecanum.OdometryPods;

config.withOdometryPods(OdometryPods.twoPods(
    xEncoder, new Translation2d(Inches.of(0), Inches.of(3)),
    yEncoder, new Translation2d(Inches.of(-4), Inches.of(0))));
```

**Check it:** push the robot 1 meter forward, then 1 meter left. `NT:/Mechanisms/<name>/pose` follows it.
{% endstep %}

{% step %}
### Check the locations

A pod that is off the robot's center rolls when the robot turns in place. The drive takes that roll out using the pod's location and how far the gyro turned, so a wrong location shows up as the pose moving while the robot spins.

**Check it:** spin the robot in place a few times. The pose stays where it started. If it drifts in a circle, measure the pods again.
{% endstep %}
{% endstepper %}

## Three pods

Some robots have three pods: two reading forward on either side of the center, and one reading left. They measure the heading themselves, from how differently the two forward pods roll, so odometry doesn't use the gyro. The further apart the forward pods are, the more precise the heading. Set up each encoder as above.

```java
config.withOdometryPods(OdometryPods.threePods(
    leftEncoder, new Translation2d(Inches.of(0), Inches.of(6)),
    rightEncoder, new Translation2d(Inches.of(0), Inches.of(-6)),
    yEncoder, new Translation2d(Inches.of(-4), Inches.of(0))));
```

Without a gyro the drive leaves out its `gyro` telemetry. Anti-tipping and [`withGyroAngularVelocityScaleFactor`](https://yams.yassrobotics.com/api-reference/java-reference/mecanum/mecanum-drive-config#chassis-speed-corrections) still need a gyro.

## In simulation

YAMS moves each pod's encoder with WPILib's `EncoderSim`, by how far its spot on the simulated robot moved, and sets its rate. The encoders count as they would on the robot, so `getDistance()` and `getRate()` work in simulation too.

## If it did not work

| What you see                                          | Likely cause                                                                                     |
| ----------------------------------------------------- | ------------------------------------------------------------------------------------------------ |
| The pose doesn't move when the robot does             | The wrong DIO ports, or no distance per pulse, so `getDistance()` stays at 0.                    |
| The pose moves the wrong way along one axis           | That pod counts the wrong way: see [Check each pod's direction](#check-each-pods-direction).     |
| The pose is too far or too short                      | The distance per pulse: check the wheel diameter, and whether the datasheet gave counts or pulses. |
| The pose moves in a circle while the robot spins      | A pod's location: see [Check the locations](#check-the-locations).                              |
| `threePods` throws an `IllegalArgumentException`      | Both forward pods are the same distance from the center sideways, so they can't see the robot turn. |
