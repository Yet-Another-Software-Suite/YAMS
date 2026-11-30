# OdometryPods

**Package:** `yams.core.mechanisms.mecanum`

The odometry pods a [`MecanumDrive`](mecanum-drive.md) tracks its pose with, in place of its mecanum wheels, set with [`MecanumDriveConfig.withOdometryPods`](mecanum-drive-config.md#odometry-pods). An odometry pod, also called a dead wheel, is an unpowered omni wheel with a relative quadrature encoder, on two of the SystemCore's DIO ports. Mecanum wheels slip, so odometry from them drifts. Odometry pods are unpowered and don't slip.

Each pod is its WPILib `Encoder` and where it touches the floor, from the robot's center (X forward, Y left). Set up each `Encoder` before giving it to the pods: its distance per pulse in meters, and its rate window, direction and encoding type as needed. [How do I set up odometry pods?](https://yams.yassrobotics.com/documentation/how-to-motor-controllers-and-sensors/how-do-i-set-up-odometry-pods) walks through each.

```java
Encoder xEncoder = new Encoder(0, 1); // A on DIO 0, B on DIO 1
Encoder yEncoder = new Encoder(2, 3);
xEncoder.setDistancePerPulse(Math.PI * Millimeters.of(32).in(Meters) / 500);
yEncoder.setDistancePerPulse(Math.PI * Millimeters.of(32).in(Meters) / 500);

config.withOdometryPods(OdometryPods.twoPods(
    xEncoder, new Translation2d(Inches.of(0), Inches.of(3)),
    yEncoder, new Translation2d(Inches.of(-4), Inches.of(0))));
```

## Factories

| Factory                                                                                                                            | Description                                                                                                  |
| ---------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------ |
| `static twoPods(Encoder xPod, Translation2d xLocation, Encoder yPod, Translation2d yLocation)`                                     | One pod reading forward and one reading left, with the heading from the gyro. The usual FTC layout.         |
| `static threePods(Encoder leftXPod, Translation2d leftXLocation, Encoder rightXPod, Translation2d rightXLocation, Encoder yPod, Translation2d yLocation)` | Two pods reading forward on either side of the center and one reading left. The pods measure the heading. |

Each forward (X) pod's encoder must count up when the robot moves forward, and the left (Y) pod's when it moves left. `threePods` throws an `IllegalArgumentException` if the forward pods are the same distance from the center sideways, since then they can't see the robot turn.

## Methods

| Method                                                   | Returns               | Description                                                                                                         |
| -------------------------------------------------------- | --------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `getDistances()`                                         | `Distance[]`          | How far each pod has rolled, from its encoder's `getDistance()` in meters.                                          |
| `getEncoders()`                                          | `List<Encoder>`       | Each pod's encoder, in the order they were given.                                                                   |
| `getLocations()`                                         | `List<Translation2d>` | Where each pod touches the floor, in the order they were given.                                                     |
| `measuresHeading()`                                      | `boolean`             | True for `threePods`, which measure the heading; false for `twoPods`, which take it from the gyro.                  |
| `toTwist(Distance[] podDeltas, Rotation2d headingDelta)` | `Twist2d`             | How the robot moved, in its own frame, from how far each pod rolled. `headingDelta` is the gyro's turn, ignored when the pods measure the heading. Pods off the robot's center roll when it turns; this takes that out. |
| `toPodDeltas(Twist2d twist)`                             | `Distance[]`          | How far each pod rolls when the robot moves by `twist`.                                                             |

## Simulation

In simulation, `MecanumDrive.simIterate()` moves each pod's encoder with WPILib's `EncoderSim`, by how far its spot on the simulated robot moved, and sets its rate. `getDistance()` and `getRate()` read the simulated motion, rounded to whole pulses as on the robot.
