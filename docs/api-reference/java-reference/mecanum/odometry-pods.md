# OdometryPods

**Package:** `yams.core.mechanisms.mecanum`

The [odometry pods](odometry-pod.md) a [`MecanumDrive`](mecanum-drive.md) tracks its pose with, in place of its mecanum wheels, set with [`MecanumDriveConfig.withOdometryPods`](mecanum-drive-config.md#odometry-pods). Mecanum wheels slip, so odometry from them drifts. Odometry pods are unpowered and don't slip.

```java
config.withOdometryPods(OdometryPods.twoPods(xPod, yPod));
```

## Factories

| Factory                                                                                   | Description                                                                                                      |
| ----------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------- |
| `static twoPods(OdometryPod parallel, OdometryPod perpendicular)`                         | One pod reading forward and one reading left, with the heading from the gyro. The usual FTC layout.             |
| `static threePods(OdometryPod leftParallel, OdometryPod rightParallel, OdometryPod perpendicular)` | Two pods reading forward on either side of the center and one reading left. The pods measure the heading. |

Both throw an `IllegalArgumentException` for pods that can't tell the robot's motion apart: two pods reading the same direction, or forward pods on the same line, which can't see the robot turn.

## Methods

| Method                                                   | Returns             | Description                                                                                                         |
| -------------------------------------------------------- | ------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `getPods()`                                              | `List<OdometryPod>` | The pods, in the order they were given.                                                                             |
| `measuresHeading()`                                      | `boolean`           | True for `threePods`, which measure the heading; false for `twoPods`, which take it from the gyro.                  |
| `toTwist(Distance[] podDeltas, Rotation2d headingDelta)` | `Twist2d`           | How the robot moved, in its own frame, from how far each pod rolled. `headingDelta` is the gyro's turn, ignored when the pods measure the heading. Pods off the robot's center roll when it turns; this takes that out. |
| `toPodDeltas(Twist2d twist)`                             | `Distance[]`        | How far each pod rolls when the robot moves by `twist`. The drive's simulation uses it.                             |
