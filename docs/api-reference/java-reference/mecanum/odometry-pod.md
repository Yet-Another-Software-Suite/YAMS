# OdometryPod

**Package:** `yams.core.mechanisms.mecanum`

One odometry pod, also called a dead wheel: an unpowered omni wheel held against the floor with an encoder on it. It reads how far the robot moved along one direction at one spot on the robot. Its encoder is usually a relative quadrature encoder on two of the SystemCore's DIO ports, read with WPILib's `Encoder`. Pods go into [`OdometryPods`](odometry-pods.md).

```java
Encoder xEncoder = new Encoder(0, 1); // A on DIO 0, B on DIO 1
OdometryPod xPod = OdometryPod.parallel(
    () -> Rotations.of(xEncoder.getRaw() / 2000.0), // the encoder's counts per revolution
    Millimeters.of(32),                             // the pod's wheel diameter
    new Translation2d(Inches.of(0), Inches.of(3))); // where it touches the floor
```

## Constructors

| Constructor or factory                                                                                   | Description                                                                 |
| -------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------- |
| `static parallel(Supplier<Angle> rotation, Distance wheelDiameter, Translation2d location)`              | A pod reading forward (X) travel.                                           |
| `static perpendicular(Supplier<Angle> rotation, Distance wheelDiameter, Translation2d location)`         | A pod reading left (Y) travel.                                              |
| `OdometryPod(Supplier<Angle> rotation, Distance wheelDiameter, Translation2d location, Rotation2d direction)` | A pod reading travel along `direction`: 0 for forward, 90 degrees for left. |

`rotation` is how far the pod's wheel has turned, positive when the robot moves the way the pod reads. `location` is where the pod's wheel touches the floor, from the robot's center (X forward, Y left). The constructor throws an `IllegalArgumentException` if `wheelDiameter` is not positive.

## Methods

| Method                     | Returns         | Description                                                   |
| -------------------------- | --------------- | ------------------------------------------------------------- |
| `getDistance()`            | `Distance`      | How far the pod's wheel has rolled: its rotation times its circumference. |
| `getWheelCircumference()`  | `Distance`      | The pod wheel's circumference.                                |
| `getLocation()`            | `Translation2d` | Where the pod touches the floor, from the robot's center.     |
| `getDirection()`           | `Rotation2d`    | The direction the pod reads positive travel in.               |
