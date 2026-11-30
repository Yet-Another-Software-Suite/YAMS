// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.mecanum;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Rotations;

import java.util.Objects;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

/**
 * An odometry pod, also called a dead wheel: an unpowered omni wheel held against the floor with an
 * encoder on it, usually a relative quadrature encoder wired to two of the SystemCore's DIO ports
 * and read with WPILib's {@link org.wpilib.hardware.rotation.Encoder}. It reads how far the robot
 * moved along one direction at one spot on the robot. Since nothing drives it, it does not slip the
 * way a mecanum wheel does, so {@link OdometryPods} built from it track where the robot really went.
 *
 * <p>A {@link #parallel(Supplier, Distance, Translation2d) parallel} pod reads forward (X) travel,
 * and a {@link #perpendicular(Supplier, Distance, Translation2d) perpendicular} pod reads leftward
 * (Y) travel.
 *
 * <pre>{@code
 * // A pod's encoder on DIO ports 0 and 1, counting every edge (4X decoding).
 * Encoder xEncoder = new Encoder(0, 1);
 * OdometryPod xPod = OdometryPod.parallel(
 *     () -> Rotations.of(xEncoder.getRaw() / 2000.0), // the encoder's counts per revolution
 *     Millimeters.of(32),                             // the pod's wheel diameter
 *     new Translation2d(Inches.of(0), Inches.of(3))); // where it touches the floor
 * }</pre>
 */
public final class OdometryPod {
  /** How far the pod's wheel has turned. */
  private final Supplier<Angle> rotation;

  /** The pod wheel's circumference. */
  private final Distance circumference;

  /** Where the pod touches the floor, from the robot's center (x forward, y left). */
  private final Translation2d location;

  /** The direction the pod reads positive travel in, in the robot's frame. */
  private final Rotation2d direction;

  /**
   * Create an odometry pod.
   *
   * @param rotation      How far the pod's wheel has turned, such as its encoder's raw count over the
   *                      encoder's counts per revolution. Positive when the robot moves along
   *                      {@code direction}.
   * @param wheelDiameter The pod wheel's diameter.
   * @param location      Where the pod touches the floor, from the robot's center (x forward, y
   *                      left).
   * @param direction     The direction the pod reads positive travel in, in the robot's frame: 0
   *                      for forward, 90 degrees for left.
   * @throws IllegalArgumentException if the wheel diameter is not positive.
   */
  public OdometryPod(Supplier<Angle> rotation, Distance wheelDiameter, Translation2d location, Rotation2d direction) {
    this.rotation = Objects.requireNonNull(rotation, "An odometry pod needs its encoder's rotation.");
    Objects.requireNonNull(wheelDiameter, "An odometry pod needs its wheel diameter.");
    if (wheelDiameter.in(Meters) <= 0) {
      throw new IllegalArgumentException("An odometry pod's wheel diameter must be positive, but was " + wheelDiameter + ".");
    }
    this.circumference = wheelDiameter.times(Math.PI);
    this.location = Objects.requireNonNull(location, "An odometry pod needs a location.");
    this.direction = Objects.requireNonNull(direction, "An odometry pod needs a direction.");
  }

  /**
   * Create a parallel pod, which reads forward (X) travel.
   *
   * @param rotation      How far the pod's wheel has turned, positive when the robot moves forward.
   * @param wheelDiameter The pod wheel's diameter.
   * @param location      Where the pod touches the floor, from the robot's center (x forward, y
   *                      left).
   * @return {@link OdometryPod} reading forward.
   */
  public static OdometryPod parallel(Supplier<Angle> rotation, Distance wheelDiameter, Translation2d location) {
    return new OdometryPod(rotation, wheelDiameter, location, Rotation2d.ZERO);
  }

  /**
   * Create a perpendicular pod, which reads leftward (Y) travel.
   *
   * @param rotation      How far the pod's wheel has turned, positive when the robot moves left.
   * @param wheelDiameter The pod wheel's diameter.
   * @param location      Where the pod touches the floor, from the robot's center (x forward, y
   *                      left).
   * @return {@link OdometryPod} reading left.
   */
  public static OdometryPod perpendicular(Supplier<Angle> rotation, Distance wheelDiameter, Translation2d location) {
    return new OdometryPod(rotation, wheelDiameter, location, Rotation2d.CCW_90DEG);
  }

  /**
   * Get the distance the pod's wheel has rolled: its rotation times its circumference.
   *
   * @return Distance the pod's wheel has rolled.
   */
  public Distance getDistance() {
    return circumference.times(rotation.get().in(Rotations));
  }

  /**
   * Get the pod wheel's circumference.
   *
   * @return The pod wheel's circumference.
   */
  public Distance getWheelCircumference() {
    return circumference;
  }

  /**
   * Get where the pod touches the floor.
   *
   * @return Location from the robot's center (x forward, y left).
   */
  public Translation2d getLocation() {
    return location;
  }

  /**
   * Get the direction the pod reads positive travel in.
   *
   * @return Direction in the robot's frame: 0 for forward, 90 degrees for left.
   */
  public Rotation2d getDirection() {
    return direction;
  }
}
