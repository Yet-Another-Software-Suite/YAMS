// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.mecanum;

import static org.wpilib.units.Units.Meters;

import java.util.List;
import java.util.Objects;
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.simulation.QuadratureEncoderSim;
import org.wpilib.units.measure.Distance;

/**
 * The odometry pods a {@link MecanumDrive} tracks its pose with, in place of its mecanum wheels.
 * An odometry pod, also called a dead wheel, is an unpowered omni wheel held against the floor with
 * a relative quadrature encoder on it, wired to two of the SystemCore's DIO ports and read with
 * WPILib's {@link QuadratureEncoder}. Mecanum wheels slip, especially when strafing, so odometry from them
 * drifts. Odometry pods are unpowered, so they do not slip, and they read where the robot really
 * went.
 *
 * <p>Each pod is its {@link QuadratureEncoder}, set up to read meters with
 * {@link QuadratureEncoder#setDistancePerPulse(double)} (and its rate window, direction and encoding type as
 * needed), and where it touches the floor from the robot's center (x forward, y left). Most FTC
 * robots use {@link #twoPods(QuadratureEncoder, Translation2d, QuadratureEncoder, Translation2d) two pods}, one reading
 * forward (X) and one reading left (Y), with the heading from the gyro.
 * {@link #threePods(QuadratureEncoder, Translation2d, QuadratureEncoder, Translation2d, QuadratureEncoder, Translation2d) Three
 * pods}, two reading forward on either side of the robot and one reading left, measure the heading
 * themselves.
 *
 * <p>In simulation the drive moves each pod's encoder with an {@link QuadratureEncoderSim}, by how far its spot
 * on the simulated robot moved.
 *
 * <pre>{@code
 * QuadratureEncoder xEncoder = new QuadratureEncoder(0, 1); // A on DIO 0, B on DIO 1
 * QuadratureEncoder yEncoder = new QuadratureEncoder(2, 3);
 * // Meters per pulse: the pod wheel's circumference over the encoder's pulses per revolution.
 * xEncoder.setDistancePerPulse(Math.PI * Millimeters.of(32).in(Meters) / 500);
 * yEncoder.setDistancePerPulse(Math.PI * Millimeters.of(32).in(Meters) / 500);
 * OdometryPods pods = OdometryPods.twoPods(
 *     xEncoder, new Translation2d(Inches.of(0), Inches.of(3)),
 *     yEncoder, new Translation2d(Inches.of(-4), Inches.of(0)));
 * }</pre>
 */
public final class OdometryPods {
  /** Each pod's encoder, reading meters. */
  private final List<QuadratureEncoder> encoders;

  /** Where each pod touches the floor, from the robot's center (x forward, y left). */
  private final List<Translation2d> locations;

  /** Each pod's simulated encoder, created the first time the pods are simulated. */
  private QuadratureEncoderSim[] encoderSims;

  /**
   * Each pod's simulated distance in meters, kept exactly so the encoders' rounding to whole pulses
   * does not build up.
   */
  private double[] simDistances;

  /** Whether the pods measure the heading themselves, rather than taking it from the gyro. */
  private final boolean podHeading;

  /**
   * Each pod's row of the matrix from the robot's motion (forward, left, counterclockwise turn) to
   * the distance the pod reads.
   */
  private final double[][] rows;

  /**
   * Create the pods.
   *
   * @param podHeading  Whether the pods measure the heading.
   * @param encoders    Each pod's encoder.
   * @param locations   Where each pod touches the floor.
   * @param leftReading For each pod, true if it reads left travel, false if it reads forward travel.
   */
  private OdometryPods(boolean podHeading, List<QuadratureEncoder> encoders, List<Translation2d> locations, boolean[] leftReading) {
    this.encoders = encoders;
    this.locations = locations;
    this.podHeading = podHeading;
    rows = new double[encoders.size()][];
    for (int i = 0; i < rows.length; i++) {
      // A point at (x, y) on a robot moving (dx, dy) and turning dTheta moves
      // (dx - y dTheta, dy + x dTheta). A forward pod reads the first, a left pod the second.
      double x = locations.get(i).getX();
      double y = locations.get(i).getY();
      rows[i] = leftReading[i] ? new double[] {0, 1, x} : new double[] {1, 0, -y};
    }
    if (Math.abs(determinant(normalMatrix())) < 1e-9) {
      throw new IllegalArgumentException("These odometry pods cannot measure the heading: put the two forward pods on either side of the robot's center.");
    }
  }

  /**
   * Two odometry pods, one reading forward (X) and one reading left (Y), with the robot's heading
   * from the gyro. This is the usual FTC layout.
   *
   * @param xPod      The forward pod's {@link QuadratureEncoder}, reading meters, positive when the robot moves
   *                  forward.
   * @param xLocation Where the forward pod touches the floor, from the robot's center (x forward, y
   *                  left).
   * @param yPod      The left pod's {@link QuadratureEncoder}, reading meters, positive when the robot moves
   *                  left.
   * @param yLocation Where the left pod touches the floor.
   * @return {@link OdometryPods} that take the heading from the gyro.
   */
  public static OdometryPods twoPods(QuadratureEncoder xPod, Translation2d xLocation, QuadratureEncoder yPod, Translation2d yLocation) {
    return new OdometryPods(false, encoders(xPod, yPod), locations(xLocation, yLocation), new boolean[] {false, true});
  }

  /**
   * Three odometry pods: two reading forward (X) on either side of the robot's center, and one
   * reading left (Y). They measure the heading themselves, from how differently the forward pods
   * roll, so odometry does not use the gyro.
   *
   * @param leftXPod       The {@link QuadratureEncoder} of the forward pod left of center, reading meters,
   *                       positive when the robot moves forward.
   * @param leftXLocation  Where it touches the floor, from the robot's center (x forward, y left).
   * @param rightXPod      The {@link QuadratureEncoder} of the forward pod right of center, reading meters,
   *                       positive when the robot moves forward.
   * @param rightXLocation Where it touches the floor.
   * @param yPod           The left pod's {@link QuadratureEncoder}, reading meters, positive when the robot
   *                       moves left.
   * @param yLocation      Where it touches the floor.
   * @return {@link OdometryPods} that measure the heading.
   * @throws IllegalArgumentException if the forward pods are the same distance from the center
   *                                  sideways, so they cannot see the robot turn.
   */
  public static OdometryPods threePods(QuadratureEncoder leftXPod, Translation2d leftXLocation, QuadratureEncoder rightXPod, Translation2d rightXLocation,
      QuadratureEncoder yPod, Translation2d yLocation) {
    return new OdometryPods(true, encoders(leftXPod, rightXPod, yPod), locations(leftXLocation, rightXLocation, yLocation),
        new boolean[] {false, false, true});
  }

  private static List<QuadratureEncoder> encoders(QuadratureEncoder... encoders) {
    for (QuadratureEncoder encoder : encoders) {
      Objects.requireNonNull(encoder, "Every odometry pod needs its QuadratureEncoder.");
    }
    return List.of(encoders);
  }

  private static List<Translation2d> locations(Translation2d... locations) {
    for (Translation2d location : locations) {
      Objects.requireNonNull(location, "Every odometry pod needs its location.");
    }
    return List.of(locations);
  }

  /**
   * Get how far each pod's wheel has rolled, from its {@link QuadratureEncoder#getDistance()}.
   *
   * @return Each pod's distance, in the order the pods were given.
   */
  public Distance[] getDistances() {
    Distance[] distances = new Distance[encoders.size()];
    for (int i = 0; i < distances.length; i++) {
      distances[i] = Meters.of(encoders.get(i).getDistance());
    }
    return distances;
  }

  /**
   * Get each pod's encoder.
   *
   * @return Each pod's {@link QuadratureEncoder}, in the order the pods were given.
   */
  public List<QuadratureEncoder> getEncoders() {
    return encoders;
  }

  /**
   * Get where each pod touches the floor.
   *
   * @return Each pod's location from the robot's center (x forward, y left), in the order the pods
   *         were given.
   */
  public List<Translation2d> getLocations() {
    return locations;
  }

  /**
   * Whether the pods measure the heading themselves ({@link #threePods}), rather than taking it from
   * the gyro ({@link #twoPods}).
   *
   * @return True if the pods measure the heading.
   */
  public boolean measuresHeading() {
    return podHeading;
  }

  /**
   * Move each pod's simulated encoder by how far its spot on the robot moved. Called by
   * {@link MecanumDrive#simIterate()}.
   *
   * @param twist The robot's motion in its own frame over the step.
   * @param dt    The step's length in seconds, for the encoders' rates.
   */
  void simulate(Twist2d twist, double dt) {
    if (encoderSims == null) {
      encoderSims = new QuadratureEncoderSim[encoders.size()];
      simDistances = new double[encoders.size()];
      for (int i = 0; i < encoderSims.length; i++) {
        encoderSims[i] = new QuadratureEncoderSim(encoders.get(i));
        simDistances[i] = encoderSims[i].getDistance();
      }
    }
    Distance[] deltas = toPodDeltas(twist);
    for (int i = 0; i < encoderSims.length; i++) {
      double delta = deltas[i].in(Meters);
      simDistances[i] += delta;
      encoderSims[i].setDistance(simDistances[i]);
      encoderSims[i].setRate(dt > 0 ? delta / dt : 0);
    }
  }

  /**
   * Work out how the robot moved from how far each pod rolled.
   *
   * @param podDeltas    How far each pod rolled since the last update, in the order the pods
   *                     were given.
   * @param headingDelta How far the gyro turned since the last update, counterclockwise positive.
   *                     Ignored when the pods {@link #measuresHeading() measure the heading}.
   * @return The robot's motion in its own frame since the last update.
   * @throws IllegalArgumentException if there is not one delta per pod.
   */
  public Twist2d toTwist(Distance[] podDeltas, Rotation2d headingDelta) {
    if (podDeltas.length != rows.length) {
      throw new IllegalArgumentException("Expected " + rows.length + " odometry pod deltas, one per pod, but got " + podDeltas.length + ".");
    }
    double[] d = new double[rows.length];
    for (int i = 0; i < rows.length; i++) {
      d[i] = podDeltas[i].in(Meters);
    }
    double[][] normal = normalMatrix();
    if (podHeading) {
      // Least squares for (dx, dy, dTheta); exact with three pods.
      double[] b = new double[3];
      for (int i = 0; i < rows.length; i++) {
        for (int j = 0; j < 3; j++) {
          b[j] += rows[i][j] * d[i];
        }
      }
      double[] solution = solve(normal, b);
      return new Twist2d(solution[0], solution[1], solution[2]);
    }
    // The gyro gives dTheta: take its part out of each pod's reading and solve for (dx, dy).
    double dTheta = headingDelta.getRadians();
    double[] b = new double[2];
    for (int i = 0; i < rows.length; i++) {
      double translation = d[i] - rows[i][2] * dTheta;
      b[0] += rows[i][0] * translation;
      b[1] += rows[i][1] * translation;
    }
    double[] solution = solve(normal, b);
    return new Twist2d(solution[0], solution[1], dTheta);
  }

  /**
   * How far each pod rolls when the robot moves by the given twist. Used to simulate the pods.
   *
   * @param twist The robot's motion in its own frame.
   * @return How far each pod rolls, in the order the pods were given.
   */
  public Distance[] toPodDeltas(Twist2d twist) {
    Distance[] deltas = new Distance[rows.length];
    for (int i = 0; i < rows.length; i++) {
      deltas[i] = Meters.of(rows[i][0] * twist.dx + rows[i][1] * twist.dy + rows[i][2] * twist.dtheta);
    }
    return deltas;
  }

  /**
   * The normal matrix, AᵀA, of the pod rows: 3x3 when the pods measure the heading, or 2x2 over
   * forward and left travel when the gyro gives it.
   */
  private double[][] normalMatrix() {
    int n = podHeading ? 3 : 2;
    double[][] normal = new double[n][n];
    for (double[] row : rows) {
      for (int j = 0; j < n; j++) {
        for (int k = 0; k < n; k++) {
          normal[j][k] += row[j] * row[k];
        }
      }
    }
    return normal;
  }

  /** Determinant of a 2x2 or 3x3 matrix. */
  private static double determinant(double[][] m) {
    if (m.length == 2) {
      return m[0][0] * m[1][1] - m[0][1] * m[1][0];
    }
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  }

  /** Solve {@code m x = b} for a 2x2 or 3x3 {@code m} by Cramer's rule. */
  private static double[] solve(double[][] m, double[] b) {
    double det = determinant(m);
    double[] x = new double[b.length];
    for (int col = 0; col < b.length; col++) {
      double[][] replaced = new double[b.length][];
      for (int r = 0; r < b.length; r++) {
        replaced[r] = m[r].clone();
        replaced[r][col] = b[r];
      }
      x[col] = determinant(replaced) / det;
    }
    return x;
  }
}
