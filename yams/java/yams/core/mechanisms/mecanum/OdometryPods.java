// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.mecanum;

import static org.wpilib.units.Units.Meters;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.units.measure.Distance;

/**
 * The odometry pods a {@link MecanumDrive} tracks its pose with, in place of its mecanum wheels.
 * Mecanum wheels slip, especially when strafing, so odometry from them drifts. Odometry pods are
 * unpowered, so they do not slip, and they read where the robot really went.
 *
 * <p>Most FTC robots use {@link #twoPods(OdometryPod, OdometryPod) two pods}, one reading forward (X)
 * and one reading left (Y), with the heading from the gyro. {@link #threePods(OdometryPod,
 * OdometryPod, OdometryPod) Three pods}, two reading forward on either side of the robot and one
 * reading left, measure the heading themselves, from the difference between the two forward pods.
 */
public final class OdometryPods {
  /** The pods. */
  private final List<OdometryPod> pods;

  /** Whether the pods measure the heading themselves, rather than taking it from the gyro. */
  private final boolean podHeading;

  /**
   * Each pod's row of the matrix from the robot's motion (forward, left, counterclockwise turn) to
   * the distance the pod reads.
   */
  private final double[][] rows;

  private OdometryPods(boolean podHeading, OdometryPod... pods) {
    for (OdometryPod pod : pods) {
      Objects.requireNonNull(pod, "Every odometry pod must be given.");
    }
    this.pods = List.of(pods);
    this.podHeading = podHeading;
    rows = new double[pods.length][];
    for (int i = 0; i < pods.length; i++) {
      // A point at (x, y) on a robot moving (dx, dy) and turning dTheta moves
      // (dx - y dTheta, dy + x dTheta). The pod reads that motion along its direction (c, s).
      double c = pods[i].getDirection().getCos();
      double s = pods[i].getDirection().getSin();
      double x = pods[i].getLocation().getX();
      double y = pods[i].getLocation().getY();
      rows[i] = new double[] {c, s, x * s - y * c};
    }
    if (Math.abs(determinant(normalMatrix())) < 1e-9) {
      throw new IllegalArgumentException(podHeading
          ? "These odometry pods cannot measure the heading as well as forward and left travel. Use two pods reading forward on either side of the robot's center, and one reading left."
          : "These odometry pods cannot tell forward travel from left travel. Use one pod reading forward and one reading left.");
    }
  }

  /**
   * Two odometry pods, one reading forward (X) and one reading left (Y), with the robot's heading
   * from the gyro. This is the usual FTC layout.
   *
   * @param parallel      Pod reading forward, usually {@link OdometryPod#parallel}.
   * @param perpendicular Pod reading left, usually {@link OdometryPod#perpendicular}.
   * @return {@link OdometryPods} that take the heading from the gyro.
   * @throws IllegalArgumentException if the pods read the same direction, so they cannot tell forward
   *                                  travel from left travel.
   */
  public static OdometryPods twoPods(OdometryPod parallel, OdometryPod perpendicular) {
    return new OdometryPods(false, parallel, perpendicular);
  }

  /**
   * Three odometry pods: two reading forward on either side of the robot's center, and one reading
   * left. They measure the heading themselves, so the gyro is not used for odometry.
   *
   * @param leftParallel  Pod reading forward, left of the robot's center.
   * @param rightParallel Pod reading forward, right of the robot's center.
   * @param perpendicular Pod reading left.
   * @return {@link OdometryPods} that measure the heading.
   * @throws IllegalArgumentException if the pods cannot measure the heading as well as forward and
   *                                  left travel, such as when both forward pods are on the same
   *                                  line.
   */
  public static OdometryPods threePods(OdometryPod leftParallel, OdometryPod rightParallel, OdometryPod perpendicular) {
    return new OdometryPods(true, leftParallel, rightParallel, perpendicular);
  }

  /**
   * Get the pods.
   *
   * @return The pods, in the order they were given.
   */
  public List<OdometryPod> getPods() {
    return pods;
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
   * Work out how the robot moved from how far each pod rolled.
   *
   * @param podDeltas    How far each pod rolled since the last update, in the order of
   *                     {@link #getPods()}.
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
   * @return How far each pod rolls, in the order of {@link #getPods()}.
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
