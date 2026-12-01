// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Distance;

class SkidDetectorTest {
  private static final Translation2d[] SQUARE_06M = new Translation2d[] {
    new Translation2d(0.3, 0.3),
    new Translation2d(0.3, -0.3),
    new Translation2d(-0.3, 0.3),
    new Translation2d(-0.3, -0.3)
  };
  private static final long FUZZ_SEED = 20270278L;
  private static final int FUZZ_TRIALS = 50;

  @Test
  void detectsTwoLeftWheelsSlippingWithTrueGyroRate() {
    // 0.6 m square chassis driving straight at 1.0 m/s; both left wheels slip to 1.6 m/s.
    // Wheel-fit omega would hide this at 1.26, but true gyro omega (0 rad/s) gives 1.60.
    SkidDetector detector = new SkidDetector(SQUARE_06M, 1.35, MetersPerSecond.of(0.20));
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[] {
      new SwerveModuleVelocity(1.6, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.0, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.6, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.0, Rotation2d.ZERO)
    };

    SkidDetector.Result res = detector.detect(states, RadiansPerSecond.of(0.0));
    assertTrue(res.isSkidding());
    assertEquals(1.60, res.ratio(), 1e-6);
    assertTrue(res.isModuleSlipping(0));
    assertFalse(res.isModuleSlipping(1));
    assertTrue(res.isModuleSlipping(2));
    assertFalse(res.isModuleSlipping(3));
    assertEquals(2, res.slippingModuleCount());
  }

  @Test
  void isolatesSingleSlippingWheelWhileKeepingGrippingWheelsActive() {
    SkidDetector detector = new SkidDetector(SQUARE_06M, 1.35, MetersPerSecond.of(0.20));
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[] {
      new SwerveModuleVelocity(2.2, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.2, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.2, Rotation2d.ZERO),
      new SwerveModuleVelocity(1.2, Rotation2d.ZERO)
    };

    SkidDetector.Result res = detector.detect(states, RadiansPerSecond.of(0.0));
    assertTrue(res.isSkidding());
    assertEquals(1, res.slippingModuleCount());
    assertTrue(res.isModuleSlipping(0));
    assertFalse(res.isModuleSlipping(1));
    assertFalse(res.isModuleSlipping(2));
    assertFalse(res.isModuleSlipping(3));
  }

  @Test
  void slowestModuleDeadbandPreventsLowSpeedFalseSkids() {
    SkidDetector detector = new SkidDetector(SQUARE_06M, 1.35, MetersPerSecond.of(0.20));
    // 0.12 vs 0.08 m/s would be a 1.5 ratio, but slowest module is below 0.20 m/s deadband.
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[] {
      new SwerveModuleVelocity(0.12, Rotation2d.ZERO),
      new SwerveModuleVelocity(0.08, Rotation2d.ZERO),
      new SwerveModuleVelocity(0.11, Rotation2d.ZERO),
      new SwerveModuleVelocity(0.09, Rotation2d.ZERO)
    };

    SkidDetector.Result res = detector.detect(states, RadiansPerSecond.of(0.0));
    assertFalse(res.isSkidding());
    assertEquals(1.0, res.ratio(), 1e-6);
    assertEquals(0, res.slippingModuleCount());
  }

  @Test
  void fuzzPureRigidBodyMotionNeverFlagsFalseSkid() {
    SwerveDriveKinematics kinematics = new SwerveDriveKinematics(SQUARE_06M);
    SkidDetector detector = new SkidDetector(SQUARE_06M, 1.35, MetersPerSecond.of(0.20));
    SplittableRandom rng = new SplittableRandom(FUZZ_SEED);

    for (int i = 0; i < FUZZ_TRIALS; i++) {
      double vx = rng.nextDouble(-3.5, 3.5);
      double vy = rng.nextDouble(-3.5, 3.5);
      double omega = rng.nextDouble(-4.0, 4.0);
      SwerveModuleVelocity[] states =
          kinematics.toSwerveModuleVelocities(new ChassisVelocities(vx, vy, omega));
      SkidDetector.Result res = detector.detect(states, RadiansPerSecond.of(omega));
      assertFalse(res.isSkidding(), "Rigid-body motion flagged false skid on trial " + i);
      assertEquals(1.0, res.ratio(), 1e-5);
    }
  }

  @Test
  void slippingWheelGetsTheGrippingWheelsTravelInsteadOfStopping() {
    // Driving straight at 0.02 m per loop; module 0 slips and reports 0.035 m.
    SkidDetector detector = new SkidDetector(SQUARE_06M, 1.35, MetersPerSecond.of(0.20));
    Rotation2d[] angles = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    SkidDetector.Result slipping =
        new SkidDetector.Result(1.75, true, new boolean[] {true, false, false, false}, 1);

    double[] corrected =
        inMeters(
            detector.correctSlippingDeltas(
                meters(0.035, 0.02, 0.02, 0.02), angles, Radians.of(0.0), slipping));

    assertArrayEquals(new double[] {0.02, 0.02, 0.02, 0.02}, corrected, 1e-12);
  }

  @Test
  void correctedDeltasGiveTheRobotsTrueTravelWhileTurning() {
    // The chassis moves (0.03, 0.01) m and turns 0.05 rad in one loop. Module 2 slips by 50%.
    SkidDetector detector = new SkidDetector(SQUARE_06M, 1.35, MetersPerSecond.of(0.20));
    double dx = 0.03;
    double dy = 0.01;
    double dTheta = 0.05;
    Rotation2d[] angles = new Rotation2d[4];
    double[] truth = new double[4];
    for (int i = 0; i < 4; i++) {
      double mx = dx - dTheta * SQUARE_06M[i].getY();
      double my = dy + dTheta * SQUARE_06M[i].getX();
      angles[i] = new Rotation2d(mx, my);
      truth[i] = Math.hypot(mx, my);
    }
    double[] measured = truth.clone();
    measured[2] *= 1.5;
    SkidDetector.Result slipping =
        new SkidDetector.Result(1.5, true, new boolean[] {false, false, true, false}, 1);

    double[] corrected =
        inMeters(
            detector.correctSlippingDeltas(meters(measured), angles, Radians.of(dTheta), slipping));

    assertArrayEquals(truth, corrected, 1e-12);
  }

  @Test
  void deltasAreUnchangedWithoutSlipOrWhenEveryModuleSlips() {
    SkidDetector detector = new SkidDetector(SQUARE_06M, 1.35, MetersPerSecond.of(0.20));
    Rotation2d[] angles = {Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO};
    double[] deltas = {0.03, 0.02, 0.02, 0.01};

    assertArrayEquals(
        deltas,
        inMeters(
            detector.correctSlippingDeltas(
                meters(deltas), angles, Radians.of(0.0), SkidDetector.Result.noSkid(4))));
    SkidDetector.Result all = new SkidDetector.Result(3.0, true, new boolean[] {true, true, true, true}, 4);
    assertArrayEquals(
        deltas,
        inMeters(detector.correctSlippingDeltas(meters(deltas), angles, Radians.of(0.0), all)));
  }

  private static Distance[] meters(double... values) {
    Distance[] out = new Distance[values.length];
    for (int i = 0; i < values.length; i++) {
      out[i] = Meters.of(values[i]);
    }
    return out;
  }

  private static double[] inMeters(Distance[] values) {
    double[] out = new double[values.length];
    for (int i = 0; i < values.length; i++) {
      out[i] = values[i].in(Meters);
    }
    return out;
  }
}
