// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Rotations;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.encoder.SplineEncoder;
import com.revrobotics.encoder.config.DetachedEncoderConfig;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import java.util.Arrays;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import org.wpilib.simulation.AlertSim;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.math.ADRCConfig;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.SmartMotorControllerTestSubsystem;

/**
 * Tests that values the {@link SparkWrapper} computes reach the SPARK's own configuration, in the
 * units the SPARK uses: soft limits in rotations of its feedback sensor, and the absolute encoder's
 * zero offset, configured and after {@link SparkWrapper#setEncoderPosition}, in the [0, 1) rotations
 * REVLib documents. Also that a simulated detached encoder reads that same range.
 */
public class SparkDeviceConfigTest {
  /** 12 motor rotations per mechanism rotation. */
  private static final MechanismGearing kGearing =
      new MechanismGearing(GearBox.fromReductionStages(3, 4));

  private static final double kRatio = 12;
  private static final double kCircumferenceMeters = 0.2;

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  private static SmartMotorControllerConfig baseConfig(String name, MechanismGearing gearing) {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withSubsystem(new SmartMotorControllerTestSubsystem())
        .withGearing(gearing)
        .withStatorCurrentLimit(Amps.of(40))
        .withZeroPower(MotorMode.BRAKE)
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withClosedLoopController(1, 0, 0)
        .withTelemetry(
            "SparkDeviceConfigTest " + name, yams.core.telemetry.enums.TelemetryVerbosity.LOW);
  }

  private static void close(SmartMotorController smc, SparkMax sparkMax) {
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    SmartMotorControllerCommandRegistry.removeCommands(subsys);
    CommandScheduler.getInstance().unregisterSubsystem(subsys);
    subsys.close();
    smc.close();
    DeviceCreator.silence(smc);
    sparkMax.configure(
        new SparkMaxConfig(), ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
    sparkMax.close();
  }

  /** Wait for an asynchronously applied SPARK parameter to reach the expected value. */
  private static void assertDevice(double expected, DoubleSupplier actual, String what)
      throws InterruptedException {
    assertTrue(
        AbsoluteEncoderCases.eventually(
            () ->
                Math.abs(actual.getAsDouble() - expected)
                    <= 1e-4 * Math.max(1, Math.abs(expected))),
        what + ": expected " + expected + " on the SPARK but was " + actual.getAsDouble());
  }

  /** Check that a SPARK parameter stays at the expected value while asynchronous configuration lands. */
  private static void assertDeviceStays(double expected, DoubleSupplier actual, String what)
      throws InterruptedException {
    for (int i = 0; i < 50; i++) {
      assertEquals(expected, actual.getAsDouble(), 1e-4, what);
      Thread.sleep(10);
    }
  }

  @Test
  void softLimitsAreInFeedbackSensorRotations() throws InterruptedException {
    final SparkMax sparkMax = DeviceCreator.createSparkMax();
    final SmartMotorController smc =
        new SparkWrapper(
            sparkMax,
            DCMotor.getNeo(1),
            baseConfig("angular", kGearing).withSoftLimits(Rotations.of(-0.5), Rotations.of(0.75)));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    try {
      final var softLimit = sparkMax.configAccessor.softLimit;
      // applyConfig
      assertDevice(-0.5 * kRatio, softLimit::getReverseSoftLimit, "applied reverse soft limit");
      assertDevice(0.75 * kRatio, softLimit::getForwardSoftLimit, "applied forward soft limit");

      smc.setMechanismLimits(Rotations.of(-0.25), Rotations.of(0.5));
      assertDevice(-0.25 * kRatio, softLimit::getReverseSoftLimit, "setMechanismLimits reverse");
      assertDevice(0.5 * kRatio, softLimit::getForwardSoftLimit, "setMechanismLimits forward");

      smc.setMechanismUpperLimit(Rotations.of(0.6));
      assertDevice(0.6 * kRatio, softLimit::getForwardSoftLimit, "setMechanismUpperLimit");

      smc.setMechanismLowerLimit(Rotations.of(-0.4));
      assertDevice(-0.4 * kRatio, softLimit::getReverseSoftLimit, "setMechanismLowerLimit");
    } finally {
      close(smc, sparkMax);
    }
  }

  @Test
  void linearSoftLimitsAreInFeedbackSensorRotations() throws InterruptedException {
    final SparkMax sparkMax = DeviceCreator.createSparkMax();
    final SmartMotorController smc =
        new SparkWrapper(
            sparkMax,
            DCMotor.getNeo(1),
            baseConfig("linear", kGearing)
                .withMechanismCircumference(Meters.of(kCircumferenceMeters))
                .withSoftLimits(Meters.of(-0.1), Meters.of(0.2)));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    try {
      final var softLimit = sparkMax.configAccessor.softLimit;
      assertDevice(
          -0.1 / kCircumferenceMeters * kRatio,
          softLimit::getReverseSoftLimit,
          "applied reverse soft limit");
      assertDevice(
          0.2 / kCircumferenceMeters * kRatio,
          softLimit::getForwardSoftLimit,
          "applied forward soft limit");

      smc.setMeasurementUpperLimit(Meters.of(0.3));
      assertDevice(
          0.3 / kCircumferenceMeters * kRatio,
          softLimit::getForwardSoftLimit,
          "setMeasurementUpperLimit");

      smc.setMeasurementLowerLimit(Meters.of(-0.05));
      assertDevice(
          -0.05 / kCircumferenceMeters * kRatio,
          softLimit::getReverseSoftLimit,
          "setMeasurementLowerLimit");
    } finally {
      close(smc, sparkMax);
    }
  }

  /**
   * Zero offsets correct a real encoder. The simulated one already reads the mechanism's angle, so
   * neither a configured zero offset nor setting the encoder's position moves the SPARK's zero offset.
   */
  @Test
  void zeroOffsetsAreNotSentInSimulation() throws InterruptedException {
    for (double zeroOffset : new double[] {1, 0, -0.25}) {
      final SparkMax sparkMax = DeviceCreator.createSparkMax();
      final SmartMotorController smc =
          new SparkWrapper(
              sparkMax,
              DCMotor.getNeo(1),
              baseConfig(
                      "configured zero offset " + zeroOffset,
                      new MechanismGearing(GearBox.fromReductionStages(1)))
                  .withExternalEncoder(sparkMax.getAbsoluteEncoder())
                  .withExternalEncoderZeroOffset(Rotations.of(zeroOffset)));
      ((SmartMotorControllerTestSubsystem)
              ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
          .setSMC(smc);
      try {
        smc.setEncoderPosition(Rotations.of(-0.3));
        assertDeviceStays(
            0,
            sparkMax.configAccessor.absoluteEncoder::getZeroOffset,
            "zero offset configured as " + zeroOffset + " rotations");
        assertEquals(
            -0.3,
            smc.getSimSupplier().orElseThrow().getMechanismPosition().in(Rotations),
            1e-6,
            "simulated mechanism after setEncoderPosition");
      } finally {
        close(smc, sparkMax);
      }
    }
  }

  /**
   * A simulated detached encoder reads [0, 1) rotations, as the encoder does: 0 at 0 and after a
   * whole rotation, never 1, which is a mechanism at 0 degrees reading 360. An alert says that the
   * angle is not the encoder's.
   */
  @Test
  void simulatedDetachedEncoderReadsZeroAtZero() {
    final SparkMax sparkMax = DeviceCreator.createSparkMax();
    final SplineEncoder encoder = DeviceCreator.createDetachedEncoder();
    final SmartMotorController smc =
        new SparkWrapper(
            sparkMax,
            DCMotor.getNeo(1),
            baseConfig("detached zero", new MechanismGearing(GearBox.fromReductionStages(1)))
                .withExternalEncoder(encoder)
                // A SPARK cannot close its loop on one in simulation: YAMS issue 365.
                .withUseExternalFeedbackEncoder(false));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    try {
      // Mechanism angle and the angle its encoder must read, in rotations.
      final double[][] cases = {{0, 0}, {1, 0}, {-0.25, 0.75}, {0.25, 0.25}};
      for (double[] angle : cases) {
        smc.setEncoderPosition(Rotations.of(angle[0]));
        smc.simIterate();
        assertEquals(
            angle[1],
            smc.getExternalEncoderMechanismPosition().orElseThrow().in(Rotations),
            1e-6,
            "detached encoder of a mechanism at " + angle[0] + " rotations");
      }
      assertTrue(
          Arrays.stream(AlertSim.getActive())
              .anyMatch(alert -> alert.text.equals(
                  "detached zero detached encoder is not simulated by REVLib. Its position is the simulated mechanism's.")),
          "alert that the detached encoder is not simulated");
    } finally {
      encoder.configure(new DetachedEncoderConfig(), ResetMode.kResetSafeParameters);
      encoder.close();
      close(smc, sparkMax);
    }
  }

  /**
   * A simulated external encoder reads the starting position, a position that is set and the
   * starting position of a config applied later, without {@code simIterate()}.
   */
  @Test
  void simulatedExternalEncoderFollowsSetPositions() throws InterruptedException {
    final SparkMax sparkMax = DeviceCreator.createSparkMax();
    final SmartMotorControllerConfig config =
        baseConfig("external encoder positions", kGearing)
            .withExternalEncoder(sparkMax.getAbsoluteEncoder())
            .withUseExternalFeedbackEncoder(true)
            .withStartingPosition(Rotations.of(0.25));
    final SmartMotorController smc = new SparkWrapper(sparkMax, DCMotor.getNeo(1), config);
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    try {
      assertDevice(0.25, () -> smc.getMechanismPosition().in(Rotations), "starting position");
      smc.setEncoderPosition(Rotations.of(0.1));
      assertDevice(0.1, () -> smc.getMechanismPosition().in(Rotations), "position that was set");
      config.withStartingPosition(Rotations.of(0.4));
      smc.applyConfig(config);
      assertDevice(0.4, () -> smc.getMechanismPosition().in(Rotations), "starting position applied later");
      assertDevice(0.4, () -> smc.getRelativeMechanismPosition().in(Rotations), "motor's encoder");
    } finally {
      close(smc, sparkMax);
    }
  }

  /** Without a PID or a profile there is no closed loop, so a simulated SPARK takes a detached encoder. */
  @Test
  void simulatedDetachedEncoderNeedsNoClosedLoop() {
    final SparkMax sparkMax = DeviceCreator.createSparkMax();
    final SplineEncoder encoder = DeviceCreator.createDetachedEncoder();
    final SmartMotorController smc =
        new SparkWrapper(
            sparkMax,
            DCMotor.getNeo(1),
            new yams.commands2.config.SmartMotorControllerConfig()
                .withSubsystem(new SmartMotorControllerTestSubsystem())
                .withGearing(kGearing)
                .withStatorCurrentLimit(Amps.of(40))
                .withStartingPosition(Rotations.of(0.25))
                .withExternalEncoder(encoder)
                .withUseExternalFeedbackEncoder(true));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    try {
      assertEquals(0.25, smc.getMechanismPosition().in(Rotations), 1e-6);
    } finally {
      encoder.configure(new DetachedEncoderConfig(), ResetMode.kResetSafeParameters);
      encoder.close();
      close(smc, sparkMax);
    }
  }

  /**
   * MAXMotion has no jerk limit, so a SPARK must reject a profile with one, and accept it with an
   * ADRC, which runs on the SystemCore.
   */
  @Test
  void jerkNeedsTheSystemCoreClosedLoop() {
    final SparkMax spark = DeviceCreator.createSparkMax();
    assertThrows(
        SmartMotorControllerConfigurationException.class,
        () ->
            new SparkWrapper(
                spark,
                DCMotor.getNeo(1),
                baseConfig("jerk", kGearing)
                    .withTrapezoidalProfile(
                        RotationsPerSecondPerSecond.of(10), RotationsPerSecondPerSecond.per(Second).of(100))),
        "MAXMotion has no jerk limit");
    spark.configure(
        new SparkMaxConfig(), ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
    spark.close();

    final SparkMax adrcSpark = DeviceCreator.createSparkMax();
    final SmartMotorController smc =
        new SparkWrapper(
            adrcSpark,
            DCMotor.getNeo(1),
            baseConfig("jerk adrc", kGearing)
                .withMomentOfInertia(KilogramSquareMeters.of(0.01))
                .withADRCController(
                    new ADRCConfig().withSystemOrder(ADRCConfig.SystemOrder.FIRST).withSettlingTime(Seconds.of(0.15)))
                .withTrapezoidalProfile(
                    RotationsPerSecondPerSecond.of(10), RotationsPerSecondPerSecond.per(Second).of(100)));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    assertTrue(smc.getConfig().getVelocityTrapezoidalProfileInUse());
    close(smc, adrcSpark);
  }

  /** A maximum velocity and acceleration replaces a velocity profile, in rotations and in meters. */
  @Test
  void maximumVelocityReplacesAVelocityProfile() {
    final SmartMotorControllerConfig cfg = baseConfig("replaced profile", kGearing);
    cfg.withTrapezoidalProfile(RotationsPerSecondPerSecond.of(10), RotationsPerSecondPerSecond.per(Second).of(100));
    assertTrue(cfg.getVelocityTrapezoidalProfileInUse());
    cfg.withTrapezoidalProfile(RotationsPerSecond.of(1), RotationsPerSecondPerSecond.of(2));
    assertFalse(cfg.getVelocityTrapezoidalProfileInUse());

    cfg.withTrapezoidalProfile(MetersPerSecondPerSecond.of(10), MetersPerSecondPerSecond.per(Second).of(100));
    assertTrue(cfg.getVelocityTrapezoidalProfileInUse());
    cfg.withTrapezoidalProfile(MetersPerSecond.of(1), MetersPerSecondPerSecond.of(2));
    assertFalse(cfg.getVelocityTrapezoidalProfileInUse());
  }

  /**
   * In simulation, the secondary current limit stops the smart one from working, so YAMS turns it
   * off, unless the vendor config sets it.
   */
  @Test
  void secondaryCurrentLimitIsOffUnlessTheVendorConfigSetsIt() throws InterruptedException {
    for (double limit : new double[] {0, 60}) {
      final SparkMax sparkMax = DeviceCreator.createSparkMax();
      final SmartMotorControllerConfig config = baseConfig("secondary limit " + limit, kGearing);
      if (limit > 0) {
        final SparkMaxConfig vendorConfig = new SparkMaxConfig();
        vendorConfig.secondaryCurrentLimit(limit);
        config.withVendorConfig(vendorConfig);
      }
      final SmartMotorController smc = new SparkWrapper(sparkMax, DCMotor.getNeo(1), config);
      ((SmartMotorControllerTestSubsystem)
              ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
          .setSMC(smc);
      try {
        assertDevice(limit, sparkMax.configAccessor::getSecondaryCurrentLimit, "secondary current limit");
      } finally {
        close(smc, sparkMax);
      }
    }
  }

  /**
   * The temperature cutoff is checked by the closed loop on the SystemCore, so a SPARK must reject
   * it with a trapezoidal profile, which runs on the SPARK, and accept it with an exponential
   * profile, which runs on the SystemCore.
   */
  @Test
  void temperatureCutoffNeedsTheSystemCoreClosedLoop() {
    final SparkMax trapezoidSpark = DeviceCreator.createSparkMax();
    assertThrows(
        SmartMotorControllerConfigurationException.class,
        () ->
            new SparkWrapper(
                trapezoidSpark,
                DCMotor.getNeo(1),
                baseConfig("cutoff trapezoid", kGearing)
                    .withTrapezoidalProfile(RotationsPerSecond.of(1), RotationsPerSecondPerSecond.of(2))
                    .withTemperatureCutoff(Celsius.of(80))),
        "a trapezoidal profile runs on the SPARK, where the cutoff is never checked");
    trapezoidSpark.configure(
        new SparkMaxConfig(), ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
    trapezoidSpark.close();

    final SparkMax exponentialSpark = DeviceCreator.createSparkMax();
    final SmartMotorController smc =
        new SparkWrapper(
            exponentialSpark,
            DCMotor.getNeo(1),
            baseConfig("cutoff exponential", kGearing)
                .withExponentialProfile(Volts.of(12), RotationsPerSecond.of(10), RotationsPerSecondPerSecond.of(40))
                .withTemperatureCutoff(Celsius.of(80)));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    assertEquals(80, smc.getConfig().getTemperatureCutoff().orElseThrow().in(Celsius), 1e-9);
    close(smc, exponentialSpark);
  }
}
