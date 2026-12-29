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
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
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
 * zero offset after {@link SparkWrapper#setEncoderPosition}.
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

  @Test
  void softLimitsAreInFeedbackSensorRotations() throws InterruptedException {
    final SparkMax sparkMax = DeviceCreator.createSparkMax();
    final SmartMotorController smc =
        new SparkWrapper(
            sparkMax,
            DCMotor.getNEO(1),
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
            DCMotor.getNEO(1),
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

  @Test
  void setEncoderPositionSendsTheAbsoluteEncoderZeroOffset() throws InterruptedException {
    final SparkMax sparkMax = DeviceCreator.createSparkMax();
    final SmartMotorController smc =
        new SparkWrapper(
            sparkMax,
            DCMotor.getNEO(1),
            baseConfig("zero offset", new MechanismGearing(GearBox.fromReductionStages(1)))
                .withExternalEncoder(sparkMax.getAbsoluteEncoder()));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    try {
      final var absoluteEncoder = sparkMax.configAccessor.absoluteEncoder;
      assertDevice(0, absoluteEncoder::getZeroOffset, "initial zero offset");

      final double target = -0.3;
      final double expected = smc.getMechanismPosition().in(Rotations) - target;
      smc.setEncoderPosition(Rotations.of(target));
      assertDevice(
          expected, absoluteEncoder::getZeroOffset, "zero offset after setEncoderPosition");
    } finally {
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
                DCMotor.getNEO(1),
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
            DCMotor.getNEO(1),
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
                DCMotor.getNEO(1),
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
            DCMotor.getNEO(1),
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
