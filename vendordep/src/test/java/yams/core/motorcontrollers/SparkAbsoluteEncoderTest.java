// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Rotations;

import com.revrobotics.spark.SparkMax;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.SmartMotorControllerTestSubsystem;

public class SparkAbsoluteEncoderTest {
  private static SmartMotorControllerConfig baseConfig() {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withSubsystem(new SmartMotorControllerTestSubsystem())
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(1)));
  }

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  /** Check the SPARK's absolute encoder range offset, which is configured asynchronously. */
  private static void assertRangeOffset(SparkMax sparkMax, double expected) {
    try {
      assertTrue(
          AbsoluteEncoderCases.eventually(
              () ->
                  Math.abs(sparkMax.configAccessor.absoluteEncoder.getRangeOffset() - expected)
                      < 1e-6),
          "range offset expected "
              + expected
              + " but was "
              + sparkMax.configAccessor.absoluteEncoder.getRangeOffset());
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }

  @Test
  void testRangeOffset0WithWrappingCenteredOnZero() {
    SparkMax sparkMax = DeviceCreator.createSparkMax();
    SmartMotorControllerConfig config =
        baseConfig()
            .withExternalEncoder(sparkMax.getAbsoluteEncoder())
            .withClosedLoopController(4, 0, 0)
            .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5));
    assertDoesNotThrow(() -> new SparkWrapper(sparkMax, DCMotor.getNEO(1), config));
    // REVLib's range offset is the middle of the range the encoder reports: [-0.5, 0.5) rotations.
    assertRangeOffset(sparkMax, 0);
    sparkMax.close();
  }

  @Test
  void testRangeOffset0_5WithWrappingFromZero() {
    SparkMax sparkMax = DeviceCreator.createSparkMax();
    SmartMotorControllerConfig config =
        baseConfig()
            .withExternalEncoder(sparkMax.getAbsoluteEncoder())
            .withClosedLoopController(4, 0, 0)
            .withContinuousWrapping(Rotations.of(0), Rotations.of(1));
    assertDoesNotThrow(() -> new SparkWrapper(sparkMax, DCMotor.getNEO(1), config));
    // REVLib's range offset is the middle of the range the encoder reports: [0, 1) rotations.
    assertRangeOffset(sparkMax, 0.5);
    sparkMax.close();
  }

  /**
   * Wrapping gives the encoder its range and the SPARK's closed loop its input range, but the
   * SPARK's closed loop does not wrap.
   */
  @Test
  void testWrappingSetsTheRangeOffsetWithoutPositionWrapping() throws InterruptedException {
    SparkMax sparkMax = DeviceCreator.createSparkMax();
    SmartMotorControllerConfig config =
        baseConfig()
            .withExternalEncoder(sparkMax.getAbsoluteEncoder())
            .withClosedLoopController(4, 0, 0)
            .withWrapping(Rotations.of(-0.5), Rotations.of(0.5));
    assertDoesNotThrow(() -> new SparkWrapper(sparkMax, DCMotor.getNEO(1), config));
    assertRangeOffset(sparkMax, 0);
    assertTrue(
        AbsoluteEncoderCases.eventually(
            () -> !sparkMax.configAccessor.closedLoop.getPositionWrappingEnabled()),
        "position wrapping is off");
    assertTrue(
        AbsoluteEncoderCases.eventually(
            () -> Math.abs(sparkMax.configAccessor.closedLoop.getPositionWrappingMinInput() + 0.5) < 1e-6
                && Math.abs(sparkMax.configAccessor.closedLoop.getPositionWrappingMaxInput() - 0.5) < 1e-6),
        "position wrapping input range is the wrapping range");
    sparkMax.close();
  }

  /** The rotor position is the motor's own encoder, even with the closed loop on the absolute one. */
  @Test
  void testRotorPositionIsTheMotorsEncoderWithExternalFeedback() throws InterruptedException {
    SparkMax sparkMax = DeviceCreator.createSparkMax();
    SmartMotorControllerConfig config =
        baseConfig()
            .withExternalEncoder(sparkMax.getAbsoluteEncoder())
            .withUseExternalFeedbackEncoder(true)
            .withClosedLoopController(4, 0, 0);
    SparkWrapper wrapper = new SparkWrapper(sparkMax, DCMotor.getNEO(1), config);
    double mechanism = wrapper.getMechanismPosition().in(Rotations);
    sparkMax.getEncoder().setPosition(mechanism + 5);
    assertTrue(
        AbsoluteEncoderCases.eventually(
            () -> Math.abs(wrapper.getRotorPosition().in(Rotations) - (mechanism + 5)) < 1e-6),
        "rotor position follows the motor's encoder");
    assertEquals(
        mechanism,
        wrapper.getMechanismPosition().in(Rotations),
        1e-6,
        "mechanism position is the absolute encoder");
    sparkMax.close();
  }

  /** A SPARK takes a zero offset of 0 to 1 rotation, so 450 degrees is sent as 90. */
  @Test
  void testZeroOffsetPastARotationIsWrapped() throws InterruptedException {
    SparkMax sparkMax = DeviceCreator.createSparkMax();
    SmartMotorControllerConfig config =
        baseConfig()
            .withExternalEncoder(sparkMax.getAbsoluteEncoder())
            .withExternalEncoderZeroOffset(Rotations.of(1.25))
            .withClosedLoopController(4, 0, 0);
    SparkWrapper wrapper = new SparkWrapper(sparkMax, DCMotor.getNEO(1), config);
    assertTrue(
        AbsoluteEncoderCases.eventually(
            () -> Math.abs(sparkMax.configAccessor.absoluteEncoder.getZeroOffset() - 0.25) < 1e-6),
        "zero offset sent to " + wrapper.getName());
    sparkMax.close();
  }

  @Test
  void testExceptionWhenWrappingARangeTheEncoderCannotRead() {
    // The range offset moves the encoder's range from [-1, 0) to [0, 1) rotations.
    SparkMax sparkMax = DeviceCreator.createSparkMax();
    SmartMotorControllerConfig config =
        baseConfig()
            .withExternalEncoder(sparkMax.getAbsoluteEncoder())
            .withClosedLoopController(4, 0, 0)
            .withContinuousWrapping(Rotations.of(0.5), Rotations.of(1.5));
    assertThrows(
        SmartMotorControllerConfigurationException.class,
        () -> new SparkWrapper(sparkMax, DCMotor.getNEO(1), config));
    sparkMax.close();
  }
}
