// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CANdiConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.revrobotics.encoder.DetachedEncoder;
import com.revrobotics.spark.A301;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
// import com.thrifty.canEncoder.CanEncoder; // Needs ThriftyLib
// import com.thrifty.core.Motor.FeedbackSensorType; // Needs ThriftyLib
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.math.util.MathUtil;
import org.wpilib.preferences.Preferences;
import org.wpilib.units.measure.Angle;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.motorcontrollers.AbsoluteEncoderCases.Controller;
import yams.core.motorcontrollers.AbsoluteEncoderCases.QuadratureEncoder;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;

/**
 * Tests that {@link SmartMotorControllerConfig#withContinuousWrapping} sets the range an absolute
 * encoder reads: wrapping over [-0.5, 0.5) rotations makes the encoder report angles in
 * [-0.5, 0.5) rotations, and wrapping over [0, 1) in [0, 1).
 *
 * <p>For every absolute external encoder on every motor controller ({@link AbsoluteEncoderCases}),
 * under every closed loop controller, and for both ranges, the encoder is configured with the
 * wrapping, and the mechanism goes to an angle that only that range holds: -100° for [-0.5, 0.5),
 * 260° for [0, 1). The encoder then reports that angle, inside its range; the mechanism may have
 * gone either way round to it, since the encoder gives the angle within a rotation.
 */
public class AbsoluteEncoderRangeTest {
  private static final Angle kTolerance = Degrees.of(5);

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  /** An encoder, a closed loop controller, and the continuous wrapping's maximum. */
  private record Case(QuadratureEncoder encoder, Controller controller, Angle wrappingMax) {
    String name() {
      return encoder
          + " "
          + controller
          + " wrapping maximum "
          + wrappingMax.in(Rotations)
          + " rotations";
    }

    /** An angle in the wrapping range, outside the other one. */
    Angle setpoint() {
      return wrappingMax.isEquivalent(Rotations.of(0.5))
          ? Degrees.of(-100)
          : Degrees.of(260);
    }

    @Override
    public String toString() {
      return name();
    }
  }

  private static Stream<Case> createCases() {
    final List<Case> cases = new ArrayList<>();
    for (QuadratureEncoder encoder : QuadratureEncoder.values()) {
      for (Controller controller : Controller.values()) {
        for (Angle wrappingMax : new Angle[] {Rotations.of(0.5), Rotations.of(1)}) {
          // A Nova closing its own loop on an absolute encoder reads it over [0, 1) rotations only;
          // it runs an exponential profile and an LQR on the SystemCore, which takes either.
          final boolean novaClosedLoop =
              encoder.name().startsWith("NOVA")
                  && (controller == Controller.PID || controller == Controller.TRAPEZOIDAL_PROFILE);
          if (novaClosedLoop && wrappingMax.isEquivalent(Rotations.of(0.5))) {
            continue;
          }
          cases.add(new Case(encoder, controller, wrappingMax));
        }
      }
    }
    return cases.stream();
  }

  /** Check that the encoder holds the wrapping range, in its own terms. */
  private static void assertConfigured(SmartMotorController smc, Case testCase)
      throws InterruptedException {
    final String name = testCase.name();
    final double point = testCase.wrappingMax().in(Rotations);
    final Object encoder = smc.getConfig().getExternalEncoder().orElseThrow();
    if (encoder instanceof CANcoder cancoder) {
      final CANcoderConfiguration config = new CANcoderConfiguration();
      DeviceCreator.refreshConfig(() -> cancoder.getConfigurator().refresh(config, 1.0));
      assertEquals(
          point,
          config.MagnetSensor.AbsoluteSensorDiscontinuityPoint,
          1e-9,
          name + ": CANcoder AbsoluteSensorDiscontinuityPoint");
      return;
    }
    if (encoder instanceof CANdi candi) {
      final CANdiConfiguration config = new CANdiConfiguration();
      DeviceCreator.refreshConfig(() -> candi.getConfigurator().refresh(config, 1.0));
      assertEquals(
          point,
          config.PWM1.AbsoluteSensorDiscontinuityPoint,
          1e-9,
          name + ": CANdi AbsoluteSensorDiscontinuityPoint");
      return;
    }
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // if (encoder instanceof CanEncoder || encoder == FeedbackSensorType.ABS) {
      // // A Nova's encoders have no range of their own: its wrapper wraps their readings, which the
      // // test checks below.
      // return;
    // }
    // End of what needs ThriftyLib.
    if (encoder instanceof A301) {
      // An A301's encoder has no range of its own either.
      return;
    }
    if (encoder instanceof DetachedEncoder detachedEncoder) {
      assertEquals(
          point == 0.5,
          detachedEncoder.detachedEncoderAccessor.isDutyCycleZeroCentered(),
          name + ": CAN encoder zero-centered");
    } else {
      // REVLib's range offset is the middle of the range the encoder reports.
      final SparkBase spark = (SparkBase) smc.getMotorController();
      final double[] rangeOffset = new double[1];
      assertTrue(
          AbsoluteEncoderCases.eventually(
              () -> {
                rangeOffset[0] =
                    spark instanceof SparkMax sparkMax
                        ? sparkMax.configAccessor.absoluteEncoder.getRangeOffset()
                        : ((SparkFlex) spark).configAccessor.absoluteEncoder.getRangeOffset();
                return Math.abs(rangeOffset[0] - (point - 0.5)) < 1e-6;
              }),
          name
              + ": SPARK absolute encoder range offset expected "
              + (point - 0.5)
              + " but was "
              + rangeOffset[0]);
    }
  }

  /** The cases REVLib can simulate. */
  private static Stream<Case> supportedCases() {
    return createCases().filter(testCase -> !AbsoluteEncoderCases.unsupported(testCase.encoder(), testCase.controller()));
  }

  /** The cases REVLib cannot simulate; see {@link AbsoluteEncoderCases#unsupported}. */
  private static Stream<Case> unsupportedCases() {
    return createCases().filter(testCase -> AbsoluteEncoderCases.unsupported(testCase.encoder(), testCase.controller()));
  }

  /** A SPARK cannot run its own closed loop on a detached encoder in simulation, so YAMS throws. */
  @ParameterizedTest(name = "{0}")
  @MethodSource("unsupportedCases")
  void detachedEncoderFeedbackIsUnsupportedInSimulation(Case testCase) {
    final String name = testCase.toString();
    assertThrows(
        UnsupportedOperationException.class,
        () ->
            AbsoluteEncoderCases.create(
                testCase.encoder(),
                AbsoluteEncoderCases.config("AbsoluteEncoderRangeTest " + name, testCase.controller()),
                config ->
                    config.withContinuousWrapping(
                        testCase.wrappingMax().minus(Rotations.of(1)), testCase.wrappingMax())),
        name + ": REVLib does not simulate detached encoders");
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("supportedCases")
  void encoderReportsAnglesInTheWrappingRange(Case testCase) throws InterruptedException {
    final String name = testCase.name();
    final SmartMotorController smc =
        AbsoluteEncoderCases.create(
            testCase.encoder(),
            AbsoluteEncoderCases.config("AbsoluteEncoderRangeTest " + name, testCase.controller()),
            config -> config.withContinuousWrapping(testCase.wrappingMax().minus(Rotations.of(1)), testCase.wrappingMax()));
    try {
      assertConfigured(smc, testCase);
      AbsoluteEncoderCases.runTo(smc, testCase.encoder(), testCase.setpoint(), Seconds.of(2.5));

      final Angle simulated = smc.getSimSupplier().orElseThrow().getMechanismPosition();
      // An absolute encoder gives the angle within a rotation, so the mechanism may have gone
      // either
      // way round to it.
      assertTrue(
          Math.abs(
                  MathUtil.inputModulus(
                      simulated.minus(testCase.setpoint()).in(Degrees), -180, 180))
              < kTolerance.in(Degrees),
          name
              + ": expected the simulated mechanism at "
              + testCase.setpoint().in(Degrees)
              + "° but it was at "
              + simulated.in(Degrees)
              + "°");
      if (smc.getConfig().getExternalEncoder().orElseThrow() instanceof DetachedEncoder) {
        // In simulation it reads the motor's encoder, which has no range.
        return;
      }
      final Angle absolute = AbsoluteEncoderCases.absoluteAngle(smc);
      final double point = testCase.wrappingMax().in(Rotations);
      assertTrue(
          absolute.in(Rotations) >= point - 1 - 1e-6 && absolute.in(Rotations) <= point + 1e-6,
          name
              + ": expected the encoder to report an angle in ["
              + (point - 1)
              + ", "
              + point
              + ") rotations but it reported "
              + absolute.in(Rotations));
      assertTrue(
          Math.abs(absolute.minus(testCase.setpoint()).in(Degrees)) < kTolerance.in(Degrees),
          name
              + ": expected the encoder to report "
              + testCase.setpoint().in(Degrees)
              + "° but it reported "
              + absolute.in(Degrees)
              + "°");
    } finally {
      AbsoluteEncoderCases.close(smc);
    }
  }
}
