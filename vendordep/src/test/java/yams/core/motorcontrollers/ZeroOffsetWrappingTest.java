// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;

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
import yams.helpers.MockHardwareExtension;

/**
 * Tests {@link SmartMotorControllerConfig#withExternalEncoderZeroOffset} together with
 * {@link SmartMotorControllerConfig#withContinuousWrapping}, the range the encoder reads: the zero
 * offset moves the encoder's zero, and the range moves with it.
 *
 * <p>For every absolute external encoder on every motor controller ({@link AbsoluteEncoderCases})
 * and for both wrapping ranges, the encoder is configured with a zero offset of 90° and the
 * mechanism goes to two angles. The encoder reports angles from one rotation below its
 * wrapping maximum up to it, measured from where the mechanism is at zero: [-180°, 180°) for
 * 0.5 rotations and [0°, 360°) for 1 rotation.
 *
 * <p>If the range stayed where it is without a zero offset, the offset would shift
 * that range by 90° instead, to [-270°, 90°) and [-90°, 270°). One angle of each case is outside
 * the shifted range, so it is only reported as itself when the range has moved with
 * the zero: 120° for 0.5 rotations, which would otherwise read -240°, and 300° for 1 rotation, which
 * would otherwise read -60°.
 */
public class ZeroOffsetWrappingTest {
  private static final Angle kTolerance = Degrees.of(5);
  private static final Angle kZeroOffset = Degrees.of(90);

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  /** An encoder, the continuous wrapping's maximum, and an angle to go to. */
  private record Case(QuadratureEncoder encoder, Angle wrappingMax, Angle setpoint) {
    String name() {
      return encoder
          + " wrapping maximum "
          + wrappingMax.in(Rotations)
          + " rotations at "
          + setpoint.in(Degrees)
          + " degrees";
    }

    @Override
    public String toString() {
      return name();
    }
  }

  private static Stream<Case> createCases() {
    final List<Case> cases = new ArrayList<>();
    for (QuadratureEncoder encoder : QuadratureEncoder.values()) {
      // 120 degrees is only in [-180, 180) when the range moved with the zero offset.
      // A Nova closing its loop on an absolute encoder reads it over [0, 1) rotations only.
      if (!encoder.name().startsWith("NOVA")) {
        cases.add(new Case(encoder, Rotations.of(0.5), Degrees.of(120)));
        cases.add(new Case(encoder, Rotations.of(0.5), Degrees.of(-120)));
      }
      // 300 degrees is only in [0, 360) when the range moved with the zero offset.
      cases.add(new Case(encoder, Rotations.of(1), Degrees.of(300)));
      cases.add(new Case(encoder, Rotations.of(1), Degrees.of(30)));
    }
    return cases.stream();
  }

  /** The cases REVLib can simulate. */
  private static Stream<Case> supportedCases() {
    return createCases().filter(testCase -> !AbsoluteEncoderCases.unsupported(testCase.encoder(), Controller.PID));
  }

  /** The cases REVLib cannot simulate; see {@link AbsoluteEncoderCases#unsupported}. */
  private static Stream<Case> unsupportedCases() {
    return createCases().filter(testCase -> AbsoluteEncoderCases.unsupported(testCase.encoder(), Controller.PID));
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
                AbsoluteEncoderCases.config("ZeroOffsetWrappingTest " + name, Controller.PID),
                config ->
                    config
                        .withExternalEncoderZeroOffset(kZeroOffset)
                        .withContinuousWrapping(
                            testCase.wrappingMax().minus(Rotations.of(1)), testCase.wrappingMax())),
        name + ": REVLib does not simulate detached encoders");
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("supportedCases")
  void wrappingRangeMovesWithTheZeroOffset(Case testCase) {
    final String name = testCase.name();
    final SmartMotorController smc =
        AbsoluteEncoderCases.create(
            testCase.encoder(),
            AbsoluteEncoderCases.config("ZeroOffsetWrappingTest " + name, Controller.PID),
            config ->
                config
                    .withExternalEncoderZeroOffset(kZeroOffset)
                    .withContinuousWrapping(testCase.wrappingMax().minus(Rotations.of(1)), testCase.wrappingMax()));
    try {
      AbsoluteEncoderCases.runTo(smc, testCase.encoder(), testCase.setpoint(), Seconds.of(2.5));

      final Angle simulated = smc.getSimSupplier().orElseThrow().getMechanismPosition();
      // An absolute encoder gives the angle within a rotation, so the mechanism may have gone
      // either way round to it.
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
      // The encoder reports the angle itself, not the same angle a rotation away: its range is
      // measured from the mechanism's zero, where the zero offset put the encoder's zero.
      final Angle absolute = AbsoluteEncoderCases.absoluteAngle(smc);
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
