// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

// import com.ctre.phoenix6.configs.CANcoderConfiguration; // Needs Phoenix 6
// import com.ctre.phoenix6.configs.CANdiConfiguration; // Needs Phoenix 6
// import com.ctre.phoenix6.configs.TalonFXConfiguration; // Needs Phoenix 6
// import com.ctre.phoenix6.configs.TalonFXSConfiguration; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.CANcoder; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.CANdi; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFX; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFXS; // Needs Phoenix 6
// import com.revrobotics.PersistMode; // Needs REVLib
// import com.revrobotics.ResetMode; // Needs REVLib
// import com.revrobotics.encoder.DetachedEncoder; // Needs REVLib
// import com.revrobotics.encoder.config.DetachedEncoderConfig; // Needs REVLib
// import com.revrobotics.spark.A301; // Needs REVLib
// import com.revrobotics.spark.SparkBase; // Needs REVLib
// import com.revrobotics.spark.SparkFlex; // Needs REVLib
// import com.revrobotics.spark.SparkMax; // Needs REVLib
// import com.revrobotics.spark.config.ClosedLoopConfig; // Needs REVLib
// import com.revrobotics.spark.config.SparkFlexConfig; // Needs REVLib
// import com.revrobotics.spark.config.SparkMaxConfig; // Needs REVLib
// import com.thrifty.canEncoder.CanEncoder; // Needs ThriftyLib
// import com.thrifty.core.Motor.FeedbackSensorType; // Needs ThriftyLib
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.MathUtil;
import org.wpilib.preferences.Preferences;
import org.wpilib.units.measure.Angle;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.math.LQRConfig;
import yams.core.math.LQRController;
import yams.core.motorcontrollers.SmartMotorController.ClosedLoopControllerSlot;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
// import yams.core.motorcontrollers.local.A301Wrapper; // Needs REVLib
// import yams.core.motorcontrollers.local.NovaWrapper; // Needs ThriftyLib
// import yams.core.motorcontrollers.local.SparkWrapper; // Needs REVLib
// import yams.core.motorcontrollers.remote.TalonFXSWrapper; // Needs Phoenix 6
// import yams.core.motorcontrollers.remote.TalonFXWrapper; // Needs Phoenix 6
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.PeriodicScheduler;
import yams.helpers.SmartMotorControllerTestSubsystem;

/**
 * Tests continuous wrapping: {@link SmartMotorControllerConfig#getContinuousWrappingSetpoint}, and,
 * in simulation, every motor controller wrapper under every closed loop controller, with and without
 * an attached encoder, crossing the wrapping point the short way. The attached encoders are absolute
 * (a CANcoder, a CANdi, a SPARK's or Nova's absolute encoder, or an absolute encoder a SPARK or
 * Nova reads over CAN) or not (a quadrature encoder on a SPARK or Nova).
 *
 * <p>The mechanisms are geared 12:1, so the motor's own encoder turns twelve times per mechanism
 * rotation. A SPARK's onboard position wrapping range is in rotations of its feedback sensor, so
 * {@link SparkWrapper} scales the mechanism's range to it. Wrapping every motor rotation instead, a
 * SPARK without an attached encoder could only stop within 15° of a multiple of 30° from its target.
 */
public class ContinuousWrappingTest {
  private static final Angle kTolerance = Degrees.of(5);
  static final MechanismGearing kGearing = new MechanismGearing(GearBox.fromReductionStages(3, 4));

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  private static SmartMotorControllerConfig wrappingConfig() {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withClosedLoopController(8, 0, 0)
        .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5));
  }

  @Test
  void setpointIsUnchangedWithoutContinuousWrapping() {
    final SmartMotorControllerConfig config =
        new yams.commands2.config.SmartMotorControllerConfig().withClosedLoopController(8, 0, 0);
    assertEquals(
        0.45,
        config.getContinuousWrappingSetpoint(Rotations.of(0.45), Rotations.of(-0.45)).in(Rotations),
        1e-9);
  }

  @Test
  void setpointIsTheEquivalentNearestTheCurrentPosition() {
    final SmartMotorControllerConfig config = wrappingConfig();
    // Across the wrapping point: from -0.45 to 0.45 is 0.1 rotations the other way, at -0.55.
    assertEquals(
        -0.55,
        config.getContinuousWrappingSetpoint(Rotations.of(0.45), Rotations.of(-0.45)).in(Rotations),
        1e-9);
    assertEquals(
        0.6,
        config.getContinuousWrappingSetpoint(Rotations.of(-0.4), Rotations.of(0.4)).in(Rotations),
        1e-9);
    // Several rotations away from the wrapping range, as a swerve module's encoder can be.
    assertEquals(
        2.1,
        config.getContinuousWrappingSetpoint(Rotations.of(0.1), Rotations.of(2.0)).in(Rotations),
        1e-9);
    // Already the nearest equivalent.
    assertEquals(
        0.25,
        config.getContinuousWrappingSetpoint(Rotations.of(0.25), Rotations.of(0.0)).in(Rotations),
        1e-9);
  }

  /**
   * Wrapping gives an absolute encoder its range without the closed loop controller wrapping, so
   * it never takes the mechanism the other way round, and it can have soft limits.
   */
  @Test
  void wrappingIsNotContinuous() {
    final SmartMotorControllerConfig config =
        new yams.commands2.config.SmartMotorControllerConfig()
            .withClosedLoopController(8, 0, 0)
            .withSoftLimits(Degrees.of(-90), Degrees.of(90))
            .withWrapping(Rotations.of(-0.5), Rotations.of(0.5));
    assertEquals(-0.5, config.getWrappingMin().orElseThrow().in(Rotations), 1e-9);
    assertEquals(0.5, config.getWrappingMax().orElseThrow().in(Rotations), 1e-9);
    assertFalse(config.isWrappingContinuous());
    assertFalse(
        config.getPID(ClosedLoopControllerSlot.SLOT_0).orElseThrow().isContinuousInputEnabled());
    // The setpoint is not moved to the nearest equivalent.
    assertEquals(
        0.45,
        config.getContinuousWrappingSetpoint(Rotations.of(0.45), Rotations.of(-0.45)).in(Rotations),
        1e-9);

    // Continuous wrapping wraps the closed loop controller too; wrapping again stops it.
    final SmartMotorControllerConfig continuous = wrappingConfig();
    assertTrue(continuous.isWrappingContinuous());
    assertTrue(
        continuous.getPID(ClosedLoopControllerSlot.SLOT_0).orElseThrow().isContinuousInputEnabled());
    continuous.withWrapping(Rotations.of(-0.5), Rotations.of(0.5));
    assertFalse(
        continuous.getPID(ClosedLoopControllerSlot.SLOT_0).orElseThrow().isContinuousInputEnabled());

    // Soft limits and continuous wrapping, in either order, are rejected.
    assertThrows(SmartMotorControllerConfigurationException.class,
        () -> wrappingConfig().withSoftLimits(Degrees.of(-90), Degrees.of(90)));
    assertThrows(SmartMotorControllerConfigurationException.class,
        () -> new yams.commands2.config.SmartMotorControllerConfig()
            .withClosedLoopController(8, 0, 0)
            .withSoftLimits(Degrees.of(-90), Degrees.of(90))
            .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5)));
  }

  @Test
  void pidControllerSetAfterContinuousWrappingWraps() {
    final SmartMotorControllerConfig config = wrappingConfig().withClosedLoopController(4, 0, 0);
    assertTrue(
        config.getPID(ClosedLoopControllerSlot.SLOT_0).orElseThrow().isContinuousInputEnabled());
  }

  @Test
  void simulationPidControllerWraps() {
    // Unit tests run in simulation, so getPID returns the simulation controller.
    final SmartMotorControllerConfig before =
        new yams.commands2.config.SmartMotorControllerConfig()
            .withClosedLoopController(8, 0, 0)
            .withSimClosedLoopController(4, 0, 0)
            .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5));
    assertTrue(
        before.getPID(ClosedLoopControllerSlot.SLOT_0).orElseThrow().isContinuousInputEnabled());
    final SmartMotorControllerConfig after = wrappingConfig().withSimClosedLoopController(4, 0, 0);
    assertTrue(
        after.getPID(ClosedLoopControllerSlot.SLOT_0).orElseThrow().isContinuousInputEnabled());
  }

  @Test
  void continuousWrappingWorksWithAnLqrController() {
    assertDoesNotThrow(
        () ->
            new yams.commands2.config.SmartMotorControllerConfig()
                .withClosedLoopController(lqr())
                .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5)));
  }

  /** The closed loop controllers a mechanism can be configured with. */
  private enum Controller {
    /** A plain PID controller, run onboard the motor controller. */
    PID,
    /** A trapezoidal profile, run onboard (SPARK MAXMotion, Talon Motion Magic). */
    TRAPEZOIDAL_PROFILE,
    /** An exponential profile, run onboard on Talons and by YAMS on SPARKs. */
    EXPONENTIAL_PROFILE,
    /** An LQR, always run by YAMS. */
    LQR
  }

  /** A motor controller to test, created from its config when the test runs. */
  private record Case(
      String name,
      Controller controller,
      Function<SmartMotorControllerConfig, SmartMotorController> create) {
    @Override
    public String toString() {
      return name;
    }
  }

  static LQRController lqr() {
    return new LQRController(
        new LQRConfig(DCMotor.getNeo(1), kGearing, KilogramSquareMeters.of(0.02))
            .withArm(
                Radians.of(0.01),
                RadiansPerSecond.of(0.5),
                Radians.of(0.05),
                RadiansPerSecond.of(0.5),
                Radians.of(0.01))
            .withControlEffort(Volts.of(12))
            .withMaxVoltage(Volts.of(12)));
  }

  private static SmartMotorControllerConfig config(String name, Controller controller) {
    SmartMotorControllerConfig config =
        new yams.commands2.config.SmartMotorControllerConfig()
            .withSubsystem(new SmartMotorControllerTestSubsystem())
            .withGearing(kGearing)
            .withStatorCurrentLimit(Amps.of(40))
            .withZeroPower(MotorMode.BRAKE)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withSimulationPeriod(Milliseconds.of(10))
            .withStartingPosition(Degrees.of(0))
            // Roughly 12 V over the free speed of a NEO or Kraken behind the 12:1 gearing, in volts
            // per
            // mechanism rotation per second, so the motion profiles can be followed.
            .withFeedforward(new SimpleMotorFeedforward(0, 1.5))
            .withTelemetry(name, TelemetryVerbosity.LOW);
    config =
        switch (controller) {
          case PID -> config.withClosedLoopController(8, 0, 0);
          case TRAPEZOIDAL_PROFILE ->
              config
                  .withClosedLoopController(8, 0, 0)
                  .withTrapezoidalProfile(
                      DegreesPerSecond.of(720), DegreesPerSecondPerSecond.of(1440));
          case EXPONENTIAL_PROFILE ->
              config
                  .withClosedLoopController(8, 0, 0)
                  .withExponentialProfile(
                      Volts.of(12), DegreesPerSecond.of(720), DegreesPerSecondPerSecond.of(1440));
          case LQR -> config.withClosedLoopController(lqr());
        };
    return config.withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5));
  }

  /** Every wrapper, closed loop controller, and attached encoder combination. */
  private static Stream<Case> createControllers() {
    final List<Case> cases = new ArrayList<>();
    for (Controller controller : Controller.values()) {
      for (boolean attachedEncoder : new boolean[] {false, true}) {
        final String suffix = " " + controller + (attachedEncoder ? " with attached encoder" : "");
        // Needs REVLib: uncomment with its 2027.1 beta vendordep.
        // cases.add(
            // new Case(
                // "SparkMax" + suffix,
                // controller,
                // cfg ->
                    // spark(
                        // DeviceCreator.createSparkMax(), DCMotor.getNeo(1), cfg, attachedEncoder)));
        // End of what needs REVLib.
        // Needs REVLib: uncomment with its 2027.1 beta vendordep.
        // cases.add(
            // new Case(
                // "SparkFlex" + suffix,
                // controller,
                // cfg ->
                    // spark(
                        // DeviceCreator.createSparkFlex(),
                        // DCMotor.getNeoVortex(1),
                        // cfg,
                        // attachedEncoder)));
        // End of what needs REVLib.
        // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
        // cases.add(
            // new Case(
                // "TalonFX" + suffix,
                // controller,
                // cfg -> {
                  // final TalonFX talon = DeviceCreator.createTalonFX();
                  // return new TalonFXWrapper(
                      // talon,
                      // DCMotor.getKrakenX60(1),
                      // attachedEncoder
                          // ? withEncoder(cfg, DeviceCreator.createCANcoderFor(talon))
                          // : cfg);
                // }));
        // End of what needs Phoenix 6.
        // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
        // cases.add(
            // new Case(
                // "TalonFXS" + suffix,
                // controller,
                // cfg -> {
                  // final TalonFXS talon = DeviceCreator.createTalonFXS();
                  // return new TalonFXSWrapper(
                      // talon,
                      // DCMotor.getNeo(1),
                      // attachedEncoder
                          // ? withEncoder(cfg, DeviceCreator.createCANcoderFor(talon))
                          // : cfg);
                // }));
        // End of what needs Phoenix 6.
        // A Nova running the closed loop wraps only over [0, 1) rotations of an absolute encoder on
        // the mechanism; the SystemCore runs any other wrapping, on any sensor, such as its motor's
        // encoder.
        {
          // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
          // cases.add(
              // new Case(
                  // "Nova" + suffix,
                  // controller,
                  // cfg ->
                      // new NovaWrapper(
                          // DeviceCreator.createNova(),
                          // DCMotor.getNeo(1),
                          // DeviceCreator.withNovaProfile(
                              // attachedEncoder ? novaWrapping(withEncoder(cfg, FeedbackSensorType.ABS)) : cfg, false))));
          // End of what needs ThriftyLib.
        }
        // An A301 runs every closed loop on the SystemCore, on its motor's encoder or on its own
        // absolute encoder, on the mechanism.
        // Needs REVLib: uncomment with its 2027.1 beta vendordep.
        // cases.add(
            // new Case(
                // "A301" + suffix,
                // controller,
                // cfg -> {
                  // final A301 a301 = DeviceCreator.createA301();
                  // return new A301Wrapper(
                      // a301, DeviceCreator.forA301(attachedEncoder ? withEncoder(cfg, a301) : cfg));
                // }));
        // End of what needs REVLib.
      }
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // // A Through Bore QuadratureEncoder on either SPARK, on the mechanism: its quadrature output, which is
      // // not
      // // absolute, or an absolute encoder on the CAN bus.
      // for (ThroughBoreEncoderTest.Connection connection :
          // new ThroughBoreEncoderTest.Connection[] {
            // ThroughBoreEncoderTest.Connection.QUADRATURE, ThroughBoreEncoderTest.Connection.CAN
          // }) {
        // final String throughBoreSuffix = " " + controller + " with " + connection + " Through Bore";
        // cases.add(
            // new Case(
                // "SparkMax" + throughBoreSuffix,
                // controller,
                // cfg -> {
                  // final SparkMax spark = DeviceCreator.createSparkMax();
                  // return new SparkWrapper(
                      // spark,
                      // DCMotor.getNeo(1),
                      // ThroughBoreEncoderTest.withThroughBore(spark, connection, cfg)
                          // .withUseExternalFeedbackEncoder(true));
                // }));
        // cases.add(
            // new Case(
                // "SparkFlex" + throughBoreSuffix,
                // controller,
                // cfg -> {
                  // final SparkFlex spark = DeviceCreator.createSparkFlex();
                  // return new SparkWrapper(
                      // spark,
                      // DCMotor.getNeoVortex(1),
                      // ThroughBoreEncoderTest.withThroughBore(spark, connection, cfg)
                          // .withUseExternalFeedbackEncoder(true));
                // }));
      // }
      // End of what needs REVLib.
      // A Nova with a quadrature encoder on its data port, which is not absolute, or a Thrifty CAN
      // QuadratureEncoder.
      if (systemCore(controller)) {
        // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
        // cases.add(
            // new Case(
                // "Nova " + controller + " with quadrature encoder",
                // controller,
                // cfg ->
                    // new NovaWrapper(
                        // DeviceCreator.createNova(),
                        // DCMotor.getNeo(1),
                        // DeviceCreator.withNovaProfile(cfg.withExternalEncoder(FeedbackSensorType.QUAD)
                            // .withUseExternalFeedbackEncoder(true), false))));
        // End of what needs ThriftyLib.
      }
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // cases.add(
          // new Case(
              // "Nova " + controller + " with CAN encoder",
              // controller,
              // cfg ->
                  // new NovaWrapper(
                      // DeviceCreator.createNova(),
                      // DCMotor.getNeo(1),
                      // DeviceCreator.withNovaProfile(novaWrapping(withEncoder(cfg, DeviceCreator.createCanEncoder())), false))));
      // End of what needs ThriftyLib.
      // A CANdi on either Talon, its encoder wired to PWM1.
      final String suffix = " " + controller + " with attached CANdi";
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // cases.add(
          // new Case(
              // "TalonFX" + suffix,
              // controller,
              // cfg -> {
                // final TalonFX talon = DeviceCreator.createTalonFX();
                // final CANdi candi = DeviceCreator.createCANdiFor(talon);
                // return new TalonFXWrapper(
                    // talon,
                    // DCMotor.getKrakenX60(1),
                    // withEncoder(
                        // cfg.withVendorConfig(CANdiTest.vendorConfig(false, 1, candi)), candi));
              // }));
      // End of what needs Phoenix 6.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // cases.add(
          // new Case(
              // "TalonFXS" + suffix,
              // controller,
              // cfg -> {
                // final TalonFXS talon = DeviceCreator.createTalonFXS();
                // final CANdi candi = DeviceCreator.createCANdiFor(talon);
                // return new TalonFXSWrapper(
                    // talon,
                    // DCMotor.getNeo(1),
                    // withEncoder(
                        // cfg.withVendorConfig(CANdiTest.vendorConfig(true, 1, candi)), candi));
              // }));
      // End of what needs Phoenix 6.
    }
    return cases.stream();
  }

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // /** A SPARK, optionally closing the loop on its absolute encoder, mounted on the mechanism. */
  // private static SmartMotorController spark(
      // SparkBase spark, DCMotor motor, SmartMotorControllerConfig cfg, boolean attachedEncoder) {
    // return new SparkWrapper(
        // spark, motor, attachedEncoder ? withEncoder(cfg, spark.getAbsoluteEncoder()) : cfg);
  // }
  // End of what needs REVLib.

  /** Whether the closed loop controller runs on the SystemCore on a Nova: an exponential profile or an LQR. */
  private static boolean systemCore(Controller controller) {
    return controller == Controller.EXPONENTIAL_PROFILE || controller == Controller.LQR;
  }

  /**
   * Wrap over [0, 1) rotations of an absolute encoder reporting [0, 1) rotations, the only range a
   * Nova reads and wraps over itself.
   */
  private static SmartMotorControllerConfig novaWrapping(SmartMotorControllerConfig cfg) {
    return cfg.withContinuousWrapping(Rotations.of(0), Rotations.of(1));
  }

  /** Close the loop on an encoder mounted on the mechanism, 1:1. */
  private static SmartMotorControllerConfig withEncoder(
      SmartMotorControllerConfig cfg, Object encoder) {
    return cfg.withExternalEncoder(encoder)
        .withUseExternalFeedbackEncoder(true);
  }

  private static void closeSmc(SmartMotorController smc) {
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    SmartMotorControllerCommandRegistry.removeCommands(subsys);
    CommandScheduler.getInstance().unregisterSubsystem(subsys);
    subsys.close();
    smc.close();
    DeviceCreator.silence(smc);

    // Simulated devices keep their configuration for the rest of the test run, and YAMS starts from
    // a
    // device's previous configuration, so put every device back to factory defaults for the tests
    // that reuse its ID.
    smc.getConfig()
        .getExternalEncoder()
        .ifPresent(
            encoder -> {
              // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
              // if (encoder instanceof CANcoder cancoder) {
                // cancoder.getConfigurator().apply(new CANcoderConfiguration());
                // cancoder.close();
              // }
              // if (encoder instanceof CANdi candi) {
                // candi.getConfigurator().apply(new CANdiConfiguration());
                // candi.close();
              // }
              // End of what needs Phoenix 6.
              // Needs REVLib: uncomment with its 2027.1 beta vendordep.
              // if (encoder instanceof DetachedEncoder detachedEncoder) {
                // detachedEncoder.configure(
                    // new DetachedEncoderConfig(), ResetMode.kResetSafeParameters);
                // detachedEncoder.close();
              // }
              // End of what needs REVLib.
              // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
              // if (encoder instanceof CanEncoder canEncoder) {
                // canEncoder.close();
              // }
              // End of what needs ThriftyLib.
            });
    Object motorController = smc.getMotorController();
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // if (motorController instanceof SparkMax sparkMax) {
      // try {
        // sparkMax.configure(
            // new SparkMaxConfig(), ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
      // } catch (IllegalStateException e) {
        // // Resetting puts the data port back to its default, and REVLib then reports that a SPARK
        // // MAX
        // // whose alternate encoder is in use is not configured for it. The reset is applied.
      // }
      // sparkMax.close();
    // }
    // if (motorController instanceof SparkFlex sparkFlex) {
      // sparkFlex.configure(
          // new SparkFlexConfig(), ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
      // sparkFlex.close();
    // }
    // if (motorController instanceof A301 a301) {
      // a301.close();
    // }
    // End of what needs REVLib.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // if (motorController instanceof TalonFXS talonFXS) {
      // talonFXS.getConfigurator().apply(new TalonFXSConfiguration());
      // talonFXS.close();
    // }
    // if (motorController instanceof TalonFX talonFX) {
      // talonFX.getConfigurator().apply(new TalonFXConfiguration());
      // talonFX.close();
    // }
    // End of what needs Phoenix 6.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // if (motorController instanceof Nova nova) {
      // // A Nova is put back to factory defaults when YAMS configures it, so only close it.
      // nova.close();
    // }
    // End of what needs ThriftyLib.
  }

  /** Let 10ms of real time pass. */
  private static void sleepOneStep() {
    try {
      Thread.sleep(10);
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }

  /** How a SPARK's absolute encoder is set up in the wrapping range tests. */
  private enum SparkEncoder {
    /** No external encoder: the motor's encoder closes the loop. */
    NONE,
    /** The absolute encoder is set, but the motor's encoder still closes the loop. */
    DEFINED_NOT_USED,
    /** The absolute encoder, on the mechanism, closes the loop. */
    USED_FOR_FEEDBACK
  }

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // /**
   // * The SPARK's onboard wrapping range is the mechanism's range in rotations of its feedback sensor:
   // * the motor's encoder turns 12 times per mechanism rotation, an absolute encoder on the mechanism
   // * once.
   // */
  // @ParameterizedTest(name = "{0}")
  // @EnumSource(SparkEncoder.class)
  // void sparkWrapsOverTheMechanismRangeInFeedbackSensorRotations(SparkEncoder encoder)
      // throws InterruptedException {
    // // final SparkMax sparkMax = DeviceCreator.createSparkMax(); // Needs REVLib
    // SmartMotorControllerConfig cfg =
        // config("ContinuousWrappingTest SPARK range " + encoder, Controller.PID);
    // if (encoder != SparkEncoder.NONE) {
      // cfg =
          // withEncoder(cfg, sparkMax.getAbsoluteEncoder())
              // .withUseExternalFeedbackEncoder(encoder == SparkEncoder.USED_FOR_FEEDBACK);
    // }
    // final SmartMotorController smc = new SparkWrapper(sparkMax, DCMotor.getNeo(1), cfg);
    // ((SmartMotorControllerTestSubsystem)
            // ((yams.commands2.config.SmartMotorControllerConfig) cfg).getSubsystem())
        // .setSMC(smc);
    // try {
      // final double sensorRotationsPerMechanismRotation =
          // encoder == SparkEncoder.USED_FOR_FEEDBACK ? 1 : kGearing.getMechanismToRotorRatio();
      // final var closedLoop = sparkMax.configAccessor.closedLoop;
      // assertTrue(
          // AbsoluteEncoderCases.eventually(closedLoop::getPositionWrappingEnabled),
          // "expected position wrapping enabled on the SPARK");
      // assertSpark(
          // -0.5 * sensorRotationsPerMechanismRotation,
          // closedLoop::getPositionWrappingMinInput,
          // "wrapping min input");
      // assertSpark(
          // 0.5 * sensorRotationsPerMechanismRotation,
          // closedLoop::getPositionWrappingMaxInput,
          // "wrapping max input");
    // } finally {
      // closeSmc(smc);
    // }
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // /** Without continuous wrapping, the SPARK's wrapping is turned off, whatever its encoder. */
  // @ParameterizedTest(name = "{0}")
  // @EnumSource(SparkEncoder.class)
  // void sparkDoesNotWrapWithoutContinuousWrapping(SparkEncoder encoder)
      // throws InterruptedException {
    // // final SparkMax sparkMax = DeviceCreator.createSparkMax(); // Needs REVLib
    // // Turn wrapping on first, so the test sees YAMS turn it off.
    // sparkMax.configure(
        // new SparkMaxConfig().apply(new ClosedLoopConfig().positionWrappingEnabled(true)),
        // ResetMode.kNoResetSafeParameters,
        // PersistMode.kNoPersistParameters);
    // SmartMotorControllerConfig cfg =
        // new yams.commands2.config.SmartMotorControllerConfig()
            // .withSubsystem(new SmartMotorControllerTestSubsystem())
            // .withGearing(kGearing)
            // .withControlMode(ControlMode.CLOSED_LOOP)
            // .withClosedLoopController(8, 0, 0)
            // .withTelemetry(
                // "ContinuousWrappingTest SPARK no wrapping " + encoder, TelemetryVerbosity.LOW);
    // if (encoder != SparkEncoder.NONE) {
      // cfg =
          // withEncoder(cfg, sparkMax.getAbsoluteEncoder())
              // .withUseExternalFeedbackEncoder(encoder == SparkEncoder.USED_FOR_FEEDBACK);
    // }
    // final SmartMotorController smc = new SparkWrapper(sparkMax, DCMotor.getNeo(1), cfg);
    // ((SmartMotorControllerTestSubsystem)
            // ((yams.commands2.config.SmartMotorControllerConfig) cfg).getSubsystem())
        // .setSMC(smc);
    // try {
      // assertTrue(
          // AbsoluteEncoderCases.eventually(
              // () -> !sparkMax.configAccessor.closedLoop.getPositionWrappingEnabled()),
          // "expected position wrapping disabled on the SPARK");
    // } finally {
      // closeSmc(smc);
    // }
  // }
  // End of what needs REVLib.

  private static void assertSpark(double expected, DoubleSupplier actual, String what)
      throws InterruptedException {
    assertTrue(
        AbsoluteEncoderCases.eventually(() -> Math.abs(actual.getAsDouble() - expected) <= 1e-4),
        what + ": expected " + expected + " on the SPARK but was " + actual.getAsDouble());
  }

  /** Difference between two angles, wrapped into [-180°, 180°). */
  private static double wrappedErrorDegrees(Angle actual, Angle expected) {
    return MathUtil.inputModulus(actual.in(Degrees) - expected.in(Degrees), -180, 180);
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("createControllers")
  void crossesTheWrappingPointTheShortWay(Case testCase) {
    final String name = testCase.name();
    final SmartMotorController smc =
        testCase.create().apply(config("ContinuousWrappingTest " + name, testCase.controller()));
    try {
      SmartMotorControllerTestSubsystem subsys =
          (SmartMotorControllerTestSubsystem)
              ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
      subsys.setSMC(smc);
      smc.setupSimulation();

      try (PeriodicScheduler scheduler = new PeriodicScheduler()) {
        // Not a multiple of 30°, so a SPARK wrapping every motor rotation cannot reach it.
        final Angle[] setpoint = {Degrees.of(170)};
        smc.setPosition(setpoint[0]);
        scheduler.addPeriodic(smc::simIterate, Milliseconds.of(10));
        if (DeviceCreator.isTalon(smc)) {
          // Phoenix simulates a Talon on its own thread in real time: its onboard motion profiles
          // advance with the wall clock, and its status signals refresh on it. Keep the simulation
          // in
          // step with it.
          scheduler.addPeriodic(ContinuousWrappingTest::sleepOneStep, Milliseconds.of(10));
        }
        scheduler.addPeriodic(
            () -> {
              smc.setPosition(setpoint[0]);
              smc.updateTelemetry();
            },
            Milliseconds.of(20));

        scheduler.runFor(Seconds.of(2.0));
        final Angle afterFirstMove = smc.getMechanismPosition();
        assertTrue(
            Math.abs(wrappedErrorDegrees(afterFirstMove, setpoint[0])) < kTolerance.in(Degrees),
            name + ": expected to reach 170° but was at " + afterFirstMove.in(Degrees) + "°");

        // -170° is 20° further on through the wrapping point, or 340° back the long way, which
        // passes 0°. Watch how close to 0° the mechanism gets on the way.
        setpoint[0] = Degrees.of(-170);
        smc.setPosition(setpoint[0]);
        final double[] closestToZeroDegrees = {180};
        scheduler.addPeriodic(
            () ->
                closestToZeroDegrees[0] =
                    Math.min(
                        closestToZeroDegrees[0],
                        Math.abs(wrappedErrorDegrees(smc.getMechanismPosition(), Degrees.of(0)))),
            Milliseconds.of(10));
        scheduler.runFor(Seconds.of(2.0));
        final Angle afterSecondMove = smc.getMechanismPosition();
        assertTrue(
            Math.abs(wrappedErrorDegrees(afterSecondMove, setpoint[0])) < kTolerance.in(Degrees),
            name + ": expected to reach -170° but was at " + afterSecondMove.in(Degrees) + "°");
        assertTrue(
            closestToZeroDegrees[0] > 90,
            name
                + ": expected to turn through the wrapping point, but came within "
                + closestToZeroDegrees[0]
                + "° of 0°, the long way round");
      }
    } finally {
      closeSmc(smc);
    }
  }
}
