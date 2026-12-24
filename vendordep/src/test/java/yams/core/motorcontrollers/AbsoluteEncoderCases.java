// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Volts;

// import com.ctre.phoenix6.configs.CANcoderConfiguration; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.CANcoder; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.CANdi; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFX; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFXS; // Needs Phoenix 6
// import com.revrobotics.encoder.DetachedEncoder; // Needs REVLib
// import com.revrobotics.spark.A301; // Needs REVLib
// import com.revrobotics.spark.SparkBase; // Needs REVLib
// import com.thrifty.canEncoder.CanEncoder; // Needs ThriftyLib
// import com.thrifty.core.Motor.FeedbackSensorType; // Needs ThriftyLib
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.util.Arrays;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.UnaryOperator;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Time;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
// import yams.core.motorcontrollers.local.A301Wrapper; // Needs REVLib
// import yams.core.motorcontrollers.local.NovaWrapper; // Needs ThriftyLib
// import yams.core.motorcontrollers.local.SparkWrapper; // Needs REVLib
// import yams.core.motorcontrollers.remote.TalonFXSWrapper; // Needs Phoenix 6
// import yams.core.motorcontrollers.remote.TalonFXWrapper; // Needs Phoenix 6
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.PeriodicScheduler;
import yams.helpers.SmartMotorControllerTestSubsystem;

/**
 * Every absolute external encoder on every motor controller, and every closed loop controller, for
 * the tests of options that apply to absolute encoders: {@link AbsoluteEncoderRangeTest},
 * {@link ZeroOffsetTest}, and {@link StartingPositionTest}. Each encoder is mounted on the
 * mechanism 1:1, behind 12:1 gearing, and closes the loop.
 */
final class AbsoluteEncoderCases {
  private AbsoluteEncoderCases() {}

  /** An absolute external encoder on a motor controller. */
  enum QuadratureEncoder {
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** A SPARK MAX's absolute encoder, such as a wired Through Bore QuadratureEncoder's duty cycle output. */
    // SPARK_MAX_ABSOLUTE("SparkMax absolute encoder"),
    // End of what needs REVLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** A SPARK Flex's absolute encoder. */
    // SPARK_FLEX_ABSOLUTE("SparkFlex absolute encoder"),
    // End of what needs REVLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** An absolute encoder a SPARK MAX reads over CAN. */
    // SPARK_MAX_CAN("SparkMax CAN encoder"),
    // End of what needs REVLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** An absolute encoder a SPARK Flex reads over CAN. */
    // SPARK_FLEX_CAN("SparkFlex CAN encoder"),
    // End of what needs REVLib.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // /** A CANcoder on a TalonFX. */
    // TALONFX_CANCODER("TalonFX CANcoder"),
    // End of what needs Phoenix 6.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // /** A CANcoder on a TalonFXS. */
    // TALONFXS_CANCODER("TalonFXS CANcoder"),
    // End of what needs Phoenix 6.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // /** A CANdi on a TalonFX, its encoder wired to PWM1. */
    // TALONFX_CANDI("TalonFX CANdi"),
    // End of what needs Phoenix 6.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // /** A CANdi on a TalonFXS, its encoder wired to PWM1. */
    // TALONFXS_CANDI("TalonFXS CANdi"),
    // End of what needs Phoenix 6.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // /** An absolute encoder wired to a Nova's data port. */
    // NOVA_ABSOLUTE("Nova absolute encoder"),
    // End of what needs ThriftyLib.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // /** A Thrifty CAN QuadratureEncoder a Nova reads over CAN. */
    // NOVA_CAN("Nova CAN encoder"),
    // End of what needs ThriftyLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** An A301's own absolute encoder, on its output shaft. */
    // A301_ABSOLUTE("A301 absolute encoder"),
    // End of what needs REVLib.
    ;

    private final String name;

    QuadratureEncoder(String name) {
      this.name = name;
    }

    /** Whether the motor controller is a Talon, which Phoenix simulates in real time. */
    boolean talon() {
      return name.startsWith("Talon");
    }


    @Override
    public String toString() {
      return name;
    }
  }

  /** A motor controller without an absolute encoder. */
  enum RelativeFeedback {
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** A SPARK MAX on its motor's encoder. */
    // SPARK_MAX("SparkMax motor encoder"),
    // End of what needs REVLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** A SPARK Flex on its motor's encoder. */
    // SPARK_FLEX("SparkFlex motor encoder"),
    // End of what needs REVLib.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // /** A TalonFX on its motor's encoder. */
    // TALONFX("TalonFX motor encoder"),
    // End of what needs Phoenix 6.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // /** A TalonFXS on its motor's encoder. */
    // TALONFXS("TalonFXS motor encoder"),
    // End of what needs Phoenix 6.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** A Through Bore QuadratureEncoder's quadrature output on a SPARK MAX's alternate encoder port. */
    // SPARK_MAX_QUADRATURE("SparkMax quadrature Through Bore"),
    // End of what needs REVLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** A Through Bore QuadratureEncoder's quadrature output on a SPARK Flex's external encoder port. */
    // SPARK_FLEX_QUADRATURE("SparkFlex quadrature Through Bore"),
    // End of what needs REVLib.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // /** A Nova on its motor's encoder. */
    // NOVA("Nova motor encoder"),
    // End of what needs ThriftyLib.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // /** A quadrature encoder on a Nova's data port. */
    // NOVA_QUADRATURE("Nova quadrature encoder"),
    // End of what needs ThriftyLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // /** An A301 on its motor's encoder. */
    // A301("A301 motor encoder"),
    // End of what needs REVLib.
    ;

    private final String name;

    RelativeFeedback(String name) {
      this.name = name;
    }

    /** Whether the motor controller is a Talon, which Phoenix simulates in real time. */
    boolean talon() {
      return name.startsWith("Talon");
    }


    @Override
    public String toString() {
      return name;
    }
  }

  /** The closed loop controllers a mechanism can be configured with. */
  enum Controller {
    /** A plain PID controller, run onboard the motor controller. */
    PID,
    /** A trapezoidal profile, run onboard (SPARK MAXMotion, Talon Motion Magic). */
    TRAPEZOIDAL_PROFILE,
    /** An exponential profile, run onboard on Talons and by YAMS on SPARKs. */
    EXPONENTIAL_PROFILE,
    /** An LQR, always run by YAMS. */
    LQR
  }

  /**
   * A mechanism config with the closed loop controller.
   *
   * @param name       Telemetry name.
   * @param controller Closed loop controller.
   * @return The config.
   */
  static SmartMotorControllerConfig config(String name, Controller controller) {
    SmartMotorControllerConfig config =
        new yams.commands2.config.SmartMotorControllerConfig()
            .withSubsystem(new SmartMotorControllerTestSubsystem())
            .withGearing(ContinuousWrappingTest.kGearing)
            .withStatorCurrentLimit(Amps.of(40))
            .withZeroPower(MotorMode.BRAKE)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withSimulationPeriod(Milliseconds.of(10))
            // Roughly 12 V over the free speed of a NEO or Kraken behind the 12:1 gearing, in volts
            // per
            // mechanism rotation per second, so the motion profiles can be followed.
            .withFeedforward(new SimpleMotorFeedforward(0, 1.5))
            .withTelemetry(name, TelemetryVerbosity.LOW);
    return switch (controller) {
      case PID -> config.withClosedLoopController(8, 0, 0);
      case TRAPEZOIDAL_PROFILE ->
          config
              .withClosedLoopController(8, 0, 0)
              .withTrapezoidalProfile(DegreesPerSecond.of(720), DegreesPerSecondPerSecond.of(1440));
      case EXPONENTIAL_PROFILE ->
          config
              .withClosedLoopController(8, 0, 0)
              .withExponentialProfile(
                  Volts.of(12), DegreesPerSecond.of(720), DegreesPerSecondPerSecond.of(1440));
      case LQR -> config.withClosedLoopController(ContinuousWrappingTest.lqr());
    };
  }

  /**
   * Create the motor controller and its encoder, closing the loop on the encoder.
   *
   * @param encoder        QuadratureEncoder.
   * @param config         Mechanism config.
   * @param encoderOptions Options for the encoder, such as its continuous wrapping or zero offset.
   * @return The motor controller.
   */
  static SmartMotorController create(
      QuadratureEncoder encoder,
      SmartMotorControllerConfig config,
      UnaryOperator<SmartMotorControllerConfig> encoderOptions) {
    return switch (encoder) {
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // case SPARK_MAX_ABSOLUTE, SPARK_FLEX_ABSOLUTE, SPARK_MAX_CAN, SPARK_FLEX_CAN -> {
        // final boolean flex =
            // encoder == QuadratureEncoder.SPARK_FLEX_ABSOLUTE || encoder == QuadratureEncoder.SPARK_FLEX_CAN;
        // final SparkBase spark =
            // flex ? DeviceCreator.createSparkFlex() : DeviceCreator.createSparkMax();
        // final Object absoluteEncoder =
            // encoder == QuadratureEncoder.SPARK_MAX_CAN || encoder == QuadratureEncoder.SPARK_FLEX_CAN
                // ? DeviceCreator.createDetachedEncoder()
                // : spark.getAbsoluteEncoder();
        // yield new SparkWrapper(
            // spark,
            // flex ? DCMotor.getNeoVortex(1) : DCMotor.getNeo(1),
            // encoderOptions.apply(
                // config.withExternalEncoder(absoluteEncoder).withUseExternalFeedbackEncoder(true)));
      // }
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // case TALONFX_CANCODER, TALONFX_CANDI -> {
        // // final TalonFX talon = DeviceCreator.createTalonFX(); // Needs Phoenix 6
        // if (encoder == QuadratureEncoder.TALONFX_CANDI) {
          // // final CANdi candi = DeviceCreator.createCANdiFor(talon); // Needs Phoenix 6
          // config =
              // config
                  // .withVendorConfig(CANdiTest.vendorConfig(false, 1, candi))
                  // .withExternalEncoder(candi);
        // } else {
          // config = config.withExternalEncoder(DeviceCreator.createCANcoderFor(talon));
        // }
        // yield new TalonFXWrapper(
            // talon,
            // DCMotor.getKrakenX60(1),
            // encoderOptions.apply(config.withUseExternalFeedbackEncoder(true)));
      // }
      // case TALONFXS_CANCODER, TALONFXS_CANDI -> {
        // // final TalonFXS talon = DeviceCreator.createTalonFXS(); // Needs Phoenix 6
        // if (encoder == QuadratureEncoder.TALONFXS_CANDI) {
          // // final CANdi candi = DeviceCreator.createCANdiFor(talon); // Needs Phoenix 6
          // config =
              // config
                  // .withVendorConfig(CANdiTest.vendorConfig(true, 1, candi))
                  // .withExternalEncoder(candi);
        // } else {
          // config = config.withExternalEncoder(DeviceCreator.createCANcoderFor(talon));
        // }
        // yield new TalonFXSWrapper(
            // talon,
            // DCMotor.getNeo(1),
            // encoderOptions.apply(config.withUseExternalFeedbackEncoder(true)));
      // }
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // case NOVA_ABSOLUTE, NOVA_CAN -> {
        // // final Nova nova = DeviceCreator.createNova(); // Needs ThriftyLib
        // final Object absoluteEncoder =
            // encoder == QuadratureEncoder.NOVA_CAN ? DeviceCreator.createCanEncoder() : FeedbackSensorType.ABS;
        // yield new NovaWrapper(
            // nova,
            // DCMotor.getNeo(1),
            // DeviceCreator.withNovaProfile(encoderOptions.apply(
                // config.withExternalEncoder(absoluteEncoder).withUseExternalFeedbackEncoder(true)), false));
      // }
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // case A301_ABSOLUTE -> {
        // // final A301 a301 = DeviceCreator.createA301(); // Needs REVLib
        // yield new A301Wrapper(
            // a301,
            // encoderOptions.apply(
                // DeviceCreator.forA301(config)
                    // .withExternalEncoder(a301)
                    // .withUseExternalFeedbackEncoder(true)));
      // }
      // End of what needs REVLib.
      default -> noVendor(encoder);
    };
  }

  /** For a case whose motor controller's vendor is commented out, which none is given for. */
  private static SmartMotorController noVendor(Object testCase) {
    throw new IllegalStateException("No vendordep for " + testCase);
  }

  /**
   * Create a motor controller without an absolute encoder. A quadrature encoder closes the loop.
   *
   * @param feedback Its feedback sensor.
   * @param config   Mechanism config.
   * @return The motor controller.
   */
  static SmartMotorController create(RelativeFeedback feedback, SmartMotorControllerConfig config) {
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // if (feedback.talon()) {
      // return feedback == RelativeFeedback.TALONFX
          // ? new TalonFXWrapper(DeviceCreator.createTalonFX(), DCMotor.getKrakenX60(1), config)
          // : new TalonFXSWrapper(DeviceCreator.createTalonFXS(), DCMotor.getNeo(1), config);
    // }
    // End of what needs Phoenix 6.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // if (feedback == RelativeFeedback.NOVA || feedback == RelativeFeedback.NOVA_QUADRATURE) {
      // // final Nova nova = DeviceCreator.createNova(); // Needs ThriftyLib
      // try {
        // return new NovaWrapper(
            // nova,
            // DCMotor.getNeo(1),
            // DeviceCreator.withNovaProfile(feedback == RelativeFeedback.NOVA_QUADRATURE
                // ? config
                    // .withExternalEncoder(FeedbackSensorType.QUAD)
                    // .withUseExternalFeedbackEncoder(true)
                // : config, false));
      // } catch (RuntimeException e) {
        // // The Nova rejected the config; release it for the tests after this one.
        // CommandScheduler.getInstance().unregisterSubsystem(config.getSubsystem());
        // nova.close();
        // throw e;
      // }
    // }
    // End of what needs ThriftyLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // if (feedback == RelativeFeedback.A301) {
      // // final A301 a301 = DeviceCreator.createA301(); // Needs REVLib
      // try {
        // return new A301Wrapper(a301, DeviceCreator.forA301(config));
      // } catch (RuntimeException e) {
        // // The A301 rejected the config; release it for the tests after this one.
        // CommandScheduler.getInstance().unregisterSubsystem(config.getSubsystem());
        // a301.close();
        // throw e;
      // }
    // }
    // if (feedback.name().startsWith("SPARK")) {
      // final boolean flex =
          // feedback == RelativeFeedback.SPARK_FLEX
              // || feedback == RelativeFeedback.SPARK_FLEX_QUADRATURE;
      // // final SparkBase spark = flex ? DeviceCreator.createSparkFlex() : DeviceCreator.createSparkMax(); // Needs REVLib
      // try {
        // final boolean quadrature =
            // feedback == RelativeFeedback.SPARK_MAX_QUADRATURE
                // || feedback == RelativeFeedback.SPARK_FLEX_QUADRATURE;
        // return new SparkWrapper(
            // spark,
            // flex ? DCMotor.getNeoVortex(1) : DCMotor.getNeo(1),
            // quadrature
                // ? ThroughBoreEncoderTest.withThroughBore(
                        // spark, ThroughBoreEncoderTest.Connection.QUADRATURE, config)
                    // .withUseExternalFeedbackEncoder(true)
                // : config);
      // } catch (RuntimeException e) {
        // // The SPARK rejected the config; put it back to factory defaults for the tests after this
        // // one.
        // CommandScheduler.getInstance().unregisterSubsystem(config.getSubsystem());
        // ThroughBoreEncoderTest.closeDevices(spark, null);
        // throw e;
      // }
    // }
    // End of what needs REVLib.
    return noVendor(feedback);
  }

  /**
   * The encoder's own absolute angle: what it reports, in the range set by the continuous wrapping.
   * A Talon fuses its encoder with the motor's, so its mechanism position does not wrap; the
   * encoder's absolute position still does.
   *
   * @param smc Motor controller.
   * @return Absolute angle of the encoder, which is mounted on the mechanism 1:1.
   */
  static Angle absoluteAngle(SmartMotorController smc) {
    final Object encoder = smc.getConfig().getExternalEncoder().orElseThrow();
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // if (encoder instanceof CANcoder cancoder) {
      // return cancoder.getAbsolutePosition().refresh().getValue();
    // }
    // if (encoder instanceof CANdi candi) {
      // return candi.getPWM1Position().refresh().getValue();
    // }
    // End of what needs Phoenix 6.
    return smc.getExternalEncoderMechanismPosition().orElseThrow();
  }

  /** Let 10ms of real time pass. */
  private static void sleepOneStep() {
    try {
      Thread.sleep(10);
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }

  /**
   * Hold the position setpoint in simulation.
   *
   * @param smc      Motor controller.
   * @param encoder  Its encoder.
   * @param setpoint Mechanism position setpoint.
   * @param duration How long to hold it.
   */
  static void runTo(SmartMotorController smc, QuadratureEncoder encoder, Angle setpoint, Time duration) {
    run(smc, encoder.talon(), Optional.of(setpoint), duration);
  }

  /**
   * Run the simulation, holding a position setpoint if there is one.
   *
   * @param smc      Motor controller.
   * @param talon    Whether it is a Talon, which Phoenix simulates in real time.
   * @param setpoint Mechanism position setpoint, or empty to leave the mechanism where it is.
   * @param duration How long to run.
   */
  static void run(
      SmartMotorController smc, boolean talon, Optional<Angle> setpoint, Time duration) {
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    smc.setupSimulation();
    try (PeriodicScheduler scheduler = new PeriodicScheduler()) {
      setpoint.ifPresent(smc::setPosition);
      scheduler.addPeriodic(smc::simIterate, Milliseconds.of(10));
      if (talon) {
        // Phoenix simulates a Talon on its own thread in real time; keep the simulation in step.
        scheduler.addPeriodic(AbsoluteEncoderCases::sleepOneStep, Milliseconds.of(10));
      }
      scheduler.addPeriodic(
          () -> {
            setpoint.ifPresent(smc::setPosition);
            smc.updateTelemetry();
          },
          Milliseconds.of(20));
      scheduler.runFor(duration);
    }
  }

  /**
   * Wait for a configuration applied asynchronously, as a SPARK's is.
   *
   * @param condition Whether it has been applied.
   * @return Whether it was applied within half a second.
   */
  static boolean eventually(BooleanSupplier condition) throws InterruptedException {
    for (int i = 0; i < 50; i++) {
      if (condition.getAsBoolean()) {
        return true;
      }
      Thread.sleep(10);
    }
    return condition.getAsBoolean();
  }

  /**
   * Close the motor controller, and put it and its encoder, if any, back to factory defaults.
   *
   * @param smc Motor controller.
   */
  static void close(SmartMotorController smc) {
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    SmartMotorControllerCommandRegistry.removeCommands(subsys);
    CommandScheduler.getInstance().unregisterSubsystem(subsys);
    if (subsys.smc != null) {
      subsys.close();
    }
    smc.close();
    DeviceCreator.silence(smc);
    final Object encoder = smc.getConfig().getExternalEncoder().orElse(null);
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // if (encoder instanceof CANcoder cancoder) {
      // cancoder.getConfigurator().apply(new CANcoderConfiguration());
      // cancoder.close();
    // }
    // if (encoder instanceof CANdi candi) {
      // CANdiTest.closeDevices(smc.getMotorController(), candi);
      // return;
    // }
    // if (smc.getMotorController() instanceof TalonFXS talonFXS) {
      // talonFXS.getConfigurator().apply(new com.ctre.phoenix6.configs.TalonFXSConfiguration());
      // talonFXS.close();
    // }
    // if (smc.getMotorController() instanceof TalonFX talonFX) {
      // talonFX.getConfigurator().apply(new com.ctre.phoenix6.configs.TalonFXConfiguration());
      // talonFX.close();
    // }
    // End of what needs Phoenix 6.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // if (encoder instanceof CanEncoder canEncoder) {
      // canEncoder.close();
    // }
    // if (smc.getMotorController() instanceof Nova nova) {
      // // A Nova is put back to factory defaults when YAMS configures it, so only close it.
      // nova.close();
    // }
    // End of what needs ThriftyLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // if (encoder instanceof DetachedEncoder || DeviceCreator.isSpark(smc)) {
      // ThroughBoreEncoderTest.closeDevices(smc.getMotorController(), encoder);
    // } else if (smc.getMotorController() instanceof A301 a301) {
      // a301.close();
    // }
    // End of what needs REVLib.
  }
}
