// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers.local;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Microsecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.encoder.DetachedEncoder;
import com.revrobotics.encoder.config.DetachedEncoderConfig;
import com.revrobotics.sim.REVSim;
import com.revrobotics.sim.SparkAbsoluteEncoderSim;
import com.revrobotics.sim.SparkFlexExternalEncoderSim;
import com.revrobotics.sim.SparkMaxAlternateEncoderSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkFlexExternalEncoder;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkMaxAlternateEncoder;
import com.revrobotics.spark.SparkSim;
import com.revrobotics.spark.config.MAXMotionConfig.MAXMotionPositionMode;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.FeedForwardConfig;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkExtendedConfig;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.Supplier;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.can.CANJNI;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.trajectory.ExponentialProfile;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;
import org.wpilib.math.util.MathUtil;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.Notifier;
import org.wpilib.system.Timer;
import org.wpilib.units.AngularAccelerationUnit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Force;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Velocity;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.util.Pair;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.gearing.MechanismGearing;
import yams.core.math.DerivativeTimeFilter;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.SmartMotorControllerConfig;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.simulation.BatterySim;
import yams.core.motorcontrollers.simulation.DCMotorSimSupplier;
import yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField;
import yams.core.telemetry.SmartMotorControllerTelemetry.DoubleTelemetryField;

/**
 * Spark wrapper for REV Spark Motor controllers.
 *
 * <p><b>Absolute encoder range:</b> with continuous wrapping, an absolute external encoder reads
 * the wrapping range, from one rotation below its maximum up to it, so it must be on the mechanism.
 *
 * <ul>
 * <li>{@link com.revrobotics.spark.SparkAbsoluteEncoder}: the SPARK's range offset, for a wrapping
 * maximum from 0 to 1 rotation, such as [-0.5, 0.5) or [0, 1).
 * <li>{@link com.revrobotics.encoder.DetachedEncoder}: zero centered or not, for [-0.5, 0.5) or [0, 1).
 * </ul>
 *
 * Without continuous wrapping, an absolute encoder reads [0, 1).
 *
 * <h2>Example</h2>
 *
 * <pre>{@code
 * // Configure and create a SPARK MAX (NEO motor) on CAN ID 3
 * SmartMotorControllerConfig config = new SmartMotorControllerConfig()
 *     .withMotorInverted(false)
 *     .withStatorCurrentLimit(Amps.of(40))
 *     .withClosedLoopController(0.2,0,0)
 *     .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5));
 * SmartMotorController motor = new SparkWrapper( new SparkMax(3,
 * MotorType.kBrushless), DCMotor.getNeo(1), config); Arm arm = new Arm(new
 * ArmConfig(motor).withLength(Meters.of(0.6)));
 * }</pre>
 */
public class SparkWrapper extends SmartMotorController {
  /** Spark motor controller */
  private final SparkBase m_spark;
  /** Spark Closed loop controller. */
  private final SparkClosedLoopController m_sparkPidController;
  /** Motor type. */
  private final DCMotor m_motor;
  /** Spark base configuration. */
  private final SparkExtendedConfig m_sparkBaseConfig;
  /** Only the closed loop part of the config, sent on its own when a feedback gain changes. */
  private final SparkBaseConfig m_closedLoopConfig;
  /** Only the feedforward part of the config, sent on its own when a feedforward gain changes. */
  private final SparkBaseConfig m_feedforwardConfig;
  /** Spark relative encoder. */
  private final RelativeEncoder m_sparkRelativeEncoder;
  /** Spark simulation. */
  private Optional<SparkSim> sparkSim = Optional.empty();
  /** Spark absolute encoder. */
  private Optional<AbsoluteEncoder> m_sparkAbsoluteEncoder = Optional.empty();
  /** Spark absolute encoder sim object */
  private Optional<SparkAbsoluteEncoderSim> m_sparkAbsoluteEncoderSim = Optional.empty();
  /** Zero offset of the absolute encoder, in its rotations, from 0 to 1. */
  private double m_absoluteEncoderZeroOffset = 0;
  /** Whether the SPARK inverts the absolute encoder. */
  private boolean m_absoluteEncoderInverted = false;
  /**
   * Quadrature encoder on the SPARK MAX's alternate encoder port or the SPARK Flex's external
   * encoder port, such as a Through Bore Encoder's quadrature output.
   */
  private Optional<RelativeEncoder> m_sparkQuadratureEncoder = Optional.empty();
  /** SPARK MAX alternate encoder sim object. */
  private Optional<SparkMaxAlternateEncoderSim> m_sparkMaxAlternateEncoderSim = Optional.empty();
  /** SPARK Flex external encoder sim object. */
  private Optional<SparkFlexExternalEncoderSim> m_sparkFlexExternalEncoderSim = Optional.empty();
  /** Absolute encoder on the CAN bus, read by the SPARK over CAN. */
  private Optional<DetachedEncoder> m_detachedEncoder = Optional.empty();
  /** Zero offset of the detached encoder, in its rotations. */
  private double m_detachedEncoderZeroOffset = 0;
  /**
   * Simulated angle of the detached encoder's shaft, not wrapped into the range it reports. REVLib
   * does not simulate detached encoders, so the detached encoder follows the mechanism simulation.
   */
  private Angle m_detachedEncoderSimAngle = Rotations.zero();
  /** ID of the CAN frame a detached encoder reports its angle in, without the encoder's own CAN ID. */
  private static final int kDetachedEncoderAngleFrame = 0x705b880;
  /** ID of the CAN frame a detached encoder reports its velocity in, without the encoder's own CAN ID. */
  private static final int kDetachedEncoderVelocityFrame = 0x705b900;
  /** DC Motor Sim. */
  private Optional<DCMotorSim> m_dcMotorSim = Optional.empty();
  /**
   * Rotations the motor's simulated encoder reads beyond the mechanism simulation, such as after it
   * was seeded from an absolute encoder.
   */
  private double m_simulatedEncoderOffset = 0;
  /** The SPARK runs its closed loop every millisecond; its integral and derivative gains are per loop. */
  private static final Time kSparkLoopPeriod = Milliseconds.of(1);
  /**
   * Feedback sensor rotations per mechanism rotation. The SPARK's closed loop runs in rotations of its
   * feedback sensor: the motor's encoder, or the external encoder when it is used for feedback.
   */
  private double m_mechanismToFeedbackSensorRatio = 1;
  /** Whether the SPARK slots hold velocity gains rather than position gains. */
  private boolean m_velocityGainsApplied = false;
  /** Point of the trapezoidal profile last sent while simulating MAXMotion position control. */
  private Optional<TrapezoidProfile.State> m_simMaxMotionState = Optional.empty();
  /** REV Control type to use for position control. */
  private ControlType m_positionControlType = ControlType.kPosition;
  /** REV Control type to use for velocity control. */
  private ControlType m_velocityControlType = ControlType.kVelocity;
  /** REV Closed loop slot. */
  private ClosedLoopSlot m_closedLoopSlot = ClosedLoopSlot.kSlot0;
  /** Acceleration filter. */
  private DerivativeTimeFilter m_accelerationFilter = new DerivativeTimeFilter(Milliseconds.of(20));
  /** How far behind the measured velocity is, from the encoder's filtering, read when the config is applied. */
  private Optional<Time> m_velocityMeasurementDelay = Optional.empty();
  /** How often the SPARK sends the measured velocity over CAN, read when the config is applied. */
  private Time m_velocitySignalPeriod = Milliseconds.of(20);
  /** Alert shown when the SPARK does not take a feedback gain. */
  private Alert m_feedbackNotAppliedAlert;
  /** Alert shown when the SPARK does not take a feedforward gain. */
  private Alert m_feedforwardNotAppliedAlert;
  /** Alert shown in simulation when the moment of inertia is the default, so the simulation is not the mechanism. */
  private Alert m_defaultMomentOfInertiaAlert;

  /**
   * Create a {@link SmartMotorController} from {@link SparkMax} or {@link SparkFlex}
   *
   * @param controller {@link SparkMax} or {@link SparkFlex}
   * @param motor      {@link DCMotor} controller by the {@link SparkFlex} or {@link SparkMax}. Must
   *                   be a
   *                   brushless motor.
   * @param config     {@link SmartMotorControllerConfig} to apply.
   * @throws SmartMotorControllerConfigurationException if the vendor config does not match the
   *                                                    controller type (a SparkMaxConfig is
   *                                                    required for a SparkMax and a
   *                                                    SparkFlexConfig for a SparkFlex).
   * @throws SmartMotorControllerConfigurationException if the motor is a NEO 550 with no stator
   *                                                    current limit.
   * @throws SmartMotorControllerConfigurationException if the motor is a NEO 550 with a stator
   *                                                    current limit above 40A.
   * @throws SmartMotorControllerConfigurationException if
   *                                                    {@link #applyConfig(SmartMotorControllerConfig)}
   *                                                    rejects the config.
   * @throws IllegalArgumentException if the controller is neither a SparkMax nor a SparkFlex.
   * @throws IllegalArgumentException if {@link #applyConfig(SmartMotorControllerConfig)} rejects
   *                                  the config.
   */
  public SparkWrapper(SparkBase controller, DCMotor motor, SmartMotorControllerConfig<?> config) {
    if (controller instanceof SparkMax) {
      if (config.getVendorConfig().isPresent()) {
        var genCfg = config.getVendorConfig().get();
        if (!(genCfg instanceof SparkMaxConfig)) {
          throw new SmartMotorControllerConfigurationException("SparkMaxConfig is the only acceptable vendor config for SparkMax controllers.", "SparkMaxConfig not found.", ".withVendorConfig(new SparkMaxConfig())");
        }
        m_sparkBaseConfig = (SparkMaxConfig) genCfg;
      } else {
        m_sparkBaseConfig = new SparkMaxConfig();
      }
      m_closedLoopConfig = new SparkMaxConfig();
      m_feedforwardConfig = new SparkMaxConfig();
    } else if (controller instanceof SparkFlex) {
      if (config.getVendorConfig().isPresent()) {
        var genCfg = config.getVendorConfig().get();
        if (!(genCfg instanceof SparkFlexConfig)) {
          throw new SmartMotorControllerConfigurationException("SparkFlexConfig is the only acceptable vendor config for SparkFlex controllers.", "SparkFlexConfig not found.", ".withVendorConfig(new SparkFlexConfig())");
        }
        m_sparkBaseConfig = (SparkFlexConfig) genCfg;
      } else {
        m_sparkBaseConfig = new SparkFlexConfig();
      }
      m_closedLoopConfig = new SparkFlexConfig();
      m_feedforwardConfig = new SparkFlexConfig();
    } else {
      throw new IllegalArgumentException("[ERROR] Unsupported controller type: " + controller.getClass().getSimpleName());
    }

    this.m_motor = motor;
    m_spark = controller;
    m_sparkPidController = m_spark.getClosedLoopController();
    this.m_config = config;
    m_systemCoreClosedLoopAlert = Optional.of(new Alert("YAMS", buildAlertId("Spark", m_spark.getDeviceId(), "ClosedLoop"), getName() + " closed loop controller is running on the SystemCore.", Alert.Level.MEDIUM));
    m_feedbackNotAppliedAlert = new Alert("YAMS", buildAlertId("Spark", m_spark.getDeviceId(), "FeedbackNotApplied"), getName() + " feedback gain was not applied.", Level.HIGH);
    m_feedforwardNotAppliedAlert = new Alert("YAMS", buildAlertId("Spark", m_spark.getDeviceId(), "FeedforwardNotApplied"), getName() + " feedforward gain was not applied.", Level.HIGH);
    m_defaultMomentOfInertiaAlert = new Alert("YAMS", buildAlertId("Spark", m_spark.getDeviceId(), "DefaultMomentOfInertia"), getName() + " is simulated with the default moment of inertia. Set it with withMomentOfInertia(...).", Level.MEDIUM);
    m_sparkRelativeEncoder = controller.getEncoder();
    setupSimulation();
    try {
      applyConfig(config);
      // Move the simulation to the starting position again, now the config gives the external encoder.
      setupSimulation();
      checkConfigSafety();
    } catch (RuntimeException e) {
      // Release what applying the config started, such as the closed loop controller's Notifier,
      // which would otherwise keep running for a motor controller that was never made.
      close();
      throw e;
    }
  }

  /**
   * Run the configuration until it succeeds, retrying silently for up to 15 ms.
   *
   * @param config Lambda supplier returning the error state.
   * @return Successful configuration
   */
  private boolean configureSpark(Supplier<REVLibError> config) {
    return configureSpark(config, Milliseconds.of(15));
  }

  /**
   * Run the configuration until it succeeds, retrying silently for a while.
   *
   * @param config   Lambda supplier returning the error state.
   * @param retryFor How long to keep retrying.
   * @return Successful configuration
   */
  private boolean configureSpark(Supplier<REVLibError> config, Time retryFor) {
    Timer timer = new Timer();
    timer.start();
    do {
      if (config.get() == REVLibError.kOk) {
        return true;
      }
      Timer.delay(Milliseconds.of(1));
    } while (!timer.hasElapsed(retryFor));
    return false;
  }

  /**
   * Send only the closed loop part of the SPARK's config, such as its feedback gains, which uses less
   * of the CAN bus than sending all of it. It must also be in the SPARK's config, so it is kept when
   * the whole config is sent.
   *
   * @param closedLoop The closed loop config to send.
   * @return Whether the SPARK acknowledged it.
   */
  private boolean configureSpark(ClosedLoopConfig closedLoop) {
    m_closedLoopConfig.apply(closedLoop);
    return configureSpark(() -> m_spark.configure(m_closedLoopConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters));
  }

  /**
   * Send only the feedforward part of the SPARK's config, which uses less of the CAN bus than sending
   * all of it. It must also be in the SPARK's config, so it is kept when the whole config is sent.
   *
   * @param feedForward The feedforward config to send.
   * @return Whether the SPARK acknowledged it.
   */
  private boolean configureSpark(FeedForwardConfig feedForward) {
    m_feedforwardConfig.closedLoop.apply(feedForward);
    return configureSpark(() -> m_spark.configure(m_feedforwardConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters));
  }

  @Override
  public void setupSimulation() {
    if (RobotBase.isSimulation()) {
      var setupRan = sparkSim.isPresent();
      if (!setupRan) {
        // BatterySim works out the robot's input voltage, from every motor controller. REVLib's simulated
        // battery would replace it with one that has only the SPARKs' current.
        REVSim.autoWriteRobotControllerVoltage(false);
        sparkSim = Optional.of(new SparkSim(m_spark, m_motor));
        m_dcMotorSim = Optional.of(new DCMotorSim(Models.angularPositionFromPhysicalConstants(m_motor, m_config.getMOI(), m_config.getGearing().getMechanismToRotorRatio()), m_motor));
        setSimSupplier(new DCMotorSimSupplier(m_dcMotorSim.get(), this));
        m_defaultMomentOfInertiaAlert.set(!m_config.isMomentOfInertiaConfigured());
      }
      m_config.getStartingPosition().ifPresent(startingPos -> {
        m_simSupplier.ifPresent(sim -> sim.setMechanismPosition(startingPos));
        setRelativeEncoderPosition(startingPos.times(m_config.getGearing().getMechanismToRotorRatio()).in(Rotations));
      });
      if (m_config.getStartingPosition().isEmpty()) {
        moveSimulatedSensors();
      }
    }
  }

  /**
   * Wrap an encoder zero offset into [0, 1) rotations, the range REVLib documents for the absolute and
   * detached encoder zero offsets. {@link MathUtil#inputModulus} wraps into (0, 1] instead: it turns
   * 0, -0.0 and every whole number of rotations into 1.0, and saturates past the range of an int.
   *
   * @param rotations Zero offset in rotations of the encoder, any finite value.
   * @return The same offset in [0, 1) rotations; 0.0 for a value the SPARK's 32 bit float rounds to 1.
   */
  private static double wrapZeroOffset(double rotations) {
    final double wrapped = rotations - Math.floor(rotations);
    // A tiny negative offset rounds up to exactly 1.0, in a double here or in a float on the SPARK.
    return (float) wrapped >= 1.0f ? 0.0 : wrapped;
  }

  /**
   * Wrap an encoder angle into [min, max) rotations, the range an absolute encoder reports.
   * {@link MathUtil#inputModulus} wraps into (min, max] instead, so the bottom of the range, 0 for an
   * encoder that reads [0, 1), comes out as the top, a whole rotation.
   *
   * @param rotations Angle in rotations, any finite value.
   * @param min       Bottom of the range in rotations, included.
   * @param max       Top of the range in rotations, excluded.
   * @return The same angle in [min, max) rotations.
   */
  private static double wrapEncoderAngle(double rotations, double min, double max) {
    final double range = max - min;
    final double wrapped = rotations - range * Math.floor((rotations - min) / range);
    // Rounding can land an angle a hair under the range on its top, or a hair under its bottom.
    return wrapped >= max ? min : Math.max(wrapped, min);
  }

  /**
   * Get the external encoder rotations per mechanism rotation.
   *
   * @return External encoder rotations per mechanism rotation.
   */
  private double getMechanismToExternalEncoderRatio() {
    return m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getMechanismToRotorRatio();
  }

  /**
   * Set the count of the motor's encoder.
   *
   * @param rotations Motor rotations the encoder is to read.
   */
  private void setRelativeEncoderPosition(double rotations) {
    if (RobotBase.isSimulation()) {
      // The simulated SPARK works a new count out from where its shaft was in its last loop, so the
      // count is wrong if the shaft is also moved before the next one (REVLib 2027.0.0-beta-1). Move
      // the shaft to the new count instead.
      m_simulatedEncoderOffset = rotations - m_simSupplier.map(sim -> sim.getMechanismPosition().times(m_config.getGearing().getMechanismToRotorRatio()).in(Rotations)).orElse(0.0);
      moveSimulatedSensors();
    } else {
      m_sparkRelativeEncoder.setPosition(rotations);
    }
  }

  /**
   * Move the simulated SPARK's motor shaft and its external encoder to where the mechanism simulation
   * is. {@link SparkSim} takes the motor's shaft, whichever sensor the closed loop runs on, and moves
   * only the motor's encoder. The external encoder has a simulation of its own, which the closed loop
   * reads when that encoder is its feedback sensor. Between calls the simulated SPARK carries its
   * sensors on at their velocities.
   */
  private void moveSimulatedSensors() {
    m_simSupplier.ifPresent(simSupplier -> {
      final Angle position = simSupplier.getMechanismPosition();
      final AngularVelocity velocity = simSupplier.getMechanismVelocity();
      final double mechanismToRotor = m_config.getGearing().getMechanismToRotorRatio();
      sparkSim.ifPresent(sim -> sim.iterate(velocity.times(mechanismToRotor), position.times(mechanismToRotor).plus(Rotations.of(m_simulatedEncoderOffset))));

      final double externalRotations = position.times(getMechanismToExternalEncoderRatio()).in(Rotations);
      final double externalRPM = velocity.times(getMechanismToExternalEncoderRatio()).in(RPM);
      m_sparkMaxAlternateEncoderSim.ifPresent(encoder -> {
        encoder.setPosition(externalRotations);
        encoder.setVelocity(externalRPM);
      });
      m_sparkFlexExternalEncoderSim.ifPresent(encoder -> {
        encoder.setPosition(externalRotations);
        encoder.setVelocity(externalRPM);
      });
      // The simulated absolute encoder is the bare sensor. The SPARK takes the zero offset from it and
      // inverts the result.
      m_sparkAbsoluteEncoderSim.ifPresent(encoder -> {
        final double direction = m_absoluteEncoderInverted ? -1 : 1;
        encoder.setPosition(m_absoluteEncoderZeroOffset + direction * externalRotations);
        encoder.setVelocity(direction * externalRPM);
      });
      m_detachedEncoder.ifPresent(encoder -> {
        m_detachedEncoderSimAngle = Rotations.of(externalRotations);
        sendSimulatedDetachedEncoderFrame(encoder, kDetachedEncoderAngleFrame, getExternalEncoderSensorPosition().orElseThrow().in(Rotations));
        sendSimulatedDetachedEncoderFrame(encoder, kDetachedEncoderVelocityFrame, externalRPM);
      });
    });
  }

  /**
   * Put a detached encoder's reading on the simulated CAN bus. REVLib's simulated detached encoder
   * sends nothing there (REVLib 2027.0.0-beta-1), and the simulated SPARK, which runs its firmware,
   * closes its loop on what it receives, as on the robot.
   *
   * @param encoder Detached encoder the reading is from.
   * @param frame   {@link #kDetachedEncoderAngleFrame} or {@link #kDetachedEncoderVelocityFrame}.
   * @param value   Angle in rotations, in the range the encoder reports, or velocity in RPM.
   */
  private void sendSimulatedDetachedEncoderFrame(DetachedEncoder encoder, int frame, double value) {
    // Both frames are 8 bytes, with the value in the last 4 as a little endian float.
    final byte[] data = ByteBuffer.allocate(8).order(ByteOrder.LITTLE_ENDIAN).putFloat(4, (float) value).array();
    CANJNI.sendMessage(encoder.getCanPort().value, frame | encoder.getDeviceId(), data, data.length, 0, CANJNI.CAN_SEND_PERIOD_NO_REPEAT);
  }

  /**
   * Get the angle of the external encoder's shaft.
   *
   * @return Angle of the external encoder's shaft, or empty without an external encoder.
   */
  private Optional<Angle> getExternalEncoderSensorPosition() {
    if (m_sparkQuadratureEncoder.isPresent()) {
      return Optional.of(Rotations.of(m_sparkQuadratureEncoder.get().getPosition().get()));
    }
    if (m_sparkAbsoluteEncoder.isPresent()) {
      return Optional.of(Rotations.of(m_sparkAbsoluteEncoder.get().getPosition().get()));
    }
    // REVLib does not simulate detached encoders: report the simulated angle in the range the encoder
    // reports, the continuous wrapping's or [0, 1) rotations.
    return m_detachedEncoder.map(detachedEncoder -> Rotations.of(RobotBase.isSimulation()
                                                                 ? wrapEncoderAngle(m_detachedEncoderSimAngle.in(Rotations), m_config.getWrappingMin().orElse(Rotations.zero()).in(Rotations), m_config.getWrappingMax().orElse(Rotations.of(1)).in(Rotations))
                                                                 : detachedEncoder.getAngle().get()));
  }

  /**
   * Get the angular velocity of the external encoder's shaft.
   *
   * @return Angular velocity of the external encoder's shaft, or empty without an external encoder.
   */
  private Optional<AngularVelocity> getExternalEncoderSensorVelocity() {
    if (m_sparkAbsoluteEncoder.isPresent()) {
      return Optional.of(RPM.of(m_sparkAbsoluteEncoder.get().getVelocity().get()));
    }
    if (m_sparkQuadratureEncoder.isPresent()) {
      return Optional.of(RPM.of(m_sparkQuadratureEncoder.get().getVelocity().get()));
    }
    return m_detachedEncoder.map(detachedEncoder -> RobotBase.isSimulation()
                                                    ? m_simSupplier.map(sim -> sim.getMechanismVelocity().times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getMechanismToRotorRatio())).orElse(RPM.zero())
                                                    : RPM.of(detachedEncoder.getVelocity().get()));
  }

  @Override
  public void seedRelativeEncoder() {
    getExternalEncoderSensorPosition().ifPresent(externalEncoderAngle -> {
      var relativeRotFromAbsRot = externalEncoderAngle.times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getRotorToMechanismRatio() * m_config.getGearing().getMechanismToRotorRatio()).in(Rotations);
      setRelativeEncoderPosition(relativeRotFromAbsRot);
    });
  }

  @Override
  public void synchronizeRelativeEncoder() {
    if (m_config.getFeedbackSynchronizationThreshold().isPresent()) {
      final Optional<Angle> externalEncoderAngle = getExternalEncoderSensorPosition();
      if (externalEncoderAngle.isPresent()) {
        if (!Rotations.of(m_sparkRelativeEncoder.getPosition().get() * m_config.getGearing().getRotorToMechanismRatio()).isNear(externalEncoderAngle.get().times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne)
            .getRotorToMechanismRatio()), m_config.getFeedbackSynchronizationThreshold().get())) {
          seedRelativeEncoder();
        }
      }
    }
  }

  @Override
  public void simIterate() {
    if (m_iteratedByLeader) {
      return;
    }
    if (RobotBase.isSimulation() && m_simSupplier.isPresent()) {
      iterateSimulatedMaxMotionPosition();
      iterateSimulatedArmGravity();
      if (!m_simSupplier.get().getUpdatedSim()) {
        m_simSupplier.get().updateSimState();
        m_simSupplier.get().starveUpdateSim();
        BatterySim.calculateVoltage(m_batterySimUUID, m_simSupplier.get().getSupplyCurrent());
      }
      // The SPARK's firmware runs every millisecond on WPILib's simulation clock by itself.
      sparkSim.ifPresent(sim -> sim.setBusVoltage(m_simSupplier.get().getMechanismSupplyVoltage().in(Volts)));
      moveSimulatedSensors();
    }
    super.simIterate();
  }

  /**
   * Hold an arm's position setpoint for one simulation period with the gravity feedforward the SPARK's
   * kCos would add on the robot. Only for a plain position setpoint; the simulated MAXMotion profile
   * adds the gravity itself.
   */
  private void iterateSimulatedArmGravity() {
    final boolean simulatingMaxMotion = m_trapezoidProfileConstraints.isPresent() && !m_config.getVelocityTrapezoidalProfileInUse();
    if (!RobotBase.isSimulation() || m_config.getArmFeedforward(m_slot).isEmpty() || setpointPosition.isEmpty() || simulatingMaxMotion || m_expoProfileConstraints.isPresent() || usesSystemCoreController()) {
      return;
    }
    useVelocityGains(false);
    sendPositionSetpoint(setpointPosition.get());
  }

  /**
   * Send the SPARK a position setpoint, with an arm's gravity feedforward in simulation, where kCos is
   * 0. Every setpoint carries it, since the SPARK holds the feedforward of the last one it was sent.
   *
   * @param angle Mechanism angle to hold.
   */
  private void sendPositionSetpoint(Angle angle) {
    final double rotations = angle.times(m_mechanismToFeedbackSensorRatio).in(Rotations);
    final double gravityVolts = getSimulatedArmGravity().in(Volts);
    configureSpark(() -> m_sparkPidController.setSetpoint(rotations, m_positionControlType, m_closedLoopSlot, gravityVolts, ArbFFUnits.kVoltage));
  }

  /**
   * Get the gravity feedforward an arm needs in simulation: kG times the cosine of the arm's angle,
   * which the SPARK's kCos adds on the robot.
   *
   * @return Gravity feedforward, 0 on the robot or without an arm feedforward.
   */
  private Voltage getSimulatedArmGravity() {
    return Volts.of(RobotBase.isSimulation() ? m_config.getArmFeedforward(m_slot).map(ff -> ff.getKg() * Math.cos(getMechanismPosition().in(Radians))).orElse(0.0) : 0.0);
  }

  /**
   * Follow the trapezoidal profile to the position setpoint for one simulation period, as MAXMotion
   * would: send the SPARK the next point of the profile with position control, and the part of the
   * feedforward that position control leaves out as an arbitrary feedforward. The SPARK applies kS
   * and kG itself in position control, but not kV or kA, which MAXMotion would apply from its
   * profile, nor an arm's kCos in simulation.
   */
  private void iterateSimulatedMaxMotionPosition() {
    if (!(RobotBase.isSimulation() && m_trapezoidProfileConstraints.isPresent() && !m_config.getVelocityTrapezoidalProfileInUse() && m_expoProfileConstraints.isEmpty() && !usesSystemCoreController()) || setpointPosition.isEmpty()) {
      m_simMaxMotionState = Optional.empty();
      return;
    }
    final TrapezoidProfile.State state = m_simMaxMotionState.orElseGet(() -> new TrapezoidProfile.State(getMechanismPosition().in(Rotations), getMechanismVelocity().in(RotationsPerSecond)));
    // Wrap the goal against the profile, which is continuous even where the sensor wraps.
    final Angle goal = m_config.isWrappingContinuous()
                       ? m_config.getContinuousWrappingSetpoint(setpointPosition.get(), Rotations.of(state.position))
                       : setpointPosition.get();
    // The profile runs in mechanism rotations, like MAXMotion; a linear profile's constraints are in
    // meters.
    final Constraints constraints = m_config.getTrapezoidProfile().orElseThrow();
    final Constraints profileConstraints = m_config.getLinearClosedLoopControllerUse()
                                     ? new Constraints(m_config.convertToMechanism(MetersPerSecond.of(constraints.maxVelocity)).in(RotationsPerSecond),
                                                                            m_config.convertToMechanism(MetersPerSecondPerSecond.of(constraints.maxAcceleration)).in(RotationsPerSecondPerSecond))
                                     : m_trapezoidProfileConstraints.get();
    final TrapezoidProfile.State next = stepTrapezoidProfile(profileConstraints, m_config.getSimulationPeriod().in(Seconds), state, new TrapezoidProfile.State(goal.in(Rotations), 0));
    m_simMaxMotionState = Optional.of(next);

    double kV = 0;
    double kA = 0;
    if (m_config.getSimpleFeedforward(m_slot).isPresent()) {
      kV = m_config.getSimpleFeedforward(m_slot).get().getKv();
      kA = m_config.getSimpleFeedforward(m_slot).get().getKa();
    } else if (m_config.getArmFeedforward(m_slot).isPresent()) {
      kV = m_config.getArmFeedforward(m_slot).get().getKv();
      kA = m_config.getArmFeedforward(m_slot).get().getKa();
    } else if (m_config.getElevatorFeedforward(m_slot).isPresent()) {
      kV = m_config.getElevatorFeedforward(m_slot).get().getKv();
      kA = m_config.getElevatorFeedforward(m_slot).get().getKa();
    }
    // kV and kA of a linear mechanism are per meter per second (squared).
    final double rotationsPerGainUnit = m_config.getLinearClosedLoopControllerUse() ? m_config.convertToMechanism(MetersPerSecond.of(1)).in(RotationsPerSecond) : 1.0;
    final double velocity = next.velocity / rotationsPerGainUnit;
    final double acceleration = (next.velocity - state.velocity) / m_config.getSimulationPeriod().in(Seconds) / rotationsPerGainUnit;
    // An arm's gravity, kG times the cosine of its angle, since kCos is 0 in simulation.
    final double gravityVolts = getSimulatedArmGravity().in(Volts);
    final double feedforwardVolts = kV * velocity + kA * acceleration + gravityVolts;
    useVelocityGains(false);
    configureSpark(() -> m_sparkPidController.setSetpoint(next.position * m_mechanismToFeedbackSensorRatio, ControlType.kPosition, m_closedLoopSlot, feedforwardVolts, ArbFFUnits.kVoltage));
  }

  /**
   * Write PID gains to a SPARK slot. YAMS gains are in volts per mechanism rotation, or per
   * mechanism rotation per second for velocity control; the SPARK's are in duty cycle per rotation,
   * or per RPM, of its feedback sensor, with integral and derivative gains per 1 ms loop.
   *
   * @param kP   Proportional gain, in YAMS units.
   * @param kI   Integral gain, in YAMS units.
   * @param kD   Derivative gain, in YAMS units.
   * @param slot SPARK closed loop slot.
   */
  private void writeSparkPID(double kP, double kI, double kD, ClosedLoopSlot slot) {
    final double feedbackUnitsPerMechanismUnit = m_velocityGainsApplied
                                                 ? RotationsPerSecond.of(m_mechanismToFeedbackSensorRatio).in(RPM)
                                                 : m_mechanismToFeedbackSensorRatio;
    // Gains of a linear mechanism are per meter; the SPARK's are per rotation.
    final double mechanismRotationsPerGainUnit = !m_config.getLinearClosedLoopControllerUse() ? 1.0
                                                 : m_velocityGainsApplied
                                                   ? m_config.convertToMechanism(MetersPerSecond.of(1)).in(RotationsPerSecond)
                                                   : m_config.convertToMechanism(Meters.of(1)).in(Rotations);
    final double scale = m_config.getVoltageCompensation().orElse(Volts.of(12)).in(Volts) * feedbackUnitsPerMechanismUnit * mechanismRotationsPerGainUnit;
    // The SPARK adds kI times the error, and kD times the change in error, once per 1 ms loop. The
    // simulated SPARK runs the same firmware (REVLib 2027.0.0-beta-1), so it takes the same gains.
    final double loopPeriodSeconds = kSparkLoopPeriod.in(Seconds);
    m_sparkBaseConfig.closedLoop.pid(kP / scale, kI * loopPeriodSeconds / scale, kD / loopPeriodSeconds / scale, slot);
  }

  /**
   * Write static, velocity and acceleration feedforward gains to a SPARK slot. YAMS gains are in
   * volts per mechanism rotation per second (per second); the SPARK's are in volts per RPM (per
   * second) of its feedback sensor.
   *
   * @param kS   Static gain, in volts.
   * @param kV   Velocity gain, in YAMS units.
   * @param kA   Acceleration gain, in YAMS units.
   * @param slot SPARK closed loop slot.
   */
  private void writeSparkFeedforward(double kS, double kV, double kA, ClosedLoopSlot slot) {
    m_sparkBaseConfig.closedLoop.feedForward.kS(kS, slot)
                                            .kV(kV / RotationsPerSecond.of(m_mechanismToFeedbackSensorRatio).in(RPM) / (m_config.getLinearClosedLoopControllerUse() ? m_config.convertToMechanism(MetersPerSecond.of(1)).in(RotationsPerSecond) : 1.0), slot)
                                            .kA(kA / RotationsPerSecond.of(m_mechanismToFeedbackSensorRatio).in(RPM) / (m_config.getLinearClosedLoopControllerUse() ? m_config.convertToMechanism(MetersPerSecondPerSecond.of(1)).in(RotationsPerSecondPerSecond) : 1.0), slot);
  }

  /**
   * Switch the SPARK's PID gains between position and velocity units when the type of setpoint
   * changes. The SPARK's position error is in rotations and its velocity error in RPM, so the same
   * YAMS gains need different SPARK gains.
   *
   * @param velocity True for velocity setpoints, false for position setpoints.
   */
  private void useVelocityGains(boolean velocity) {
    if (m_velocityGainsApplied == velocity) {
      return;
    }
    m_velocityGainsApplied = velocity;
    for (var closedLoopControlSlot : ClosedLoopControllerSlot.values()) {
      m_config.getPID(closedLoopControlSlot).ifPresent(pidController -> writeSparkPID(pidController.getP(), pidController.getI(), pidController.getD(), getSparkClosedLoopSlot(closedLoopControlSlot)));
    }
    configureSpark(() -> m_spark.configure(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters), Milliseconds.of(100));
  }

  @Override
  public void setZeroPower(MotorMode mode) {
    m_sparkBaseConfig.idleMode(mode == MotorMode.BRAKE ? IdleMode.kBrake : IdleMode.kCoast);
    configureSpark(() -> m_spark.configure(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters), Milliseconds.of(100));
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   * @throws UnsupportedOperationException if called outside of simulation, since REV Sparks do not
   *                                       support setting encoder velocity.
   */
  @Override
  public void setEncoderVelocity(LinearVelocity velocity) {
    setEncoderVelocity(m_config.convertToMechanism(velocity));
  }

  @Override
  public void setEncoderPosition(Angle angle) {
    final double externalEncoderRotations = angle.times(getMechanismToExternalEncoderRatio()).in(Rotations);
    m_sparkAbsoluteEncoder.ifPresent(absoluteEncoder -> {
      // Move the zero offset so the encoder reads the angle where it is now. The SPARK takes one in
      // [0, 1) rotations.
      final double change = absoluteEncoder.getPosition().get() - externalEncoderRotations;
      m_absoluteEncoderZeroOffset = wrapZeroOffset(m_absoluteEncoderZeroOffset + (m_absoluteEncoderInverted ? -change : change));
      m_sparkBaseConfig.absoluteEncoder.zeroOffset(m_absoluteEncoderZeroOffset);
      // Send the new zero offset to the SPARK; without this it only lives in the local config.
      m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    });
    if (RobotBase.isReal()) {
      m_detachedEncoder.ifPresent(detachedEncoder -> {
        // Move the zero offset so the encoder reads the angle where it is now.
        m_detachedEncoderZeroOffset = wrapZeroOffset(detachedEncoder.getAngle().get() + m_detachedEncoderZeroOffset - externalEncoderRotations);
        detachedEncoder.configure(new DetachedEncoderConfig().dutyCycleOffset(m_detachedEncoderZeroOffset), ResetMode.kNoResetSafeParameters);
      });
    }
    m_simSupplier.ifPresent(simSupplier -> simSupplier.setMechanismPosition(angle));
    if (RobotBase.isReal()) {
      // The simulated one follows the mechanism simulation, which was just moved.
      m_sparkQuadratureEncoder.ifPresent(quadratureEncoder -> quadratureEncoder.setPosition(externalEncoderRotations));
    }
    setRelativeEncoderPosition(angle.times(m_config.getGearing().getMechanismToRotorRatio()).in(Rotations));
  }

  /**
   * {@inheritDoc}
   *
   * @throws UnsupportedOperationException if called outside of simulation, since REV Sparks do not
   *                                       support setting encoder velocity.
   */
  @Override
  public void setEncoderVelocity(AngularVelocity velocity) {
    if (!RobotBase.isSimulation())
      throw new UnsupportedOperationException("REV Spark does not support setting encoder velocity.");
    m_simSupplier.ifPresent(simSupplier -> simSupplier.setMechanismVelocity(velocity));
    moveSimulatedSensors();
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public void setEncoderPosition(Distance distance) {
    setEncoderPosition(m_config.convertToMechanism(distance));
  }

  @Override
  public void setPosition(Angle angle) {
    setpointVelocity = Optional.empty();
    setpointFeedforwardForce = Optional.empty();
    setpointPosition = Optional.ofNullable(angle);
    // While simulating MAXMotion, simIterate() follows the profile to this setpoint instead.
    final boolean simulatingMaxMotion = RobotBase.isSimulation() && m_trapezoidProfileConstraints.isPresent() && !m_config.getVelocityTrapezoidalProfileInUse();
    if (m_expoProfileConstraints.isEmpty() && !usesSystemCoreController() && angle != null && !simulatingMaxMotion) {
      useVelocityGains(false);
      // The SPARK wraps the setpoint over the continuous wrapping range itself.
      sendPositionSetpoint(angle);
    }
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setPosition(angle);
      }
    });
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public void setPosition(Distance distance) {
    setPosition(m_config.convertToMechanism(distance));
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public void setVelocity(LinearVelocity velocity) {
    setVelocity(m_config.convertToMechanism(velocity));
  }

  @Override
  public void setVelocity(AngularVelocity angularVelocity) {
    setpointPosition = Optional.empty();
    setpointVelocity = Optional.ofNullable(angularVelocity);
    setpointFeedforwardForce = Optional.empty();
    if (!usesSystemCoreController() && angularVelocity != null) {
      useVelocityGains(true);
      configureSpark(() -> m_sparkPidController.setSetpoint(setpointVelocity.orElse(RPM.of(0)).times(m_mechanismToFeedbackSensorRatio).in(RPM), m_velocityControlType, m_closedLoopSlot));
    }
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setVelocity(angularVelocity);
      }
    });
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if a feedforward force is given without an
   *                                                    LQR controller and the mechanism
   *                                                    circumference is not configured.
   */
  @Override
  public void setVelocity(AngularVelocity angularVelocity, Force feedforwardForce) {
    setpointPosition = Optional.empty();
    setpointVelocity = Optional.ofNullable(angularVelocity);
    setpointFeedforwardForce = Optional.ofNullable(feedforwardForce);
    if (!usesSystemCoreController() && angularVelocity != null && setpointFeedforwardForce.isPresent()) {
      Voltage feedforwardVoltage = m_config.convertToVoltage(getDCMotor(), feedforwardForce);
      useVelocityGains(true);
      configureSpark(() -> m_sparkPidController.setSetpoint(setpointVelocity.orElse(RPM.of(0)).times(m_mechanismToFeedbackSensorRatio).in(RPM), m_velocityControlType, m_closedLoopSlot, feedforwardVoltage.in(Volts),
          ArbFFUnits.kVoltage));
      m_looseFollowers.ifPresent(smcs -> {
        for (var f : smcs) {
          f.setVelocity(angularVelocity, feedforwardForce);
        }
      });
    } else {
      setVelocity(angularVelocity);
    }
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if a supply current limit is configured.
   * @throws SmartMotorControllerConfigurationException if continuous wrapping is configured over a
   *                                                    range the absolute encoder cannot read.
   * @throws SmartMotorControllerConfigurationException if an external encoder zero offset is
   *                                                    configured without an external encoder.
   * @throws SmartMotorControllerConfigurationException if an external encoder inversion is
   *                                                    configured without an external encoder.
   * @throws SmartMotorControllerConfigurationException if an external encoder gearing is configured
   *                                                    without an external encoder.
   * @throws SmartMotorControllerConfigurationException if a closed loop control period is
   *                                                    configured without an exponential profile
   *                                                    or LQR controller.
   * @throws SmartMotorControllerConfigurationException if a closed loop controller maximum voltage
   *                                                    is configured without an exponential
   *                                                    profile or LQR controller.
   * @throws SmartMotorControllerConfigurationException if a feedback synchronization threshold is
   *                                                    configured without an exponential profile
   *                                                    or LQR controller.
   * @throws SmartMotorControllerConfigurationException if a temperature cutoff is configured
   *                                                    without an exponential or trapezoidal
   *                                                    profile.
   * @throws SmartMotorControllerConfigurationException if a vendor control request is configured.
   * @throws SmartMotorControllerConfigurationException if the continuous wrapping bounds do not
   *                                                    span exactly one rotation.
   * @throws SmartMotorControllerConfigurationException if a linear closed loop controller is in use
   *                                                    without a mechanism circumference.
   * @throws SmartMotorControllerConfigurationException if a required config option is left
   *                                                    unhandled during validation.
   * @throws IllegalArgumentException if a closed loop control period is configured with an
   *                                  exponential profile or LQR controller while not in closed loop
   *                                  mode.
   * @throws IllegalArgumentException if a closed loop tolerance is configured with an LQR
   *                                  controller.
   * @throws IllegalArgumentException if the external encoder is not a SparkAbsoluteEncoder.
   * @throws IllegalArgumentException if a follower is not a SparkMax or SparkFlex.
   * @throws IllegalArgumentException if relative encoder inversion is configured.
   */
  @Override
  public boolean applyConfig(SmartMotorControllerConfig<?> config) {
    m_config = config;
    config.resetValidationCheck();
    m_systemCoreClosedLoopAlert.ifPresent(alert -> alert.set(false));
    var mechToRotorRatio = config.getGearing().getMechanismToRotorRatio();
    m_mechanismToFeedbackSensorRatio = config.getUseExternalFeedback() && config.getExternalEncoder().isPresent()
                                       ? config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getMechanismToRotorRatio()
                                       : mechToRotorRatio;

    for (int i = 0; i < 4; i++) {
      if (isMotor(m_motor, DCMotor.getMinion(i))) {
        m_sparkBaseConfig.advanceCommutation(120);
      }
    }
    if (m_spark.isFollower().get()) {
      m_spark.pauseFollowerMode();
      m_sparkBaseConfig.disableFollowerMode();
    }
    m_lqr = config.getLQRClosedLoopController();
    m_pid = config.getPID(m_slot);
    applyADRCConfig(config);
    m_looseFollowers = config.getLooselyCoupledFollowers();

    // Handle motion profile
    m_config.getExponentialProfile().ifPresent(expProfile -> {
      m_expoProfileConstraints = Optional.of(expProfile);
    });
    m_config.getTrapezoidProfile().ifPresent(trapProfile -> {
      m_trapezoidProfileConstraints = Optional.of(trapProfile);
      m_sparkBaseConfig.closedLoop.maxMotion.positionMode(MAXMotionPositionMode.kMAXMotionTrapezoidal);
      if (m_config.getLinearClosedLoopControllerUse()) {
        m_sparkBaseConfig.closedLoop.maxMotion.cruiseVelocity(m_config.convertToMechanism(MetersPerSecond.of(trapProfile.maxVelocity)).times(m_mechanismToFeedbackSensorRatio).in(RPM)).maxAcceleration(m_config.convertToMechanism(MetersPerSecondPerSecond.of(trapProfile.maxAcceleration)).times(m_mechanismToFeedbackSensorRatio).in(
            RPM.per(Second)));
      } else {
        m_sparkBaseConfig.closedLoop.maxMotion.cruiseVelocity(RotationsPerSecond.of(trapProfile.maxVelocity * m_mechanismToFeedbackSensorRatio).in(RPM)).maxAcceleration(RotationsPerSecondPerSecond.of(trapProfile.maxAcceleration * m_mechanismToFeedbackSensorRatio).in(RPM.per(Second)));
      }
      m_positionControlType = ControlType.kMAXMotionPositionControl;
      m_velocityControlType = ControlType.kMAXMotionVelocityControl;
      if (RobotBase.isSimulation() && !m_config.getVelocityTrapezoidalProfileInUse() && m_expoProfileConstraints.isEmpty() && !usesSystemCoreController()) {
        // REVLib's MAXMotion simulation does not follow the profile (REVLib 2027.0.0-alpha-7): it
        // passes the cruise velocity and the setpoint. In simulation, simIterate() runs the profile
        // and the SPARK holds each point of it with position control instead.
        m_positionControlType = ControlType.kPosition;
      }
    });

    // Handle closed loop controller thread
    if (m_expoProfileConstraints.isPresent() || usesSystemCoreController()) {
      m_systemCoreClosedLoopAlert.ifPresent(alert -> alert.set(true));
      iterateClosedLoopController();

      if (m_closedLoopControllerThread == null) {
        m_closedLoopControllerThread = new Notifier(this::iterateClosedLoopController);
      } else {
        stopClosedLoopController();
        m_closedLoopControllerThread.stop();
        m_closedLoopControllerThread.close();
        m_closedLoopControllerThread = new Notifier(this::iterateClosedLoopController);
      }

      if (config.getTelemetryName().isPresent()) {
        m_closedLoopControllerThread.setName(config.getTelemetryName().get());
      }
      if (config.getMotorControllerMode() == ControlMode.CLOSED_LOOP) {
        startClosedLoopController();
      } else {
        m_closedLoopControllerThread.stop();
        if (config.getClosedLoopControlPeriod().isPresent()) {
          throw new IllegalArgumentException("[Error] Closed loop control period is only supported in closed loop mode.");
        }
      }
    }

    // Set base config options
    config.getOpenLoopRampRate().ifPresent(rate -> m_sparkBaseConfig.openLoopRampRate(rate.in(Seconds)));
    config.getClosedLoopRampRate().ifPresent(rate -> m_sparkBaseConfig.closedLoopRampRate(rate.in(Seconds)));
    config.getMotorInverted().ifPresent(m_sparkBaseConfig::inverted);

    // Control mode is ignored
    config.getMotorControllerMode();

    // Set PID
    m_sparkBaseConfig.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
    for (var closedLoopControlSlot : ClosedLoopControllerSlot.values()) {
      var sparkSlot = getSparkClosedLoopSlot(closedLoopControlSlot);
      config.getPID(closedLoopControlSlot).ifPresent(pidController -> {
        writeSparkPID(pidController.getP(), pidController.getI(), pidController.getD(), sparkSlot);
      });

      // Set feedforward values
      config.getArmFeedforward(closedLoopControlSlot).ifPresent(ff -> {
        writeSparkFeedforward(ff.getKs(), ff.getKv(), ff.getKa(), sparkSlot);
        // REVLib's simulated SPARK takes the cosine of the arm's angle in rotations as if it were in
        // degrees (REVLib 2027.0.0-beta-1), so in simulation kCos is 0 and the gravity is sent as an
        // arbitrary feedforward instead.
        m_sparkBaseConfig.closedLoop.feedForward.kCos(RobotBase.isSimulation() ? 0 : ff.getKg(), sparkSlot).kCosRatio(1.0 / m_mechanismToFeedbackSensorRatio, sparkSlot);
      });
      config.getElevatorFeedforward(closedLoopControlSlot).ifPresent(ff -> {
        writeSparkFeedforward(ff.getKs(), ff.getKv(), ff.getKa(), sparkSlot);
        m_sparkBaseConfig.closedLoop.feedForward.kG(ff.getKg(), sparkSlot);
      });
      config.getSimpleFeedforward(closedLoopControlSlot).ifPresent(ff -> {
        writeSparkFeedforward(ff.getKs(), ff.getKv(), ff.getKa(), sparkSlot);
      });
    }

    // LQR doesn't handle tolerances
    if (m_lqr.isPresent() && config.getClosedLoopTolerance().isPresent()) {
      throw new IllegalArgumentException("[Error] Closed loop tolerance is not supported in LQR mode.");
    }

    // Set closed loop tolerance and profile tolerance to the same thing.
    config.getClosedLoopTolerance().ifPresent(tolerance -> {
      m_sparkBaseConfig.closedLoop.allowedClosedLoopError(tolerance.times(m_mechanismToFeedbackSensorRatio).in(Rotations), m_closedLoopSlot);
      m_sparkBaseConfig.closedLoop.maxMotion.allowedProfileError(tolerance.times(m_mechanismToFeedbackSensorRatio).in(Rotations), m_closedLoopSlot);
      if (config.getLinearClosedLoopControllerUse()) {
        m_pid.ifPresent(pidController -> pidController.setTolerance(config.convertFromMechanism(tolerance).in(Meters)));
      } else {
        m_pid.ifPresent(pidController -> pidController.setTolerance(tolerance.in(Rotations)));
      }
    });

    // Set Mechanism Limits
    config.getMechanismLowerLimit().ifPresent(lowerLimit -> {
      m_sparkBaseConfig.softLimit.reverseSoftLimit(lowerLimit.times(m_mechanismToFeedbackSensorRatio).in(Rotations)).reverseSoftLimitEnabled(config.getMotorControllerMode() == ControlMode.CLOSED_LOOP);
    });
    config.getMechanismUpperLimit().ifPresent(upperLimit -> {
      m_sparkBaseConfig.softLimit.forwardSoftLimit(upperLimit.times(m_mechanismToFeedbackSensorRatio).in(Rotations)).forwardSoftLimitEnabled(config.getMotorControllerMode() == ControlMode.CLOSED_LOOP);
    });

    // Throw warning about supply stator limits on Spark's
    if (config.getSupplyStallCurrentLimit().isPresent()) {
      throw new SmartMotorControllerConfigurationException("Supply current limits are not supported on Sparks", "Supply current limit not set", "withStatorCurrentLimit");
    }
    // Handle stator current limit.
    if (config.getStatorStallCurrentLimit().isPresent()) {
      m_sparkBaseConfig.smartCurrentLimit(config.getStatorStallCurrentLimit().getAsInt());
    }
    // Handle voltage compensation.
    if (config.getVoltageCompensation().isPresent()) {
      m_sparkBaseConfig.voltageCompensation(config.getVoltageCompensation().get().in(Volts));
    }
    // Setup zero power mode.
    if (config.getZeroPower().isPresent()) {
      m_sparkBaseConfig.idleMode(config.getZeroPower().get() == MotorMode.BRAKE ? IdleMode.kBrake : IdleMode.kCoast);
    }
    // Setup starting position
    if (config.getStartingPosition().isPresent()) {
      setRelativeEncoderPosition(config.getStartingPosition().get().times(mechToRotorRatio).in(Rotations));
    }
    // PID Wrapping. The input range is the wrapping range, but the SPARK wraps only when the wrapping
    // is continuous. The SPARK's range is in rotations of its feedback sensor, so scale the
    // mechanism's range by the sensor rotations per mechanism rotation: the motor's encoder behind
    // gearing turns several times per mechanism rotation.
    if (config.getWrappingMax().isPresent() && config.getWrappingMin().isPresent()) {
      m_sparkBaseConfig.closedLoop.positionWrappingInputRange(config.getWrappingMin().get().times(m_mechanismToFeedbackSensorRatio).in(Rotations),
                                                              config.getWrappingMax().get().times(m_mechanismToFeedbackSensorRatio).in(Rotations));
    }
    // Set either way: the SPARK keeps its previous configuration.
    m_sparkBaseConfig.closedLoop.positionWrappingEnabled(config.getWrappingMax().isPresent() && config.isWrappingContinuous());

    // Setup external encoder.
    boolean useExternalEncoder = config.getUseExternalFeedback();
    if (config.getExternalEncoder().isPresent()) {
      var mechToEncoder = config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getMechanismToRotorRatio();
      Object externalEncoder = config.getExternalEncoder().get();
      if (externalEncoder instanceof SparkAbsoluteEncoder) {
        m_sparkAbsoluteEncoder = Optional.of((SparkAbsoluteEncoder) externalEncoder);
        var absEncoder = ((SparkAbsoluteEncoder) externalEncoder);

        config.getExternalEncoderInverted().ifPresent(m_sparkBaseConfig.absoluteEncoder::inverted);

        // Set the absolute encoder as the primary feedback sensor for closed loop control.
        if (useExternalEncoder) {
          m_sparkBaseConfig.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder);
        }

        if (config.getExternalEncoderZeroOffset().isPresent()) {
          // The SPARK takes a zero offset in [0, 1) rotations.
          m_sparkBaseConfig.absoluteEncoder.zeroOffset(wrapZeroOffset(config.getExternalEncoderZeroOffset().get().times(mechToEncoder).in(Rotations)));
        }

        // The absolute encoder reads the wrapping range: one rotation, offset by REVLib's range
        // offset, the middle of the range, from -0.5 to 0.5: 0 for [-0.5, 0.5) rotations, 0.5 for
        // [0, 1).
        if (config.getWrappingMax().isPresent()) {
          final double min = config.getWrappingMin().orElseThrow().in(Rotations);
          final double max = config.getWrappingMax().get().in(Rotations);
          final double rangeOffset = (min + max) / 2;
          if (Math.abs(max - min - 1) > 1e-9 || rangeOffset < -0.5 || rangeOffset > 0.5) {
            throw new SmartMotorControllerConfigurationException("SPARK absolute encoder reads one rotation, from [-1, 0) to [0, 1) rotations", "Continuous wrapping could not be applied to the absolute encoder", "withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))");
          }
          m_sparkBaseConfig.absoluteEncoder.rangeOffset(rangeOffset);
        }

        if (RobotBase.isSimulation()) {
          if (m_spark instanceof SparkMax) {
            m_sparkAbsoluteEncoderSim = Optional.of(new SparkAbsoluteEncoderSim((SparkMax) m_spark));
          } else if (m_spark instanceof SparkFlex) {
            m_sparkAbsoluteEncoderSim = Optional.of(new SparkAbsoluteEncoderSim((SparkFlex) m_spark));
          }
        }
      } else if (externalEncoder instanceof SparkMaxAlternateEncoder || externalEncoder instanceof SparkFlexExternalEncoder) {
        // A quadrature encoder on the SPARK. Its counts per revolution come from the vendor config,
        // such as EncoderPreset.kREV_ThroughBoreEncoder, applied to the alternateEncoder config on a SPARK MAX or
        // the externalEncoder config on a SPARK Flex.
        m_sparkQuadratureEncoder = Optional.of((RelativeEncoder) externalEncoder);
        if (config.getExternalEncoderZeroOffset().isPresent()) {
          throw new SmartMotorControllerConfigurationException("Zero offset is only available for absolute encoders", "Zero offset could not be applied to the quadrature encoder", ".withExternalEncoderZeroOffset");
        }
        config.getExternalEncoderInverted().ifPresent(inverted -> {
          if (m_sparkBaseConfig instanceof SparkMaxConfig sparkMaxConfig) {
            sparkMaxConfig.alternateEncoder.inverted(inverted);
          } else if (m_sparkBaseConfig instanceof SparkFlexConfig sparkFlexConfig) {
            sparkFlexConfig.externalEncoder.inverted(inverted);
          }
        });

        if (useExternalEncoder) {
          m_sparkBaseConfig.closedLoop.feedbackSensor(FeedbackSensor.kAlternateOrExternalEncoder);
        }

        if (RobotBase.isSimulation()) {
          if (m_spark instanceof SparkMax sparkMax) {
            m_sparkMaxAlternateEncoderSim = Optional.of(new SparkMaxAlternateEncoderSim(sparkMax));
          } else if (m_spark instanceof SparkFlex sparkFlex) {
            m_sparkFlexExternalEncoderSim = Optional.of(new SparkFlexExternalEncoderSim(sparkFlex));
          }
        }
        // A quadrature encoder counts from where it powers on, like the motor's encoder. The simulated
        // one follows the mechanism simulation.
        if (RobotBase.isReal()) {
          m_sparkQuadratureEncoder.get().setPosition(config.getStartingPosition().orElse(Rotations.zero()).times(mechToEncoder).in(Rotations));
        }
      } else if (externalEncoder instanceof DetachedEncoder detachedEncoder) {
        // An absolute encoder the SPARK reads over CAN.
        m_detachedEncoder = Optional.of(detachedEncoder);
        final DetachedEncoderConfig detachedEncoderConfig = new DetachedEncoderConfig();
        config.getExternalEncoderInverted().ifPresent(detachedEncoderConfig::inverted);
        m_detachedEncoderZeroOffset = config.getExternalEncoderZeroOffset().map(offset -> wrapZeroOffset(offset.times(mechToEncoder).in(Rotations))).orElse(0.0);
        detachedEncoderConfig.dutyCycleOffset(m_detachedEncoderZeroOffset);
        // The detached encoder reads the wrapping range: [0, 1), or [-0.5, 0.5) zero centered.
        final boolean zeroCentered = config.getWrappingMin().map(min -> min.isNear(Rotations.of(-0.5), Rotations.of(1e-9))).orElse(false);
        if (config.getWrappingMin().isPresent() && !zeroCentered && !config.getWrappingMin().get().isNear(Rotations.zero(), Rotations.of(1e-9))) {
          throw new SmartMotorControllerConfigurationException("SPARK detached encoder reads [-0.5, 0.5) or [0, 1) rotations", "Continuous wrapping could not be applied to the detached encoder", "withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5)) or withContinuousWrapping(Rotations.of(0), Rotations.of(1))");
        }
        // REVLib's range offset shifts [0, 1) by a fraction of a rotation: 0 is zero centered.
        detachedEncoderConfig.dutyCycleRangeOffset(zeroCentered ? 0.0 : 0.5);
        detachedEncoder.configure(detachedEncoderConfig, ResetMode.kNoResetSafeParameters);

        if (useExternalEncoder) {
          m_sparkBaseConfig.closedLoop.feedbackSensor(FeedbackSensor.kDetachedAbsoluteEncoder, detachedEncoder);
        }
      } else {
        throw new IllegalArgumentException("[ERROR] Unsupported external encoder: " + externalEncoder.getClass().getSimpleName());
      }

      // Start the motor's encoder from an absolute encoder when no starting position is given.
      if (config.getStartingPosition().isEmpty() && (m_sparkAbsoluteEncoder.isPresent() || m_detachedEncoder.isPresent())) {
        seedRelativeEncoder();
      }

    } else {
      if (config.getExternalEncoderZeroOffset().isPresent()) {
        throw new SmartMotorControllerConfigurationException("Zero offset is only available for external encoders", "Zero offset could not be applied", ".withExternalEncoderZeroOffset");
      }

      if (config.getExternalEncoderInverted().isPresent()) {
        throw new SmartMotorControllerConfigurationException("External encoder cannot be inverted because no external encoder exists", "External encoder could not be inverted", "withExternalEncoderInverted");
      }

      if (config.getExternalEncoderGearing().isPresent()) {
        throw new SmartMotorControllerConfigurationException("External encoder gearing is not supported when there is no external encoder", "External encoder gearing could not be set", "withExternalEncoderGearing");
      }
    }

    // Configure follower motors
    if (config.getFollowers().isPresent()) {
      for (Pair<Object, Boolean> follower : config.getFollowers().get()) {
        if (follower.getFirst() instanceof SparkMax) {
          var f_cfg = new SparkMaxConfig().follow(m_spark, follower.getSecond());
          m_config.getZeroPower().ifPresent(mode -> f_cfg.idleMode(mode == MotorMode.BRAKE ? IdleMode.kBrake : IdleMode.kCoast));
          ((SparkMax) follower.getFirst()).configure(f_cfg, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);

        } else if (follower.getFirst() instanceof SparkFlex) {
          var f_cfg = new SparkFlexConfig().follow(m_spark, follower.getSecond());
          m_config.getZeroPower().ifPresent(mode -> f_cfg.idleMode(mode == MotorMode.BRAKE ? IdleMode.kBrake : IdleMode.kCoast));
          ((SparkFlex) follower.getFirst()).configure(f_cfg, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);

        } else {
          throw new IllegalArgumentException("[ERROR] Unknown follower type: " + follower.getFirst().getClass().getSimpleName());
        }
      }
      config.clearFollowers();
    }

    if (config.getExternalEncoderZeroOffset().isPresent() && config.getExternalEncoder().isEmpty() && !useExternalEncoder) {
      throw new SmartMotorControllerConfigurationException("Zero offset is only available for external encoders", "Zero offset could not be applied", ".withZeroOffset");
    }

    if (config.getExternalEncoderInverted().isPresent() && config.getExternalEncoder().isEmpty() && !useExternalEncoder) {
      throw new SmartMotorControllerConfigurationException("External encoder cannot be inverted because no external encoder exists", "External encoder could not be inverted", "withExternalEncoderInverted");
    }

    if (config.getExternalEncoderGearing().isPresent() && config.getExternalEncoder().isEmpty() && !useExternalEncoder) {
      throw new SmartMotorControllerConfigurationException("External encoder gearing is not supported when there is no external encoder", "External encoder gearing could not be set", "withExternalEncoderGearing");
    }

    if (config.getClosedLoopControlPeriod().isPresent() && m_expoProfileConstraints.isEmpty() && !usesSystemCoreController()) {
      throw new SmartMotorControllerConfigurationException("Closed loop control period is unsupported without Exponential Profiles", "Closed loop control period does not take affect", ".withClosedLoopControlPeriod");
    }

    if (config.getClosedLoopControllerMaximumVoltage().isPresent() && m_expoProfileConstraints.isEmpty() && !usesSystemCoreController()) {
      throw new SmartMotorControllerConfigurationException("Closed loop controller maximum voltage is only available for Exponential Profiled " + "closed loop controllers", "Closed loop controller maximum voltage could not be applied",
          "withClosedLoopControllerMaximumVoltage");
    }

    // The cutoff is checked by iterateClosedLoopController(), which only runs with an exponential
    // profile or a SystemCore controller: a trapezoidal profile runs on the SPARK and never reaches it.
    if (config.getTemperatureCutoff().isPresent() && m_expoProfileConstraints.isEmpty() && !usesSystemCoreController()) {
      throw new SmartMotorControllerConfigurationException("Temperature cutoff is only available for exponentially profiled or LQR closed loop controllers", "Temperature cutoff could not be applied", "withTemperatureCutoff");
    }

    if (config.getFeedbackSynchronizationThreshold().isPresent() && m_expoProfileConstraints.isEmpty() && !usesSystemCoreController()) {
      throw new SmartMotorControllerConfigurationException("Feedback synchronization threshold is only available for exponentially profiled closed " + "loop controllers", "Feedback synchronization threshold could not be applied",
          "withFeedbackSynchronizationThreshold");
    }

    if (config.getEncoderInverted().isPresent()) {
      throw new IllegalArgumentException("[ERROR] Spark relative encoder cannot be inverted!");
    }

    if (config.getVendorControlRequest().isPresent()) {
      throw new SmartMotorControllerConfigurationException("Spark(" + m_spark.getDeviceId() + ") does not support the custom control requests!", "Cannot use given control request", "withVendorControlRequest()");
    }

    var resetMode = m_config.getResetPreviousConfig() ? ResetMode.kResetSafeParameters : ResetMode.kNoResetSafeParameters;
    config.validateBasicOptions();
    config.validateExternalEncoderOptions();
    boolean configured = configureSpark(() -> m_spark.configure(m_sparkBaseConfig, resetMode, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters), Milliseconds.of(100));

    if (m_sparkAbsoluteEncoder.isPresent()) {
      // Read these back from the SPARK, as they may come from the vendor config.
      var absoluteEncoder = m_spark instanceof SparkMax max ? max.configAccessor.absoluteEncoder : ((SparkFlex) m_spark).configAccessor.absoluteEncoder;
      m_absoluteEncoderZeroOffset = absoluteEncoder.getZeroOffset();
      m_absoluteEncoderInverted = absoluteEncoder.getInverted();
    }

    // How far behind the measured velocity is, from the encoder's filtering, as WPILib's SysId works it
    // out for its REV presets: a backward difference over the measurement period is half the period
    // behind, a moving average of N samples 1 ms apart is (N - 1) / 2 ms behind, and a NEO's built-in
    // encoder averaged 8 samples 32 ms apart, (8 - 1) / 2 * 32 ms = 112 ms behind. The settings are read
    // back from the SPARK, with how often it sends the velocity, which a closed loop on the SystemCore
    // waits for too. An absolute or detached encoder's delay is not known.
    // TODO: SPARK MAX firmware 27 replaced the NEO's moving average with a filter REV does not describe,
    // so the 112 ms is from older firmware and may be off. SysId needs a delay, so it stays until the new
    // filter's is measured.
    var signals = m_spark instanceof SparkMax max ? max.configAccessor.signals : ((SparkFlex) m_spark).configAccessor.signals;
    m_velocitySignalPeriod = Milliseconds.of(signals.getPrimaryEncoderVelocityPeriodMs());
    Object velocityEncoder = config.getUseExternalFeedback() ? config.getExternalEncoder().orElse(null) : null;
    if (velocityEncoder instanceof SparkMaxAlternateEncoder && m_spark instanceof SparkMax max) {
      var encoder = max.configAccessor.alternateEncoder;
      m_velocitySignalPeriod = Milliseconds.of(signals.getExternalOrAltEncoderVelocityPeriodMs());
      m_velocityMeasurementDelay = Optional.of(Milliseconds.of(encoder.getMeasurementPeriod() / 2.0 + (encoder.getAverageDepth() - 1) / 2.0));
    } else if (velocityEncoder instanceof SparkFlexExternalEncoder && m_spark instanceof SparkFlex flex) {
      var encoder = flex.configAccessor.externalEncoder;
      m_velocitySignalPeriod = Milliseconds.of(signals.getExternalOrAltEncoderVelocityPeriodMs());
      m_velocityMeasurementDelay = Optional.of(Milliseconds.of(encoder.getMeasurementPeriod() / 2.0 + (encoder.getAverageDepth() - 1) / 2.0));
    } else if (velocityEncoder != null) {
      m_velocityMeasurementDelay = Optional.empty();
    } else if (m_spark instanceof SparkMax && m_spark.getMotorType() == MotorType.kBrushless) {
      m_velocityMeasurementDelay = Optional.of(Milliseconds.of(112));
    } else {
      var encoder = m_spark instanceof SparkMax max ? max.configAccessor.encoder : ((SparkFlex) m_spark).configAccessor.encoder;
      m_velocityMeasurementDelay = Optional.of(Milliseconds.of(encoder.getQuadratureMeasurementPeriod() / 2.0 + (encoder.getQuadratureAverageDepth() - 1) / 2.0));
    }
    return configured;
  }

  /**
   * {@inheritDoc}
   *
   * <p>Read from the SPARK's encoder settings when the config is applied. The SPARK's closed loop uses
   * the velocity as soon as it is filtered. A closed loop run on the SystemCore reads it from its status
   * frame instead, which on average is half the frame's period older.
   */
  @Override
  public Optional<Time> getVelocityMeasurementDelay() {
    if (RobotBase.isSimulation()) {
      return super.getVelocityMeasurementDelay();
    }
    if (m_closedLoopControllerThread == null) {
      return m_velocityMeasurementDelay;
    }
    return m_velocityMeasurementDelay.map(delay -> delay.plus(m_velocitySignalPeriod.div(2)));
  }

  @Override
  public double getDutyCycle() {
    // The mechanism simulation steps with what the simulated SPARK applies now, not with what its last
    // status frame said.
    return sparkSim.map(sim -> sim.getState().appliedOutput()).orElseGet(() -> m_spark.getAppliedOutput().get());
    /* m_simSupplier.map(simSupplier -> simSupplier.getMechanismStatorVoltage().in(Volts) /
                                            simSupplier.getMechanismSupplyVoltage().in(Volts))
                        .orElseGet(spark::getAppliedOutput);*/
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    m_spark.setThrottle(dutyCycle);
    if (dutyCycle == 0.0) {
      m_looseFollowers.ifPresent(looseFollower -> {
        for (var follower : looseFollower) {
          follower.setDutyCycle(dutyCycle);
        }
      });
    }
    //    m_simSupplier.ifPresent(simSupplier ->
    //    simSupplier.setMechanismStatorDutyCycle(dutyCycle));
  }

  @Override
  @Deprecated
  public Optional<Current> getSupplyCurrent() {
    return Optional.empty();
    //    DriverStation.reportError("[WARNING] Supply currently not supported on Spark", true);
    //    return null;
  }

  @Override
  public Current getStatorCurrent() {
    return m_simSupplier.isPresent() ? m_simSupplier.get().getStatorCurrent() : Amps.of(m_spark.getOutputCurrent().get());
  }

  @Override
  public Voltage getVoltage() {
    return Volts.of(getDutyCycle() * m_spark.getBusVoltage().get());
  }

  @Override
  public void setVoltage(Voltage voltage) {
    m_spark.setVoltage(voltage);
    //    if (voltage.in(Volts) == 0.0)
    //    {m_looseFollowers.ifPresent(looseFollower -> {for (var follower : looseFollower)
    //    {follower.setVoltage(voltage);}});}
    m_simSupplier.ifPresent(simSupplier -> simSupplier.setMechanismStatorVoltage(voltage));
  }

  @Override
  public DCMotor getDCMotor() {
    return m_motor;
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public LinearVelocity getMeasurementVelocity() {
    return m_config.convertFromMechanism(getMechanismVelocity());
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public Distance getMeasurementPosition() {
    return m_config.convertFromMechanism(getMechanismPosition());
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public LinearAcceleration getMeasurementAcceleration() {
    return m_config.convertFromMechanism(getMechanismAcceleration());
  }

  @Override
  public AngularVelocity getMechanismVelocity() {
    if (m_config.getUseExternalFeedback()) {
      final Optional<AngularVelocity> externalEncoderVelocity = getExternalEncoderMechanismVelocity();
      if (externalEncoderVelocity.isPresent()) {
        return externalEncoderVelocity.get();
      }
    }
    return getRelativeMechanismVelocity();
  }

  @Override
  public AngularAcceleration getMechanismAcceleration() {
    return RotationsPerSecond.per(Microsecond).of(m_accelerationFilter.derivative(getMechanismVelocity().in(RotationsPerSecond)));
  }

  @Override
  public Angle getMechanismPosition() {
    if (m_config.getUseExternalFeedback()) {
      final Optional<Angle> externalEncoderPosition = getExternalEncoderMechanismPosition();
      if (externalEncoderPosition.isPresent()) {
        return externalEncoderPosition.get();
      }
    }
    return getRelativeMechanismPosition();
  }

  @Override
  public AngularVelocity getRelativeMechanismVelocity() {
    return RPM.of(m_sparkRelativeEncoder.getVelocity().get()).times(m_config.getGearing().getRotorToMechanismRatio());
  }

  @Override
  public Angle getRelativeMechanismPosition() {
    return Rotations.of(m_sparkRelativeEncoder.getPosition().get()).times(m_config.getGearing().getRotorToMechanismRatio());
  }

  @Override
  public AngularVelocity getRotorVelocity() {
    return getMechanismVelocity().times(m_config.getGearing().getMechanismToRotorRatio());
  }

  @Override
  public Angle getRotorPosition() {
    return getMechanismPosition().times(m_config.getGearing().getMechanismToRotorRatio());
  }

  @Override
  public Optional<Angle> getExternalEncoderMechanismPosition() {
    return getExternalEncoderSensorPosition().map(angle -> angle.times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getRotorToMechanismRatio()));
  }

  @Override
  public Optional<AngularVelocity> getExternalEncoderMechanismVelocity() {
    return getExternalEncoderSensorVelocity().map(velocity -> velocity.times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getRotorToMechanismRatio()));
  }

  @Override
  public void setMotorInverted(boolean inverted) {
    m_config.withMotorInverted(inverted);
    m_sparkBaseConfig.inverted(inverted);
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
  }

  @Override
  public void setEncoderInverted(boolean inverted) {
    m_config.withEncoderInverted(inverted);
    //    if (sparkAbsoluteEncoder.isPresent())
    //    {
    //      sparkBaseConfig.absoluteEncoder.inverted(inverted);
    //    }
    //    sparkBaseConfig.analogSensor.inverted(inverted);
    m_sparkBaseConfig.encoder.inverted(inverted);
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public void setMotionProfileMaxVelocity(LinearVelocity maxVelocity) {
    if (m_trapezoidProfileConstraints.isPresent()) {
      final Constraints constraints = new Constraints(maxVelocity.in(MetersPerSecond), m_config.getTrapezoidProfile().orElseThrow().maxAcceleration);
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfileConstraints = Optional.of(constraints);
    }
    m_sparkBaseConfig.closedLoop.maxMotion.cruiseVelocity(m_config.convertToMechanism(maxVelocity).times(m_mechanismToFeedbackSensorRatio).in(RPM));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMotionProfileMaxVelocity(maxVelocity);
      }
    });
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  @Override
  public void setMotionProfileMaxAcceleration(LinearAcceleration maxAcceleration) {
    if (m_trapezoidProfileConstraints.isPresent()) {
      final Constraints constraints = new Constraints(m_config.getTrapezoidProfile().orElseThrow().maxVelocity, maxAcceleration.in(MetersPerSecondPerSecond));
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfileConstraints = Optional.of(constraints);
    }
    m_sparkBaseConfig.closedLoop.maxMotion.maxAcceleration(m_config.convertToMechanism(maxAcceleration).times(m_mechanismToFeedbackSensorRatio).in(RPM.per(Second)));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMotionProfileMaxAcceleration(maxAcceleration);
      }
    });
  }

  @Override
  public void setMotionProfileMaxVelocity(AngularVelocity maxVelocity) {
    if (m_trapezoidProfileConstraints.isPresent()) {
      final Constraints constraints = new Constraints(maxVelocity.in(RotationsPerSecond), m_config.getTrapezoidProfile().orElseThrow().maxAcceleration);
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfileConstraints = Optional.of(constraints);
    }
    m_sparkBaseConfig.closedLoop.maxMotion.cruiseVelocity(maxVelocity.times(m_mechanismToFeedbackSensorRatio).in(RPM));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMotionProfileMaxVelocity(maxVelocity);
      }
    });
  }

  @Override
  public void setMotionProfileMaxAcceleration(AngularAcceleration maxAcceleration) {
    if (m_trapezoidProfileConstraints.isPresent()) {
      final Constraints constraints = new Constraints(m_config.getTrapezoidProfile().orElseThrow().maxVelocity, maxAcceleration.in(RotationsPerSecondPerSecond));
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfileConstraints = Optional.of(constraints);
    }
    m_sparkBaseConfig.closedLoop.maxMotion.maxAcceleration(maxAcceleration.times(m_mechanismToFeedbackSensorRatio).in(RPM.per(Second)));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMotionProfileMaxAcceleration(maxAcceleration);
      }
    });
  }

  @Override
  public void setMotionProfileMaxJerk(Velocity<AngularAccelerationUnit> maxJerk) {
    // Only set when the trapezoid profile is velocity based.
    // Making
    // maxVelocity == maxAcceleration
    // maxAcceleration == maxJerk
    // TODO: Find a way to throw a wanring on this if trapezoidal profile isnt velocity based.
    if (m_trapezoidProfileConstraints.isPresent()) {
      final Constraints constraints = new Constraints(m_config.getTrapezoidProfile().orElseThrow().maxVelocity, maxJerk.in(RotationsPerSecondPerSecond.per(Second)));
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfileConstraints = Optional.of(constraints);
    }
    m_sparkBaseConfig.closedLoop.maxMotion.maxAcceleration(maxJerk.in(RPM.per(Second).per(Second)));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMotionProfileMaxJerk(maxJerk);
      }
    });
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if an exponential profile is configured with
   *                                                    a linear closed loop controller and the
   *                                                    mechanism circumference is not configured.
   */
  @Override
  public void setExponentialProfile(OptionalDouble kV, OptionalDouble kA, Optional<Voltage> maxInput) {
    if (m_expoProfileConstraints.isPresent() && m_config.getExponentialProfile().isPresent()) {
      var exp = m_config.getExponentialProfile().get();
      // kV and kA are in the profile's units, like its constraints.
      var defaultkV = -exp.A / exp.B;
      var defaultkA = 1.0 / exp.B;
      var defaultMaxInput = exp.maxInput;
      final ExponentialProfile.Constraints constraints = ExponentialProfile.Constraints.fromCharacteristics(maxInput.orElse(Volts.of(defaultMaxInput)).in(Volts), kV.orElse(defaultkV), kA.orElse(defaultkA));
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withExponentialProfile(constraints);
      m_expoProfileConstraints = Optional.of(constraints);
      m_looseFollowers.ifPresent(smcs -> {
        for (var f : smcs) {
          f.setExponentialProfile(kV, kA, maxInput);
        }
      });
    }
  }

  @Override
  public void setKp(double kP) {
    m_config.getPID(m_slot).ifPresent(pid -> pid.setP(kP));
    m_pid.ifPresent(simplePidController -> {
      simplePidController.setP(kP);
    });
    // The SPARK's gains are in its own units; write the whole slot from the config's YAMS gains.
    m_config.getPID(m_slot).ifPresent(pid -> writeSparkPID(pid.getP(), pid.getI(), pid.getD(), m_closedLoopSlot));

    // Send only the closed loop config, which holds the gains.
    boolean applied = configureSpark(m_sparkBaseConfig.closedLoop);
    m_feedbackNotAppliedAlert.setText(getName() + " kP of " + kP + " was not applied.");
    m_feedbackNotAppliedAlert.set(!applied);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setKp(kP);
      }
    });
  }

  @Override
  public void setKi(double kI) {
    m_config.getPID(m_slot).ifPresent(simplePidController -> {
      simplePidController.setI(kI);
    });
    m_pid.ifPresent(simplePidController -> {
      simplePidController.setI(kI);
    });
    // The SPARK's gains are in its own units; write the whole slot from the config's YAMS gains.
    m_config.getPID(m_slot).ifPresent(pid -> writeSparkPID(pid.getP(), pid.getI(), pid.getD(), m_closedLoopSlot));
    // Send only the closed loop config, which holds the gains.
    boolean applied = configureSpark(m_sparkBaseConfig.closedLoop);
    m_feedbackNotAppliedAlert.setText(getName() + " kI of " + kI + " was not applied.");
    m_feedbackNotAppliedAlert.set(!applied);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setKi(kI);
      }
    });
  }

  @Override
  public void setKd(double kD) {
    m_config.getPID(m_slot).ifPresent(simplePidController -> {
      simplePidController.setD(kD);
    });
    m_pid.ifPresent(simplePidController -> {
      simplePidController.setD(kD);
    });
    // The SPARK's gains are in its own units; write the whole slot from the config's YAMS gains.
    m_config.getPID(m_slot).ifPresent(pid -> writeSparkPID(pid.getP(), pid.getI(), pid.getD(), m_closedLoopSlot));
    // Send only the closed loop config, which holds the gains.
    boolean applied = configureSpark(m_sparkBaseConfig.closedLoop);
    m_feedbackNotAppliedAlert.setText(getName() + " kD of " + kD + " was not applied.");
    m_feedbackNotAppliedAlert.set(!applied);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setKd(kD);
      }
    });
  }

  @Override
  public void setFeedback(double kP, double kI, double kD) {
    m_config.getPID(m_slot).ifPresent(simplePidController -> {
      simplePidController.setP(kP);
      simplePidController.setI(kI);
      simplePidController.setD(kD);
    });
    m_pid.ifPresent(simplePidController -> {
      simplePidController.setP(kP);
      simplePidController.setI(kI);
      simplePidController.setD(kD);
    });
    writeSparkPID(kP, kI, kD, m_closedLoopSlot);
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setFeedback(kP, kI, kD);
      }
    });
  }

  @Override
  public void setKs(double kS) {
    m_config.getSimpleFeedforward(m_slot).ifPresent(simpleMotorFeedforward -> {
      simpleMotorFeedforward.setKs(kS);
    });
    m_config.getArmFeedforward(m_slot).ifPresent(armFeedforward -> {
      armFeedforward.setKs(kS);
    });
    m_config.getElevatorFeedforward(m_slot).ifPresent(elevatorFeedforward -> {
      elevatorFeedforward.setKs(kS);
    });
    m_sparkBaseConfig.closedLoop.feedForward.kS(kS, m_closedLoopSlot);
    // Send only the feedforward config, which holds the gains.
    boolean applied = configureSpark(m_sparkBaseConfig.closedLoop.feedForward);
    m_feedforwardNotAppliedAlert.setText(getName() + " " + "kS of " + kS + " was not applied.");
    m_feedforwardNotAppliedAlert.set(!applied);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setKs(kS);
      }
    });
  }

  @Override
  public void setKv(double kV) {
    m_config.getSimpleFeedforward(m_slot).ifPresent(simpleMotorFeedforward -> {
      simpleMotorFeedforward.setKv(kV);
    });
    m_config.getArmFeedforward(m_slot).ifPresent(armFeedforward -> {
      armFeedforward.setKv(kV);
    });
    m_config.getElevatorFeedforward(m_slot).ifPresent(elevatorFeedforward -> {
      elevatorFeedforward.setKv(kV);
    });
    m_sparkBaseConfig.closedLoop.feedForward.kV(kV / RotationsPerSecond.of(m_mechanismToFeedbackSensorRatio).in(RPM) / (m_config.getLinearClosedLoopControllerUse() ? m_config.convertToMechanism(MetersPerSecond.of(1)).in(RotationsPerSecond) : 1.0), m_closedLoopSlot);
    // Send only the feedforward config, which holds the gains.
    boolean applied = configureSpark(m_sparkBaseConfig.closedLoop.feedForward);
    m_feedforwardNotAppliedAlert.setText(getName() + " " + "kV of " + kV + " was not applied.");
    m_feedforwardNotAppliedAlert.set(!applied);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setKv(kV);
      }
    });
  }

  @Override
  public void setKa(double kA) {
    m_config.getSimpleFeedforward(m_slot).ifPresent(simpleMotorFeedforward -> {
      simpleMotorFeedforward.setKa(kA);
    });
    m_config.getArmFeedforward(m_slot).ifPresent(armFeedforward -> {
      armFeedforward.setKa(kA);
    });
    m_config.getElevatorFeedforward(m_slot).ifPresent(elevatorFeedforward -> {
      elevatorFeedforward.setKa(kA);
    });
    m_sparkBaseConfig.closedLoop.feedForward.kA(kA / RotationsPerSecond.of(m_mechanismToFeedbackSensorRatio).in(RPM) / (m_config.getLinearClosedLoopControllerUse() ? m_config.convertToMechanism(MetersPerSecondPerSecond.of(1)).in(RotationsPerSecondPerSecond) : 1.0), m_closedLoopSlot);
    // Send only the feedforward config, which holds the gains.
    boolean applied = configureSpark(m_sparkBaseConfig.closedLoop.feedForward);
    m_feedforwardNotAppliedAlert.setText(getName() + " " + "kA of " + kA + " was not applied.");
    m_feedforwardNotAppliedAlert.set(!applied);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setKa(kA);
      }
    });
  }

  @Override
  public void setKg(double kG) {
    m_config.getArmFeedforward(m_slot).ifPresent(armFeedforward -> {
      armFeedforward.setKg(kG);
    });
    m_config.getElevatorFeedforward(m_slot).ifPresent(elevatorFeedforward -> {
      elevatorFeedforward.setKg(kG);
    });
    if (m_config.getArmFeedforward(m_slot).isEmpty()) {
      m_sparkBaseConfig.closedLoop.feedForward.kG(kG, m_closedLoopSlot);
    } else {
      // kCos is 0 in simulation; see applyConfig.
      m_sparkBaseConfig.closedLoop.feedForward.kCos(RobotBase.isSimulation() ? 0 : kG, m_closedLoopSlot).kCosRatio(1.0 / m_mechanismToFeedbackSensorRatio, m_closedLoopSlot);
    }
    // Send only the feedforward config, which holds the gains.
    boolean applied = configureSpark(m_sparkBaseConfig.closedLoop.feedForward);
    m_feedforwardNotAppliedAlert.setText(getName() + " " + "kG of " + kG + " was not applied.");
    m_feedforwardNotAppliedAlert.set(!applied);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setKg(kG);
      }
    });
  }

  @Override
  public void setFeedforward(double kS, double kV, double kA, double kG) {
    m_config.getSimpleFeedforward(m_slot).ifPresent(simpleMotorFeedforward -> {
      simpleMotorFeedforward.setKs(kS);
      simpleMotorFeedforward.setKv(kV);
      simpleMotorFeedforward.setKa(kA);
    });
    m_config.getArmFeedforward(m_slot).ifPresent(armFeedforward -> {
      armFeedforward.setKs(kS);
      armFeedforward.setKv(kV);
      armFeedforward.setKa(kA);
      armFeedforward.setKg(kG);
      // kCos is 0 in simulation; see applyConfig.
      m_sparkBaseConfig.closedLoop.feedForward.kCos(RobotBase.isSimulation() ? 0 : kG, m_closedLoopSlot).kCosRatio(1.0 / m_mechanismToFeedbackSensorRatio, m_closedLoopSlot);
    });
    m_config.getElevatorFeedforward(m_slot).ifPresent(elevatorFeedforward -> {
      elevatorFeedforward.setKs(kS);
      elevatorFeedforward.setKv(kV);
      elevatorFeedforward.setKa(kA);
      elevatorFeedforward.setKg(kG);
      m_sparkBaseConfig.closedLoop.feedForward.kG(kG, m_closedLoopSlot);
    });
    writeSparkFeedforward(kS, kV, kA, m_closedLoopSlot);
    // Send only the feedforward config, which holds the gains.
    boolean applied = configureSpark(m_sparkBaseConfig.closedLoop.feedForward);
    m_feedforwardNotAppliedAlert.setText(getName() + " " + "feedforward gains" + " was not applied.");
    m_feedforwardNotAppliedAlert.set(!applied);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setFeedforward(kS, kV, kA, kG);
      }
    });
  }

  @Override
  public void setStatorCurrentLimit(Current currentLimit) {
    m_config.withStatorCurrentLimit(currentLimit);
    m_sparkBaseConfig.smartCurrentLimit((int) currentLimit.in(Amps));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setStatorCurrentLimit(currentLimit);
      }
    });
  }

  @Deprecated
  /// Unsupported.
  public void setSupplyCurrentLimit(Current currentLimit) {
    //    m_looseFollowers.ifPresent(smcs -> {for(var f :
    //    smcs){f.setSupplyCurrentLimit(currentLimit);}});
  }

  @Override
  public void setClosedLoopRampRate(Time rampRate) {
    m_config.withClosedLoopRampRate(rampRate);
    m_sparkBaseConfig.closedLoopRampRate(rampRate.in(Seconds));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setClosedLoopRampRate(rampRate);
      }
    });
  }

  @Override
  public void setOpenLoopRampRate(Time rampRate) {
    m_config.withOpenLoopRampRate(rampRate);
    m_sparkBaseConfig.openLoopRampRate(rampRate.in(Seconds));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setOpenLoopRampRate(rampRate);
      }
    });
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if a lower limit is configured and it is
   *                                                    greater than or equal to the new upper
   *                                                    limit.
   */
  @Override
  public void setMeasurementUpperLimit(Distance upperLimit) {
    if (m_config.getMechanismCircumference().isPresent() && m_config.getMechanismLowerLimit().isPresent()) {
      m_config.withSoftLimits(m_config.convertFromMechanism(m_config.getMechanismLowerLimit().get()), upperLimit);
      m_sparkBaseConfig.softLimit.forwardSoftLimit(m_config.convertToMechanism(upperLimit).times(m_mechanismToFeedbackSensorRatio).in(Rotations));
      m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
      m_looseFollowers.ifPresent(smcs -> {
        for (var f : smcs) {
          f.setMeasurementUpperLimit(upperLimit);
        }
      });
    }
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if an upper limit is configured and the new
   *                                                    lower limit is greater than or equal to it.
   */
  @Override
  public void setMeasurementLowerLimit(Distance lowerLimit) {
    if (m_config.getMechanismCircumference().isPresent() && m_config.getMechanismUpperLimit().isPresent()) {
      m_config.withSoftLimits(lowerLimit, m_config.convertFromMechanism(m_config.getMechanismUpperLimit().get()));
      m_sparkBaseConfig.softLimit.reverseSoftLimit(m_config.convertToMechanism(lowerLimit).times(m_mechanismToFeedbackSensorRatio).in(Rotations));
      m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
      m_looseFollowers.ifPresent(smcs -> {
        for (var f : smcs) {
          f.setMeasurementLowerLimit(lowerLimit);
        }
      });
    }
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if a lower limit is configured and it is
   *                                                    greater than or equal to the new upper
   *                                                    limit.
   */
  @Override
  public void setMechanismUpperLimit(Angle upperLimit) {
    m_config.getMechanismLowerLimit().ifPresent(lowerLimit -> {
      m_config.withSoftLimits(lowerLimit, upperLimit);
    });
    m_sparkBaseConfig.softLimit.forwardSoftLimit(upperLimit.times(m_mechanismToFeedbackSensorRatio).in(Rotations));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMechanismUpperLimit(upperLimit);
      }
    });
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if an upper limit is configured and the new
   *                                                    lower limit is greater than or equal to it.
   */
  @Override
  public void setMechanismLowerLimit(Angle lowerLimit) {
    m_config.getMechanismUpperLimit().ifPresent(upperLimit -> {
      m_config.withSoftLimits(lowerLimit, upperLimit);
    });
    m_sparkBaseConfig.softLimit.reverseSoftLimit(lowerLimit.times(m_mechanismToFeedbackSensorRatio).in(Rotations));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMechanismLowerLimit(lowerLimit);
      }
    });
  }

  /**
   * {@inheritDoc}
   *
   * @throws SmartMotorControllerConfigurationException if both limits are non-null and the lower
   *                                                    limit is greater than or equal to the upper
   *                                                    limit.
   */
  @Override
  public void setMechanismLimits(Angle lower, Angle upper) {
    m_config.withSoftLimits(lower, upper);
    m_sparkBaseConfig.softLimit.reverseSoftLimit(lower.times(m_mechanismToFeedbackSensorRatio).in(Rotations)).forwardSoftLimit(upper.times(m_mechanismToFeedbackSensorRatio).in(Rotations));
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMechanismLimits(lower, upper);
      }
    });
  }

  @Override
  public void setMechanismLimitsEnabled(boolean enabled) {
    m_sparkBaseConfig.softLimit.forwardSoftLimitEnabled(enabled).reverseSoftLimitEnabled(enabled);
    m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, RobotState.isEnabled() ? PersistMode.kNoPersistParameters : PersistMode.kPersistParameters);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMechanismLimitsEnabled(enabled);
      }
    });
  }

  @Override
  public void setMechanismGearing(MechanismGearing gearing) {
    m_config.withGearing(gearing);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMechanismGearing(gearing);
      }
    });
  }

  @Override
  public void setMechanismCircumference(Distance circumference) {
    m_config.withMechanismCircumference(circumference);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setMechanismCircumference(circumference);
      }
    });
  }

  /**
   * Convert generic slot into spark specific slot.
   *
   * @param slot {@link ClosedLoopControllerSlot} to convert
   * @return spark specific slot {@link ClosedLoopSlot}
   * @throws IllegalArgumentException if the slot is not one of SLOT_0 through SLOT_3.
   */
  private ClosedLoopSlot getSparkClosedLoopSlot(ClosedLoopControllerSlot slot) {
    switch (slot) {
      case SLOT_0:
        return ClosedLoopSlot.kSlot0;
      case SLOT_1:
        return ClosedLoopSlot.kSlot1;
      case SLOT_2:
        return ClosedLoopSlot.kSlot2;
      case SLOT_3:
        return ClosedLoopSlot.kSlot3;
      default:
        throw new IllegalArgumentException("Invalid slot: " + slot);
    }
  }

  @Override
  public void setClosedLoopSlot(ClosedLoopControllerSlot slot) {
    m_slot = slot;
    m_closedLoopSlot = getSparkClosedLoopSlot(slot);
    m_looseFollowers.ifPresent(smcs -> {
      for (var f : smcs) {
        f.setClosedLoopSlot(slot);
      }
    });
  }

  @Override
  public Temperature getTemperature() {
    return Celsius.of(m_spark.getMotorTemperature().get());
  }

  @Override
  public SmartMotorControllerConfig<?> getConfig() {
    return m_config;
  }

  @Override
  public Object getMotorController() {
    return m_spark;
  }

  @Override
  public Object getMotorControllerConfig() {
    return m_sparkBaseConfig;
  }

  @Override
  public Pair<Optional<List<BooleanTelemetryField>>, Optional<List<DoubleTelemetryField>>> getUnsupportedTelemetryFields() {
    return Pair.of(Optional.empty(), Optional.of(List.of(DoubleTelemetryField.SupplyCurrent, DoubleTelemetryField.SupplyCurrentLimit)));
  }

}
