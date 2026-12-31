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
import com.revrobotics.sim.REVPlant;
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
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.Supplier;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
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
  /** DC Motor Sim. */
  private Optional<DCMotorSim> m_dcMotorSim = Optional.empty();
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
  /** Alert shown in simulation when the detached encoder is read, as REVLib does not simulate it. */
  private Alert m_detachedEncoderNotSimulatedAlert;
  /** Alert shown when the external encoder's zero offset is not moved, as it could not be read. */
  private Alert m_zeroOffsetNotReadAlert;
  /** Alert shown when applying a config changes the starting position, which moves the encoders to it. */
  private Alert m_startingPositionChangedAlert;
  /** Starting position the encoders were last moved to, so applying the same config again keeps where they are. */
  private Optional<Angle> m_appliedStartingPosition = Optional.empty();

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
      m_sparkBaseConfig = new SparkMaxConfig();
      if (config.getVendorConfig().isPresent()) {
        var genCfg = config.getVendorConfig().get();
        if (!(genCfg instanceof SparkMaxConfig)) {
          throw new SmartMotorControllerConfigurationException("SparkMaxConfig is the only acceptable vendor config for SparkMax controllers.", "SparkMaxConfig not found.", ".withVendorConfig(new SparkMaxConfig())");
        }
        ((SparkMaxConfig) m_sparkBaseConfig).apply((SparkMaxConfig) genCfg);
      }
      m_closedLoopConfig = new SparkMaxConfig();
      m_feedforwardConfig = new SparkMaxConfig();
    } else if (controller instanceof SparkFlex) {
      m_sparkBaseConfig = new SparkFlexConfig();
      if (config.getVendorConfig().isPresent()) {
        var genCfg = config.getVendorConfig().get();
        if (!(genCfg instanceof SparkFlexConfig)) {
          throw new SmartMotorControllerConfigurationException("SparkFlexConfig is the only acceptable vendor config for SparkFlex controllers.", "SparkFlexConfig not found.", ".withVendorConfig(new SparkFlexConfig())");
        }
        ((SparkFlexConfig) m_sparkBaseConfig).apply((SparkFlexConfig) genCfg);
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
    m_detachedEncoderNotSimulatedAlert = new Alert("YAMS", buildAlertId("Spark", m_spark.getDeviceId(), "DetachedEncoderNotSimulated"), getName() + " detached encoder is not simulated by REVLib. Its position is from the motor's encoder.", Level.MEDIUM);
    m_zeroOffsetNotReadAlert = new Alert("YAMS", buildAlertId("Spark", m_spark.getDeviceId(), "ZeroOffsetNotRead"), getName() + " external encoder could not be read, so its zero offset was not changed. Set the position again.", Level.HIGH);
    m_startingPositionChangedAlert = new Alert("YAMS", buildAlertId("Spark", m_spark.getDeviceId(), "StartingPositionChanged"), getName() + " starting position was changed by applying a config, so its encoders were moved to it.", Level.MEDIUM);
    m_sparkRelativeEncoder = controller.getEncoder();
    setupSimulation();
    try {
      applyConfig(config);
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
    setupSimulation(true);
  }

  /**
   * Set up the simulation, once, and move it to the starting position.
   *
   * @param seedStartingPosition Move the simulated mechanism and encoders to the starting position.
   */
  private void setupSimulation(boolean seedStartingPosition) {
    if (RobotBase.isSimulation()) {
      var setupRan = sparkSim.isPresent();
      if (!setupRan) {
        // BatterySim works out the robot's input voltage, from every motor controller. REVLib's simulated
        // battery would replace it with one that has only the SPARKs' current.
        REVSim.autoWriteRobotControllerVoltage(false);
        sparkSim = Optional.of(new SparkSim(m_spark, m_motor));
        // YAMS's mechanism simulation moves the motor, not one of REVLib's plants, and the SPARK heats
        // up from its current, so its own over-temperature fault can trip.
        sparkSim.get().setPlant(REVPlant.none());
        sparkSim.get().setTemperatureSimEnabled(true);
        m_dcMotorSim = Optional.of(new DCMotorSim(Models.angularPositionFromPhysicalConstants(m_motor, m_config.getMOI(), m_config.getGearing().getMechanismToRotorRatio()), m_motor));
        setSimSupplier(new DCMotorSimSupplier(m_dcMotorSim.get(), this));
        m_defaultMomentOfInertiaAlert.set(!m_config.isMomentOfInertiaConfigured());
      }
      // Move the simulated motor's shaft, which the SPARK's encoder follows. A simulated SPARK loses an
      // encoder position set before its firmware first runs (REVLib 2027.0.0-beta-1). The external
      // encoders start there too, so seeding from them before the first simIterate() reads it.
      m_config.getStartingPosition().filter(startingPos -> seedStartingPosition).ifPresent(startingPos -> {
        m_simSupplier.ifPresent(sim -> sim.setMechanismPosition(startingPos));
        sparkSim.get().iterate(RPM.zero(), startingPos.times(m_config.getGearing().getMechanismToRotorRatio()));
        final double externalEncoderRotations = startingPos.times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getMechanismToRotorRatio()).in(Rotations);
        m_sparkAbsoluteEncoderSim.ifPresent(absoluteEncoderSim -> absoluteEncoderSim.setPosition(externalEncoderRotations));
        m_sparkMaxAlternateEncoderSim.ifPresent(alternateEncoderSim -> alternateEncoderSim.setPosition(externalEncoderRotations));
        m_sparkFlexExternalEncoderSim.ifPresent(externalEncoderSim -> externalEncoderSim.setPosition(externalEncoderRotations));
      });
    }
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
    final Optional<Double> absoluteRotations;
    if (m_sparkAbsoluteEncoder.isPresent()) {
      absoluteRotations = Optional.of(m_sparkAbsoluteEncoder.get().getPosition().get());
    } else {
      m_detachedEncoderNotSimulatedAlert.set(RobotBase.isSimulation() && m_detachedEncoder.isPresent());
      // REVLib does not simulate detached encoders, so in simulation the motor's encoder is used instead.
      absoluteRotations = m_detachedEncoder.map(detachedEncoder -> RobotBase.isSimulation()
                                                                   ? getRelativeMechanismPosition().times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getMechanismToRotorRatio()).in(Rotations)
                                                                   : detachedEncoder.getAngle().get());
    }
    // REVLib does not wrap a simulated absolute encoder, and does not simulate detached encoders:
    // report their simulated angles in the range the encoder reports, the continuous wrapping's or
    // [0, 1) rotations.
    return absoluteRotations.map(rotations -> Rotations.of(RobotBase.isSimulation()
                                                           ? MathUtil.inputModulus(rotations, m_config.getWrappingMin().orElse(Rotations.zero()).in(Rotations), m_config.getWrappingMax().orElse(Rotations.of(1)).in(Rotations))
                                                           : rotations));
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
                                                    ? getRelativeMechanismVelocity().times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getMechanismToRotorRatio())
                                                    : RPM.of(detachedEncoder.getVelocity().get()));
  }

  @Override
  public void seedRelativeEncoder() {
    // The simulated motor's encoder follows the shaft, which setupSimulation() and simIterate() move
    // with the mechanism simulation. Setting its position too would move it twice.
    if (sparkSim.isPresent()) {
      return;
    }
    getExternalEncoderSensorPosition().ifPresent(externalEncoderAngle -> {
      var relativeRotFromAbsRot = externalEncoderAngle.times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getRotorToMechanismRatio() * m_config.getGearing().getMechanismToRotorRatio()).in(Rotations);
      m_sparkRelativeEncoder.setPosition(relativeRotFromAbsRot);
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
      m_simSupplier.ifPresent(mSimSupplier -> {
        // The SPARK's firmware closes its loop every millisecond on WPILib's simulation clock by itself.
        // iterate() expects the motor's shaft; the external encoders are moved here.
        final double busVolts = mSimSupplier.getMechanismSupplyVoltage().in(Volts);
        final double mechanismToRotorRatio = m_config.getGearing().getMechanismToRotorRatio();
        sparkSim.ifPresent(sim -> {
          sim.setBusVoltage(busVolts);
          sim.iterate(mSimSupplier.getMechanismVelocity().times(mechanismToRotorRatio), mSimSupplier.getMechanismPosition().times(mechanismToRotorRatio));
        });
        final double mechanismToExternalEncoderRatio = m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getMechanismToRotorRatio();
        final double externalEncoderRotations = mSimSupplier.getMechanismPosition().times(mechanismToExternalEncoderRatio).in(Rotations);
        final double externalEncoderRPM = mSimSupplier.getMechanismVelocity().times(mechanismToExternalEncoderRatio).in(RPM);
        m_sparkAbsoluteEncoderSim.ifPresent(absoluteEncoderSim -> {
          absoluteEncoderSim.setPosition(externalEncoderRotations);
          absoluteEncoderSim.setVelocity(externalEncoderRPM);
        });
        m_sparkMaxAlternateEncoderSim.ifPresent(alternateEncoderSim -> {
          alternateEncoderSim.setPosition(externalEncoderRotations);
          alternateEncoderSim.setVelocity(externalEncoderRPM);
        });
        m_sparkFlexExternalEncoderSim.ifPresent(externalEncoderSim -> {
          externalEncoderSim.setPosition(externalEncoderRotations);
          externalEncoderSim.setVelocity(externalEncoderRPM);
        });
      });
    }
    super.simIterate();
  }

  /**
   * Hold an arm's position setpoint for one simulation period with the gravity feedforward the SPARK's
   * kCos would add on the robot. Only for a plain position setpoint; the simulated MAXMotion profile
   * adds the gravity itself.
   */
  private void iterateSimulatedArmGravity() {
    final boolean simulatingMaxMotion = m_trapezoidProfile.isPresent() && !m_config.getVelocityTrapezoidalProfileInUse();
    if (!RobotBase.isSimulation() || m_config.getArmFeedforward(m_slot).isEmpty() || setpointPosition.isEmpty() || simulatingMaxMotion || m_expoProfile.isPresent() || usesSystemCoreController()) {
      return;
    }
    final Angle setpoint = setpointPosition.get();
    // kG times the cosine of the arm's angle, which the SPARK's kCos adds on the robot.
    final double gravityVolts = m_config.getArmFeedforward(m_slot).get().getKg() * Math.cos(getMechanismPosition().in(Radians));
    useVelocityGains(false);
    configureSpark(() -> m_sparkPidController.setSetpoint(setpoint.times(m_mechanismToFeedbackSensorRatio).in(Rotations), m_positionControlType, m_closedLoopSlot, gravityVolts, ArbFFUnits.kVoltage));
  }

  /**
   * Follow the trapezoidal profile to the position setpoint for one simulation period, as MAXMotion
   * would: send the SPARK the next point of the profile with position control, and the part of the
   * feedforward that position control leaves out as an arbitrary feedforward. The SPARK applies kS
   * and kG itself in position control, but not kV or kA, which MAXMotion would apply from its
   * profile, nor an arm's kCos in simulation.
   */
  private void iterateSimulatedMaxMotionPosition() {
    if (!(RobotBase.isSimulation() && m_trapezoidProfile.isPresent() && !m_config.getVelocityTrapezoidalProfileInUse() && m_expoProfile.isEmpty() && !usesSystemCoreController()) || setpointPosition.isEmpty()) {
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
    final Constraints profile = m_config.getLinearClosedLoopControllerUse()
                                ? new Constraints(m_config.convertToMechanism(MetersPerSecond.of(constraints.maxVelocity)).in(RotationsPerSecond),
                                                  m_config.convertToMechanism(MetersPerSecondPerSecond.of(constraints.maxAcceleration)).in(RotationsPerSecondPerSecond))
                                : m_trapezoidProfile.get();
    final var sample = TrapezoidProfile.generate(profile, state, new TrapezoidProfile.State(goal.in(Rotations), 0)).sampleAt(m_config.getSimulationPeriod().in(Seconds));
    final TrapezoidProfile.State next = new TrapezoidProfile.State(sample.position, sample.velocity);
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
    final double gravityVolts = m_config.getArmFeedforward(m_slot).map(ff -> ff.getKg() * Math.cos(getMechanismPosition().in(Radians))).orElse(0.0);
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
    final double externalEncoderRotations = angle.times(m_config.getExternalEncoderGearing().orElse(MechanismGearing.kOne).getMechanismToRotorRatio()).in(Rotations);
    // The simulated encoders follow the mechanism simulation, moved below.
    if (RobotBase.isReal()) {
      if (m_sparkAbsoluteEncoder.isPresent()) {
        // Move the zero offset on the SPARK so the encoder reads the angle where it is now.
        var absoluteEncoderConfig = m_spark instanceof SparkMax sparkMax ? sparkMax.configAccessor.absoluteEncoder : ((SparkFlex) m_spark).configAccessor.absoluteEncoder;
        var position = m_sparkAbsoluteEncoder.get().getPosition();
        var change = (position.get() - externalEncoderRotations) * (m_config.getExternalEncoderInverted().orElse(false) ? -1 : 1);
        var zeroOffset = absoluteEncoderConfig.getZeroOffset();
        // The zero offset can only be moved from the one the SPARK has.
        if (m_spark.getLastError() == REVLibError.kOk && position.isValid()) {
          m_sparkBaseConfig.absoluteEncoder.zeroOffset(MathUtil.inputModulus(zeroOffset + change, 0, 1) % 1);
          // Send the new zero offset to the SPARK; without this it only lives in the local config.
          m_spark.configureAsync(m_sparkBaseConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
          m_zeroOffsetNotReadAlert.set(false);
        } else {
          m_zeroOffsetNotReadAlert.set(true);
        }
      }
      m_sparkQuadratureEncoder.ifPresent(quadratureEncoder -> quadratureEncoder.setPosition(externalEncoderRotations));
      m_detachedEncoder.ifPresent(detachedEncoder -> {
        // Move the zero offset so the encoder reads the angle where it is now.
        var position = detachedEncoder.getAngle();
        // REVLib takes the zero offset as if the encoder were not inverted, so an inverted encoder
        // moves it the other way.
        var change = (position.get() - externalEncoderRotations) * (m_config.getExternalEncoderInverted().orElse(false) ? -1 : 1);
        if (position.isValid()) {
          final double zeroOffset = MathUtil.inputModulus(detachedEncoder.detachedEncoderAccessor.getDutyCycleOffset() + change, 0, 1) % 1;
          detachedEncoder.configure(new DetachedEncoderConfig().dutyCycleOffset(zeroOffset), ResetMode.kNoResetSafeParameters);
          m_zeroOffsetNotReadAlert.set(false);
        } else {
          m_zeroOffsetNotReadAlert.set(true);
        }
      });
    }
    m_simSupplier.ifPresent(simSupplier -> simSupplier.setMechanismPosition(angle));
    var rotor = angle.times(m_config.getGearing().getMechanismToRotorRatio());
    if (sparkSim.isPresent()) {
      // The encoder follows the simulated motor's shaft. Setting its position too would move it twice.
      sparkSim.get().iterate(m_simSupplier.get().getMechanismVelocity().times(m_config.getGearing().getMechanismToRotorRatio()), rotor);
    } else {
      m_sparkRelativeEncoder.setPosition(rotor.in(Rotations));
    }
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
    final boolean simulatingMaxMotion = RobotBase.isSimulation() && m_trapezoidProfile.isPresent() && !m_config.getVelocityTrapezoidalProfileInUse();
    if (m_expoProfile.isEmpty() && !usesSystemCoreController() && angle != null && !simulatingMaxMotion) {
      useVelocityGains(false);
      // The SPARK wraps the setpoint over the continuous wrapping range itself.
      configureSpark(() -> m_sparkPidController.setSetpoint(angle.times(m_mechanismToFeedbackSensorRatio).in(Rotations), m_positionControlType, m_closedLoopSlot));
      // The setpoint above has no gravity feedforward, which an arm needs in simulation.
      iterateSimulatedArmGravity();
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
   * @throws UnsupportedOperationException in simulation, if the SPARK would run its closed loop on a
   *                                       detached encoder, which REVLib does not simulate in Java.
   */
  @Override
  public boolean applyConfig(SmartMotorControllerConfig<?> config) {
    m_config = config;
    config.resetValidationCheck();
    m_systemCoreClosedLoopAlert.ifPresent(alert -> alert.set(false));
    // Applying the same starting position again keeps where the encoders are, so a mechanism that moved
    // its simulation, or re-applies a config, is not sent back to the start. A different one moves them.
    final Optional<Angle> startingPosition = config.getStartingPosition();
    final boolean startingPositionChanged = startingPosition.isPresent() && !(m_appliedStartingPosition.isPresent() && m_appliedStartingPosition.get().isNear(startingPosition.get(), Rotations.of(1e-9)));
    m_startingPositionChangedAlert.set(startingPositionChanged && m_appliedStartingPosition.isPresent());
    m_appliedStartingPosition = startingPosition;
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
      m_expoProfile = Optional.of(expProfile);
    });
    m_config.getTrapezoidProfile().ifPresent(trapProfile -> {
      m_trapezoidProfile = Optional.of(trapProfile);
      m_sparkBaseConfig.closedLoop.maxMotion.positionMode(MAXMotionPositionMode.kMAXMotionTrapezoidal);
      if (m_config.getLinearClosedLoopControllerUse()) {
        m_sparkBaseConfig.closedLoop.maxMotion.cruiseVelocity(m_config.convertToMechanism(MetersPerSecond.of(trapProfile.maxVelocity)).times(m_mechanismToFeedbackSensorRatio).in(RPM)).maxAcceleration(m_config.convertToMechanism(MetersPerSecondPerSecond.of(trapProfile.maxAcceleration)).times(m_mechanismToFeedbackSensorRatio).in(
            RPM.per(Second)));
      } else {
        m_sparkBaseConfig.closedLoop.maxMotion.cruiseVelocity(RotationsPerSecond.of(trapProfile.maxVelocity * m_mechanismToFeedbackSensorRatio).in(RPM)).maxAcceleration(RotationsPerSecondPerSecond.of(trapProfile.maxAcceleration * m_mechanismToFeedbackSensorRatio).in(RPM.per(Second)));
      }
      m_positionControlType = ControlType.kMAXMotionPositionControl;
      m_velocityControlType = ControlType.kMAXMotionVelocityControl;
      if (RobotBase.isSimulation() && !m_config.getVelocityTrapezoidalProfileInUse() && m_expoProfile.isEmpty() && !usesSystemCoreController()) {
        // REVLib's MAXMotion simulation does not follow the profile (REVLib 2027.0.0-alpha-7): it
        // passes the cruise velocity and the setpoint. In simulation, simIterate() runs the profile
        // and the SPARK holds each point of it with position control instead.
        m_positionControlType = ControlType.kPosition;
      }
    });

    // Handle closed loop controller thread
    teardownClosedLoopController();
    if (m_expoProfile.isPresent() || usesSystemCoreController()) {
      iterateClosedLoopController();
      setupClosedLoopController();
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
    // Setup starting position. The simulated motor's encoder follows the shaft, which setupSimulation()
    // moves.
    if (startingPositionChanged && RobotBase.isReal()) {
      m_sparkRelativeEncoder.setPosition(startingPosition.get().times(mechToRotorRatio).in(Rotations));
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
      // The config's zero offset is what the encoder reads at zero, inversion included. REVLib takes it as if the
      // encoder were not inverted, in [0, 1) rotations. Only the value sent to the device changes sign.
      final Optional<Double> deviceZeroOffset = config.getExternalEncoderZeroOffset().map(offset -> {
        final double rotations = offset.times(mechToEncoder).in(Rotations) * (config.getExternalEncoderInverted().orElse(false) ? -1 : 1);
        return rotations - Math.floor(rotations);
      });
      if (externalEncoder instanceof SparkAbsoluteEncoder) {
        m_sparkAbsoluteEncoder = Optional.of((SparkAbsoluteEncoder) externalEncoder);
        var absEncoder = ((SparkAbsoluteEncoder) externalEncoder);

        config.getExternalEncoderInverted().ifPresent(m_sparkBaseConfig.absoluteEncoder::inverted);

        // Set the absolute encoder as the primary feedback sensor for closed loop control.
        if (useExternalEncoder) {
          m_sparkBaseConfig.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder);
        }

        // Offsets correct a real encoder; the simulated one already reads the mechanism's angle.
        if (RobotBase.isReal()) {
          deviceZeroOffset.ifPresent(m_sparkBaseConfig.absoluteEncoder::zeroOffset);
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
        // one follows the mechanism simulation. The same starting position applied again keeps its count.
        if (RobotBase.isReal() && (startingPositionChanged || startingPosition.isEmpty())) {
          m_sparkQuadratureEncoder.get().setPosition(startingPosition.orElse(Rotations.zero()).times(mechToEncoder).in(Rotations));
        }
      } else if (externalEncoder instanceof DetachedEncoder detachedEncoder) {
        // An absolute encoder the SPARK reads over CAN.
        m_detachedEncoder = Optional.of(detachedEncoder);
        final DetachedEncoderConfig detachedEncoderConfig = new DetachedEncoderConfig();
        config.getExternalEncoderInverted().ifPresent(detachedEncoderConfig::inverted);
        if (RobotBase.isReal()) {
          // Offsets correct a real encoder; the simulated one already reads the mechanism's angle.
          detachedEncoderConfig.dutyCycleOffset(deviceZeroOffset.orElse(0.0));
        }
        // The detached encoder reads the wrapping range: [0, 1), or [-0.5, 0.5) zero centered.
        final boolean zeroCentered = config.getWrappingMin().map(min -> min.isNear(Rotations.of(-0.5), Rotations.of(1e-9))).orElse(false);
        if (config.getWrappingMin().isPresent() && !zeroCentered && !config.getWrappingMin().get().isNear(Rotations.zero(), Rotations.of(1e-9))) {
          throw new SmartMotorControllerConfigurationException("SPARK detached encoder reads [-0.5, 0.5) or [0, 1) rotations", "Continuous wrapping could not be applied to the detached encoder", "withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5)) or withContinuousWrapping(Rotations.of(0), Rotations.of(1))");
        }
        // REVLib's range offset shifts [0, 1) by a fraction of a rotation: 0 is zero centered.
        detachedEncoderConfig.dutyCycleRangeOffset(zeroCentered ? 0.0 : 0.5);
        detachedEncoder.configure(detachedEncoderConfig, ResetMode.kNoResetSafeParameters);

        if (useExternalEncoder) {
          // REVLib does not simulate detached encoders in Java, so a simulated SPARK would never see the mechanism
          // move and would keep driving. See https://github.com/Yet-Another-Software-Suite/YAMS/issues/365
          if (RobotBase.isSimulation() && (config.getTrapezoidProfile().isPresent() || Arrays.stream(ClosedLoopControllerSlot.values()).anyMatch(slot -> config.getPID(slot).isPresent())) && config.getMotorControllerMode() == ControlMode.CLOSED_LOOP && m_expoProfile.isEmpty() && !usesSystemCoreController()) {
            throw new UnsupportedOperationException("[ERROR] " + getName() + ": REVLib 2027.0.0-beta-1 cannot simulate a SPARK's closed loop on a detached encoder in Java. Use .withUseExternalFeedbackEncoder(RobotBase.isReal()) until it does. See https://github.com/Yet-Another-Software-Suite/YAMS/issues/365");
          }
          m_sparkBaseConfig.closedLoop.feedbackSensor(FeedbackSensor.kDetachedAbsoluteEncoder, detachedEncoder);
        }
      } else {
        throw new IllegalArgumentException("[ERROR] Unsupported external encoder: " + externalEncoder.getClass().getSimpleName());
      }

      // Start the motor's encoder from an absolute encoder when no starting position is given.
      if (config.getStartingPosition().isEmpty() && (m_sparkAbsoluteEncoder.isPresent() || (m_detachedEncoder.isPresent() && RobotBase.isReal()))) {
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

    setupSimulation(startingPositionChanged);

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

    // MAXMotion has no jerk limit; the SystemCore's closed loop does.
    if (config.getTrapezoidProfile().isPresent() && config.getVelocityTrapezoidalProfileInUse() && !usesSystemCoreController()) {
      throw new SmartMotorControllerConfigurationException("Jerk is not supported by the SPARK's closed loop controller", "Velocity trapezoidal profile could not be applied", "withTrapezoidalProfile(maxVelocity, maxAcceleration)");
    }

    if (config.getClosedLoopControlPeriod().isPresent() && m_expoProfile.isEmpty() && !usesSystemCoreController()) {
      throw new SmartMotorControllerConfigurationException("Closed loop control period is unsupported without Exponential Profiles", "Closed loop control period does not take affect", ".withClosedLoopControlPeriod");
    }

    if (config.getClosedLoopControllerMaximumVoltage().isPresent() && m_expoProfile.isEmpty() && !usesSystemCoreController()) {
      throw new SmartMotorControllerConfigurationException("Closed loop controller maximum voltage is only available for Exponential Profiled " + "closed loop controllers", "Closed loop controller maximum voltage could not be applied",
          "withClosedLoopControllerMaximumVoltage");
    }

    // The cutoff is checked by iterateClosedLoopController(), which only runs with an exponential
    // profile or a SystemCore controller: a trapezoidal profile runs on the SPARK and never reaches it.
    if (config.getTemperatureCutoff().isPresent() && m_expoProfile.isEmpty() && !usesSystemCoreController()) {
      throw new SmartMotorControllerConfigurationException("Temperature cutoff is only available for exponentially profiled or LQR closed loop controllers", "Temperature cutoff could not be applied", "withTemperatureCutoff");
    }

    if (config.getFeedbackSynchronizationThreshold().isPresent() && m_expoProfile.isEmpty() && !usesSystemCoreController()) {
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
    // The motor's own encoder, even when the closed loop runs on an external one. In simulation the two
    // never disagree, and REVLib's SparkSim reports the feedback sensor's velocity.
    return RobotBase.isSimulation()
           ? getMechanismVelocity().times(m_config.getGearing().getMechanismToRotorRatio())
           : RPM.of(m_sparkRelativeEncoder.getVelocity().get());
  }

  @Override
  public Angle getRotorPosition() {
    // The motor's own encoder, even when the closed loop runs on an external one.
    return Rotations.of(m_sparkRelativeEncoder.getPosition().get());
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
    // A velocity profile has no maximum velocity: its constraints are the acceleration and the jerk.
    if (m_trapezoidProfile.isPresent() && !m_config.getVelocityTrapezoidalProfileInUse()) {
      final Constraints constraints = new Constraints(maxVelocity.in(MetersPerSecond), m_config.getTrapezoidProfile().orElseThrow().maxAcceleration);
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfile = Optional.of(constraints);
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
    if (m_trapezoidProfile.isPresent()) {
      final Constraints current = m_config.getTrapezoidProfile().orElseThrow();
      // A velocity profile's constraints are its acceleration, then its jerk.
      final Constraints constraints = m_config.getVelocityTrapezoidalProfileInUse()
          ? new Constraints(maxAcceleration.in(MetersPerSecondPerSecond), current.maxAcceleration)
          : new Constraints(current.maxVelocity, maxAcceleration.in(MetersPerSecondPerSecond));
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfile = Optional.of(constraints);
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
    // A velocity profile has no maximum velocity: its constraints are the acceleration and the jerk.
    if (m_trapezoidProfile.isPresent() && !m_config.getVelocityTrapezoidalProfileInUse()) {
      final Constraints constraints = new Constraints(maxVelocity.in(RotationsPerSecond), m_config.getTrapezoidProfile().orElseThrow().maxAcceleration);
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfile = Optional.of(constraints);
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
    if (m_trapezoidProfile.isPresent()) {
      final Constraints current = m_config.getTrapezoidProfile().orElseThrow();
      // A velocity profile's constraints are its acceleration, then its jerk.
      final Constraints constraints = m_config.getVelocityTrapezoidalProfileInUse()
          ? new Constraints(maxAcceleration.in(RotationsPerSecondPerSecond), current.maxAcceleration)
          : new Constraints(current.maxVelocity, maxAcceleration.in(RotationsPerSecondPerSecond));
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfile = Optional.of(constraints);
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
    // Only a velocity profile has a jerk limit: its constraints are its acceleration, then its jerk.
    if (m_trapezoidProfile.isPresent() && m_config.getVelocityTrapezoidalProfileInUse()) {
      final Constraints constraints = new Constraints(m_config.getTrapezoidProfile().orElseThrow().maxVelocity,
          m_config.getLinearClosedLoopControllerUse()
              ? m_config.convertFromMechanism(maxJerk).in(MetersPerSecondPerSecond.per(Second))
              : maxJerk.in(RotationsPerSecondPerSecond.per(Second)));
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withTrapezoidalProfileConstraints(constraints);
      m_trapezoidProfile = Optional.of(constraints);
    }
    // MAXMotion has no jerk limit, so there is nothing to send the SPARK.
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
    if (m_expoProfile.isPresent() && m_config.getExponentialProfile().isPresent()) {
      var exp = m_config.getExponentialProfile().get();
      // kV and kA are in the profile's units, like its constraints.
      var defaultkV = -exp.A / exp.B;
      var defaultkA = 1.0 / exp.B;
      var defaultMaxInput = exp.maxInput;
      final ExponentialProfile.Constraints constraints = ExponentialProfile.Constraints.fromCharacteristics(maxInput.orElse(Volts.of(defaultMaxInput)).in(Volts), kV.orElse(defaultkV), kA.orElse(defaultkA));
      // Keep the tuned constraints in the config, so tuning the next one keeps this one.
      m_config.withExponentialProfile(constraints);
      m_expoProfile = Optional.of(constraints);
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
