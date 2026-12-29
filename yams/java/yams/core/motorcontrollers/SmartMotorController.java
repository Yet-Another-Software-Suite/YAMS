// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.UUID;
import java.util.concurrent.atomic.AtomicReference;
import org.wpilib.framework.RobotBase;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.ExponentialProfile;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfile.State;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.Notifier;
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
import org.wpilib.util.Pair;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.gearing.MechanismGearing;
import yams.core.math.ADRCController;
import yams.core.math.LQRController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.simulation.BatterySim;
import yams.core.motorcontrollers.simulation.FollowerSimSupplier;
import yams.core.telemetry.SmartMotorControllerTelemetry.BooleanTelemetryField;
import yams.core.telemetry.SmartMotorControllerTelemetry.DoubleTelemetryField;
import yams.core.telemetry.SmartMotorControllerTelemetry;
import yams.core.telemetry.SmartMotorControllerTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Smart motor controller wrapper for motor controllers.
 *
 * <p>This abstract class is not instantiated directly. Instantiate the appropriate vendor wrapper:
 * {@link yams.core.motorcontrollers.local.SparkWrapper} for REV SPARK hardware, or
 * {@code yams.core.motorcontrollers.remote.TalonFXWrapper}/{@code yams.core.motorcontrollers.remote.TalonFXSWrapper} for CTRE hardware. Configure all three via
 * {@link yams.core.motorcontrollers.SmartMotorControllerConfig}.
 *
 * <h2>Example</h2>
 *
 * <pre>{@code
 * SmartMotorControllerConfig config = new SmartMotorControllerConfig()
 *     .withClosedLoopController(0.1,0,0).withFeedforward(new
 * SimpleMotorFeedforward(0.05,0,0)).withStatorCurrentLimit(Amps.of(40)); SmartMotorController motor
 * = new SparkWrapper( new SparkMax(1, MotorType.kBrushless), DCMotor.getNeo(1), config);
 *
 * // Use directly for duty-cycle or voltage control:
 * motor.setDutyCycle(0.5);
 * // Or attach to a mechanism:
 * Arm arm = new Arm(new ArmConfig(motor).withLength(Meters.of(0.5)));
 * }</pre>
 */
public abstract class SmartMotorController {
  /** Telemetry. */
  protected SmartMotorControllerTelemetry telemetry = new SmartMotorControllerTelemetry();

  /** Create the motor controller, subclasses wrap the vendor device. */
  protected SmartMotorController() {}

  /** {@link SmartMotorControllerConfig} for the motor. */
  protected SmartMotorControllerConfig<?> m_config;

  /** {@link ClosedLoopControllerSlot} for the closed loop controller. */
  protected ClosedLoopControllerSlot m_slot = ClosedLoopControllerSlot.SLOT_0;

  /** Exponential profile constraints for the closed loop controller. */
  protected Optional<ExponentialProfile.Constraints> m_expoProfile = Optional.empty();

  /** Exponential profile state for the closed loop controller. */
  protected Optional<ExponentialProfile.State> m_expoState = Optional.empty();

  /** Trapezoidal profile constraints for the closed loop controller. */
  protected Optional<TrapezoidProfile.Constraints> m_trapezoidProfile = Optional.empty();

  /** Trapezoidal profile state for the closed loop controller. */
  protected Optional<TrapezoidProfile.State> m_trapState = Optional.empty();

  /**
   * Mechanism position the closed loop controller last used, unwrapped across the continuous
   * wrapping point.
   */
  protected Optional<Angle> m_lastClosedLoopMechanismPosition = Optional.empty();

  /**
   * Full scale of {@link SmartMotorControllerConfig#withClosedLoopRampRate(Time)}: the ramp rate is
   * the time the output takes to change by this much, as on a Talon.
   */
  private static final double kClosedLoopRampFullScaleVolts = 12.0;

  /**
   * The voltage the closed loop sent last, which the closed loop ramp starts from; empty until it
   * runs, and again whenever it starts over.
   */
  private Optional<Double> m_lastClosedLoopVoltage = Optional.empty();

  /** Simple PID controller for the motor controller. */
  protected Optional<PIDController> m_pid = Optional.empty();

  /** LQR controller for the motor controller. */
  protected Optional<LQRController> m_lqr = Optional.empty();

  /** ADRC controller for the motor controller, when the config selects one. */
  protected Optional<ADRCController> m_adrc = Optional.empty();

  /** Setpoint position */
  protected Optional<Angle> setpointPosition = Optional.empty();

  /** Setpoint velocity. */
  protected Optional<AngularVelocity> setpointVelocity = Optional.empty();

  /**
   * Setpoint feedforward force, applied on top of the velocity setpoint, e.g. from a PathPlanner
   * set-point generator.
   */
  protected Optional<Force> setpointFeedforwardForce = Optional.empty();

  /** Thread of the closed loop controller. */
  protected Notifier m_closedLoopControllerThread = null;

  /**
   * Hooks run on {@link #close()}. Lets command-layer helpers (e.g. live tuning) register their own
   * cleanup without core depending on any command framework types.
   */
  protected final List<Runnable> m_closeHooks = new ArrayList<>();

  /** Whether {@link #setupLiveTuning()} has already set up live tuning. */
  private boolean m_liveTuningSetup = false;

  /** Parent table for telemetry. */
  protected Optional<NetworkTable> parentTable = Optional.empty();

  /** {@link SmartMotorController} telemetry table. */
  protected Optional<NetworkTable> telemetryTable = Optional.empty();

  /** {@link SmartMotorController} tuning table. */
  protected Optional<NetworkTable> tuningTable = Optional.empty();

  /** Config for publishing specific telemetry. */
  protected Optional<SmartMotorControllerTelemetryConfig> telemetryConfig = Optional.empty();

  /** {@link SimSupplier} for the mechanism. */
  protected Optional<SimSupplier> m_simSupplier = Optional.empty();

  /** Loosely coupled followers. */
  protected Optional<SmartMotorController[]> m_looseFollowers = Optional.empty();

  /**
   * Whether this motor controller reads a leader's simulation, such as a mechanism's, which the
   * leader iterates right after it steps. Its own {@link #simIterate()} then does nothing, so it is
   * not iterated twice in a loop.
   */
  protected boolean m_iteratedByLeader = false;

  /**
   * Whether this motor controller's simulation is its mechanism's, set with {@link
   * #setMechanismSimSupplier(SimSupplier)}, which has its loosely coupled followers' motors.
   */
  private boolean m_simulatesMechanism = false;

  /** Running status of the closed loop controller. */
  private boolean m_closedLoopControllerRunning = false;

  /**
   * Alert shown when the closed loop controller is running on the SystemCore. Empty until constructed by
   * the {@link SmartMotorController} implementation once its telemetry name (or a generated
   * fallback identifier) is known.
   */
  protected Optional<Alert> m_systemCoreClosedLoopAlert = Optional.empty();

  /** Battery simulation UUID used when standalone simulation. */
  public final UUID m_batterySimUUID = UUID.randomUUID();

  /**
   * Create a {@link SmartMotorController} wrapper from the provided motor controller object.
   *
   * @param motorController Motor controller object.
   * @param motorSim        {@link DCMotor} which the motor controller is connected too.
   * @param cfg             {@link SmartMotorControllerConfig} for the {@link SmartMotorController}
   * @return {@link SmartMotorController}.
   */
  public static SmartMotorController create(Object motorController, DCMotor motorSim, SmartMotorControllerConfig<?> cfg) {
    return null;
  }

  /**
   * Compare {@link DCMotor}s to identify the given motor.
   *
   * @param a {@link DCMotor} a
   * @param b {@link DCMotor} b
   * @return True if same DC motor.
   */
  public boolean isMotor(DCMotor a, DCMotor b) {
    return a.stallTorque == b.stallTorque && a.stallCurrent == b.stallCurrent && a.freeCurrent == b.freeCurrent && a.freeSpeed == b.freeSpeed && a.Kt == b.Kt && a.Kv == b.Kv && a.nominalVoltage == b.nominalVoltage;
  }

  /**
   * Check config for safe values.
   *
   * @throws SmartMotorControllerConfigurationException if the motor is a single NEO 550 and the
   *                                                    stator current limit is not defined.
   * @throws SmartMotorControllerConfigurationException if the motor is a single NEO 550 and the
   *                                                    stator current limit is above 40A.
   */
  public void checkConfigSafety() {
    if (isMotor(getDCMotor(), DCMotor.getNeo550(1))) {
      if (m_config.getStatorStallCurrentLimit().isEmpty()) {
        throw new SmartMotorControllerConfigurationException("Stator current limit is not defined for NEO550!", "Safety check failed.", "withStatorCurrentLimit(Current)");
      } else if (m_config.getStatorStallCurrentLimit().getAsInt() > 40) {
        throw new SmartMotorControllerConfigurationException("Stator current limit is too high for NEO550!", "Safety check failed.", "withStatorCurrentLimit(Current) where the Current is under 40A");
      }
    }
  }

  /**
   * Get the sim supplier.
   *
   * @return Sim supplier.
   */
  public Optional<SimSupplier> getSimSupplier() {
    return m_simSupplier;
  }

  /**
   * Set the {@link SimSupplier} Mechanism.
   *
   * @param mechanismSupplier Mechanism sim supplier.
   */
  public void setSimSupplier(SimSupplier mechanismSupplier) {
    m_simSupplier = Optional.of(mechanismSupplier);
    m_simulatesMechanism = false;
    m_iteratedByLeader = false;
  }

  /**
   * Get the duty cycle the motors of this motor controller's simulation apply. A mechanism's
   * simulation has its loosely coupled followers' motors too, and each motor controller applies its
   * own output, as its vendor simulation limits it, so this is each one's duty cycle weighted by its
   * share of {@link #getMechanismDCMotor()}'s torque. Otherwise it is the given duty cycle.
   *
   * @param dutyCycle Duty cycle this motor controller applies.
   * @return Duty cycle of every motor in its simulation.
   */
  public double getMechanismDutyCycle(double dutyCycle) {
    return m_simulatesMechanism ? calculateSimDutyCycle(dutyCycle) : dutyCycle;
  }

  /**
   * Weigh a duty cycle this motor controller applies with its loosely coupled followers' own.
   *
   * @param dutyCycle Duty cycle this motor controller applies.
   * @return Duty cycle of every motor in {@link #getMechanismDCMotor()}.
   */
  private double calculateSimDutyCycle(double dutyCycle) {
    if (m_looseFollowers.isEmpty() || m_looseFollowers.get().length == 0) {
      return dutyCycle;
    }
    final double ratio = m_config.getGearing().getMechanismToRotorRatio();
    double totalWeight = getDCMotor().stallTorque;
    double weighted = dutyCycle * totalWeight;
    for (var follower : m_looseFollowers.get()) {
      if (follower.m_simulatesMechanism) {
        // It drives its own mechanism, not this one.
        continue;
      }
      // A motor's torque for a voltage, at this motor's rotor.
      final double weight = follower.getMechanismDCMotor().stallTorque
          * follower.getConfig().getGearing().getMechanismToRotorRatio() / ratio;
      weighted += follower.calculateSimDutyCycle(follower.getDutyCycle()) * weight;
      totalWeight += weight;
    }
    return weighted / totalWeight;
  }

  /**
   * Get the current encoder trapezoidal profile state for the closed loop controller.
   *
   * @return {@link TrapezoidProfile.State} from the encoders.
   * @throws SmartMotorControllerConfigurationException if a trapezoidal profile and a linear closed
   *                                                    loop controller are in use but the mechanism
   *                                                    circumference is not configured.
   */
  protected Optional<TrapezoidProfile.State> getTrapezoidalProfileState() {
    if (m_trapezoidProfile.isEmpty()) {
      return Optional.empty();
    }
    if (m_config.getLinearClosedLoopControllerUse()) {
      return Optional.of(new State(getMeasurementPosition().in(Meters), getMeasurementVelocity().in(MetersPerSecond)));
    }
    return Optional.of(new State(getMechanismPosition().in(Rotations), getMechanismVelocity().in(RotationsPerSecond)));
  }

  /**
   * Get the current encoder exponential profile state for the closed loop controller.
   *
   * @return {@link ExponentialProfile.State} from the encoders.
   * @throws SmartMotorControllerConfigurationException if an exponential profile and a linear
   *                                                    closed loop controller are in use but the
   *                                                    mechanism circumference is not configured.
   */
  protected Optional<ExponentialProfile.State> getExponentialProfileState() {
    if (m_expoProfile.isEmpty()) {
      return Optional.empty();
    }
    if (m_config.getLinearClosedLoopControllerUse()) {
      return Optional.of(new ExponentialProfile.State(getMeasurementPosition().in(Meters), getMeasurementVelocity().in(MetersPerSecond)));
    }
    return Optional.of(new ExponentialProfile.State(getMechanismPosition().in(Rotations), getMechanismVelocity().in(RotationsPerSecond)));
  }

  /**
   * Get how far behind the mechanism the measured velocity is, from how the motor controller filters
   * it, as WPILib's SysId works it out for its presets. Feedback gains worked out for the closed loop
   * depend on it. In simulation, the simulation period, since the simulated sensor is updated once a
   * period.
   *
   * @return The delay, or empty if it is not known for this motor controller.
   */
  public Optional<Time> getVelocityMeasurementDelay() {
    return RobotBase.isSimulation() ? Optional.of(m_config.getSimulationPeriod()) : Optional.empty();
  }

  /**
   * Get the period the closed loop controller runs at. A closed loop controller run on the SystemCore,
   * such as an LQR or an exponential profile, runs at {@link SmartMotorControllerConfig#withClosedLoopControlPeriod(Time)},
   * 20 ms by default. One run on the motor controller runs at 1 kHz.
   *
   * @return The closed loop controller's period.
   */
  public Time getClosedLoopControllerPeriod() {
    if (m_closedLoopControllerThread != null) {
      return m_config.getClosedLoopControlPeriod().orElse(Milliseconds.of(20));
    }
    return Milliseconds.of(1);
  }

  /**
   * Whether the closed loop controller runs on the SystemCore instead of the motor controller.
   * Both LQR and ADRC need the measured state each loop, so they run here.
   *
   * <p>Wrappers use this to leave their onboard closed loop controller alone: when it is
   * {@code true}, the wrapper sends a plain voltage command and this class closes the loop.
   *
   * @return {@code true} when LQR or ADRC owns the closed loop.
   */
  protected boolean usesSystemCoreController() {
    return m_lqr.isPresent() || m_adrc.isPresent();
  }

  /**
   * Get the ADRC controller running the closed loop, if the config selected one.
   *
   * @return The {@link ADRCController}, or an empty optional when PID or LQR owns the loop.
   */
  public Optional<ADRCController> getADRCController() {
    return m_adrc;
  }

  /**
   * Build the ADRC controller for this motor's slot from the config, replacing any previous one.
   *
   * <p>The control period comes from {@code withClosedLoopControlPeriod(...)}, the same value
   * {@link #iterateClosedLoopController()} runs at, so the controller's discrete model cannot drift
   * from the loop that steps it.
   *
   * @param config Config being applied.
   * @throws SmartMotorControllerConfigurationException if the ADRC config cannot build a controller.
   */
  protected void applyADRCConfig(SmartMotorControllerConfig<?> config) {
    var adrcConfig = config.getADRCController(m_slot);
    if (adrcConfig.isEmpty()) {
      m_adrc = Optional.empty();
      return;
    }
    Time period = config.getClosedLoopControlPeriod().orElse(Milliseconds.of(20));
    m_adrc = Optional.of(adrcConfig.get().buildController(getDCMotor(), config, period));
  }

  /**
   * Whether a closed loop controller run on the SystemCore, such as an LQR or an exponential profile, has been
   * stopped, as a duty cycle or voltage command does. False when the closed loop controller runs on the motor
   * controller.
   *
   * @return True if the SystemCore closed loop controller is stopped.
   */
  public boolean isClosedLoopControllerStopped() {
    return m_closedLoopControllerThread != null && !m_closedLoopControllerRunning;
  }

  /**
   * Set up the closed loop controller on the SystemCore, if it isn't already, with its thread named
   * after the motor controller's telemetry name, if it has one. In closed loop mode,
   * show the alert that it runs there and start it as {@link #startClosedLoopController()} does, so
   * one that is already running carries on. To apply a new config, call {@link
   * #teardownClosedLoopController()} first.
   *
   * @throws IllegalArgumentException if a closed loop control period is configured outside of closed
   *                                  loop mode.
   */
  protected void setupClosedLoopController() {
    if (m_closedLoopControllerThread == null) {
      m_closedLoopControllerThread = new Notifier(this::iterateClosedLoopController);
      m_config.getTelemetryName().ifPresent(name -> m_closedLoopControllerThread.setName(name + " Closed Loop Controller"));
    }
    if (m_config.getMotorControllerMode() == ControlMode.CLOSED_LOOP) {
      m_systemCoreClosedLoopAlert.ifPresent(alert -> alert.set(true));
      startClosedLoopController();
    } else if (m_config.getClosedLoopControlPeriod().isPresent()) {
      throw new IllegalArgumentException("[Error] Closed loop control period is only supported in closed loop mode.");
    }
  }

  /**
   * Stop the closed loop controller on the SystemCore, with the loosely coupled followers' as {@link
   * #stopClosedLoopController()} does, and remove it, so the motor controller can run the closed loop
   * itself. It waits for the last iteration, so the two never drive the motor together. Does nothing
   * when the SystemCore doesn't run the closed loop.
   */
  protected void teardownClosedLoopController() {
    if (m_closedLoopControllerThread != null) {
      stopClosedLoopController();
      m_closedLoopControllerThread.close();
      m_closedLoopControllerThread = null;
      m_systemCoreClosedLoopAlert.ifPresent(alert -> alert.set(false));
    }
  }

  /**
   * Stop the closed loop controller, and the loosely coupled followers' closed loop controllers. The
   * followers are stopped too, as they are not sent the duty cycle or voltage the leader is driven at
   * instead.
   */
  public void stopClosedLoopController() {
    if (m_closedLoopControllerThread != null) {
      m_closedLoopControllerThread.stop();
      m_closedLoopControllerRunning = false;
    }
    // A follower's closed loop running on the SystemCore would otherwise keep driving it to the last
    // setpoint, and set its output again after it is stopped.
    m_looseFollowers.ifPresent(followers -> {
      for (var follower : followers) {
        follower.stopClosedLoopController();
        follower.setDutyCycle(0);
      }
    });
  }

  /**
   * Start the closed loop controller with the period, and the loosely coupled followers' closed loop
   * controllers. Only a stopped one is started, from where the mechanism is now: one that is already running carries
   * on as it is, so setting a setpoint every loop doesn't reset it.
   *
   * @throws SmartMotorControllerConfigurationException if the control mode is closed loop, a linear
   *                                                    closed loop controller is in use, and the
   *                                                    mechanism circumference is not configured.
   */
  public void startClosedLoopController() {
    if (m_closedLoopControllerThread != null && m_config.getMotorControllerMode() == ControlMode.CLOSED_LOOP && !m_closedLoopControllerRunning) {
      resetClosedLoopControllerState();
      m_closedLoopControllerThread.stop();
      m_closedLoopControllerThread.startPeriodic(m_config.getClosedLoopControlPeriod().orElse(Milliseconds.of(20)).in(Seconds));
      m_closedLoopControllerRunning = true;
    }
    m_looseFollowers.ifPresent(followers -> {
      for (var follower : followers) {
        follower.startClosedLoopController();
      }
    });
  }

  /**
   * Start the closed loop controller's PID, motion profile, LQR, and ADRC from where the mechanism
   * is now.
   *
   * @throws SmartMotorControllerConfigurationException if a linear closed loop controller is in use
   *                                                    and the mechanism circumference is not
   *                                                    configured.
   */
  private void resetClosedLoopControllerState() {
    m_pid.ifPresent(PIDController::reset);
    // The closed loop ramp starts from the voltage the motor controller applies now.
    m_lastClosedLoopVoltage = Optional.empty();
    // The motion profile starts from this position, so continuous wrapping keeps the angles the
    // loop measures next to it, rather than a whole wrapping range away from it.
    m_lastClosedLoopMechanismPosition = Optional.of(getMechanismPosition());
    // A velocity profile starts from the measured velocity in the closed loop iteration.
    m_trapState = m_config.getVelocityTrapezoidalProfileInUse() ? Optional.empty() : getTrapezoidalProfileState();
    m_expoState = getExponentialProfileState();
    // The ADRC's observer starts from what the loop steps it with: the velocity while only a
    // velocity setpoint is set, the position otherwise.
    boolean velocityLoop = setpointPosition.isEmpty() && setpointVelocity.isPresent();
    m_lqr.ifPresent(lqr -> lqr.reset(getMechanismPosition(), getMechanismVelocity()));
    m_adrc.ifPresent(adrc -> adrc.reset(velocityLoop ? getMechanismVelocity().in(RotationsPerSecond) : getMechanismPosition().in(Rotations)));
    if (m_config.getLinearClosedLoopControllerUse()) {
      m_lqr.ifPresent(lqr -> lqr.reset(getMeasurementPosition(), getMeasurementVelocity()));
      m_adrc.ifPresent(adrc -> adrc.reset(velocityLoop ? getMeasurementVelocity().in(MetersPerSecond) : getMeasurementPosition().in(Meters)));
    }
  }

  /**
   * Iterate the closed loop controller. Feedforward are only applied with profiled pid controllers.
   *
   * @throws SmartMotorControllerConfigurationException if the controller is running with a linear
   *                                                    closed loop controller while the mechanism
   *                                                    circumference is not configured.
   * @throws SmartMotorControllerConfigurationException if the controller is running with a velocity
   *                                                    setpoint that has a feedforward force while
   *                                                    the mechanism circumference is not
   *                                                    configured.
   */
  public void iterateClosedLoopController() {
    AtomicReference<Boolean> velocityTrapezoidalProfile = new AtomicReference<>(false);
    AtomicReference<ExponentialProfile.State> nextExpoState = new AtomicReference<>(new ExponentialProfile.State(0.0, 0.0));
    AtomicReference<TrapezoidProfile.State> nextTrapState = new AtomicReference<>(new TrapezoidProfile.State(0.0, 0.0));
    // The profile's state at the start of this loop, which the next state is profiled from.
    AtomicReference<ADRCController.Reference> profileNow = new AtomicReference<>();
    AtomicReference<Double> pidOutputVoltage = new AtomicReference<>((double) 0);
    AtomicReference<Double> feedforward = new AtomicReference<>(0.0);
    Optional<Angle> mechLowerLimit = m_config.getMechanismLowerLimit();
    Optional<Angle> mechUpperLimit = m_config.getMechanismUpperLimit();
    Optional<ArmFeedforward> armFeedforward = m_config.getArmFeedforward(m_slot);
    Optional<ElevatorFeedforward> elevatorFeedforward = m_config.getElevatorFeedforward(m_slot);
    Optional<SimpleMotorFeedforward> simpleMotorFeedforward = m_config.getSimpleFeedforward(m_slot);
    Optional<Temperature> temperatureCutoff = m_config.getTemperatureCutoff();
    Optional<Voltage> maximumVoltage = m_config.getClosedLoopControllerMaximumVoltage();
    boolean velocityProfileConfigured = m_config.getVelocityTrapezoidalProfileInUse();
    synchronizeRelativeEncoder();

    if (!m_closedLoopControllerRunning) {
      return;
    }

    if (!RobotState.isEnabled()) {
      // A disabled robot's motors get no power, so the mechanism can move, such as an arm falling.
      // Follow it, so the loop starts from where it is once the robot is enabled, rather than
      // from where it was.
      resetClosedLoopControllerState();
      return;
    }

    // With continuous wrapping, an absolute encoder's angle jumps by a whole wrapping range at the
    // wrapping point. Use the equivalent angle nearest the last one, so the motion profile's state and
    // the LQR's estimate, which carry over from the last loop, do not see the jump.
    final Angle mechanismPosition = m_config.isWrappingContinuous() && m_lastClosedLoopMechanismPosition.isPresent()
                                    ? m_config.getContinuousWrappingSetpoint(getMechanismPosition(), m_lastClosedLoopMechanismPosition.get())
                                    : getMechanismPosition();
    m_lastClosedLoopMechanismPosition = Optional.of(mechanismPosition);

    // Read the setpoint once, and use only these below: setPosition() and setVelocity() change it from
    // another thread. When a first setpoint arrived part way through, this threw, which ended the
    // thread that runs the closed loop.
    final Optional<AngularVelocity> setpointVelocity = this.setpointVelocity;
    final Optional<Force> setpointFeedforwardForce = this.setpointFeedforwardForce;
    Optional<Angle> limitedSetpoint = this.setpointPosition;
    if (limitedSetpoint.isPresent()) {
      if (mechLowerLimit.isPresent()) {
        if (limitedSetpoint.get().lt(mechLowerLimit.get())) {
          DriverStationErrors.reportWarning("[WARNING] Setpoint is lower than Mechanism " + (m_config.getTelemetryName().isPresent() ? m_config.getTelemetryName().get() : "Unnamed smart motor") + " lower limit, changing setpoint to lower limit.",
              false);
          limitedSetpoint = mechLowerLimit;
          this.setpointPosition = limitedSetpoint;
        }
      }
      if (mechUpperLimit.isPresent()) {
        if (limitedSetpoint.get().gt(mechUpperLimit.get())) {
          DriverStationErrors.reportWarning("[WARNING] Setpoint is higher than Mechanism " + (m_config.getTelemetryName().isPresent() ? getName() : "Unnamed smart motor") + " upper limit, changing setpoint to upper limit.", false);
          limitedSetpoint = mechUpperLimit;
          this.setpointPosition = limitedSetpoint;
        }
      }
    }
    final Optional<Angle> setpointPosition = limitedSetpoint;

    // With continuous wrapping, go to the equivalent setpoint nearest the current position, so the
    // motion profile and the closed loop controller take the short way around.
    Optional<Angle> wrappedSetpointPosition = setpointPosition.map(angle -> m_config.isWrappingContinuous()
                                                                            ? m_config.getContinuousWrappingSetpoint(angle, mechanismPosition)
                                                                            : angle);

    // Get the motion profile setpoints
    if (setpointPosition.isPresent()) {
      var setpoint = wrappedSetpointPosition.get().in(Rotations);
      var position = mechanismPosition.in(Rotations);
      var velocity = getMechanismVelocity().in(RotationsPerSecond);
      var loopTime = m_config.getClosedLoopControlPeriod().orElse(Milliseconds.of(20)).in(Seconds);

      // Change position and velocity to Meters and Meters per Second
      if (m_config.getLinearClosedLoopControllerUse()) {
        position = getMeasurementPosition().in(Meters);
        velocity = getMeasurementVelocity().in(MetersPerSecond);
        setpoint = m_config.convertFromMechanism(setpointPosition.orElseThrow()).in(Meters);
      }

      if (m_expoProfile.isPresent()) {
        var now = m_expoState.orElse(new ExponentialProfile.State(position, velocity));
        profileNow.set(new ADRCController.Reference(now.position, now.velocity));
        var next = ExponentialProfile.generate(m_expoProfile.get(), now, new ExponentialProfile.State(setpoint, 0)).sampleAt(loopTime);
        nextExpoState.set(new ExponentialProfile.State(next.position, next.velocity));
      } else if (m_trapezoidProfile.isPresent()) {
        var now = m_trapState.orElse(new TrapezoidProfile.State(position, velocity));
        profileNow.set(new ADRCController.Reference(now.position, now.velocity));
        var next = TrapezoidProfile.generate(m_trapezoidProfile.get(), now, new TrapezoidProfile.State(setpoint, 0)).sampleAt(loopTime);
        nextTrapState.set(new TrapezoidProfile.State(next.position, next.velocity));
      }
    } else if (setpointVelocity.isPresent()) {
      var setpoint = setpointVelocity.get().in(RotationsPerSecond);
      var velocity = getMechanismVelocity().in(RotationsPerSecond);
      var loopTime = m_config.getClosedLoopControlPeriod().orElse(Milliseconds.of(20)).in(Seconds);

      // Change position and velocity to Meters and Meters per Second
      if (m_config.getLinearClosedLoopControllerUse()) {
        velocity = getMeasurementVelocity().in(MetersPerSecond);
        setpoint = m_config.convertFromMechanism(setpointVelocity.orElseThrow()).in(MetersPerSecond);
      }

      if (m_trapezoidProfile.isPresent() && velocityProfileConfigured) {
        // TODO: 2027, Derive acceleration from SMCs
        var now = m_trapState.orElse(new TrapezoidProfile.State(velocity, 0));
        profileNow.set(new ADRCController.Reference(now.position, now.velocity));
        var next = TrapezoidProfile.generate(m_trapezoidProfile.get(), now, new TrapezoidProfile.State(setpoint, 0)).sampleAt(loopTime);
        nextTrapState.set(new TrapezoidProfile.State(next.position, next.velocity));
        velocityTrapezoidalProfile.set(true);
      }
    }

    // Get the PID output
    if (setpointPosition.isPresent()) {
      var measured = mechanismPosition.in(Rotations);
      var setpoint = wrappedSetpointPosition.get().in(Rotations);
      var velocityProfile = 0.0;
      var profiled = false;

      // Set the measured value and setpoint to Meters, if linear
      if (m_config.getLinearClosedLoopControllerUse()) {
        measured = getMeasurementPosition().in(Meters);
        setpoint = m_config.convertFromMechanism(setpointPosition.get()).in(Meters); // Convert setpoint to Meters
      }

      if (m_expoProfile.isPresent()) {
        setpoint = nextExpoState.get().position; // Rotations or Meters; depending on config
        velocityProfile = nextExpoState.get().velocity; // RotationsPerSecond or MetersPerSecond; depending on config
        profiled = true;
      } else if (m_trapezoidProfile.isPresent() && !m_config.getVelocityTrapezoidalProfileInUse()) {
        setpoint = nextTrapState.get().position; // Rotations or Meters; depending on config
        velocityProfile = nextTrapState.get().velocity; // RotationsPerSecond or MetersPerSecond; depending on config
        profiled = true;
      }

      // Set the controller
      double finalMeasured = measured;
      double finalSetpoint = setpoint;
      double finalVelocityProfile = velocityProfile;
      m_pid.ifPresent(pidController -> pidOutputVoltage.set(pidController.calculate(finalMeasured, finalSetpoint)));
      m_lqr.ifPresent(lqrController -> {
        if (m_config.getLinearClosedLoopControllerUse()) {
          pidOutputVoltage.set(lqrController.calculate(Meters.of(finalMeasured), Meters.of(finalSetpoint), MetersPerSecond.of(finalVelocityProfile)).in(Volts));
        } else {
          pidOutputVoltage.set(lqrController.calculate(Rotations.of(finalMeasured), Rotations.of(finalSetpoint), RotationsPerSecond.of(finalVelocityProfile)).in(Volts));
        }
      });
      // The ADRC follows the profile's state now and feeds forward how it moves to the next one,
      // so it neither trails a moving profile nor runs a loop ahead of it. Without a profile, the
      // setpoint stands still. The observer is told the voltage the motor controller applied, not the
      // one it asked for, so a current limit or a low battery is not mistaken for a disturbance.
      final ADRCController.Reference next = new ADRCController.Reference(finalSetpoint, finalVelocityProfile);
      final ADRCController.Reference now = profiled && profileNow.get() != null ? profileNow.get() : next;
      m_adrc.ifPresent(adrcController -> pidOutputVoltage.set(adrcController.calculate(
          finalMeasured, now, next, getVoltage().in(Volts))));

    } else if (setpointVelocity.isPresent()) {
      var setpoint = setpointVelocity.get().in(RotationsPerSecond);
      var velocity = getMechanismVelocity().in(RotationsPerSecond);

      // Set the measured value and setpoint to Meters, if linear
      if (m_config.getLinearClosedLoopControllerUse()) {
        velocity = getMeasurementVelocity().in(MetersPerSecond);
        setpoint = m_config.convertFromMechanism(setpointVelocity.get()).in(MetersPerSecond); // Convert setpoint to Meters
      }

      var acceleration = 0.0;
      if (velocityTrapezoidalProfile.get()) {
        setpoint = nextTrapState.get().position; // Poorly named, in a velocity control loop, this
        // is the setpoint velocity.
        acceleration = nextTrapState.get().velocity; // Again poorly named, this is the setpoint acceleration.
      }

      double finalVelocity = velocity;
      double finalSetpoint = setpoint;
      double finalAcceleration = acceleration;
      m_pid.ifPresent(pidController -> pidOutputVoltage.set(pidController.calculate(finalVelocity, finalSetpoint)));
      m_lqr.ifPresent(lqrController -> {
        if (m_config.getLinearClosedLoopControllerUse()) {
          pidOutputVoltage.set(lqrController.calculate(MetersPerSecond.of(finalVelocity), MetersPerSecond.of(finalSetpoint)).in(Volts));
        } else {
          pidOutputVoltage.set(lqrController.calculate(RotationsPerSecond.of(finalVelocity), RotationsPerSecond.of(finalSetpoint)).in(Volts));
        }
      });
      // A velocity profile's state is a velocity and its acceleration: the ADRC follows it the same
      // way it follows a position profile.
      final ADRCController.Reference next = new ADRCController.Reference(finalSetpoint, finalAcceleration);
      final ADRCController.Reference now = velocityTrapezoidalProfile.get() && profileNow.get() != null
          ? profileNow.get() : next;
      m_adrc.ifPresent(adrcController -> pidOutputVoltage.set(adrcController.calculate(
          finalVelocity, now, next, getVoltage().in(Volts))));
    }

    armFeedforward.ifPresent(armFeedforwardPerRotation -> {
      // YAMS feedforward gains are per rotation, as on the motor controllers, but WPILib's
      // ArmFeedforward works in radians, so it gets its kV and kA per radian.
      final double kVVoltsPerRadianPerSecond = armFeedforwardPerRotation.getKv() * Radians.of(1).in(Rotations);
      final double kAVoltsPerRadianPerSecondSquared = armFeedforwardPerRotation.getKa() * Radians.of(1).in(Rotations);
      final var ff = new ArmFeedforward(armFeedforwardPerRotation.getKs(), armFeedforwardPerRotation.getKg(),
                                        kVVoltsPerRadianPerSecond, kAVoltsPerRadianPerSecondSquared);
      var profiled = (m_expoProfile.isPresent() || m_trapezoidProfile.isPresent()) && setpointPosition.isPresent();
      if (profiled && !velocityTrapezoidalProfile.get()) {
        var currentVelocitySetpoint = RotationsPerSecond.of(m_trapState.isPresent() ? m_trapState.get().velocity : (m_expoState.isPresent() ? m_expoState.get().velocity : 0.0));
        var nextVelocitySetpoint = RotationsPerSecond.of(m_trapezoidProfile.isPresent() ? nextTrapState.get().velocity : (m_expoProfile.isPresent() ? nextExpoState.get().velocity : 0.0));
        feedforward.set(ff.calculate(mechanismPosition.in(Radians), currentVelocitySetpoint.in(RadiansPerSecond), nextVelocitySetpoint.in(RadiansPerSecond)));
      } else {
        // When using a velocity profile the next velocity is the "position" (poorly named)
        var nextVelocitySetpoint = RotationsPerSecond.of(velocityTrapezoidalProfile.get() ? nextTrapState.get().position : setpointVelocity.orElse(RotationsPerSecond.zero()).in(RotationsPerSecond));
        // Not profiled, so using current velocity or setpoint velocity.
        feedforward.set(ff.calculate(mechanismPosition.in(Radians), getMechanismVelocity().in(RadiansPerSecond), nextVelocitySetpoint.in(RadiansPerSecond)));
      }
    });

    elevatorFeedforward.ifPresent(ff -> {
      var profiled = (m_expoProfile.isPresent() || m_trapezoidProfile.isPresent()) && setpointPosition.isPresent();
      if (profiled && !velocityTrapezoidalProfile.get()) {
        var currentVelocitySetpoint = MetersPerSecond.of(m_trapState.isPresent() ? m_trapState.get().velocity : (m_expoState.isPresent() ? m_expoState.get().velocity : 0.0));
        var nextVelocitySetpoint = MetersPerSecond.of(m_trapezoidProfile.isPresent() ? nextTrapState.get().velocity : (m_expoProfile.isPresent() ? nextExpoState.get().velocity : 0.0));

        feedforward.set(ff.calculate(currentVelocitySetpoint.in(MetersPerSecond), nextVelocitySetpoint.in(MetersPerSecond)));
      } else {
        // When using a velocity profile the next velocity is the "position" (poorly named). Otherwise
        // the velocity setpoint, or none while holding a position.
        var nextVelocitySetpoint = velocityTrapezoidalProfile.get() ? nextTrapState.get().position : setpointVelocity.map(velocity -> m_config.convertFromMechanism(velocity).in(MetersPerSecond)).orElse(0.0);
        // Not profiled, so using current velocity or setpoint velocity.
        feedforward.set(ff.calculate(getMeasurementVelocity().in(MetersPerSecond), nextVelocitySetpoint));
      }
    });

    simpleMotorFeedforward.ifPresent(ff -> {
      var profiled = (m_expoProfile.isPresent() || m_trapezoidProfile.isPresent()) && setpointPosition.isPresent();
      if (profiled && !velocityTrapezoidalProfile.get()) {
        var currentVelocitySetpoint = RotationsPerSecond.of(m_trapState.isPresent() ? m_trapState.get().velocity : (m_expoState.isPresent() ? m_expoState.get().velocity : 0.0));
        var nextVelocitySetpoint = RotationsPerSecond.of(m_trapezoidProfile.isPresent() ? nextTrapState.get().velocity : (m_expoProfile.isPresent() ? nextExpoState.get().velocity : 0.0));
        feedforward.set(ff.calculate(currentVelocitySetpoint.in(RotationsPerSecond), nextVelocitySetpoint.in(RotationsPerSecond)));

      } else {
        // When using a velocity profile the next velocity is the "position" (poorly named)
        var nextVelocitySetpoint = velocityTrapezoidalProfile.get() ? nextTrapState.get().position : setpointVelocity.orElse(RotationsPerSecond.zero()).in(RotationsPerSecond);
        // Not profiled, so using current velocity, or setpoint velocity.
        feedforward.set(ff.calculate(getMechanismVelocity().in(RotationsPerSecond), nextVelocitySetpoint));
      }
    });

    // Set the current states in the class. Without a setpoint there is no profile step, so the
    // profile follows the mechanism, and the next setpoint is profiled from where it is.
    if (m_expoProfile.isPresent()) {
      m_expoState = setpointPosition.isPresent() ? Optional.of(nextExpoState.get()) : getExponentialProfileState();
    }
    if (m_trapezoidProfile.isPresent()) {
      m_trapState = setpointPosition.isPresent() || velocityTrapezoidalProfile.get()
                    ? Optional.of(nextTrapState.get())
                    : velocityProfileConfigured ? Optional.empty() : getTrapezoidalProfileState();
    }

    // Apply the feedforward Force supplied to setVelocity(..., Force), e.g. from a PathPlanner
    // set-point generator.
    if (setpointVelocity.isPresent() && setpointFeedforwardForce.isPresent()) {
      feedforward.set(feedforward.get() + m_config.convertToVoltage(getDCMotor(), setpointFeedforwardForce.get()).in(Volts));
    }

    double outputVoltage = pidOutputVoltage.get() + feedforward.get();

    // This loop sends the motor controller a voltage, which it treats as open loop, so its own
    // closed loop ramp never applies. Ramp the output here instead, from the voltage sent last, or
    // from the one applied when the loop starts over. The limits below still stop it at once.
    Optional<Time> rampRate = m_config.getClosedLoopRampRate();
    if (rampRate.isPresent() && rampRate.get().gt(Seconds.zero())) {
      final double last = m_lastClosedLoopVoltage.orElseGet(() -> getVoltage().in(Volts));
      final double maxChange = kClosedLoopRampFullScaleVolts / rampRate.get().in(Seconds)
                               * getClosedLoopControllerPeriod().in(Seconds);
      outputVoltage = last + Math.clamp(outputVoltage - last, -maxChange, maxChange);
    }

    // Boundary check.
    if (mechUpperLimit.isPresent()) {
      if (getMechanismPosition().gt(mechUpperLimit.get()) && outputVoltage > 0) {
        outputVoltage = 0.0;
      }
    }
    if (mechLowerLimit.isPresent()) {
      if (getMechanismPosition().lt(mechLowerLimit.get()) && outputVoltage < 0) {
        outputVoltage = 0.0;
      }
    }
    if (temperatureCutoff.isPresent()) {
      if (getTemperature().gte(temperatureCutoff.get())) {
        outputVoltage = 0.0;
      }
    }
    if (maximumVoltage.isPresent()) {
      double maxVolts = maximumVoltage.get().in(Volts);
      outputVoltage = Math.clamp(outputVoltage, -maxVolts, maxVolts);
    }
    m_lastClosedLoopVoltage = Optional.of(outputVoltage);
    setVoltage(Volts.of(outputVoltage));
  }

  /** Setup the simulation for the wrapper. */
  public abstract void setupSimulation();

  /** Seed the relative encoder with the position from the absolute encoder. */
  public abstract void seedRelativeEncoder();

  /**
   * Check if the relative encoder is out of sync with absolute encoder within defined tolerances.
   */
  public abstract void synchronizeRelativeEncoder();

  /**
   * Simulation iteration. Each motor controller's simIterate() calls this last, with {@code
   * super.simIterate()}: it iterates the loosely coupled followers reading this motor controller's
   * mechanism's simulation, which a mechanism steps right before. Each follower's iterates its own.
   */
  public void simIterate() {
    m_looseFollowers.ifPresent(followers -> {
      for (var follower : followers) {
        if (follower.m_iteratedByLeader) {
          // Its own simIterate() does nothing while it reads this simulation, unless this does it.
          follower.m_iteratedByLeader = false;
          follower.simIterate();
          follower.m_iteratedByLeader = true;
        }
      }
    });
  }

  /**
   * Set the motor zero power mode from COAST or BRAKE.
   *
   * @param mode {@link MotorMode} selected.
   */
  public abstract void setZeroPower(MotorMode mode);

  /**
   * Set the encoder velocity
   *
   * @param velocity {@link AngularVelocity} of the Mechanism.
   * @throws UnsupportedOperationException if the motor controller does not support setting encoder
   *                                       velocity outside of simulation (e.g. REV Sparks).
   */
  public abstract void setEncoderVelocity(AngularVelocity velocity);

  /**
   * Set the encoder velocity.
   *
   * @param velocity Measurement {@link LinearVelocity}
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   * @throws UnsupportedOperationException if the motor controller does not support setting encoder
   *                                       velocity outside of simulation (e.g. REV Sparks).
   */
  public abstract void setEncoderVelocity(LinearVelocity velocity);

  /**
   * Set the encoder position
   *
   * @param angle Current Mechanism {@link Angle}.
   */
  public abstract void setEncoderPosition(Angle angle);

  /**
   * Set the encoder position.
   *
   * @param distance Current Measurement {@link Distance}.
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  public abstract void setEncoderPosition(Distance distance);

  /**
   * Set the Mechanism {@link Angle} using the PID and feedforward from
   * {@link SmartMotorControllerConfig}.
   *
   * @param angle Mechanism angle to set.
   * @throws SmartMotorControllerConfigurationException if the configured vendor position control
   *                                                    request is not supported by the motor
   *                                                    controller.
   */
  public abstract void setPosition(Angle angle);

  /**
   * Set the Mechanism {@link Distance} using the PID and feedforward from
   * {@link SmartMotorControllerConfig}.
   *
   * @param distance Mechanism {@link Distance} to set.
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   * @throws SmartMotorControllerConfigurationException if the configured vendor position control
   *                                                    request is not supported by the motor
   *                                                    controller.
   */
  public abstract void setPosition(Distance distance);

  /**
   * Set the Mechanism {@link LinearVelocity} using the PID and feedforward from
   * {@link SmartMotorControllerConfig}.
   *
   * @param velocity Mechanism {@link LinearVelocity} to target.
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   * @throws SmartMotorControllerConfigurationException if the configured vendor velocity control
   *                                                    request is not supported by the motor
   *                                                    controller.
   */
  public void setVelocity(LinearVelocity velocity) {
    setVelocity(m_config.convertToMechanism(velocity));
  }

  /**
   * Set the Mechanism {@link AngularVelocity} using the PID and feedforward from
   * {@link SmartMotorControllerConfig}.
   *
   * @param angle Mechanism {@link AngularVelocity} to target.
   * @throws SmartMotorControllerConfigurationException if the configured vendor velocity control
   *                                                    request is not supported by the motor
   *                                                    controller.
   */
  public abstract void setVelocity(AngularVelocity angle);

  /**
   * Set the Mechanism {@link LinearVelocity} using the PID and feedforward from
   * {@link SmartMotorControllerConfig}, with an additional feedforward {@link Force} applied on top, e.g.
   * from a PathPlanner set-point generator. Applied whether the motor controller's native
   * closed-loop velocity control or an LQR/software motion profile loop is driving the mechanism.
   *
   * @param velocity         Mechanism {@link LinearVelocity} to target.
   * @param feedforwardForce Additional feedforward {@link Force} applied to the mechanism, or
   *                         {@code null} for none.
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   * @throws SmartMotorControllerConfigurationException if the configured vendor velocity control
   *                                                    request is not supported by the motor
   *                                                    controller.
   */
  public void setVelocity(LinearVelocity velocity, Force feedforwardForce) {
    setVelocity(m_config.convertToMechanism(velocity), feedforwardForce);
  }

  /**
   * Set the Mechanism {@link AngularVelocity} using the PID and feedforward from
   * {@link SmartMotorControllerConfig}, with an additional feedforward {@link Force} applied on top, e.g.
   * from a PathPlanner set-point generator. Applied whether the motor controller's native
   * closed-loop velocity control or an LQR/software motion profile loop is driving the mechanism.
   *
   * @param angle            Mechanism {@link AngularVelocity} to target.
   * @param feedforwardForce Additional feedforward {@link Force} applied to the mechanism, or
   *                         {@code null} for none.
   * @throws SmartMotorControllerConfigurationException if a feedforward force is given and the
   *                                                    mechanism circumference is not configured.
   * @throws SmartMotorControllerConfigurationException if the configured vendor velocity control
   *                                                    request is not supported by the motor
   *                                                    controller.
   */
  public abstract void setVelocity(AngularVelocity angle, Force feedforwardForce);

  /**
   * Apply the {@link SmartMotorControllerConfig} to the {@link SmartMotorController}.
   *
   * @param config {@link SmartMotorControllerConfig} to use.
   * @return Successful Application of the configuration.
   * @throws SmartMotorControllerConfigurationException if the config contains options that are
   *                                                    invalid or unsupported for the motor
   *                                                    controller.
   * @throws SmartMotorControllerConfigurationException if a required config option is left
   *                                                    unhandled during validation.
   * @throws IllegalArgumentException if the config references an unsupported device or option for
   *                                  the motor controller (e.g. an unsupported external encoder or
   *                                  follower type).
   */
  public abstract boolean applyConfig(SmartMotorControllerConfig<?> config);

  /**
   * Get the duty cycle output of the motor controller.
   *
   * @return DutyCycle of the motor controller.
   */
  public abstract double getDutyCycle();

  /**
   * Set the dutycycle output of the motor controller.
   *
   * @param dutyCycle Value between [-1,1]
   */
  public abstract void setDutyCycle(double dutyCycle);

  /**
   * Get the supply current of the motor controller.
   *
   * @return The supply current of the motor controller.
   */
  public abstract Optional<Current> getSupplyCurrent();

  /**
   * Get the stator current of the motor controller.
   *
   * @return Stator current
   */
  public abstract Current getStatorCurrent();

  /**
   * Get the voltage output of the motor.
   *
   * @return Voltage output of the motor.
   */
  public abstract Voltage getVoltage();

  /**
   * Set the voltage output of the motor controller. Useful for Sysid.
   *
   * @param voltage Voltage to set the motor controller output to.
   */
  public abstract void setVoltage(Voltage voltage);

  /**
   * Get the {@link DCMotor} modeling the motor controlled by the motor controller.
   *
   * @return {@link DCMotor} of the controlled motor.
   */
  public abstract DCMotor getDCMotor();

  /**
   * Get the usable measurement of the motor for mechanisms operating under distance units converted
   * with the {@link SmartMotorControllerConfig}.
   *
   * @return Measurement velocity of the mechanism post-gearing.
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  public abstract LinearVelocity getMeasurementVelocity();

  /**
   * Get the usable measurement of the motor for mechanisms operating under distance units converted
   * with the {@link SmartMotorControllerConfig}.
   *
   * @return Measurement velocity of the mechanism post-gearing.
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  public abstract Distance getMeasurementPosition();

  /**
   * Get the usable measurement of the motor for mechanisms operating under distance units converted
   * with the {@link SmartMotorControllerConfig}
   *
   * @return Measurement acceleration of the mechanism post-gearing.
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  public abstract LinearAcceleration getMeasurementAcceleration();

  /**
   * Get the Mechanism {@link AngularVelocity} taking the configured {@link MechanismGearing} into
   * the measurement applied via the {@link SmartMotorControllerConfig}. Uses
   * {@link #getExternalEncoderMechanismVelocity()} when the external (absolute) encoder is enabled
   * with {@link SmartMotorControllerConfig#withUseExternalFeedbackEncoder(boolean)}, otherwise
   * {@link #getRelativeMechanismVelocity()}.
   *
   * @return Mechanism {@link AngularVelocity}
   */
  public abstract AngularVelocity getMechanismVelocity();

  /**
   * Get the Mechanism {@link AngularAcceleration}, calculating it on the robot controller if
   * necessary by taking the derivative of the velocity.
   *
   * @return Mechanism {@link AngularAcceleration}
   */
  public abstract AngularAcceleration getMechanismAcceleration();

  /**
   * Get the mechanism {@link Angle} taking the configured {@link MechanismGearing} from
   * {@link SmartMotorControllerConfig}. Uses {@link #getExternalEncoderMechanismPosition()} when the
   * external (absolute) encoder is enabled with
   * {@link SmartMotorControllerConfig#withUseExternalFeedbackEncoder(boolean)}, otherwise
   * {@link #getRelativeMechanismPosition()}.
   *
   * @return Mechanism {@link Angle}
   */
  public abstract Angle getMechanismPosition();

  /**
   * Get the mechanism {@link AngularVelocity} from the relative encoder in the motor, scaled by the
   * configured {@link MechanismGearing}. Never uses the external (absolute) encoder.
   *
   * @return Mechanism {@link AngularVelocity} from the relative encoder.
   */
  public abstract AngularVelocity getRelativeMechanismVelocity();

  /**
   * Get the mechanism {@link Angle} from the relative encoder in the motor, scaled by the configured
   * {@link MechanismGearing}. Never uses the external (absolute) encoder.
   *
   * @return Mechanism {@link Angle} from the relative encoder.
   */
  public abstract Angle getRelativeMechanismPosition();

  /**
   * Gets the angular velocity of the motor.
   *
   * @return {@link AngularVelocity} of the relative motor encoder.
   */
  public abstract AngularVelocity getRotorVelocity();

  /**
   * Get the rotations of the motor with the relative encoder since the motor controller powered on
   * scaled to the mechanism rotations.
   *
   * @return {@link Angle} of the relative encoder in the motor.
   */
  public abstract Angle getRotorPosition();

  /**
   * Get the mechanism {@link Angle} from the external (absolute) encoder, scaled by the configured
   * external encoder {@link MechanismGearing}. Available whether or not the external encoder is used
   * for feedback.
   *
   * @return Mechanism {@link Angle} from the external encoder, or empty if none is attached.
   */
  public abstract Optional<Angle> getExternalEncoderMechanismPosition();

  /**
   * Get the mechanism {@link AngularVelocity} from the external (absolute) encoder, scaled by the
   * configured external encoder {@link MechanismGearing}. Available whether or not the external
   * encoder is used for feedback.
   *
   * @return Mechanism {@link AngularVelocity} from the external encoder, or empty if none is
   *         attached.
   */
  public abstract Optional<AngularVelocity> getExternalEncoderMechanismVelocity();

  /**
   * Update the telemetry under the motor name under the given {@link NetworkTable}
   *
   * @param telemetry {@link NetworkTable} to create the {@link SmartMotorControllerTelemetry}
   *                  subtable under based off of
   *                  {@link SmartMotorControllerConfig#getTelemetryName()}.
   * @param tuning    {@link NetworkTable} to create the tunable telemetry from
   *                  {@link SmartMotorControllerTelemetry} subtable under. Based off of
   *                  {@link SmartMotorControllerConfig#getTelemetryName()}.
   */
  public void setupTelemetry(NetworkTable telemetry, NetworkTable tuning) {
    m_config.attachController(this);
    if (parentTable.isEmpty()) {
      parentTable = Optional.of(telemetry);
      if (m_config.getTelemetryName().isPresent()) {
        telemetryTable = Optional.of(telemetry.getSubTable(getName()));
        tuningTable = Optional.of(tuning.getSubTable(getName()));
        if (m_config.getSmartControllerTelemetryConfig().isPresent()) {
          this.telemetry.setupTelemetry(this, telemetryTable.get(), tuningTable.get(), m_config.getSmartControllerTelemetryConfig().get());
        } else {
          this.telemetry.setupTelemetry(this, telemetryTable.get(), tuningTable.get(), new SmartMotorControllerTelemetryConfig().withTelemetryVerbosity(m_config.getVerbosity().orElse(TelemetryVerbosity.HIGH)));
        }
        updateTelemetry();
      }
    }
  }

  /**
   * Whether live tuning is enabled for this {@link SmartMotorController}, i.e. whether tuning
   * values should be pulled from NetworkTables each loop via {@link #applyTuningValues()}.
   *
   * @return True if live tuning is enabled.
   */
  public boolean tuningEnabled() {
    return telemetry.tuningEnabled();
  }

  /**
   * Apply the live-tuned values (from the Tuning NetworkTable) to this {@link SmartMotorController}.
   *
   * @throws SmartMotorControllerConfigurationException if the control mode is not
   *                                                    {@code CLOSED_LOOP}.
   * @throws SmartMotorControllerConfigurationException if the motor controller implementation
   *                                                    rejects a tuned value.
   * @throws IllegalArgumentException if the tuned closed loop controller slot is not supported by
   *                                  the motor controller implementation.
   */
  public void applyTuningValues() {
    telemetry.applyTuningValues(this);
  }

  /**
   * Stop live tuning, as when the "Live Tuning" command ends. A tuning voltage stops, it is turned
   * off in the Tuning table, and the closed loop controller holds the setpoint again.
   */
  public void stopLiveTuning() {
    telemetry.stopTuning(this);
  }

  /**
   * Get the loosely coupled followers, which are sent the leader's setpoints and run their own
   * closed loop controllers.
   *
   * @return The loosely coupled followers, or empty if there are none.
   */
  public Optional<SmartMotorController[]> getLooselyCoupledFollowers() {
    return m_looseFollowers;
  }

  /**
   * Register a hook to run when {@link #close()} is called, so command-layer helpers (e.g. live
   * tuning) can clean up resources they registered elsewhere without core depending on any command
   * framework types.
   *
   * @param hook {@link Runnable} to run on {@link #close()}.
   */
  public void addCloseHook(Runnable hook) {
    m_closeHooks.add(hook);
  }

  /** Setup Telemetry with default NT path */
  public void setupTelemetry() {
    var tuningNetworkTable = NetworkTableInstance.getDefault().getTable("Tuning");
    var networkTable = NetworkTableInstance.getDefault().getTable("Mechanisms");
    setupTelemetry(networkTable, tuningNetworkTable);
    setupLiveTuning();
  }

  /**
   * Set up live tuning for this {@link SmartMotorController} when its telemetry verbosity is
   * {@link TelemetryVerbosity#HIGH}, so the values under the Tuning table are applied while the
   * "Live Tuning" command runs. Only sets it up once, however many times it is called.
   */
  public void setupLiveTuning() {
    if (m_liveTuningSetup) {
      return;
    }
    if (m_config.getVerbosity().orElse(TelemetryVerbosity.LOW).equals(TelemetryVerbosity.HIGH)) {
      m_liveTuningSetup = true;
      m_config.setupLiveTuning();
    }
  }

  /** Update the telemetry under the motor name under the given {@link NetworkTable} */
  public void updateTelemetry() {
    if (telemetryTable.isPresent() && m_config.getVerbosity().isPresent()) {
      telemetry.publish(this);
    } else if (m_config.getVerbosity().isPresent()) {
      setupTelemetry();
    }
    // TODO: Uncomment after the 2026 season
    //    m_looseFollowers.ifPresent(smcs -> {for(var f : smcs){f.updateTelemetry();}});
  }

  /**
   * Set the inversion state of the motor.
   *
   * @param inverted Inverted motor.
   */
  public abstract void setMotorInverted(boolean inverted);

  /**
   * Set the phase of the encoder attached to the brushless motor.
   *
   * @param inverted Phase of the encoder.
   */
  public abstract void setEncoderInverted(boolean inverted);

  /**
   * Set the maximum velocity of the trapezoidal profile for the feedback controller. A velocity
   * profile, made with an acceleration and a jerk, has none, so it is unchanged.
   *
   * @param maxVelocity Maximum velocity, will be translated to MetersPerSecond.
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  public abstract void setMotionProfileMaxVelocity(LinearVelocity maxVelocity);

  /**
   * Set the maximum acceleration of the trapezoidal profile for the feedback controller.
   *
   * @param maxAcceleration Maximum acceleration, will be translated to MetersPerSecondPerSecond.
   * @throws SmartMotorControllerConfigurationException if the mechanism circumference is not
   *                                                    configured.
   */
  public abstract void setMotionProfileMaxAcceleration(LinearAcceleration maxAcceleration);

  /**
   * Set the maximum velocity for the trapezoidal profile for the feedback controller. A velocity
   * profile, made with an acceleration and a jerk, has none, so it is unchanged.
   *
   * @param maxVelocity Maximum velocity, will be translated to RotationsPerSecond.
   */
  public abstract void setMotionProfileMaxVelocity(AngularVelocity maxVelocity);

  /**
   * Set the maximum acceleration for the trapezoidal profile for the feedback controller.
   *
   * @param maxAcceleration Maximum acceleration, will be translated to RotationsPerSecondPerSecond.
   */
  public abstract void setMotionProfileMaxAcceleration(AngularAcceleration maxAcceleration);

  /**
   * Set the maximum jerk for the trapezoidal profile for the feedback controller. Only a velocity
   * profile, made with an acceleration and a jerk, has one, and a SPARK doesn't apply it.
   *
   * @param maxJerk Maximum jerk, will be translated to RotationsPerSecondPerSecondPerSecond.
   */
  public abstract void setMotionProfileMaxJerk(Velocity<AngularAccelerationUnit> maxJerk);

  /**
   * Set the exponential profile fields.
   *
   * @param kV       kV for the exponential profile.
   * @param kA       kA for the exponential profile.
   * @param maxInput Maximum input for the exponential profile.
   */
  public abstract void setExponentialProfile(OptionalDouble kV, OptionalDouble kA, Optional<Voltage> maxInput);

  /**
   * Set kP for the feedback controller PID.
   *
   * @param kP kP
   */
  public abstract void setKp(double kP);

  /**
   * Set kI for the feedback controller PID.
   *
   * @param kI kI.
   */
  public abstract void setKi(double kI);

  /**
   * Set kD for the feedback controller PID.
   *
   * @param kD kD for the feedback controller PID.
   */
  public abstract void setKd(double kD);

  /**
   * Set the closed loop feedback controller PID.
   *
   * @param kP kP; Proportional scalar.
   * @param kI kI; Integral scalar.
   * @param kD kD; derivative scalar.
   */
  public abstract void setFeedback(double kP, double kI, double kD);

  /**
   * Static feedforward element.
   *
   * @param kS kS; Static feedforward.
   */
  public abstract void setKs(double kS);

  /**
   * Velocity feedforward element.
   *
   * @param kV kV; Velocity feedforward.
   */
  public abstract void setKv(double kV);

  /**
   * Acceleration feedforward element.
   *
   * @param kA kA; Acceleration feedforward.
   */
  public abstract void setKa(double kA);

  /**
   * kSin feedforward element.
   *
   * @param kG kG; Gravity feedforward.
   */
  public abstract void setKg(double kG);

  /**
   * Set the feedforward controller.
   *
   * @param kS kS; Static feedforward.
   * @param kV kV; Velocity feedforward.
   * @param kA kA; Acceleration feedforward.
   * @param kG kG; Gravity feedforward.
   */
  public abstract void setFeedforward(double kS, double kV, double kA, double kG);

  /**
   * Set the stator current limit for the device.
   *
   * @param currentLimit Stator current limit.
   */
  public abstract void setStatorCurrentLimit(Current currentLimit);

  /**
   * Set the supply current limit.
   *
   * @param currentLimit Supply current limit.
   */
  public abstract void setSupplyCurrentLimit(Current currentLimit);

  /**
   * Set the closed loop ramp rate. The ramp rate is how fast the motor can go from 0-100, measured
   * in seconds.
   *
   * @param rampRate Time from 0 to 100.
   */
  public abstract void setClosedLoopRampRate(Time rampRate);

  /**
   * Set the open loop ramp rate. The ramp rate is how fast the motor can go from 0 to 100, measured
   * in Seconds.
   *
   * @param rampRate Time it takes to go from 0 to 100.
   */
  public abstract void setOpenLoopRampRate(Time rampRate);

  /**
   * Set the measurement upper limit, only works if mechanism circumference is defined.
   *
   * @param upperLimit Upper limit, will be translated to meters.
   * @throws SmartMotorControllerConfigurationException if a lower limit is configured and it is
   *                                                    greater than or equal to the new upper
   *                                                    limit.
   */
  public abstract void setMeasurementUpperLimit(Distance upperLimit);

  /**
   * Set the measurement lower limit, only works if mechanism circumference is defined.
   *
   * @param lowerLimit Lower limit, will be translated to meters.
   * @throws SmartMotorControllerConfigurationException if an upper limit is configured and the new
   *                                                    lower limit is greater than or equal to it.
   */
  public abstract void setMeasurementLowerLimit(Distance lowerLimit);

  /**
   * Set the mechanism upper limit.
   *
   * @param upperLimit Upper limit, will be translated to rotations.
   * @throws SmartMotorControllerConfigurationException if a lower limit is configured and it is
   *                                                    greater than or equal to the new upper
   *                                                    limit.
   */
  public abstract void setMechanismUpperLimit(Angle upperLimit);

  /**
   * Set the mechanism lower limit.
   *
   * @param lowerLimit Lower limit, will be translated to rotations.
   * @throws SmartMotorControllerConfigurationException if an upper limit is configured and the new
   *                                                    lower limit is greater than or equal to it.
   */
  public abstract void setMechanismLowerLimit(Angle lowerLimit);

  /**
   * Set the Mechanism limits for the motor controller.
   *
   * @param lower Lower limit, will be translated to rotations.
   * @param upper Upper limit, will be translated to rotations.
   * @throws SmartMotorControllerConfigurationException if both limits are non-null and the lower
   *                                                    limit is greater than or equal to the upper
   *                                                    limit.
   */
  public abstract void setMechanismLimits(Angle lower, Angle upper);

  /**
   * Enable or disable the mechanism/measurement limits in the motor controller.
   *
   * @param enabled Application of the limits
   */
  public abstract void setMechanismLimitsEnabled(boolean enabled);

  /**
   * Update the mechanism gearing used for position/velocity conversions.
   *
   * @param gearing New {@link MechanismGearing} to apply.
   * @implNote Forwards the gearing to all loosely coupled follower motors.
   */
  public abstract void setMechanismGearing(MechanismGearing gearing);

  /**
   * Update the mechanism circumference used for linear position/velocity conversions.
   *
   * @param circumference New mechanism circumference.
   */
  public abstract void setMechanismCircumference(Distance circumference);

  /**
   * Set the closed loop controller slot to use.
   *
   * @param slot Slot to use.
   * @throws IllegalArgumentException if the slot is not supported by the motor controller (e.g.
   *                                  SLOT_3 on a TalonFX or TalonFXS).
   */
  public abstract void setClosedLoopSlot(ClosedLoopControllerSlot slot);

  /**
   * Get the {@link SmartMotorController} temperature.
   *
   * @return {@link Temperature}
   */
  public abstract Temperature getTemperature();

  /**
   * Get the {@link SmartMotorControllerConfig} for the {@link SmartMotorController}
   *
   * @return {@link SmartMotorControllerConfig} used.
   */
  public abstract SmartMotorControllerConfig<?> getConfig();

  /**
   * Get the Motor Controller Object passed into the {@link SmartMotorController}.
   *
   * @return Motor Controller object.
   */
  public abstract Object getMotorController();

  /**
   * Get the motor controller object config generated by {@link SmartMotorController} based off the
   * {@link SmartMotorControllerConfig}
   *
   * @return Motor controller config.
   */
  public abstract Object getMotorControllerConfig();

  /**
   * Get the Mechanism setpoint position.
   *
   * @return Mechanism Setpoint position.
   */
  public Optional<Angle> getMechanismPositionSetpoint() {
    return setpointPosition;
  }

  /**
   * Get the Mechanism setpoint position as a {@link Distance}.
   *
   * @return Measurement setpoint position, empty when there is no position setpoint or the
   *         mechanism circumference is not configured.
   */
  public Optional<Distance> getMeasurementPositionSetpoint() {
    if (setpointPosition.isEmpty() || m_config.getMechanismCircumference().isEmpty()) {
      return Optional.empty();
    }
    return Optional.of(m_config.convertFromMechanism(setpointPosition.get()));
  }

  /**
   * Get the Mechanism velocity setpoint.
   *
   * @return Mechanism velocity setpoint.
   */
  public Optional<AngularVelocity> getMechanismSetpointVelocity() {
    return setpointVelocity;
  }

  /**
   * Get the feedforward {@link Force} last supplied to {@link #setVelocity(AngularVelocity, Force)}
   * or {@link #setVelocity(LinearVelocity, Force)}.
   *
   * @return Setpoint feedforward {@link Force}.
   */
  public Optional<Force> getSetpointFeedforwardForce() {
    return setpointFeedforwardForce;
  }

  /**
   * Get a list of unsupported telemetry fields if any exist.
   *
   * @return Optional list of unsupported telemetry fields.
   */
  public abstract Pair<Optional<List<BooleanTelemetryField>>, Optional<List<DoubleTelemetryField>>> getUnsupportedTelemetryFields();

  /**
   * Get the name of the {@link SmartMotorController}
   *
   * @return {@link String} name if present, else "SmartMotorController"
   */
  public String getName() {
    return m_config.getTelemetryName().orElse("SmartMotorController");
  }

  /**
   * Build a unique {@link Alert} identifier for this motor controller, for use once
   * {@link #m_config} has been assigned by the implementing constructor.
   *
   * <p>The motor controller type and device ID are always included as a prefix, matching how
   * {@link yams.core.exceptions.SmartMotorControllerConfigurationException} messages identify the
   * device, e.g. {@code "TalonFX(3)"}. If a telemetry name is configured, the identifier is
   * {@code motorControllerType(deviceId) + alertType + telemetryName}. Otherwise a random UUID is
   * used in place of the telemetry name so alerts from different motor controllers never collide:
   * {@code motorControllerType(deviceId) + UUID + alertType}.
   *
   * @param motorControllerType Motor controller implementation type, e.g. {@code "TalonFX"}.
   * @param deviceId            CAN device ID of the motor controller.
   * @param alertType           Alert type/qualifier, e.g. {@code "ClosedLoop"}.
   * @return Unique {@link Alert} identifier.
   */
  protected String buildAlertId(String motorControllerType, int deviceId, String alertType) {
    String prefix = motorControllerType + "(" + deviceId + ")";
    return m_config.getTelemetryName().map(name -> prefix + "_" + alertType + "_" + name).orElseGet(() -> prefix + "_" + UUID.randomUUID() + "_" + alertType);
  }

  /**
   * Get the motors of the mechanism this motor controller drives: its own {@link #getDCMotor()} and
   * its loosely coupled followers', except those already given a mechanism of their own. A
   * mechanism simulates every motor with it. A follower's torque is given at this motor's rotor,
   * from the gearing of each, and the free speed is this motor's.
   *
   * @return {@link DCMotor} of every motor on the mechanism.
   */
  public DCMotor getMechanismDCMotor() {
    final DCMotor motor = getDCMotor();
    if (m_looseFollowers.isEmpty() || m_looseFollowers.get().length == 0) {
      return motor;
    }
    final double ratio = m_config.getGearing().getMechanismToRotorRatio();
    double stallTorque = motor.stallTorque;
    double stallCurrent = motor.stallCurrent;
    double freeCurrent = motor.freeCurrent;
    for (var follower : m_looseFollowers.get()) {
      if (follower.m_simulatesMechanism) {
        // It drives its own mechanism, not this one.
        continue;
      }
      final DCMotor followerMotor = follower.getMechanismDCMotor();
      // The follower's torque at the mechanism, given at this motor's rotor.
      stallTorque += followerMotor.stallTorque
          * follower.getConfig().getGearing().getMechanismToRotorRatio() / ratio;
      stallCurrent += followerMotor.stallCurrent;
      freeCurrent += followerMotor.freeCurrent;
    }
    return new DCMotor(
        motor.nominalVoltage, stallTorque, stallCurrent, freeCurrent, motor.freeSpeed, 1);
  }

  /**
   * Set the simulation of the mechanism this motor controller drives, made with {@link
   * #getMechanismDCMotor()}. Each loosely coupled follower reads it, so its encoder follows the
   * mechanism, and its current is not counted again by {@link BatterySim}. A follower that drives a
   * mechanism of its own must be given it first, so it is left out of this one.
   *
   * @param mechanismSupplier Simulation of the mechanism.
   */
  public void setMechanismSimSupplier(SimSupplier mechanismSupplier) {
    setSimSupplier(mechanismSupplier);
    m_simulatesMechanism = true;
    // A motor controller with its own mechanism is not simulated by a leader.
    BatterySim.setSimulatedByLeader(m_batterySimUUID, false);
    m_looseFollowers.ifPresent(followers -> {
      for (var follower : followers) {
        // A follower with its own mechanism keeps simulating it.
        if (!follower.m_simulatesMechanism) {
          follower.follow(this, false);
        }
      }
    });
  }

  /**
   * Read the simulation of a leader whose motor model has this motor, instead of simulating it.
   * Its current is in the leader's, so {@link BatterySim} does not count it again. Its own loosely
   * coupled followers read the leader's simulation too.
   *
   * @param leader Motor controller whose simulation has this motor.
   * @param inverted Whether this motor is inverted from the leader.
   */
  protected void follow(SmartMotorController leader, boolean inverted) {
    setSimSupplier(new FollowerSimSupplier(leader, this, inverted));
    m_iteratedByLeader = true;
    BatterySim.setSimulatedByLeader(m_batterySimUUID, true);
    m_looseFollowers.ifPresent(followers -> {
      for (var follower : followers) {
        if (!follower.m_simulatesMechanism) {
          follower.follow(leader, false);
        }
      }
    });
  }

  /** Close the SMC for unit testing. */
  public void close() {
    if (m_closedLoopControllerThread != null) {
      m_closedLoopControllerThread.stop();
      m_closedLoopControllerThread.close();
      m_closedLoopControllerThread = null;
    }
    m_systemCoreClosedLoopAlert.ifPresent(Alert::close);
    BatterySim.removeCurrent(m_batterySimUUID);
    telemetry.close();
    m_closeHooks.forEach(Runnable::run);
    m_closeHooks.clear();
  }

  @Override
  public String toString() {
    return getName();
  }

  /**
   * Get the active closed loop controller slot.
   *
   * @return Active closed loop controller slot.
   */
  public ClosedLoopControllerSlot getClosedLoopControllerSlot() {
    return m_slot;
  }

  /** Current closed loop controller slot. */
  public enum ClosedLoopControllerSlot {
    /** Slot 0 is the default slot for the closed loop controller. */
    SLOT_0,
    /** Slot 1 is the second slot for the closed loop controller. */
    SLOT_1,
    /** Slot 2 is the third slot for the closed loop controller. */
    SLOT_2,
    /** Slot 3 is the fourth slot for the closed loop controller. */
    SLOT_3
  }
}
