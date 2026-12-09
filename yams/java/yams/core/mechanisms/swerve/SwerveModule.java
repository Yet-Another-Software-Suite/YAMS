// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.swerve;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;

import java.util.NoSuchElementException;
import java.util.Optional;
import java.util.function.Supplier;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Force;
import org.wpilib.units.measure.LinearVelocity;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.gearing.GearBox;
import yams.core.mechanisms.config.SwerveModuleConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.telemetry.MechanismTelemetry;
import yams.core.telemetry.SwerveModuleTelemetry;
import yams.core.telemetry.SwerveModuleTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Swerve Module
 *
 * <p>{@link SwerveModule} coordinates the drive motor (velocity control) and the azimuth (steer)
 * motor (position control) that make up one corner of a swerve drivetrain. On construction it reads
 * the absolute encoder and seeds the azimuth relative encoder so the wheel starts at the correct
 * angle. Each periodic cycle you call {@link #setSwerveModuleState(SwerveModuleVelocity)} to
 * command both motors, and {@link #getState()} / {@link #getPosition()} to read back the current
 * wheel velocity and heading.
 *
 * <h2>Typical usage</h2>
 *
 * <p>In almost every case you should <b>not</b> instantiate {@link SwerveModule} directly. Instead,
 * pass one {@link yams.core.mechanisms.config.SwerveModuleConfig} per corner to
 * {@link yams.core.mechanisms.config.SwerveDriveConfig} and let
 * {@link yams.core.mechanisms.swerve.SwerveDrive} create and manage the modules internally:
 *
 * <pre>{@code
 * SwerveDriveConfig driveConfig = new SwerveDriveConfig()
 *     .withSwerveModuleConfig(frontLeft, frontRight, backLeft, backRight);
 *
 * SwerveDrive swerveDrive = new SwerveDrive(driveConfig);
 * }</pre>
 *
 * <h2>Direct instantiation (advanced)</h2>
 *
 * <p>If you need direct access to a module for example when writing unit tests or custom
 * characterisation routines you can construct one from a fully-configured
 * {@link yams.core.mechanisms.config.SwerveModuleConfig}:
 *
 * <pre>{@code
 * // Assumes 'frontLeftConfig' has already been built with drive/steer motors,
 * // wheel radius, module location, absolute encoder offset, and telemetry name.
 * SwerveModule frontLeft = new SwerveModule(frontLeftConfig);
 *
 * // Command a specific state (angle + speed)
 * SwerveModuleVelocity desiredState = new SwerveModuleVelocity(1.5, Rotation2d.fromDegrees(45));
 * frontLeft.setSwerveModuleState(desiredState);
 *
 * // Read back current state
 * SwerveModuleVelocity current = frontLeft.getState();
 * }</pre>
 */
public class SwerveModule {
  /**
   * Drive motor controller.
   */
  protected final SmartMotorController m_driveMotorController;
  /**
   * Azimuth motor controller.
   */
  protected final SmartMotorController m_azimuthMotorController;
  /**
   * Swerve module configuration.
   */
  private final SwerveModuleConfig m_config;
  /**
   * Mechanism Telemetry, used for the loop time.
   */
  private final MechanismTelemetry m_telemetry = new MechanismTelemetry();
  /**
   * Absolute encoder angle, and drive/azimuth motor controller telemetry.
   */
  private SwerveModuleTelemetry m_swerveModuleTelemetry;
  /**
   * Absolute encoder angle without any offsets applied.
   */
  private final Supplier<Angle> m_azimuthEncoderWithoutOffsets;
  /** Azimuth angle at the last {@link #getPosition()} call, to accumulate continuous azimuth turns. */
  private Rotation2d m_lastAzimuthAngle;
  /** Azimuth angle turned so far, for removing steer to drive coupling from the wheel distance. */
  private Angle m_azimuthTravel = Rotations.zero();

  /**
   * Create a SwerveModule.
   *
   * @param config {@link SwerveModuleConfig} for the module.
   * @throws NoSuchElementException                     if the drive or azimuth motor controller is
   *                                                    not set in the config.
   * @throws IllegalArgumentException                   if the config has no telemetry name.
   * @throws IllegalArgumentException                   if the config has no location.
   * @throws SmartMotorControllerConfigurationException if the azimuth motor controller has an
   *                                                    external encoder configured but external
   *                                                    feedback is not enabled with
   *                                                    {@code withUseExternalFeedbackEncoder(true)}.
   */
  public SwerveModule(SwerveModuleConfig config) {
    m_config = config;
    m_driveMotorController = config.getDriveMotor();
    m_azimuthMotorController = config.getAzimuthMotor();
    if (m_config.getTelemetryName().isEmpty()) {
      throw new IllegalArgumentException("SwerveModuleConfig must have a telemetry name!");
    }
    if (m_config.getLocation().isEmpty()) {
      throw new IllegalArgumentException("SwerveModuleConfig must have a position!");
    }
    if (m_azimuthMotorController.getConfig().getExternalEncoder().isPresent() && !m_azimuthMotorController.getConfig().getUseExternalFeedback()) {
      throw new SmartMotorControllerConfigurationException("External encoder cannot be used without external feedback", "External encoder could not be used", "withUseExternalFeedbackEncoder(true)");
    }
    seedAzimuthEncoder();
    m_azimuthEncoderWithoutOffsets = config.getRawAbsoluteEncoderAngle();
  }

  /**
   * Setup telemetry for the module; the {@link SwerveModuleTelemetry} config used is either the one
   * supplied via {@link SwerveModuleConfig#withTelemetry(String, SwerveModuleTelemetryConfig)} or a
   * default built from {@link SwerveModuleConfig#getTelemetryVerbosity()} (defaulting to
   * {@link TelemetryVerbosity#HIGH}).
   *
   * @param mechName Telemetry name of the parent {@link SwerveDrive}.
   */
  public void setupTelemetry(String mechName) {
    m_telemetry.setupTelemetry(mechName + "/modules/" + getName());
    var cfg = m_config.getSwerveModuleTelemetryConfig().orElseGet(() -> new SwerveModuleTelemetryConfig().withTelemetryVerbosity(m_config.getTelemetryVerbosity().orElse(TelemetryVerbosity.HIGH)));
    m_swerveModuleTelemetry = new SwerveModuleTelemetry(cfg);
    m_swerveModuleTelemetry.setupTelemetry(mechName, this);
  }

  /**
   * Get the absolute encoder angle without any offsets applied.
   *
   * @return {@link Angle} of the absolute encoder without offsets.
   */
  public Angle getRawAbsoluteEncoderAngle() {
    return m_azimuthEncoderWithoutOffsets.get();
  }

  /**
   * Get the absolute encoder offset, the reading with the wheel facing forwards and bevel to the
   * left.
   *
   * @return The absolute encoder offset, zero if none was set.
   */
  public Angle getAbsoluteEncoderOffset() {
    return m_config.getAbsoluteEncoderOffset().orElse(Rotations.zero());
  }

  /**
   * Change the absolute encoder offset while the robot runs, such as from the
   * {@code absoluteEncoderOffset} entry in the module's tuning table. With the absolute encoder
   * plugged into the azimuth motor controller, its config is applied again with the new zero
   * offset, which can take a moment, so change it with the robot disabled. The azimuth encoder is
   * then seeded from the absolute encoder again.
   *
   * @param offset The absolute encoder's reading with the wheel facing forwards and bevel to the
   *               left.
   */
  public void setAbsoluteEncoderOffset(Angle offset) {
    m_config.withAbsoluteEncoderOffset(offset);
    var azimuthConfig = m_azimuthMotorController.getConfig();
    if (azimuthConfig.getExternalEncoder().isPresent()) {
      m_azimuthMotorController.applyConfig(azimuthConfig);
    }
    seedAzimuthEncoder();
  }

  /** Seed the azimuth encoder with the absolute encoder angle. */
  public void seedAzimuthEncoder() {
    if (RobotBase.isReal() && (m_azimuthMotorController.getConfig().getExternalEncoder().isEmpty() || !m_azimuthMotorController.getConfig().getUseExternalFeedback())) {
      m_azimuthMotorController.setEncoderPosition(m_config.getAbsoluteEncoderAngle());
    }
  }

  /**
   * Get the name of the module.
   *
   * @return Name of the module.
   */
  public String getName() {
    return m_config.getTelemetryName().orElseThrow();
  }

  /**
   * Get the {@link SwerveModuleConfig} for the module.
   *
   * @return {@link SwerveModuleConfig} for the module.
   */
  public SwerveModuleConfig getConfig() {
    return m_config;
  }

  /**
   * Get the absolute encoder's vendor object (see {@link SwerveModuleConfig#getAbsoluteEncoder()}),
   * for settings YAMS does not cover. Cast it to the encoder's class, such as
   * {@code (CANcoder) module.getAbsoluteEncoder().orElseThrow()}.
   *
   * @return The absolute encoder's vendor object, or empty if the config was given only an angle
   *     supplier.
   */
  public Optional<Object> getAbsoluteEncoder() {
    return m_config.getAbsoluteEncoder();
  }

  /**
   * Turn the wheel to the given angle without driving it, as for locking the drive in place or
   * tuning the azimuth motor. The velocity deadband, which holds a wheel commanded too slowly to
   * steer by where it is, does not apply (see {@link SwerveModuleConfig#getLockedState(Rotation2d, SwerveModuleVelocityWithAzimuth)}).
   *
   * @param angle Angle to turn the wheel to.
   * @return The zero speed {@link SwerveModuleVelocity} the module was set to.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured (e.g. via
   *                                                    {@link SwerveModuleConfig#withWheelRadius(org.wpilib.units.measure.Distance)}).
   */
  public SwerveModuleVelocity setAzimuthAngle(Rotation2d angle) {
    final SwerveModuleVelocity state = m_config.getLockedState(angle, getState());
    m_driveMotorController.setVelocity(MetersPerSecond.of(0).plus(getCouplingVelocity()));
    m_azimuthMotorController.setPosition(state.angle.getMeasure());
    return state;
  }

  /**
   * Set the {@link SwerveModuleVelocity} of the module, optionally forcing it: a forced state is sent
   * exactly as given, without optimization, the velocity deadband or cosine compensation, so even a
   * slow speed such as 0.1 m/s is driven, as drive tuning needs.
   *
   * @param state State to set.
   * @param force Send the state exactly as given. Otherwise it is optimized with
   *              {@link SwerveModuleConfig#getOptimizedState(SwerveModuleVelocity, SwerveModuleVelocityWithAzimuth)}.
   * @return The {@link SwerveModuleVelocity} sent.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured (e.g. via
   *                                                    {@link SwerveModuleConfig#withWheelRadius(org.wpilib.units.measure.Distance)}).
   */
  public SwerveModuleVelocity setSwerveModuleState(SwerveModuleVelocity state, boolean force) {
    if (!force) {
      state = m_config.getOptimizedState(state, getState());
    }
    m_driveMotorController.setVelocity(MetersPerSecond.of(state.velocity).plus(getCouplingVelocity()));
    m_azimuthMotorController.setPosition(state.angle.getMeasure());
    return state;
  }

  /**
   * Set the {@link SwerveModuleVelocity} of the module.
   *
   * @param state State to set.
   * @return The optimized {@link SwerveModuleVelocity}.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured (e.g. via
   *                                                    {@link SwerveModuleConfig#withWheelRadius(org.wpilib.units.measure.Distance)}).
   */
  public SwerveModuleVelocity setSwerveModuleState(SwerveModuleVelocity state) {
    return setSwerveModuleState(state, false);
  }

  /**
   * Set the {@link SwerveModuleVelocity} of the module with an additional drive wheel feedforward
   * {@link Force} applied on top, e.g. from a PathPlanner set-point generator.
   *
   * @param state            State to set.
   * @param feedforwardForce Feedforward {@link Force} applied at the drive wheel, in the direction
   *                         of travel of the requested state. It is reversed along with the drive
   *                         direction when optimization turns the wheel around, and scaled by
   *                         the cosine compensation factor when that is enabled.
   * @return The optimized {@link SwerveModuleVelocity}.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured (e.g. via
   *                                                    {@link SwerveModuleConfig#withWheelRadius(org.wpilib.units.measure.Distance)}).
   */
  public SwerveModuleVelocity setSwerveModuleState(SwerveModuleVelocity state, Force feedforwardForce) {
    final Rotation2d requestedAngle = state.angle;
    state = m_config.getOptimizedState(state, getState());
    // Optimization may point the wheel the opposite way and reverse the drive motor. The force was
    // given along the requested direction, so it must reverse too or it would fight the motion.
    // Compare angles rather than velocity signs so the flip is caught even when starting from rest.
    if (state.angle.minus(requestedAngle).getCos() < 0) {
      feedforwardForce = feedforwardForce.unaryMinus();
    }
    // Scale the force like the drive velocity, so a wheel still turning toward its target does not
    // push at full strength in the wrong direction.
    feedforwardForce = feedforwardForce.times(m_config.getCosineCompensationScalar(state.angle));
    m_driveMotorController.setVelocity(MetersPerSecond.of(state.velocity).plus(getCouplingVelocity()), feedforwardForce);
    m_azimuthMotorController.setPosition(state.angle.getMeasure());
    return state;
  }

  /**
   * Get the {@link SwerveModuleVelocity} of the module, with how fast its azimuth is turning.
   *
   * @return {@link SwerveModuleVelocityWithAzimuth} of the module.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured (e.g. via
   *                                                    {@link SwerveModuleConfig#withWheelRadius(org.wpilib.units.measure.Distance)}).
   */
  public SwerveModuleVelocityWithAzimuth getState() {
    return new SwerveModuleVelocityWithAzimuth(m_driveMotorController.getMeasurementVelocity().minus(getCouplingVelocity()), new Rotation2d(m_azimuthMotorController.getMechanismPosition()),
        m_azimuthMotorController.getMechanismVelocity());
  }

  /**
   * Get the {@link SwerveModulePosition} of the module.
   *
   * @return {@link SwerveModulePosition} of the module.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured (e.g. via
   *                                                    {@link SwerveModuleConfig#withWheelRadius(org.wpilib.units.measure.Distance)}).
   */
  public SwerveModulePosition getPosition() {
    final Rotation2d azimuthAngle = new Rotation2d(m_azimuthMotorController.getMechanismPosition());
    if (m_lastAzimuthAngle != null) {
      m_azimuthTravel = m_azimuthTravel.plus(azimuthAngle.minus(m_lastAzimuthAngle).getMeasure());
    }
    m_lastAzimuthAngle = azimuthAngle;
    return new SwerveModulePosition(m_driveMotorController.getMeasurementPosition().minus(getCouplingDistance(m_azimuthTravel)), azimuthAngle);
  }

  /**
   * Wheel angle the drive gearing turns when the azimuth turns by {@code azimuthAngle} with the drive
   * motor still, from {@link SwerveModuleConfig#withCouplingRatio(GearBox)}.
   *
   * @param azimuthAngle  Angle the azimuth turned.
   * @param couplingRatio Coupling from the drive motor (input) to the azimuth (output).
   * @return Wheel angle caused by the coupling.
   */
  private Angle getCoupledWheelAngle(Angle azimuthAngle, GearBox couplingRatio) {
    return azimuthAngle.times(couplingRatio.getOutputToInputConversionFactor()).times(m_driveMotorController.getConfig().getGearing().getRotorToMechanismRatio());
  }

  /**
   * Wheel distance the drive gearing covers when the azimuth turns by {@code azimuthAngle}.
   *
   * @param azimuthAngle Angle the azimuth turned.
   * @return Wheel distance caused by the coupling, zero if coupling is not compensated.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured.
   */
  private Distance getCouplingDistance(Angle azimuthAngle) {
    return m_config.getCouplingRatio().map(couplingRatio -> m_driveMotorController.getConfig().convertFromMechanism(getCoupledWheelAngle(azimuthAngle, couplingRatio))).orElse(Meters.zero());
  }

  /**
   * Wheel speed the drive gearing produces from the azimuth turning at its current rate.
   *
   * @return Wheel speed caused by the coupling, zero if coupling is not compensated.
   * @throws SmartMotorControllerConfigurationException if the drive motor has no mechanism
   *                                                    circumference configured.
   */
  public LinearVelocity getCouplingVelocity() {
    return m_config.getCouplingRatio().map(couplingRatio -> {
      final AngularVelocity coupledWheelVelocity = m_azimuthMotorController.getMechanismVelocity().times(couplingRatio.getOutputToInputConversionFactor()).times(m_driveMotorController.getConfig().getGearing().getRotorToMechanismRatio());
      return m_driveMotorController.getConfig().convertFromMechanism(coupledWheelVelocity);
    }).orElse(MetersPerSecond.zero());
  }

  /** Update the telemetry of the module. */
  public synchronized void updateTelemetry() {
    m_driveMotorController.updateTelemetry();
    m_azimuthMotorController.updateTelemetry();
    m_swerveModuleTelemetry.publish(this);
    m_telemetry.updateLoopTime();
  }

  /**
   * Update the simulation of the module. Holds the module's lock, as {@link #updateTelemetry()} does, so it can run
   * from its own thread. The motor controllers are not thread safe.
   */
  public synchronized void simIterate() {
    m_driveMotorController.simIterate();
    m_azimuthMotorController.simIterate();
  }

  /**
   * Get the azimuth {@link SmartMotorController}.
   *
   * @return Azimuth {@link SmartMotorController}.
   */
  public SmartMotorController getAzimuthMotorController() {
    return m_azimuthMotorController;
  }

  /**
   * Get the drive {@link SmartMotorController}.
   *
   * @return Drive {@link SmartMotorController}.
   */
  public SmartMotorController getDriveMotorController() {
    return m_driveMotorController;
  }
}
