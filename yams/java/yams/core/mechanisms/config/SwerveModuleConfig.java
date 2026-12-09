// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.config;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;

import java.util.NoSuchElementException;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.swerve.SwerveModule;
import yams.core.mechanisms.swerve.SwerveModuleVelocityWithAzimuth;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.SmartMotorControllerConfig;
import yams.core.telemetry.SwerveModuleTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Swerve Module
 *
 * <h2>Configuration Example</h2>
 *
 * <p>The following example shows how to build a complete {@link SwerveModuleConfig} for a single
 * swerve module using TalonFX motors and a CANcoder absolute encoder.
 *
 * <pre>{@code
 * import static org.wpilib.units.Units.*;
 * import com.ctre.phoenix6.hardware.TalonFX;
 * import com.ctre.phoenix6.hardware.CANcoder;
 * import org.wpilib.math.system.DCMotor;
 * import yams.core.motorcontrollers.SmartMotorControllerConfig;
 * import yams.core.motorcontrollers.enums.ControlMode;
 * import yams.core.motorcontrollers.SmartMotorController;
 * import yams.core.motorcontrollers.remote.TalonFXWrapper;
 * import yams.core.mechanisms.config.SwerveModuleConfig;
 * import yams.core.gearing.GearBox;
 *
 * // Drive motor: velocity closed-loop control (e.g. L2 Falcon gearing 6.75:1)
 * SmartMotorControllerConfig driveConfig = new SmartMotorControllerConfig()
 *     .withMotorInverted(false)
 *     .withStatorCurrentLimit(Amps.of(50))
 *     .withGearing(new GearBox(new double[]{6.75}))
 *     .withClosedLoopController(0.05, 0.0, 0.001)
 *     .withControlMode(ControlMode.CLOSED_LOOP);
 *
 * // Steer (azimuth) motor: position closed-loop control (e.g. 12.8:1 reduction)
 * SmartMotorControllerConfig steerConfig = new SmartMotorControllerConfig()
 *     .withMotorInverted(true)
 *     .withStatorCurrentLimit(Amps.of(30))
 *     .withGearing(new GearBox(new double[]{12.8}))
 *     .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
 *     .withClosedLoopController(5.0, 0.0, 0.1)
 *     .withControlMode(ControlMode.CLOSED_LOOP);
 *
 * // Create motor controller instances directly
 * SmartMotorController driveMotor = new TalonFXWrapper(new TalonFX(1), DCMotor.getKrakenX60(1),
 * driveConfig); SmartMotorController steerMotor = new TalonFXWrapper(new TalonFX(2),
 * DCMotor.getFalcon500(1), steerConfig);
 *
 * // Assemble the module config (front-left corner, 0.2 m from centre each axis)
 * CANcoder cancoder = new CANcoder(10);
 * SwerveModuleConfig frontLeftConfig = new SwerveModuleConfig(driveMotor, steerMotor)
 *     .withWheelRadius(Inches.of(2))
 *     .withLocation(Meters.of(0.2), Meters.of(0.2))     // front, left
 *     .withAbsoluteEncoder(cancoder)
 *     .withAbsoluteEncoderOffset(Rotations.of(0.25))    // bevel-left zero offset
 *     .withCosineCompensation(true)
 *     .withOptimization(true)
 *     .withTelemetry("FrontLeft", TelemetryVerbosity.HIGH);
 * }</pre>
 */
public class SwerveModuleConfig {
  /**
   * {@link SmartMotorController} for the {@link SwerveModule}
   */
  private Optional<SmartMotorController> driveMotor = Optional.empty();
  /**
   * {@link SmartMotorController} for the {@link SwerveModule}
   */
  private Optional<SmartMotorController> azimuthMotor = Optional.empty();
  /**
   * Telemetry name.
   */
  private Optional<String> telemetryName = Optional.empty();
  /**
   * Telemetry verbosity
   */
  private Optional<TelemetryVerbosity> telemetryVerbosity = Optional.empty();
  /**
   * User specified {@link SwerveModuleTelemetryConfig}, takes precedence over
   * {@link #telemetryVerbosity} if present.
   */
  private Optional<SwerveModuleTelemetryConfig> specifiedTelemetryConfig = Optional.empty();
  /**
   * Absolute encoder supplier for the azimuth {@link SmartMotorController}.
   */
  private Optional<Supplier<Angle>> absoluteEncoderSupplier = Optional.empty();
  /**
   * The vendor object of an absolute encoder read through {@link #absoluteEncoderSupplier}, if one
   * was given with {@link #withAbsoluteEncoder(Object, Supplier)}.
   */
  private Optional<Object> absoluteEncoderDevice = Optional.empty();
  /**
   * Absolute encoder offset for the azimuth {@link SmartMotorController} to 0 with the bevel facing
   * left.
   */
  private Optional<Angle> absoluteEncoderOffset = Optional.empty();
  /**
   * Gearbox for the absolute encoder.
   */
  private GearBox absoluteEncoderGearbox = new GearBox(new double[] {1});
  /**
   * Swerve module state optimization using
   * {@link org.wpilib.math.kinematics.SwerveModuleVelocity#optimize(Rotation2d)}.
   */
  private boolean swerveModuleStateOptimization = true;
  /**
   * Swerve module cosine compensation.
   */
  private boolean cosineCompensation = false;
  /**
   * Steer to drive coupling of the {@link SwerveModule}, from the drive motor (input) to the azimuth
   * (output). Empty when not compensated.
   */
  private Optional<GearBox> couplingRatio = Optional.empty();
  /**
   * Wheel speed at or below which the module stops and holds its angle, see {@link #withVelocityDeadband}.
   */
  private Optional<LinearVelocity> velocityDeadband = Optional.of(MetersPerSecond.of(0.1));
  /** Angle the wheel was last sent to by {@link #getOptimizedState}, or null before the first. */
  private Rotation2d lastCommandedAngle;
  /**
   * Distance from the center of rotation for the {@link SwerveModule}.
   */
  private Optional<Translation2d> distanceFromCenterOfRotation = Optional.empty();
  /**
   * Absolute encoder for the azimuth {@link SmartMotorController}, must be of the same vendor as
   * the azimuth motor.
   */
  private Optional<Object> absoluteEncoder = Optional.empty();
  /**
   * Wheel circumference for the drive {@link SmartMotorController}.
   */
  private Optional<Distance> wheelCircumference = Optional.empty();

  /**
   * Create the {@link SwerveModuleConfig} for the {@link SwerveModule}
   *
   * @param drive   Drive motor controller.
   * @param azimuth Azimuth motor controller.
   */
  public SwerveModuleConfig(SmartMotorController drive, SmartMotorController azimuth) {
    this.driveMotor = Optional.ofNullable(drive);
    this.azimuthMotor = Optional.ofNullable(azimuth);
  }

  /**
   * Create the {@link SwerveModuleConfig} for the {@link SwerveModule}
   *
   * @implNote Required to use
   *           {@link #withSmartMotorController(SmartMotorController, SmartMotorController)} BEFORE passed into {@link SwerveModule}
   */
  public SwerveModuleConfig() {
  }

  /**
   * Copy constructor.
   *
   * @param cfg Config to copy.
   */
  private SwerveModuleConfig(SwerveModuleConfig cfg) {
    this.driveMotor = cfg.driveMotor;
    this.azimuthMotor = cfg.azimuthMotor;
    this.telemetryName = cfg.telemetryName;
    this.telemetryVerbosity = cfg.telemetryVerbosity;
    this.specifiedTelemetryConfig = cfg.specifiedTelemetryConfig;
    this.absoluteEncoderSupplier = cfg.absoluteEncoderSupplier;
    this.absoluteEncoderDevice = cfg.absoluteEncoderDevice;
    this.absoluteEncoderOffset = cfg.absoluteEncoderOffset;
    this.absoluteEncoderGearbox = cfg.absoluteEncoderGearbox;
    this.swerveModuleStateOptimization = cfg.swerveModuleStateOptimization;
    this.cosineCompensation = cfg.cosineCompensation;
    this.couplingRatio = cfg.couplingRatio;
    this.velocityDeadband = cfg.velocityDeadband;
    this.distanceFromCenterOfRotation = cfg.distanceFromCenterOfRotation;
    this.absoluteEncoder = cfg.absoluteEncoder;
    this.wheelCircumference = cfg.wheelCircumference;
  }

  @Override
  public SwerveModuleConfig clone() {
    return new SwerveModuleConfig(this);
  }

  /**
   * Set the {@link SmartMotorController} for the {@link SwerveModule}.
   *
   * @param driveMotor   {@link SmartMotorController} for the drive motor.
   * @param azimuthMotor {@link SmartMotorController} for the azimuth motor.
   * @return {@link SwerveModuleConfig} for chaining.
   * @throws IllegalStateException if the drive or azimuth motor controller was already set, either
   *                               by
   *                               {@link #SwerveModuleConfig(SmartMotorController, SmartMotorController)} or a previous call to this method.
   */
  public SwerveModuleConfig withSmartMotorController(SmartMotorController driveMotor, SmartMotorController azimuthMotor) {
    if (this.driveMotor.isPresent()) {
      throw new IllegalStateException("Drive motor controller already set.");
    }
    if (this.azimuthMotor.isPresent()) {
      throw new IllegalStateException("Azimuth motor controller already set.");
    }
    this.driveMotor = Optional.of(driveMotor);
    this.azimuthMotor = Optional.of(azimuthMotor);
    absoluteEncoder.ifPresent(this::withAbsoluteEncoder);
    wheelCircumference.ifPresent(circumference -> driveMotor.getConfig().withMechanismCircumference(circumference));
    return this;
  }

  /**
   * Cosine compensation for the {@link SwerveModule}, adjusting the velocity by the cosine of the
   * (current_angle-desired_angle).
   *
   * @param compensate Enable or disable cosine compensation.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withCosineCompensation(boolean compensate) {
    this.cosineCompensation = compensate;
    return this;
  }

  /**
   * Set the steer to drive coupling ratio, compensated as in the CTRE swerve API. On most modules the
   * drive gearing turns the wheel when the azimuth rotates, even with the drive motor still, so
   * steering alone would drive the wheel and skew its speed and odometry. With the ratio set, the
   * drive setpoint includes the motion steering causes, and it is removed from the measured wheel
   * speed and distance.
   *
   * @param couplingRatio Coupling as a {@link GearBox} from the drive motor (input) to the azimuth
   *                      (output): the drive motor rotations caused by one azimuth rotation with the
   *                      wheel held still are its reduction, e.g.
   *                      {@code GearBox.fromReductionStages(kCoupleRatio)} with {@code kCoupleRatio} from
   *                      CTRE Tuner X.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withCouplingRatio(GearBox couplingRatio) {
    this.couplingRatio = Optional.ofNullable(couplingRatio);
    return this;
  }

  /**
   * Set the steer to drive coupling ratio as a single reduction; see
   * {@link #withCouplingRatio(GearBox)}.
   *
   * @param driveMotorRotationsPerAzimuthRotation Drive motor rotations caused by one azimuth rotation
   *                                              with the wheel held still, e.g. {@code kCoupleRatio}
   *                                              from CTRE Tuner X. 0 disables coupling
   *                                              compensation.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withCouplingRatio(double driveMotorRotationsPerAzimuthRotation) {
    // A 0 reduction would make an infinite GearBox (1 / 0), so treat it as no coupling instead.
    if (driveMotorRotationsPerAzimuthRotation == 0) {
      this.couplingRatio = Optional.empty();
      return this;
    }
    return withCouplingRatio(GearBox.fromReductionStages(driveMotorRotationsPerAzimuthRotation));
  }

  /**
   * Get the steer to drive coupling ratio.
   *
   * @return Coupling from the drive motor (input) to the azimuth (output), or empty if coupling is not
   *         compensated.
   */
  public Optional<GearBox> getCouplingRatio() {
    return couplingRatio;
  }

  /**
   * Set the absolute encoder for the azimuth {@link SmartMotorController} if it's the SAME VENDOR,
   * only.
   *
   * @param absoluteEncoder Same vendor, absolute encoder for the {@link SmartMotorController}
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withAbsoluteEncoder(Object absoluteEncoder) {
    this.absoluteEncoder = Optional.ofNullable(absoluteEncoder);
    this.absoluteEncoderSupplier = Optional.empty();
    this.absoluteEncoderDevice = Optional.empty();
    azimuthMotor.ifPresent(azimuthMotor -> azimuthMotor.getConfig().withExternalEncoder(absoluteEncoder));
    return this;
  }

  /**
   * Set the distance from the center of rotation for the {@link SwerveModule}.
   *
   * @param front Distance from the front of the robot, will be converted to Meters. (The X
   *              location)
   * @param left  Distance from the left of the robot, will be converted to Meters. (The Y location)
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withDistanceFromCenterOfRotation(Distance front, Distance left) {
    distanceFromCenterOfRotation = Optional.of(new Translation2d(front, left));
    return this;
  }

  /**
   * Set the location for the {@link SwerveModule} in Meters from the center of rotation.
   *
   * @param location Location of the {@link SwerveModule} in meters from the center of rotation.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withLocation(Translation2d location) {
    distanceFromCenterOfRotation = Optional.of(location);
    return this;
  }

  /**
   * Set the distance from the center of rotation for the {@link SwerveModule}.
   *
   * @param front Distance from the front of the robot, will be converted to meters. (The X
   *              location)
   * @param left  Distance from the left of the robot, will be converted to meters. (The Y location)
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withLocation(Distance front, Distance left) {
    return withDistanceFromCenterOfRotation(front, left);
  }

  /**
   * Set the location for the {@link SwerveModule} using polar coordinates.
   *
   * @param distance Distance from the center of rotation will be converted to meters.
   * @param angle    Angle from the center of rotation.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withLocation(Distance distance, Angle angle) {
    distanceFromCenterOfRotation = Optional.of(new Translation2d(distance.in(Meters), new Rotation2d(angle)));
    return this;
  }

  /**
   * Supply a non-alike vendor absolute encoder for the azimuth {@link SmartMotorController}.
   *
   * @param locationProvider Provides the Rotation for the azimuth {@link SmartMotorController}.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withAbsoluteEncoder(Supplier<Angle> locationProvider) {
    absoluteEncoderSupplier = Optional.ofNullable(locationProvider);
    absoluteEncoderDevice = Optional.empty();
    return this;
  }

  /**
   * Supply a non-alike vendor absolute encoder for the azimuth {@link SmartMotorController}, like
   * {@link #withAbsoluteEncoder(Supplier)}, and keep the encoder's vendor object so
   * {@link SwerveModule#getAbsoluteEncoder()} can return it.
   *
   * @param absoluteEncoder  The absolute encoder's vendor object, such as a {@code CANcoder}.
   * @param locationProvider Provides the Rotation for the azimuth {@link SmartMotorController}.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withAbsoluteEncoder(Object absoluteEncoder, Supplier<Angle> locationProvider) {
    withAbsoluteEncoder(locationProvider);
    absoluteEncoderDevice = Optional.ofNullable(absoluteEncoder);
    return this;
  }

  /**
   * Get the absolute encoder's vendor object: the one given with
   * {@link #withAbsoluteEncoder(Object, Supplier)}, the same vendor one given with
   * {@link #withAbsoluteEncoder(Object)}, or else the azimuth motor's external encoder.
   *
   * @return The absolute encoder's vendor object, or empty if there is none.
   */
  public Optional<Object> getAbsoluteEncoder() {
    return absoluteEncoderDevice.or(() -> absoluteEncoder)
        .or(() -> azimuthMotor.flatMap(motor -> motor.getConfig().getExternalEncoder()));
  }

  /**
   * Supply a non-alike vendor absolute encoder for the azimuth {@link SmartMotorController}.
   *
   * @param rotationSupplier Provides the Rotation for the azimuth {@link SmartMotorController}.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withAbsoluteEncoder(DoubleSupplier rotationSupplier) {
    if (rotationSupplier != null) {
      return withAbsoluteEncoder(() -> Rotations.of(rotationSupplier.getAsDouble()));
    }
    return this;
  }

  /**
   * Set the gearing of the absolute encoder if it's not 1:1.
   *
   * @param gearing {@link GearBox} for the absolute encoder to get the azimuth angle.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withAbsoluteEncoderGearing(GearBox gearing) {
    absoluteEncoderGearbox = gearing;
    if (azimuthMotor.isPresent()) {
      SmartMotorControllerConfig<?> azimuthConfig = azimuthMotor.orElseThrow().getConfig();
      if (azimuthConfig.getExternalEncoder().isPresent()) {
        azimuthConfig.withExternalEncoderGearing(new MechanismGearing(gearing));
      }
    }
    return this;
  }

  /**
   * Set the absolute encoder offset for the azimuth {@link SmartMotorController} so that the
   * absolute encoder reads 0 while the wheel is facing forwards and bevel to the left.
   *
   * @param offset Offset for the absolute encoder.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withAbsoluteEncoderOffset(Angle offset) {
    absoluteEncoderOffset = Optional.ofNullable(offset);

    if (azimuthMotor.isPresent()) {
      SmartMotorControllerConfig<?> azimuthConfig = azimuthMotor.orElseThrow().getConfig();
      if (azimuthConfig.getExternalEncoder().isPresent()) {
        azimuthConfig.withExternalEncoderZeroOffset(offset);
      }
    }
    return this;
  }

  /**
   * Get the absolute encoder offset, the reading with the wheel facing forwards and bevel to the
   * left.
   *
   * @return The absolute encoder offset, or empty if none was set.
   */
  public Optional<Angle> getAbsoluteEncoderOffset() {
    return absoluteEncoderOffset;
  }

  /**
   * Set the wheel radius for the {@link SmartMotorController}, ideally should be set inside the
   * drive motor {@link SmartMotorControllerConfig}
   *
   * @param radius Radius of the wheel.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withWheelRadius(Distance radius) {
    wheelCircumference = Optional.ofNullable(radius.times(2.0).times(Math.PI));
    driveMotor.ifPresent(driveMotor -> driveMotor.getConfig().withMechanismCircumference(radius.times(2.0).times(Math.PI)));
    return this;
  }

  /**
   * Set the wheel diameter for the {@link SmartMotorController}, ideally should be set inside the
   * drive motor {@link SmartMotorControllerConfig}.
   *
   * @param diameter Diameter of the wheel.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withWheelDiameter(Distance diameter) {
    wheelCircumference = Optional.ofNullable(diameter.times(Math.PI));
    driveMotor.ifPresent(driveMotor -> driveMotor.getConfig().withMechanismCircumference(diameter.times(Math.PI)));
    return this;
  }

  /**
   * Set the velocity deadband: a requested wheel speed at or below it is too slow to steer by, so the
   * module stops and holds its angle instead of turning toward controller noise.
   *
   * @param speed Velocity deadband, or null to always steer.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withVelocityDeadband(LinearVelocity speed) {
    velocityDeadband = Optional.ofNullable(speed);
    return this;
  }

  /**
   * Use {@link org.wpilib.math.kinematics.SwerveModuleVelocity#optimize(Rotation2d)} to optimize
   * each state: turn the wheel at most 90 degrees and reverse the drive instead. A wheel keeps the
   * orientation it was last sent to unless the other is clearly better, so a wheel that is still
   * turning does not reverse back and forth.
   *
   * @param swerveModuleStateOptimization True to enable optimization, false otherwise.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withOptimization(boolean swerveModuleStateOptimization) {
    this.swerveModuleStateOptimization = swerveModuleStateOptimization;
    return this;
  }

  /**
   * Configure telemetry for the {@link SwerveModule} mechanism.
   *
   * @param telemetryName      Telemetry NetworkTable name to appear under "SmartDashboard/"
   * @param telemetryVerbosity Telemetry verbosity to apply.
   * @return {@link ArmConfig} for chaining.
   */
  public SwerveModuleConfig withTelemetry(String telemetryName, TelemetryVerbosity telemetryVerbosity) {
    this.telemetryName = Optional.ofNullable(telemetryName);
    this.telemetryVerbosity = Optional.ofNullable(telemetryVerbosity);
    return this;
  }

  /**
   * Configure telemetry for the {@link SwerveModule} mechanism with a
   * {@link SwerveModuleTelemetryConfig}.
   *
   * @param telemetryName   Telemetry NetworkTable name to appear under "SmartDashboard/"
   * @param telemetryConfig Config that specifies what to log.
   * @return {@link SwerveModuleConfig} for chaining.
   */
  public SwerveModuleConfig withTelemetry(String telemetryName, SwerveModuleTelemetryConfig telemetryConfig) {
    this.telemetryName = Optional.ofNullable(telemetryName);
    this.telemetryVerbosity = Optional.of(TelemetryVerbosity.HIGH);
    this.specifiedTelemetryConfig = Optional.ofNullable(telemetryConfig);
    return this;
  }

  /**
   * Get the user specified {@link SwerveModuleTelemetryConfig}, if configured via
   * {@link #withTelemetry(String, SwerveModuleTelemetryConfig)}.
   *
   * @return {@link SwerveModuleTelemetryConfig} if configured.
   */
  public Optional<SwerveModuleTelemetryConfig> getSwerveModuleTelemetryConfig() {
    return specifiedTelemetryConfig;
  }

  /**
   * Get the absolute encoder angle for the azimuth {@link SmartMotorController}.
   *
   * @return Absolute encoder {@link Angle}.
   * @throws NoSuchElementException if no azimuth motor controller is set, even when an
   *                                absolute encoder supplier is configured.
   */
  public Angle getAbsoluteEncoderAngle() {
    return absoluteEncoderSupplier.map(angleSupplier -> angleSupplier.get().times(absoluteEncoderGearbox.getInputToOutputConversionFactor()).minus(absoluteEncoderOffset.orElse(Rotations.of(0)))).orElse(azimuthMotor.orElseThrow()
        .getMechanismPosition());
  }

  /**
   * Get the absolute encoder angle as a supplier without offsets applied.
   *
   * @return {@link Supplier<Angle>} for the absolute encoder angle without offsets.
   * @throws NoSuchElementException if no absolute encoder supplier is configured and no
   *                                azimuth motor controller is set.
   */
  public Supplier<Angle> getRawAbsoluteEncoderAngle() {
    if (absoluteEncoderSupplier.isPresent()) {
      return absoluteEncoderSupplier.get();
    } else {
      // The offset is read each time, so a new one (SwerveModule#setAbsoluteEncoderOffset) applies at once.
      return () -> {
        var offset = RobotBase.isSimulation() ? Rotations.zero() : azimuthMotor.orElseThrow().getConfig().getExternalEncoderZeroOffset().orElse(Rotations.zero());
        return azimuthMotor.orElseThrow().getMechanismPosition().plus(offset);
      };
    }
  }

  /**
   * Get the absolute encoder supplier
   *
   * @return Absolute encoder supplier.
   */
  public Optional<Supplier<Angle>> getAbsoluteEncoderSupplier() {
    return absoluteEncoderSupplier;
  }

  /**
   * Enable or disable state optimization.
   *
   * @return True if optimization is enabled, false otherwise.
   */
  public boolean getStateOptimization() {
    return swerveModuleStateOptimization;
  }

  /**
   * Get the drive {@link SmartMotorController} for the {@link SwerveModule}.
   *
   * @return {@link SmartMotorController} for the drive motor.
   * @throws NoSuchElementException if no drive motor controller is set, e.g. the no-arg
   *                                constructor was used without calling
   *                                {@link #withSmartMotorController(SmartMotorController, SmartMotorController)}.
   */
  public SmartMotorController getDriveMotor() {
    return driveMotor.orElseThrow();
  }

  /**
   * Get the azimuth {@link SmartMotorController} for the {@link SwerveModule}.
   *
   * @return {@link SmartMotorController} for the azimuth motor.
   * @throws NoSuchElementException if no azimuth motor controller is set, e.g. the no-arg
   *                                constructor was used without calling
   *                                {@link #withSmartMotorController(SmartMotorController, SmartMotorController)}.
   */
  public SmartMotorController getAzimuthMotor() {
    return azimuthMotor.orElseThrow();
  }

  /**
   * Get the cosine-compensated velocity to set the swerve module to.
   *
   * @param desiredState Desired {@link SwerveModuleVelocity} to use.
   * @param currentAngle Current azimuth angle to compare against, read once per control cycle so it
   *                     stays consistent with whatever value was used earlier in that cycle (e.g.
   *                     for optimization).
   * @return Cosine compensated velocity in meters/second.
   */
  private double getCosineCompensatedVelocity(SwerveModuleVelocity desiredState, Rotation2d currentAngle) {
    // Taken from the CTRE SwerveModule class.
    // https://api.ctr-electronics.com/phoenix6/release/java/src-html/com/ctre/phoenix6/mechanisms/swerve/SwerveModule.html#line.46
    /* From FRC 900's whitepaper, we add a cosine compensator to the applied drive velocity */
    /* To reduce the "skew" that occurs when changing direction */
    /* If error is close to 0 rotations, we're already there, so apply full power */
    /* If the error is close to 0.25 rotations, then we're 90 degrees, so movement doesn't help us
     * at all */
    return desiredState.velocity * getCosineScalar(desiredState.angle, currentAngle);
  }

  /**
   * The cosine compensation factor for a wheel at {@code currentAngle} asked to point at
   * {@code desiredAngle}: 1 when aligned, falling to 0 at 90 degrees off. It is clamped at 0 past
   * 90 degrees, as in the CTRE SwerveModule, so a badly misaligned wheel never drives backward.
   *
   * @param desiredAngle Angle the wheel is asked to point at.
   * @param currentAngle Angle the wheel is pointing at.
   * @return Factor from 0 to 1 to scale the drive command by.
   */
  private static double getCosineScalar(Rotation2d desiredAngle, Rotation2d currentAngle) {
    return Math.max(desiredAngle.minus(currentAngle).getCos(), 0.0);
  }

  /**
   * Get the cosine compensation factor for the given desired module angle, measured against the
   * current azimuth angle. Used to scale drive commands that bypass
   * {@link #getOptimizedState(SwerveModuleVelocity)}, e.g. a drive wheel feedforward force.
   *
   * @param desiredAngle Angle the module is asked to point at.
   * @return Factor from 0 to 1, or 1 if cosine compensation is disabled.
   * @throws NoSuchElementException if no azimuth motor controller was set with
   *                                {@link #withSmartMotorController(SmartMotorController, SmartMotorController)}.
   */
  public double getCosineCompensationScalar(Rotation2d desiredAngle) {
    if (!cosineCompensation) {
      return 1.0;
    }
    return getCosineScalar(desiredAngle, new Rotation2d(azimuthMotor.orElseThrow().getMechanismPosition()));
  }

  /**
   * Get the optimized {@link SwerveModuleVelocity} applying all optional optimizations, measuring
   * the wheel with the azimuth motor controller.
   *
   * @param state {@link SwerveModuleVelocity} to optimize.
   * @return {@link SwerveModuleVelocity} optimized.
   * @throws NoSuchElementException if no azimuth motor controller is set.
   */
  public SwerveModuleVelocity getOptimizedState(SwerveModuleVelocity state) {
    final SmartMotorController azimuth = azimuthMotor.orElseThrow();
    return getOptimizedState(state, new SwerveModuleVelocityWithAzimuth(0, new Rotation2d(azimuth.getMechanismPosition()), azimuth.getMechanismVelocity()));
  }

  /**
   * Get the optimized {@link SwerveModuleVelocity} applying all optional optimizations.
   *
   * @param state    {@link SwerveModuleVelocity} to optimize.
   * @param measured The wheel's measured state: its angle and how fast it is turning.
   * @return {@link SwerveModuleVelocity} optimized.
   */
  public SwerveModuleVelocity getOptimizedState(SwerveModuleVelocity state, SwerveModuleVelocityWithAzimuth measured) {
    if (velocityDeadband.isPresent() && MetersPerSecond.of(Math.abs(state.velocity)).lte(velocityDeadband.get())) {
      // Too slow to steer by: hold the wheel where it is.
      state = new SwerveModuleVelocity(0, measured.angle);
      lastCommandedAngle = measured.angle;
    } else if (swerveModuleStateOptimization) {
      state = SwerveModuleVelocityWithAzimuth.optimize(state, measured, lastCommandedAngle);
      lastCommandedAngle = state.angle;
    }
    if (cosineCompensation) {
      state.velocity = getCosineCompensatedVelocity(state, measured.angle);
    }
    return state;
  }

  /**
   * Get the state that turns the wheel to {@code angle} without driving it, as for locking the
   * drive in place. Unlike {@link #getOptimizedState(SwerveModuleVelocity, SwerveModuleVelocityWithAzimuth)},
   * the velocity deadband does not hold the wheel where it is, since the wheel is meant to turn
   * without driving. With optimization enabled the wheel turns to whichever of {@code angle} and its
   * opposite is nearer, as either holds the drive the same way.
   *
   * @param angle    Angle to turn the wheel to.
   * @param measured The wheel's measured state: its angle and how fast it is turning.
   * @return Zero speed {@link SwerveModuleVelocity} at the angle to turn the wheel to.
   */
  public SwerveModuleVelocity getLockedState(Rotation2d angle, SwerveModuleVelocityWithAzimuth measured) {
    SwerveModuleVelocity state = new SwerveModuleVelocity(0, angle);
    if (swerveModuleStateOptimization) {
      state = SwerveModuleVelocityWithAzimuth.optimize(state, measured, lastCommandedAngle);
    }
    lastCommandedAngle = state.angle;
    return state;
  }

  /**
   * Get the telemetry name for the {@link SwerveModule}.
   *
   * @return Telemetry name for the {@link SwerveModule}.
   */
  public Optional<String> getTelemetryName() {
    return telemetryName;
  }

  /**
   * Get the telemetry verbosity for the {@link SwerveModule}.
   *
   * @return {@link TelemetryVerbosity} for the {@link SwerveModule}.
   */
  public Optional<TelemetryVerbosity> getTelemetryVerbosity() {
    return telemetryVerbosity;
  }

  /**
   * Get the location of the {@link SwerveModule} in meters from the center of rotation.
   *
   * @return {@link Translation2d} of the {@link SwerveModule}
   */
  public Optional<Translation2d> getLocation() {
    return distanceFromCenterOfRotation;
  }
}
