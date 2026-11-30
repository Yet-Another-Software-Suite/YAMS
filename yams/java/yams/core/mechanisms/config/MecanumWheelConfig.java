// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.config;

import static org.wpilib.units.Units.Meters;

import java.util.NoSuchElementException;
import java.util.Optional;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import yams.core.mechanisms.mecanum.MecanumWheel;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.SmartMotorControllerConfig;
import yams.core.telemetry.MecanumWheelTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Mecanum Wheel Configuration.
 *
 * <p>One wheel of a {@link yams.core.mechanisms.mecanum.MecanumDrive}: its drive motor, run with
 * closed loop velocity control, where it is on the robot, and its telemetry name.
 *
 * <h2>Configuration Example</h2>
 *
 * <pre>{@code
 * SmartMotorControllerConfig driveConfig = new SmartMotorControllerConfig(this)
 *     .withGearing(new MechanismGearing(GearBox.fromReductionStages(10.71)))
 *     .withClosedLoopController(0.4, 0, 0)
 *     .withFeedforward(new SimpleMotorFeedforward(0, 2.6))
 *     .withStatorCurrentLimit(Amps.of(40));
 *
 * MecanumWheelConfig frontLeft = new MecanumWheelConfig(
 *         new SparkWrapper(new SparkMax(1, MotorType.kBrushless), DCMotor.getNEO(1), driveConfig))
 *     .withWheelDiameter(Inches.of(6))
 *     .withLocation(Inches.of(10), Inches.of(11))   // front, left
 *     .withTelemetry("FrontLeft", TelemetryVerbosity.HIGH);
 * }</pre>
 */
public class MecanumWheelConfig {
  /** Drive motor controller. */
  private Optional<SmartMotorController> driveMotor = Optional.empty();
  /** Telemetry name. */
  private Optional<String> telemetryName = Optional.empty();
  /** Telemetry verbosity. */
  private Optional<TelemetryVerbosity> telemetryVerbosity = Optional.empty();
  /**
   * User specified {@link MecanumWheelTelemetryConfig}, takes precedence over
   * {@link #telemetryVerbosity} if present.
   */
  private Optional<MecanumWheelTelemetryConfig> specifiedTelemetryConfig = Optional.empty();
  /** Location of the wheel from the robot center, X forward and Y left. */
  private Optional<Translation2d> location = Optional.empty();
  /** Circumference of the wheel, applied to the drive motor once it is set. */
  private Optional<Distance> wheelCircumference = Optional.empty();

  /**
   * Create the {@link MecanumWheelConfig} for the {@link MecanumWheel}.
   *
   * @param drive Drive motor controller.
   */
  public MecanumWheelConfig(SmartMotorController drive) {
    this.driveMotor = Optional.ofNullable(drive);
  }

  /**
   * Create the {@link MecanumWheelConfig} for the {@link MecanumWheel}.
   *
   * @implNote Required to use {@link #withSmartMotorController(SmartMotorController)} BEFORE passed
   *           into {@link MecanumWheel}
   */
  public MecanumWheelConfig() {
  }

  /**
   * Copy constructor.
   *
   * @param cfg Config to copy.
   */
  private MecanumWheelConfig(MecanumWheelConfig cfg) {
    this.driveMotor = cfg.driveMotor;
    this.telemetryName = cfg.telemetryName;
    this.telemetryVerbosity = cfg.telemetryVerbosity;
    this.specifiedTelemetryConfig = cfg.specifiedTelemetryConfig;
    this.location = cfg.location;
    this.wheelCircumference = cfg.wheelCircumference;
  }

  @Override
  public MecanumWheelConfig clone() {
    return new MecanumWheelConfig(this);
  }

  /**
   * Set the drive {@link SmartMotorController} for the {@link MecanumWheel}.
   *
   * @param driveMotor {@link SmartMotorController} for the drive motor.
   * @return {@link MecanumWheelConfig} for chaining.
   * @throws IllegalStateException if the drive motor controller was already set, either by
   *                               {@link #MecanumWheelConfig(SmartMotorController)} or a previous
   *                               call to this method.
   */
  public MecanumWheelConfig withSmartMotorController(SmartMotorController driveMotor) {
    if (this.driveMotor.isPresent()) {
      throw new IllegalStateException("Drive motor controller already set.");
    }
    this.driveMotor = Optional.of(driveMotor);
    wheelCircumference.ifPresent(circumference -> driveMotor.getConfig().withMechanismCircumference(circumference));
    return this;
  }

  /**
   * Set the location of the {@link MecanumWheel} from the robot center.
   *
   * @param location Location of the wheel in meters, X forward and Y left.
   * @return {@link MecanumWheelConfig} for chaining.
   */
  public MecanumWheelConfig withLocation(Translation2d location) {
    this.location = Optional.ofNullable(location);
    return this;
  }

  /**
   * Set the location of the {@link MecanumWheel} from the robot center.
   *
   * @param front Distance toward the front of the robot (the X location).
   * @param left  Distance toward the left of the robot (the Y location).
   * @return {@link MecanumWheelConfig} for chaining.
   */
  public MecanumWheelConfig withLocation(Distance front, Distance left) {
    return withLocation(new Translation2d(front, left));
  }

  /**
   * Set the location of the {@link MecanumWheel} from the robot center using polar coordinates.
   *
   * @param distance Distance from the robot center.
   * @param angle    Angle from the robot's forward direction, counter-clockwise positive.
   * @return {@link MecanumWheelConfig} for chaining.
   */
  public MecanumWheelConfig withLocation(Distance distance, Angle angle) {
    return withLocation(new Translation2d(distance.in(Meters), new Rotation2d(angle)));
  }

  /**
   * Set the wheel radius on the drive {@link SmartMotorController}, so its position and velocity
   * are distances. Ideally set inside the drive motor's {@link SmartMotorControllerConfig}.
   *
   * @param radius Radius of the wheel.
   * @return {@link MecanumWheelConfig} for chaining.
   */
  public MecanumWheelConfig withWheelRadius(Distance radius) {
    return withWheelDiameter(radius.times(2.0));
  }

  /**
   * Set the wheel diameter on the drive {@link SmartMotorController}, so its position and velocity
   * are distances. Ideally set inside the drive motor's {@link SmartMotorControllerConfig}.
   *
   * @param diameter Diameter of the wheel.
   * @return {@link MecanumWheelConfig} for chaining.
   */
  public MecanumWheelConfig withWheelDiameter(Distance diameter) {
    final Distance circumference = diameter.times(Math.PI);
    wheelCircumference = Optional.of(circumference);
    driveMotor.ifPresent(motor -> motor.getConfig().withMechanismCircumference(circumference));
    return this;
  }

  /**
   * Configure telemetry for the {@link MecanumWheel}.
   *
   * @param telemetryName      Telemetry name of the wheel, under its drive's {@code wheels} table.
   * @param telemetryVerbosity Telemetry verbosity to apply.
   * @return {@link MecanumWheelConfig} for chaining.
   */
  public MecanumWheelConfig withTelemetry(String telemetryName, TelemetryVerbosity telemetryVerbosity) {
    this.telemetryName = Optional.ofNullable(telemetryName);
    this.telemetryVerbosity = Optional.ofNullable(telemetryVerbosity);
    return this;
  }

  /**
   * Configure telemetry for the {@link MecanumWheel} with a {@link MecanumWheelTelemetryConfig}.
   *
   * @param telemetryName   Telemetry name of the wheel, under its drive's {@code wheels} table.
   * @param telemetryConfig Config that specifies what to log.
   * @return {@link MecanumWheelConfig} for chaining.
   */
  public MecanumWheelConfig withTelemetry(String telemetryName, MecanumWheelTelemetryConfig telemetryConfig) {
    this.telemetryName = Optional.ofNullable(telemetryName);
    this.telemetryVerbosity = Optional.of(TelemetryVerbosity.HIGH);
    this.specifiedTelemetryConfig = Optional.ofNullable(telemetryConfig);
    return this;
  }

  /**
   * Get the user specified {@link MecanumWheelTelemetryConfig}, if configured via
   * {@link #withTelemetry(String, MecanumWheelTelemetryConfig)}.
   *
   * @return {@link MecanumWheelTelemetryConfig} if configured.
   */
  public Optional<MecanumWheelTelemetryConfig> getMecanumWheelTelemetryConfig() {
    return specifiedTelemetryConfig;
  }

  /**
   * Get the drive {@link SmartMotorController} for the {@link MecanumWheel}.
   *
   * @return {@link SmartMotorController} for the drive motor.
   * @throws NoSuchElementException if no drive motor controller is set, e.g. the no-arg constructor
   *                                was used without calling
   *                                {@link #withSmartMotorController(SmartMotorController)}.
   */
  public SmartMotorController getDriveMotor() {
    return driveMotor.orElseThrow();
  }

  /**
   * Get the telemetry name for the {@link MecanumWheel}.
   *
   * @return Telemetry name for the {@link MecanumWheel}.
   */
  public Optional<String> getTelemetryName() {
    return telemetryName;
  }

  /**
   * Get the telemetry verbosity for the {@link MecanumWheel}.
   *
   * @return {@link TelemetryVerbosity} for the {@link MecanumWheel}.
   */
  public Optional<TelemetryVerbosity> getTelemetryVerbosity() {
    return telemetryVerbosity;
  }

  /**
   * Get the location of the {@link MecanumWheel} from the robot center.
   *
   * @return {@link Translation2d} of the wheel in meters, X forward and Y left.
   */
  public Optional<Translation2d> getLocation() {
    return location;
  }
}
