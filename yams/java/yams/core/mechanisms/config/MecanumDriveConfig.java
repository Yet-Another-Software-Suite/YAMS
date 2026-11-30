// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.config;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Microsecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.Supplier;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.AntiTipping;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.util.Alert;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.math.DerivativeTimeFilter;
import yams.core.mechanisms.config.enums.GyroAxis;
import yams.core.mechanisms.mecanum.MecanumDrive;
import yams.core.telemetry.MecanumDriveTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Mecanum Drive Configuration.
 *
 * <p>Holds the four wheel motors and their locations, gyro supplier, and drive controllers. Each wheel
 * is one {@link SmartMotorController}; a gearbox with more motors adds them as followers in that
 * motor's {@link yams.core.motorcontrollers.SmartMotorControllerConfig}. Wheels are ordered front-left,
 * front-right, rear-left, rear-right (FL, FR, RL, RR), the order WPILib's
 * {@link org.wpilib.math.kinematics.MecanumDriveKinematics} takes them in. See {@link yams.commands2.config.MecanumDriveConfig} for the
 * Subsystem-bound subclass and a full construction example.
 *
 * @param <T> Concrete config type, so chained {@code with} calls keep the subclass type.
 */
public abstract class MecanumDriveConfig<T extends MecanumDriveConfig<T>> {
  /**
   * Wheel motors for the {@link MecanumDrive}, FL, FR, RL, RR.
   */
  private SmartMotorController[] motors;
  /**
   * Wheel locations relative to the robot's center, FL, FR, RL, RR.
   */
  private Translation2d[] wheelLocations;
  /**
   * Wheel circumference, applied to every wheel motor as its mechanism circumference.
   */
  private Optional<Distance> wheelCircumference = Optional.empty();
  /**
   * Telemetry name for the {@link MecanumDrive}.
   */
  private String telemetryName = "mecanum";
  /**
   * Telemetry verbosity
   */
  private Optional<TelemetryVerbosity> telemetryVerbosity = Optional.empty();
  /**
   * User specified {@link MecanumDriveTelemetryConfig}, takes precedence over
   * {@link #telemetryVerbosity} if present.
   */
  private Optional<MecanumDriveTelemetryConfig> specifiedTelemetryConfig = Optional.empty();
  /**
   * Gyro supplier.
   */
  private Optional<Supplier<Rotation3d>> gyroSupplier = Optional.empty();
  /**
   * Axis of the gyro that points up through the robot.
   */
  private GyroAxis gyroHeadingAxis = GyroAxis.YAW;
  /**
   * The robot's heading, kept continuous for deriving the gyro angular velocity from it: a
   * {@link Rotation3d}'s yaw wraps at half a rotation, but its derivative must not spike when the
   * robot turns past it.
   */
  private double continuousHeadingRadians = 0;
  /**
   * Whether {@link #continuousHeadingRadians} has been read from the gyro yet.
   */
  private boolean continuousHeadingRead = false;
  /**
   * Gyro angular velocity supplier.
   */
  private Optional<Supplier<AngularVelocity>> gyroAngularVelocitySupplier = Optional.empty();
  /**
   * Derives the gyro angular velocity from the heading ({@link #getGyroRotation3d()}) when
   * {@link #gyroAngularVelocitySupplier} is not configured, in both simulation and real robot code.
   */
  private final DerivativeTimeFilter gyroAngularVelocityFilter = new DerivativeTimeFilter(Milliseconds.of(20));
  /**
   * Alert shown once if {@link #angularVelocitySkewCorrection(ChassisVelocities)} runs without a
   * {@link #gyroAngularVelocitySupplier} configured, warning that the gyro angular velocity is
   * being
   * derived from the gyro angle instead.
   */
  private Alert noGyroAngularVelocitySupplierAlert = null;
  /**
   * Gyro inverted.
   */
  private boolean gyroInverted = false;
  /**
   * Starting pose on the field.
   */
  private Pose2d initialPose = new Pose2d();
  /**
   * Maximum speed of the chassis.
   */
  private Optional<LinearVelocity> maximumChassisLinearVelocity = Optional.empty();
  /**
   * Maximum angular speed of the chassis.
   */
  private Optional<AngularVelocity> maximumChassisAngularVelocity = Optional.empty();
  /**
   * Maximum speed of the wheels.
   */
  private Optional<LinearVelocity> maximumWheelLinearVelocity = Optional.empty();
  /**
   * Discretization time for the pose estimation.
   */
  private Optional<Time> discretizationSeconds = Optional.empty();
  /**
   * Angular velocity scale factor.
   */
  private OptionalDouble angularVelocityScaleFactor = OptionalDouble.empty();
  /**
   * Center of Rotation
   */
  private Optional<Translation2d> centerOfRotation = Optional.empty();
  /**
   * Translation PID controller.
   */
  private Optional<PIDController> translationController = Optional.empty();
  /**
   * Rotation PID controller.
   */
  private Optional<PIDController> rotationController = Optional.empty();
  /**
   * Simulated translation PID controller.
   */
  private Optional<PIDController> simTranslationController = Optional.empty();
  /**
   * Simulated rotation PID controller.
   */
  private Optional<PIDController> simRotationController = Optional.empty();
  /**
   * Discretization time for the pose estimation.
   */
  private Optional<Time> simDiscretizationSeconds = Optional.empty();
  /**
   * Angular velocity scale factor.
   */
  private OptionalDouble simAngularVelocityScaleFactor = OptionalDouble.empty();
  /**
   * Anti-tipping correction, see {@link #withAntiTipping(AntiTipping)}.
   */
  private Optional<AntiTipping> antiTipping = Optional.empty();

  /**
   * Create the {@link MecanumDriveConfig} for the {@link MecanumDrive}
   *
   * @param frontLeft  Front left wheel motor.
   * @param frontRight Front right wheel motor.
   * @param rearLeft   Rear left wheel motor.
   * @param rearRight  Rear right wheel motor.
   * @implNote Protected so only {@link yams.commands2.config.MecanumDriveConfig} can construct
   *           this.
   */
  protected MecanumDriveConfig(SmartMotorController frontLeft, SmartMotorController frontRight, SmartMotorController rearLeft, SmartMotorController rearRight) {
    withMotors(frontLeft, frontRight, rearLeft, rearRight);
  }

  /**
   * Create the {@link MecanumDriveConfig} for the {@link MecanumDrive}
   *
   * @implNote Must define the wheel motors with {@link #withMotors}. Protected so only
   *           {@link yams.commands2.config.MecanumDriveConfig} can construct this.
   */
  protected MecanumDriveConfig() {
  }

  /**
   * Copy a {@link MecanumDriveConfig}.
   *
   * @param cfg {@link MecanumDriveConfig} to copy.
   */
  protected MecanumDriveConfig(MecanumDriveConfig<T> cfg) {
    this.telemetryVerbosity = cfg.telemetryVerbosity;
    this.specifiedTelemetryConfig = cfg.specifiedTelemetryConfig;
    this.initialPose = cfg.initialPose;
    this.maximumChassisLinearVelocity = cfg.maximumChassisLinearVelocity;
    this.maximumChassisAngularVelocity = cfg.maximumChassisAngularVelocity;
    this.maximumWheelLinearVelocity = cfg.maximumWheelLinearVelocity;
    this.discretizationSeconds = cfg.discretizationSeconds;
    this.angularVelocityScaleFactor = cfg.angularVelocityScaleFactor;
    this.centerOfRotation = cfg.centerOfRotation;
    this.translationController = cfg.translationController;
    this.rotationController = cfg.rotationController;
    this.simTranslationController = cfg.simTranslationController;
    this.simRotationController = cfg.simRotationController;
    this.simDiscretizationSeconds = cfg.simDiscretizationSeconds;
    this.simAngularVelocityScaleFactor = cfg.simAngularVelocityScaleFactor;
    this.antiTipping = cfg.antiTipping;
    this.wheelLocations = cfg.wheelLocations;
    this.wheelCircumference = cfg.wheelCircumference;
    // Intentionally not copying these, as they are not user-configurable.
    //    this.gyroSupplier = cfg.gyroSupplier;
    //    this.gyroAngularVelocitySupplier = cfg.gyroAngularVelocitySupplier;
    //    this.gyroInverted = cfg.gyroInverted;
    //    this.telemetryName = cfg.telemetryName;
    //    this.motors = cfg.motors;
    //    this.subsystem = cfg.subsystem;
    //    this.noGyroAngularVelocitySupplierAlert = cfg.noGyroAngularVelocitySupplierAlert;
  }

  /**
   * Get this config as its concrete type, so chained {@code with} calls keep the subclass type.
   *
   * @return this {@link MecanumDriveConfig}.
   */
  protected abstract T self();

  /**
   * Clone the {@link MecanumDriveConfig} without wheel motors, subsystem, telemetry name, gyro supplier,
   * gyro angular velocity supplier, and gyro inversion.
   *
   * @return New {@link MecanumDriveConfig}
   */
  @Override
  public abstract T clone();

  /**
   * Set the wheel motors for the {@link MecanumDrive}. Each wheel is one
   * {@link SmartMotorController}; add any other motors in its gearbox as followers in its
   * {@link yams.core.motorcontrollers.SmartMotorControllerConfig}.
   *
   * @param frontLeft  Front left wheel motor.
   * @param frontRight Front right wheel motor.
   * @param rearLeft   Rear left wheel motor.
   * @param rearRight  Rear right wheel motor.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withMotors(SmartMotorController frontLeft, SmartMotorController frontRight, SmartMotorController rearLeft, SmartMotorController rearRight) {
    this.motors = new SmartMotorController[] {frontLeft, frontRight, rearLeft, rearRight};
    wheelCircumference.ifPresent(this::applyWheelCircumference);
    return self();
  }

  /**
   * Set the location of each wheel relative to the robot's center, x forward and y left.
   *
   * @param frontLeft  Front left wheel location.
   * @param frontRight Front right wheel location.
   * @param rearLeft   Rear left wheel location.
   * @param rearRight  Rear right wheel location.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withWheelLocations(Translation2d frontLeft, Translation2d frontRight, Translation2d rearLeft, Translation2d rearRight) {
    this.wheelLocations = new Translation2d[] {frontLeft, frontRight, rearLeft, rearRight};
    return self();
  }

  /**
   * Set the wheel locations of a rectangular drive, with every wheel the same distance from the
   * robot's center: front left at (front, left), front right at (front, -left), rear left at
   * (-front, left) and rear right at (-front, -left).
   *
   * @param front Distance from the robot's center forward to the front wheels, half the wheelbase.
   * @param left  Distance from the robot's center left to the left wheels, half the track width.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withWheelLocations(Distance front, Distance left) {
    return withWheelLocations(new Translation2d(front, left), new Translation2d(front, left.unaryMinus()), new Translation2d(front.unaryMinus(), left),
        new Translation2d(front.unaryMinus(), left.unaryMinus()));
  }

  /**
   * Set the wheel radius, applied to every wheel motor as its mechanism circumference.
   *
   * @param radius Wheel radius.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withWheelRadius(Distance radius) {
    return withWheelDiameter(radius.times(2.0));
  }

  /**
   * Set the wheel diameter, applied to every wheel motor as its mechanism circumference.
   *
   * @param diameter Wheel diameter.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withWheelDiameter(Distance diameter) {
    final Distance circumference = diameter.times(Math.PI);
    wheelCircumference = Optional.of(circumference);
    applyWheelCircumference(circumference);
    return self();
  }

  /**
   * Apply the wheel circumference to every wheel motor set so far.
   *
   * @param circumference Wheel circumference.
   */
  private void applyWheelCircumference(Distance circumference) {
    if (motors == null) {
      return;
    }
    for (SmartMotorController motor : motors) {
      if (motor != null) {
        motor.getConfig().withMechanismCircumference(circumference);
      }
    }
  }

  /**
   * Set the translation PID controller.
   *
   * @param controller {@link PIDController} for the translation, input units are meters.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withSimTranslationController(PIDController controller) {
    simTranslationController = Optional.ofNullable(controller);
    return self();
  }

  /**
   * Set the rotation PID controller.
   *
   * @param controller {@link PIDController} for the rotation, input units are radians.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withSimRotationController(PIDController controller) {
    if (controller != null) {
      controller.enableContinuousInput(-Math.PI, Math.PI);
    }
    simRotationController = Optional.ofNullable(controller);
    return self();
  }

  /**
   * Set the translation PID controller.
   *
   * @param controller {@link PIDController} for the translation, input units are meters.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withTranslationController(PIDController controller) {
    translationController = Optional.ofNullable(controller);
    return self();
  }

  /**
   * Set the rotation PID controller.
   *
   * @param controller {@link PIDController} for the rotation, input units are radians.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withRotationController(PIDController controller) {
    if (controller != null) {
      controller.enableContinuousInput(-Math.PI, Math.PI);
    }
    rotationController = Optional.ofNullable(controller);
    return self();
  }

  /**
   * Set the center of rotation; 0,0 is the center of the robot.
   *
   * @param centerOfRotation {@link Translation2d} of the center of rotation in Meters, X is
   *                         forward, Y is left.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withCenterOfRotation(Translation2d centerOfRotation) {
    this.centerOfRotation = Optional.ofNullable(centerOfRotation);
    return self();
  }

  /**
   * Set the center of rotation; 0,0 is the center of the robot.
   *
   * @param forward Forward distance from the center of robot.
   * @param left    Left distance from the center of robot.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withCenterOfRotation(Distance forward, Distance left) {
    this.centerOfRotation = Optional.ofNullable(new Translation2d(forward, left));
    return self();
  }

  /**
   * Set the discretization time for the pose estimation.
   *
   * @param dt Discretization time for the pose estimation.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withSimDiscretizationTime(Time dt) {
    simDiscretizationSeconds = Optional.ofNullable(dt);
    return self();
  }

  /**
   * Set the angular velocity scale factor to improve the accuracy of the pose estimation.
   *
   * @param scaleFactor Scale factor to apply to the gyro angular velocity, [0, 1].
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withSimGyroAngularVelocityScaleFactor(double scaleFactor) {
    simAngularVelocityScaleFactor = OptionalDouble.of(scaleFactor);
    return self();
  }

  /**
   * Set the discretization time for the pose estimation.
   *
   * @param dt Discretization time for the pose estimation.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withDiscretizationTime(Time dt) {
    discretizationSeconds = Optional.ofNullable(dt);
    return self();
  }

  /**
   * Set the angular velocity scale factor to improve the accuracy of the pose estimation.
   *
   * @param scaleFactor Scale factor to apply to the gyro angular velocity, [0, 1].
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withGyroAngularVelocityScaleFactor(double scaleFactor) {
    angularVelocityScaleFactor = OptionalDouble.of(scaleFactor);
    return self();
  }

  /**
   * Angular velocity of the gyro.
   *
   * @param angularVelocitySupplier {@link Supplier<AngularVelocity>} for the gyro angular velocity.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withGyroVelocity(Supplier<AngularVelocity> angularVelocitySupplier) {
    gyroAngularVelocitySupplier = Optional.ofNullable(angularVelocitySupplier);
    return self();
  }

  /**
   * Set the robot's rotation from the gyro, as the robot's attitude: its yaw is the robot's heading
   * (or the axis set with {@link #withGyroHeadingAxis(GyroAxis)}), and its roll and pitch are what
   * anti-tipping corrects with (see {@link #withAntiTipping(AntiTipping)}).
   *
   * @param rotation {@link Supplier} for the robot's attitude, such as {@code pigeon::getRotation3d}
   *                 or {@code imu::getRotation3d}.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withRotation(Supplier<Rotation3d> rotation) {
    gyroSupplier = Optional.ofNullable(rotation);
    continuousHeadingRead = false;
    return self();
  }

  /**
   * Same as {@link #withRotation(Supplier)}: set the gyro, as the robot's attitude.
   *
   * @param gyro {@link Supplier} for the robot's attitude, such as {@code pigeon::getRotation3d} or
   *             {@code imu::getRotation3d}.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withGyro(Supplier<Rotation3d> gyro) {
    return withRotation(gyro);
  }

  /**
   * Set which axis of the gyro points up through the robot, for a gyro mounted so the robot turning
   * shows up as its roll or pitch instead of its yaw. Defaults to {@link GyroAxis#YAW}. The gyro's
   * attitude is rotated into the robot's frame with {@link GyroAxis#toRobotAttitude(Rotation3d)}
   * before the heading and anti-tipping (see {@link #withAntiTipping(AntiTipping)}) read it;
   * {@link #withGyroInverted(boolean)} applies to the resulting heading.
   *
   * @param axis Axis of the gyro that points up through the robot.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withGyroHeadingAxis(GyroAxis axis) {
    gyroHeadingAxis = axis;
    continuousHeadingRead = false;
    return self();
  }

  /**
   * Drive the robot back under itself when it starts to tip, with WPILib's {@link AntiTipping}: once
   * the robot's pitch or roll, from the gyro set with {@link #withGyro(Supplier)}, is past
   * {@code tippingThreshold}, a correction toward the side it is tipping to, {@code kP} times the sine
   * of the tilt and at most {@code maxCorrectionSpeed}, is added to every robot relative chassis
   * speed. See {@link AntiTipping} for tuning.
   *
   * @param kP                 Correction speed per sine of the tilt.
   * @param tippingThreshold   Tilt past which to correct: a few degrees above the most the robot
   *                           tilts in normal driving, well below where it tips.
   * @param maxCorrectionSpeed Fastest the correction may drive.
   * @return {@link MecanumDriveConfig} for chaining.
   * @throws IllegalArgumentException if {@code kP} or {@code maxCorrectionSpeed} is not positive, or
   *                                  {@code tippingThreshold} is not between 0 and 90 degrees.
   */
  public T withAntiTipping(LinearVelocity kP, Angle tippingThreshold, LinearVelocity maxCorrectionSpeed) {
    if (kP.in(MetersPerSecond) <= 0) {
      throw new IllegalArgumentException("Anti-tipping kP must be positive, but was " + kP);
    }
    if (maxCorrectionSpeed.in(MetersPerSecond) <= 0) {
      throw new IllegalArgumentException("Anti-tipping maximum correction speed must be positive, but was " + maxCorrectionSpeed);
    }
    if (tippingThreshold.in(Radians) <= 0 || tippingThreshold.in(Radians) >= Math.PI / 2) {
      throw new IllegalArgumentException("Anti-tipping threshold must be between 0 and 90 degrees, but was " + tippingThreshold);
    }
    return withAntiTipping(new AntiTipping(kP.in(MetersPerSecond), tippingThreshold.in(Radians), maxCorrectionSpeed.in(MetersPerSecond)));
  }

  /**
   * Drive the robot back under itself when it starts to tip, with an {@link AntiTipping} reading the
   * robot's attitude from the gyro set with {@link #withGyro(Supplier)}: its correction is added to
   * every robot relative chassis speed.
   *
   * @param antiTipping {@link AntiTipping} to correct with.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withAntiTipping(AntiTipping antiTipping) {
    this.antiTipping = Optional.ofNullable(antiTipping);
    return self();
  }

  /**
   * Get the anti-tipping correction for the robot's attitude now.
   *
   * @return Robot relative correction, or zero when the robot is not tipping, or anti-tipping or the
   *     gyro is not configured.
   */
  public ChassisVelocities getAntiTippingCorrection() {
    if (antiTipping.isEmpty() || gyroSupplier.isEmpty()) {
      return new ChassisVelocities();
    }
    // AntiTipping gives the correction in the frame of the attitude, which the gyro's yaw makes the
    // field's. Turn it to the robot's, like the chassis speeds it is added to.
    final Rotation3d attitude = getGyroRotation3d();
    return antiTipping.get().calculate(attitude).toRobotRelative(new Rotation2d(attitude.getZ()));
  }

  /**
   * Set the gyro inverted.
   *
   * @param inverted Inverted state of the gyro.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withGyroInverted(boolean inverted) {
    gyroInverted = inverted;
    return self();
  }

  /**
   * Maximum speed of the chassis to desaturate towards.
   *
   * @param speed           Linear velocity of the Chassis.
   * @param angularVelocity Angular velocity of the Chassis.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withMaximumChassisSpeed(LinearVelocity speed, AngularVelocity angularVelocity) {
    maximumChassisLinearVelocity = Optional.ofNullable(speed);
    maximumChassisAngularVelocity = Optional.ofNullable(angularVelocity);
    return self();
  }

  /**
   * Set the maximum speed of the wheels to desaturate towards.
   *
   * @param speed Linear velocity of the wheels.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withMaximumWheelSpeed(LinearVelocity speed) {
    maximumWheelLinearVelocity = Optional.ofNullable(speed);
    return self();
  }

  /**
   * Set the starting pose of the robot.
   *
   * @param pose {@link Pose2d} to set the robot to. {@code new Pose2d()}
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withStartingPose(Pose2d pose) {
    initialPose = pose;
    return self();
  }

  /**
   * Configure telemetry for the {@link MecanumDrive}.
   *
   * @param name               Telemetry Name
   * @param telemetryVerbosity Telemetry verbosity to apply.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withTelemetry(String name, TelemetryVerbosity telemetryVerbosity) {
    this.telemetryName = name;
    this.telemetryVerbosity = Optional.ofNullable(telemetryVerbosity);
    return self();
  }

  /**
   * Configure telemetry for the {@link MecanumDrive} with a {@link MecanumDriveTelemetryConfig}.
   *
   * @param name            Telemetry Name
   * @param telemetryConfig Config that specifies what to log.
   * @return {@link MecanumDriveConfig} for chaining.
   */
  public T withTelemetry(String name, MecanumDriveTelemetryConfig telemetryConfig) {
    this.telemetryName = name;
    this.telemetryVerbosity = Optional.empty();
    this.specifiedTelemetryConfig = Optional.ofNullable(telemetryConfig);
    return self();
  }

  /**
   * Get the user specified {@link MecanumDriveTelemetryConfig}, if configured via
   * {@link #withTelemetry(String,MecanumDriveTelemetryConfig)}.
   *
   * @return {@link MecanumDriveTelemetryConfig} if configured.
   */
  public Optional<MecanumDriveTelemetryConfig> getMecanumDriveTelemetryConfig() {
    return specifiedTelemetryConfig;
  }

  /**
   * Get the telemetry name for the {@link MecanumDrive}.
   *
   * @return Telemetry name for the {@link MecanumDrive}.
   */
  public String getTelemetryName() {
    return telemetryName;
  }

  /**
   * Get the center of rotation.
   *
   * @return {@link Translation2d} of the center of rotation in Meters, X is forward, Y is left.
   */
  public Optional<Translation2d> getCenterOfRotation() {
    return centerOfRotation;
  }

  /**
   * Get the telemetry verbosity for the {@link MecanumDrive}.
   *
   * @return {@link TelemetryVerbosity} for the {@link MecanumDrive}.
   */
  public Optional<TelemetryVerbosity> getTelemetryVerbosity() {
    return telemetryVerbosity;
  }

  /**
   * Get the wheel motors for the {@link MecanumDrive}, FL, FR, RL, RR.
   *
   * @return Wheel motors, or null if not set.
   */
  public SmartMotorController[] getMotors() {
    return motors;
  }

  /**
   * Get the wheel locations relative to the robot's center, FL, FR, RL, RR.
   *
   * @return Wheel locations, or null if not set.
   */
  public Translation2d[] getWheelLocations() {
    return wheelLocations;
  }

  /**
   * Get the wheel circumference set with {@link #withWheelDiameter(Distance)} or
   * {@link #withWheelRadius(Distance)}.
   *
   * @return Wheel circumference, if set.
   */
  public Optional<Distance> getWheelCircumference() {
    return wheelCircumference;
  }

  /**
   * Get the robot's attitude from the gyro: the gyro's attitude rotated into the robot's frame for
   * the axis set with {@link #withGyroHeadingAxis(GyroAxis)}, with the inversion
   * ({@link #withGyroInverted(boolean)}) applied to its yaw. Its yaw is the robot's heading, wrapped to half a rotation each way, and its roll and pitch
   * are the robot's tilt.
   *
   * @return The robot's attitude.
   * @throws IllegalStateException if no gyro supplier was set with {@link #withGyro(Supplier)}.
   */
  public Rotation3d getGyroRotation3d() {
    if (gyroSupplier.isEmpty()) {
      throw new IllegalStateException("Gyro supplier is not set! Please use .withGyro() to set the gyro supplier!");
    }
    Rotation3d attitude = gyroHeadingAxis.toRobotAttitude(gyroSupplier.get().get());
    if (gyroInverted) {
      attitude = new Rotation3d(attitude.getX(), attitude.getY(), -attitude.getZ());
    }
    return attitude;
  }

  /**
   * Get the starting pose of the robot.
   *
   * @return {@link Pose2d} of the robot.
   */
  public Pose2d getInitialPose() {
    return initialPose;
  }

  /**
   * Get the maximum speed of the chassis.
   *
   * @return Maximum speed of the chassis.
   */
  public Optional<LinearVelocity> getMaximumChassisLinearVelocity() {
    return maximumChassisLinearVelocity;
  }

  /**
   * Get the maximum angular speed of the chassis.
   *
   * @return Maximum angular speed of the chassis.
   */
  public Optional<AngularVelocity> getMaximumChassisAngularVelocity() {
    return maximumChassisAngularVelocity;
  }

  /**
   * Get the maximum speed of the wheels.
   *
   * @return Maximum speed of the wheels.
   */
  public Optional<LinearVelocity> getMaximumWheelLinearVelocity() {
    return maximumWheelLinearVelocity;
  }

  /**
   * Correct for skew that worsens as angular velocity increases
   *
   * @param robotRelativeVelocity The chassis speeds to set the robot to achieve.
   * @return {@link ChassisVelocities} of the robot after angular velocity skew correction.
   * @throws IllegalStateException if no gyro supplier was set with {@link #withGyro(Supplier)}.
   */
  private ChassisVelocities angularVelocitySkewCorrection(ChassisVelocities robotRelativeVelocity) {
    AngularVelocity gyroAngularVelocity;
    if (gyroAngularVelocitySupplier.isPresent()) {
      gyroAngularVelocity = gyroAngularVelocitySupplier.get().get();
    } else {
      if (noGyroAngularVelocitySupplierAlert == null) {
        noGyroAngularVelocitySupplierAlert = new Alert("YAMS",
            getTelemetryName() + " has an angular velocity scale factor configured but no gyro angular velocity " + ("supplier (see MecanumDriveConfig#withGyroVelocity); deriving it from the gyro " + "angle instead."), Alert.Level.LOW);
        noGyroAngularVelocitySupplierAlert.set(true);
      }
      // Differentiate the heading kept continuous: wrapped, it jumps a whole rotation when the robot
      // turns past half a rotation, and the derived angular velocity would spike.
      final double wrappedHeadingRadians = getGyroRotation3d().getZ();
      continuousHeadingRadians = continuousHeadingRead
                                 ? continuousHeadingRadians + MathUtil.angleModulus(wrappedHeadingRadians - continuousHeadingRadians)
                                 : wrappedHeadingRadians;
      continuousHeadingRead = true;
      gyroAngularVelocity = Radians.per(Microsecond).of(gyroAngularVelocityFilter.derivative(continuousHeadingRadians));
    }
    var angularVelocityScale = (RobotBase.isSimulation() ? simAngularVelocityScaleFactor.orElse(angularVelocityScaleFactor.orElseThrow()) : angularVelocityScaleFactor.orElseThrow());
    var angularVelocity = new Rotation2d(gyroAngularVelocity.in(RadiansPerSecond) * angularVelocityScale);
    if (angularVelocity.getRadians() != 0.0) {
      var gyroRotation = getGyroRotation3d().toRotation2d();
      ChassisVelocities fieldRelativeVelocity = robotRelativeVelocity.toFieldRelative(gyroRotation);
      robotRelativeVelocity = fieldRelativeVelocity.toRobotRelative(gyroRotation.plus(angularVelocity));
    }
    return robotRelativeVelocity;
  }

  /**
   * Optimize the given chassis speeds, first adding the anti-tipping correction when it is
   * configured with {@link #withAntiTipping(AntiTipping)}.
   *
   * @param speeds {@link ChassisVelocities} to optimize.
   * @return Optimized {@link ChassisVelocities}.
   * @throws IllegalStateException if a gyro angular velocity scale factor is configured with
   *                               {@link #withGyroAngularVelocityScaleFactor(double)} but no gyro
   *                               supplier was set with {@link #withGyro(Supplier)}.
   */
  public ChassisVelocities optimizeRobotRelativeChassisSpeeds(ChassisVelocities speeds) {
    if (antiTipping.isPresent()) {
      speeds = speeds.plus(getAntiTippingCorrection());
    }
    if (angularVelocityScaleFactor.isPresent()) {
      speeds = angularVelocitySkewCorrection(speeds);
    }
    if (discretizationSeconds.isPresent()) {
      speeds = speeds.discretize((RobotBase.isSimulation() ? simDiscretizationSeconds.orElse(discretizationSeconds.get()) : discretizationSeconds.get()).in(Seconds));
    }
    return speeds;
  }

  /**
   * Get the translation PID controller used for drive to pose. In simulation the simulation
   * controller is preferred over the real one.
   *
   * @return Translation PID controller, or empty when none is configured.
   */
  public Optional<PIDController> getTranslationPID() {
    return RobotBase.isSimulation() ? simTranslationController.or(() -> translationController) : translationController;
  }

  /**
   * Get the rotation PID controller used for drive to pose and heading control. In simulation the
   * simulation controller is preferred over the real one.
   *
   * @return Rotation PID controller, or empty when none is configured.
   */
  public Optional<PIDController> getRotationPID() {
    return RobotBase.isSimulation() ? simRotationController.or(() -> rotationController) : rotationController;
  }

  /**
   * Cube the {@link Translation2d} magnitude given in Polar coordinates.
   *
   * @param translation {@link Translation2d} to manipulate.
   * @return Cubed magnitude from {@link Translation2d}.
   */
  public static Translation2d cubeTranslation(Translation2d translation) {
    if (Math.hypot(translation.getX(), translation.getY()) <= 1.0E-6) {
      return translation;
    }
    return new Translation2d(Math.pow(translation.getNorm(), 3), translation.getAngle().orElse(new Rotation2d()));
  }

  /**
   * Scale the {@link Translation2d} Polar coordinate magnitude.
   *
   * @param translation {@link Translation2d} to use.
   * @param scalar      Multiplier for the Polar coordinate magnitude to use.
   * @return {@link Translation2d} scaled by given magnitude scalar.
   */
  public static Translation2d scaleTranslation(Translation2d translation, double scalar) {
    if (Math.hypot(translation.getX(), translation.getY()) <= 1.0E-6) {
      return translation;
    }
    return new Translation2d(translation.getNorm() * scalar, translation.getAngle().orElse(new Rotation2d()));
  }

  /**
   * Get the discretization time for the pose estimation used by
   * {@link #optimizeRobotRelativeChassisSpeeds(ChassisVelocities)}
   *
   * @return Discretization time for the pose estimation.
   */
  public Optional<Time> getDiscretization() {
    return RobotBase.isSimulation() ? simDiscretizationSeconds : discretizationSeconds;
  }
}
