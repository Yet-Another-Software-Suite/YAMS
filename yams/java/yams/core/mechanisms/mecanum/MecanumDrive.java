// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.mecanum;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;

import java.util.Optional;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.MecanumDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;
import org.wpilib.math.kinematics.MecanumDriveWheelVelocities;
import org.wpilib.drive.MecanumDrive.WheelVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathUtil;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Timer;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Force;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Voltage;
import yams.core.Rivet;
import yams.core.exceptions.MecanumDriveConfigurationException;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.mechanisms.config.MecanumDriveConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.telemetry.MechanismTelemetry;
import yams.core.telemetry.MecanumDriveTelemetry;
import yams.core.telemetry.MecanumDriveTelemetryConfig;
import yams.core.telemetry.NetworkTablesBackends;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Mecanum Drive mechanism.
 *
 * <p>This core class holds mecanum state, odometry, and physics simulation only. Command factories
 * such as {@code drive()} live on {@link yams.commands2.mecanum.MecanumDrive}, which extends this
 * class. See that class's Javadoc for a full usage example.
 *
 * <p>It is built on WPILib's {@link MecanumDriveKinematics} and {@link MecanumDrivePoseEstimator}.
 * Chassis speeds drive the wheels with their closed loop velocity controllers. To drive open loop,
 * without them, it has WPILib's {@code org.wpilib.drive.MecanumDrive} methods:
 * {@link #driveCartesian(double, double, double)}, {@link #drivePolar(double, Rotation2d, double)},
 * {@link #driveCartesianIK(double, double, double)}, {@link #setDeadband(double)},
 * {@link #setMaxOutput(double)} and {@link #stopMotor()}, and {@link #setWheelDutyCycles} and
 * {@link #setWheelVoltages}. The next closed loop command starts the controllers again.
 *
 * <p>Each wheel is one {@link SmartMotorController}, with any other motors in its gearbox as
 * followers. Wheels are always in FL, FR, BL, BR order.
 *
 * <p>{@link #simIterate()}, {@link #updateTelemetry()}, {@link #addVisionMeasurement(Pose2d, double)},
 * {@link #setVisionMeasurementStdDevs(Matrix)} and {@link #resetOdometry(Pose2d)}, which change the pose
 * estimator and the simulation, hold the drive's lock. So
 * {@link #simIterate()} can run from its own thread, such as a {@link org.wpilib.system.Notifier} stepping the
 * simulation every millisecond, while the robot loop updates telemetry and a vision thread adds measurements.
 * Getters read the latest value without the lock. The gyro supplier and the odometry pods' encoders are read
 * while the lock is held: see {@link MecanumDriveConfig#withGyro(java.util.function.Supplier)}.
 */
public class MecanumDrive {
  /** Default deadband of {@link #driveCartesian}, as WPILib's {@code RobotDriveBase}. */
  public static final double DEFAULT_DEADBAND = 0.02;
  /** Default maximum output of {@link #driveCartesian}, as WPILib's {@code RobotDriveBase}. */
  public static final double DEFAULT_MAX_OUTPUT = 1.0;
  /** Deadband applied to the x and y inputs of {@link #driveCartesian}. */
  private double m_deadband = DEFAULT_DEADBAND;
  /** Scale applied to every duty cycle {@link #driveCartesian} sends. */
  private double m_maxOutput = DEFAULT_MAX_OUTPUT;
  /** The wheel motors of the drive, FL, FR, BL, BR. */
  private final SmartMotorController[] m_motors;
  /** The wheel locations relative to the robot's center, FL, FR, BL, BR. */
  private final Translation2d[] m_wheelLocations;
  /** Whether the wheels were last driven open loop, with their closed loop controllers stopped. */
  private boolean m_openLoop = false;
  /** The pose estimator for the drive. */
  private final MecanumDrivePoseEstimator m_poseEstimator;
  /** The kinematics for the drive. */
  private final MecanumDriveKinematics m_kinematics;
  /** Timer for simulation purposes only. Not used in real robot code. */
  private final Timer m_simTimer = new Timer();
  /** The config for the drive. */
  private final MecanumDriveConfig<?> m_config;
  /** Mechanism telemetry, used for the loop time and the {@link Field2d}. */
  private final MechanismTelemetry m_telemetry = new MechanismTelemetry();
  /** Telemetry and live tuning of the drive. */
  protected MecanumDriveTelemetry m_mecanumTelemetry;
  /** Simulated Gyro Angle. Used for simulation purposes only. Not used in real robot code. */
  private Angle m_simGyroAngle = Rotations.of(0);
  /** Field to display the robot's pose. */
  private Field2d m_field2d = new Field2d();
  /** Last-commanded wheel velocities; cached and published from updateTelemetry. */
  private MecanumDriveWheelVelocities m_desiredWheelVelocities = new MecanumDriveWheelVelocities();
  /**
   * Last-commanded desired robot-relative chassis speeds; cached and published from
   * updateTelemetry.
   */
  private ChassisVelocities m_desiredChassisSpeeds = new ChassisVelocities();
  /** The simulated pose of the robot, moved by the wheels' measured velocities. */
  private Pose2d m_simPose = new Pose2d();

  /** Odometry pods the pose is tracked with instead of the wheels, if configured. */
  private final Optional<OdometryPods> m_pods;

  /** Each odometry pod's distance at the last odometry update, in meters. */
  private double[] m_lastPodDistances = new double[0];

  /**
   * Wheel positions that move the robot the way the odometry pods measured it, which the pose
   * estimator is updated with when pods are configured.
   */
  private MecanumDriveWheelPositions m_podWheelPositions = new MecanumDriveWheelPositions();

  /** Heading measured by odometry pods that {@link OdometryPods#measuresHeading() measure it}. */
  private Rotation2d m_podHeading = Rotation2d.ZERO;

  /** Gyro heading at the last odometry update, for odometry pods that take the heading from it. */
  private Rotation2d m_lastGyroHeading = Rotation2d.ZERO;

  /**
   * Create a MecanumDrive.
   *
   * @param config {@link MecanumDriveConfig} for the drive.
   * @implNote Protected so only {@link yams.commands2.mecanum.MecanumDrive} and
   *           {@link yams.commands3.mecanum.MecanumDrive} can construct this.
   * @throws IllegalArgumentException                   if the config does not have four wheel
   *                                                    motors and four wheel locations.
   * @throws IllegalStateException                      on a real robot (not in simulation), if no
   *                                                    gyro supplier was set with
   *                                                    {@link MecanumDriveConfig#withGyro(java.util.function.Supplier)},
   *                                                    unless {@link OdometryPods#threePods three
   *                                                    odometry pods} measure the heading.
   * @throws SmartMotorControllerConfigurationException if a wheel motor has no mechanism
   *                                                    circumference configured (e.g. via
   *                                                    {@link MecanumDriveConfig#withWheelDiameter(Distance)}),
   *                                                    so its position cannot be converted to a
   *                                                    distance.
   */
  protected MecanumDrive(MecanumDriveConfig<?> config) {
    m_config = config;
    m_motors = config.getMotors();
    m_wheelLocations = config.getWheelLocations();
    if (m_motors == null || java.util.Arrays.asList(m_motors).contains(null)) {
      throw new IllegalArgumentException("A MecanumDrive needs four wheel motors, in FL, FR, BL, BR order. Give each wheel a motor in the MecanumDriveConfig.");
    }
    if (m_wheelLocations == null || java.util.Arrays.asList(m_wheelLocations).contains(null)) {
      throw new IllegalArgumentException("A MecanumDrive needs four wheel locations, in FL, FR, BL, BR order. Give each wheel a location in the MecanumDriveConfig.");
    }
    m_simPose = config.getInitialPose();
    m_kinematics = getKinematics();
    m_pods = config.getOdometryPods();
    m_pods.ifPresent(pods -> {
      m_lastPodDistances = readPodDistances(pods);
      if (!pods.measuresHeading()) {
        m_lastGyroHeading = getGyroRotation3d().toRotation2d();
      }
    });
    m_poseEstimator = new MecanumDrivePoseEstimator(m_kinematics, odometryHeading(), odometryWheelPositions(), m_config.getInitialPose());
    // Start with the gyro reading the starting pose's heading so field relative driving matches it.
    resetOdometry(m_config.getInitialPose());
    setupTelemetry();
  }

  /**
   * Setup telemetry for the drive; the {@link MecanumDriveTelemetry} config used is either the one
   * supplied via {@link MecanumDriveConfig#withTelemetry(String, MecanumDriveTelemetryConfig)} or a
   * default built from {@link MecanumDriveConfig#getTelemetryVerbosity()} (defaulting to
   * {@link TelemetryVerbosity#HIGH}).
   */
  private void setupTelemetry() {
    var cfg = m_config.getMecanumDriveTelemetryConfig().orElseGet(() -> new MecanumDriveTelemetryConfig().withTelemetryVerbosity(m_config.getTelemetryVerbosity().orElse(TelemetryVerbosity.HIGH)));
    if (cfg.getDataLogName().isPresent()) {
      m_telemetry.setupTelemetry(getName(), cfg.getDataLogName().get());
    } else {
      m_telemetry.setupTelemetry(getName());
    }

    m_mecanumTelemetry = new MecanumDriveTelemetry(cfg);
    m_mecanumTelemetry.setupTelemetry(this);
    m_field2d.setRobotPose(getPose());
    NetworkTablesBackends.ensureMechanismsTunableBackend();
    Tunables.publish("Mechanisms/" + getName() + "/field", m_field2d);
    HAL.reportUsage("RobotDrive", "YAMSMecanum");
    Rivet.show();
  }

  /**
   * Reset the auto-align PID controllers. Intended to be wired into the drive-to-pose tuning command
   * by the command layer.
   */
  public void startDriveToPoseTuning() {
    resetTranslationPID();
    resetRotationPID();
  }

  /**
   * Apply the live-tuned values (from NetworkTables) to this {@link MecanumDrive}. Intended to be
   * wired into a periodic/scheduled callback by the command layer.
   *
   * @throws IllegalStateException if the auto-align tuning toggle is enabled and a gyro angular
   *                               velocity scale factor is configured but no gyro supplier was set.
   */
  public void applyTuningValues() {
    m_mecanumTelemetry.applyTuningValues(this);
  }

  /**
   * Get the robot's attitude from the gyro (see {@link MecanumDriveConfig#getGyroRotation3d()}): its
   * yaw is the robot's heading. In simulation, the simulated heading with no tilt.
   *
   * @return The robot's attitude.
   */
  public Rotation3d getGyroRotation3d() {
    if (RobotBase.isSimulation()) {
      return new Rotation3d(0, 0, m_simGyroAngle.in(Radians));
    }
    return m_config.getGyroRotation3d();
  }

  /**
   * Get the simulated pose of the robot, moved by the wheels' measured velocities.
   * Useful for feeding a simulated vision system with ground-truth poses.
   *
   * @return Simulated {@link Pose2d} of the robot. Only updated in simulation by
   *         {@link #simIterate()}; on a real robot this remains the configured starting pose.
   */
  public Pose2d getSimPose() {
    return m_simPose;
  }

  /**
   * Drive the wheels with their closed loop velocity controllers.
   *
   * @param velocities Wheel velocities to drive at.
   * @throws SmartMotorControllerConfigurationException if a drive motor has no mechanism
   *                                                    circumference configured.
   */
  public void setWheelVelocities(MecanumDriveWheelVelocities velocities) {
    m_desiredWheelVelocities = velocities;
    double[] speeds = toArray(velocities);
    useClosedLoop();
    for (int i = 0; i < m_motors.length; i++) {
      m_motors[i].setVelocity(MetersPerSecond.of(speeds[i]));
    }
  }

  /**
   * Drive the wheels with their closed loop velocity controllers, with an additional drive wheel
   * feedforward {@link Force} applied per wheel, e.g. from a PathPlanner set-point generator.
   *
   * @param velocities        Wheel velocities to drive at.
   * @param feedforwardForces Feedforward {@link Force}s, one per wheel in FL, FR, BL, BR order.
   * @throws IllegalArgumentException if {@code feedforwardForces} does not have four entries.
   */
  public void setWheelVelocities(MecanumDriveWheelVelocities velocities, Force[] feedforwardForces) {
    if (feedforwardForces.length != m_motors.length) {
      throw new IllegalArgumentException("feedforwardForces must have one entry per wheel (" + m_motors.length + "), in FL, FR, BL, BR order.");
    }
    m_desiredWheelVelocities = velocities;
    double[] speeds = toArray(velocities);
    useClosedLoop();
    for (int i = 0; i < m_motors.length; i++) {
      m_motors[i].setVelocity(MetersPerSecond.of(speeds[i]), feedforwardForces[i]);
    }
  }

  /**
   * Drive each wheel open loop at a duty cycle, without its closed loop controller.
   *
   * @param frontLeft  Front left duty cycle, [-1, 1].
   * @param frontRight Front right duty cycle, [-1, 1].
   * @param backLeft   Back left duty cycle, [-1, 1].
   * @param backRight  Back right duty cycle, [-1, 1].
   */
  public void setWheelDutyCycles(double frontLeft, double frontRight, double backLeft, double backRight) {
    double[] dutyCycles = {frontLeft, frontRight, backLeft, backRight};
    useOpenLoop();
    for (int i = 0; i < m_motors.length; i++) {
      m_motors[i].setDutyCycle(Math.clamp(dutyCycles[i], -1.0, 1.0));
    }
    // The wheel speeds the duty cycles would reach, when the maximum wheel speed is known.
    final double max = m_config.getMaximumWheelLinearVelocity().map(v -> v.in(MetersPerSecond)).orElse(0.0);
    m_desiredWheelVelocities = new MecanumDriveWheelVelocities(frontLeft * max, frontRight * max, backLeft * max, backRight * max);
    m_desiredChassisSpeeds = m_kinematics.toChassisVelocities(m_desiredWheelVelocities);
  }

  /**
   * Drive each wheel open loop at a voltage, without its closed loop controller, as for
   * characterizing the drive.
   *
   * @param frontLeft  Front left voltage.
   * @param frontRight Front right voltage.
   * @param backLeft   Back left voltage.
   * @param backRight  Back right voltage.
   */
  public void setWheelVoltages(Voltage frontLeft, Voltage frontRight, Voltage backLeft, Voltage backRight) {
    Voltage[] voltages = {frontLeft, frontRight, backLeft, backRight};
    useOpenLoop();
    for (int i = 0; i < m_motors.length; i++) {
      m_motors[i].setVoltage(voltages[i]);
    }
    m_desiredWheelVelocities = new MecanumDriveWheelVelocities();
    m_desiredChassisSpeeds = new ChassisVelocities();
  }

  /**
   * Set the deadband applied to the {@code x} and {@code y} inputs of
   * {@link #driveCartesian(double, double, double, Rotation2d)}, as WPILib's
   * {@code RobotDriveBase.setDeadband}. Defaults to {@value #DEFAULT_DEADBAND}.
   *
   * @param deadband Inputs smaller than this are zeroed, and larger ones rescaled from it.
   */
  public void setDeadband(double deadband) {
    m_deadband = deadband;
  }

  /**
   * Scale every open loop output, as WPILib's {@code RobotDriveBase.setMaxOutput}. Defaults to
   * {@value #DEFAULT_MAX_OUTPUT}.
   *
   * @param maxOutput Multiplied with every duty cycle {@link #driveCartesian} sends.
   */
  public void setMaxOutput(double maxOutput) {
    m_maxOutput = maxOutput;
  }

  /**
   * Drive open loop, robot relative, as WPILib's {@code MecanumDrive.driveCartesian}: each wheel runs
   * at a duty cycle without its closed loop controller. Drive with
   * {@link #setRobotRelativeChassisSpeeds(ChassisVelocities)} to use the closed loop controllers.
   *
   * @param xSpeed    The robot's speed along the X axis [-1.0..1.0]. Forward is positive.
   * @param ySpeed    The robot's speed along the Y axis [-1.0..1.0]. Left is positive.
   * @param zRotation The robot's rotation rate around the Z axis [-1.0..1.0]. Counterclockwise is
   *                  positive.
   */
  public void driveCartesian(double xSpeed, double ySpeed, double zRotation) {
    driveCartesian(xSpeed, ySpeed, zRotation, Rotation2d.ZERO);
  }

  /**
   * Drive open loop, as WPILib's {@code MecanumDrive.driveCartesian}: each wheel runs at a duty cycle
   * without its closed loop controller. Pass {@link #getRotation()} as {@code gyroAngle} to drive
   * field relative.
   *
   * @param xSpeed    The robot's speed along the X axis [-1.0..1.0]. Forward is positive.
   * @param ySpeed    The robot's speed along the Y axis [-1.0..1.0]. Left is positive.
   * @param zRotation The robot's rotation rate around the Z axis [-1.0..1.0]. Counterclockwise is
   *                  positive.
   * @param gyroAngle The robot's heading, to drive field relative; {@link Rotation2d#ZERO} for robot
   *                  relative.
   */
  public void driveCartesian(double xSpeed, double ySpeed, double zRotation, Rotation2d gyroAngle) {
    xSpeed = MathUtil.applyDeadband(xSpeed, m_deadband);
    ySpeed = MathUtil.applyDeadband(ySpeed, m_deadband);
    var dutyCycles = driveCartesianIK(xSpeed, ySpeed, zRotation, gyroAngle);
    setWheelDutyCycles(dutyCycles.frontLeft * m_maxOutput, dutyCycles.frontRight * m_maxOutput, dutyCycles.rearLeft * m_maxOutput, dutyCycles.rearRight * m_maxOutput);
  }

  /**
   * Drive open loop, as WPILib's {@code MecanumDrive.drivePolar}.
   *
   * @param magnitude The robot's speed at the given angle [-1.0..1.0]. Forward is positive.
   * @param angle     The angle, counterclockwise from straight ahead, at which the robot drives.
   * @param zRotation The robot's rotation rate around the Z axis [-1.0..1.0]. Counterclockwise is
   *                  positive.
   */
  public void drivePolar(double magnitude, Rotation2d angle, double zRotation) {
    driveCartesian(magnitude * angle.getCos(), magnitude * angle.getSin(), zRotation, Rotation2d.ZERO);
  }

  /**
   * Cartesian inverse kinematics for open loop driving, as WPILib's
   * {@code MecanumDrive.driveCartesianIK}.
   *
   * @param xSpeed    The robot's speed along the X axis [-1.0..1.0]. Forward is positive.
   * @param ySpeed    The robot's speed along the Y axis [-1.0..1.0]. Left is positive.
   * @param zRotation The robot's rotation rate around the Z axis [-1.0..1.0]. Counterclockwise is
   *                  positive.
   * @return Wheel duty cycles [-1.0..1.0].
   */
  public static WheelVelocities driveCartesianIK(double xSpeed, double ySpeed, double zRotation) {
    return driveCartesianIK(xSpeed, ySpeed, zRotation, Rotation2d.ZERO);
  }

  /**
   * Cartesian inverse kinematics for open loop driving, as WPILib's
   * {@code MecanumDrive.driveCartesianIK}: the inputs are clamped to [-1, 1], turned by the gyro
   * angle, and the duty cycles scaled down together when one exceeds 1. The wheels' signs are those
   * of WPILib's {@link MecanumDriveKinematics}, which odometry uses, so a positive {@code ySpeed}
   * drives left and a positive {@code zRotation} turns counterclockwise.
   *
   * @param xSpeed    The robot's speed along the X axis [-1.0..1.0]. Forward is positive.
   * @param ySpeed    The robot's speed along the Y axis [-1.0..1.0]. Left is positive.
   * @param zRotation The robot's rotation rate around the Z axis [-1.0..1.0]. Counterclockwise is
   *                  positive.
   * @param gyroAngle The robot's heading, to drive field relative.
   * @return Wheel duty cycles [-1.0..1.0].
   */
  public static WheelVelocities driveCartesianIK(double xSpeed, double ySpeed, double zRotation, Rotation2d gyroAngle) {
    xSpeed = Math.clamp(xSpeed, -1.0, 1.0);
    ySpeed = Math.clamp(ySpeed, -1.0, 1.0);
    // Compensate for the gyro angle.
    var input = new Translation2d(xSpeed, ySpeed).rotateBy(gyroAngle.unaryMinus());
    double x = input.getX();
    double y = input.getY();
    // MecanumDriveKinematics' inverse kinematics, with every wheel's lever arm normalized to 1.
    double[] dutyCycles = {x - y - zRotation, x + y + zRotation, x + y - zRotation, x - y + zRotation};
    // WPILib's RobotDriveBase.normalize: scale down together only when one exceeds 1.
    double max = Math.abs(dutyCycles[0]);
    for (double dutyCycle : dutyCycles) {
      max = Math.max(max, Math.abs(dutyCycle));
    }
    if (max > 1.0) {
      for (int i = 0; i < dutyCycles.length; i++) {
        dutyCycles[i] /= max;
      }
    }
    return new WheelVelocities(dutyCycles[0], dutyCycles[1], dutyCycles[2], dutyCycles[3]);
  }

  /**
   * Stop the closed loop controllers before driving open loop: one run on the SystemCore would
   * replace the duty cycle or voltage on its next loop.
   */
  private void useOpenLoop() {
    if (!m_openLoop) {
      for (SmartMotorController motor : m_motors) {
        motor.stopClosedLoopController();
      }
      m_openLoop = true;
    }
  }

  /** Start the closed loop controllers again if driving open loop stopped them. */
  private void useClosedLoop() {
    if (m_openLoop) {
      for (SmartMotorController motor : m_motors) {
        motor.startClosedLoopController();
      }
      m_openLoop = false;
    }
  }

  /**
   * Whether the wheels were last driven open loop, at duty cycles or voltages.
   *
   * @return True if the wheels are driven open loop.
   */
  public boolean isOpenLoop() {
    return m_openLoop;
  }

  /** Stop every wheel's motor, open loop, as WPILib's {@code MecanumDrive.stopMotor}. */
  public void stopMotor() {
    setWheelDutyCycles(0, 0, 0, 0);
  }

  /**
   * Get the wheel velocities of the drive for a robot relative chassis speed. When a maximum wheel
   * speed is configured with {@link MecanumDriveConfig#withMaximumWheelSpeed(LinearVelocity)}, the
   * wheel speeds are scaled down together so none exceeds it, also respecting
   * {@link MecanumDriveConfig#withMaximumChassisSpeed(LinearVelocity, AngularVelocity)} if set, which
   * keeps the direction of travel and rotation intact.
   *
   * @param robotRelativeChassisSpeeds Robot relative {@link ChassisVelocities}.
   * @return Wheel velocities of the drive.
   * @throws IllegalStateException if a gyro angular velocity scale factor is configured but no gyro
   *                               supplier was set.
   */
  public MecanumDriveWheelVelocities getWheelVelocitiesFromRobotRelativeChassisSpeeds(ChassisVelocities robotRelativeChassisSpeeds) {
    robotRelativeChassisSpeeds = m_config.optimizeRobotRelativeChassisSpeeds(robotRelativeChassisSpeeds);
    MecanumDriveWheelVelocities velocities = m_config.getCenterOfRotation().isPresent() ? m_kinematics.toWheelVelocities(robotRelativeChassisSpeeds, m_config.getCenterOfRotation().get()) : m_kinematics.toWheelVelocities(robotRelativeChassisSpeeds);
    // Without desaturation, wheels asked to go faster than they can would each saturate by a
    // different amount, skewing the direction of travel and turning the robot.
    var maxWheelSpeed = m_config.getMaximumWheelLinearVelocity();
    if (maxWheelSpeed.isPresent()) {
      var maxLinear = m_config.getMaximumChassisLinearVelocity();
      var maxAngular = m_config.getMaximumChassisAngularVelocity();
      if (maxLinear.isPresent() && maxAngular.isPresent()) {
        velocities = desaturate(velocities, robotRelativeChassisSpeeds, maxWheelSpeed.get(), maxLinear.get(), maxAngular.get());
      } else {
        velocities = velocities.desaturate(maxWheelSpeed.get());
      }
    }
    return velocities;
  }

  /**
   * Scale the wheel velocities down together like WPILib's
   * {@code SwerveDriveKinematics.desaturateWheelVelocities} with chassis limits: so none exceeds the
   * maximum wheel speed, and the chassis does not exceed its maximum translation or rotation speed.
   *
   * @param velocities           Wheel velocities to scale.
   * @param desired              Chassis speed the wheel velocities are for.
   * @param maxWheel             Maximum wheel speed.
   * @param maxTranslation       Maximum chassis translation speed.
   * @param maxRotation          Maximum chassis rotation speed.
   * @return Desaturated wheel velocities.
   */
  private static MecanumDriveWheelVelocities desaturate(MecanumDriveWheelVelocities velocities, ChassisVelocities desired, LinearVelocity maxWheel, LinearVelocity maxTranslation, AngularVelocity maxRotation) {
    double realMax = 0;
    for (double speed : toArray(velocities)) {
      realMax = Math.max(realMax, Math.abs(speed));
    }
    double maxTranslationMps = maxTranslation.in(MetersPerSecond);
    double maxRotationRadPerSec = maxRotation.in(RadiansPerSecond);
    if (maxTranslationMps == 0 || maxRotationRadPerSec == 0 || realMax == 0) {
      return velocities.times(1);
    }
    double translationalK = Math.hypot(desired.vx, desired.vy) / maxTranslationMps;
    double rotationalK = Math.abs(desired.omega) / maxRotationRadPerSec;
    double k = Math.max(translationalK, rotationalK);
    double scale = Math.min(k * maxWheel.in(MetersPerSecond) / realMax, 1);
    return velocities.times(scale);
  }

  /**
   * Get the {@link ChassisVelocities} for the given wheel velocities.
   *
   * @param velocities Wheel velocities.
   * @return Robot relative {@link ChassisVelocities}.
   */
  public ChassisVelocities getRobotRelativeChassisSpeedsFromWheelVelocities(MecanumDriveWheelVelocities velocities) {
    return m_kinematics.toChassisVelocities(velocities);
  }

  /**
   * Set robot relative chassis speeds.
   *
   * @param robotRelativeChassisSpeeds Robot relative chassis speeds.
   * @throws IllegalStateException if a gyro angular velocity scale factor is configured but no gyro
   *                               supplier was set.
   */
  public void setRobotRelativeChassisSpeeds(ChassisVelocities robotRelativeChassisSpeeds) {
    setRobotRelativeChassisSpeeds(robotRelativeChassisSpeeds, new Force[0]);
  }

  /**
   * Set robot relative chassis speeds, with an additional drive wheel feedforward {@link Force}
   * applied per wheel, e.g. from a PathPlanner set-point generator.
   *
   * @param robotRelativeChassisSpeeds Robot relative chassis speeds.
   * @param feedforwardForces          Feedforward {@link Force}s, one per wheel in FL, FR, BL, BR
   *                                   order. Pass an empty array to apply no feedforward.
   * @throws IllegalArgumentException if {@code feedforwardForces} is not empty and does not have
   *                                  four entries.
   * @throws IllegalStateException    if a gyro angular velocity scale factor is configured but no
   *                                  gyro supplier was set.
   */
  public void setRobotRelativeChassisSpeeds(ChassisVelocities robotRelativeChassisSpeeds, Force[] feedforwardForces) {
    if (feedforwardForces.length != 0 && feedforwardForces.length != m_motors.length) {
      throw new IllegalArgumentException("feedforwardForces must be empty or have one entry per wheel (" + m_motors.length + "), in FL, FR, BL, BR order.");
    }
    m_desiredChassisSpeeds = robotRelativeChassisSpeeds;
    MecanumDriveWheelVelocities velocities = getWheelVelocitiesFromRobotRelativeChassisSpeeds(robotRelativeChassisSpeeds);
    if (feedforwardForces.length == 0) {
      setWheelVelocities(velocities);
    } else {
      setWheelVelocities(velocities, feedforwardForces);
    }
  }

  /**
   * Set field relative chassis speeds.
   *
   * @param fieldRelativeChassisSpeeds Field relative chassis speeds.
   * @throws IllegalStateException if a gyro angular velocity scale factor is configured but no gyro
   *                               supplier was set.
   */
  public void setFieldRelativeChassisSpeeds(ChassisVelocities fieldRelativeChassisSpeeds) {
    setRobotRelativeChassisSpeeds(fieldRelativeChassisSpeeds.toRobotRelative(getRotation()));
  }

  /**
   * The robot's rotation from odometry: the heading of {@link #getPose()}, which vision measurements
   * correct. Field relative driving, driving to a pose and {@code SwerveInputStream}'s heading
   * control use it. {@link #getGyroRotation3d()} is the gyro's own reading.
   *
   * @return The robot's rotation from odometry.
   */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /**
   * Gets the measured pose (position and rotation) of the robot, as reported by odometry.
   *
   * @return The robot's pose
   */
  public Pose2d getPose() {
    return m_poseEstimator.getEstimatedPosition();
  }

  /**
   * Create the {@link MecanumDriveKinematics} from the wheel locations, so you can create a new
   * {@link MecanumDrivePoseEstimator}.
   *
   * @return {@link MecanumDriveKinematics}
   */
  public MecanumDriveKinematics getKinematics() {
    return new MecanumDriveKinematics(m_wheelLocations[0], m_wheelLocations[1], m_wheelLocations[2], m_wheelLocations[3]);
  }

  /**
   * Resets odometry to the same position, but facing toward 0 (the blue alliance), so
   * {@link #getRotation()}, which field relative driving uses, reads 0. The gyro is not changed.
   */
  public void zeroOdometryHeading() {
    resetOdometry(new Pose2d(getPose().getTranslation(), Rotation2d.ZERO));
  }

  /** Same as {@link #zeroOdometryHeading()}: field relative "forward" becomes the way the robot faces. */
  public void zeroGyro() {
    zeroOdometryHeading();
  }

  /**
   * Get the name of the drive.
   *
   * @return Name of the drive.
   */
  public String getName() {
    return m_config.getTelemetryName();
  }

  /**
   * Resets odometry to the given pose. Field relative driving and heading control use the odometry
   * rotation, {@link #getRotation()}, so they follow the reset pose. The gyro is not changed: the
   * pose estimator keeps the offset between the gyro and the pose. Wheel positions do not need to be
   * reset when calling this method.
   *
   * @param pose The pose to set the odometry to. Field relative, with the origin at the field's center, +X toward the blue alliance
   *             and +Y toward the scoring table, so 0deg faces the blue alliance.
   */
  public synchronized void resetOdometry(Pose2d pose) {
    m_poseEstimator.resetPosition(odometryHeading(), odometryWheelPositions(), pose);
    m_desiredChassisSpeeds = new ChassisVelocities();
    m_desiredWheelVelocities = new MecanumDriveWheelVelocities();
    m_simPose = pose;
  }

  /** Resets the auto-align rotational PID controller, if one is configured. */
  public void resetRotationPID() {
    m_config.getRotationPID().ifPresent(PIDController::reset);
  }

  /** Resets the auto-align translation PID controller, if one is configured. */
  public void resetTranslationPID() {
    m_config.getTranslationPID().ifPresent(PIDController::reset);
  }

  /**
   * Set the auto-align rotational PID controller.
   *
   * @param controller {@link PIDController} to use, units given is in Radians.
   */
  public void setRotationPID(PIDController controller) {
    var currentRotationPID = m_config.getRotationPID();
    if (currentRotationPID.isEmpty() || currentRotationPID.get().getP() != controller.getP() || currentRotationPID.get().getI() != controller.getI() || currentRotationPID.get().getD() != controller.getD()) {
      controller.reset();
      m_config.withRotationController(controller);
    }
  }

  /**
   * Sets the auto-align translation PID controller.
   *
   * @param controller {@link PIDController} to use, Units given is in Meters.
   */
  public void setTranslationPID(PIDController controller) {
    var currentTranslationPID = m_config.getTranslationPID();
    if (currentTranslationPID.isEmpty() || currentTranslationPID.get().getP() != controller.getP() || currentTranslationPID.get().getI() != controller.getI() || currentTranslationPID.get().getD() != controller.getD()) {
      controller.reset();
      m_config.withTranslationController(controller);
    }
  }

  /**
   * Get the {@link Distance} from the given pose to the robot.
   *
   * @param pose {@link Pose2d} to get the distance from.
   * @return {@link Distance} from the given pose to the robot.
   */
  public Distance getDistanceFromPose(Pose2d pose) {
    return Meters.of(getPose().getTranslation().getDistance(pose.getTranslation()));
  }

  /**
   * Get the angle difference between the robot's current pose and the given pose.
   *
   * @param pose {@link Pose2d} to get the angle difference from.
   * @return {@link Angle} difference between the robot's current pose and the given pose.
   */
  public Angle getAngleDifferenceFromPose(Pose2d pose) {
    return getPose().minus(pose).getRotation().getMeasure();
  }

  /**
   * Whether the robot is within the given tolerances of a pose.
   *
   * @param pose                 {@link Pose2d} to compare against.
   * @param translationTolerance Maximum distance from the pose.
   * @param rotationTolerance    Maximum heading error from the pose.
   * @return True if the robot is within both tolerances of the pose.
   */
  public boolean isNear(Pose2d pose, Distance translationTolerance, Angle rotationTolerance) {
    return getDistanceFromPose(pose).lte(translationTolerance) &&
           Math.abs(getAngleDifferenceFromPose(pose).in(Radians)) <= rotationTolerance.in(Radians);
  }

  /**
   * Stop the drive by commanding zero chassis speeds.
   *
   * @throws IllegalStateException if a gyro angular velocity scale factor is configured but no gyro
   *                               supplier was set.
   */
  public void stop() {
    setRobotRelativeChassisSpeeds(new ChassisVelocities());
  }

  /**
   * Drive to the target pose, primarily for use in Live Tuning, could also be used for setpoint
   * commands.
   *
   * @param targetPose Pose to drive towards.
   * @implNote Remember to call {@link #resetRotationPID()} and {@link #resetTranslationPID()}
   *           before calling this method in a loop.
   * @return robot-relative {@link ChassisVelocities} to drive the robot to the given pose.
   * @throws MecanumDriveConfigurationException if the translation or rotation PID controller is not
   *                                            configured.
   */
  public ChassisVelocities driveToPoseSetpoint(Pose2d targetPose) {
    return driveToPoseSetpoint(targetPose, getPose(), getRotation());
  }

  /**
   * Drive to the target pose from a given pose, e.g. a pose replayed from a log. The translation
   * speed is the translation PID output toward the target, proportional to the distance for a P
   * controller.
   *
   * @param targetPose  Pose to drive towards.
   * @param currentPose Pose of the robot.
   * @param heading     Heading of the robot, used to convert the result to robot-relative speeds.
   * @implNote Remember to call {@link #resetRotationPID()} and {@link #resetTranslationPID()}
   *           before calling this method in a loop.
   * @return robot-relative {@link ChassisVelocities} to drive the robot to the given pose.
   * @throws MecanumDriveConfigurationException if the translation or rotation PID controller is not
   *                                            configured.
   */
  public ChassisVelocities driveToPoseSetpoint(Pose2d targetPose, Pose2d currentPose, Rotation2d heading) {
    var rotationPID = m_config.getRotationPID().orElseThrow(() -> new MecanumDriveConfigurationException("No rotation PID controller configured", "Cannot drive to pose", "withRotationController(PIDController)"));
    var translationPID = m_config.getTranslationPID().orElseThrow(() -> new MecanumDriveConfigurationException("No translation PID controller configured", "Cannot drive to pose", "withTranslationController(PIDController)"));
    // Plain field-frame translation delta, so the commanded direction does not depend on
    // targetPose's heading.
    var toTarget = targetPose.getTranslation().minus(currentPose.getTranslation());
    var distance = toTarget.getNorm();
    // The PID drives the distance to zero, so its output is the speed toward the target in m/s.
    var speed = -translationPID.calculate(distance, 0);
    var velocity = distance > 1e-9 ? toTarget.div(distance).times(speed) : new Translation2d();
    return new ChassisVelocities(velocity.getX(), velocity.getY(), rotationPID.calculate(currentPose.getRotation().getRadians(),
        targetPose.getRotation().getRadians())).toRobotRelative(heading);
  }

  /**
   * Add a vision measurement to the {@link MecanumDrivePoseEstimator}.
   *
   * @param robotPose                Robot {@link Pose2d} as measured by vision.
   * @param timestamp                Timestamp the measurement was taken as time since startup,
   *                                 from {@link Timer#getTimestamp()} or similar sources.
   * @param visionMeasurementStdDevs Standard deviations of the measurement, [x, y, theta] in meters
   *                                 and radians. Increase these to trust it less.
   */
  public synchronized void addVisionMeasurement(Pose2d robotPose, double timestamp, Matrix<N3, N1> visionMeasurementStdDevs) {
    m_poseEstimator.addVisionMeasurement(robotPose, timestamp, visionMeasurementStdDevs);
  }

  /**
   * Sets the pose estimator's trust of global measurements.
   *
   * @param visionMeasurementStdDevs Standard deviations of the vision measurements, [x, y, theta] in
   *                                 meters and radians. Increase these to trust vision less.
   */
  public synchronized void setVisionMeasurementStdDevs(Matrix<N3, N1> visionMeasurementStdDevs) {
    m_poseEstimator.setVisionMeasurementStdDevs(visionMeasurementStdDevs);
  }

  /**
   * Add a vision measurement to the {@link MecanumDrivePoseEstimator}.
   *
   * @param robotPose Robot {@link Pose2d} as measured by vision.
   * @param timestamp Timestamp the measurement was taken as time since startup, from
   *                  {@link Timer#getTimestamp()} or similar sources.
   */
  public synchronized void addVisionMeasurement(Pose2d robotPose, double timestamp) {
    m_poseEstimator.addVisionMeasurement(robotPose, timestamp);
  }

  /**
   * Update the {@link MecanumDrivePoseEstimator} with the current heading and wheel positions, or
   * with what the odometry pods measured when they are configured.
   */
  private void updatePoseEstimator() {
    updateOdometryPods();
    m_poseEstimator.update(odometryHeading(), odometryWheelPositions());
  }

  /**
   * The heading odometry uses: the odometry pods' when they measure it, otherwise the gyro's.
   *
   * @return Heading for the pose estimator.
   */
  private Rotation2d odometryHeading() {
    if (m_pods.isPresent() && m_pods.get().measuresHeading()) {
      return m_podHeading;
    }
    return getGyroRotation3d().toRotation2d();
  }

  /**
   * The wheel positions odometry uses: ones that follow the odometry pods when they are configured,
   * otherwise the mecanum wheels' own.
   *
   * @return Wheel positions for the pose estimator.
   */
  private MecanumDriveWheelPositions odometryWheelPositions() {
    return m_pods.isPresent() ? m_podWheelPositions : getWheelPositions();
  }

  /**
   * Read each odometry pod's distance from its encoder.
   *
   * @param pods The odometry pods.
   * @return Each pod's distance in meters.
   */
  private static double[] readPodDistances(OdometryPods pods) {
    Distance[] podDistances = pods.getDistances();
    double[] distances = new double[podDistances.length];
    for (int i = 0; i < distances.length; i++) {
      distances[i] = podDistances[i].in(Meters);
    }
    return distances;
  }

  /**
   * Work out how the odometry pods say the robot moved since the last update, and advance the wheel
   * positions the pose estimator uses by the wheel travel that moves the robot the same way.
   */
  private void updateOdometryPods() {
    if (m_pods.isEmpty()) {
      return;
    }
    OdometryPods pods = m_pods.get();
    double[] distances = readPodDistances(pods);
    Distance[] deltas = new Distance[distances.length];
    for (int i = 0; i < distances.length; i++) {
      deltas[i] = Meters.of(distances[i] - m_lastPodDistances[i]);
    }
    m_lastPodDistances = distances;
    Rotation2d headingDelta = Rotation2d.ZERO;
    if (!pods.measuresHeading()) {
      Rotation2d gyroHeading = getGyroRotation3d().toRotation2d();
      headingDelta = gyroHeading.minus(m_lastGyroHeading);
      m_lastGyroHeading = gyroHeading;
    }
    Twist2d twist = pods.toTwist(deltas, headingDelta);
    if (pods.measuresHeading()) {
      m_podHeading = m_podHeading.plus(new Rotation2d(twist.dtheta));
    }
    // The pose estimator takes wheel positions. Mecanum kinematics map a motion to wheel travel and
    // back exactly, so wheel travel worked out from the pods' motion moves the estimate the same way.
    MecanumDriveWheelVelocities travel = m_kinematics.toWheelVelocities(new ChassisVelocities(twist.dx, twist.dy, twist.dtheta));
    m_podWheelPositions = new MecanumDriveWheelPositions(
        m_podWheelPositions.frontLeft + travel.frontLeft,
        m_podWheelPositions.frontRight + travel.frontRight,
        m_podWheelPositions.rearLeft + travel.rearLeft,
        m_podWheelPositions.rearRight + travel.rearRight);
  }

  /** Update the telemetry and {@link MecanumDrivePoseEstimator} of the drive. */
  public synchronized void updateTelemetry() {
    updatePoseEstimator();

    m_mecanumTelemetry.publish(this);

    for (SmartMotorController motor : m_motors) {
      motor.updateTelemetry();
    }
    m_telemetry.updateLoopTime();

    m_field2d.setRobotPose(getPose());
  }

  /**
   * Simulate the drive: step each wheel motor's simulation, then move the simulated pose, gyro and
   * odometry pods by the wheels' measured velocities over the time since the last call, at most
   * 0.1 s.
   */
  public synchronized void simIterate() {
    if (!m_simTimer.isRunning()) {
      m_simTimer.start();
    }
    for (SmartMotorController motor : m_motors) {
      motor.simIterate();
    }
    ChassisVelocities actual = m_kinematics.toChassisVelocities(getWheelVelocities());

    double dt = Math.min(0.1, Math.max(0.0, m_simTimer.get()));
    Twist2d twist = new Twist2d(actual.vx * dt, actual.vy * dt, actual.omega * dt);
    m_simPose = m_simPose.plus(twist.exp());
    // Move each odometry pod's simulated encoder by how far its spot on the robot moved.
    m_pods.ifPresent(pods -> pods.simulate(twist, dt));
    m_simGyroAngle = m_simGyroAngle.plus(Radians.of(actual.omega * dt));
    m_simTimer.reset();
  }

  /**
   * Get the robot relative speed of the drive.
   *
   * @return Robot relative speed of the drive.
   */
  public ChassisVelocities getRobotRelativeSpeed() {
    return m_kinematics.toChassisVelocities(getWheelVelocities());
  }

  /**
   * Get the field relative speed of the drive.
   *
   * @return Field relative speed of the drive.
   */
  public ChassisVelocities getFieldRelativeSpeed() {
    return getRobotRelativeSpeed().toFieldRelative(getRotation());
  }

  /**
   * Get the distance driven by each wheel.
   *
   * @return {@link MecanumDriveWheelPositions} of the wheels.
   */
  public MecanumDriveWheelPositions getWheelPositions() {
    return new MecanumDriveWheelPositions(distanceMeters(0), distanceMeters(1), distanceMeters(2), distanceMeters(3));
  }

  /**
   * Get the measured velocity of each wheel.
   *
   * @return {@link MecanumDriveWheelVelocities} of the wheels.
   */
  public MecanumDriveWheelVelocities getWheelVelocities() {
    return new MecanumDriveWheelVelocities(velocityMetersPerSecond(0), velocityMetersPerSecond(1), velocityMetersPerSecond(2), velocityMetersPerSecond(3));
  }

  /**
   * Get the {@link MecanumDriveConfig} of the drive.
   *
   * @return {@link MecanumDriveConfig} of the drive.
   */
  public MecanumDriveConfig<?> getConfig() {
    return m_config;
  }

  /**
   * Get the {@link Field2d} used to display the robot's pose, so callers (e.g. vision subsystems)
   * can publish additional {@link org.wpilib.smartdashboard.FieldObject2d}s onto the same field
   * widget instead of creating their own.
   *
   * @return {@link Field2d} of the drive.
   */
  public Field2d getField2d() {
    return m_field2d;
  }

  /**
   * Get the last-commanded desired robot-relative {@link ChassisVelocities} of the drive.
   *
   * @implNote It is a setpoint, not a measurement of actual robot motion. Use
   *           {@link #getRobotRelativeSpeed()} or {@link #getFieldRelativeSpeed()} for the drive's
   *           measured speed.
   * @return Robot-relative {@link ChassisVelocities} last commanded to the drive, zero if the drive
   *         has never been commanded.
   */
  public ChassisVelocities getDesiredChassisSpeeds() {
    return m_desiredChassisSpeeds;
  }

  /**
   * Get the last-commanded wheel velocities of the drive. Open loop duty cycles are given as the
   * wheel speeds they would reach at the maximum wheel speed, or zero without one.
   *
   * @return {@link MecanumDriveWheelVelocities} last commanded, zero if the drive has never been
   *         commanded.
   */
  public MecanumDriveWheelVelocities getDesiredWheelVelocities() {
    return m_desiredWheelVelocities;
  }

  /**
   * Get the wheel motors of this {@link MecanumDrive}, FL, FR, BL, BR.
   *
   * @return Array of wheel {@link SmartMotorController}s.
   */
  public SmartMotorController[] getMotors() {
    return m_motors;
  }

  /**
   * Get the wheel locations relative to the robot's center, FL, FR, BL, BR.
   *
   * @return Array of wheel locations.
   */
  public Translation2d[] getWheelLocations() {
    return m_wheelLocations;
  }

  /**
   * Distance driven by a wheel.
   *
   * @param wheel Wheel index, FL, FR, BL, BR.
   * @return Distance in meters.
   */
  private double distanceMeters(int wheel) {
    return m_motors[wheel].getMeasurementPosition().in(Meters);
  }

  /**
   * Measured velocity of a wheel.
   *
   * @param wheel Wheel index, FL, FR, BL, BR.
   * @return Velocity in meters per second.
   */
  private double velocityMetersPerSecond(int wheel) {
    return m_motors[wheel].getMeasurementVelocity().in(MetersPerSecond);
  }

  /**
   * The wheel velocities as an array, FL, FR, BL, BR.
   *
   * @param velocities Wheel velocities.
   * @return Wheel velocities in meters per second.
   */
  private static double[] toArray(MecanumDriveWheelVelocities velocities) {
    return new double[] {velocities.frontLeft, velocities.frontRight, velocities.rearLeft, velocities.rearRight};
  }
}
