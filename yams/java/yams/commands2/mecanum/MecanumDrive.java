// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.commands2.mecanum;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import yams.commands2.config.MecanumDriveConfig;
import yams.core.exceptions.MecanumDriveConfigurationException;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.telemetry.NetworkTablesBackends;

/**
 * Command-based extension of {@link yams.core.mechanisms.mecanum.MecanumDrive} that adds the
 * {@link Subsystem} binding and {@link Command} factories.
 *
 * <p>{@link #drive(Supplier)} and {@link #driveFieldRelative(Supplier)} drive closed loop from
 * {@link ChassisVelocities}; their {@link DoubleSupplier} overloads drive open loop, at duty cycles,
 * like WPILib's {@code MecanumDrive.driveCartesian}.
 *
 * <pre>{@code
 * public class MecanumSubsystem extends SubsystemBase {
 *     private final MecanumDrive drive;
 *
 *     public MecanumSubsystem() {
 *         drive = new MecanumDrive(MecanumDriveConfig.create(this, frontLeft, frontLeftLocation, frontRight,
 *                 frontRightLocation, backLeft, backLeftLocation, backRight, backRightLocation)
 *             .withGyro(gyro::getRotation3d));
 *     }
 *
 *     // Closed loop, from a SwerveInputStream or any ChassisVelocities supplier.
 *     public Command driveFieldRelative(Supplier<ChassisVelocities> speeds) {
 *         return drive.driveFieldRelative(speeds);
 *     }
 *
 *     // Open loop, straight from the sticks.
 *     public Command driveOpenLoop(CommandXboxController controller) {
 *         return drive.driveFieldRelative(() -> -controller.getLeftY(), () -> -controller.getLeftX(),
 *             () -> -controller.getRightX());
 *     }
 *
 *     @Override
 *     public void periodic() {
 *         drive.updateTelemetry();
 *     }
 *
 *     @Override
 *     public void simulationPeriodic() {
 *         drive.simIterate();
 *     }
 * }
 * }</pre>
 */
public class MecanumDrive extends yams.core.mechanisms.mecanum.MecanumDrive {
  /** Subsystem the drive's commands should require. */
  private final Subsystem subsystem;

  /**
   * Construct a {@link MecanumDrive}.
   *
   * @param config {@link MecanumDriveConfig} to use, with a {@link Subsystem} set via
   *               {@code withSubsystem(Subsystem)}.
   * @throws IllegalArgumentException                   if the config does not have four wheel
   *                                                    motors and four wheel locations.
   * @throws IllegalStateException                      on a real robot (not in simulation), if no
   *                                                    gyro supplier was set with
   *                                                    {@code withGyro(Supplier)}.
   * @throws SmartMotorControllerConfigurationException if a wheel motor has no mechanism
   *                                                    circumference configured (e.g. via
   *                                                    {@code MecanumDriveConfig.withWheelDiameter(Distance)}).
   */
  public MecanumDrive(MecanumDriveConfig config) {
    super(config);
    this.subsystem = config.getSubsystem();
    // Drive to pose tuning needs both controllers, so only offer it when they are configured.
    if (config.getTranslationPID().isPresent() && config.getRotationPID().isPresent()) {
      // The tuning command requires the drive, so the default drive command does not undo its setpoints.
      Subsystem[] requirements = subsystem == null ? new Subsystem[0] : new Subsystem[] {subsystem};
      NetworkTablesBackends.ensureTuningTunableBackend();
      Tunables.publish("Tuning/" + getName() + "/Live Tuning", Commands.startRun(this::startDriveToPoseTuning, this::applyTuningValues, requirements).finallyDo(() -> m_mecanumTelemetry.stopTuning(this)).withName("Live Tuning"));
    }
  }

  /**
   * Subsystem the drive's commands require.
   *
   * @return {@link Subsystem} for the drive.
   */
  public Subsystem getSubsystem() {
    return subsystem;
  }

  /**
   * Create a {@link Command} to drive closed loop with robot relative chassis speeds.
   *
   * @param robotRelativeChassisSpeeds {@link Supplier} of robot relative {@link ChassisVelocities},
   *                                   such as a {@link yams.commands2.swerve.SwerveInputStream}.
   * @return {@link Command} to drive the mecanum drive.
   * @throws IllegalStateException when the returned command runs, if a gyro angular velocity scale
   *                               factor is configured but no gyro supplier was set.
   */
  public Command drive(Supplier<ChassisVelocities> robotRelativeChassisSpeeds) {
    return Commands.run(() -> setRobotRelativeChassisSpeeds(robotRelativeChassisSpeeds.get()), subsystem).withName("Drive");
  }

  /**
   * Create a {@link Command} to drive open loop, robot relative, with
   * {@link #driveCartesian(double, double, double)}.
   *
   * @param x        Forward, [-1, 1].
   * @param y        Left, [-1, 1].
   * @param rotation Counterclockwise rotation, [-1, 1].
   * @return {@link Command} to drive the mecanum drive open loop.
   */
  public Command drive(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rotation) {
    return Commands.run(() -> driveCartesian(x.getAsDouble(), y.getAsDouble(), rotation.getAsDouble()), subsystem).withName("Drive");
  }

  /**
   * Create a {@link Command} to drive closed loop with field relative chassis speeds.
   *
   * @param fieldRelativeChassisSpeeds {@link Supplier} of field relative {@link ChassisVelocities}.
   * @return {@link Command} to drive the mecanum drive.
   * @throws IllegalStateException when the returned command runs, if a gyro angular velocity scale
   *                               factor is configured but no gyro supplier was set.
   */
  public Command driveFieldRelative(Supplier<ChassisVelocities> fieldRelativeChassisSpeeds) {
    return Commands.run(() -> setFieldRelativeChassisSpeeds(fieldRelativeChassisSpeeds.get()), subsystem).withName("Drive Field Relative");
  }

  /**
   * Create a {@link Command} to drive open loop, field relative, with
   * {@link #driveCartesian(double, double, double, org.wpilib.math.geometry.Rotation2d)} and the
   * odometry rotation, {@link #getRotation()}.
   *
   * @param x        Toward the blue alliance (+X), [-1, 1].
   * @param y        Toward the scoring table (+Y), [-1, 1].
   * @param rotation Counterclockwise rotation, [-1, 1].
   * @return {@link Command} to drive the mecanum drive open loop.
   */
  public Command driveFieldRelative(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rotation) {
    return Commands.run(() -> driveCartesian(x.getAsDouble(), y.getAsDouble(), rotation.getAsDouble(), getRotation()), subsystem).withName("Drive Field Relative");
  }

  /**
   * Drive the robot to the given pose. The command runs until it is interrupted and stops the drive
   * when it is.
   *
   * @param pose {@link Pose2d} to drive the robot to. Field relative, origin at the field's center, 0deg
   *             facing the blue alliance (+X)
   * @return {@link Command} that drives the robot toward the given pose until interrupted.
   * @throws MecanumDriveConfigurationException when the returned command runs, if the translation
   *                                            or rotation PID controller is not configured.
   */
  public Command driveToPose(Pose2d pose) {
    // driveToPoseSetpoint already returns robot relative speeds.
    return Commands.startRun(this::startDriveToPoseTuning, () -> setRobotRelativeChassisSpeeds(driveToPoseSetpoint(pose)), subsystem).finallyDo(this::stop).withName("Drive to Pose");
  }

  /**
   * Drive the robot to the given pose, ending once the robot is within the given tolerances. The
   * drive is stopped when the command ends or is interrupted.
   *
   * @param pose                 {@link Pose2d} to drive the robot to. Field relative, origin at the field's center, 0deg
   *                             facing the blue alliance (+X)
   * @param translationTolerance Maximum distance from the pose to be considered at the pose.
   * @param rotationTolerance    Maximum heading error from the pose to be considered at the pose.
   * @return {@link Command} to drive the robot to the given pose.
   * @throws MecanumDriveConfigurationException when the returned command runs, if the translation
   *                                            or rotation PID controller is not configured.
   */
  public Command driveToPose(Pose2d pose, Distance translationTolerance, Angle rotationTolerance) {
    // driveToPoseSetpoint already returns robot relative speeds.
    return Commands.startRun(this::startDriveToPoseTuning, () -> setRobotRelativeChassisSpeeds(driveToPoseSetpoint(pose)), subsystem)
                   .until(() -> isNear(pose, translationTolerance, rotationTolerance))
                   .finallyDo(this::stop)
                   .withName("Drive to Pose");
  }
}
