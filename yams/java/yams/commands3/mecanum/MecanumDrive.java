// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.commands3.mecanum;

import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import yams.commands3.config.MecanumDriveConfig;
import yams.commands3.telemetry.CommandTunable;
import yams.core.exceptions.MecanumDriveConfigurationException;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.telemetry.NetworkTablesBackends;

/**
 * Commands v3 extension of {@link yams.core.mechanisms.mecanum.MecanumDrive} that adds the
 * {@link Mechanism} binding and {@link Command} factories.
 *
 * <p>{@link #drive(Supplier)} and {@link #driveFieldRelative(Supplier)} drive closed loop from
 * {@link ChassisVelocities}; their {@link DoubleSupplier} overloads drive open loop, at duty cycles,
 * like WPILib's {@code MecanumDrive.driveCartesian}.
 *
 * <pre>{@code
 * public class DriveMechanism implements Mechanism {
 *   private final MecanumDrive drive = new MecanumDrive(
 *       MecanumDriveConfig.create(this, frontLeft, frontLeftLocation, frontRight, frontRightLocation,
 *               backLeft, backLeftLocation, backRight, backRightLocation)
 *           .withGyro(gyro::getRotation3d)
 *           .withTranslationController(new PIDController(1, 0, 0))
 *           .withRotationController(new PIDController(1, 0, 0)));
 *
 *   public Command driveTo(Pose2d pose) {
 *     return drive.driveToPose(pose, Centimeters.of(5), Degrees.of(3));
 *   }
 * }
 * }</pre>
 */
public class MecanumDrive extends yams.core.mechanisms.mecanum.MecanumDrive {
  /** Mechanism the drive's commands should require. */
  private final Mechanism mechanism;

  /**
   * Construct a {@link MecanumDrive}.
   *
   * @param config {@link MecanumDriveConfig} to use, with a {@link Mechanism} set via
   *               {@code withMechanism(Mechanism)}.
   * @throws IllegalArgumentException                   if the config does not have four wheel
   *                                                    motors and four wheel locations.
   * @throws IllegalStateException                      on a real robot (not in simulation), if no
   *                                                    gyro supplier was set with
   *                                                    {@code withGyro(Supplier)}.
   * @throws SmartMotorControllerConfigurationException if a wheel motor has no mechanism
   *                                                    circumference configured.
   */
  public MecanumDrive(MecanumDriveConfig config) {
    super(config);
    this.mechanism = config.getMechanism();
    // Drive to pose tuning needs both controllers, so only offer it when they are configured.
    if (config.getTranslationPID().isPresent() && config.getRotationPID().isPresent()) {
      // The tuning command requires the drive, so the default drive command does not undo its setpoints.
      Consumer<Coroutine> tuning = coroutine -> {
        startDriveToPoseTuning();
        while (true) {
          applyTuningValues();
          coroutine.yield();
        }
      };
      var builder = mechanism == null ? Command.noRequirements(tuning) : mechanism.run(tuning);
      NetworkTablesBackends.ensureTuningTunableBackend();
      Tunables.publish("Tuning/" + getName() + "/Live Tuning", new CommandTunable(builder.whenCanceled(() -> m_mecanumTelemetry.stopTuning(this)).named("Live Tuning")));
    }
  }

  /**
   * Mechanism the drive's commands require.
   *
   * @return {@link Mechanism} for the drive.
   */
  public Mechanism getMechanism() {
    return mechanism;
  }


  /**
   * Create a {@link Command} to drive closed loop with robot relative chassis speeds.
   *
   * @param robotRelativeChassisSpeeds {@link Supplier} of robot relative {@link ChassisVelocities},
   *                                   such as a {@link yams.commands3.swerve.SwerveInputStream}.
   * @return {@link Command} to drive the mecanum drive.
   */
  public Command drive(Supplier<ChassisVelocities> robotRelativeChassisSpeeds) {
    return mechanism.run(coroutine -> {
      while (true) {
        setRobotRelativeChassisSpeeds(robotRelativeChassisSpeeds.get());
        coroutine.yield();
      }
    }).named("Drive");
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
    return mechanism.run(coroutine -> {
      while (true) {
        driveCartesian(x.getAsDouble(), y.getAsDouble(), rotation.getAsDouble());
        coroutine.yield();
      }
    }).named("Drive");
  }

  /**
   * Create a {@link Command} to drive closed loop with field relative chassis speeds.
   *
   * @param fieldRelativeChassisSpeeds {@link Supplier} of field relative {@link ChassisVelocities}.
   * @return {@link Command} to drive the mecanum drive.
   */
  public Command driveFieldRelative(Supplier<ChassisVelocities> fieldRelativeChassisSpeeds) {
    return mechanism.run(coroutine -> {
      while (true) {
        setFieldRelativeChassisSpeeds(fieldRelativeChassisSpeeds.get());
        coroutine.yield();
      }
    }).named("Drive Field Relative");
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
    return mechanism.run(coroutine -> {
      while (true) {
        driveCartesian(x.getAsDouble(), y.getAsDouble(), rotation.getAsDouble(), getRotation());
        coroutine.yield();
      }
    }).named("Drive Field Relative");
  }

  /**
   * Drive the robot to the given pose until canceled, stopping the drive when canceled.
   *
   * @param pose {@link Pose2d} to drive the robot to. Field relative, origin at the field's center, 0deg facing the blue alliance (+X).
   * @return {@link Command} that drives the robot toward the given pose until canceled.
   * @throws MecanumDriveConfigurationException when the returned command runs, if the translation
   *                                            or rotation PID controller is not configured.
   */
  public Command driveToPose(Pose2d pose) {
    return mechanism.run(coroutine -> {
      startDriveToPoseTuning();
      while (true) {
        // driveToPoseSetpoint already returns robot relative speeds.
        setRobotRelativeChassisSpeeds(driveToPoseSetpoint(pose));
        coroutine.yield();
      }
    }).whenCanceled(this::stop).named("Drive to Pose");
  }

  /**
   * Drive the robot to the given pose, ending once the robot is within the given tolerances, then
   * stopping the drive. The drive is also stopped when canceled.
   *
   * @param pose                 {@link Pose2d} to drive the robot to. Field relative, origin at the field's center, 0deg facing the blue alliance (+X).
   * @param translationTolerance Maximum distance from the pose to be considered at the pose.
   * @param rotationTolerance    Maximum heading error from the pose to be considered at the pose.
   * @return {@link Command} to drive the robot to the given pose.
   * @throws MecanumDriveConfigurationException when the returned command runs, if the translation
   *                                            or rotation PID controller is not configured.
   */
  public Command driveToPose(Pose2d pose, Distance translationTolerance, Angle rotationTolerance) {
    return mechanism.run(coroutine -> {
      startDriveToPoseTuning();
      while (!isNear(pose, translationTolerance, rotationTolerance)) {
        // driveToPoseSetpoint already returns robot relative speeds.
        setRobotRelativeChassisSpeeds(driveToPoseSetpoint(pose));
        coroutine.yield();
      }
      stop();
    }).whenCanceled(this::stop).named("Drive to Pose");
  }
}
