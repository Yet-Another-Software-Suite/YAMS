// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot.mechanisms;

import static first.robot.Constants.CAN_BUS;
import static first.robot.Constants.DriveConstants.*;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import com.revrobotics.spark.A301;
import com.revrobotics.util.CANPorts;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.hardware.imu.OnboardIMU.MountOrientation;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yams.commands3.config.MecanumDriveConfig;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.mecanum.MecanumDrive;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.local.A301Wrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * A mecanum drive on four FIRST A301s. The A301 has no closed loop of its own, so YAMS runs each
 * wheel's velocity loop on the SystemCore. The drive drives closed loop from {@link ChassisVelocities},
 * or open loop from three stick axes, like WPILib's {@code MecanumDrive}.
 */
public class DriveMechanism implements Mechanism {
  /** The SystemCore's IMU, lying flat. */
  private final OnboardIMU gyro = new OnboardIMU(MountOrientation.FLAT);

  private final MecanumDrive drive = new MecanumDrive(MecanumDriveConfig.create(this,
          wheelMotor("FrontLeft", FRONT_LEFT_ID), FRONT_LEFT,
          wheelMotor("FrontRight", FRONT_RIGHT_ID), FRONT_RIGHT,
          wheelMotor("BackLeft", BACK_LEFT_ID), BACK_LEFT,
          wheelMotor("BackRight", BACK_RIGHT_ID), BACK_RIGHT)
      .withWheelDiameter(WHEEL_DIAMETER)
      .withGyro(gyro::getRotation3d)
      .withMaximumWheelSpeed(MAX_WHEEL_SPEED)
      .withMaximumChassisSpeed(MAX_SPEED, MAX_ANGULAR_SPEED)
      .withTranslationController(new PIDController(TRANSLATION_KP, 0, 0))
      .withRotationController(new PIDController(ROTATION_KP, 0, 0))
      .withTelemetry("Drive", TelemetryVerbosity.HIGH));

  /**
   * One wheel's A301. The four are built the same.
   *
   * @param name  Telemetry name.
   * @param canId CAN ID.
   * @return The wheel's {@link SmartMotorController}.
   */
  private SmartMotorController wheelMotor(String name, int canId) {
    double wheelRadius = WHEEL_DIAMETER.in(Meters) / 2;
    return new A301Wrapper(new A301(CANPorts.fromBusId(CAN_BUS), canId), new SmartMotorControllerConfig(this)
        .withGearing(new MechanismGearing(GEARBOX_REDUCTION))
        .withClosedLoopController(WHEEL_KP, 0, 0)
        .withFeedforward(new SimpleMotorFeedforward(0, WHEEL_KV))
        .withZeroPower(MotorMode.BRAKE)
        // Simulation only: each wheel moves a quarter of the robot.
        .withMomentOfInertia(KilogramSquareMeters.of(ROBOT_MASS.in(Kilograms) / 4 * wheelRadius * wheelRadius))
        .withTelemetry(name, TelemetryVerbosity.HIGH));
  }

  /**
   * Drive closed loop with field relative speeds, such as from a {@link yams.commands3.swerve.SwerveInputStream}.
   *
   * @param speeds Field relative speeds.
   * @return {@link Command} that drives until canceled.
   */
  public Command driveFieldRelative(Supplier<ChassisVelocities> speeds) {
    return drive.driveFieldRelative(speeds);
  }

  /**
   * Drive open loop, robot relative, straight from the sticks.
   *
   * @param forward  Forward, -1 to 1.
   * @param left     Left, -1 to 1.
   * @param rotation Counterclockwise, -1 to 1.
   * @return {@link Command} that drives until canceled.
   */
  public Command driveOpenLoop(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier rotation) {
    return drive.drive(forward, left, rotation);
  }

  /**
   * Drive to a field relative pose, ending once there.
   *
   * @param pose Pose to drive to.
   * @return {@link Command}
   */
  public Command driveToPose(Pose2d pose) {
    return drive.driveToPose(pose, POSE_TOLERANCE, HEADING_TOLERANCE);
  }

  /**
   * Make the robot's current heading the field's forward.
   *
   * @return {@link Command}
   */
  public Command zeroGyro() {
    return Command.noRequirements(coroutine -> drive.zeroGyro()).named("Zero Gyro");
  }

  /**
   * The robot's pose on the field.
   *
   * @return Pose.
   */
  public Pose2d getPose() {
    return drive.getPose();
  }

  /**
   * The YAMS {@link MecanumDrive}, for a {@link yams.commands3.swerve.SwerveInputStream}.
   *
   * @return The drive.
   */
  public MecanumDrive getMecanumDrive() {
    return drive;
  }

  /** Publishes YAMS telemetry and updates the pose estimate. Called from {@link first.robot.Robot#robotPeriodic()}. */
  public void periodic() {
    drive.updateTelemetry();
  }

  /** Steps the YAMS simulation. Run in its own Notifier, started in {@link first.robot.Robot#simulationInit()}. */
  public void simulationPeriodic() {
    drive.simIterate();
  }
}
