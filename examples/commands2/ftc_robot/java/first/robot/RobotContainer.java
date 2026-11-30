// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot;

import static first.robot.Constants.DriveConstants.*;
import static first.robot.Constants.OperatorConstants.*;

import first.robot.subsystems.DriveSubsystem;
import first.robot.subsystems.IntakeSubsystem;
import first.robot.subsystems.ShooterSubsystem;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandNiDsXboxController;
import yams.commands2.swerve.SwerveInputStream;

/** Holds the drive, intake and shooter, and binds them to the driver's and operator's controllers. */
public class RobotContainer {
  public final DriveSubsystem drive = new DriveSubsystem();
  public final IntakeSubsystem intake = new IntakeSubsystem();
  public final ShooterSubsystem shooter = new ShooterSubsystem();

  private final CommandNiDsXboxController driverController = new CommandNiDsXboxController(DRIVER_CONTROLLER_PORT);
  private final CommandNiDsXboxController operatorController = new CommandNiDsXboxController(OPERATOR_CONTROLLER_PORT);

  /**
   * Field relative speeds from the driver's sticks: left stick to drive, right stick to turn. A stick's forward is
   * negative Y and its right is positive X, so each axis is negated: forward drives forward, left strafes left, and
   * right stick left turns counterclockwise.
   */
  private final SwerveInputStream driveInput = SwerveInputStream.of(drive.getMecanumDrive(),
          () -> -driverController.getLeftY(),
          () -> -driverController.getLeftX(),
          () -> -driverController.getRightX())
      .withDeadband(DEADBAND)
      .withCubeTranslationControllerAxis()
      .withAllianceRelativeControl();

  public RobotContainer() {
    // Closed loop, field relative driving unless something else is using the drive.
    drive.setDefaultCommand(drive.driveFieldRelative(driveInput).withName("Drive Field Relative"));
    configureBindings();
  }

  private void configureBindings() {
    // Hold the left bumper to drive open loop, robot relative, straight from the sticks.
    driverController.leftBumper().whileTrue(drive.driveOpenLoop(
        () -> -driverController.getLeftY(),
        () -> -driverController.getLeftX(),
        () -> -driverController.getRightX()).withName("Drive Open Loop"));
    // Start makes the way the robot faces the field's forward.
    driverController.start().onTrue(drive.zeroGyro());

    // Hold the right trigger to intake, the left trigger to eject.
    operatorController.rightTrigger().whileTrue(intake.intake());
    operatorController.leftTrigger().whileTrue(intake.eject());
    // Hold the right bumper to spin up the flywheel; with it at speed, hold A to feed.
    operatorController.rightBumper().whileTrue(shooter.spinUp());
    operatorController.a().and(shooter.atSpeed()).whileTrue(intake.feed());
  }

  /**
   * Drive to the shooting spot while spinning up, shoot, then strafe clear and park.
   *
   * @return Autonomous {@link Command}.
   */
  public Command getAutonomousCommand() {
    return Commands.sequence(
        Commands.deadline(drive.driveToPose(SHOOTING_POSE), shooter.spinUp()),
        Commands.deadline(
            Commands.waitUntil(shooter.atSpeed()).withTimeout(3).andThen(intake.feed().withTimeout(1)),
            shooter.spinUp()),
        drive.driveToPose(PARK_POSE))
        .withName("Shoot And Park");
  }
}
