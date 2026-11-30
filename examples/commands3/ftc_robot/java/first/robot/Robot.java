// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot;

import static first.robot.Constants.OperatorConstants.*;

import first.robot.mechanisms.DriveMechanism;
import first.robot.mechanisms.IntakeMechanism;
import first.robot.mechanisms.ShooterMechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandNiDsXboxController;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.Notifier;
import yams.commands3.swerve.SwerveInputStream;

/**
 * An FTC robot: a mecanum drive, an intake and a flywheel, every motor a FIRST A301. The bindings live in
 * {@link first.robot.opmodes.teleop.FtcTeleop}, and the autonomous in {@link first.robot.opmodes.auto.ShootAndPark},
 * which {@link OpModeRobot} finds through their annotations. If you change the name of this class or the package after
 * creating this project, you must also update the Main.java file in the project.
 */
public class Robot extends OpModeRobot {
  public final DriveMechanism drive = new DriveMechanism();
  public final IntakeMechanism intake = new IntakeMechanism();
  public final ShooterMechanism shooter = new ShooterMechanism();

  public final CommandNiDsXboxController driverController = new CommandNiDsXboxController(DRIVER_CONTROLLER_PORT);
  public final CommandNiDsXboxController operatorController = new CommandNiDsXboxController(OPERATOR_CONTROLLER_PORT);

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

  /** Notifier running the simulation, kept so it is not garbage collected. */
  private Notifier simulationNotifier;

  public Robot() {
    // Closed loop, field relative driving unless something else is using the drive.
    drive.setDefaultCommand(drive.driveFieldRelative(driveInput));
  }

  @Override
  public void robotPeriodic() {
    // Runs the scheduler, which runs the commands.
    Scheduler.getDefault().run();
    drive.periodic();
    intake.periodic();
    shooter.periodic();
  }

  /** Runs the simulation in its own Notifier, every robot loop period. */
  @Override
  public void simulationInit() {
    simulationNotifier = new Notifier(() -> {
      drive.simulationPeriodic();
      intake.simulationPeriodic();
      shooter.simulationPeriodic();
    });
    simulationNotifier.setName("FTC Robot Simulation");
    simulationNotifier.startPeriodic(getPeriod());
  }
}
