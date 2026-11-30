// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot.opmodes.teleop;

import first.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

/** Teleop for the FTC robot. The bindings are created when this opmode is selected and removed when it exits. */
@Teleop(name = "FTC Teleop")
public class FtcTeleop implements OpMode {
  /**
   * Creates the teleop opmode. This constructor is called automatically by the OpModeRobot framework when the opmode
   * is selected on the driver station.
   *
   * @param robot The robot instance to control.
   */
  public FtcTeleop(Robot robot) {
    var driver = robot.driverController;
    var operator = robot.operatorController;

    // Hold the left bumper to drive open loop, robot relative, straight from the sticks.
    driver.leftBumper().whileTrue(robot.drive.driveOpenLoop(
        () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX()));
    // Start makes the way the robot faces the field's forward.
    driver.start().onTrue(robot.drive.zeroGyro());

    // Hold the right trigger to intake, the left trigger to eject.
    operator.rightTrigger().whileTrue(robot.intake.intake());
    operator.leftTrigger().whileTrue(robot.intake.eject());
    // Hold the right bumper to spin up the flywheel; with it at speed, hold A to feed.
    operator.rightBumper().whileTrue(robot.shooter.spinUp());
    operator.a().and(robot.shooter.atSpeed()).whileTrue(robot.intake.feed());
  }
}
