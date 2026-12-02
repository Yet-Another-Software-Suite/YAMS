// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot.opmodes.auto;

import static first.robot.Constants.DriveConstants.*;
import static org.wpilib.units.Units.Seconds;

import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

/** Drive to the shooting spot while spinning up, shoot, then strafe clear and park. */
@Autonomous(name = "Shoot And Park")
public class ShootAndPark implements OpMode {
  /**
   * Creates the autonomous opmode. The OpModeRobot framework calls this when the opmode is selected on the driver
   * station.
   *
   * @param robot The robot instance to control.
   */
  public ShootAndPark(Robot robot) {
    // The routine starts when autonomous is enabled and is canceled when it is disabled.
    RobotModeTriggers.autonomous().whileTrue(routine(robot));
  }

  /**
   * The routine itself, also run by the tests.
   *
   * @param robot The robot.
   * @return {@link Command} that ends once the robot is parked.
   */
  public static Command routine(Robot robot) {
    return Command.noRequirements(coroutine -> {
      // Spin up on the way; reaching the pose ends the spin up.
      coroutine.awaitAny(robot.drive.driveToPose(SHOOTING_POSE), robot.shooter.spinUp());
      // Keep the flywheel at speed while waiting for it, then feed for a second.
      coroutine.awaitAny(robot.shooter.spinUp(), Command.noRequirements(feeding -> {
        feeding.waitUntil(robot.shooter::isAtSpeed, Seconds.of(3));
        feeding.awaitAny(robot.intake.feed(), Command.noRequirements(timer -> timer.wait(Seconds.of(1))).named("Feed Time"));
      }).named("Feed When At Speed"));
      coroutine.await(robot.drive.driveToPose(PARK_POSE));
    }).named("Shoot And Park");
  }
}
