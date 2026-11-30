// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot;

import static first.robot.Constants.DriveConstants.*;
import static first.robot.Constants.ShooterConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;

import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Runs the robot in simulation: the flywheel spins up, the intake pulls in, and the autonomous drives to the shooting
 * spot, shoots and parks.
 */
class FtcRobotTest {
  private static final double kLoopSeconds = 0.02;

  @Test
  void intakeShooterAndAutonomous() throws InterruptedException {
    assertTrue(HAL.initialize());
    SimHooks.pauseTiming();
    DriverStationSim.resetData();
    final Robot robot = new Robot();
    final Thread robotThread = new Thread(robot::startCompetition);
    robotThread.start();
    SimHooks.waitForProgramStart();
    final RobotContainer container = robot.robotContainer;
    try {
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      step(0.5);

      // The intake pulls in at its voltage.
      final Command intake = container.intake.intake();
      CommandScheduler.getInstance().schedule(intake);
      step(1);
      System.out.printf("intake: %.0f RPM%n", container.intake.getSpeed().in(RPM));
      assertTrue(container.intake.getSpeed().in(RPM) > 100, "the intake spins inward");
      intake.cancel();

      // The flywheel reaches the shooting speed.
      final Command spinUp = container.shooter.spinUp();
      CommandScheduler.getInstance().schedule(spinUp);
      step(2);
      System.out.printf("shooter: %.0f RPM%n", container.shooter.getSpeed().in(RPM));
      assertEquals(SHOOT_SPEED.in(RPM), container.shooter.getSpeed().in(RPM), SPEED_TOLERANCE.in(RPM),
          "the flywheel holds the shooting speed");
      spinUp.cancel();
      step(3);

      // The autonomous drives to the shooting spot, feeds a game piece at speed, then parks.
      final Command auto = container.getAutonomousCommand();
      CommandScheduler.getInstance().schedule(auto);
      double fastestFeed = 0;
      for (int i = 0; i < Math.round(15 / kLoopSeconds) && auto.isScheduled(); i++) {
        SimHooks.stepTiming(kLoopSeconds);
        if (container.shooter.atSpeed().getAsBoolean()) {
          fastestFeed = Math.max(fastestFeed, container.intake.getSpeed().in(RPM));
        }
      }
      assertFalse(auto.isScheduled(), "the autonomous ends");
      assertTrue(fastestFeed > 100, "the intake feeds while the flywheel is at speed");
      final Pose2d pose = container.drive.getPose();
      System.out.printf("parked at %s%n", pose);
      assertEquals(0, pose.getTranslation().getDistance(PARK_POSE.getTranslation()), 2 * POSE_TOLERANCE.in(Meters),
          "parked");
    } finally {
      robot.endCompetition();
      robotThread.join();
      robot.close();
      SimHooks.resumeTiming();
    }
  }

  private static void step(double seconds) {
    for (int i = 0; i < Math.round(seconds / kLoopSeconds); i++) {
      SimHooks.stepTiming(kLoopSeconds);
    }
  }
}
