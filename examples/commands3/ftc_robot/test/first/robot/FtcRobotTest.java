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

import first.robot.opmodes.auto.ShootAndPark;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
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
    DriverStationSim.resetData();
    final Robot robot = new Robot();
    SimHooks.pauseTiming();
    final Thread robotThread = new Thread(robot::startCompetition);
    robotThread.start();
    SimHooks.waitForProgramStart();
    try {
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      step(0.5);

      // The intake pulls in at its voltage.
      final Command intake = robot.intake.intake();
      Scheduler.getDefault().schedule(intake);
      step(1);
      System.out.printf("intake: %.0f RPM%n", robot.intake.getSpeed().in(RPM));
      assertTrue(robot.intake.getSpeed().in(RPM) > 100, "the intake spins inward");
      Scheduler.getDefault().cancel(intake);

      // The flywheel reaches the shooting speed.
      final Command spinUp = robot.shooter.spinUp();
      Scheduler.getDefault().schedule(spinUp);
      step(2);
      System.out.printf("shooter: %.0f RPM%n", robot.shooter.getSpeed().in(RPM));
      assertEquals(SHOOT_SPEED.in(RPM), robot.shooter.getSpeed().in(RPM), SPEED_TOLERANCE.in(RPM),
          "the flywheel holds the shooting speed");
      Scheduler.getDefault().cancel(spinUp);
      step(3);

      // The autonomous drives to the shooting spot, feeds a game piece at speed, then parks.
      final Command auto = ShootAndPark.routine(robot);
      Scheduler.getDefault().schedule(auto);
      double fastestFeed = 0;
      for (int i = 0; i < Math.round(15 / kLoopSeconds) && Scheduler.getDefault().isScheduledOrRunning(auto); i++) {
        SimHooks.stepTiming(kLoopSeconds);
        if (robot.shooter.isAtSpeed()) {
          fastestFeed = Math.max(fastestFeed, robot.intake.getSpeed().in(RPM));
        }
      }
      assertFalse(Scheduler.getDefault().isScheduledOrRunning(auto), "the autonomous ends");
      assertTrue(fastestFeed > 100, "the intake feeds while the flywheel is at speed");
      final Pose2d pose = robot.drive.getPose();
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
