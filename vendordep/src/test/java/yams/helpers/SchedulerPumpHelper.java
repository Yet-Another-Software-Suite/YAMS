// Copyright (c) 2025-2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.helpers;

import static org.wpilib.units.Units.*;

import java.util.concurrent.atomic.AtomicLong;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Time;
import yams.core.motorcontrollers.SmartMotorController;

/**
 * Integration test helper class that will run the command scheduler. Use of
 * this class requires that your test class be extended from
 * {@link TestWithScheduler}.
 */
public final class SchedulerPumpHelper {
  private static int defaultHeartbeatInMs = 20;

  /**
   * Static class. Do not initialize.
   */
  private SchedulerPumpHelper() {}

  /**
   * Change the default heartbeat for the scheduler pump.
   *
   * @param defaultHeartbeatInMs Heartbeat in milliseconds
   */
  public static void setDefaultHeartbeat(int defaultHeartbeatInMs) {
    SchedulerPumpHelper.defaultHeartbeatInMs = defaultHeartbeatInMs;
  }

  /**
   * Helper to figure out what heartbeat to use.
   *
   * @param optionalHeartbeatInMs Optional heartbeat in array form to simulate
   *                              optional parameters
   * @return The heartbeat to use
   */
  private static int getHeartbeatToUse(int[] optionalHeartbeatInMs) {
    if (optionalHeartbeatInMs.length > 1) {
      throw new IllegalArgumentException("There can be only one optional heartbeat parameter.");
    }
    return optionalHeartbeatInMs.length > 0 ? optionalHeartbeatInMs[0] : defaultHeartbeatInMs;
  }

  /**
   * Have simulated motor controllers report where they start, by running them for 200 ms without
   * moving a mechanism. REVLib turns on an encoder's status frame when the encoder is first read, and
   * a simulated SPARK takes a few loops to send the first one, so until then its position reads 0. A
   * robot constructs its motor controllers long before it is enabled.
   *
   * @param motorControllers Motor controllers to wait for.
   */
  public static synchronized void letDevicesRun(SmartMotorController... motorControllers) {
    for (SmartMotorController smc : motorControllers) {
      smc.getMechanismPosition();
    }
    SimHooks.pauseTiming();
    try {
      for (int i = 0; i < 10; i++) {
        SimHooks.stepTiming(Milliseconds.of(defaultHeartbeatInMs).in(Seconds));
        Thread.sleep(1);
      }
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    } finally {
      SimHooks.resumeTiming();
    }
  }

  /**
   * Run the command scheduler every heartbeatInMs for a durationInMs amount of
   * time. Calls will be serialized as the Scheduler is not threadsafe, so beware
   * of deadlocks. As of this writing, parallel testing is NOT the default mode
   * for JUnit. So if you have not decorated your tests to run in parallel, you
   * are fine.
   *
   * <p>WPILib's simulated clock is paused and stepped by hand meanwhile. A simulated SPARK runs its
   * firmware on that clock, and only when a paused clock is stepped (REVLib 2027.0.0-beta-1).
   *
   * @param cycleRunnable 		Runnable that runs at the end of each cycle.
   * @param durationInMs          Duration to run in milliseconds
   * @param optionalHeartbeatInMs Optional pump time in milliseconds. If omitted,
   *                              20ms default unless changed.
   * @throws InterruptedException Thrown if sleeping interrupted
   */
  public static synchronized void runForDuration(
      Runnable cycleRunnable, Time durationInMs, int... optionalHeartbeatInMs)
      throws InterruptedException {
    int heartbeatToUseInMs = getHeartbeatToUse(optionalHeartbeatInMs);
    long start = System.currentTimeMillis();
    AtomicLong time = new AtomicLong();
    RobotController.setTimeSource(time::get);
    SimHooks.pauseTiming();

    try {
      for (int i = 0; i < durationInMs.in(Milliseconds) / heartbeatToUseInMs; i++) {
        Time now = Milliseconds.of(heartbeatToUseInMs).times(i);
        time.set((long) now.in(Nanoseconds));
        CommandScheduler.getInstance().run();
        // Waits for the notifiers that come due, such as a closed loop on the SystemCore.
        SimHooks.stepTiming(Milliseconds.of(heartbeatToUseInMs).in(Seconds));
        // Phoenix 6 refreshes its simulated status signals from a thread of its own, in real time.
        Thread.sleep(1);
        if (cycleRunnable != null) cycleRunnable.run();
      }
    } finally {
      SimHooks.resumeTiming();
      // Otherwise this override leaks into every later test in the same JVM.
      RobotController.setTimeSource(RobotController::getMonotonicTime);
    }
    //		while (System.currentTimeMillis() < (start + durationInMs.in(Units.Milliseconds))) {
    //			CommandScheduler.getInstance().run();
    //			Thread.sleep(heartbeatToUseInMs);
    ////			SimHooks.stepTiming(heartbeatToUseInMs);
    //		}
  }
}
