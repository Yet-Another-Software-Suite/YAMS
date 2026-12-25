// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeFalse;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.MilliOhms;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

// import com.ctre.phoenix6.hardware.TalonFX; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFXS; // Needs Phoenix 6
// import com.revrobotics.spark.A301; // Needs REVLib
// import com.revrobotics.spark.SparkFlex; // Needs REVLib
// import com.revrobotics.spark.SparkMax; // Needs REVLib
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.UUID;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.DisabledIfEnvironmentVariable;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.simulation.SimHooks;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
// import yams.core.motorcontrollers.local.A301Wrapper; // Needs REVLib
// import yams.core.motorcontrollers.local.NovaWrapper; // Needs ThriftyLib
// import yams.core.motorcontrollers.local.SparkWrapper; // Needs REVLib
// import yams.core.motorcontrollers.remote.TalonFXSWrapper; // Needs Phoenix 6
// import yams.core.motorcontrollers.remote.TalonFXWrapper; // Needs Phoenix 6
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.SmartMotorControllerTestSubsystem;
import yams.helpers.TestWithScheduler;

/**
 * Tests that {@link BatterySim} models the shared simulated battery sagging and draining as
 * multiple {@link SmartMotorController}s draw heavy current simultaneously, mirroring what happens
 * on a real robot when several mechanisms are commanded at once.
 */
public class BatterySimTest {
  private static int offset = 0;

  /**
   * Allowed slack when asserting that voltage does not rise, to absorb floating point/timing noise
   * without masking a real regression (which showed up as multi-volt jumps).
   */
  private static final double VOLTAGE_RISE_TOLERANCE = 0.05;

  /**
   * Build five heavily-loadable {@link SmartMotorController}s (one per supported vendor wrapper),
   * each with its own {@link SmartMotorControllerTestSubsystem} and simulation set up, ready to be
   * commanded to a heavy duty cycle.
   */
  private static List<SmartMotorController> createHeavyLoadSmcs() {
    offset += 1;
    SmartMotorControllerConfig baseConfig =
        new yams.commands2.config.SmartMotorControllerConfig()
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
            .withZeroPower(MotorMode.COAST)
            .withStatorCurrentLimit(Amps.of(80))
            .withMotorInverted(false)
            .withControlMode(ControlMode.OPEN_LOOP)
            // A heavy load (well above the 0.02 kgm^2 default) keeps the motor accelerating slowly,
            // so
            // it stays near its high-current stall region for the whole test window instead of
            // quickly spinning up towards free speed and current dropping off a stable, heavily
            // loaded mechanism rather than a fast, lightly loaded one.
            .withMomentOfInertia(KilogramSquareMeters.of(2.0));

    List<SmartMotorController> smcs = new ArrayList<>();
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // smcs.add(
        // new SparkWrapper(
            // DeviceCreator.createSparkMax(),
            // DCMotor.getNeo(1),
            // ((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(
                    // "BatterySim SparkMax(" + (10 + offset) + ") NEO", TelemetryVerbosity.LOW)));
    // End of what needs REVLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // smcs.add(
        // new SparkWrapper(
            // DeviceCreator.createSparkFlex(),
            // DCMotor.getNeoVortex(1),
            // ((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(
                    // "BatterySim SparkFlex(" + (20 + offset) + ") Vortex", TelemetryVerbosity.LOW)));
    // End of what needs REVLib.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // smcs.add(
        // new TalonFXSWrapper(
            // DeviceCreator.createTalonFXS(),
            // DCMotor.getNeo(1),
            // ((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(
                    // "BatterySim TalonFXS(" + (30 + offset) + ") NEO", TelemetryVerbosity.LOW)));
    // End of what needs Phoenix 6.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // smcs.add(
        // new TalonFXWrapper(
            // DeviceCreator.createTalonFX(),
            // DCMotor.getKrakenX60(1),
            // ((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(
                    // "BatterySim TalonFX(" + (40 + offset) + ") Kraken", TelemetryVerbosity.LOW)));
    // End of what needs Phoenix 6.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // smcs.add(
        // new NovaWrapper(
            // DeviceCreator.createNova(),
            // DCMotor.getNeo(1),
            // DeviceCreator.withNovaProfile(((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(
                    // "BatterySim Nova(" + (50 + offset) + ") NEO", TelemetryVerbosity.LOW), false)));
    // End of what needs ThriftyLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // smcs.add(
        // new A301Wrapper(
            // DeviceCreator.createA301(),
            // DeviceCreator.withoutCurrentLimits(((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry("BatterySim A301(" + (60 + offset) + ")", TelemetryVerbosity.LOW))));
    // End of what needs REVLib.

    for (SmartMotorController smc : smcs) {
      SmartMotorControllerTestSubsystem subsys =
          (SmartMotorControllerTestSubsystem)
              ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
      subsys.setSMC(smc);
      smc.setupSimulation();
      subsys.testRunning = true;
    }
    assumeFalse(smcs.isEmpty(), "Needs a motor controller, and no vendor is in the build");
    return smcs;
  }

  /** Build a duty cycle command for the given {@link SmartMotorController}. */
  private static Command dutyCycleCommand(SmartMotorController smc, double dutyCycle) {
    return ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setDutyCycle(dutyCycle);
  }

  /**
   * Schedule a heavy (near-stall) duty cycle command for the given {@link SmartMotorController}.
   */
  private static Command heavyLoadCommand(SmartMotorController smc) {
    return dutyCycleCommand(smc, 1.0);
  }

  /**
   * Force the simulated battery to a fully depleted state by enabling discharge with a vanishingly
   * small capacity and running a brief heavy load any nonzero current instantly exhausts it.
   * Returns the {@link SmartMotorController}s used to do it, still under heavy load, so the caller
   * can drive further scenarios (e.g. idling or continuing to load a dead battery).
   */
  private static List<SmartMotorController> drainBatteryToEmpty() throws InterruptedException {
    BatterySim.enableDischarge(1e-6, Volts.of(12.0), MilliOhms.of(20));
    List<SmartMotorController> smcs = createHeavyLoadSmcs();
    for (SmartMotorController smc : smcs) {
      TestWithScheduler.schedule(heavyLoadCommand(smc));
    }
    TestWithScheduler.cycle(Seconds.of(0.5));
    return smcs;
  }

  /**
   * Close an {@link SmartMotorController} and its underlying vendor device, freeing HAL handles and
   * scheduler registrations.
   */
  private static void closeSmc(SmartMotorController smc) {
    SmartMotorControllerCommandRegistry.removeCommands(
        ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem());
    CommandScheduler.getInstance()
        .unregisterSubsystem(
            (SmartMotorControllerTestSubsystem)
                ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig())
                    .getSubsystem());
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .close();
    smc.close();
    DeviceCreator.silence(smc);

    Object motorController = smc.getMotorController();
    DeviceCreator.closeMotorController(motorController);
  }

  /**
   * Track the lowest {@link SystemcoreSim#getVInVoltage()} seen while cycling the scheduler for the
   * given duration. Each registered subsystem's {@code simulationPeriodic()} updates the shared
   * battery voltage sequentially within a tick, so a single instantaneous read after the fact is
   * noisy; the minimum over the whole window reliably captures the worst-case sag instead.
   *
   * @implNote Seeded with {@link Double#POSITIVE_INFINITY}, not the pre-cycle voltage the latter
   *     can be a stale reading from before this window's simulation ticks ran (e.g. the raw HAL
   *     default of 12V, which is below a fully-charged battery's true ~12.9V open circuit voltage),
   *     which would otherwise mask the real value for this window and make a later window look like
   *     a false rise.
   */
  private static double minVoltageOverCycle(double seconds) throws InterruptedException {
    double[] minVoltage = {Double.POSITIVE_INFINITY};
    TestWithScheduler.cycle(
        Seconds.of(seconds),
        () -> minVoltage[0] = Math.min(minVoltage[0], SystemcoreSim.getVInVoltage()));
    return minVoltage[0];
  }

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void testHeavyLoadFromMultipleSmcsSagsBatteryVoltage() throws InterruptedException {
    // List<SmartMotorController> smcs = createHeavyLoadSmcs();
    // try {
      // // Let the sim settle at idle (zero duty cycle) and record the baseline voltage.
      // double idleVoltage = minVoltageOverCycle(0.5);

      // // Command a single motor to a heavy duty cycle and measure the resulting sag.
      // TestWithScheduler.schedule(heavyLoadCommand(smcs.get(0)));
      // double singleMotorVoltage = minVoltageOverCycle(0.3);

      // // Now command every remaining motor to a heavy duty cycle at the same time.
      // for (int i = 1; i < smcs.size(); i++) {
        // TestWithScheduler.schedule(heavyLoadCommand(smcs.get(i)));
      // }
      // double allMotorsVoltage = minVoltageOverCycle(0.3);

      // System.out.println("Idle voltage: " + idleVoltage);
      // System.out.println("Single motor heavy load voltage: " + singleMotorVoltage);
      // System.out.println("All motors heavy load voltage: " + allMotorsVoltage);

      // assertTrue(
          // singleMotorVoltage < idleVoltage,
          // "Voltage should sag below idle once a single motor is drawing heavy current.");
      // assertTrue(
          // allMotorsVoltage < singleMotorVoltage,
          // "Voltage should sag further once every motor is drawing heavy current simultaneously.");
    // } finally {
      // smcs.forEach(BatterySimTest::closeSmc);
    // }
  // }
  // End of what needs REVLib.

  @Test
  void testSustainedHeavyLoadDrainsBatteryStateOfCharge() throws InterruptedException {
    // Use a small capacity so a couple of simulated seconds of heavy current draw is a measurable
    // fraction of the battery, without needing to simulate a realistic multi-hour match.
    // @implNote BatterySim's current-draw bookkeeping is process-global and never cleared per SMC,
    // so other test classes' leftover current draws can still be contributing when this runs as
    // part of the full suite; only assert the direction of the drain (strictly below full), not a
    // specific magnitude, so the test stays reliable regardless of run order.
    BatterySim.enableDischarge(2.0, Volts.of(12.0), MilliOhms.of(20));
    List<SmartMotorController> smcs = createHeavyLoadSmcs();
    try {
      assertTrue(BatterySim.getStateOfCharge() == 1.0, "Battery should start fully charged.");

      for (SmartMotorController smc : smcs) {
        TestWithScheduler.schedule(heavyLoadCommand(smc));
      }
      TestWithScheduler.cycle(Seconds.of(0.2));

      double stateOfCharge = BatterySim.getStateOfCharge();
      System.out.println("State of charge after sustained heavy load: " + stateOfCharge);
      assertTrue(
          stateOfCharge < 1.0,
          "Sustained heavy current draw from multiple motors should drain the battery's state of "
              + "charge.");
    } finally {
      smcs.forEach(BatterySimTest::closeSmc);
      BatterySim.disableDischarge();
    }
  }

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void testFullyChargedBatteryVoltage() throws InterruptedException {
    // BatterySim.enableDischarge(2.0, Volts.of(12.0), MilliOhms.of(20));
    // List<SmartMotorController> smcs = createHeavyLoadSmcs();
    // try {
      // assertTrue(BatterySim.getStateOfCharge() == 1.0, "Battery should start fully charged.");

      // // A fresh, fully charged battery sits at the top of BatterySim's discharge curve, above the
      // // flat 12 V used when discharge simulation is disabled.
      // double idleVoltage = minVoltageOverCycle(0.2);
      // System.out.println("Fully charged idle voltage: " + idleVoltage);
      // assertTrue(
          // idleVoltage > 12.0, "A fully charged, unloaded battery should read above nominal 12V.");

      // for (SmartMotorController smc : smcs) {
        // TestWithScheduler.schedule(heavyLoadCommand(smc));
      // }
      // double loadedVoltage = minVoltageOverCycle(0.2);
      // System.out.println("Fully charged voltage under heavy load: " + loadedVoltage);

      // assertTrue(
          // loadedVoltage < idleVoltage,
          // "Voltage should sag from nominal once multiple motors draw heavy current, even on a full "
              // + "battery.");
      // assertTrue(
          // BatterySim.getStateOfCharge() < 1.0,
          // "Drawing current from a fully charged battery should begin depleting its state of "
              // + "charge.");
    // } finally {
      // smcs.forEach(BatterySimTest::closeSmc);
      // BatterySim.disableDischarge();
    // }
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void testEmptyBatteryVoltage() throws InterruptedException {
    // List<SmartMotorController> smcs = drainBatteryToEmpty();
    // try {
      // assertTrue(BatterySim.getStateOfCharge() == 0.0, "Battery should be fully depleted.");

      // // Stop drawing current and let the depleted battery settle towards its empty open-circuit
      // // voltage, which BatterySim's discharge curve puts well below a healthy battery's ~12 V.
      // for (SmartMotorController smc : smcs) {
        // TestWithScheduler.schedule(dutyCycleCommand(smc, 0.0));
      // }
      // double deadIdleVoltage = minVoltageOverCycle(0.2);
      // System.out.println("Depleted battery idle voltage: " + deadIdleVoltage);
      // assertTrue(
          // deadIdleVoltage < 10.0,
          // "A fully depleted battery should sag well below a healthy battery's nominal voltage.");
    // } finally {
      // smcs.forEach(BatterySimTest::closeSmc);
      // BatterySim.disableDischarge();
    // }
  // }
  // End of what needs REVLib.

  /**
   * Restore {@link BatterySim}'s default current &rarr; capacity fraction curve after a test
   * replaces it, so later tests in the suite (which rely on the shipped defaults) aren't affected
   * by test execution order.
   *
   * @implNote These values must be kept in sync with {@code BatterySim}'s
   *     {@code CURRENT_TO_CAPACITY_FRACTION} static initializer.
   */
  private static void restoreDefaultCapacityDerating() {
    InterpolatingDoubleTreeMap defaults = new InterpolatingDoubleTreeMap();
    defaults.put(0.9, 1.000);
    defaults.put(18.0, 0.758);
    defaults.put(27.0, 0.718);
    defaults.put(36.0, 0.679);
    defaults.put(45.0, 0.639);
    defaults.put(54.0, 0.599);
    BatterySim.replaceCapacityDerating(defaults);
  }

  @Test
  // Steps 6 hours of simulated time, which takes about 45 minutes on a CI runner.
  @DisabledIfEnvironmentVariable(
      named = "CI",
      matches = "true",
      disabledReason = "Too slow for CI runners")
  void testHighCurrentDrainsCapacityFasterThanLowCurrentForSameAmpHours() {
    // BatterySim integrates discharge using Timer.getTimestamp(), which reads the HAL's actual
    // (simulated) FPGA clock rather than RobotController's overridable time source. SimHooks.
    // stepTiming() jumps that clock forward synchronously, letting each scenario integrate hours
    // of simulated discharge in a single deterministic step instead of pumping the scheduler in
    // real time.
    UUID highCurrentId = UUID.randomUUID();
    UUID lowCurrentId = UUID.randomUUID();
    try {
      // A large capacity keeps both scenarios well away from the 0%/100% clamp, so the comparison
      // isolates the rate-derating effect rather than saturation.
      BatterySim.enableDischarge(1000.0, Volts.of(12.0), MilliOhms.of(20));

      // 54A for 0.1 hours (360s) draws the same 5.4 Ah as 0.9A for 6 hours (21600s).
      BatterySim.calculateVoltage(highCurrentId, 54.0);
      SimHooks.stepTiming(360.0);
      BatterySim.calculateVoltage(highCurrentId, 54.0);
      double highCurrentSoc = BatterySim.getStateOfCharge();

      BatterySim.resetDischarge();
      BatterySim.removeCurrent(highCurrentId);

      BatterySim.calculateVoltage(lowCurrentId, 0.9);
      SimHooks.stepTiming(21_600.0);
      BatterySim.calculateVoltage(lowCurrentId, 0.9);
      double lowCurrentSoc = BatterySim.getStateOfCharge();

      System.out.println("State of charge after 5.4 Ah at 54A: " + highCurrentSoc);
      System.out.println("State of charge after 5.4 Ah at 0.9A: " + lowCurrentSoc);
      assertTrue(
          highCurrentSoc < lowCurrentSoc,
          "Drawing the same amp-hours at a high discharge current should drain more of the "
              + "battery's capacity than drawing them at a low discharge current (Peukert "
              + "effect).");
    } finally {
      BatterySim.removeCurrent(highCurrentId);
      BatterySim.removeCurrent(lowCurrentId);
      BatterySim.disableDischarge();
    }
  }

  @Test
  // Steps 2 hours of simulated time, which takes about 15 minutes on a CI runner.
  @DisabledIfEnvironmentVariable(
      named = "CI",
      matches = "true",
      disabledReason = "Too slow for CI runners")
  void testReplaceCapacityDeratingUsesCustomCurve() {
    UUID defaultCurveId = UUID.randomUUID();
    UUID customCurveId = UUID.randomUUID();
    try {
      BatterySim.enableDischarge(1000.0, Volts.of(12.0), MilliOhms.of(20));

      // Draw 30A for 1 hour (30 Ah) against the shipped default derating curve.
      BatterySim.calculateVoltage(defaultCurveId, 30.0);
      SimHooks.stepTiming(3_600.0);
      BatterySim.calculateVoltage(defaultCurveId, 30.0);
      double defaultCurveSoc = BatterySim.getStateOfCharge();

      BatterySim.resetDischarge();
      BatterySim.removeCurrent(defaultCurveId);

      // A single-entry table always reports the same fraction, regardless of current: a much
      // harsher derating (0.5) than the default curve's ~0.7 fraction around 30A.
      InterpolatingDoubleTreeMap harshDerating = new InterpolatingDoubleTreeMap();
      harshDerating.put(0.0, 0.5);
      BatterySim.replaceCapacityDerating(harshDerating);

      BatterySim.calculateVoltage(customCurveId, 30.0);
      SimHooks.stepTiming(3_600.0);
      BatterySim.calculateVoltage(customCurveId, 30.0);
      double customCurveSoc = BatterySim.getStateOfCharge();

      System.out.println("State of charge with default derating curve: " + defaultCurveSoc);
      System.out.println("State of charge with harsher custom derating curve: " + customCurveSoc);
      assertTrue(
          customCurveSoc < defaultCurveSoc,
          "A custom capacity derating curve with a harsher fraction should drain more state of "
              + "charge than the default curve for the same current and duration.");
    } finally {
      BatterySim.removeCurrent(defaultCurveId);
      BatterySim.removeCurrent(customCurveId);
      BatterySim.disableDischarge();
      restoreDefaultCapacityDerating();
    }
  }

  @Test
  void testCalculateVoltageIsThreadSafe() throws InterruptedException {
    // Each mechanism may run its simulation in its own Notifier, so several threads register,
    // update and remove their current draws at once.
    final int threadCount = 8;
    final int iterations = 20_000;
    final List<Throwable> failures = Collections.synchronizedList(new ArrayList<>());
    final List<Thread> threads = new ArrayList<>();
    for (int t = 0; t < threadCount; t++) {
      Thread thread = new Thread(() -> {
        for (int i = 0; i < iterations; i++) {
          UUID id = UUID.randomUUID();
          BatterySim.calculateVoltage(id, 1.0);
          BatterySim.calculateVoltage(id, 2.0);
          BatterySim.removeCurrent(id);
        }
      });
      thread.setUncaughtExceptionHandler((th, e) -> failures.add(e));
      threads.add(thread);
    }
    threads.forEach(Thread::start);
    for (Thread thread : threads) {
      thread.join();
    }

    assertTrue(failures.isEmpty(), "BatterySim threw from several threads: " + failures);
    // Every thread removed the currents it added, so nothing is left loading the battery.
    UUID probe = UUID.randomUUID();
    try {
      assertEquals(12.0, BatterySim.calculateVoltage(probe, 0.0), 1e-9,
          "Currents added and removed from several threads should not be lost or left behind.");
    } finally {
      BatterySim.removeCurrent(probe);
    }
  }

  @Test
  void testVoltageDoesNotRiseWithMoreSmcsUnderHeavyLoad() throws InterruptedException {
    // Compare a single motor alone against every motor at once, each starting from an equally
    // fresh battery. (Incrementally adding motors one at a time across staggered time windows was
    // tried first and is not a reliable comparison: motor stall current decays as it spins up, so
    // the worst instantaneous demand doesn't necessarily grow in lockstep with motor count over
    // time that's a real transient-dynamics property, not something worth asserting on.)
    BatterySim.enableDischarge(2.0, Volts.of(12.0), MilliOhms.of(20));
    List<SmartMotorController> soloSmcs = createHeavyLoadSmcs();
    double soloVoltage;
    try {
      TestWithScheduler.schedule(heavyLoadCommand(soloSmcs.get(0)));
      soloVoltage = minVoltageOverCycle(0.3);
    } finally {
      // Cancel the still-running heavy-load command before closing its device otherwise the
      // scheduler tries to execute it against an already-closed SMC on the next cycle.
      TestWithScheduler.schedulerClear();
      soloSmcs.forEach(BatterySimTest::closeSmc);
    }

    BatterySim.resetDischarge();
    List<SmartMotorController> manySmcs = createHeavyLoadSmcs();
    double manyVoltage;
    try {
      for (SmartMotorController smc : manySmcs) {
        TestWithScheduler.schedule(heavyLoadCommand(smc));
      }
      manyVoltage = minVoltageOverCycle(0.3);
    } finally {
      manySmcs.forEach(BatterySimTest::closeSmc);
      BatterySim.disableDischarge();
    }

    System.out.println("Single motor heavy load voltage: " + soloVoltage);
    System.out.println("Many motors heavy load voltage: " + manyVoltage);
    assertTrue(
        manyVoltage <= soloVoltage + VOLTAGE_RISE_TOLERANCE,
        "An SMC's available voltage should not be higher when many other SMCs are also drawing "
            + "heavy current than when it is drawing heavy current alone.");
  }

  @Test
  void testVoltageDoesNotRiseWhenBatteryIsDead() throws InterruptedException {
    List<SmartMotorController> smcs = drainBatteryToEmpty();
    try {
      assertTrue(BatterySim.getStateOfCharge() == 0.0, "Battery should be fully depleted.");

      // Let the depleted battery idle and record its baseline voltage. getSupplyCurrent() runs
      // its raw dutyCycle*statorCurrent product through a 100ms single-pole low-pass filter, so
      // switching straight from the heavy load above to idle leaves that filter's output sagging
      // for a moment even though the new commanded duty cycle is already 0 settle past that
      // filter lag (~3 time constants) before starting the window that measures the steady idle
      // voltage, so this doesn't measure the tail of the previous heavy-load transient instead.
      for (SmartMotorController smc : smcs) {
        TestWithScheduler.schedule(dutyCycleCommand(smc, 0.0));
      }
      TestWithScheduler.cycle(Seconds.of(0.3));
      double deadIdleVoltage = minVoltageOverCycle(0.5);

      // The battery is already empty; hammering every motor with a heavy duty cycle again must not
      // make the reported voltage climb back up. Same filter-settle reasoning as above, in reverse.
      for (SmartMotorController smc : smcs) {
        TestWithScheduler.schedule(heavyLoadCommand(smc));
      }
      TestWithScheduler.cycle(Seconds.of(0.3));
      double deadLoadedVoltage = minVoltageOverCycle(0.5);

      System.out.println("Dead battery idle voltage: " + deadIdleVoltage);
      System.out.println("Dead battery voltage under heavy load: " + deadLoadedVoltage);
      assertTrue(
          deadLoadedVoltage <= deadIdleVoltage + VOLTAGE_RISE_TOLERANCE,
          "Voltage should not rise above the depleted-battery baseline just because motors are "
              + "drawing heavy "
              + "current.");
    } finally {
      smcs.forEach(BatterySimTest::closeSmc);
      BatterySim.disableDischarge();
    }
  }

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
    TestWithScheduler.schedulerStart();
    TestWithScheduler.schedulerClear();
    BatterySim.disableDischarge();
    BatterySim.resetDischarge();
  }

  @AfterEach
  void endTest() {
    BatterySim.disableDischarge();
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
    TestWithScheduler.schedulerClear();
  }
}
