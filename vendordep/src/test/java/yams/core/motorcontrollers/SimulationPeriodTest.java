// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

// import com.ctre.phoenix6.hardware.TalonFX; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFXS; // Needs Phoenix 6
// import com.revrobotics.spark.A301; // Needs REVLib
// import com.revrobotics.spark.SparkFlex; // Needs REVLib
// import com.revrobotics.spark.SparkMax; // Needs REVLib
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.util.Arrays;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.units.measure.Angle;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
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
import yams.helpers.PeriodicScheduler;
import yams.helpers.SmartMotorControllerTestSubsystem;

/**
 * Tests that closed loop control has no negative effects when {@link
 * SmartMotorControllerConfig#getSimulationPeriod()} differs from the robot's own periodic cadence.
 *
 * <p>A {@link PeriodicScheduler} a small stand-in for how {@link
 * org.wpilib.framework.TimedRobot}'s own {@code addPeriodic()} runs multiple callbacks at
 * independent periods from a single loop calls {@link SmartMotorController#simIterate()} at the
 * configured 10ms simulation period and a separate callback (re-commanding the setpoint and
 * publishing telemetry) at 20ms, mirroring a robot whose periodic loop runs at 20ms while
 * simulation physics steps at 10ms. This runs entirely on the calling thread against a virtual
 * timeline no real-time Notifier, no WPILib simulation timing hooks so it is fully
 * deterministic. The test runs across every vendor wrapper (Spark, TalonFXS, TalonFX, Nova) so a
 * regression in any one wrapper's {@code simIterate()} would be caught.
 */
public class SimulationPeriodTest {
  private static Stream<Arguments> createConfigs() {
    SmartMotorControllerConfig baseConfig =
        new yams.commands2.config.SmartMotorControllerConfig()
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
            .withClosedLoopController(8, 0, 0)
            .withFeedforward(new SimpleMotorFeedforward(0, 1))
            .withStatorCurrentLimit(Amps.of(40))
            .withZeroPower(MotorMode.BRAKE)
            .withControlMode(ControlMode.CLOSED_LOOP)
            .withSimulationPeriod(Milliseconds.of(10))
            .withStartingPosition(Degrees.of(0));

    return Arrays.stream(new Arguments[] {
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // Arguments.of(
          // new SparkWrapper(
              // DeviceCreator.createSparkMax(),
              // DCMotor.getNeo(1),
              // ((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                  // .withSubsystem(new SmartMotorControllerTestSubsystem())
                  // .withTelemetry("SimulationPeriodTest SparkMax", TelemetryVerbosity.LOW))),
      // End of what needs REVLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // Arguments.of(
          // new SparkWrapper(
              // DeviceCreator.createSparkFlex(),
              // DCMotor.getNeoVortex(1),
              // ((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                  // .withSubsystem(new SmartMotorControllerTestSubsystem())
                  // .withTelemetry("SimulationPeriodTest SparkFlex", TelemetryVerbosity.LOW))),
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // Arguments.of(
          // new TalonFXSWrapper(
              // DeviceCreator.createTalonFXS(),
              // DCMotor.getNeo(1),
              // ((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                  // .withSubsystem(new SmartMotorControllerTestSubsystem())
                  // .withTelemetry("SimulationPeriodTest TalonFXS", TelemetryVerbosity.LOW))),
      // End of what needs Phoenix 6.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // Arguments.of(
          // new TalonFXWrapper(
              // DeviceCreator.createTalonFX(),
              // DCMotor.getKrakenX60(1),
              // ((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                  // .withSubsystem(new SmartMotorControllerTestSubsystem())
                  // .withTelemetry("SimulationPeriodTest TalonFX", TelemetryVerbosity.LOW))),
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // Arguments.of(
          // new NovaWrapper(
              // DeviceCreator.createNova(),
              // DCMotor.getNeo(1),
              // DeviceCreator.withNovaProfile(((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                  // .withSubsystem(new SmartMotorControllerTestSubsystem())
                  // .withTelemetry("SimulationPeriodTest Nova", TelemetryVerbosity.LOW), false))),
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // Arguments.of(
          // new A301Wrapper(
              // DeviceCreator.createA301(),
              // DeviceCreator.forA301(((yams.commands2.config.SmartMotorControllerConfig) baseConfig.clone())
                  // .withSubsystem(new SmartMotorControllerTestSubsystem())
                  // .withTelemetry("SimulationPeriodTest A301", TelemetryVerbosity.LOW)))),
      // End of what needs REVLib.
    });
  }

  private static void closeSmc(SmartMotorController smc) {
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    SmartMotorControllerCommandRegistry.removeCommands(subsys);
    CommandScheduler.getInstance().unregisterSubsystem(subsys);
    subsys.close();
    smc.close();
    DeviceCreator.silence(smc);

    Object motorController = smc.getMotorController();
    DeviceCreator.closeMotorController(motorController);
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testSimIterateAccurateWithSlowerTelemetryPeriod(SmartMotorController smc) {
    try {
      SmartMotorControllerTestSubsystem subsys =
          (SmartMotorControllerTestSubsystem)
              ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
      subsys.setSMC(smc);
      smc.setupSimulation();

      Angle setpoint = Degrees.of(80);

      int[] simIterations = {0};
      int[] telemetryIterations = {0};
      Angle finalPosition;
      try (PeriodicScheduler scheduler = new PeriodicScheduler()) {
        // Commanding the setpoint happens under the scheduler's own controlled clock state (started
        // above), rather than before it, so this first call isn't at the mercy of whatever clock
        // state an earlier test in the same JVM left behind.
        smc.setPosition(setpoint);

        // simIterate() at the configured 10ms simulation period.
        scheduler.addPeriodic(
            () -> {
              smc.simIterate();
              simIterations[0]++;
            },
            Milliseconds.of(10));
        // Re-commanding the setpoint and publishing telemetry at 20ms a robot's normal periodic
        // loop, decoupled from the (faster) simulation period above.
        scheduler.addPeriodic(
            () -> {
              smc.setPosition(setpoint);
              smc.updateTelemetry();
              telemetryIterations[0]++;
            },
            Milliseconds.of(20));

        scheduler.runFor(Seconds.of(3.0));

        finalPosition = smc.getMechanismPosition();
      }
      System.out.println(
          smc.getName()
              + ": sim iterations="
              + simIterations[0]
              + ", telemetry iterations="
              + telemetryIterations[0]
              + ", final position="
              + finalPosition.in(Degrees)
              + " deg (target "
              + setpoint.in(Degrees)
              + " deg)");

      // Over 1.5s, a 10ms period should fire ~150 times and a 20ms period ~75 times roughly twice
      // as often confirming simIterate() genuinely ran at the configured simulation period rather
      // than some other period.
      assertTrue(
          simIterations[0] > telemetryIterations[0],
          smc.getName()
              + (": expected simIterate() (10ms) to run more often than the periodic loop "
                  + "(20ms)."));

      // Closed loop position control should still converge to the setpoint even though simIterate()
      // runs at a different rate than the periodic loop. The regression this guards against is the
      // simulated motor moving too far (or too little) per physics step because the sim step size
      // was conflated with some other loop's period instead of the configured simulation period —
      // that shows up as an error of 100+ degrees (as observed while developing this test), not a
      // few degrees of jitter, so a generous tolerance here still catches a real regression while
      // absorbing CTRE's own background CAN-refresh-thread timing jitter under simulation.
      assertTrue(
          finalPosition.isNear(setpoint, Degrees.of(5)),
          smc.getName()
              + ": closed loop position control should converge to the setpoint with a "
              + "10ms simulation period and a 20ms periodic loop period.");
    } finally {
      closeSmc(smc);
    }
  }

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
    // Guard against a sagged simulated battery voltage left behind by other test classes sharing
    // this JVM's BatterySim/SystemcoreSim static state, so this test's convergence isn't at the mercy
    // of full-suite run order.
    SystemcoreSim.setVInVoltage(12.0);
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }
}
