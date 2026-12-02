// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.MathUtil;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.preferences.Preferences;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.remote.TalonFXWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.PeriodicScheduler;
import yams.helpers.SmartMotorControllerTestSubsystem;

/**
 * A swerve azimuth set up as YAGSL sets it up, a TalonFX driving a Kraken X60 with a 20 A stator
 * limit and closing the loop on a CANcoder with continuous wrapping, live tuned to a stiff kP and a
 * setpoint: it settles on the setpoint.
 *
 * <p>The simulated Talon drives and limits the current with the Kraken's FOC constants under an FOC
 * request. Driven with FOC while simulated with the non-FOC constants, the azimuth braked much more
 * weakly than it accelerated, overshot by more than half a turn, and continuous wrapping then chased
 * the setpoint ahead of it without end. The {@link DCMotor} now decides FOC, and enableFOC() and
 * disableFOC() switch it, so the two always match.
 */
public class AzimuthLiveTuningTest {
  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  @ParameterizedTest(name = "FOC motor {0}, then {1}")
  @CsvSource({"false, keep", "true, keep", "false, enableFOC", "true, disableFOC"})
  void settlesOnTheTunedSetpoint(boolean focMotor, String toggle) {
    final String name = "AzimuthLiveTuningTest FOC motor " + focMotor + " " + toggle;
    final TalonFX talon = DeviceCreator.createTalonFX();
    final CANcoder cancoder = DeviceCreator.createCANcoderFor(talon);
    final SmartMotorControllerTestSubsystem subsys = new SmartMotorControllerTestSubsystem();
    final SmartMotorControllerConfig cfg = new SmartMotorControllerConfig()
        .withSubsystem(subsys)
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withGearing(18.75)
        .withClosedLoopController(3.8476, 0, 0)
        .withFeedforward(new SimpleMotorFeedforward(0, 0, 0))
        .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
        .withZeroPower(MotorMode.BRAKE)
        .withStatorCurrentLimit(Amps.of(20))
        .withSimulationPeriod(Milliseconds.of(10))
        .withTelemetry(name, TelemetryVerbosity.HIGH)
        .withExternalEncoder(cancoder)
        .withExternalEncoderZeroOffset(Degrees.of(90))
        .withUseExternalFeedbackEncoder(true);
    final TalonFXWrapper smc = new TalonFXWrapper(talon, focMotor ? DCMotor.getKrakenX60Foc(1) : DCMotor.getKrakenX60(1), cfg);
    try {
      boolean foc = focMotor;
      if (toggle.equals("enableFOC")) {
        smc.enableFOC();
        foc = true;
      } else if (toggle.equals("disableFOC")) {
        smc.disableFOC();
        foc = false;
      }
      // The motor matches the requests.
      assertEquals((foc ? DCMotor.getKrakenX60Foc(1) : DCMotor.getKrakenX60(1)).freeSpeed, smc.getDCMotor().freeSpeed,
                   name + ": the motor");
      subsys.setSMC(smc);
      final NetworkTable tuningTable = NetworkTableInstance.getDefault().getTable("AzimuthLiveTuningTestTuning");
      smc.setupTelemetry(NetworkTableInstance.getDefault().getTable("AzimuthLiveTuningTest"), tuningTable);
      final NetworkTable tuning = tuningTable.getSubTable(name);
      tuning.getEntry("closedloop/feedback/kP").setDouble(120);
      tuning.getEntry("closedloop/setpoint/position").setDouble(120);

      final double[] furthestDegrees = {0};
      try (PeriodicScheduler scheduler = new PeriodicScheduler()) {
        scheduler.addPeriodic(smc::simIterate, Milliseconds.of(10));
        // Phoenix simulates the Talon on its own thread in real time; keep the simulation in step.
        scheduler.addPeriodic(AzimuthLiveTuningTest::sleepOneStep, Milliseconds.of(10));
        scheduler.addPeriodic(() -> {
          smc.applyTuningValues();
          smc.updateTelemetry();
          furthestDegrees[0] = Math.max(furthestDegrees[0], Math.abs(smc.getMechanismPosition().in(Degrees)));
        }, Milliseconds.of(20));
        scheduler.runFor(Seconds.of(2));
      }
      // The requests use FOC as the motor does.
      final String mode = talon.getControlMode().getValue().toString();
      assertEquals(foc, mode.endsWith("FOC"), name + ": the control mode " + mode);
      final double position = smc.getMechanismPosition().in(Degrees);
      assertTrue(furthestDegrees[0] < 300,
                 name + ": expected to stay within the turn to 120°, but reached " + furthestDegrees[0] + "°");
      assertTrue(Math.abs(MathUtil.inputModulus(position - 120, -180, 180)) < 5,
                 name + ": expected to settle at 120° but was at " + position + "°");
    } finally {
      SmartMotorControllerCommandRegistry.removeCommands(subsys);
      CommandScheduler.getInstance().unregisterSubsystem(subsys);
      subsys.close();
      smc.close();
      DeviceCreator.silence(smc);
      cancoder.getConfigurator().apply(new CANcoderConfiguration());
      cancoder.close();
      talon.getConfigurator().apply(new TalonFXConfiguration());
      talon.close();
    }
  }

  private static void sleepOneStep() {
    try {
      Thread.sleep(10);
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }
}
