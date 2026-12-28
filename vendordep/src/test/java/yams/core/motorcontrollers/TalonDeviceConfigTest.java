// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers;

import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;

import yams.core.math.LQRConfig;
import yams.core.math.LQRController;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
import com.ctre.phoenix6.configs.ParentConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import java.util.function.Function;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.motorcontrollers.enums.ControlMode;
import yams.core.motorcontrollers.enums.MotorMode;
import yams.core.motorcontrollers.remote.TalonFXSWrapper;
import yams.core.motorcontrollers.remote.TalonFXWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.SmartMotorControllerTestSubsystem;

/**
 * Tests that the live setters of the Talon wrappers write the same Talon configuration as
 * applyConfig: ramp rates on every ramp, and the motion profile's max acceleration on the jerk when
 * the trapezoidal profile is a velocity profile.
 */
public class TalonDeviceConfigTest {
  private static final double kTolerance = 1e-6;

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  private record Case(String name, Function<SmartMotorControllerConfig, SmartMotorController> create) {
    @Override
    public String toString() {
      return name;
    }
  }

  private static Stream<Case> createControllers() {
    return Stream.of(
        new Case(
            "TalonFX",
            cfg ->
                new TalonFXWrapper(DeviceCreator.createTalonFX(), DCMotor.getKrakenX60(1), cfg)),
        new Case(
            "TalonFXS",
            cfg -> new TalonFXSWrapper(DeviceCreator.createTalonFXS(), DCMotor.getNEO(1), cfg)));
  }

  private static SmartMotorControllerConfig config(String name) {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withSubsystem(new SmartMotorControllerTestSubsystem())
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
        .withStatorCurrentLimit(Amps.of(40))
        .withZeroPower(MotorMode.BRAKE)
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withClosedLoopController(1, 0, 0)
        .withTelemetry("TalonDeviceConfigTest " + name, TelemetryVerbosity.LOW);
  }

  /** Read a configuration group from the Talon. */
  private static void refresh(SmartMotorController smc, ParentConfiguration configs) {
    final Object motorController = smc.getMotorController();
    if (motorController instanceof TalonFXS talonFXS) {
      DeviceCreator.refreshConfig(() -> refresh(talonFXS, configs));
    } else {
      DeviceCreator.refreshConfig(() -> refresh((TalonFX) motorController, configs));
    }
  }

  private static StatusCode refresh(TalonFXS talon, ParentConfiguration configs) {
    if (configs instanceof OpenLoopRampsConfigs c) {
      return talon.getConfigurator().refresh(c, 1.0);
    } else if (configs instanceof ClosedLoopRampsConfigs c) {
      return talon.getConfigurator().refresh(c, 1.0);
    }
    return talon.getConfigurator().refresh((MotionMagicConfigs) configs, 1.0);
  }

  private static StatusCode refresh(TalonFX talon, ParentConfiguration configs) {
    if (configs instanceof OpenLoopRampsConfigs c) {
      return talon.getConfigurator().refresh(c, 1.0);
    } else if (configs instanceof ClosedLoopRampsConfigs c) {
      return talon.getConfigurator().refresh(c, 1.0);
    }
    return talon.getConfigurator().refresh((MotionMagicConfigs) configs, 1.0);
  }

  private static void close(SmartMotorController smc) {
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    SmartMotorControllerCommandRegistry.removeCommands(subsys);
    CommandScheduler.getInstance().unregisterSubsystem(subsys);
    subsys.close();
    smc.close();
    DeviceCreator.silence(smc);
    final Object motorController = smc.getMotorController();
    if (motorController instanceof TalonFXS talonFXS) {
      talonFXS.getConfigurator().apply(new TalonFXSConfiguration());
      talonFXS.close();
    } else if (motorController instanceof TalonFX talonFX) {
      talonFX.getConfigurator().apply(new TalonFXConfiguration());
      talonFX.close();
    }
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("createControllers")
  void rampRateSettersSetEveryRamp(Case testCase) {
    final String name = testCase.name();
    final SmartMotorController smc = testCase.create().apply(config(name));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    try {
      smc.setOpenLoopRampRate(Seconds.of(0.3));
      smc.setClosedLoopRampRate(Seconds.of(0.4));

      final OpenLoopRampsConfigs openLoop = new OpenLoopRampsConfigs();
      refresh(smc, openLoop);
      assertEquals(0.3, openLoop.DutyCycleOpenLoopRampPeriod, kTolerance, name + ": duty cycle");
      assertEquals(0.3, openLoop.VoltageOpenLoopRampPeriod, kTolerance, name + ": voltage");
      assertEquals(0.3, openLoop.TorqueOpenLoopRampPeriod, kTolerance, name + ": torque");

      final ClosedLoopRampsConfigs closedLoop = new ClosedLoopRampsConfigs();
      refresh(smc, closedLoop);
      assertEquals(0.4, closedLoop.DutyCycleClosedLoopRampPeriod, kTolerance, name + ": duty cycle");
      assertEquals(0.4, closedLoop.VoltageClosedLoopRampPeriod, kTolerance, name + ": voltage");
      assertEquals(0.4, closedLoop.TorqueClosedLoopRampPeriod, kTolerance, name + ": torque");
    } finally {
      close(smc);
    }
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("createControllers")
  void velocityProfileTunesItsAccelerationAndJerk(Case testCase) {
    final String name = testCase.name();
    // A velocity trapezoidal profile: its max velocity is the max acceleration, and its max
    // acceleration is the max jerk.
    final SmartMotorController smc =
        testCase
            .create()
            .apply(
                config(name)
                    .withTrapezoidalProfile(
                        RotationsPerSecondPerSecond.of(10),
                        RotationsPerSecondPerSecond.per(Second).of(100)));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    try {
      final MotionMagicConfigs motionMagic = new MotionMagicConfigs();
      refresh(smc, motionMagic);
      assertEquals(10, motionMagic.MotionMagicAcceleration, kTolerance, name + ": applied accel");
      assertEquals(100, motionMagic.MotionMagicJerk, kTolerance, name + ": applied jerk");

      smc.setMotionProfileMaxAcceleration(RotationsPerSecondPerSecond.of(7));
      refresh(smc, motionMagic);
      assertEquals(
          7, motionMagic.MotionMagicAcceleration, kTolerance, name + ": acceleration set");
      assertEquals(100, motionMagic.MotionMagicJerk, kTolerance, name + ": jerk unchanged");

      smc.setMotionProfileMaxJerk(RotationsPerSecondPerSecond.per(Second).of(50));
      refresh(smc, motionMagic);
      assertEquals(
          7, motionMagic.MotionMagicAcceleration, kTolerance, name + ": acceleration unchanged");
      assertEquals(50, motionMagic.MotionMagicJerk, kTolerance, name + ": jerk set");
    } finally {
      close(smc);
    }
  }
  /**
   * The temperature cutoff is checked by the closed loop on the SystemCore. A Talon only runs that
   * loop for an LQR controller, so the cutoff is rejected with PID, which runs on the Talon, and
   * accepted with an LQR controller.
   */
  @ParameterizedTest(name = "{0}")
  @MethodSource("createControllers")
  void temperatureCutoffNeedsAnLqrController(Case testCase) {
    final String name = testCase.name();
    assertThrows(
        IllegalArgumentException.class,
        () -> testCase.create().apply(config(name + " cutoff pid").withTemperatureCutoff(Celsius.of(80))),
        "PID runs on the Talon, where the cutoff is never checked");

    final SmartMotorController smc =
        testCase
            .create()
            .apply(
                config(name + " cutoff lqr")
                    .withClosedLoopController(
                        new LQRController(
                            new LQRConfig(
                                    DCMotor.getNEO(1),
                                    new MechanismGearing(GearBox.fromReductionStages(3, 4)),
                                    KilogramSquareMeters.of(0.02))
                                .withArm(
                                    Radians.of(0.01),
                                    RadiansPerSecond.of(0.5),
                                    Radians.of(0.05),
                                    RadiansPerSecond.of(0.5),
                                    Radians.of(0.01))
                                .withControlEffort(Volts.of(12))
                                .withMaxVoltage(Volts.of(12))))
                    .withTemperatureCutoff(Celsius.of(80)));
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    assertEquals(80, smc.getConfig().getTemperatureCutoff().orElseThrow().in(Celsius), 1e-9);
    close(smc);
  }

  /**
   * The velocity a closed loop on the Talon uses is only the Kalman filter's 1 ms late. One on the
   * SystemCore, as for an LQR controller, reads it from the velocity status signal, on average half
   * the signal's update period later. A 1 ms simulation period keeps the simulation from adding to
   * either.
   */
  @ParameterizedTest(name = "{0}")
  @MethodSource("createControllers")
  void velocityMeasurementDelayDependsOnWhereTheClosedLoopRuns(Case testCase) {
    final String name = testCase.name();
    SmartMotorController smc = testCase.create().apply(config(name + " delay pid").withSimulationPeriod(Milliseconds.of(1)));
    try {
      ((SmartMotorControllerTestSubsystem)
              ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
          .setSMC(smc);
      assertEquals(0.001, smc.getVelocityMeasurementDelay().orElseThrow().in(Seconds), 1e-9, name + ": closed loop on the Talon");
    } finally {
      close(smc);
    }

    smc =
        testCase
            .create()
            .apply(
                config(name + " delay lqr")
                    .withSimulationPeriod(Milliseconds.of(1))
                    .withClosedLoopController(
                        new LQRController(
                            new LQRConfig(
                                    DCMotor.getNEO(1),
                                    new MechanismGearing(GearBox.fromReductionStages(3, 4)),
                                    KilogramSquareMeters.of(0.02))
                                .withArm(
                                    Radians.of(0.01),
                                    RadiansPerSecond.of(0.5),
                                    Radians.of(0.05),
                                    RadiansPerSecond.of(0.5),
                                    Radians.of(0.01))
                                .withControlEffort(Volts.of(12))
                                .withMaxVoltage(Volts.of(12)))));
    try {
      ((SmartMotorControllerTestSubsystem)
              ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
          .setSMC(smc);
      final double updateFrequency =
          smc.getMotorController() instanceof TalonFX talonFX
              ? talonFX.getVelocity(false).getAppliedUpdateFrequency()
              : ((TalonFXS) smc.getMotorController()).getVelocity(false).getAppliedUpdateFrequency();
      assertTrue(updateFrequency > 0, name + ": velocity signal is published");
      assertEquals(0.001 + 0.5 / updateFrequency, smc.getVelocityMeasurementDelay().orElseThrow().in(Seconds), 1e-9, name + ": closed loop on the SystemCore");
    } finally {
      close(smc);
    }
  }

  /**
   * In simulation, YAMS moves the Talon's simulated motor and sensors once a simulation period, so a
   * measurement can be a whole period old: with the default 20 ms simulation period, the delay is
   * 20 ms, wherever the closed loop runs.
   */
  @ParameterizedTest(name = "{0}")
  @MethodSource("createControllers")
  void simulatedVelocityMeasurementDelayIsAtLeastTheSimulationPeriod(Case testCase) {
    final String name = testCase.name();
    SmartMotorController smc = testCase.create().apply(config(name + " delay sim"));
    try {
      ((SmartMotorControllerTestSubsystem)
              ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
          .setSMC(smc);
      assertEquals(0.02, smc.getVelocityMeasurementDelay().orElseThrow().in(Seconds), 1e-9, name + ": a 20 ms simulation period");
    } finally {
      close(smc);
    }
  }
}
