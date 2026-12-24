// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.mechs;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Millisecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Pounds;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

// import com.ctre.phoenix6.hardware.TalonFX; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFXS; // Needs Phoenix 6
// import com.revrobotics.spark.A301; // Needs REVLib
// import com.revrobotics.spark.SparkFlex; // Needs REVLib
// import com.revrobotics.spark.SparkMax; // Needs REVLib
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.util.ArrayList;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.Elevator;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.ElevatorConfig;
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

public class ElevatorTest {
  private static SmartMotorControllerConfig createSMCConfig() {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withMechanismCircumference(Meters.of(Inches.of(0.25).in(Meters) * 22))
        // Volts per meter of error; 30 V/m is about 4 V per drum rotation.
        .withClosedLoopController(30, 0, 0)
        .withSoftLimits(Meters.of(0), Meters.of(5))
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
        .withZeroPower(MotorMode.BRAKE)
        .withStartingPosition(Meters.of(0))
        //        .withTelemetry("ElevatorMotor", TelemetryVerbosity.HIGH)
        .withStatorCurrentLimit(Amps.of(40))
        //      .withVoltageCompensation(Volts.of(12))
        .withMotorInverted(false)
        //      .withClosedLoopRampRate(Seconds.of(0.25))
        //      .withOpenLoopRampRate(Seconds.of(0.25))
        .withFeedforward(new ElevatorFeedforward(0, 0, 0, 0))
        .withControlMode(ControlMode.CLOSED_LOOP);
  }

  private static Elevator createElevator(SmartMotorController smc) {
    ElevatorConfig config =
        new ElevatorConfig()
            .withHardLimits(Meters.of(0), Meters.of(3))
            //      .withTelemetry("Elevator", TelemetryVerbosity.HIGH)
            .withCarriageWeight(Pounds.of(16));
    Elevator elevator = new Elevator(config, smc);
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    subsys.smc = smc;
    subsys.mechSimPeriodic = elevator::simIterate;
    subsys.mechUpdateTelemetry = elevator::updateTelemetry;
    return elevator;
  }

  private static int offset = 0;

  private static SmartMotorControllerConfig addExponentialProfile(SmartMotorControllerConfig cfg) {
    var dcMotor = DCMotor.getNeo(1);
    return cfg.withExponentialProfile(
        Volts.of(12),
        dcMotor,
        Pounds.of(16),
        cfg.getMechanismCircumference().get().div(2 * Math.PI));
  }

  private static SmartMotorControllerConfig addTrapezoidalProfile(SmartMotorControllerConfig cfg) {
    return cfg.withTrapezoidalProfile(MetersPerSecond.of(0.1), MetersPerSecondPerSecond.of(0.5));
  }

  private static Stream<Arguments> createConfigs() {
    ArrayList<Arguments> smcList = new ArrayList<>();
    offset += 1;

    for (int i = 0; i < 3; i++) {
      var smcConfig = createSMCConfig();
      switch (i) {
        case 0:
          break;
        case 1:
          smcConfig = addTrapezoidalProfile(smcConfig);
          break;
        case 2:
          smcConfig = addExponentialProfile(smcConfig);
          break;
      }
      // SparkMax smax = DeviceCreator.createSparkMax(); // Needs REVLib
      // SparkFlex sflex = DeviceCreator.createSparkFlex(); // Needs REVLib
      // Nova nova = DeviceCreator.createNova(); // Needs ThriftyLib
      // TalonFXS tfxs = DeviceCreator.createTalonFXS(); // Needs Phoenix 6
      // TalonFX tfx = DeviceCreator.createTalonFX(); // Needs Phoenix 6
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // smcList.add(
          // Arguments.of(
              // setupTestSubsystem(
                  // new SparkWrapper(
                      // smax,
                      // DCMotor.getNeo(1),
                      // ((yams.commands2.config.SmartMotorControllerConfig) smcConfig.clone())
                          // .withSubsystem(new SmartMotorControllerTestSubsystem())
                          // .withTelemetry(
                              // "SparkMax(" + (10 + offset) + "[" + i + "]) NEO",
                              // TelemetryVerbosity.HIGH)))));
      // End of what needs REVLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // smcList.add(
          // Arguments.of(
              // setupTestSubsystem(
                  // new SparkWrapper(
                      // sflex,
                      // DCMotor.getNeoVortex(1),
                      // ((yams.commands2.config.SmartMotorControllerConfig) smcConfig.clone())
                          // .withSubsystem(new SmartMotorControllerTestSubsystem())
                          // .withTelemetry(
                              // "SparkFlex(" + (20 + offset) + "[" + i + "]) Vortex",
                              // TelemetryVerbosity.HIGH)))));
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // smcList.add(
          // Arguments.of(
              // setupTestSubsystem(
                  // new TalonFXSWrapper(
                      // tfxs,
                      // DCMotor.getNeo(1),
                      // ((yams.commands2.config.SmartMotorControllerConfig) smcConfig.clone())
                          // .withSubsystem(new SmartMotorControllerTestSubsystem())
                          // .withTelemetry(
                              // "TalonFXS(" + (30 + offset) + "[" + i + "]) NEO",
                              // TelemetryVerbosity.HIGH)))));
      // End of what needs Phoenix 6.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // smcList.add(
          // Arguments.of(
              // setupTestSubsystem(
                  // new TalonFXWrapper(
                      // tfx,
                      // DCMotor.getKrakenX60(1),
                      // ((yams.commands2.config.SmartMotorControllerConfig) smcConfig.clone())
                          // .withSubsystem(new SmartMotorControllerTestSubsystem())
                          // .withTelemetry(
                              // "TalonFX(" + (40 + offset) + "[" + i + "]) Kraken",
                              // TelemetryVerbosity.HIGH)))));
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // smcList.add(
          // Arguments.of(
              // setupTestSubsystem(
                  // new NovaWrapper(
                      // nova,
                      // DCMotor.getNeo(1),
                      // // A Nova applies its feedforward only with a motion profile.
                      // ((yams.commands2.config.SmartMotorControllerConfig)
                              // (i == 0 ? addTrapezoidalProfile(smcConfig.clone()) : smcConfig.clone()))
                          // .withSubsystem(new SmartMotorControllerTestSubsystem())
                          // .withTelemetry(
                              // "Nova(" + (50 + offset) + "[" + i + "]) NEO",
                              // TelemetryVerbosity.HIGH)))));
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // smcList.add(
          // Arguments.of(
              // setupTestSubsystem(
                  // new A301Wrapper(
                      // DeviceCreator.createA301(),
                      // DeviceCreator.forA301(((yams.commands2.config.SmartMotorControllerConfig) smcConfig.clone())
                              // .withSubsystem(new SmartMotorControllerTestSubsystem())
                              // .withTelemetry(
                                  // "A301(" + (60 + offset) + "[" + i + "])",
                                  // TelemetryVerbosity.HIGH))))));
      // End of what needs REVLib.
    }

    return smcList.stream();
  }

  private static void closeSMC(SmartMotorController smc) {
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

    //    switch (smc.getMotorController())
    //    {
    //
    //    }
    Object motorController = smc.getMotorController();
    DeviceCreator.closeMotorController(motorController);
  }

  private static void positionPidTest(
      SmartMotorController smc, Command highPIDSetCommand, Command lowPIDSetCommand)
      throws InterruptedException {
    Distance pre = smc.getMeasurementPosition();
    Distance post;
    AtomicBoolean testPassed = new AtomicBoolean(false);
    TestWithScheduler.schedule(highPIDSetCommand);

    if (DeviceCreator.isTalon(smc)) {
      TestWithScheduler.cycle(
          Seconds.of(1),
          () -> {
            try {
              Thread.sleep(
                  (long)
                      smc.getConfig()
                          .getClosedLoopControlPeriod()
                          .orElse(Milliseconds.of(20))
                          .in(Millisecond));
            } catch (Exception e) {
            }
          });
    } else {
      TestWithScheduler.cycle(
          Seconds.of(1),
          () -> {
            try {
              Thread.sleep(
                  (long)
                      smc.getConfig()
                          .getClosedLoopControlPeriod()
                          .orElse(Milliseconds.of(20))
                          .in(Millisecond));
            } catch (Exception e) {
            }

            if (smc.getDutyCycle() != 0) {
              testPassed.set(true);
            }
          });
    }

    post = smc.getMeasurementPosition();
    System.out.println("PID High PreTest Height: " + pre);
    System.out.println("PID High PostTest Height: " + post + " == " + post.in(Meters));

    assertTrue(!pre.isNear(post, Meters.of(0.005)) || testPassed.get());

    //    pre = smc.getMeasurementPosition();
    //    TestWithScheduler.schedule(lowPIDSetCommand);
    //    TestWithScheduler.cycle(Seconds.of(30));

    //    post = smc.getMeasurementPosition();
    //    System.out.println("PID Low PreTest Height: " + pre);
    //    System.out.println("PID Low PostTest Height: " + post);
    //    assertFalse(pre.isNear(post, Meters.of(0.05)));
  }

  private static void dutyCycleTest(
      SmartMotorController smc, Command dutycycleUp, Command dutyCycleDown)
      throws InterruptedException {
    Distance preDist = smc.getMeasurementPosition();
    LinearVelocity pre = smc.getMeasurementVelocity();
    LinearVelocity post;
    Distance postDist;
    AtomicBoolean testPassed = new AtomicBoolean(false);

    TestWithScheduler.schedule(dutycycleUp);
    TestWithScheduler.cycle(
        Seconds.of(1),
        () -> {
          if (smc.getDutyCycle() != 0) {
            testPassed.set(true);
          }
        });
    if (DeviceCreator.isTalon(smc)) {
      Thread.sleep(200);
      TestWithScheduler.cycle(Seconds.of(1));
    }

    post = smc.getMeasurementVelocity();
    postDist = smc.getMeasurementPosition();
    System.out.println("DutyCycleUp PreTest Speed: " + pre);
    System.out.println("DutyCycleUp PreTest Dist: " + preDist);

    System.out.println("DutyCycleUp PostTest Speed: " + post);
    System.out.println("DutyCycleUp PostTest Dist: " + postDist);
    boolean pass = pre.lt(post) || preDist.lt(postDist) || testPassed.get();
    assertTrue(pass);
    //    assertTrue(pre.lt(post));

    //    pre = smc.getMeasurementVelocity();
    //    TestWithScheduler.schedule(dutyCycleDown);
    //    TestWithScheduler.cycle(Seconds.of(2));
    //
    //    post = smc.getMeasurementVelocity();
    //    System.out.println("DutyCycleDown PreTest Speed: " + pre);
    //    System.out.println("DutyCycleDown PostTest Speed: " + post);
    //    assertTrue(pre.gt(post));
  }

  private static SmartMotorController setupTestSubsystem(SmartMotorController smc) {
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    subsys.setSMC(smc);
    return smc;
  }

  private static void startTest(SmartMotorController smc) {
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    subsys.testRunning = true;
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testSMCDutyCycle(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      smc.setupSimulation();
      SmartMotorControllerTestSubsystem subsys =
          (SmartMotorControllerTestSubsystem)
              ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();

      Command dutyCycleUp = subsys.setDutyCycle(1);
      Command dutyCycleDown = subsys.setDutyCycle(-1);

      dutyCycleTest(smc, dutyCycleUp, dutyCycleDown);
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testSMCPositionPID(SmartMotorController smc) throws InterruptedException {
    try {
      if (DeviceCreator.isTalonFXS(smc)) {
        //      smc.applyConfig(smc.getConfig()
        //                         .withClosedLoopController(0.2,
        //                                                   0,
        //                                                   0,
        //                                                   MetersPerSecond.of(0.1),
        //                                                   MetersPerSecondPerSecond.of(0.5)));
      }
      if (DeviceCreator.isTalonFX(smc)) {
        //      smc.applyConfig(smc.getConfig()
        //                         .withClosedLoopController(0.02,
        //                                                   0,
        //                                                   0,
        //                                                   MetersPerSecond.of(0.1),
        //                                                   MetersPerSecondPerSecond.of(0.5)));
      }
      startTest(smc);
      smc.setupSimulation();
      Command highPid = Commands.run(() -> smc.setPosition(Meters.of(2)));
      Command lowPid = Commands.run(() -> smc.setPosition(Meters.of(0)));

      positionPidTest(smc, highPid, lowPid);
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testElevatorDutyCycle(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      Elevator elevator = createElevator(smc);
      Command dutyCycleUp = elevator.set(1);
      Command dutyCycleDown = elevator.set(-0.5);

      dutyCycleTest(smc, dutyCycleUp, dutyCycleDown);
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testElevatorPositionPID(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      Elevator elevator = createElevator(smc);
      Command highPid = elevator.setHeight(Meters.of(2));
      Command lowPid = elevator.setHeight(Meters.of(0.5));

      positionPidTest(smc, highPid, lowPid);
    } finally {
      closeSMC(smc);
    }
  }

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // /**
   // * The measurement setpoint is the mechanism setpoint as a distance: empty until a position is
   // * set, and then the height that was asked for.
   // */
  // @Test
  // void measurementSetpointIsTheMechanismSetpointAsADistance() {
    // final SmartMotorController smc =
        // setupTestSubsystem(
            // new SparkWrapper(
                // DeviceCreator.createSparkMax(),
                // DCMotor.getNeo(1),
                // ((yams.commands2.config.SmartMotorControllerConfig) createSMCConfig())
                    // .withSubsystem(new SmartMotorControllerTestSubsystem())
                    // .withTelemetry("MeasurementSetpoint SparkMax", TelemetryVerbosity.LOW)));
    // try {
      // final Elevator elevator = createElevator(smc);
      // assertTrue(elevator.getMeasurementSetpoint().isEmpty(), "no setpoint has been set yet");

      // elevator.setMeasurementPositionSetpoint(Meters.of(0.5));
      // assertEquals(0.5, elevator.getMeasurementSetpoint().orElseThrow().in(Meters), 1e-9);
      // // The same setpoint, in rotations of the drum.
      // final double circumference = Inches.of(0.25).in(Meters) * 22;
      // assertEquals(
          // 0.5 / circumference, elevator.getMechanismSetpoint().orElseThrow().in(Rotations), 1e-9);
    // } finally {
      // closeSMC(smc);
    // }
  // }
  // End of what needs REVLib.

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
    TestWithScheduler.schedulerStart();
    TestWithScheduler.schedulerClear();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
    TestWithScheduler.schedulerClear();
  }
}
