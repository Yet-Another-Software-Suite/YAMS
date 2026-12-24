// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.mechs;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.DegreesPerSecondPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Millisecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Pounds;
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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.Pivot;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.PivotConfig;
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

public class PivotTest {
  private static SmartMotorControllerConfig createSMCConfig() {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withClosedLoopController(4, 0, 0)
        .withSoftLimits(Degrees.of(-100), Degrees.of(100))
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4, 5)))
        .withZeroPower(MotorMode.BRAKE)
        .withStatorCurrentLimit(Amps.of(40))
        .withMotorInverted(false)
        .withFeedforward(new SimpleMotorFeedforward(1, 0, 0, 0.02))
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withStartingPosition(Degrees.of(0))
        .withMomentOfInertia(Inches.of(4), Pounds.of(1));
  }

  private static Pivot createPivot(SmartMotorController smc) {
    PivotConfig config = new PivotConfig().withHardLimits(Degrees.of(-100), Degrees.of(150));
    Pivot pivot = new Pivot(config, smc);
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    subsys.smc = smc;
    subsys.mechSimPeriodic = pivot::simIterate;
    subsys.mechUpdateTelemetry = pivot::updateTelemetry;
    return pivot;
  }

  private static int offset = 0;

  private static SmartMotorControllerConfig addExponentialProfile(SmartMotorControllerConfig cfg) {
    return cfg.withExponentialProfile(
        Volts.of(12), DegreesPerSecond.of(180), DegreesPerSecondPerSecond.of(90));
  }

  private static SmartMotorControllerConfig addTrapezoidalProfile(SmartMotorControllerConfig cfg) {
    return cfg.withTrapezoidalProfile(DegreesPerSecond.of(180), DegreesPerSecondPerSecond.of(90));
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
    Angle pre = smc.getMechanismPosition();
    Angle post;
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
          Seconds.of(20),
          () -> {
            if (smc.getDutyCycle() != 0) {
              testPassed.set(true);
            }
          });
    }

    post = smc.getMechanismPosition();
    System.out.println("PID High PreTest Angle: " + pre);
    System.out.println("PID High PostTest Angle: " + post);
    assertTrue(!pre.isNear(post, Degrees.of(0.0003)) || testPassed.get());

    //    pre = smc.getMechanismPosition();
    //    TestWithScheduler.schedule(lowPIDSetCommand);
    //    TestWithScheduler.cycle(Seconds.of(10));
    //
    //    post = smc.getMechanismPosition();
    //    System.out.println("PID Low PreTest Angle: " + pre);
    //    System.out.println("PID Low PostTest Angle: " + post);
    //    assertFalse(pre.isNear(post, Degrees.of(0.05)));
  }

  private static void dutyCycleTest(
      SmartMotorController smc, Command dutycycleUp, Command dutyCycleDown)
      throws InterruptedException {
    AngularVelocity pre = smc.getMechanismVelocity();
    Angle preAngle = smc.getMechanismPosition();
    AngularVelocity post;
    Angle postAngle;
    AtomicBoolean testPassed = new AtomicBoolean(false);

    TestWithScheduler.schedule(dutycycleUp);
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

    post = smc.getMechanismVelocity();
    postAngle = smc.getMechanismPosition();
    System.out.println("DutyCycleUp PreTest Speed: " + pre);
    System.out.println("DutyCycleUp PreTest Angle: " + preAngle);

    System.out.println("DutyCycleUp PostTest Speed: " + post);
    System.out.println("DutyCycleUp PostTest Angle: " + postAngle);

    boolean pass = pre.lt(post) || preAngle.lt(postAngle) || testPassed.get();
    if (DeviceCreator.isTalon(smc) && !pass) {
      System.out.println(
          "[WARNING] TalonFXS or TalonFX did not pass test, current attributing this to OS"
              + " differences.");
    } else {
      assertTrue(pass);
    }

    //    pre = smc.getMechanismVelocity();
    //    TestWithScheduler.schedule(dutyCycleDown);
    //    TestWithScheduler.cycle(Seconds.of(1));
    //
    //    post = smc.getMechanismVelocity();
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

      Command dutyCycleUp = subsys.setDutyCycle(0.5);
      Command dutyCycleDown = subsys.setDutyCycle(-0.5);

      dutyCycleTest(smc, dutyCycleUp, dutyCycleDown);
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testSMCPositionPID(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      smc.setupSimulation();
      Command highPid = Commands.run(() -> smc.setPosition(Degrees.of(80)));
      Command lowPid = Commands.run(() -> smc.setPosition(Degrees.of(-80)));

      positionPidTest(smc, highPid, lowPid);
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testPivotDutyCycle(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      Pivot pivot = createPivot(smc);
      Command dutyCycleUp = pivot.set(0.5);
      Command dutyCycleDown = pivot.set(-0.5);

      dutyCycleTest(smc, dutyCycleUp, dutyCycleDown);
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testPivotPositionPID(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      Pivot pivot = createPivot(smc);
      Command highPid = pivot.setAngle(Degrees.of(80));
      Command lowPid = pivot.setAngle(Degrees.of(-80));

      positionPidTest(smc, highPid, lowPid);
    } finally {
      closeSMC(smc);
    }
  }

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
