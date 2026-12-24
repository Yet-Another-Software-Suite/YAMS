// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.mechs;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Millisecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Second;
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
import yams.commands2.mechanisms.FlyWheel;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.FlyWheelConfig;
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

public class ShooterTest {
  private static SmartMotorControllerConfig createSMCConfig() {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withClosedLoopController(100, 0, 0)
        //        .withSoftLimits(Degrees.of(-100), Degrees.of(100))
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
        .withZeroPower(MotorMode.COAST)
        //      .withSpecificTelemetry("ArmMotor", motorTelemetryConfig)
        .withStatorCurrentLimit(Amps.of(40))
        .withMotorInverted(false)
        .withFeedforward(new SimpleMotorFeedforward(0, 1, 0))
        .withControlMode(ControlMode.CLOSED_LOOP);
  }

  private static FlyWheel createShooter(SmartMotorController smc) {
    FlyWheelConfig cfg = new FlyWheelConfig().withDiameter(Inches.of(4));
    FlyWheel shooter = new FlyWheel(cfg, smc);
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    subsys.smc = smc;
    subsys.mechSimPeriodic = shooter::simIterate;
    subsys.mechUpdateTelemetry = shooter::updateTelemetry;
    return shooter;
  }

  private static int offset = 0;

  private static SmartMotorControllerConfig addExponentialProfile(SmartMotorControllerConfig cfg) {
    return cfg.withExponentialProfile(Volts.of(12), RPM.of(6000), RPM.per(Second).of(9000));
  }

  private static SmartMotorControllerConfig addVelocityProfile(SmartMotorControllerConfig cfg) {
    return cfg.withTrapezoidalProfile(RPM.per(Second).of(9000), RPM.per(Second).per(Second).of(90000));
  }

  private static SmartMotorControllerConfig addTrapezoidalProfile(SmartMotorControllerConfig cfg) {
    return cfg.withTrapezoidalProfile(RPM.of(6000), RPM.per(Second).of(9000));
  }

  private static Stream<Arguments> createConfigs() {
    ArrayList<Arguments> smcList = new ArrayList<>();
    offset += 1;

    for (int i = 0; i < 4; i++) {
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
        case 3:
          smcConfig.withClosedLoopController(0, 0, 0);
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
                      // DCMotor.getNeo(2),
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
                      // // A Nova applies its feedforward only with a motion profile, and a velocity
                      // // profile runs on the SystemCore.
                      // ((yams.commands2.config.SmartMotorControllerConfig)
                              // (i == 0 || i == 3 ? addVelocityProfile(smcConfig.clone()) : smcConfig.clone()))
                          // .withSubsystem(new SmartMotorControllerTestSubsystem())
                          // .withTelemetry(
                              // "Nova(" + (50 + offset) + "[" + i + "]) NEO",
                              // TelemetryVerbosity.HIGH)))));
      // End of what needs ThriftyLib.
      // A shooter's A301 has the 3:1 launcher gearbox.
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
                                  // TelemetryVerbosity.HIGH), 3)))));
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

  private static void shooterVelocityPidTest(SmartMotorController smc, Command velocityUp)
      throws InterruptedException {
    Angle pre = smc.getMechanismPosition();
    AngularVelocity preVel = smc.getMechanismVelocity();
    Angle post;
    AngularVelocity postVel;
    AtomicBoolean testPassed = new AtomicBoolean(false);

    TestWithScheduler.schedule(velocityUp);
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
            if (smc.getDutyCycle() != 0) {
              testPassed.set(true);
            }
          });

    } else {
      TestWithScheduler.cycle(
          Seconds.of(2),
          () -> {
            //        try
            //        {
            //          Thread.sleep((long)
            // smc.getConfig().getClosedLoopControlPeriod().orElse(Milliseconds.of(20)).in(Millisecond));
            //        } catch (InterruptedException e)
            //        {
            //          throw new RuntimeException(e);
            //        }
            if (smc.getDutyCycle() != 0) {
              testPassed.set(true);
            }
          });
    }

    post = smc.getMechanismPosition();
    postVel = smc.getMechanismVelocity();
    System.out.println("PID High PreTest Angle: " + pre);
    System.out.println("PID High PostTest Angle: " + post);
    System.out.println("PID High PreTest Speed: " + preVel);
    System.out.println("PID High PostTest Speed: " + postVel);
    assertTrue(!preVel.isNear(postVel, DegreesPerSecond.of(0.05)) || testPassed.get());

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
    assertTrue(pass);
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
  void testSMCVelocityPID(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      smc.setupSimulation();
      Command highPid = Commands.run(() -> smc.setVelocity(RPM.of(2000)));
      //    Command lowPid  = Commands.run(() -> smc.setPosition(Degrees.of(-80)));

      shooterVelocityPidTest(smc, highPid);
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testShooterDutyCycle(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      FlyWheel shooter = createShooter(smc);
      Command dutyCycleUp = shooter.set(0.5);
      Command dutyCycleDown = shooter.set(-0.5);

      //    if (DeviceCreator.isTalon(smc))
      //    {
      //      System.out.println("[WARNING] TalonFX and TalonFXS Does not work with CI on linux,
      // skipping for now.");
      //    } else
      //    {
      dutyCycleTest(smc, dutyCycleUp, dutyCycleDown);
      //    }
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("createConfigs")
  void testShooterVelocityPID(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      FlyWheel shooter = createShooter(smc);
      Command highPid = shooter.run(RPM.of(80));
      Command lowPid = shooter.run(RPM.of(-80));

      shooterVelocityPidTest(smc, highPid);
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
