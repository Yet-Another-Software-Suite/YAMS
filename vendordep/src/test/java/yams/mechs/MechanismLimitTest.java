// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.mechs;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Pounds;

// import com.ctre.phoenix6.hardware.TalonFX; // Needs Phoenix 6
// import com.ctre.phoenix6.hardware.TalonFXS; // Needs Phoenix 6
// import com.revrobotics.spark.A301; // Needs REVLib
// import com.revrobotics.spark.SparkFlex; // Needs REVLib
// import com.revrobotics.spark.SparkMax; // Needs REVLib
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.util.ArrayList;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mechanisms.Arm;
import yams.commands2.mechanisms.Elevator;
import yams.commands2.mechanisms.Pivot;
import yams.commands2.telemetry.SmartMotorControllerCommandRegistry;
import yams.core.exceptions.ArmConfigurationException;
import yams.core.exceptions.PivotConfigurationException;
import yams.core.exceptions.SmartMotorControllerConfigurationException;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.ArmConfig;
import yams.core.mechanisms.config.ElevatorConfig;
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

/**
 * Verifies that:
 *
 * <ol>
 *   <li>min()/max() Triggers fire in the correct direction for Pivot, Arm, and Elevator. Starting
 *       positions are configured in SmartMotorControllerConfig so the mechanism sim is seeded via
 *       the normal construction path not via setEncoderPosition.
 *   <li>A configured starting position is reflected in getMechanismPosition() after setupSimulation
 *       + one scheduler cycle.
 *   <li>Constructors throw when the starting position exceeds the mechanism's hard limits.
 * </ol>
 */
public class MechanismLimitTest {
  // Counter incremented per factory call, used only for telemetry label uniqueness.
  private static int offset = 0;

  // ──────────────────────────────────────────────
  // SMC config base factories
  // ──────────────────────────────────────────────

  private static SmartMotorControllerConfig pivotBase() {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withClosedLoopController(4, 0, 0)
        .withSoftLimits(Degrees.of(-100), Degrees.of(100))
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4, 5)))
        .withZeroPower(MotorMode.BRAKE)
        .withStatorCurrentLimit(Amps.of(40))
        .withMotorInverted(false)
        .withFeedforward(new SimpleMotorFeedforward(1, 0, 0, 0.02))
        .withControlMode(ControlMode.CLOSED_LOOP)
        .withMomentOfInertia(Inches.of(4), Pounds.of(1));
  }

  private static SmartMotorControllerConfig armBase() {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withClosedLoopController(5, 0, 0)
        .withSoftLimits(Degrees.of(-100), Degrees.of(100))
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
        .withZeroPower(MotorMode.BRAKE)
        .withStatorCurrentLimit(Amps.of(40))
        .withMotorInverted(false)
        .withFeedforward(new ArmFeedforward(0, 1, 0, 0))
        .withControlMode(ControlMode.CLOSED_LOOP);
  }

  private static SmartMotorControllerConfig elevatorBase() {
    return new yams.commands2.config.SmartMotorControllerConfig()
        .withMechanismCircumference(Meters.of(Inches.of(0.25).in(Meters) * 22))
        .withClosedLoopController(4, 0, 0)
        .withSoftLimits(Meters.of(0), Meters.of(5))
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
        .withZeroPower(MotorMode.BRAKE)
        .withStatorCurrentLimit(Amps.of(40))
        .withMotorInverted(false)
        .withFeedforward(new ElevatorFeedforward(0, 0, 0, 0))
        .withControlMode(ControlMode.CLOSED_LOOP);
  }

  // ──────────────────────────────────────────────
  // Mechanism factories
  //
  // createPivot explicitly calls setupSimulation because Pivot's constructor
  // does not call it (unlike Arm and Elevator which do).
  // ──────────────────────────────────────────────

  private static Pivot createPivot(SmartMotorController smc) {
    // Hard limit is 5° wider at the bottom than the soft limit so that a "true at min"
    // starting position (-101°) can clear the constructor's bounds check while still
    // being below the -100° soft limit.
    PivotConfig config = new PivotConfig().withHardLimits(Degrees.of(-105), Degrees.of(150));
    Pivot pivot = new Pivot(config, smc);
    smc.setupSimulation();
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    subsys.mechSimPeriodic = pivot::simIterate;
    subsys.mechUpdateTelemetry = pivot::updateTelemetry;
    return pivot;
  }

  private static Arm createArm(SmartMotorController smc) {
    // Hard limits are 5° wider at the bottom than the soft limits so that a
    // "true at min" starting position (-105°) can clear the constructor's
    // bounds check while still being below the -100° soft limit.
    ArmConfig config =
        new ArmConfig().withLength(Inches.of(4)).withHardLimits(Degrees.of(-110), Degrees.of(200));
    Arm arm = new Arm(config, smc);
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    subsys.mechSimPeriodic = arm::simIterate;
    subsys.mechUpdateTelemetry = arm::updateTelemetry;
    return arm;
  }

  /**
   * Creates an Elevator from {@code smc}. Starting height comes from the starting position
   * already configured in the SMC config by the factory method do NOT call
   * {@code withStartingHeight} here, or it would overwrite the factory-supplied seed.
   * Hard limits extend 0.1 m below 0 so that a "true at min" starting position
   * (-0.01 m) clears the bounds check while remaining below the 0 m soft limit.
   */
  private static Elevator createElevator(SmartMotorController smc) {
    ElevatorConfig config =
        new ElevatorConfig()
            .withHardLimits(Meters.of(-0.1), Meters.of(6))
            .withCarriageWeight(Pounds.of(16));
    Elevator elevator = new Elevator(config, smc);
    SmartMotorControllerTestSubsystem subsys =
        (SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem();
    subsys.mechSimPeriodic = elevator::simIterate;
    subsys.mechUpdateTelemetry = elevator::updateTelemetry;
    return elevator;
  }

  // ──────────────────────────────────────────────
  // SMC builder helpers
  // ──────────────────────────────────────────────

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makePivotSparkMax(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new SparkWrapper(
            // DeviceCreator.createSparkMax(),
            // DCMotor.getNeo(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // pivotBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makePivotSparkFlex(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new SparkWrapper(
            // DeviceCreator.createSparkFlex(),
            // DCMotor.getNeoVortex(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // pivotBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs REVLib.

  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makePivotTalonFXS(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new TalonFXSWrapper(
            // DeviceCreator.createTalonFXS(),
            // DCMotor.getNeo(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // pivotBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs Phoenix 6.

  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makePivotTalonFX(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new TalonFXWrapper(
            // DeviceCreator.createTalonFX(),
            // DCMotor.getKrakenX60(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // pivotBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs Phoenix 6.

  // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makePivotNova(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new NovaWrapper(
            // DeviceCreator.createNova(),
            // DCMotor.getNeo(1),
            // DeviceCreator.withNovaProfile(((yams.commands2.config.SmartMotorControllerConfig)
                    // pivotBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH), false)));
  // }
  // End of what needs ThriftyLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makePivotA301(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new A301Wrapper(
            // DeviceCreator.createA301(),
            // DeviceCreator.forA301(((yams.commands2.config.SmartMotorControllerConfig)
                    // pivotBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH))));
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeArmSparkMax(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new SparkWrapper(
            // DeviceCreator.createSparkMax(),
            // DCMotor.getNeo(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // armBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeArmSparkFlex(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new SparkWrapper(
            // DeviceCreator.createSparkFlex(),
            // DCMotor.getNeoVortex(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // armBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs REVLib.

  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeArmTalonFXS(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new TalonFXSWrapper(
            // DeviceCreator.createTalonFXS(),
            // DCMotor.getNeo(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // armBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs Phoenix 6.

  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeArmTalonFX(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new TalonFXWrapper(
            // DeviceCreator.createTalonFX(),
            // DCMotor.getKrakenX60(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // armBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs Phoenix 6.

  // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeArmNova(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new NovaWrapper(
            // DeviceCreator.createNova(),
            // DCMotor.getNeo(1),
            // DeviceCreator.withNovaProfile(((yams.commands2.config.SmartMotorControllerConfig)
                    // armBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH), false)));
  // }
  // End of what needs ThriftyLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeArmA301(Angle startPos, String label) {
    // return setupTestSubsystem(
        // new A301Wrapper(
            // DeviceCreator.createA301(),
            // DeviceCreator.forA301(((yams.commands2.config.SmartMotorControllerConfig)
                    // armBase().withStartingPosition(startPos))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH))));
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeElevSparkMax(Distance startHeight, String label) {
    // return setupTestSubsystem(
        // new SparkWrapper(
            // DeviceCreator.createSparkMax(),
            // DCMotor.getNeo(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // elevatorBase().withStartingPosition(startHeight))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeElevSparkFlex(Distance startHeight, String label) {
    // return setupTestSubsystem(
        // new SparkWrapper(
            // DeviceCreator.createSparkFlex(),
            // DCMotor.getNeoVortex(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // elevatorBase().withStartingPosition(startHeight))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs REVLib.

  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeElevTalonFXS(Distance startHeight, String label) {
    // return setupTestSubsystem(
        // new TalonFXSWrapper(
            // DeviceCreator.createTalonFXS(),
            // DCMotor.getNeo(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // elevatorBase().withStartingPosition(startHeight))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs Phoenix 6.

  // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeElevTalonFX(Distance startHeight, String label) {
    // return setupTestSubsystem(
        // new TalonFXWrapper(
            // DeviceCreator.createTalonFX(),
            // DCMotor.getKrakenX60(1),
            // ((yams.commands2.config.SmartMotorControllerConfig)
                    // elevatorBase().withStartingPosition(startHeight))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH)));
  // }
  // End of what needs Phoenix 6.

  // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeElevNova(Distance startHeight, String label) {
    // return setupTestSubsystem(
        // new NovaWrapper(
            // DeviceCreator.createNova(),
            // DCMotor.getNeo(1),
            // DeviceCreator.withNovaProfile(((yams.commands2.config.SmartMotorControllerConfig)
                    // elevatorBase().withStartingPosition(startHeight))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH), false)));
  // }
  // End of what needs ThriftyLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // private static SmartMotorController makeElevA301(Distance startHeight, String label) {
    // return setupTestSubsystem(
        // new A301Wrapper(
            // DeviceCreator.createA301(),
            // DeviceCreator.forA301(((yams.commands2.config.SmartMotorControllerConfig)
                    // elevatorBase().withStartingPosition(startHeight))
                // .withSubsystem(new SmartMotorControllerTestSubsystem())
                // .withTelemetry(label, TelemetryVerbosity.HIGH))));
  // }
  // End of what needs REVLib.

  // ──────────────────────────────────────────────
  // Argument stream factories
  //
  // Each factory creates 10 Arguments: 5 motor types at a "false" starting
  // position, then 5 at a "true" (at-limit) starting position. The boolean
  // second parameter tells the test what the trigger should return.
  //
  // ──────────────────────────────────────────────

  private static Stream<Arguments> pivotMinArgs() {
    offset++;
    var args = new ArrayList<Arguments>();
    for (Object[] row :
        new Object[][] {
          {Degrees.of(0), false, ""},
          // -101° is 1° past the -100° soft limit; DCMotorSim has no gravity so the
          // position stays near -101° after the physics step, well below -100°.
          {Degrees.of(-101), true, "-atMin"},
        }) {
      Angle pos = (Angle) row[0];
      boolean expected = (boolean) row[1];
      String sfx = (String) row[2];
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makePivotSparkMax(pos, "SparkMax(pMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makePivotSparkFlex(pos, "SparkFlex(pMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makePivotTalonFXS(pos, "TalonFXS(pMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makePivotTalonFX(pos, "TalonFX(pMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makePivotNova(pos, "Nova(pMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makePivotA301(pos, "A301(pMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
    }
    return args.stream();
  }

  private static Stream<Arguments> pivotMaxArgs() {
    offset++;
    var args = new ArrayList<Arguments>();
    for (Object[] row :
        new Object[][] {
          {Degrees.of(0), false, ""},
          // 101° is 1° past the 100° soft limit; DCMotorSim has no gravity so the
          // position stays near 101° after the physics step, well above 100°.
          {Degrees.of(101), true, "-atMax"},
        }) {
      Angle pos = (Angle) row[0];
      boolean expected = (boolean) row[1];
      String sfx = (String) row[2];
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makePivotSparkMax(pos, "SparkMax(pMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makePivotSparkFlex(pos, "SparkFlex(pMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makePivotTalonFXS(pos, "TalonFXS(pMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makePivotTalonFX(pos, "TalonFX(pMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makePivotNova(pos, "Nova(pMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makePivotA301(pos, "A301(pMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
    }
    return args.stream();
  }

  private static Stream<Arguments> armMinArgs() {
    offset++;
    var args = new ArrayList<Arguments>();
    for (Object[] row :
        new Object[][] {
          {Degrees.of(0), false, ""},
          // -105° is 5° past the -100° soft limit so gravity's restoring force
          // (which pushes the arm back toward 0°) cannot drift it above -100° in 20 ms.
          {Degrees.of(-105), true, "-atMin"},
        }) {
      Angle pos = (Angle) row[0];
      boolean expected = (boolean) row[1];
      String sfx = (String) row[2];
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeArmSparkMax(pos, "SparkMax(aMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeArmSparkFlex(pos, "SparkFlex(aMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeArmTalonFXS(pos, "TalonFXS(aMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(makeArmTalonFX(pos, "TalonFX(aMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makeArmNova(pos, "Nova(aMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makeArmA301(pos, "A301(aMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
    }
    return args.stream();
  }

  private static Stream<Arguments> armMaxArgs() {
    offset++;
    var args = new ArrayList<Arguments>();
    for (Object[] row :
        new Object[][] {
          {Degrees.of(0), false, ""},
          // 101° is 1° past the 100° soft limit; at 101° gravity pushes the arm further
          // from horizontal (past vertical), so the position stays above 100° after one
          // physics step.
          {Degrees.of(101), true, "-atMax"},
        }) {
      Angle pos = (Angle) row[0];
      boolean expected = (boolean) row[1];
      String sfx = (String) row[2];
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeArmSparkMax(pos, "SparkMax(aMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeArmSparkFlex(pos, "SparkFlex(aMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeArmTalonFXS(pos, "TalonFXS(aMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(makeArmTalonFX(pos, "TalonFX(aMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makeArmNova(pos, "Nova(aMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makeArmA301(pos, "A301(aMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
    }
    return args.stream();
  }

  private static Stream<Arguments> elevatorMinArgs() {
    offset++;
    var args = new ArrayList<Arguments>();
    for (Object[] row :
        new Object[][] {
          {Meters.of(1.5), false, ""},
          // -0.01 m is below the 0 m soft limit; avoids float-point epsilon where
          // exactly 0 m reads back as ~8e-8 m (> 0) causing lte(0) = false.
          {Meters.of(-0.01), true, "-atMin"},
        }) {
      Distance pos = (Distance) row[0];
      boolean expected = (boolean) row[1];
      String sfx = (String) row[2];
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeElevSparkMax(pos, "SparkMax(eMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeElevSparkFlex(pos, "SparkFlex(eMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeElevTalonFXS(pos, "TalonFXS(eMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(makeElevTalonFX(pos, "TalonFX(eMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makeElevNova(pos, "Nova(eMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makeElevA301(pos, "A301(eMin" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
    }
    return args.stream();
  }

  private static Stream<Arguments> elevatorMaxArgs() {
    offset++;
    var args = new ArrayList<Arguments>();
    for (Object[] row :
        new Object[][] {
          {Meters.of(1.5), false, ""},
          // 5.5 m > 5 m soft limit; gravity drops the elevator slightly in one step
          // but it remains well above 5 m.
          {Meters.of(5.5), true, "-atMax"},
        }) {
      Distance pos = (Distance) row[0];
      boolean expected = (boolean) row[1];
      String sfx = (String) row[2];
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeElevSparkMax(pos, "SparkMax(eMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeElevSparkFlex(pos, "SparkFlex(eMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(
              // makeElevTalonFXS(pos, "TalonFXS(eMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
      // args.add(
          // Arguments.of(makeElevTalonFX(pos, "TalonFX(eMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs Phoenix 6.
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makeElevNova(pos, "Nova(eMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs ThriftyLib.
      // Needs REVLib: uncomment with its 2027.1 beta vendordep.
      // args.add(Arguments.of(makeElevA301(pos, "A301(eMax" + sfx + ")[" + offset + "]"), expected));
      // End of what needs REVLib.
    }
    return args.stream();
  }

  private static Stream<Arguments> createStartingPosConfigs() {
    offset++;
    var args = new ArrayList<Arguments>();
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // args.add(Arguments.of(makePivotSparkMax(Degrees.of(45), "SparkMax(spos)[" + offset + "]")));
    // End of what needs REVLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // args.add(Arguments.of(makePivotSparkFlex(Degrees.of(45), "SparkFlex(spos)[" + offset + "]")));
    // End of what needs REVLib.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // args.add(Arguments.of(makePivotTalonFXS(Degrees.of(45), "TalonFXS(spos)[" + offset + "]")));
    // End of what needs Phoenix 6.
    // Needs Phoenix 6: uncomment with its 2027.1 beta vendordep.
    // args.add(Arguments.of(makePivotTalonFX(Degrees.of(45), "TalonFX(spos)[" + offset + "]")));
    // End of what needs Phoenix 6.
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // args.add(Arguments.of(makePivotNova(Degrees.of(45), "Nova(spos)[" + offset + "]")));
    // End of what needs ThriftyLib.
    // Needs REVLib: uncomment with its 2027.1 beta vendordep.
    // args.add(Arguments.of(makePivotA301(Degrees.of(45), "A301(spos)[" + offset + "]")));
    // End of what needs REVLib.
    return args.stream();
  }

  // ──────────────────────────────────────────────
  // Helpers
  // ──────────────────────────────────────────────

  private static SmartMotorController setupTestSubsystem(SmartMotorController smc) {
    ((SmartMotorControllerTestSubsystem)
            ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
        .setSMC(smc);
    return smc;
  }

  private static void startTest(SmartMotorController smc) {
    ((SmartMotorControllerTestSubsystem)
                ((yams.commands2.config.SmartMotorControllerConfig) smc.getConfig()).getSubsystem())
            .testRunning =
        true;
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
    Object motor = smc.getMotorController();
    DeviceCreator.closeMotorController(motor);
  }

  // ──────────────────────────────────────────────
  // Trigger direction tests
  //
  // These verify that min()/max() Triggers fire correctly based on a starting
  // position that was embedded in the SMC config at construction time. The
  // mechanism sim is seeded via the normal construction path (setupSimulation is
  // called inside createPivot/createArm/createElevator). One scheduler cycle runs
  // simIterate and SimHooks.stepTimingAsync so Phoenix 6 status signals reflect
  // the seeded position before the trigger is read.
  // ──────────────────────────────────────────────

  @ParameterizedTest
  @MethodSource("pivotMinArgs")
  void testPivotMinTrigger(SmartMotorController smc, boolean expectedTrigger)
      throws InterruptedException {
    try {
      Pivot pivot = createPivot(smc);
      startTest(smc);
      TestWithScheduler.cycle(Milliseconds.of(20));
      assertEquals(
          expectedTrigger,
          pivot.min().getAsBoolean(),
          "pivot.min() at " + smc.getMechanismPosition() + " vs soft lower limit (-100°)");
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("pivotMaxArgs")
  void testPivotMaxTrigger(SmartMotorController smc, boolean expectedTrigger)
      throws InterruptedException {
    try {
      Pivot pivot = createPivot(smc);
      startTest(smc);
      TestWithScheduler.cycle(Milliseconds.of(20));
      assertEquals(
          expectedTrigger,
          pivot.max().getAsBoolean(),
          "pivot.max() at " + smc.getMechanismPosition() + " vs soft upper limit (100°)");
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("armMinArgs")
  void testArmMinTrigger(SmartMotorController smc, boolean expectedTrigger)
      throws InterruptedException {
    try {
      Arm arm = createArm(smc);
      startTest(smc);
      TestWithScheduler.cycle(Milliseconds.of(20));
      assertEquals(
          expectedTrigger,
          arm.min().getAsBoolean(),
          "arm.min() at " + smc.getMechanismPosition() + " vs soft lower limit (-100°)");
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("armMaxArgs")
  void testArmMaxTrigger(SmartMotorController smc, boolean expectedTrigger)
      throws InterruptedException {
    try {
      Arm arm = createArm(smc);
      startTest(smc);
      TestWithScheduler.cycle(Milliseconds.of(20));
      assertEquals(
          expectedTrigger,
          arm.max().getAsBoolean(),
          "arm.max() at " + smc.getMechanismPosition() + " vs soft upper limit (100°)");
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("elevatorMinArgs")
  void testElevatorMinTrigger(SmartMotorController smc, boolean expectedTrigger)
      throws InterruptedException {
    try {
      Elevator elevator = createElevator(smc);
      startTest(smc);
      TestWithScheduler.cycle(Milliseconds.of(20));
      assertEquals(
          expectedTrigger,
          elevator.min().getAsBoolean(),
          "elevator.min() at " + smc.getMechanismPosition() + " vs soft lower limit (0 m)");
    } finally {
      closeSMC(smc);
    }
  }

  @ParameterizedTest
  @MethodSource("elevatorMaxArgs")
  void testElevatorMaxTrigger(SmartMotorController smc, boolean expectedTrigger)
      throws InterruptedException {
    try {
      Elevator elevator = createElevator(smc);
      startTest(smc);
      TestWithScheduler.cycle(Milliseconds.of(20));
      assertEquals(
          expectedTrigger,
          elevator.max().getAsBoolean(),
          "elevator.max() at " + smc.getMechanismPosition() + " vs soft upper limit (5 m)");
    } finally {
      closeSMC(smc);
    }
  }

  // ──────────────────────────────────────────────
  // Starting position round-trip test
  //
  // Verifies that the starting position configured in SmartMotorControllerConfig
  // is reflected in getMechanismPosition() after setupSimulation() and one cycle.
  // Pivot is used because its constructor does not call setupSimulation() itself,
  // making this an explicit test of that path.
  // ──────────────────────────────────────────────

  @ParameterizedTest
  @MethodSource("createStartingPosConfigs")
  void testStartingPositionAppliedAfterSetup(SmartMotorController smc) throws InterruptedException {
    try {
      startTest(smc);
      smc.setupSimulation();
      TestWithScheduler.cycle(Milliseconds.of(20));
      assertTrue(
          smc.getMechanismPosition().isNear(Degrees.of(45), Degrees.of(2)),
          "Expected starting position ~45° but got " + smc.getMechanismPosition());
    } finally {
      closeSMC(smc);
    }
  }

  // ──────────────────────────────────────────────
  // Starting position out-of-bounds exception tests
  // ──────────────────────────────────────────────

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void testPivotThrowsWhenStartingPositionBelowLowerLimit() {
    // SmartMotorController motor =
        // setupTestSubsystem(
            // new SparkWrapper(
                // DeviceCreator.createSparkMax(),
                // DCMotor.getNeo(1),
                // ((yams.commands2.config.SmartMotorControllerConfig)
                        // pivotBase().withStartingPosition(Degrees.of(-200)))
                    // .withSubsystem(new SmartMotorControllerTestSubsystem())));
    // try {
      // assertThrows(
          // PivotConfigurationException.class,
          // () ->
              // new Pivot(
                  // new PivotConfig().withHardLimits(Degrees.of(-100), Degrees.of(150)), motor));
    // } finally {
      // closeSMC(motor);
    // }
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void testPivotThrowsWhenStartingPositionAboveUpperLimit() {
    // SmartMotorController motor =
        // setupTestSubsystem(
            // new SparkWrapper(
                // DeviceCreator.createSparkMax(),
                // DCMotor.getNeo(1),
                // ((yams.commands2.config.SmartMotorControllerConfig)
                        // pivotBase().withStartingPosition(Degrees.of(200)))
                    // .withSubsystem(new SmartMotorControllerTestSubsystem())));
    // try {
      // assertThrows(
          // PivotConfigurationException.class,
          // () ->
              // new Pivot(
                  // new PivotConfig().withHardLimits(Degrees.of(-100), Degrees.of(150)), motor));
    // } finally {
      // closeSMC(motor);
    // }
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void testArmThrowsWhenStartingPositionBelowLowerLimit() {
    // SmartMotorController motor =
        // setupTestSubsystem(
            // new SparkWrapper(
                // DeviceCreator.createSparkMax(),
                // DCMotor.getNeo(1),
                // ((yams.commands2.config.SmartMotorControllerConfig)
                        // armBase().withStartingPosition(Degrees.of(-200)))
                    // .withSubsystem(new SmartMotorControllerTestSubsystem())));
    // try {
      // assertThrows(
          // ArmConfigurationException.class,
          // () ->
              // new Arm(
                  // new ArmConfig()
                      // .withLength(Inches.of(4))
                      // .withHardLimits(Degrees.of(-100), Degrees.of(200)),
                  // motor));
    // } finally {
      // closeSMC(motor);
    // }
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void testArmThrowsWhenStartingPositionAboveUpperLimit() {
    // SmartMotorController motor =
        // setupTestSubsystem(
            // new SparkWrapper(
                // DeviceCreator.createSparkMax(),
                // DCMotor.getNeo(1),
                // ((yams.commands2.config.SmartMotorControllerConfig)
                        // armBase().withStartingPosition(Degrees.of(300)))
                    // .withSubsystem(new SmartMotorControllerTestSubsystem())));
    // try {
      // assertThrows(
          // ArmConfigurationException.class,
          // () ->
              // new Arm(
                  // new ArmConfig()
                      // .withLength(Inches.of(4))
                      // .withHardLimits(Degrees.of(-100), Degrees.of(200)),
                  // motor));
    // } finally {
      // closeSMC(motor);
    // }
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void testElevatorThrowsWhenStartingHeightBelowMinimum() {
    // SmartMotorController motor =
        // setupTestSubsystem(
            // new SparkWrapper(
                // DeviceCreator.createSparkMax(),
                // DCMotor.getNeo(1),
                // ((yams.commands2.config.SmartMotorControllerConfig) elevatorBase())
                    // .withSubsystem(new SmartMotorControllerTestSubsystem())
                    // .withStartingPosition(Meters.of(-1))));
    // try {
      // assertThrows(
          // SmartMotorControllerConfigurationException.class,
          // () ->
              // new Elevator(
                  // new ElevatorConfig()
                      // .withHardLimits(Meters.of(0), Meters.of(6))
                      // .withCarriageWeight(Pounds.of(16)),
                  // motor));
    // } finally {
      // closeSMC(motor);
    // }
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void testElevatorThrowsWhenStartingHeightAboveMaximum() {
    // SmartMotorController motor =
        // setupTestSubsystem(
            // new SparkWrapper(
                // DeviceCreator.createSparkMax(),
                // DCMotor.getNeo(1),
                // ((yams.commands2.config.SmartMotorControllerConfig) elevatorBase())
                    // .withSubsystem(new SmartMotorControllerTestSubsystem())
                    // .withStartingPosition(Meters.of(7))));
    // try {
      // assertThrows(
          // SmartMotorControllerConfigurationException.class,
          // () ->
              // new Elevator(
                  // new ElevatorConfig()
                      // .withHardLimits(Meters.of(0), Meters.of(6))
                      // .withCarriageWeight(Pounds.of(16)),
                  // motor));
    // } finally {
      // closeSMC(motor);
    // }
  // }
  // End of what needs REVLib.

  // ──────────────────────────────────────────────
  // Lifecycle
  // ──────────────────────────────────────────────

  @BeforeEach
  void beforeTest() {
    MockHardwareExtension.beforeAll();
    TestWithScheduler.schedulerStart();
    TestWithScheduler.schedulerClear();
  }

  @AfterEach
  void afterTest() {
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
    TestWithScheduler.schedulerClear();
  }
}
