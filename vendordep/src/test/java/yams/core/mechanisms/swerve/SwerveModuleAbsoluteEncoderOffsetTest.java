// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.mechanisms.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Radians;

import com.revrobotics.spark.SparkMax;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.units.measure.Angle;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.SwerveModuleConfig;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;

/**
 * Tests changing a {@link SwerveModule}'s absolute encoder offset while the robot runs, with
 * {@link SwerveModule#setAbsoluteEncoderOffset(Angle)} and with the {@code absoluteEncoderOffset}
 * entry in the module's tuning table: the new offset reaches the module's config, the angle the
 * module reads from its absolute encoder, and, with the absolute encoder plugged into the azimuth
 * motor controller, that motor controller's config.
 */
public class SwerveModuleAbsoluteEncoderOffsetTest {
  private static final double kTolerance = 1e-9;

  /** Subsystem the module's motor controllers belong to. */
  private static final SubsystemBase kMechanism = new SubsystemBase() {};

  private final List<SmartMotorController> motorControllers = new ArrayList<>();

  /** The absolute encoder's raw reading, in degrees, for the modules that read it in robot code. */
  private double rawDegrees = 100;

  @BeforeAll
  static void startHal() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void closeMotorControllers() {
    for (SmartMotorController smc : motorControllers) {
      smc.close();
      DeviceCreator.silence(smc);
    }
    motorControllers.clear();
  }

  private SmartMotorController drive() {
    SmartMotorController smc =
        new SparkWrapper(
            DeviceCreator.createSparkMax(),
            DCMotor.getNEO(1),
            new SmartMotorControllerConfig(kMechanism)
                .withWheelDiameter(Inches.of(4))
                .withClosedLoopController(0.4, 0, 0)
                .withGearing(new MechanismGearing(GearBox.fromReductionStages(6.75))));
    motorControllers.add(smc);
    return smc;
  }

  private static SmartMotorControllerConfig azimuthConfig() {
    return new SmartMotorControllerConfig(kMechanism)
        .withClosedLoopController(50, 0, 0.5)
        .withContinuousWrapping(Radians.of(-Math.PI), Radians.of(Math.PI))
        .withGearing(new MechanismGearing(GearBox.fromReductionStages(12.8)));
  }

  /** A module whose absolute encoder is read by the robot code, offset 30 degrees. */
  private SwerveModule robotCodeEncoderModule(String name, TelemetryVerbosity verbosity) {
    SmartMotorController azimuth =
        new SparkWrapper(DeviceCreator.createSparkMax(), DCMotor.getNEO(1), azimuthConfig());
    motorControllers.add(azimuth);
    return new SwerveModule(
        new SwerveModuleConfig(drive(), azimuth)
            .withAbsoluteEncoder(() -> Degrees.of(rawDegrees))
            .withAbsoluteEncoderOffset(Degrees.of(30))
            .withLocation(new Translation2d(Inches.of(12), Inches.of(12)))
            .withTelemetry(name, verbosity));
  }

  /** A module whose absolute encoder is plugged into its azimuth SPARK MAX, offset 30 degrees. */
  private SwerveModule motorControllerEncoderModule(String name) {
    SparkMax spark = DeviceCreator.createSparkMax();
    SmartMotorController azimuth =
        new SparkWrapper(
            spark,
            DCMotor.getNEO(1),
            azimuthConfig()
                .withExternalEncoder(spark.getAbsoluteEncoder())
                .withUseExternalFeedbackEncoder(true));
    motorControllers.add(azimuth);
    return new SwerveModule(
        new SwerveModuleConfig(drive(), azimuth)
            .withAbsoluteEncoderOffset(Degrees.of(30))
            .withLocation(new Translation2d(Inches.of(12), Inches.of(12)))
            .withTelemetry(name, TelemetryVerbosity.LOW));
  }

  private static double degrees(Angle angle) {
    return angle.in(Degrees);
  }

  @Test
  void newOffsetReachesTheModuleAndTheAngleItReads() {
    SwerveModule module = robotCodeEncoderModule("OffsetTestRobotCode", TelemetryVerbosity.LOW);
    assertEquals(30, degrees(module.getAbsoluteEncoderOffset()), kTolerance, "the configured offset");
    assertEquals(70, degrees(module.getConfig().getAbsoluteEncoderAngle()), kTolerance, "100 raw less 30");

    module.setAbsoluteEncoderOffset(Degrees.of(40));

    assertEquals(40, degrees(module.getAbsoluteEncoderOffset()), kTolerance, "the module's offset");
    assertEquals(40, degrees(module.getConfig().getAbsoluteEncoderOffset().orElseThrow()), kTolerance, "the config's offset");
    assertEquals(60, degrees(module.getConfig().getAbsoluteEncoderAngle()), kTolerance, "100 raw less the new 40");
    assertEquals(100, degrees(module.getRawAbsoluteEncoderAngle()), kTolerance, "the raw reading has no offset");
    assertTrue(
        module.getAzimuthMotorController().getConfig().getExternalEncoderZeroOffset().isEmpty(),
        "the azimuth motor controller has no absolute encoder, so no zero offset");
  }

  @Test
  void newOffsetReachesTheAzimuthMotorControllerItIsPluggedInto() {
    SwerveModule module = motorControllerEncoderModule("OffsetTestMotorController");
    var azimuthConfig = module.getAzimuthMotorController().getConfig();
    assertEquals(30, degrees(azimuthConfig.getExternalEncoderZeroOffset().orElseThrow()), kTolerance, "the configured zero offset");

    // The SPARK MAX keeps its zero offset from 0 to 360 degrees, so -45 would read back as 315.
    module.setAbsoluteEncoderOffset(Degrees.of(75));

    assertEquals(75, degrees(module.getAbsoluteEncoderOffset()), kTolerance, "the module's offset");
    assertEquals(
        75,
        degrees(module.getAzimuthMotorController().getConfig().getExternalEncoderZeroOffset().orElseThrow()),
        kTolerance,
        "the azimuth motor controller's zero offset");
  }

  @Test
  void tuningEntryStartsAtTheOffsetAndChangesIt() {
    SwerveModule module = robotCodeEncoderModule("OffsetTestTuning", TelemetryVerbosity.HIGH);
    module.setupTelemetry("OffsetTestDrive");
    var entry =
        NetworkTableInstance.getDefault()
            .getEntry("/Tuning/OffsetTestDrive/modules/OffsetTestTuning/absoluteEncoderOffset");
    assertEquals(30, entry.getDouble(Double.NaN), kTolerance, "the entry starts at the configured offset");

    module.updateTelemetry();
    assertEquals(30, degrees(module.getAbsoluteEncoderOffset()), kTolerance, "an untouched entry changes nothing");

    entry.setDouble(55);
    module.updateTelemetry();
    assertEquals(55, degrees(module.getAbsoluteEncoderOffset()), kTolerance, "the module's offset");
    assertEquals(45, degrees(module.getConfig().getAbsoluteEncoderAngle()), kTolerance, "100 raw less the new 55");

    rawDegrees = 55;
    module.updateTelemetry();
    assertEquals(0, degrees(module.getConfig().getAbsoluteEncoderAngle()), kTolerance, "the new zero is where the wheel faces forwards");
  }

  @Test
  void lowVerbosityLeavesTheEntryOut() {
    SwerveModule module = robotCodeEncoderModule("OffsetTestLow", TelemetryVerbosity.LOW);
    module.setupTelemetry("OffsetTestDrive");
    assertFalse(
        NetworkTableInstance.getDefault()
            .getTopic("/Tuning/OffsetTestDrive/modules/OffsetTestLow/absoluteEncoderOffset")
            .exists(),
        "not published below HIGH");
  }
}
