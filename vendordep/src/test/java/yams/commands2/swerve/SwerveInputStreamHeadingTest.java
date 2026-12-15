// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.commands2.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.preferences.Preferences;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.config.SwerveDriveConfig;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.SwerveModuleConfig;
import yams.core.mechanisms.swerve.SwerveModule;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;

/**
 * Tests heading control with the controller's heading stick: alliance relative control turns the stick heading 180
 * degrees on the blue alliance, as it turns the translation, so pushing the stick up always faces away from the driver
 * station. A heading from {@code withHeading} is field relative and never flips.
 */
public class SwerveInputStreamHeadingTest {
  private static final double kTolerance = 1e-9;

  /** Subsystem the drive's motor controllers belong to. */
  private static final SubsystemBase kMechanism = new SubsystemBase() {};

  private static final List<SmartMotorController> motorControllers = new ArrayList<>();
  private static SwerveDrive drive;

  /** Pose the drive reports. */
  private static Pose2d pose = new Pose2d();

  /** Field relative velocity the drive reports. */
  private static ChassisVelocities fieldVelocity = new ChassisVelocities();


  private static SwerveModule createModule(String name, double frontInches, double leftInches) {
    SmartMotorControllerConfig driveCfg =
        new SmartMotorControllerConfig(kMechanism)
            .withWheelDiameter(Inches.of(4))
            .withClosedLoopController(0.4, 0, 0)
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(6.75)))
            .withTelemetry(name + "Drive", TelemetryVerbosity.LOW);
    SmartMotorControllerConfig azimuthCfg =
        new SmartMotorControllerConfig(kMechanism)
            .withClosedLoopController(50, 0, 0.5)
            .withContinuousWrapping(Radians.of(-Math.PI), Radians.of(Math.PI))
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(12.8)))
            .withTelemetry(name + "Azimuth", TelemetryVerbosity.LOW);
    SmartMotorController driveMotor =
        new SparkWrapper(DeviceCreator.createSparkMax(), DCMotor.getNEO(1), driveCfg);
    SmartMotorController azimuthMotor =
        new SparkWrapper(DeviceCreator.createSparkMax(), DCMotor.getNEO(1), azimuthCfg);
    motorControllers.add(driveMotor);
    motorControllers.add(azimuthMotor);
    return new SwerveModule(
        new SwerveModuleConfig(driveMotor, azimuthMotor)
            .withAbsoluteEncoder(() -> Degrees.of(0))
            .withLocation(new Translation2d(Inches.of(frontInches), Inches.of(leftInches)))
            .withTelemetry(name, TelemetryVerbosity.LOW));
  }

  @BeforeAll
  static void createDrive() {
    MockHardwareExtension.beforeAll();
    drive =
        new SwerveDrive(
            new SwerveDriveConfig(
                    kMechanism,
                    createModule("SISHeadingTestFL", 12, 12),
                    createModule("SISHeadingTestFR", 12, -12),
                    createModule("SISHeadingTestBL", -12, 12),
                    createModule("SISHeadingTestBR", -12, -12))
                .withGyro(Rotation3d::new)
                .withStartingPose(new Pose2d())
                .withMaximumChassisSpeed(MetersPerSecond.of(4.5), DegreesPerSecond.of(540))
                .withRotationController(new PIDController(1, 0, 0))
                .withTelemetry("SwerveInputStreamHeadingTest", TelemetryVerbosity.LOW)) {
          @Override
          public Pose2d getPose() {
            return pose;
          }

          @Override
          public Rotation3d getGyroRotation3d() {
            return new Rotation3d(pose.getRotation());
          }

          @Override
          public ChassisVelocities getFieldRelativeSpeed() {
            return fieldVelocity;
          }

          @Override
          public ChassisVelocities getRobotRelativeSpeed() {
            return fieldVelocity.toRobotRelative(pose.getRotation());
          }
        };
  }

  @AfterAll
  static void closeDrive() {
    for (SmartMotorController smc : motorControllers) {
      smc.close();
      DeviceCreator.silence(smc);
    }
    motorControllers.clear();
    CommandScheduler.getInstance().unregisterSubsystem(kMechanism);
    drive = null;
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  @BeforeEach
  void setUp() {
    MockHardwareExtension.beforeAll();
    pose = new Pose2d();
    fieldVelocity = new ChassisVelocities();
  }

  @AfterEach
  void tearDown() {
    MockHardwareExtension.afterAll();
  }

  /** Right stick pushed up: X 0, Y 1 after negating, so the stick heading is 0, away from the driver station. */
  private SwerveInputStream stickUp() {
    return SwerveInputStream.of(drive, () -> 0, () -> 0)
        .withControllerHeadingAxis(() -> 0, () -> 1)
        .withHeadingControl(() -> true)
        .withDeadband(0.05);
  }

  private static void setAlliance(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void resetAlliance() {
    setAlliance(AllianceStationID.RED_1);
  }

  @Test
  void stickHeadingIsFieldRelativeWithoutAllianceRelativeControl() {
    setAlliance(AllianceStationID.BLUE_1);
    // Facing 0 already: no turn, blue alliance or not.
    assertEquals(0, stickUp().get().omega, kTolerance);
  }

  @Test
  void stickHeadingFlipsOnTheBlueAlliance() {
    setAlliance(AllianceStationID.BLUE_1);
    // Facing 0, toward the blue alliance, the blue driver's "up" is 180 degrees away, so the robot turns.
    assertEquals(Math.PI, Math.abs(stickUp().withAllianceRelativeControl().get().omega), 1e-6);
    // Facing 180, it's already there.
    pose = new Pose2d(0, 0, Rotation2d.k180deg);
    assertEquals(0, stickUp().withAllianceRelativeControl().get().omega, 1e-6);
  }

  @Test
  void stickHeadingDoesNotFlipOnTheRedAlliance() {
    setAlliance(AllianceStationID.RED_1);
    assertEquals(0, stickUp().withAllianceRelativeControl().get().omega, kTolerance);
  }

  @Test
  void stickHeadingDoesNotFlipWhenRobotRelative() {
    setAlliance(AllianceStationID.BLUE_1);
    assertEquals(0, stickUp().withAllianceRelativeControl().withRobotRelative().get().omega, kTolerance);
  }

  @Test
  void headingFromCodeNeverFlips() {
    setAlliance(AllianceStationID.BLUE_1);
    SwerveInputStream stream = SwerveInputStream.of(drive, () -> 0, () -> 0)
        .withHeading(() -> Degrees.of(90))
        .withHeadingControl(() -> true)
        .withAllianceRelativeControl();
    // A field relative 90 degrees, from a robot facing 0: the same turn on either alliance.
    assertEquals(Math.PI / 2, stream.get().omega, kTolerance);
  }
}
