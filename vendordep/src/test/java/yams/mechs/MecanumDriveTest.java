// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.mechs;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTimeoutPreemptively;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Centimeters;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Millimeters;
import static org.wpilib.units.Units.Newtons;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

// import com.ctre.phoenix6.hardware.TalonFX; // Needs Phoenix 6
// import com.revrobotics.spark.SparkMax; // Needs REVLib
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.lang.management.ManagementFactory;
import java.lang.management.ThreadMXBean;
import java.time.Duration;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.drive.MecanumDrive.WheelVelocities;
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveWheelVelocities;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.system.DCMotor;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.preferences.Preferences;
import org.wpilib.simulation.QuadratureEncoderSim;
import org.wpilib.system.Notifier;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Force;
import org.wpilib.util.Pair;
import yams.commands2.config.MecanumDriveConfig;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.mecanum.MecanumDrive;
import yams.commands2.swerve.SwerveInputStream;
import yams.core.exceptions.MecanumDriveConfigurationException;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.mecanum.OdometryPods;
import yams.core.motorcontrollers.SmartMotorController;
// import yams.core.motorcontrollers.local.NovaWrapper; // Needs ThriftyLib
// import yams.core.motorcontrollers.local.SparkWrapper; // Needs REVLib
// import yams.core.motorcontrollers.remote.TalonFXWrapper; // Needs Phoenix 6
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.TestWithScheduler;

/**
 * Four wheel mecanum drive integration test: closed loop and open loop driving, odometry, drive to
 * pose, telemetry and live tuning, on SPARK MAX, TalonFX and Thrifty Nova drive motors. A Nova runs
 * its closed loop on the SystemCore, so it checks that open loop driving stops it and closed loop
 * driving starts it again.
 */
public class MecanumDriveTest {
  /** Wheel offset from the robot centre, for a 24 in by 22 in chassis. */
  private static final double kFrontInches = 12;

  private static final double kLeftInches = 11;

  private static final double kTolerance = 1e-6;

  /** How far a simulated motor controller's applied duty cycle may read from the one sent. */
  private static final double kDutyCycleTolerance = 0.02;

  /** Drive gear reduction: a 10.71:1 Toughbox Mini. */
  private static final double kDriveReduction = 10.71;

  /** Motor controllers a wheel can use. */
  enum Motor {
    // SPARK_MAX, // Needs REVLib
    // TALON_FX, // Needs Phoenix 6
    // NOVA, // Needs ThriftyLib
  }

  static Stream<Motor> layouts() {
    return Stream.of(Motor.values());
  }

  /** Subsystem that runs the drive's telemetry and simulation, like a robot's drive subsystem. */
  private static class MecanumTestSubsystem extends SubsystemBase {
    MecanumDrive drive;

    @Override
    public void periodic() {
      if (drive != null) {
        drive.updateTelemetry();
      }
    }

    @Override
    public void simulationPeriodic() {
      if (drive != null) {
        drive.simIterate();
      }
    }
  }

  /** A layout's wheel motors, created once for the whole class, as in SwerveDriveTest. */
  private static final class Hardware {
    final MecanumTestSubsystem subsystem = new MecanumTestSubsystem();
    final List<SmartMotorController> motorControllers = new ArrayList<>();
    final SmartMotorController[] motors;

    Hardware(Motor motor) {
      final String prefix = "M" + HARDWARE.size();
      motors =
          new SmartMotorController[] {
            createMotor(this, prefix + "FL", motor),
            createMotor(this, prefix + "FR", motor),
            createMotor(this, prefix + "BL", motor),
            createMotor(this, prefix + "BR", motor)
          };
    }

    void close() {
      CommandScheduler.getInstance().unregisterSubsystem(subsystem);
      for (SmartMotorController smc : motorControllers) {
        smc.close();
        DeviceCreator.silence(smc);
        switch (smc.getMotorController()) {
          // case SparkMax spark -> spark.close(); // Needs REVLib
          // case TalonFX talon -> talon.close(); // Needs Phoenix 6
          // case Nova nova -> nova.close(); // Needs ThriftyLib
          default -> {}
        }
      }
    }
  }

  /** Each layout's hardware, created the first time a test uses the layout. */
  private static final Map<Motor, Hardware> HARDWARE = new LinkedHashMap<>();

  private MecanumTestSubsystem subsystem;
  private SmartMotorController[] motors;
  private MecanumDrive drive;

  private static DCMotor dcMotor(Motor motor) {
    // A Kraken X60 on a TalonFX, and a NEO on the others.
    return motor.name().equals("TALON_FX") ? DCMotor.getKrakenX60(1) : DCMotor.getNeo(1);
  }

  /** Drive velocity feedforward, volts per wheel rotation per second. */
  private static double driveKV(Motor motor) {
    return 12.0 / (dcMotor(motor).freeSpeed / (2 * Math.PI) / kDriveReduction);
  }

  /** For a layout whose vendor is commented out, which none is given for. */
  private static SmartMotorController noVendor(Motor motor) {
    throw new IllegalStateException("No vendordep for " + motor);
  }

  private static SmartMotorController createMotor(Hardware hardware, String name, Motor motor) {
    SmartMotorControllerConfig cfg =
        new SmartMotorControllerConfig(hardware.subsystem)
            .withClosedLoopController(0.4, 0, 0)
            .withFeedforward(new SimpleMotorFeedforward(0, driveKV(motor)))
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(kDriveReduction)))
            .withStatorCurrentLimit(Amps.of(40))
            .withTelemetry(name, TelemetryVerbosity.LOW);
    final SmartMotorController smc =
        switch (motor) {
          // case SPARK_MAX -> new SparkWrapper(DeviceCreator.createSparkMax(), dcMotor(motor), cfg); // Needs REVLib
          // case TALON_FX -> new TalonFXWrapper(DeviceCreator.createTalonFX(), dcMotor(motor), cfg); // Needs Phoenix 6
          // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
          // case NOVA ->
              // new NovaWrapper(
                  // DeviceCreator.createNova(),
                  // dcMotor(motor),
                  // DeviceCreator.withNovaProfile(cfg, true));
          // End of what needs ThriftyLib.
          default -> noVendor(motor);
        };
    hardware.motorControllers.add(smc);
    return smc;
  }

  /** Counter giving each drive its own telemetry names, so its tunables are not published twice. */
  private static int driveCount = 0;

  /** A wheel's location from the robot's center. */
  private static Translation2d location(double frontInches, double leftInches) {
    return new Translation2d(Inches.of(frontInches), Inches.of(leftInches));
  }

  /** A drive config for the layout's motors, with no translation or rotation controller. */
  private MecanumDriveConfig baseConfig(TelemetryVerbosity verbosity) {
    driveCount++;
    return MecanumDriveConfig.create(
            subsystem,
            motors[0],
            location(kFrontInches, kLeftInches),
            motors[1],
            location(kFrontInches, -kLeftInches),
            motors[2],
            location(-kFrontInches, kLeftInches),
            motors[3],
            location(-kFrontInches, -kLeftInches))
        .withWheelDiameter(Inches.of(6))
        .withStartingPose(new Pose2d())
        .withMaximumChassisSpeed(MetersPerSecond.of(3.5), DegreesPerSecond.of(360))
        .withTelemetry("MecanumDriveTest" + driveCount, verbosity);
  }

  private void build(Motor motor) {
    build(motor, TelemetryVerbosity.LOW);
  }

  /** Build a drive, with translation and rotation controllers, on the layout's hardware. */
  private void build(Motor motor, TelemetryVerbosity verbosity) {
    final Hardware hardware = HARDWARE.computeIfAbsent(motor, Hardware::new);
    subsystem = hardware.subsystem;
    motors = hardware.motors;
    drive =
        new MecanumDrive(
            baseConfig(verbosity)
                .withTranslationController(new PIDController(2, 0, 0))
                .withRotationController(new PIDController(4, 0, 0)));
    subsystem.drive = drive;
  }

  /** Run the scheduler, giving Phoenix, which simulates Talons in real time, each loop to catch up. */
  private static void runFor(double seconds) {
    TestWithScheduler.cycle(
        Seconds.of(seconds),
        () -> {
          try {
            Thread.sleep(20);
          } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
          }
        });
  }

  /** Apply the drive's tuning values every loop, as the tuning command does. */
  private void tuneFor(double seconds) {
    for (int i = 0; i < Math.round(seconds / 0.02); i++) {
      drive.applyTuningValues();
      runFor(0.02);
    }
  }

  /** Bring the drive to rest with its closed loops, and put it back at the origin. */
  private void settle() {
    CommandScheduler.getInstance().cancelAll();
    drive.stop();
    runFor(1);
    drive.resetOdometry(new Pose2d());
  }

  /** Schedule a command and run it for {@code seconds}, returning the pose it reached. */
  private Pose2d run(Command command, double seconds) {
    TestWithScheduler.schedule(command);
    runFor(seconds);
    return drive.getPose();
  }

  @BeforeEach
  void setUp() {
    MockHardwareExtension.beforeAll();
    TestWithScheduler.schedulerStart();
    TestWithScheduler.schedulerClear();
  }

  @AfterEach
  void tearDown() {
    TestWithScheduler.schedulerClear();
    if (drive != null) {
      // The hardware is shared with the next test: bring the wheels to a stop with their closed
      // loops.
      drive.setRobotRelativeChassisSpeeds(new ChassisVelocities());
      runFor(0.3);
      subsystem.drive = null;
    }
    podEncoders.forEach(QuadratureEncoder::close);
    podEncoders.clear();
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  @AfterAll
  static void closeHardware() {
    HARDWARE.values().forEach(Hardware::close);
    HARDWARE.clear();
  }

  // ---- Driving, on every layout ---------------------------------------------------------------

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void telemetryAndSimRunWithoutCrash(Motor motor) {
    build(motor);
    assertDoesNotThrow(() -> runFor(0.5));
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void drivesForwardClosedLoop(Motor motor) {
    build(motor);
    Pose2d pose = run(drive.drive(() -> new ChassisVelocities(1, 0, 0)), 2);
    assertTrue(pose.getX() > 1, "should drive forward, but is at " + pose);
    assertEquals(0, pose.getY(), 0.1, "should not drive sideways");
    assertEquals(0, pose.getRotation().getDegrees(), 5, "should not turn");
    assertEquals(1, drive.getRobotRelativeSpeed().vx, 0.15, "should drive at the commanded speed");
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void strafesLeftClosedLoop(Motor motor) {
    build(motor);
    Pose2d pose = run(drive.drive(() -> new ChassisVelocities(0, 1, 0)), 2);
    assertTrue(pose.getY() > 1, "should strafe left, but is at " + pose);
    assertEquals(0, pose.getX(), 0.1, "should not drive forward");
    assertEquals(0, pose.getRotation().getDegrees(), 5, "should not turn");
    assertEquals(1, drive.getRobotRelativeSpeed().vy, 0.15, "should strafe at the commanded speed");
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void spinsCounterclockwiseClosedLoop(Motor motor) {
    build(motor);
    Pose2d pose = run(drive.drive(() -> new ChassisVelocities(0, 0, 2)), 1.5);
    assertEquals(2, drive.getRobotRelativeSpeed().omega, 0.3, "should spin at the commanded speed");
    assertTrue(pose.getTranslation().getNorm() < 0.1, "should spin in place, but moved to " + pose);
    assertTrue(
        drive.getGyroRotation3d().getZ() > Math.toRadians(45),
        "the gyro should have turned counterclockwise");
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void drivesOpenLoopAndBackToClosedLoop(Motor motor) {
    build(motor);
    // Forward, open loop.
    Pose2d pose = run(drive.drive(() -> 0.5, () -> 0, () -> 0), 1.5);
    assertTrue(pose.getX() > 0.5, "should drive forward open loop, but is at " + pose);
    assertEquals(0, pose.getY(), 0.1, "should not drive sideways");
    assertTrue(drive.isOpenLoop(), "should be open loop");
    for (SmartMotorController smc : motors) {
      assertEquals(
          0.5,
          smc.getDutyCycle(),
          0.05,
          smc.getName() + " duty cycle");
    }
    // Left, open loop: y is left positive. Come to rest first, so the robot does not coast forward.
    settle();
    pose = run(drive.drive(() -> 0, () -> 0.5, () -> 0), 1.5);
    assertTrue(pose.getY() > 0.3, "should strafe left open loop, but is at " + pose);
    assertEquals(0, pose.getX(), 0.15, "should not drive forward");
    // Counterclockwise, open loop.
    settle();
    pose = run(drive.drive(() -> 0, () -> 0, () -> 0.5), 1);
    assertTrue(drive.getRobotRelativeSpeed().omega > 0.5, "should spin counterclockwise open loop");
    // A closed loop command starts every wheel's closed loop again.
    settle();
    run(drive.drive(() -> new ChassisVelocities(1, 0, 0)), 1.5);
    assertFalse(drive.isOpenLoop(), "should be closed loop");
    assertEquals(
        1, drive.getRobotRelativeSpeed().vx, 0.15, "should follow the closed loop speed again");
    assertEquals(0, drive.getRobotRelativeSpeed().omega, 0.2, "should not keep spinning");
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void wheelVoltagesDriveWithoutTheClosedLoop(Motor motor) {
    build(motor);
    drive.setWheelVoltages(Volts.of(4), Volts.of(4), Volts.of(4), Volts.of(4));
    runFor(0.8);
    for (SmartMotorController smc : motors) {
      assertEquals(
          4,
          smc.getVoltage().in(Volts),
          0.25,
          smc.getName() + " voltage");
      assertTrue(
          smc.getMeasurementVelocity().in(MetersPerSecond) > 0.5,
          smc.getName() + " drives forward at 4 V");
    }
    drive.stop();
    runFor(1);
    for (SmartMotorController smc : motors) {
      assertEquals(
          0,
          smc.getMeasurementVelocity().in(MetersPerSecond),
          0.1,
          smc.getName() + " stops with its closed loop");
    }
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void fieldRelativeOpenLoopUsesTheOdometryRotation(Motor motor) {
    build(motor);
    // Facing left, driving toward the field's +X open loop is strafing to the robot's right.
    drive.resetOdometry(new Pose2d(0, 0, Rotation2d.fromDegrees(90)));
    Pose2d pose = run(drive.driveFieldRelative(() -> 0.5, () -> 0, () -> 0), 1.5);
    assertTrue(pose.getX() > 0.3, "should drive toward the field's +X, but is at " + pose);
    assertEquals(0, pose.getY(), 0.15, "should not drive along the field's Y");
  }

  // ---- Open loop kinematics ------------------------------------------------------------------

  @Test
  void driveCartesianIKMatchesTheKinematicsDirections() {
    // Every wheel's lever arm the same, so the kinematics' rotation matches the IK's.
    final MecanumDriveKinematics kinematics =
        new MecanumDriveKinematics(
            new Translation2d(0.5, 0.5),
            new Translation2d(0.5, -0.5),
            new Translation2d(-0.5, 0.5),
            new Translation2d(-0.5, -0.5));
    // Inputs whose wheel duty cycles stay within 1, so they are not scaled down.
    double[][] inputs = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.3, -0.4, 0.2}, {-0.4, 0.2, -0.3}};
    for (double[] input : inputs) {
      WheelVelocities ik =
          yams.core.mechanisms.mecanum.MecanumDrive.driveCartesianIK(input[0], input[1], input[2]);
      ChassisVelocities speeds =
          kinematics.toChassisVelocities(
              new MecanumDriveWheelVelocities(
                  ik.frontLeft, ik.frontRight, ik.rearLeft, ik.rearRight));
      assertEquals(input[0], speeds.vx, 1e-9, "x for " + java.util.Arrays.toString(input));
      assertEquals(
          input[1], speeds.vy, 1e-9, "y (left positive) for " + java.util.Arrays.toString(input));
      // The kinematics' rotation is the IK's over the lever arm, 1 m here.
      assertEquals(
          input[2],
          speeds.omega,
          1e-9,
          "rotation (counterclockwise positive) for " + java.util.Arrays.toString(input));
    }
  }

  @Test
  void driveCartesianIKNormalizesLikeWPILib() {
    // Only scaled down when a wheel exceeds 1, keeping the ratios.
    WheelVelocities half =
        yams.core.mechanisms.mecanum.MecanumDrive.driveCartesianIK(0.25, 0.25, 0);
    assertEquals(0, half.frontLeft, kTolerance);
    assertEquals(0.5, half.frontRight, kTolerance);
    WheelVelocities full = yams.core.mechanisms.mecanum.MecanumDrive.driveCartesianIK(1, 1, 1);
    double max =
        Math.max(
            Math.max(Math.abs(full.frontLeft), Math.abs(full.frontRight)),
            Math.max(Math.abs(full.rearLeft), Math.abs(full.rearRight)));
    assertEquals(1, max, kTolerance);
    assertEquals(-1.0 / 3, full.frontLeft, kTolerance);
    assertEquals(1, full.frontRight, kTolerance);
    // Inputs are clamped to [-1, 1].
    WheelVelocities clamped = yams.core.mechanisms.mecanum.MecanumDrive.driveCartesianIK(5, 0, 0);
    assertEquals(1, clamped.frontLeft, kTolerance);
    // The gyro angle turns field relative inputs into the robot's frame.
    WheelVelocities fieldRelative =
        yams.core.mechanisms.mecanum.MecanumDrive.driveCartesianIK(
            1, 0, 0, Rotation2d.fromDegrees(90));
    WheelVelocities right = yams.core.mechanisms.mecanum.MecanumDrive.driveCartesianIK(0, -1, 0);
    assertEquals(right.frontLeft, fieldRelative.frontLeft, kTolerance);
    assertEquals(right.frontRight, fieldRelative.frontRight, kTolerance);
  }

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void driveCartesianAppliesTheDeadbandAndMaxOutput() {
    // build(Motor.SPARK_MAX);
    // drive.driveCartesian(0.01, 0.01, 0);
    // runFor(0.04);
    // for (SmartMotorController smc : motors) {
      // assertEquals(
          // 0,
          // smc.getDutyCycle(),
          // kTolerance,
          // smc.getName() + " in the deadband");
    // }
    // drive.setMaxOutput(0.5);
    // drive.driveCartesian(1, 0, 0);
    // runFor(0.04);
    // for (SmartMotorController smc : motors) {
      // assertEquals(
          // 0.5,
          // smc.getDutyCycle(),
          // kDutyCycleTolerance,
          // smc.getName() + " at half output");
    // }
    // drive.setDeadband(0);
    // drive.setMaxOutput(1);
    // drive.driveCartesian(0.1, 0, 0);
    // runFor(0.04);
    // assertEquals(0.1, motors[0].getDutyCycle(), kDutyCycleTolerance);
    // drive.stopMotor();
    // runFor(0.04);
    // for (SmartMotorController smc : motors) {
      // assertEquals(
          // 0,
          // smc.getDutyCycle(),
          // kTolerance,
          // smc.getName() + " stopped");
    // }
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void drivePolarDrivesAtTheAngle() {
    // build(Motor.SPARK_MAX);
    // // Half output, so the 40 A current limit does not cut the duty cycle of a stalled wheel.
    // drive.drivePolar(0.5, Rotation2d.fromDegrees(90), 0);
    // runFor(0.04);
    // WheelVelocities left = yams.core.mechanisms.mecanum.MecanumDrive.driveCartesianIK(0, 0.5, 0);
    // assertEquals(-0.5, left.frontLeft, 1e-6);
    // assertEquals(
        // left.frontLeft, motors[0].getDutyCycle(), kDutyCycleTolerance);
    // assertEquals(
        // left.frontRight, motors[1].getDutyCycle(), kDutyCycleTolerance);
  // }
  // End of what needs REVLib.

  // ---- Closed loop kinematics ----------------------------------------------------------------

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void wheelVelocitiesAreDesaturatedKeepingTheDirection() {
    // build(Motor.SPARK_MAX);
    // MecanumDrive limited =
        // new MecanumDrive(
            // baseConfig(TelemetryVerbosity.LOW).withMaximumWheelSpeed(MetersPerSecond.of(2)));
    // MecanumDriveWheelVelocities velocities =
        // // 2.8 m/s diagonally, under the 3.5 m/s chassis maximum, asks 4 m/s of two wheels.
        // limited.getWheelVelocitiesFromRobotRelativeChassisSpeeds(new ChassisVelocities(2, 2, 0));
    // double[] speeds = {
      // velocities.frontLeft, velocities.frontRight, velocities.rearLeft, velocities.rearRight
    // };
    // for (double speed : speeds) {
      // assertTrue(Math.abs(speed) <= 2 + 1e-9, "no wheel should exceed 2 m/s, but one is " + speed);
    // }
    // ChassisVelocities result = limited.getRobotRelativeChassisSpeedsFromWheelVelocities(velocities);
    // assertEquals(result.vx, result.vy, 1e-9, "should keep driving diagonally");
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void needsFourMotorsAndWheelLocations() {
    // build(Motor.SPARK_MAX);
    // assertThrows(
        // IllegalArgumentException.class,
        // () ->
            // new MecanumDrive(
                // new MecanumDriveConfig(
                    // subsystem,
                    // Pair.of(motors[0], location(kFrontInches, kLeftInches)),
                    // Pair.of(motors[1], location(kFrontInches, -kLeftInches)),
                    // Pair.of(motors[2], location(-kFrontInches, kLeftInches)),
                    // Pair.of(null, location(-kFrontInches, -kLeftInches)))));
    // assertThrows(
        // IllegalArgumentException.class,
        // () ->
            // new MecanumDrive(
                // new MecanumDriveConfig(
                    // subsystem,
                    // Pair.of(motors[0], location(kFrontInches, kLeftInches)),
                    // Pair.of(motors[1], location(kFrontInches, -kLeftInches)),
                    // Pair.of(motors[2], location(-kFrontInches, kLeftInches)),
                    // Pair.of(motors[3], null))));
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void configWheelsAreFixed() {
    // build(Motor.SPARK_MAX);
    // MecanumDriveConfig config = baseConfig(TelemetryVerbosity.LOW);
    // assertEquals(4, config.getWheels().size());
    // assertSame(motors[3], config.getWheels().get(3).getFirst());
    // assertEquals(location(-kFrontInches, -kLeftInches), config.getWheels().get(3).getSecond());
    // assertThrows(
        // UnsupportedOperationException.class,
        // () -> config.getWheels().set(0, Pair.of(motors[1], location(0, 0))));
    // assertEquals(config.getWheels(), config.clone().getWheels(), "a clone keeps the wheels");
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void feedforwardForcesNeedOnePerWheel() {
    // build(Motor.SPARK_MAX);
    // assertThrows(
        // IllegalArgumentException.class,
        // () ->
            // drive.setRobotRelativeChassisSpeeds(
                // new ChassisVelocities(1, 0, 0), new Force[] {Newtons.of(1)}));
    // Force[] forces = {Newtons.of(1), Newtons.of(1), Newtons.of(1), Newtons.of(1)};
    // assertDoesNotThrow(
        // () -> drive.setRobotRelativeChassisSpeeds(new ChassisVelocities(1, 0, 0), forces));
  // }
  // End of what needs REVLib.

  // ---- Odometry and poses --------------------------------------------------------------------

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void resetOdometryLeavesTheGyro() {
    // build(Motor.SPARK_MAX);
    // double gyroBefore = drive.getGyroRotation3d().getZ();
    // drive.resetOdometry(new Pose2d(1, 2, Rotation2d.fromDegrees(90)));
    // assertEquals(gyroBefore, drive.getGyroRotation3d().getZ(), 1e-6);
    // assertEquals(90, drive.getRotation().getDegrees(), 0.1);
    // drive.zeroGyro();
    // assertEquals(0, drive.getRotation().getDegrees(), 0.1);
    // assertEquals(1, drive.getPose().getX(), 0.01);
    // assertEquals(gyroBefore, drive.getGyroRotation3d().getZ(), 1e-6);
  // }
  // End of what needs REVLib.

  // ---- Odometry pods ---------------------------------------------------------------------------

  /** The pods' wheel diameter. */
  private static final Distance kPodWheel = Millimeters.of(32);

  /** The pods' encoders' pulses per revolution. */
  private static final double kPodPulsesPerRevolution = 500;

  /** Odometry pod encoders made by the test, closed after it. */
  private final List<QuadratureEncoder> podEncoders = new ArrayList<>();

  /** A pod encoder on the next two DIO ports, reading meters of pod wheel travel. */
  private QuadratureEncoder podEncoder() {
    final int channel = podEncoders.size() * 2;
    final QuadratureEncoder encoder = new QuadratureEncoder(channel, channel + 1);
    encoder.setDistancePerPulse(Math.PI * kPodWheel.in(Meters) / kPodPulsesPerRevolution);
    podEncoders.add(encoder);
    return encoder;
  }

  /** Two pods: one reading forward 3 in left of center, one reading left 4 in behind it. */
  private OdometryPods twoPods() {
    return OdometryPods.twoPods(podEncoder(), location(0, 3), podEncoder(), location(-4, 0));
  }

  /** Three pods: two reading forward 6 in either side of center, one reading left 4 in behind it. */
  private OdometryPods threePods() {
    return OdometryPods.threePods(podEncoder(), location(0, 6), podEncoder(), location(0, -6), podEncoder(), location(-4, 0));
  }

  private static void assertTwist(Twist2d expected, Twist2d actual) {
    assertEquals(expected.dx, actual.dx, kTolerance, "forward");
    assertEquals(expected.dy, actual.dy, kTolerance, "left");
    assertEquals(expected.dtheta, actual.dtheta, kTolerance, "turn");
  }

  @Test
  void odometryPodsTurnPodTravelIntoRobotMotion() {
    final Twist2d motion = new Twist2d(0.3, -0.2, 0.5);
    // Two pods, with the turn from the gyro.
    final OdometryPods two = twoPods();
    assertFalse(two.measuresHeading());
    assertTwist(motion, two.toTwist(two.toPodDeltas(motion), new Rotation2d(motion.dtheta)));
    // Turning in place rolls pods that are off center, but the robot has not moved.
    final Twist2d turn = new Twist2d(0, 0, 0.5);
    final Distance[] turnDeltas = two.toPodDeltas(turn);
    assertEquals(-Inches.of(3).in(Meters) * 0.5, turnDeltas[0].in(Meters), kTolerance, "the forward pod rolls back as the robot turns left");
    assertTwist(turn, two.toTwist(turnDeltas, new Rotation2d(0.5)));
    // Three pods measure the turn themselves.
    final OdometryPods three = threePods();
    assertTrue(three.measuresHeading());
    assertTwist(motion, three.toTwist(three.toPodDeltas(motion), Rotation2d.ZERO));
    assertThrows(IllegalArgumentException.class, () -> two.toTwist(new Distance[] {Meters.of(0)}, Rotation2d.ZERO));
  }

  @Test
  void odometryPodsReadTheirEncoders() {
    final OdometryPods pods = twoPods();
    final QuadratureEncoderSim xSim = new QuadratureEncoderSim(podEncoders.get(0));
    final QuadratureEncoderSim ySim = new QuadratureEncoderSim(podEncoders.get(1));
    xSim.setCount(1250); // 2.5 turns of the pod wheel
    ySim.setCount(-500); // 1 turn back
    final Distance[] distances = pods.getDistances();
    assertEquals(2.5 * Math.PI * kPodWheel.in(Meters), distances[0].in(Meters), 1e-9);
    assertEquals(-Math.PI * kPodWheel.in(Meters), distances[1].in(Meters), 1e-9);
    assertSame(podEncoders.get(0), pods.getEncoders().get(0));
  }

  @Test
  void threeOdometryPodsNeedTheForwardPodsApart() {
    // Forward pods the same distance from the center sideways cannot see the robot turn.
    assertThrows(IllegalArgumentException.class, () -> OdometryPods.threePods(
        podEncoder(), location(0, 0), podEncoder(), location(5, 0), podEncoder(), location(-4, 0)));
  }

  static Stream<String> podLayouts() {
    return Stream.of("two pods", "three pods");
  }

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @ParameterizedTest(name = "{0}")
  // @MethodSource("podLayouts")
  // void odometryPodsTrackTheSimulatedPose(String layout) {
    // final Hardware hardware = HARDWARE.computeIfAbsent(Motor.SPARK_MAX, Hardware::new);
    // subsystem = hardware.subsystem;
    // motors = hardware.motors;
    // final OdometryPods pods = layout.equals("two pods") ? twoPods() : threePods();
    // drive = new MecanumDrive(baseConfig(TelemetryVerbosity.LOW).withOdometryPods(pods));
    // assertSame(pods, drive.getConfig().getOdometryPods().orElseThrow());
    // // The tests' drives have no gyro supplier: the simulation stands in for it.
    // assertFalse(drive.getConfig().hasGyro());
    // subsystem.drive = drive;
    // drive.resetOdometry(new Pose2d(1, 1, Rotation2d.fromDegrees(30)));
    // run(drive.drive(() -> new ChassisVelocities(0.6, 0.4, 1)), 2);
    // // Odometry runs before the simulation steps each loop: catch up with the last step.
    // drive.updateTelemetry();
    // final Pose2d pose = drive.getPose();
    // final Pose2d truth = drive.getSimPose();
    // assertTrue(pose.getTranslation().getDistance(new Translation2d(1, 1)) > 0.5, "should have moved, but is at " + pose);
    // // Three pods measure the heading with the robot. Two take it from the simulated gyro, which
    // // follows the wheels' measured turn and lags the simulated robot by a few degrees.
    // final boolean measured = pods.measuresHeading();
    // assertEquals(0, pose.getTranslation().getDistance(truth.getTranslation()), measured ? 0.01 : 0.1, "the pods should follow the robot to " + truth + ", but read " + pose);
    // assertEquals(0, pose.getRotation().minus(truth.getRotation()).getDegrees(), measured ? 0.5 : 5, "the heading should follow the robot");
    // // The simulated encoders moved, and report a rate.
    // assertTrue(Math.abs(podEncoders.get(0).getDistance()) > 0.1, "the forward pod's encoder should have counted");
    // assertTrue(podEncoders.get(0).getRate() > 0.2, "the forward pod's encoder should report its rate, but read " + podEncoders.get(0).getRate());
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void fieldRelativeSpeedsUseTheOdometryRotation() {
    // build(Motor.SPARK_MAX);
    // drive.resetOdometry(new Pose2d(0, 0, Rotation2d.fromDegrees(90)));
    // drive.setFieldRelativeChassisSpeeds(new ChassisVelocities(1, 0, 0));
    // ChassisVelocities robotRelative = drive.getDesiredChassisSpeeds();
    // assertEquals(0, robotRelative.vx, 1e-3);
    // assertEquals(-1, robotRelative.vy, 1e-3);
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void visionMeasurementsCorrectThePose() {
    // build(Motor.SPARK_MAX);
    // // The pose estimator needs an odometry sample to put a measurement against.
    // drive.updateTelemetry();
    // drive.addVisionMeasurement(
        // new Pose2d(1, 1, Rotation2d.fromDegrees(30)),
        // Timer.getTimestamp(),
        // VecBuilder.fill(0.01, 0.01, 0.01));
    // assertTrue(drive.getPose().getX() > 0.5, "the vision measurement should move the pose");
    // assertDoesNotThrow(() -> drive.setVisionMeasurementStdDevs(VecBuilder.fill(1, 1, 1)));
    // assertDoesNotThrow(() -> drive.addVisionMeasurement(new Pose2d(), Timer.getTimestamp()));
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void isNearChecksDistanceAndHeading() {
    // build(Motor.SPARK_MAX);
    // drive.resetOdometry(new Pose2d(1, 2, Rotation2d.fromDegrees(90)));
    // assertTrue(
        // drive.isNear(
            // new Pose2d(1.03, 2, Rotation2d.fromDegrees(92)), Centimeters.of(5), Degrees.of(3)));
    // assertFalse(
        // drive.isNear(
            // new Pose2d(1.2, 2, Rotation2d.fromDegrees(90)), Centimeters.of(5), Degrees.of(3)));
    // assertFalse(
        // drive.isNear(
            // new Pose2d(1, 2, Rotation2d.fromDegrees(100)), Centimeters.of(5), Degrees.of(3)));
    // assertEquals(5, drive.getDistanceFromPose(new Pose2d(4, 6, new Rotation2d())).in(Meters), 0.01);
  // }
  // End of what needs REVLib.

  // ---- Commands ------------------------------------------------------------------------------

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void commandsRequireTheSubsystem() {
    // build(Motor.SPARK_MAX);
    // assertSame(subsystem, drive.getSubsystem());
    // assertTrue(drive.drive(ChassisVelocities::new).getRequirements().contains(subsystem));
    // assertTrue(drive.drive(() -> 0, () -> 0, () -> 0).getRequirements().contains(subsystem));
    // assertTrue(
        // drive.driveFieldRelative(ChassisVelocities::new).getRequirements().contains(subsystem));
    // assertTrue(
        // drive.driveFieldRelative(() -> 0, () -> 0, () -> 0).getRequirements().contains(subsystem));
    // assertTrue(drive.driveToPose(new Pose2d()).getRequirements().contains(subsystem));
    // assertTrue(
        // drive
            // .driveToPose(new Pose2d(), Centimeters.of(5), Degrees.of(3))
            // .getRequirements()
            // .contains(subsystem));
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void driveCommandCallsSpeedSupplier() {
    // build(Motor.SPARK_MAX);
    // AtomicInteger calls = new AtomicInteger();
    // TestWithScheduler.schedule(
        // drive.drive(
            // () -> {
              // calls.incrementAndGet();
              // return new ChassisVelocities();
            // }));
    // runFor(0.1);
    // assertTrue(calls.get() >= 1);
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void driveToPoseWithTolerancesEndsAtThePoseAndStops() {
    // build(Motor.SPARK_MAX);
    // final Pose2d pose = new Pose2d(0.75, 0.5, new Rotation2d());
    // final Command command = drive.driveToPose(pose, Centimeters.of(10), Degrees.of(5));
    // TestWithScheduler.schedule(command);
    // runFor(0.1);
    // assertTrue(command.isScheduled(), "should still be driving to the pose");
    // runFor(5);
    // assertFalse(command.isScheduled(), "should end once within the tolerances");
    // assertTrue(
        // drive.isNear(pose, Centimeters.of(15), Degrees.of(5)),
        // "should have ended near the pose, but is at " + drive.getPose());
    // runFor(1);
    // assertEquals(0, drive.getRobotRelativeSpeed().vx, 0.1, "should have stopped at the pose");
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void pidControllersAreOptional() {
    // build(Motor.SPARK_MAX);
    // MecanumDrive plain = new MecanumDrive(baseConfig(TelemetryVerbosity.LOW));
    // assertDoesNotThrow(plain::updateTelemetry);
    // assertDoesNotThrow(plain::simIterate);
    // assertThrows(
        // MecanumDriveConfigurationException.class, () -> plain.driveToPoseSetpoint(new Pose2d()));
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void swerveInputStreamDrivesAMecanumDrive() {
    // build(Motor.SPARK_MAX);
    // // Full stick forward is the drive's maximum chassis speed, 3.5 m/s.
    // SwerveInputStream stream = SwerveInputStream.of(drive, () -> 1, () -> 0, () -> 0);
    // ChassisVelocities speeds = stream.get();
    // assertEquals(3.5, speeds.vx, 1e-6);
    // // Heading control uses the drive's rotation controller and odometry rotation.
    // drive.resetOdometry(new Pose2d(0, 0, Rotation2d.fromDegrees(-90)));
    // SwerveInputStream heading =
        // SwerveInputStream.of(drive, () -> 0, () -> 0)
            // .withHeading(() -> Degrees.of(0))
            // .withHeadingControl(() -> true);
    // assertTrue(heading.get().omega > 0, "should turn counterclockwise toward 0 degrees");
  // }
  // End of what needs REVLib.

  // ---- Telemetry and live tuning -------------------------------------------------------------

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void telemetryTableHasTheDrive() {
    // build(Motor.SPARK_MAX);
    // drive.updateTelemetry();
    // NetworkTable table =
        // NetworkTableInstance.getDefault().getTable("Mechanisms").getSubTable(drive.getName());
    // assertEquals("MecanumDrive", table.getEntry(".type").getString(""));
    // assertTrue(table.containsKey("pose"));
    // assertTrue(table.containsKey("rotation"));
    // assertTrue(table.containsKey("gyro"));
    // assertTrue(table.getSubTable("wheels").containsKey("current"));
    // assertTrue(table.getSubTable("wheels").containsKey("desired"));
    // assertTrue(table.getSubTable("chassis").containsKey("current"));
    // // A motor's telemetry sits in the motors table of the first drive built with it; the tests
    // // share each layout's motors between drives.
    // NetworkTable mechanisms = NetworkTableInstance.getDefault().getTable("Mechanisms");
    // assertTrue(
        // mechanisms.getSubTables().stream()
            // .anyMatch(
                // name ->
                    // mechanisms
                        // .getSubTable(name)
                        // .getSubTable("motors")
                        // .containsSubTable(motors[0].getName())),
        // "the front left motor should publish in a drive's motors table");
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void maximumWheelVelocityIsPublished() {
    // build(Motor.SPARK_MAX);
    // MecanumDrive limited =
        // new MecanumDrive(
            // baseConfig(TelemetryVerbosity.LOW).withMaximumWheelSpeed(MetersPerSecond.of(4.2)));
    // limited.updateTelemetry();
    // NetworkTable table =
        // NetworkTableInstance.getDefault().getTable("Mechanisms").getSubTable(limited.getName());
    // assertEquals(4.2, table.getEntry("maxWheelVelocity").getDouble(-1), kTolerance);
    // MecanumDrive unlimited = new MecanumDrive(baseConfig(TelemetryVerbosity.LOW));
    // unlimited.updateTelemetry();
    // NetworkTable unlimitedTable =
        // NetworkTableInstance.getDefault().getTable("Mechanisms").getSubTable(unlimited.getName());
    // assertFalse(unlimitedTable.containsKey("maxWheelVelocity"));
  // }
  // End of what needs REVLib.

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void wheelTuningDrivesAtTheVelocityThenTheVoltage(Motor motor) {
    build(motor, TelemetryVerbosity.HIGH);
    NetworkTable tuning =
        NetworkTableInstance.getDefault().getTable("Tuning").getSubTable(drive.getName());
    tuning.getEntry("wheels/drive/enabled").setBoolean(true);
    tuning.getEntry("wheels/drive/velocity").setDouble(1);
    tuneFor(1.0);
    for (SmartMotorController smc : motors) {
      assertEquals(
          1,
          smc.getMeasurementVelocity().in(MetersPerSecond),
          0.15,
          smc.getName() + " follows the velocity setpoint");
    }
    // Spinning in place turns each wheel the way it does for a counterclockwise spin.
    tuning.getEntry("wheels/drive/inplace").setBoolean(true);
    tuneFor(1.0);
    assertTrue(drive.getRobotRelativeSpeed().omega > 0.5, "should spin counterclockwise in place");
    assertEquals(
        0, drive.getRobotRelativeSpeed().vx, 0.15, "should not drive forward while spinning");
    tuning.getEntry("wheels/drive/inplace").setBoolean(false);
    // A voltage, without the closed loop.
    tuning.getEntry("wheels/drive/voltage/setpoint").setDouble(4);
    tuning.getEntry("wheels/drive/voltage/enabled").setBoolean(true);
    tuneFor(0.6);
    for (SmartMotorController smc : motors) {
      assertEquals(
          4,
          smc.getVoltage().in(Volts),
          0.25,
          smc.getName() + " drive voltage");
    }
    // Back to the velocity setpoint with the closed loop.
    tuning.getEntry("wheels/drive/voltage/enabled").setBoolean(false);
    tuning.getEntry("wheels/drive/velocity").setDouble(0);
    tuneFor(1.0);
    for (SmartMotorController smc : motors) {
      assertEquals(
          0,
          smc.getMeasurementVelocity().in(MetersPerSecond),
          0.1,
          smc.getName() + " stops with its closed loop");
    }
    tuning.getEntry("wheels/drive/enabled").setBoolean(false);
    tuneFor(0.04);
  }

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // @Test
  // void autoAlignTurnsDriveTuningOff() {
    // build(Motor.SPARK_MAX, TelemetryVerbosity.HIGH);
    // NetworkTable tuning =
        // NetworkTableInstance.getDefault().getTable("Tuning").getSubTable(drive.getName());
    // tuning.getEntry("wheels/drive/enabled").setBoolean(true);
    // tuning.getEntry("autoalign/enabled").setBoolean(true);
    // tuneFor(0.04);
    // assertTrue(tuning.getEntry("autoalign/enabled").getBoolean(false), "auto-align stays on");
    // assertFalse(
        // tuning.getEntry("wheels/drive/enabled").getBoolean(true), "drive tuning is turned off");
    // tuning.getEntry("autoalign/enabled").setBoolean(false);
    // tuneFor(0.04);
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // /**
   // * The drive is thread safe: while one thread holds the drive's lock, simIterate() and updateTelemetry() from another
   // * thread, such as a Notifier stepping the simulation, wait for it.
   // */
  // @Test
  // void simIterateWaitsForTheDrivesLock() throws InterruptedException {
    // build(Motor.SPARK_MAX);
    // AtomicInteger steps = new AtomicInteger();
    // Thread simulation =
        // new Thread(
            // () -> {
              // drive.simIterate();
              // drive.updateTelemetry();
              // steps.incrementAndGet();
            // },
            // "Mecanum simulation");
    // synchronized (drive) {
      // simulation.start();
      // long deadline = System.nanoTime() + 2_000_000_000L;
      // while (simulation.getState() != Thread.State.BLOCKED && System.nanoTime() < deadline) {
        // Thread.sleep(1);
      // }
      // assertEquals(Thread.State.BLOCKED, simulation.getState(), "simIterate waits while another thread holds the drive's lock");
      // assertEquals(0, steps.get(), "nothing ran while the lock was held");
    // }
    // simulation.join(2000);
    // assertEquals(1, steps.get(), "simIterate and updateTelemetry run once the lock is released");
  // }
  // End of what needs REVLib.

  // Needs REVLib: uncomment with its 2027.1 beta vendordep.
  // /**
   // * The robot loop's updateTelemetry(), a vision thread's addVisionMeasurement(), and a Notifier stepping the
   // * simulation every millisecond, as a robot's simulation does, use the drive at the same time without ever locking
   // * up: the loop finishes in time, the Notifier and the vision thread keep running, and the JVM finds no deadlocked
   // * threads.
   // */
  // @Test
  // void concurrentUseNeverLocksUp() {
    // build(Motor.SPARK_MAX);
    // AtomicInteger simSteps = new AtomicInteger();
    // AtomicReference<Throwable> simError = new AtomicReference<>();
    // Notifier simulation =
        // new Notifier(
            // () -> {
              // try {
                // drive.simIterate();
                // simSteps.incrementAndGet();
              // } catch (Throwable t) {
                // simError.compareAndSet(null, t);
              // }
            // });
    // simulation.setName("Mecanum simulation");
    // // A camera pipeline on its own thread, adding a measurement as soon as each one is ready.
    // AtomicBoolean seeing = new AtomicBoolean(true);
    // AtomicInteger visionMeasurements = new AtomicInteger();
    // AtomicReference<Throwable> visionError = new AtomicReference<>();
    // Thread vision =
        // new Thread(
            // () -> {
              // try {
                // while (seeing.get()) {
                  // drive.addVisionMeasurement(drive.getPose(), Timer.getTimestamp());
                  // visionMeasurements.incrementAndGet();
                // }
              // } catch (Throwable t) {
                // visionError.compareAndSet(null, t);
              // }
            // },
            // "Vision");
    // ThreadMXBean threads = ManagementFactory.getThreadMXBean();
    // simulation.startPeriodic(0.001);
    // vision.start();
    // try {
      // assertTimeoutPreemptively(
          // Duration.ofSeconds(30),
          // () -> {
            // for (int i = 0; i < 500; i++) {
              // drive.updateTelemetry();
              // if (i % 100 < 50) {
                // drive.setRobotRelativeChassisSpeeds(new ChassisVelocities(1, 0.5, 1));
              // } else {
                // drive.driveCartesian(0.5, 0.25, 0.5);
              // }
              // drive.getPose();
              // drive.getWheelPositions();
              // drive.getWheelVelocities();
              // drive.getRobotRelativeSpeed();
              // if (i % 50 == 0) {
                // drive.resetOdometry(new Pose2d());
                // drive.zeroOdometryHeading();
                // drive.setVisionMeasurementStdDevs(VecBuilder.fill(0.5, 0.5, 0.5));
              // }
              // assertNull(threads.findDeadlockedThreads(), "no threads are deadlocked");
              // Thread.sleep(1);
            // }
          // },
          // "the robot loop locked up while the Notifier stepped the simulation");
    // } finally {
      // seeing.set(false);
      // simulation.stop();
      // simulation.close();
    // }
    // assertTimeoutPreemptively(Duration.ofSeconds(5), () -> vision.join(), "the vision thread locked up");
    // assertNull(simError.get(), () -> "the simulation step threw " + simError.get());
    // assertNull(visionError.get(), () -> "the vision thread threw " + visionError.get());
    // assertTrue(simSteps.get() > 0, "the Notifier stepped the simulation");
    // assertTrue(visionMeasurements.get() > 0, "the vision thread added measurements");
  // }
  // End of what needs REVLib.
}
