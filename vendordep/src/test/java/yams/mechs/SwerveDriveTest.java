// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.mechs;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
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
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
// import com.thrifty.canEncoder.CanEncoder; // Needs ThriftyLib
// import com.thrifty.nova.Nova; // Needs ThriftyLib
import java.lang.management.ManagementFactory;
import java.lang.management.ThreadMXBean;
import java.time.Duration;
import java.util.ArrayList;
import java.util.Arrays;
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
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.MathUtil;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.preferences.Preferences;
import org.wpilib.system.Notifier;
import org.wpilib.system.Timer;
import yams.commands2.config.SmartMotorControllerConfig;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;
import yams.core.exceptions.SwerveDriveConfigurationException;
import yams.core.gearing.GearBox;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.SwerveModuleConfig;
import yams.core.mechanisms.swerve.SwerveModule;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.YMotors;
import yams.core.motorcontrollers.local.A301Wrapper;
// import yams.core.motorcontrollers.local.NovaWrapper; // Needs ThriftyLib
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.motorcontrollers.remote.TalonFXSWrapper;
import yams.core.motorcontrollers.remote.TalonFXWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.DeviceCreator;
import yams.helpers.MockHardwareExtension;
import yams.helpers.TestWithScheduler;

/**
 * Four module swerve drive integration test, ported from the C++ SwerveDriveTest. Every drive reads
 * its attitude from a Pigeon2, and the tests that depend on the hardware run against each
 * {@link Layout}: a TalonFX and SPARK MAX drive both ways round, a Thrifty Nova drive, and drives
 * mixing SPARK MAX, SPARK Flex, TalonFXS, TalonFX and Nova motor controllers in differing
 * combinations.
 *
 * <p>In simulation the drive reads its heading from its own simulated gyro, so most tests cover how
 * {@link SwerveDrive} uses {@link SwerveDrive#getGyroRotation3d()}; {@link
 * #configReadsThePigeon2(Layout)} covers reading the configured Pigeon2.
 */
public class SwerveDriveTest {
  /** Module offset from the robot centre for a 24 in by 24 in square chassis. */
  private static final double kModuleOffsetInches = 12;

  private static final double kTolerance = 1e-6;

  /** Motor controllers a module's drive or azimuth motor can use. */
  enum Motor {
    SPARK_MAX,
    SPARK_FLEX,
    TALON_FXS,
    TALON_FX,
    // NOVA, // Needs ThriftyLib
    A301,
  }

  /**
   * Motor controllers of a drive's modules, in FL, FR, BL, BR order.
   *
   * @param name     Name shown in the test report.
   * @param drives   Drive motor controller of each module.
   * @param azimuths Azimuth motor controller of each module.
   */
  record Layout(String name, Motor[] drives, Motor[] azimuths) {
    static Layout uniform(String name, Motor drive, Motor azimuth) {
      return new Layout(
          name,
          new Motor[] {drive, drive, drive, drive},
          new Motor[] {azimuth, azimuth, azimuth, azimuth});
    }

    @Override
    public String toString() {
      return name;
    }
  }

  private static final Motor SMAX = Motor.SPARK_MAX;
  private static final Motor SFLEX = Motor.SPARK_FLEX;
  private static final Motor TFXS = Motor.TALON_FXS;
  private static final Motor TFX = Motor.TALON_FX;
  // private static final Motor NOVA = Motor.NOVA; // Needs ThriftyLib
  private static final Motor A301 = Motor.A301;

  /** TalonFX drive motors and SPARK MAX azimuth motors. */
  private static final Layout kTalonFXDriveSparkMaxAzimuth =
      Layout.uniform("Pigeon2, TalonFX drive, SPARK MAX azimuth", TFX, SMAX);

  static Stream<Layout> layouts() {
    return Arrays.stream(new Layout[] {
      kTalonFXDriveSparkMaxAzimuth,
      Layout.uniform("Pigeon2, SPARK MAX drive, TalonFX azimuth", SMAX, TFX),
      // Every motor controller as a drive and an azimuth, each module pairing two different ones.
      new Layout(
          "Pigeon2, mixed: SMAX/SFLEX, SFLEX/TFXS, TFXS/TFX, TFX/SMAX",
          new Motor[] {SMAX, SFLEX, TFXS, TFX},
          new Motor[] {SFLEX, TFXS, TFX, SMAX}),
      // The same pairs the other way round.
      new Layout(
          "Pigeon2, mixed: SFLEX/SMAX, TFXS/SFLEX, TFX/TFXS, SMAX/TFX",
          new Motor[] {SFLEX, TFXS, TFX, SMAX},
          new Motor[] {SMAX, SFLEX, TFXS, TFX}),
      // Each module one motor controller for both, every module a different one.
      new Layout(
          "Pigeon2, mixed: SMAX/SMAX, SFLEX/SFLEX, TFXS/TFXS, TFX/TFX",
          new Motor[] {SMAX, SFLEX, TFXS, TFX},
          new Motor[] {SMAX, SFLEX, TFXS, TFX}),
      // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
      // Layout.uniform("Pigeon2, Nova drive, Nova azimuth", NOVA, NOVA),
      // // A Nova paired with every other motor controller, as the drive and as the azimuth.
      // new Layout(
          // "Pigeon2, mixed: NOVA/SMAX, SFLEX/NOVA, NOVA/TFXS, TFX/NOVA",
          // new Motor[] {NOVA, SFLEX, NOVA, TFX},
          // new Motor[] {SMAX, NOVA, TFXS, NOVA}),
      // End of what needs ThriftyLib.
      Layout.uniform("Pigeon2, A301 drive, A301 azimuth", A301, A301),
      // An A301 azimuth paired with every other motor controller's drive. An A301 drive has a
      // tenth of the others' power, so it drives only beside other A301s: next to them it would
      // speed up more slowly, and the robot would drift.
      new Layout(
          "Pigeon2, mixed: SMAX/A301, SFLEX/A301, TFXS/A301, TFX/A301",
          new Motor[] {SMAX, SFLEX, TFXS, TFX},
          new Motor[] {A301, A301, A301, A301}),
    });
  }

  /** Subsystem that runs the drive's telemetry and simulation, like a robot's swerve subsystem. */
  private static class SwerveTestSubsystem extends SubsystemBase {
    SwerveDrive drive;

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

  /** Counter giving each drive its own telemetry names, so its tunables are not published twice. */
  private static int driveCount = 0;

  /**
   * A layout's devices and modules. Phoenix keeps simulating every CTRE device a run creates, even
   * after it is closed, and with a new set for every test the simulated CAN bus fills until Talon
   * data arrives late and the modules fall behind. So, like the C++ test, each layout's hardware is
   * created once for the whole class, and only the {@link SwerveDrive} is rebuilt per test.
   */
  private static final class Hardware {
    final SwerveTestSubsystem subsystem = new SwerveTestSubsystem();
    final Pigeon2 pigeon = DeviceCreator.createPigeon2();
    final List<SmartMotorController> motorControllers = new ArrayList<>();
    final SwerveModule[] modules;

    Hardware(Layout layout) {
      final String prefix = "L" + HARDWARE.size();
      modules =
          new SwerveModule[] {
            createModule(
                this,
                prefix + "FL",
                layout.drives()[0],
                layout.azimuths()[0],
                kModuleOffsetInches,
                kModuleOffsetInches),
            createModule(
                this,
                prefix + "FR",
                layout.drives()[1],
                layout.azimuths()[1],
                kModuleOffsetInches,
                -kModuleOffsetInches),
            createModule(
                this,
                prefix + "BL",
                layout.drives()[2],
                layout.azimuths()[2],
                -kModuleOffsetInches,
                kModuleOffsetInches),
            createModule(
                this,
                prefix + "BR",
                layout.drives()[3],
                layout.azimuths()[3],
                -kModuleOffsetInches,
                -kModuleOffsetInches)
          };
    }

    void close() {
      CommandScheduler.getInstance().unregisterSubsystem(subsystem);
      for (SmartMotorController smc : motorControllers) {
        smc.close();
        DeviceCreator.silence(smc);
        switch (smc.getMotorController()) {
          case SparkMax spark -> spark.close();
          case SparkFlex spark -> spark.close();
          case TalonFXS talon -> talon.close();
          case TalonFX talon -> talon.close();
          // case Nova nova -> nova.close(); // Needs ThriftyLib
          case com.revrobotics.spark.A301 a301 -> a301.close();
          default -> {}
        }
        smc.getConfig().getExternalEncoder().ifPresent(encoder -> {
          // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
          // if (encoder instanceof CanEncoder canEncoder) {
            // canEncoder.close();
          // }
          // End of what needs ThriftyLib.
        });
      }
      DeviceCreator.silence(pigeon);
      pigeon.close();
    }
  }

  /** Each layout's hardware, by layout name, created the first time a test uses the layout. */
  private static final Map<String, Hardware> HARDWARE = new LinkedHashMap<>();

  private SwerveTestSubsystem subsystem;
  private Pigeon2 pigeon;
  private SwerveModule[] modules;
  private SwerveDrive drive;

  /**
   * The motor each motor controller drives: a NEO, NEO Vortex, NEO on a TalonFXS, Kraken X60, NEO
   * on a Nova, or the A301's own motor.
   */
  private static DCMotor dcMotor(Motor motor) {
    return switch (motor) {
      case SPARK_MAX, TALON_FXS -> DCMotor.getNeo(1);
      // case NOVA -> DCMotor.getNeo(1); // Needs ThriftyLib
      case SPARK_FLEX -> DCMotor.getNeoVortex(1);
      case TALON_FX -> DCMotor.getKrakenX60(1);
      case A301 -> YMotors.getA301(1);
    };
  }

  private static SmartMotorController createMotor(
      Hardware hardware, Motor motor, SmartMotorControllerConfig config) {
    final SmartMotorController smc =
        switch (motor) {
          case SPARK_MAX ->
              new SparkWrapper(DeviceCreator.createSparkMax(), dcMotor(motor), config);
          case SPARK_FLEX ->
              new SparkWrapper(DeviceCreator.createSparkFlex(), dcMotor(motor), config);
          case A301 -> new A301Wrapper(DeviceCreator.createA301(), DeviceCreator.withoutCurrentLimits(config));
          case TALON_FXS ->
              new TalonFXSWrapper(DeviceCreator.createTalonFXS(), dcMotor(motor), config);
          case TALON_FX ->
              new TalonFXWrapper(DeviceCreator.createTalonFX(), dcMotor(motor), config);
          // case NOVA -> new NovaWrapper(DeviceCreator.createNova(), dcMotor(motor), DeviceCreator.withNovaProfile(config, true)); // Needs ThriftyLib
        };
    hardware.motorControllers.add(smc);
    return smc;
  }

  /** Drive gear reduction. */
  private static final double kDriveReduction = 6.75;

  /** Azimuth gear reduction. */
  private static final double kAzimuthReduction = 12.8;

  /**
   * Gearing of an A301 module: its motor is too small for the module's reductions alone, so it has
   * the 3:1 gearbox ahead of the drive reduction and the 13.5:1 gearbox ahead of the azimuth's,
   * fast enough for the drive's speeds and the azimuth's turns.
   */
  private static final double kA301DriveGearbox = 3;

  private static final double kA301AzimuthGearbox = 13.5;

  /**
   * Drive kP, volts per wheel rotation per second of error. An A301 drive makes a tenth of the
   * others' torque per volt at the wheel, so it is tuned ten times higher.
   */
  private static double driveKP(Motor motor) {
    return motor == A301 ? 4 : 0.4;
  }

  /**
   * Azimuth gains scale, as a multiple of the others'. An A301 azimuth makes 0.4 times the others'
   * torque per volt, so its gains are 2.5 times higher.
   */
  private static double azimuthGainScale(Motor motor) {
    return motor == A301 ? 2.5 : 1;
  }

  /** Motor rotations per wheel rotation. */
  private static double driveReduction(Motor motor) {
    return motor == A301 ? kA301DriveGearbox * kDriveReduction : kDriveReduction;
  }

  /** Motor rotations per azimuth rotation. */
  private static double azimuthReduction(Motor motor) {
    return motor == A301 ? kA301AzimuthGearbox * kAzimuthReduction : kAzimuthReduction;
  }

  /**
   * Drive velocity feedforward, volts per wheel rotation per second: 12 V over the motor's free
   * speed at the wheel. kV is a property of the motor; the PID gains below are the same on every
   * motor controller, as a team switching vendors would leave them.
   */
  private static double driveKV(Motor motor) {
    return 12.0 / (dcMotor(motor).freeSpeed / (2 * Math.PI) / driveReduction(motor));
  }

  private static SwerveModule createModule(
      Hardware hardware,
      String name,
      Motor driveMotor,
      Motor azimuthMotor,
      double frontInches,
      double leftInches) {
    SmartMotorControllerConfig driveCfg =
        new SmartMotorControllerConfig(hardware.subsystem)
            .withWheelDiameter(Inches.of(4))
            .withClosedLoopController(driveKP(driveMotor), 0, 0)
            .withFeedforward(new SimpleMotorFeedforward(0, driveKV(driveMotor)))
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(driveReduction(driveMotor))))
            .withStatorCurrentLimit(Amps.of(40))
            .withTelemetry(name + "Drive", TelemetryVerbosity.LOW);
    SmartMotorControllerConfig azimuthCfg =
        new SmartMotorControllerConfig(hardware.subsystem)
            .withClosedLoopController(
                50 * azimuthGainScale(azimuthMotor), 0, 0.5 * azimuthGainScale(azimuthMotor))
            .withContinuousWrapping(Radians.of(-Math.PI), Radians.of(Math.PI))
            .withGearing(new MechanismGearing(GearBox.fromReductionStages(azimuthReduction(azimuthMotor))))
            .withStatorCurrentLimit(Amps.of(40))
            .withTelemetry(name + "Azimuth", TelemetryVerbosity.LOW);
    // Needs ThriftyLib: uncomment with its 2027.1 beta vendordep.
    // if (azimuthMotor == Motor.NOVA) {
      // // A Nova wraps only over [0, 1) rotations of an absolute encoder on the mechanism, here a
      // // Thrifty CAN QuadratureEncoder on the azimuth.
      // azimuthCfg
          // .withExternalEncoder(DeviceCreator.createCanEncoder())
          // .withUseExternalFeedbackEncoder(true)
          // .withContinuousWrapping(Rotations.of(0), Rotations.of(1));
    // }
    // End of what needs ThriftyLib.
    SwerveModuleConfig moduleCfg =
        new SwerveModuleConfig(
                createMotor(hardware, driveMotor, driveCfg),
                createMotor(hardware, azimuthMotor, azimuthCfg))
            .withAbsoluteEncoder(() -> Degrees.of(0))
            .withLocation(new Translation2d(Inches.of(frontInches), Inches.of(leftInches)))
            .withOptimization(true)
            .withCosineCompensation(true)
            .withTelemetry(name, TelemetryVerbosity.LOW);
    return new SwerveModule(moduleCfg);
  }

  /** A drive config for the layout's modules and Pigeon2, with no translation or rotation controller. */
  private SwerveDriveConfig baseConfig() {
    return baseConfig(TelemetryVerbosity.LOW);
  }

  /** A drive config for the layout's modules and Pigeon2, with telemetry at a verbosity. */
  private SwerveDriveConfig baseConfig(TelemetryVerbosity verbosity) {
    driveCount++;
    return new SwerveDriveConfig(subsystem, modules)
        // Phoenix's simulated Pigeon2 does not fill in its quaternion, which getRotation3d() reads,
        // so read the attitude from its roll, pitch and yaw.
        .withGyro(
            () ->
                new Rotation3d(
                    pigeon.getRoll().getValue(),
                    pigeon.getPitch().getValue(),
                    pigeon.getYaw().getValue()))
        .withStartingPose(new Pose2d())
        .withMaximumChassisSpeed(MetersPerSecond.of(4.5), DegreesPerSecond.of(540))
        .withTelemetry("SwerveDriveTest" + driveCount, verbosity);
  }

  /** Build a drive, with translation and rotation controllers, on the layout's hardware. */
  private void build(Layout layout) {
    build(layout, TelemetryVerbosity.LOW);
  }

  /**
   * Build a drive with live tuning, with translation and rotation controllers, on the layout's
   * hardware.
   *
   * @return The drive's tuning table.
   */
  private NetworkTable buildForTuning(Layout layout) {
    build(layout, TelemetryVerbosity.HIGH);
    return NetworkTableInstance.getDefault().getTable("Tuning").getSubTable(drive.getName());
  }

  /** Apply the drive's tuning values every loop, as the tuning command does. */
  private void tuneFor(double seconds) {
    for (int i = 0; i < Math.round(seconds / 0.02); i++) {
      drive.applyTuningValues();
      runFor(0.02);
    }
  }

  /** Build a drive, with translation and rotation controllers, on the layout's hardware. */
  private void build(Layout layout, TelemetryVerbosity verbosity) {
    final Hardware hardware = HARDWARE.computeIfAbsent(layout.name(), name -> new Hardware(layout));
    subsystem = hardware.subsystem;
    pigeon = hardware.pigeon;
    modules = hardware.modules;
    drive =
        new SwerveDrive(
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

  @BeforeEach
  void setUp() {
    MockHardwareExtension.beforeAll();
    TestWithScheduler.schedulerStart();
    TestWithScheduler.schedulerClear();
  }

  @AfterEach
  void tearDown(org.junit.jupiter.api.TestInfo info) {
    // Temporary: what each SPARK is doing at the end of the test.
    if (drive != null) {
      final StringBuilder out = new StringBuilder("SPARKSTATE " + info.getTestMethod().get().getName() + " " + info.getDisplayName()
          + " enabled " + org.wpilib.driverstation.RobotState.isEnabled() + " t " + Timer.getTimestamp());
      for (SwerveModule module : modules) {
        for (SmartMotorController smc : new SmartMotorController[] {module.getDriveMotorController(), module.getAzimuthMotorController()}) {
          if (smc.getMotorController() instanceof com.revrobotics.spark.SparkBase s) {
            final var sim = smc.getSimSupplier().orElseThrow();
            try { out.append(String.format("%n  SPARKSTATE id %d set %.3f %s out %.3f bus %.2f temp %.0f amps %.1f faults %x sticky %x warn %x err %s pos %.3f sim %.3f vel %.1f",
                s.getDeviceId(), s.getClosedLoopController().getSetpoint().get(), s.getClosedLoopController().getControlType(),
                s.getAppliedOutput().get(), s.getBusVoltage().get(), s.getMotorTemperature().get(), s.getOutputCurrent().get(),
                s.getFaults().get().rawBits, s.getStickyFaults().get().rawBits, s.getWarnings().get().rawBits, s.getLastError(),
                smc.getMechanismPosition().in(Rotations), sim.getMechanismPosition().in(Rotations), s.getEncoder().getVelocity().get())); } catch (RuntimeException e) { out.append(" " + e); }
          }
        }
      }
      System.out.println(out);
    }
    TestWithScheduler.schedulerClear();
    if (drive != null) {
      // The hardware is shared with the next test: bring the wheels to a stop first.
      drive.setRobotRelativeChassisSpeeds(new ChassisVelocities());
      runFor(0.3);
      subsystem.drive = null;
    }
    MockHardwareExtension.afterAll();
    Preferences.removeAll();
  }

  @AfterAll
  static void closeHardware() {
    HARDWARE.values().forEach(Hardware::close);
    HARDWARE.clear();
  }

  /** The drive's heading from its gyro, in degrees. */
  private double gyroHeadingDegrees() {
    return Math.toDegrees(drive.getGyroRotation3d().getZ());
  }

  // ---- Every layout --------------------------------------------------------------------------

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void telemetryAndSimRunWithoutCrash(Layout layout) {
    build(layout);
    assertDoesNotThrow(() -> runFor(0.5));
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void configReadsThePigeon2(Layout layout) throws InterruptedException {
    build(layout);
    // The Pigeon2 simulation publishes its attitude in real time: wait for it to arrive.
    pigeon.getSimState().setRawYaw(Degrees.of(30));
    pigeon.getSimState().setPitch(Degrees.of(5));
    Rotation3d attitude = drive.getConfig().getGyroRotation3d();
    for (int attempt = 0;
        attempt < 100 && Math.abs(Math.toDegrees(attitude.getZ()) - 30) > 0.5;
        attempt++) {
      Thread.sleep(20);
      attitude = drive.getConfig().getGyroRotation3d();
    }
    assertEquals(30, Math.toDegrees(attitude.getZ()), 0.5, "yaw from the Pigeon2");
    assertEquals(5, Math.toDegrees(attitude.getY()), 0.5, "pitch from the Pigeon2");
  }

  /**
   * How far the modules are from moving as one rigid body: the chassis motion that best fits their
   * measured states is found with the kinematics, and this is the largest difference, as a velocity
   * vector, between a module's measured state and the state that motion gives it. Modules fighting
   * each other cannot all fit one motion, so this is large; a drive that drifts still fits one.
   */
  private double moduleDisagreement() {
    final SwerveModuleVelocity[] measured = drive.getModuleStates();
    final var kinematics = drive.getKinematics();
    final SwerveModuleVelocity[] rigid =
        kinematics.toSwerveModuleVelocities(kinematics.toChassisVelocities(measured));
    double worst = 0;
    for (int i = 0; i < measured.length; i++) {
      final Translation2d measuredVector =
          new Translation2d(measured[i].velocity, measured[i].angle);
      final Translation2d rigidVector = new Translation2d(rigid[i].velocity, rigid[i].angle);
      worst = Math.max(worst, measuredVector.getDistance(rigidVector));
    }
    return worst;
  }

  /**
   * What a drive did once its modules had turned to their first states.
   *
   * @param disagreement Worst {@link #moduleDisagreement()} after settling, in meters per second.
   * @param settledPose  Pose when the modules had settled.
   * @param pose         Pose at the end.
   * @param speed        Measured robot relative speed at the end.
   */
  private record DriveResult(
      double disagreement, Pose2d settledPose, Pose2d pose, ChassisVelocities speed) {}

  /** Seconds the modules get to turn to their first states before they are checked. */
  private static final double kSettleSeconds = 0.75;

  /** Drive with the given speeds for {@code seconds}, checking the modules after they settle. */
  private DriveResult drive(java.util.function.Supplier<ChassisVelocities> speeds, double seconds) {
    TestWithScheduler.schedule(drive.drive(speeds));
    final int settleLoops = (int) Math.round(kSettleSeconds / 0.02);
    final AtomicInteger loop = new AtomicInteger();
    final double[] worst = {0};
    final Pose2d[] settledPose = {null};
    TestWithScheduler.cycle(
        Seconds.of(seconds),
        () -> {
          try {
            Thread.sleep(20);
          } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
          }
          final int current = loop.incrementAndGet();
          if (current == settleLoops) {
            settledPose[0] = drive.getPose();
          } else if (current > settleLoops) {
            worst[0] = Math.max(worst[0], moduleDisagreement());
          }
        });
    return new DriveResult(
        worst[0], settledPose[0], drive.getPose(), drive.getRobotRelativeSpeed());
  }

  /** Largest velocity, in meters per second, a module may be off from the drive's rigid motion. */
  private static final double kMaxDisagreement = 0.25;

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void drivesForward(Layout layout) {
    build(layout);
    final DriveResult result = drive(() -> new ChassisVelocities(1, 0, 0), 2);
    System.out.printf("%s forward: %s%n", layout, result);
    assertTrue(result.pose().getX() > 1, "should drive forward, but is at " + result.pose());
    assertEquals(0, result.pose().getY(), 0.1, "should not drive sideways");
    assertEquals(0, result.pose().getRotation().getDegrees(), 5, "should not turn");
    assertEquals(1, result.speed().vx, 0.2, "should be driving forward at the commanded speed");
    assertTrue(
        result.disagreement() < kMaxDisagreement,
        "modules should not fight, but were " + result.disagreement() + " m/s apart");
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void spinsInPlace(Layout layout) {
    build(layout);
    final DriveResult result = drive(() -> new ChassisVelocities(0, 0, 2), 2);
    System.out.printf("%s spin: %s%n", layout, result);
    final double movedSinceSettling =
        result.pose().getTranslation().getDistance(result.settledPose().getTranslation());
    final double turnedSinceSettling =
        result.pose().getRotation().minus(result.settledPose().getRotation()).getDegrees();
    assertEquals(
        2, result.speed().omega, 0.4, "should be spinning counterclockwise at the commanded speed");
    assertTrue(
        movedSinceSettling < 0.1, "should spin in place, but moved " + movedSinceSettling + " m");
    assertTrue(
        Math.abs(turnedSinceSettling) > 20,
        "should have kept turning, but turned " + turnedSinceSettling + " degrees");
    assertTrue(
        result.disagreement() < kMaxDisagreement,
        "modules should not fight, but were " + result.disagreement() + " m/s apart");
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void translatesWhileSpinning(Layout layout) {
    build(layout);
    // Field relative toward +X while spinning: some drift off +X is expected, fighting is not.
    final DriveResult result =
        drive(
            () ->
                new ChassisVelocities(1, 0, 2)
                    .toRobotRelative(drive.getGyroRotation3d().toRotation2d()),
            2);
    System.out.printf("%s translate while spinning: %s%n", layout, result);
    final Translation2d travel =
        result.pose().getTranslation().minus(result.settledPose().getTranslation());
    assertTrue(
        travel.getX() > 0.5, "should translate toward +X while spinning, but went " + travel);
    assertEquals(
        2, result.speed().omega, 0.4, "should be spinning counterclockwise at the commanded speed");
    assertEquals(
        1,
        Math.hypot(result.speed().vx, result.speed().vy),
        0.3,
        "should be translating at the commanded speed");
    assertTrue(
        result.disagreement() < kMaxDisagreement,
        "modules should not fight, but were " + result.disagreement() + " m/s apart");
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  @SuppressWarnings("deprecation") // zeroGyro is deprecated, and still tested until it is removed.
  void resetOdometryLeavesTheGyro(Layout layout) {
    build(layout);
    // Field relative driving and heading control use the odometry rotation, so resetting odometry
    // only resets the pose; the gyro keeps reading what it did. zeroOdometryHeading, and zeroGyro,
    // reset the pose's heading to 0 degrees.
    double gyroBefore = gyroHeadingDegrees();
    drive.resetOdometry(new Pose2d(1, 2, Rotation2d.fromDegrees(90)));
    assertEquals(gyroBefore, gyroHeadingDegrees(), 0.1);
    assertEquals(90, drive.getPose().getRotation().getDegrees(), 0.1);
    assertEquals(90, drive.getRotation().getDegrees(), 0.1);

    drive.zeroOdometryHeading();
    assertEquals(gyroBefore, gyroHeadingDegrees(), 0.1);
    assertEquals(0, drive.getRotation().getDegrees(), 0.1);
    assertEquals(1, drive.getPose().getX(), 0.01);

    // zeroGyro is the same.
    drive.resetOdometry(new Pose2d(1, 2, Rotation2d.fromDegrees(45)));
    drive.zeroGyro();
    assertEquals(gyroBefore, gyroHeadingDegrees(), 0.1);
    assertEquals(0, drive.getRotation().getDegrees(), 0.1);
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void lockPoseSetsXPattern(Layout layout) {
    build(layout);
    drive.lockPose();
    ChassisVelocities desired = drive.getDesiredChassisSpeeds();
    assertEquals(0, desired.vx, 1e-9);
    assertEquals(0, desired.vy, 1e-9);
    assertEquals(0, desired.omega, 1e-9);

    runFor(1);
    for (SwerveModule module : drive.getModules()) {
      double expected =
          module.getConfig().getLocation().orElseThrow().getAngle().orElseThrow().getDegrees();
      double actual = module.getState().angle.getDegrees();
      // Module optimization may reverse the wheel, so angles half a rotation apart are equivalent.
      double error = Math.IEEEremainder(actual - expected, 180);
      assertEquals(
          0, error, 10, module.getName() + " at " + actual + " should turn toward " + expected);
    }
  }

  // ---- One layout: these do not depend on the motor controllers --------------------------------

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void driveVoltageTuningDrivesTheWheelsWithoutTheirClosedLoop(Layout layout) {
    NetworkTable tuning = buildForTuning(layout);
    tuning.getEntry("modules/drive/enabled").setBoolean(true);
    tuning.getEntry("modules/drive/voltage/setpoint").setDouble(4);
    tuning.getEntry("modules/drive/voltage/enabled").setBoolean(true);
    // The wheels start wherever the last test on this hardware left them, and point forward without
    // optimization, so give them time to turn as far as half a turn.
    tuneFor(1.2);
    // A closed loop run on the SystemCore, as on a Nova, is stopped so it does not replace the
    // voltage.
    for (SwerveModule module : modules) {
      assertEquals(4, module.getDriveMotorController().getVoltage().in(Volts), 0.25, module.getName() + " drive voltage");
      assertTrue(module.getState().velocity > 0.5, module.getName() + " drives forward at 4 V");
      assertEquals(0, module.getState().angle.getDegrees(), 5, module.getName() + " points forward");
    }

    // Back to the velocity setpoint, 0, with the closed loop.
    tuning.getEntry("modules/drive/voltage/enabled").setBoolean(false);
    tuneFor(1.0);
    for (SwerveModule module : modules) {
      assertEquals(0, module.getState().velocity, 0.1, module.getName() + " stops with its closed loop");
    }
    // And follows a velocity setpoint again.
    tuning.getEntry("modules/drive/velocity").setDouble(1);
    tuneFor(1.0);
    for (SwerveModule module : modules) {
      assertEquals(1, module.getState().velocity, 0.15, module.getName() + " follows the velocity setpoint after the voltage");
    }
    tuning.getEntry("modules/drive/velocity").setDouble(0);
    tuneFor(0.5);
    tuning.getEntry("modules/drive/enabled").setBoolean(false);
  }

  /**
   * Drive tuning drives a speed at or below the modules' 0.1 m/s velocity deadband, such as the
   * generator's 0.1 m/s preset, instead of holding the wheels at zero, from rest and from 1 m/s, and
   * at the full speed once each wheel points forward, not one cosine compensation scaled down while
   * it was still turning. Driving the chassis still stops a wheel asked for less than the deadband.
   */
  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void driveTuningDrivesSpeedsInsideTheVelocityDeadband(Layout layout) {
    NetworkTable tuning = buildForTuning(layout);
    tuning.getEntry("modules/drive/enabled").setBoolean(true);
    tuning.getEntry("modules/drive/velocity").setDouble(0.1);
    tuneFor(1.0);
    for (SwerveModule module : modules) {
      // Along the robot's forward axis, so a wheel optimization turned around counts the same.
      assertEquals(0.1, module.getState().velocity * module.getState().angle.getCos(), 0.02, module.getName() + " drives 0.1 m/s from rest");
    }
    tuning.getEntry("modules/drive/velocity").setDouble(1);
    tuneFor(1.0);
    tuning.getEntry("modules/drive/velocity").setDouble(0.1);
    tuneFor(1.0);
    for (SwerveModule module : modules) {
      assertEquals(0.1, module.getState().velocity * module.getState().angle.getCos(), 0.02, module.getName() + " drives 0.1 m/s from 1 m/s");
    }
    tuning.getEntry("modules/drive/velocity").setDouble(0);
    tuneFor(0.5);
    tuning.getEntry("modules/drive/enabled").setBoolean(false);
    tuneFor(0.1);

    // Outside tuning, the deadband still holds a wheel asked for less than 0.1 m/s.
    var slow = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      slow[i] = new SwerveModuleVelocity(0.05, Rotation2d.ZERO);
    }
    drive.setSwerveModuleStates(slow);
    for (SwerveModuleVelocity state : drive.getDesiredModuleStates()) {
      assertEquals(0, state.velocity, 1e-9, "the deadband holds a wheel asked for 0.05 m/s");
    }

    // Optimization may have turned a wheel around: leave every wheel pointing forward for the next
    // test on this hardware.
    for (SwerveModule module : modules) {
      module.getAzimuthMotorController().setPosition(Degrees.of(0));
    }
    runFor(1.0);
  }

  /**
   * Azimuth tuning turns every wheel to exactly the typed angle. From 100 degrees, -100 is 160
   * degrees away and its opposite, 80, only 20: optimization would turn the wheel to 80 and reverse
   * the drive, but a tuning step has to go where it was told.
   */
  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void azimuthTuningTurnsToExactlyTheTypedAngle(Layout layout) {
    NetworkTable tuning = buildForTuning(layout);
    tuning.getEntry("modules/azimuth/enabled").setBoolean(true);
    for (double angle : new double[] {100, -100}) {
      tuning.getEntry("modules/azimuth/angle").setDouble(angle);
      tuneFor(1.2);
      for (SwerveModule module : modules) {
        double actual = module.getState().angle.getDegrees();
        assertEquals(0, Math.IEEEremainder(actual - angle, 360), 5, module.getName() + " at " + actual + " should be at " + angle);
        assertEquals(0, module.getState().velocity, 0.05, module.getName() + " should not drive");
      }
    }
    tuning.getEntry("modules/azimuth/enabled").setBoolean(false);
    tuneFor(0.1);
    // Leave every wheel pointing forward for the next test on this hardware.
    for (SwerveModule module : modules) {
      module.getAzimuthMotorController().setPosition(Degrees.of(0));
    }
    runFor(1.0);
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void azimuthVoltageTuningTurnsTheWheelsWithoutTheirClosedLoop(Layout layout) {
    NetworkTable tuning = buildForTuning(layout);
    tuning.getEntry("modules/azimuth/enabled").setBoolean(true);
    tuning.getEntry("modules/azimuth/voltage/setpoint").setDouble(1);
    tuning.getEntry("modules/azimuth/voltage/enabled").setBoolean(true);
    tuneFor(0.4);
    for (SwerveModule module : modules) {
      assertEquals(1, module.getAzimuthMotorController().getVoltage().in(Volts), 0.25, module.getName() + " azimuth voltage");
      assertTrue(Math.abs(module.getState().azimuthVelocity.in(DegreesPerSecond)) > 10, module.getName() + " turns at 1 V");
    }

    // Turning the voltage off stops it and holds the wheels where they are.
    tuning.getEntry("modules/azimuth/voltage/enabled").setBoolean(false);
    tuning.getEntry("modules/azimuth/enabled").setBoolean(false);
    tuneFor(0.5);
    double[] stopped = new double[modules.length];
    for (int i = 0; i < modules.length; i++) {
      stopped[i] = modules[i].getState().angle.getDegrees();
    }
    runFor(0.5);
    for (int i = 0; i < modules.length; i++) {
      assertEquals(stopped[i], modules[i].getState().angle.getDegrees(), 2, modules[i].getName() + " is held where it stopped");
    }
  }

  /**
   * The drive is thread safe: while one thread holds the drive's lock, simIterate() and updateTelemetry() from another
   * thread, such as a Notifier stepping the simulation, wait for it.
   */
  @Test
  void simIterateWaitsForTheDrivesLock() throws InterruptedException {
    build(kTalonFXDriveSparkMaxAzimuth);
    AtomicInteger steps = new AtomicInteger();
    Thread simulation =
        new Thread(
            () -> {
              drive.simIterate();
              drive.updateTelemetry();
              steps.incrementAndGet();
            },
            "Swerve simulation");
    synchronized (drive) {
      simulation.start();
      long deadline = System.nanoTime() + 2_000_000_000L;
      while (simulation.getState() != Thread.State.BLOCKED && System.nanoTime() < deadline) {
        Thread.sleep(1);
      }
      assertEquals(Thread.State.BLOCKED, simulation.getState(), "simIterate waits while another thread holds the drive's lock");
      assertEquals(0, steps.get(), "nothing ran while the lock was held");
    }
    simulation.join(2000);
    assertEquals(1, steps.get(), "simIterate and updateTelemetry run once the lock is released");
  }

  /**
   * The robot loop's updateTelemetry(), a vision thread's addVisionMeasurement(), and a Notifier stepping the
   * simulation every millisecond, as a robot's simulation does, use the drive at the same time without ever locking
   * up: the loop finishes in time, the Notifier and the vision thread keep running, and the JVM finds no deadlocked
   * threads.
   */
  @Test
  void concurrentUseNeverLocksUp() {
    build(kTalonFXDriveSparkMaxAzimuth);
    AtomicInteger simSteps = new AtomicInteger();
    AtomicReference<Throwable> simError = new AtomicReference<>();
    Notifier simulation =
        new Notifier(
            () -> {
              try {
                drive.simIterate();
                simSteps.incrementAndGet();
              } catch (Throwable t) {
                simError.compareAndSet(null, t);
              }
            });
    simulation.setName("Swerve simulation");
    // A camera pipeline on its own thread, adding a measurement as soon as each one is ready.
    AtomicBoolean seeing = new AtomicBoolean(true);
    AtomicInteger visionMeasurements = new AtomicInteger();
    AtomicReference<Throwable> visionError = new AtomicReference<>();
    Thread vision =
        new Thread(
            () -> {
              try {
                while (seeing.get()) {
                  drive.addVisionMeasurement(drive.getPose(), Timer.getTimestamp());
                  visionMeasurements.incrementAndGet();
                }
              } catch (Throwable t) {
                visionError.compareAndSet(null, t);
              }
            },
            "Vision");
    ThreadMXBean threads = ManagementFactory.getThreadMXBean();
    simulation.startPeriodic(0.001);
    vision.start();
    try {
      assertTimeoutPreemptively(
          Duration.ofSeconds(30),
          () -> {
            for (int i = 0; i < 500; i++) {
              drive.updateTelemetry();
              drive.setRobotRelativeChassisSpeeds(new ChassisVelocities(1, 0.5, 1));
              drive.getPose();
              drive.getModuleStates();
              drive.getModulePositions();
              drive.getRobotRelativeSpeed();
              if (i % 50 == 0) {
                drive.resetOdometry(new Pose2d());
                drive.zeroOdometryHeading();
                drive.lockPose();
              }
              assertNull(threads.findDeadlockedThreads(), "no threads are deadlocked");
              Thread.sleep(1);
            }
          },
          "the robot loop locked up while the Notifier stepped the simulation");
    } finally {
      seeing.set(false);
      simulation.stop();
      simulation.close();
    }
    assertTimeoutPreemptively(Duration.ofSeconds(5), () -> vision.join(), "the vision thread locked up");
    assertNull(simError.get(), () -> "the simulation step threw " + simError.get());
    assertNull(visionError.get(), () -> "the vision thread threw " + visionError.get());
    assertTrue(simSteps.get() > 0, "the Notifier stepped the simulation");
    assertTrue(visionMeasurements.get() > 0, "the vision thread added measurements");
  }

  @Test
  void onlyTheHighestTuningModeStaysOn() {
    NetworkTable tuning = buildForTuning(kTalonFXDriveSparkMaxAzimuth);
    // Drive tuning outranks azimuth tuning, so azimuth tuning is turned back off.
    tuning.getEntry("modules/drive/enabled").setBoolean(true);
    tuning.getEntry("modules/azimuth/enabled").setBoolean(true);
    tuneFor(0.04);
    assertTrue(tuning.getEntry("modules/drive/enabled").getBoolean(false), "drive tuning stays on");
    assertFalse(tuning.getEntry("modules/azimuth/enabled").getBoolean(true), "azimuth tuning is turned off");
    // Auto-align outranks both.
    tuning.getEntry("modules/azimuth/enabled").setBoolean(true);
    tuning.getEntry("autoalign/enabled").setBoolean(true);
    tuneFor(0.04);
    assertTrue(tuning.getEntry("autoalign/enabled").getBoolean(false), "auto-align stays on");
    assertFalse(tuning.getEntry("modules/drive/enabled").getBoolean(true), "drive tuning is turned off");
    assertFalse(tuning.getEntry("modules/azimuth/enabled").getBoolean(true), "azimuth tuning is turned off");
    tuning.getEntry("autoalign/enabled").setBoolean(false);
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void closedLoopPeriodIsWhereTheClosedLoopRuns(Layout layout) {
    build(layout);
    for (int i = 0; i < modules.length; i++) {
      // A Nova's and an A301's closed loops run on the SystemCore, every other one on the motor
      // controller.
      double expected = layout.drives()[i].name().equals("NOVA") || layout.drives()[i] == A301 ? 0.02 : 0.001;
      assertEquals(expected, modules[i].getDriveMotorController().getClosedLoopControllerPeriod().in(Seconds), 1e-9, modules[i].getName() + " drive period");
    }
  }

  @ParameterizedTest(name = "{0}")
  @MethodSource("layouts")
  void velocityMeasurementDelayIsTheSimulationPeriod(Layout layout) {
    build(layout);
    for (int i = 0; i < modules.length; i++) {
      // Every simulated motor and sensor, a Talon's too, moves once a simulation period, 20 ms here,
      // so a measurement can be that old even where the motor controller filters it faster.
      assertEquals(0.02, modules[i].getDriveMotorController().getVelocityMeasurementDelay().orElseThrow().in(Seconds), 1e-9, modules[i].getName() + " drive delay");
      assertEquals(0.02, modules[i].getAzimuthMotorController().getVelocityMeasurementDelay().orElseThrow().in(Seconds), 1e-9, modules[i].getName() + " azimuth delay");
    }
  }

  @Test
  void configuredPIDControllersArePresent() {
    build(kTalonFXDriveSparkMaxAzimuth);
    assertEquals(2, drive.getConfig().getTranslationPID().orElseThrow().getP(), kTolerance);
    assertEquals(4, drive.getConfig().getRotationPID().orElseThrow().getP(), kTolerance);
  }

  @Test
  void pidControllersAreOptional() {
    build(kTalonFXDriveSparkMaxAzimuth);
    // A drive without translation or rotation controllers runs, and only drive to pose reports
    // that they are missing.
    SwerveDriveConfig cfg = baseConfig();
    assertFalse(cfg.getTranslationPID().isPresent());
    assertFalse(cfg.getRotationPID().isPresent());
    SwerveDrive plain = new SwerveDrive(cfg);
    assertDoesNotThrow(plain::updateTelemetry);
    assertDoesNotThrow(plain::simIterate);
    assertDoesNotThrow(plain::resetTranslationPID);
    assertDoesNotThrow(plain::resetRotationPID);
    assertThrows(
        SwerveDriveConfigurationException.class, () -> plain.driveToPoseSetpoint(new Pose2d()));
  }

  @Test
  void maximumModuleVelocityIsPublished() {
    build(kTalonFXDriveSparkMaxAzimuth);
    // Dashboards scale module state arrows by the maximum module velocity, so it's published from
    // LOW verbosity up, but only when the drive has one.
    SwerveDrive limited =
        new SwerveDrive(
            baseConfig(TelemetryVerbosity.LOW).withMaximumModuleSpeed(MetersPerSecond.of(4.2)));
    limited.updateTelemetry();
    NetworkTable limitedTable =
        NetworkTableInstance.getDefault().getTable("Mechanisms").getSubTable(limited.getName());
    assertEquals(4.2, limitedTable.getEntry("maxModuleVelocity").getDouble(-1), kTolerance);

    SwerveDrive unlimited = new SwerveDrive(baseConfig(TelemetryVerbosity.LOW));
    unlimited.updateTelemetry();
    NetworkTable unlimitedTable =
        NetworkTableInstance.getDefault().getTable("Mechanisms").getSubTable(unlimited.getName());
    assertFalse(unlimitedTable.containsKey("maxModuleVelocity"));
  }

  @Test
  void telemetryTableHasWhatASwerveWidgetNeeds() {
    build(kTalonFXDriveSparkMaxAzimuth);
    // At LOW verbosity, the drive's table has everything a dashboard's swerve widget needs: a .type
    // to find it by, the module states, the current and desired chassis speeds, the robot's
    // rotation from odometry and the gyro's rotation. Resetting odometry doesn't turn the gyro.
    drive.resetOdometry(new Pose2d(0, 0, Rotation2d.fromDegrees(30)));
    drive.updateTelemetry();
    NetworkTable table =
        NetworkTableInstance.getDefault().getTable("Mechanisms").getSubTable(drive.getName());
    assertEquals("SwerveDrive", table.getEntry(".type").getString(""));
    assertTrue(table.getSubTable("states").containsKey("current"));
    assertTrue(table.getSubTable("states").containsKey("desired"));
    assertTrue(table.getSubTable("chassis").containsKey("current"));
    assertTrue(table.getSubTable("chassis").containsKey("desired"));
    double gyroDegrees = drive.getGyroRotation3d().toRotation2d().getDegrees();
    try (var rotation = table.getStructTopic("rotation", Rotation2d.struct).subscribe(Rotation2d.ZERO);
         var gyro = table.getStructTopic("gyro", Rotation2d.struct).subscribe(Rotation2d.ZERO)) {
      assertEquals(30, rotation.get().getDegrees(), 0.1);
      assertEquals(gyroDegrees, gyro.get().getDegrees(), 0.1);
      // A vision measurement turns the pose: rotation follows odometry, gyro stays the gyro's.
      drive.addVisionMeasurement(
          new Pose2d(0, 0, Rotation2d.fromDegrees(60)),
          Timer.getTimestamp(),
          VecBuilder.fill(0.01, 0.01, 0.01));
      drive.updateTelemetry();
      double poseDegrees = drive.getPose().getRotation().getDegrees();
      assertTrue(poseDegrees > 40, "the pose didn't turn");
      assertEquals(poseDegrees, drive.getRotation().getDegrees(), 1e-9);
      assertEquals(poseDegrees, rotation.get().getDegrees(), 0.1);
      assertEquals(gyroDegrees, gyro.get().getDegrees(), 0.1);

      // Field relative speeds are turned into module states with the odometry rotation.
      drive.setFieldRelativeChassisSpeeds(new ChassisVelocities(1, 0, 0));
      ChassisVelocities robotRelative = drive.getDesiredChassisSpeeds();
      assertEquals(Math.cos(Math.toRadians(-poseDegrees)), robotRelative.vx, 1e-6);
      assertEquals(Math.sin(Math.toRadians(-poseDegrees)), robotRelative.vy, 1e-6);
    }
  }

  @Test
  void initialPoseIsTheStartingPose() {
    build(kTalonFXDriveSparkMaxAzimuth);
    Pose2d pose = drive.getPose();
    assertEquals(0, pose.getX(), 0.01);
    assertEquals(0, pose.getY(), 0.01);
    assertEquals(0, pose.getRotation().getDegrees(), 0.1);
    assertEquals(0, gyroHeadingDegrees(), 0.1);
  }

  @Test
  void resetOdometryMatchesPose() {
    build(kTalonFXDriveSparkMaxAzimuth);
    drive.resetOdometry(new Pose2d(3, 2, Rotation2d.fromDegrees(45)));
    Pose2d pose = drive.getPose();
    assertEquals(3, pose.getX(), 0.01);
    assertEquals(2, pose.getY(), 0.01);
    assertEquals(45, pose.getRotation().getDegrees(), 0.1);
  }

  @Test
  void odometryRotationWrapsAtHalfARotation() {
    build(kTalonFXDriveSparkMaxAzimuth);
    // The odometry rotation wraps at half a rotation each way. Resetting it leaves the gyro.
    double gyroBefore = gyroHeadingDegrees();
    drive.resetOdometry(new Pose2d(0, 0, Rotation2d.fromDegrees(270)));
    assertEquals(-90, drive.getRotation().getDegrees(), 0.1);
    assertEquals(-90, drive.getPose().getRotation().getDegrees(), 0.1);
    assertEquals(gyroBefore, gyroHeadingDegrees(), 0.1);
  }

  @Test
  void fieldRelativeSpeedsUseTheOdometryRotation() {
    build(kTalonFXDriveSparkMaxAzimuth);
    // Facing left (90 degrees), driving toward the field's +X is driving to the robot's right.
    drive.resetOdometry(new Pose2d(0, 0, Rotation2d.fromDegrees(90)));
    drive.setFieldRelativeChassisSpeeds(new ChassisVelocities(1, 0, 0));
    ChassisVelocities robotRelative = drive.getDesiredChassisSpeeds();
    assertEquals(0, robotRelative.vx, 1e-3);
    assertEquals(-1, robotRelative.vy, 1e-3);
    assertEquals(0, robotRelative.omega, 1e-3);
  }

  @Test
  void stateFromSpeedsForwardDrive() {
    build(kTalonFXDriveSparkMaxAzimuth);
    SwerveModuleVelocity[] states =
        drive.getStateFromRobotRelativeChassisSpeeds(new ChassisVelocities(1, 0, 0));
    for (int i = 0; i < states.length; i++) {
      assertEquals(
          1, states[i].velocity, 0.01, "module " + i + " speed should equal the commanded speed");
      assertEquals(0, states[i].angle.getDegrees(), 1, "module " + i + " should point forward");
    }
  }

  @Test
  void stateFromSpeedsPureRotation() {
    build(kTalonFXDriveSparkMaxAzimuth);
    SwerveModuleVelocity[] states =
        drive.getStateFromRobotRelativeChassisSpeeds(new ChassisVelocities(0, 0, 1));
    for (int i = 0; i < states.length; i++) {
      assertTrue(Math.abs(states[i].velocity) > 0, "module " + i + " should move to rotate");
      assertTrue(
          Math.abs(states[i].angle.getDegrees()) > 1,
          "module " + i + " should not point forward to rotate");
    }
  }

  @Test
  void setRobotRelativeSpeedsDoesNotCrash() {
    build(kTalonFXDriveSparkMaxAzimuth);
    assertDoesNotThrow(() -> drive.setRobotRelativeChassisSpeeds(new ChassisVelocities(1, 0, 0)));
    assertDoesNotThrow(() -> drive.setRobotRelativeChassisSpeeds(new ChassisVelocities()));
  }

  @Test
  void addVisionMeasurementDoesNotCrash() {
    build(kTalonFXDriveSparkMaxAzimuth);
    assertDoesNotThrow(() -> drive.addVisionMeasurement(new Pose2d(1, 1, new Rotation2d()), 0));
  }

  @Test
  void distanceFromPose() {
    build(kTalonFXDriveSparkMaxAzimuth);
    assertEquals(5, drive.getDistanceFromPose(new Pose2d(3, 4, new Rotation2d())).in(Meters), 0.01);
  }

  @Test
  void angleDifferenceFromPoseWrapsAtHalfARotation() {
    build(kTalonFXDriveSparkMaxAzimuth);
    drive.resetOdometry(new Pose2d(0, 0, Rotation2d.fromDegrees(170)));
    double difference =
        drive
            .getAngleDifferenceFromPose(new Pose2d(0, 0, Rotation2d.fromDegrees(-170)))
            .in(Degrees);
    assertEquals(
        20, Math.abs(Math.toDegrees(MathUtil.angleModulus(Math.toRadians(difference)))), 0.1);
  }

  @Test
  void driveCommandCallsSpeedSupplier() {
    build(kTalonFXDriveSparkMaxAzimuth);
    AtomicInteger calls = new AtomicInteger();
    TestWithScheduler.schedule(
        drive.drive(
            () -> {
              calls.incrementAndGet();
              return new ChassisVelocities();
            }));
    runFor(0.1);
    assertTrue(calls.get() >= 1);
  }

  @Test
  void driveCommandRequiresTheSubsystem() {
    build(kTalonFXDriveSparkMaxAzimuth);
    Command command = drive.drive(ChassisVelocities::new);
    assertTrue(command.getRequirements().contains(subsystem));
    assertSame(subsystem, drive.getSubsystem());
  }

  @Test
  void secondDriveCommandInterruptsFirst() {
    build(kTalonFXDriveSparkMaxAzimuth);
    AtomicInteger firstCalls = new AtomicInteger();
    AtomicInteger secondCalls = new AtomicInteger();
    Command first =
        drive.drive(
            () -> {
              firstCalls.incrementAndGet();
              return new ChassisVelocities();
            });
    Command second =
        drive.drive(
            () -> {
              secondCalls.incrementAndGet();
              return new ChassisVelocities();
            });

    TestWithScheduler.schedule(first);
    runFor(0.04);
    int firstCallsAtInterrupt = firstCalls.get();
    assertNotEquals(0, firstCallsAtInterrupt, "the first command should run");

    TestWithScheduler.schedule(second);
    runFor(0.04);
    assertTrue(secondCalls.get() >= 1, "the second command should run after interrupting");
    assertEquals(firstCallsAtInterrupt, firstCalls.get(), "the first command should be cancelled");
  }

  @Test
  void isNearChecksDistanceAndHeading() {
    build(kTalonFXDriveSparkMaxAzimuth);
    drive.resetOdometry(new Pose2d(1, 2, Rotation2d.fromDegrees(90)));
    assertTrue(
        drive.isNear(
            new Pose2d(1.03, 2, Rotation2d.fromDegrees(92)), Centimeters.of(5), Degrees.of(3)));
    assertFalse(
        drive.isNear(
            new Pose2d(1.2, 2, Rotation2d.fromDegrees(90)), Centimeters.of(5), Degrees.of(3)),
        "20 cm away is outside a 5 cm tolerance");
    assertFalse(
        drive.isNear(
            new Pose2d(1, 2, Rotation2d.fromDegrees(100)), Centimeters.of(5), Degrees.of(3)),
        "10 degrees off is outside a 3 degree tolerance");
  }

  @Test
  void stopBringsTheDriveToRest() {
    build(kTalonFXDriveSparkMaxAzimuth);
    final DriveResult moving = drive(() -> new ChassisVelocities(1, 0, 0), 1.5);
    assertTrue(moving.speed().vx > 0.5, "should be moving before the stop");
    CommandScheduler.getInstance().cancelAll();
    drive.stop();
    runFor(1);
    assertEquals(0, drive.getRobotRelativeSpeed().vx, 0.1, "should have stopped");
  }

  @Test
  void driveToPoseRequiresTheSubsystem() {
    build(kTalonFXDriveSparkMaxAzimuth);
    final Pose2d pose = new Pose2d(1, 0, new Rotation2d());
    assertTrue(drive.driveToPose(pose).getRequirements().contains(subsystem));
    assertTrue(
        drive
            .driveToPose(pose, Centimeters.of(5), Degrees.of(3))
            .getRequirements()
            .contains(subsystem));
  }

  @Test
  void driveToPoseWithTolerancesEndsAtThePoseAndStops() {
    build(kTalonFXDriveSparkMaxAzimuth);
    final Pose2d pose = new Pose2d(0.75, 0, new Rotation2d());
    final Command command = drive.driveToPose(pose, Centimeters.of(10), Degrees.of(5));
    TestWithScheduler.schedule(command);
    runFor(0.1);
    assertTrue(command.isScheduled(), "should still be driving to the pose");
    runFor(5);
    assertFalse(command.isScheduled(), "should end once within the tolerances");
    assertTrue(
        drive.isNear(pose, Centimeters.of(15), Degrees.of(5)),
        "should have ended near the pose, but is at " + drive.getPose());
    runFor(1);
    assertEquals(0, drive.getRobotRelativeSpeed().vx, 0.1, "should have stopped at the pose");
  }

  @Test
  void driveToPoseWithoutTolerancesRunsUntilInterruptedAndStops() {
    build(kTalonFXDriveSparkMaxAzimuth);
    final Command command = drive.driveToPose(new Pose2d(30, 0, new Rotation2d()));
    TestWithScheduler.schedule(command);
    runFor(1.5);
    assertTrue(command.isScheduled(), "should run until interrupted");
    assertTrue(drive.getRobotRelativeSpeed().vx > 0.3, "should be driving toward the pose");
    command.cancel();
    runFor(1);
    assertEquals(0, drive.getRobotRelativeSpeed().vx, 0.1, "should stop when interrupted");
  }
}
