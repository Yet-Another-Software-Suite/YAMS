// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot.mechanisms;

import static first.robot.Constants.SkidConstants.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import first.robot.SkidDetector;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.system.DCMotor;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import yams.commands3.config.SmartMotorControllerConfig;
import yams.commands3.config.SwerveDriveConfig;
import yams.commands3.swerve.SwerveDrive;
import yams.commands3.swerve.SwerveInputStream;
import yams.core.gearing.MechanismGearing;
import yams.core.mechanisms.config.SwerveModuleConfig;
import yams.core.mechanisms.swerve.SwerveModule;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.motorcontrollers.local.SparkWrapper;
import yams.core.telemetry.enums.TelemetryVerbosity;

/** YAMS SwerveDrive paired with a standalone gyro-referenced SkidDetector and filtered PoseEstimator. */
public class SwerveMechanism implements Mechanism {
  private static final Pose2d STARTING_POSE = new Pose2d(Meters.of(2), Meters.of(2), Rotation2d.ZERO);

  private final SwerveDrive drive;
  private final Pigeon2 gyro = new Pigeon2(14, new CANBus(CANPort.CAN_S0));
  private final SkidDetector skidDetector =
      new SkidDetector(MODULE_LOCATIONS, SKID_RATIO_THRESHOLD, MIN_MODULE_TRANSLATIONAL_SPEED);
  private final SwerveDrivePoseEstimator filteredPoseEstimator;
  private SwerveModulePosition[] lastRawPositions;
  private SwerveModulePosition[] filteredPositions;
  private Rotation2d lastGyroAngle;
  private SkidDetector.Result lastSkidResult = SkidDetector.Result.noSkid(MODULE_LOCATIONS.length);

  private final DoublePublisher ratioPub;
  private final BooleanPublisher isSkiddingPub;
  private final IntegerPublisher slippingCountPub;

  private SmartMotorControllerConfig buildDriveCfg() {
    return new SmartMotorControllerConfig(this)
        .withWheelDiameter(Inches.of(4))
        .withClosedLoopController(0.3, 0, 0)
        .withGearing(new MechanismGearing(6.75))
        .withFeedforward(new SimpleMotorFeedforward(0, 0.85))
        .withMotorInverted(false)
        .withStatorCurrentLimit(Amps.of(40))
        .withTelemetry("driveMotor", TelemetryVerbosity.HIGH);
  }

  private SmartMotorControllerConfig buildAzimuthCfg() {
    return new SmartMotorControllerConfig(this)
        .withClosedLoopController(4, 0, 0)
        .withContinuousWrapping(Rotations.of(-0.5), Rotations.of(0.5))
        .withGearing(new MechanismGearing(12.8))
        .withMotorInverted(false)
        .withStatorCurrentLimit(Amps.of(20))
        .withTelemetry("angleMotor", TelemetryVerbosity.HIGH);
  }

  private SwerveModule createModule(
      SparkMax driveMotorHw,
      SparkMax azimuthMotorHw,
      CANcoder absoluteEncoder,
      Angle encoderOffset,
      String moduleName,
      Translation2d location) {
    SmartMotorController driveMotor =
        new SparkWrapper(driveMotorHw, DCMotor.getNEO(1), buildDriveCfg());
    SmartMotorController azimuthMotor =
        new SparkWrapper(azimuthMotorHw, DCMotor.getNEO(1), buildAzimuthCfg());

    return new SwerveModule(
        new SwerveModuleConfig(driveMotor, azimuthMotor)
            .withAbsoluteEncoder(absoluteEncoder.getAbsolutePosition().asSupplier())
            .withAbsoluteEncoderOffset(encoderOffset)
            .withTelemetry(moduleName, TelemetryVerbosity.HIGH)
            .withLocation(location)
            .withOptimization(true));
  }

  public SwerveMechanism() {
    var frontLeft = createModule(
        new SparkMax(CANPort.CAN_S0, 1, MotorType.kBrushless),
        new SparkMax(CANPort.CAN_S0, 2, MotorType.kBrushless),
        new CANcoder(3, new CANBus(CANPort.CAN_S0)),
        Degrees.of(0), "frontleft", MODULE_LOCATIONS[0]);
    var frontRight = createModule(
        new SparkMax(CANPort.CAN_S0, 4, MotorType.kBrushless),
        new SparkMax(CANPort.CAN_S0, 5, MotorType.kBrushless),
        new CANcoder(6, new CANBus(CANPort.CAN_S0)),
        Degrees.of(0), "frontright", MODULE_LOCATIONS[1]);
    var backLeft = createModule(
        new SparkMax(CANPort.CAN_S0, 7, MotorType.kBrushless),
        new SparkMax(CANPort.CAN_S0, 8, MotorType.kBrushless),
        new CANcoder(9, new CANBus(CANPort.CAN_S0)),
        Degrees.of(0), "backleft", MODULE_LOCATIONS[2]);
    var backRight = createModule(
        new SparkMax(CANPort.CAN_S0, 10, MotorType.kBrushless),
        new SparkMax(CANPort.CAN_S0, 11, MotorType.kBrushless),
        new CANcoder(12, new CANBus(CANPort.CAN_S0)),
        Degrees.of(0), "backright", MODULE_LOCATIONS[3]);

    SwerveDriveConfig config =
        new SwerveDriveConfig(this, frontLeft, frontRight, backLeft, backRight)
            .withGyro(gyro::getRotation3d)
            .withStartingPose(STARTING_POSE)
            .withTranslationController(new PIDController(1, 0, 0))
            .withRotationController(new PIDController(5, 0, 0))
            .withTelemetry("swerve", TelemetryVerbosity.HIGH);

    drive = new SwerveDrive(config);
    SwerveModulePosition[] initialPositions = drive.getModulePositions();
    lastRawPositions = copyPositions(initialPositions);
    filteredPositions = copyPositions(initialPositions);
    // The filtered estimator takes the gyro's own angle, not drive.getRotation(): that is YAMS's
    // estimated heading, which vision and zeroOdometryHeading() change.
    lastGyroAngle = drive.getGyroRotation3d().toRotation2d();
    filteredPoseEstimator =
        new SwerveDrivePoseEstimator(
            new SwerveDriveKinematics(MODULE_LOCATIONS),
            lastGyroAngle,
            filteredPositions,
            STARTING_POSE);

    NetworkTable table = NetworkTableInstance.getDefault().getTable("SkidDetection");
    ratioPub = table.getDoubleTopic("Ratio").publish();
    isSkiddingPub = table.getBooleanTopic("IsSkidding").publish();
    slippingCountPub = table.getIntegerTopic("SlippingModuleCount").publish();
  }

  public Command driveFieldRelative(Supplier<ChassisVelocities> speedsSupplier) {
    return run(coroutine -> {
      while (true) {
        drive.setFieldRelativeChassisSpeeds(speedsSupplier.get());
        coroutine.yield();
      }
    }).named("Field Oriented Drive");
  }

  public Command zeroOdometryHeading() {
    return run(coroutine -> zeroHeading()).named("Zero Odometry Heading");
  }

  /** Points field relative forward the way the robot faces, in both YAMS's pose and the filtered one. */
  private void zeroHeading() {
    drive.zeroOdometryHeading();
    filteredPoseEstimator.resetPosition(
        drive.getGyroRotation3d().toRotation2d(),
        filteredPositions,
        new Pose2d(getFilteredPose().getTranslation(), Rotation2d.ZERO));
  }

  public SwerveInputStream getChassisSpeedsSupplier(
      DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier rotation) {
    return SwerveInputStream.of(drive, translationX, translationY)
        .withControllerRotationAxis(rotation)
        .withMaximumLinearVelocity(MetersPerSecond.of(2))
        .withMaximumAngularVelocity(DegreesPerSecond.of(360))
        .withDeadband(0.05)
        .withCubeTranslationControllerAxis()
        .withCubeRotationControllerAxis()
        .withTelemetry("Driver", TelemetryVerbosity.HIGH);
  }

  public Pose2d getFilteredPose() {
    return filteredPoseEstimator.getEstimatedPosition();
  }

  public SkidDetector.Result getLastSkidResult() {
    return lastSkidResult;
  }

  public Field2d getField2d() {
    return drive.getField2d();
  }

  private AngularVelocity getGyroYawRate() {
    if (RobotBase.isSimulation()) {
      return RadiansPerSecond.of(drive.getFieldRelativeSpeed().omega);
    }
    return gyro.getAngularVelocityZWorld().getValue();
  }

  private void updateFilteredOdometry() {
    lastSkidResult = skidDetector.detect(drive.getModuleStates(), getGyroYawRate());
    SwerveModulePosition[] rawPositions = drive.getModulePositions();
    Rotation2d gyroAngle = drive.getGyroRotation3d().toRotation2d();
    Distance[] deltas = new Distance[rawPositions.length];
    Rotation2d[] moduleAngles = new Rotation2d[rawPositions.length];
    for (int i = 0; i < rawPositions.length; i++) {
      deltas[i] = Meters.of(rawPositions[i].distance - lastRawPositions[i].distance);
      moduleAngles[i] = rawPositions[i].angle;
    }
    // A slipping wheel gets the travel the gripping wheels say it had, rather than its own (too far)
    // or none (which would read as stopped and undercount the robot's travel).
    Distance[] correctedDeltas =
        skidDetector.correctSlippingDeltas(
            deltas, moduleAngles, gyroAngle.minus(lastGyroAngle).getMeasure(), lastSkidResult);
    for (int i = 0; i < rawPositions.length; i++) {
      filteredPositions[i] =
          new SwerveModulePosition(
              filteredPositions[i].distance + correctedDeltas[i].in(Meters), rawPositions[i].angle);
      lastRawPositions[i] = new SwerveModulePosition(rawPositions[i].distance, rawPositions[i].angle);
    }
    lastGyroAngle = gyroAngle;
    filteredPoseEstimator.update(gyroAngle, filteredPositions);

    ratioPub.set(lastSkidResult.ratio());
    isSkiddingPub.set(lastSkidResult.isSkidding());
    slippingCountPub.set(lastSkidResult.slippingModuleCount());
    drive.getField2d().getObject("Filtered Pose").setPose(getFilteredPose());
  }

  private static SwerveModulePosition[] copyPositions(SwerveModulePosition[] src) {
    SwerveModulePosition[] out = new SwerveModulePosition[src.length];
    for (int i = 0; i < src.length; i++) {
      out[i] = new SwerveModulePosition(src[i].distance, src[i].angle);
    }
    return out;
  }

  public void periodic() {
    drive.updateTelemetry();
    updateFilteredOdometry();
  }

  public void simulationPeriodic() {
    drive.simIterate();
    gyro.getSimState().setRawYaw(drive.getSimPose().getRotation().getMeasure());
  }
}
