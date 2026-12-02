// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.telemetry;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.EnumSet;
import java.util.Map;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;
import org.wpilib.math.kinematics.MecanumDriveWheelVelocities;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.util.struct.Struct;
import yams.core.mechanisms.mecanum.MecanumDrive;
import yams.core.motorcontrollers.SmartMotorController;

/** Publishes {@link MecanumDrive} telemetry to NetworkTables and DataLog, and applies live tuning values. */
public class MecanumDriveTelemetry {
  /** The {@code .type} published in the drive's telemetry table. */
  public static final String TYPE = "MecanumDrive";

  private final MecanumDriveTelemetryConfig                                   m_config;
  private Map<DoubleTelemetryField, DoubleTelemetry<DoubleTelemetryField>>    m_doubleTelemetry;
  private Map<StructTelemetryField, StructTelemetry<?, StructTelemetryField>> m_structTelemetry;
  private Map<BooleanTelemetryField, BooleanTelemetry<BooleanTelemetryField>> m_boolTelemetry;
  private NetworkTable                                                        m_dataNt;
  /** Publishes the drive's {@code .type}, so dashboards know what the table is. */
  private StringPublisher                                                     m_typePublisher;
  private NetworkTable                                                        m_tuningNt;
  /** The tuning modes on in the last loop, to send the setpoints again when they change, or null for none yet. */
  private EnumSet<TuningMode>                                                 m_lastModes;

  /**
   * Create MecanumDrive telemetry for logging in NetworkTables and DataLog.
   *
   * @param config {@link MecanumDriveTelemetryConfig} selecting what to publish.
   */
  public MecanumDriveTelemetry(MecanumDriveTelemetryConfig config) {
    m_config = config;
  }

  /**
   * Setup telemetry for the drive.
   *
   * @param drive {@link MecanumDrive} to use for telemetry.
   */
  public void setupTelemetry(MecanumDrive drive) {
    var driveName = drive.getName();
    m_dataNt = NetworkTableInstance.getDefault().getTable("Mechanisms").getSubTable(driveName);
    m_tuningNt = NetworkTableInstance.getDefault().getTable("Tuning").getSubTable(driveName);
    // Each wheel motor publishes under its own telemetry name, in the drive's motors table.
    for (SmartMotorController motor : drive.getMotors()) {
      motor.setupTelemetry(m_dataNt.getSubTable("motors"), m_tuningNt.getSubTable("motors"));
    }
    if (m_config.getNT4Enabled()) {
      m_typePublisher = m_dataNt.getStringTopic(".type").publish();
      m_typePublisher.set(TYPE);
    }
    m_doubleTelemetry = m_config.getDoubleFields(drive);
    m_structTelemetry = m_config.getStructFields();
    m_boolTelemetry = m_config.getBoolFields();
    for (DoubleTelemetry<DoubleTelemetryField> dt : m_doubleTelemetry.values()) {
      if (!dt.enabled) {
        continue;
      }
      if (m_config.getNT4Enabled()) {
        dt.setupNetworkTables(m_dataNt, m_tuningNt);
      }
      m_config.getDataLogName().ifPresent(dt::setupDataLog);
    }
    for (StructTelemetry<?, StructTelemetryField> stt : m_structTelemetry.values()) {
      if (!stt.enabled) {
        continue;
      }
      if (m_config.getNT4Enabled()) {
        stt.setupNetworkTables(m_dataNt, m_tuningNt);
      }
      m_config.getDataLogName().ifPresent(stt::setupDataLog);
    }
    for (BooleanTelemetry<BooleanTelemetryField> bt : m_boolTelemetry.values()) {
      if (!bt.enabled) {
        continue;
      }
      if (m_config.getNT4Enabled()) {
        bt.setupNetworkTables(m_dataNt, m_tuningNt);
      }
      m_config.getDataLogName().ifPresent(bt::setupDataLog);
    }
  }

  /**
   * Publish telemetry to NetworkTables and DataLog
   *
   * @param drive {@link MecanumDrive} to publish telemetry from.
   */
  @SuppressWarnings("unchecked")
  public void publish(MecanumDrive drive) {
    var cfg = drive.getConfig();
    for (StructTelemetry<?, StructTelemetryField> stt : m_structTelemetry.values()) {
      if (!stt.enabled) {
        continue;
      }
      switch (stt.getField()) {
        case Pose -> ((StructTelemetry<Pose2d, StructTelemetryField>) stt).set(drive.getPose());
        case Rotation -> ((StructTelemetry<Rotation2d, StructTelemetryField>) stt).set(drive.getRotation());
        case Gyro -> {
          // A robot whose three odometry pods measure the heading may have no gyro: publish it only
          // when there is one (or in simulation, where the drive simulates it).
          if (RobotBase.isSimulation() || cfg.hasGyro()) {
            ((StructTelemetry<Rotation2d, StructTelemetryField>) stt).set(drive.getGyroRotation3d().toRotation2d());
          }
        }
        case DesiredRobotRelativeChassisSpeeds -> ((StructTelemetry<ChassisVelocities, StructTelemetryField>) stt).set(drive.getDesiredChassisSpeeds());
        case CurrentRobotRelativeChassisSpeeds -> ((StructTelemetry<ChassisVelocities, StructTelemetryField>) stt).set(drive.getRobotRelativeSpeed());
        case FieldRelativeChassisSpeeds -> ((StructTelemetry<ChassisVelocities, StructTelemetryField>) stt).set(drive.getFieldRelativeSpeed());
        case DesiredWheelVelocities -> ((StructTelemetry<MecanumDriveWheelVelocities, StructTelemetryField>) stt).set(drive.getDesiredWheelVelocities());
        case CurrentWheelVelocities -> ((StructTelemetry<MecanumDriveWheelVelocities, StructTelemetryField>) stt).set(drive.getWheelVelocities());
        case WheelPositions -> ((StructTelemetry<MecanumDriveWheelPositions, StructTelemetryField>) stt).set(drive.getWheelPositions());
      }
    }
    for (DoubleTelemetry<DoubleTelemetryField> dt : m_doubleTelemetry.values()) {
      if (!dt.enabled) {
        continue;
      }
      if (dt.getField() == DoubleTelemetryField.MaximumWheelVelocity) {
        cfg.getMaximumWheelLinearVelocity().ifPresent(v -> dt.set(v.in(MetersPerSecond)));
      }
    }
  }

  /**
   * The direction each wheel drives while drive tuning: forward, or, to spin in place, the way it
   * turns for a counter-clockwise spin (WPILib's positive rotation direction).
   *
   * @param drive       Drive being tuned.
   * @param spinInPlace Whether to spin in place.
   * @return Sign of each wheel's setpoint, FL, FR, BL, BR.
   */
  private static double[] wheelDirections(MecanumDrive drive, boolean spinInPlace) {
    if (!spinInPlace) {
      return new double[] {1, 1, 1, 1};
    }
    var spin = drive.getKinematics().toWheelVelocities(new ChassisVelocities(0, 0, 1));
    return new double[] {Math.signum(spin.frontLeft), Math.signum(spin.frontRight), Math.signum(spin.rearLeft), Math.signum(spin.rearRight)};
  }

  /**
   * Drive every wheel at the tuning setpoint: the velocity setpoint with the closed loop
   * controllers, or the voltage setpoint without them.
   *
   * @param drive Drive being tuned.
   * @param modes Tuning modes on.
   */
  private void driveWheels(MecanumDrive drive, EnumSet<TuningMode> modes) {
    var directions = wheelDirections(drive, modes.contains(TuningMode.DRIVE_IN_PLACE));
    if (modes.contains(TuningMode.DRIVE_VOLTAGE)) {
      double volts = m_doubleTelemetry.get(DoubleTelemetryField.WheelsDriveVoltage).get();
      drive.setWheelVoltages(Volts.of(volts * directions[0]), Volts.of(volts * directions[1]), Volts.of(volts * directions[2]), Volts.of(volts * directions[3]));
    } else {
      double velocity = m_doubleTelemetry.get(DoubleTelemetryField.WheelsDriveVelocity).get();
      drive.setWheelVelocities(new MecanumDriveWheelVelocities(velocity * directions[0], velocity * directions[1], velocity * directions[2], velocity * directions[3]));
    }
  }

  /**
   * Apply the tuning values from {@link NetworkTable} to the {@link MecanumDrive}
   *
   * @param drive {@link MecanumDrive} to control.
   * @throws IllegalStateException if auto-align is enabled and a gyro angular velocity scale factor
   *                               is configured but no gyro supplier was set.
   */
  public void applyTuningValues(MecanumDrive drive) {
    if (!m_config.getNT4Enabled()) {
      return;
    }
    var motors = drive.getMotors();
    var translationPID = drive.getConfig().getTranslationPID();
    var rotationPID = drive.getConfig().getRotationPID();

    // Read which tuning modes are on. Only one may drive the chassis at a time: auto-align, then wheel
    // drive tuning. Auto-align turns drive tuning back off, in NetworkTables too, so the dashboard
    // reflects what's actually happening.
    var modes = EnumSet.noneOf(TuningMode.class);
    for (BooleanTelemetry<BooleanTelemetryField> bt : m_boolTelemetry.values()) {
      if (!bt.enabled || !bt.get()) {
        continue;
      }
      switch (bt.getField()) {
        case AutoAlignEnabled -> modes.add(TuningMode.AUTO_ALIGN);
        case WheelsDriveTuningEnabled -> modes.add(TuningMode.DRIVE);
        case WheelsDriveInPlace -> modes.add(TuningMode.DRIVE_IN_PLACE);
        case WheelsDriveVoltageEnabled -> modes.add(TuningMode.DRIVE_VOLTAGE);
      }
    }
    if (modes.contains(TuningMode.AUTO_ALIGN) && modes.contains(TuningMode.DRIVE)) {
      modes.remove(TuningMode.DRIVE);
      m_boolTelemetry.get(BooleanTelemetryField.WheelsDriveTuningEnabled).forceSet(false);
    }
    // Spinning in place and a voltage only apply while drive tuning is on.
    if (!modes.contains(TuningMode.DRIVE)) {
      modes.remove(TuningMode.DRIVE_IN_PLACE);
      modes.remove(TuningMode.DRIVE_VOLTAGE);
    }

    // Auto-align drives to its target pose every loop.
    if (modes.contains(TuningMode.AUTO_ALIGN)) {
      var targetPose = new Pose2d(m_doubleTelemetry.get(DoubleTelemetryField.AutoAlignPoseX).get(),
                                  m_doubleTelemetry.get(DoubleTelemetryField.AutoAlignPoseY).get(),
                                  Rotation2d.fromDegrees(m_doubleTelemetry.get(DoubleTelemetryField.AutoAlignPoseRotation).get()));
      drive.setRobotRelativeChassisSpeeds(drive.driveToPoseSetpoint(targetPose));
    }

    // When the tuning modes change, send the setpoints of the modes now on.
    boolean modesChanged = !modes.equals(m_lastModes);
    if (modesChanged) {
      m_lastModes = modes;
      if (modes.contains(TuningMode.DRIVE)) {
        driveWheels(drive, modes);
      } else if (modes.isEmpty()) {
        // No tuning mode is driving the chassis; make sure the wheels don't keep spinning at whatever
        // was last commanded while drive tuning was on.
        drive.setWheelVelocities(new MecanumDriveWheelVelocities());
      }
    }

    // Set every gain and setpoint that changed.
    for (DoubleTelemetryField field : DoubleTelemetryField.values()) {
      var dt = m_doubleTelemetry.get(field);
      if (!dt.enabled || !dt.tunable()) {
        continue;
      }
      switch (field) {
        case TranslationP -> translationPID.ifPresent(pid -> {
          pid.setP(dt.get());
          drive.setTranslationPID(pid);
        });
        case TranslationI -> translationPID.ifPresent(pid -> {
          pid.setI(dt.get());
          drive.setTranslationPID(pid);
        });
        case TranslationD -> translationPID.ifPresent(pid -> {
          pid.setD(dt.get());
          drive.setTranslationPID(pid);
        });
        case RotationP -> rotationPID.ifPresent(pid -> {
          pid.setP(dt.get());
          drive.setRotationPID(pid);
        });
        case RotationI -> rotationPID.ifPresent(pid -> {
          pid.setI(dt.get());
          drive.setRotationPID(pid);
        });
        case RotationD -> rotationPID.ifPresent(pid -> {
          pid.setD(dt.get());
          drive.setRotationPID(pid);
        });
        case WheelsDriveP -> {
          for (SmartMotorController motor : motors) motor.setKp(dt.get());
        }
        case WheelsDriveI -> {
          for (SmartMotorController motor : motors) motor.setKi(dt.get());
        }
        case WheelsDriveD -> {
          for (SmartMotorController motor : motors) motor.setKd(dt.get());
        }
        case WheelsDriveKs -> {
          for (SmartMotorController motor : motors) motor.setKs(dt.get());
        }
        case WheelsDriveKv -> {
          for (SmartMotorController motor : motors) motor.setKv(dt.get());
        }
        case WheelsDriveKa -> {
          for (SmartMotorController motor : motors) motor.setKa(dt.get());
        }
        case WheelsDriveVelocity, WheelsDriveVoltage -> {
          if (!modesChanged && modes.contains(TuningMode.DRIVE)) {
            driveWheels(drive, modes);
          }
        }
        case AutoAlignPoseX, AutoAlignPoseY, AutoAlignPoseRotation, MaximumWheelVelocity -> {
          // Auto-align reads its target pose every loop, above; the maximum wheel velocity is not tunable.
        }
      }
    }
  }

  /**
   * Stop applying a tuning voltage, as when the tuning command ends, and hold every wheel still with
   * its closed loop controller.
   *
   * @param drive {@link MecanumDrive} being tuned.
   */
  public void stopTuning(MecanumDrive drive) {
    for (BooleanTelemetry<BooleanTelemetryField> bt : m_boolTelemetry.values()) {
      if (bt.enabled) {
        bt.forceSet(false);
      }
    }
    applyTuningValues(drive);
    // Send everything again when tuning starts again.
    m_lastModes = null;
  }

  /** Close and unpublish telemetry. */
  public void close() {
    if (m_typePublisher != null) {
      m_typePublisher.close();
      m_typePublisher = null;
    }
    if (m_doubleTelemetry != null) {
      m_doubleTelemetry.values().forEach(DoubleTelemetry::close);
    }
    if (m_structTelemetry != null) {
      m_structTelemetry.values().forEach(StructTelemetry::close);
    }
    if (m_boolTelemetry != null) {
      m_boolTelemetry.values().forEach(BooleanTelemetry::close);
    }
  }

  /** The live tuning modes that can be on. */
  private enum TuningMode {
    /** Driving to the auto-align target pose. */
    AUTO_ALIGN,
    /** Driving every wheel at the velocity setpoint. */
    DRIVE,
    /** Driving the wheels so the robot spins in place while drive tuning. */
    DRIVE_IN_PLACE,
    /** Driving every wheel at the voltage setpoint while drive tuning. */
    DRIVE_VOLTAGE
  }

  /** Struct telemetry field for {@link MecanumDrive}s. */
  public enum StructTelemetryField {
    /** Estimated {@link Pose2d} of the robot, from the {@link org.wpilib.math.estimator.MecanumDrivePoseEstimator}. */
    Pose("pose", Pose2d.struct, new Pose2d(), false),
    /** The robot's {@link Rotation2d} from odometry, {@link MecanumDrive#getRotation()}. */
    Rotation("rotation", Rotation2d.struct, Rotation2d.ZERO, false),
    /** The gyro's {@link Rotation2d}, from {@link MecanumDrive#getGyroRotation3d()}. */
    Gyro("gyro", Rotation2d.struct, Rotation2d.ZERO, false),
    /** Last-commanded desired robot relative {@link ChassisVelocities}. */
    DesiredRobotRelativeChassisSpeeds("chassis/desired", ChassisVelocities.struct, new ChassisVelocities(), false),
    /** Measured robot relative {@link ChassisVelocities}. */
    CurrentRobotRelativeChassisSpeeds("chassis/current", ChassisVelocities.struct, new ChassisVelocities(), false),
    /** Measured field relative {@link ChassisVelocities}. */
    FieldRelativeChassisSpeeds("chassis/field", ChassisVelocities.struct, new ChassisVelocities(), false),
    /** Last-commanded {@link MecanumDriveWheelVelocities}. */
    DesiredWheelVelocities("wheels/desired", MecanumDriveWheelVelocities.struct, new MecanumDriveWheelVelocities(), false),
    /** Measured {@link MecanumDriveWheelVelocities}. */
    CurrentWheelVelocities("wheels/current", MecanumDriveWheelVelocities.struct, new MecanumDriveWheelVelocities(), false),
    /** Measured {@link MecanumDriveWheelPositions}, the distance each wheel has driven. */
    WheelPositions("wheels/positions", MecanumDriveWheelPositions.struct, new MecanumDriveWheelPositions(), false);

    /** Key that the telemetry is stored at. */
    private final String key;
    /** {@link Struct} serializer for the field's value type. */
    private final Struct<?> struct;
    /** Default value of the struct telemetry field. */
    private final Object defaultValue;
    /** Tunable field? */
    private final boolean tunable;

    /**
     * Create a struct telemetry field.
     *
     * @param fieldName    Field for {@link org.wpilib.networktables.NetworkTable}
     * @param struct       {@link Struct} serializer for the field's value type {@link T}.
     * @param defaultValue Default value in NT.
     * @param tunable      Tunable field.
     * @param <T>          Type of the field's value.
     */
    <T> StructTelemetryField(String fieldName, Struct<T> struct, T defaultValue, boolean tunable) {
      key = fieldName;
      this.struct = struct;
      this.defaultValue = defaultValue;
      this.tunable = tunable;
    }

    /**
     * Create a {@link StructTelemetry} object for non-static usage.
     *
     * @param <T> Type of the field's value, must match the type this field was declared with.
     * @return {@link StructTelemetry}
     */
    @SuppressWarnings("unchecked")
    public <T> StructTelemetry<T, StructTelemetryField> create() {
      return new StructTelemetry<>(key, (T) defaultValue, this, (Struct<T>) struct, tunable);
    }
  }

  /** Double telemetry field for {@link MecanumDrive}s. */
  public enum DoubleTelemetryField {
    /** Translational proportional gain for auto-aligning the robot. */
    TranslationP("autoalign/translation/p", 0, true, "meters"),
    /** Translational integral gain for auto-aligning the robot. */
    TranslationI("autoalign/translation/i", 0, true, "meters"),
    /** Translational derivative gain for auto-aligning the robot. */
    TranslationD("autoalign/translation/d", 0, true, "meters"),
    /** Rotational proportional gain for auto-aligning the robot. */
    RotationP("autoalign/rotation/p", 0, true, "radians"),
    /** Rotational integral gain for auto-aligning the robot. */
    RotationI("autoalign/rotation/i", 0, true, "radians"),
    /** Rotational derivative gain for auto-aligning the robot. */
    RotationD("autoalign/rotation/d", 0, true, "radians"),
    /** X position of the auto-align target pose, in meters. */
    AutoAlignPoseX("autoalign/setpoint/x", 3, true, "meters"),
    /** Y position of the auto-align target pose, in meters. */
    AutoAlignPoseY("autoalign/setpoint/y", 3, true, "meters"),
    /** Rotation of the auto-align target pose, in degrees. */
    AutoAlignPoseRotation("autoalign/setpoint/rot", 0, true, "degrees"),
    /** Proportional gain of every wheel's drive motor closed-loop controller. */
    WheelsDriveP("wheels/drive/feedback/p", 0, true, "none"),
    /** Integral gain of every wheel's drive motor closed-loop controller. */
    WheelsDriveI("wheels/drive/feedback/i", 0, true, "none"),
    /** Derivative gain of every wheel's drive motor closed-loop controller. */
    WheelsDriveD("wheels/drive/feedback/d", 0, true, "none"),
    /** Static feedforward gain of every wheel's drive motor. */
    WheelsDriveKs("wheels/drive/feedforward/s", 0, true, "none"),
    /** Velocity feedforward gain of every wheel's drive motor. */
    WheelsDriveKv("wheels/drive/feedforward/v", 0, true, "none"),
    /** Acceleration feedforward gain of every wheel's drive motor. */
    WheelsDriveKa("wheels/drive/feedforward/a", 0, true, "none"),
    /** Tunable velocity setpoint applied to every wheel, in meters per second. */
    WheelsDriveVelocity("wheels/drive/velocity", 0, true, "meters_per_second"),
    /**
     * Tunable voltage applied to every wheel's drive motor, without its closed loop controller, while
     * {@link BooleanTelemetryField#WheelsDriveVoltageEnabled} is on.
     */
    WheelsDriveVoltage("wheels/drive/voltage/setpoint", 0, true, "volts"),
    /**
     * Maximum speed of each wheel, in meters per second, from
     * {@link yams.core.mechanisms.config.MecanumDriveConfig#withMaximumWheelSpeed(org.wpilib.units.measure.LinearVelocity)}.
     */
    MaximumWheelVelocity("maxWheelVelocity", 0, false, "meters_per_second");

    /** Default value of the double telemetry field. */
    private final double defaultVal;
    /** Key that the telemetry is stored at. */
    private final String key;
    /** Tunable field? */
    private final boolean tunable;
    /** Unit of the telemetry field. */
    private final String unit;

    /**
     * Create a double telemetry field.
     *
     * @param fieldName    NT Field Name
     * @param defaultValue Default value
     * @param tunable      Tunable places it only in the Tuning Table.
     * @param unit         Unit of the telemetry field.
     */
    DoubleTelemetryField(String fieldName, double defaultValue, boolean tunable, String unit) {
      key = fieldName;
      defaultVal = defaultValue;
      this.tunable = tunable;
      this.unit = unit;
    }

    /**
     * Create a {@link DoubleTelemetry} object for non-static usage.
     *
     * @return {@link DoubleTelemetry}
     */
    public DoubleTelemetry<DoubleTelemetryField> create() {
      return new DoubleTelemetry<>(key, defaultVal, this, tunable, unit);
    }
  }

  /** Boolean telemetry field for {@link MecanumDrive}s. */
  public enum BooleanTelemetryField {
    /** Enables or disables driving to the auto-align target pose. */
    AutoAlignEnabled("autoalign/enabled", false, true),
    /** Enables or disables live tuning of every wheel's drive motor gains and velocity setpoint. */
    WheelsDriveTuningEnabled("wheels/drive/enabled", false, true),
    /** While drive tuning is on, drive the wheels so the robot spins counter-clockwise in place. */
    WheelsDriveInPlace("wheels/drive/inplace", false, true),
    /**
     * While drive tuning is on, drive every wheel at {@link DoubleTelemetryField#WheelsDriveVoltage}
     * instead of the velocity setpoint, without its closed loop controller, as for characterizing it.
     */
    WheelsDriveVoltageEnabled("wheels/drive/voltage/enabled", false, true);

    /** Default value of the boolean telemetry field. */
    private final boolean defaultVal;
    /** Key that the telemetry is stored at. */
    private final String key;
    /** Tunable field? */
    private final boolean tunable;

    /**
     * Create a boolean telemetry field.
     *
     * @param fieldName    NT Field Name
     * @param defaultValue Default value
     * @param tunable      Tunable places it only in the Tuning Table.
     */
    BooleanTelemetryField(String fieldName, boolean defaultValue, boolean tunable) {
      key = fieldName;
      defaultVal = defaultValue;
      this.tunable = tunable;
    }

    /**
     * Create a {@link BooleanTelemetry} object for non-static usage.
     *
     * @return {@link BooleanTelemetry}
     */
    public BooleanTelemetry<BooleanTelemetryField> create() {
      return new BooleanTelemetry<>(key, defaultVal, this, tunable);
    }
  }
}
