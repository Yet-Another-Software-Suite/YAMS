// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.telemetry;

import static org.wpilib.units.Units.MetersPerSecond;

import java.util.Arrays;
import java.util.Map;
import java.util.Optional;
import java.util.stream.Collectors;
import yams.core.mechanisms.mecanum.MecanumDrive;
import yams.core.telemetry.MecanumDriveTelemetry.BooleanTelemetryField;
import yams.core.telemetry.MecanumDriveTelemetry.DoubleTelemetryField;
import yams.core.telemetry.MecanumDriveTelemetry.StructTelemetryField;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Mecanum drive telemetry configuration.
 *
 * <p>Selects which fields are published to NetworkTables and/or DataLog. Every field is disabled by
 * default; call the individual {@code with*()} methods to opt in, or use
 * {@link #withTelemetryVerbosity} to enable a predefined set.
 *
 * <pre>{@code
 * MecanumDriveTelemetryConfig telemetryCfg = new MecanumDriveTelemetryConfig()
 *     .withTelemetryVerbosity(TelemetryVerbosity.LOW)
 *     .withWheelPositions()
 *     .withoutNetworkTables()
 *     .withDataLogName("mecanum");
 * }</pre>
 */
public class MecanumDriveTelemetryConfig {
  /** DataLog entry name */
  private Optional<String> dataLogName = Optional.empty();
  /** Enable telemetry over network tables. */
  private boolean NT4Telemetry = true;
  /** {@link StructTelemetryField}s to enable or disable. */
  private final Map<StructTelemetryField, StructTelemetry<?, StructTelemetryField>> structFields = Arrays.stream(StructTelemetryField.values()).collect(Collectors.toMap(e -> e, StructTelemetryField::create));
  /** {@link DoubleTelemetryField}s to enable or disable. */
  private final Map<DoubleTelemetryField, DoubleTelemetry<DoubleTelemetryField>> doubleFields = Arrays.stream(DoubleTelemetryField.values()).collect(Collectors.toMap(e -> e, DoubleTelemetryField::create));
  /** {@link BooleanTelemetryField}s to enable or disable. */
  private final Map<BooleanTelemetryField, BooleanTelemetry<BooleanTelemetryField>> boolFields = Arrays.stream(BooleanTelemetryField.values()).collect(Collectors.toMap(e -> e, BooleanTelemetryField::create));

  /** Default constructor */
  public MecanumDriveTelemetryConfig() {
  }

  /**
   * Constructor with verbosity preset.
   *
   * @param verbosity {@link TelemetryVerbosity} to use.
   */
  public MecanumDriveTelemetryConfig(TelemetryVerbosity verbosity) {
    withTelemetryVerbosity(verbosity);
  }

  /**
   * Set up a DataLog entry for this {@link MecanumDrive}
   *
   * @param dataLogName DataLog entry name
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withDataLogName(String dataLogName) {
    this.dataLogName = Optional.ofNullable(dataLogName);
    return this;
  }

  /**
   * Enable or disable NT4 Telemetry.
   *
   * @param NT4Telemetry NT4 Boolean
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withNetworkTables(boolean NT4Telemetry) {
    this.NT4Telemetry = NT4Telemetry;
    return this;
  }

  /**
   * Disable NetworkTable output.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withoutNetworkTables() {
    this.NT4Telemetry = false;
    return this;
  }

  /**
   * Setup with {@link TelemetryVerbosity}
   *
   * @param verbosity {@link TelemetryVerbosity} to use.
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withTelemetryVerbosity(TelemetryVerbosity verbosity) {
    switch (verbosity) {
      case HIGH:
        doubleFields.get(DoubleTelemetryField.TranslationP).enable();
        doubleFields.get(DoubleTelemetryField.TranslationI).enable();
        doubleFields.get(DoubleTelemetryField.TranslationD).enable();
        doubleFields.get(DoubleTelemetryField.RotationP).enable();
        doubleFields.get(DoubleTelemetryField.RotationI).enable();
        doubleFields.get(DoubleTelemetryField.RotationD).enable();
        doubleFields.get(DoubleTelemetryField.AutoAlignPoseX).enable();
        doubleFields.get(DoubleTelemetryField.AutoAlignPoseY).enable();
        doubleFields.get(DoubleTelemetryField.AutoAlignPoseRotation).enable();
        boolFields.get(BooleanTelemetryField.AutoAlignEnabled).enable();
        doubleFields.get(DoubleTelemetryField.WheelsDriveP).enable();
        doubleFields.get(DoubleTelemetryField.WheelsDriveI).enable();
        doubleFields.get(DoubleTelemetryField.WheelsDriveD).enable();
        doubleFields.get(DoubleTelemetryField.WheelsDriveKs).enable();
        doubleFields.get(DoubleTelemetryField.WheelsDriveKv).enable();
        doubleFields.get(DoubleTelemetryField.WheelsDriveKa).enable();
        doubleFields.get(DoubleTelemetryField.WheelsDriveVelocity).enable();
        doubleFields.get(DoubleTelemetryField.WheelsDriveVoltage).enable();
        boolFields.get(BooleanTelemetryField.WheelsDriveTuningEnabled).enable();
        boolFields.get(BooleanTelemetryField.WheelsDriveInPlace).enable();
        boolFields.get(BooleanTelemetryField.WheelsDriveVoltageEnabled).enable();
      case MID:
        structFields.get(StructTelemetryField.FieldRelativeChassisSpeeds).enable();
        structFields.get(StructTelemetryField.WheelPositions).enable();
      case LOW:
        structFields.get(StructTelemetryField.Pose).enable();
        structFields.get(StructTelemetryField.Rotation).enable();
        structFields.get(StructTelemetryField.Gyro).enable();
        structFields.get(StructTelemetryField.CurrentWheelVelocities).enable();
        structFields.get(StructTelemetryField.DesiredWheelVelocities).enable();
        doubleFields.get(DoubleTelemetryField.MaximumWheelVelocity).enable();
        structFields.get(StructTelemetryField.CurrentRobotRelativeChassisSpeeds).enable();
        structFields.get(StructTelemetryField.DesiredRobotRelativeChassisSpeeds).enable();
    }
    return this;
  }

  /**
   * Get the entry name for the {@link MecanumDrive} in DataLog.
   *
   * @return DataLog entry name.
   */
  public Optional<String> getDataLogName() {
    return dataLogName;
  }

  /**
   * Log telemetry to NT4?
   *
   * @return should Telemetry be sent to NT4.
   */
  public boolean getNT4Enabled() {
    return NT4Telemetry;
  }

  /**
   * Get the configured struct fields.
   *
   * @return Configured {@link StructTelemetry} for each {@link StructTelemetryField}
   */
  public Map<StructTelemetryField, StructTelemetry<?, StructTelemetryField>> getStructFields() {
    return structFields;
  }

  /**
   * Get the configured double fields.
   *
   * @param drive {@link MecanumDrive} used to seed the auto-align and wheel gain fields with the
   *              configured values, so the tuning table starts from the real gains instead of
   *              {@code 0}. Auto-align fields for a controller that is not configured are disabled.
   * @return Configured {@link DoubleTelemetry} for each {@link DoubleTelemetryField}
   */
  public Map<DoubleTelemetryField, DoubleTelemetry<DoubleTelemetryField>> getDoubleFields(MecanumDrive drive) {
    var cfg = drive.getConfig();
    var translationPID = cfg.getTranslationPID();
    var rotationPID = cfg.getRotationPID();
    // Only publish the drive to pose gains and auto-align fields for controllers that exist.
    translationPID.ifPresentOrElse(pid -> {
      doubleFields.get(DoubleTelemetryField.TranslationP).setDefaultValue(pid.getP());
      doubleFields.get(DoubleTelemetryField.TranslationI).setDefaultValue(pid.getI());
      doubleFields.get(DoubleTelemetryField.TranslationD).setDefaultValue(pid.getD());
    }, () -> {
      doubleFields.get(DoubleTelemetryField.TranslationP).disable();
      doubleFields.get(DoubleTelemetryField.TranslationI).disable();
      doubleFields.get(DoubleTelemetryField.TranslationD).disable();
    });
    rotationPID.ifPresentOrElse(pid -> {
      doubleFields.get(DoubleTelemetryField.RotationP).setDefaultValue(pid.getP());
      doubleFields.get(DoubleTelemetryField.RotationI).setDefaultValue(pid.getI());
      doubleFields.get(DoubleTelemetryField.RotationD).setDefaultValue(pid.getD());
    }, () -> {
      doubleFields.get(DoubleTelemetryField.RotationP).disable();
      doubleFields.get(DoubleTelemetryField.RotationI).disable();
      doubleFields.get(DoubleTelemetryField.RotationD).disable();
    });
    // Auto-align drives to a pose, which needs both controllers.
    if (translationPID.isEmpty() || rotationPID.isEmpty()) {
      doubleFields.get(DoubleTelemetryField.AutoAlignPoseX).disable();
      doubleFields.get(DoubleTelemetryField.AutoAlignPoseY).disable();
      doubleFields.get(DoubleTelemetryField.AutoAlignPoseRotation).disable();
      boolFields.get(BooleanTelemetryField.AutoAlignEnabled).disable();
    }

    // Only publish the maximum wheel velocity when the drive has one.
    cfg.getMaximumWheelLinearVelocity().ifPresentOrElse(
        v -> doubleFields.get(DoubleTelemetryField.MaximumWheelVelocity).setDefaultValue(v.in(MetersPerSecond)),
        () -> doubleFields.get(DoubleTelemetryField.MaximumWheelVelocity).disable());

    var driveMotor = drive.getWheels()[0].getDriveMotorController();
    driveMotor.getConfig().getPID(driveMotor.getClosedLoopControllerSlot()).ifPresent(pid -> {
      doubleFields.get(DoubleTelemetryField.WheelsDriveP).setDefaultValue(pid.getP());
      doubleFields.get(DoubleTelemetryField.WheelsDriveI).setDefaultValue(pid.getI());
      doubleFields.get(DoubleTelemetryField.WheelsDriveD).setDefaultValue(pid.getD());
    });
    driveMotor.getConfig().getSimpleFeedforward(driveMotor.getClosedLoopControllerSlot()).ifPresent(ff -> {
      doubleFields.get(DoubleTelemetryField.WheelsDriveKs).setDefaultValue(ff.getKs());
      doubleFields.get(DoubleTelemetryField.WheelsDriveKv).setDefaultValue(ff.getKv());
      doubleFields.get(DoubleTelemetryField.WheelsDriveKa).setDefaultValue(ff.getKa());
    });
    return doubleFields;
  }

  /**
   * Get the configured boolean fields.
   *
   * @return Configured {@link BooleanTelemetry} for each {@link BooleanTelemetryField}
   */
  public Map<BooleanTelemetryField, BooleanTelemetry<BooleanTelemetryField>> getBoolFields() {
    return boolFields;
  }

  /**
   * Enables the pose logging.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withPose() {
    structFields.get(StructTelemetryField.Pose).enable();
    return this;
  }

  /**
   * Enables logging the robot's rotation from odometry at {@code rotation}.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withRotation() {
    structFields.get(StructTelemetryField.Rotation).enable();
    return this;
  }

  /**
   * Enables logging the gyro's rotation at {@code gyro}.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withGyro() {
    structFields.get(StructTelemetryField.Gyro).enable();
    return this;
  }

  /**
   * Enables the maximum wheel velocity logging. Only published when the drive has a maximum wheel
   * speed, from
   * {@link yams.core.mechanisms.config.MecanumDriveConfig#withMaximumWheelSpeed(org.wpilib.units.measure.LinearVelocity)}.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withMaximumWheelVelocity() {
    doubleFields.get(DoubleTelemetryField.MaximumWheelVelocity).enable();
    return this;
  }

  /**
   * Enables the last-commanded desired robot relative chassis speeds logging.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withDesiredRobotRelativeChassisSpeeds() {
    structFields.get(StructTelemetryField.DesiredRobotRelativeChassisSpeeds).enable();
    return this;
  }

  /**
   * Enables the measured robot relative chassis speeds logging.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withCurrentRobotRelativeChassisSpeeds() {
    structFields.get(StructTelemetryField.CurrentRobotRelativeChassisSpeeds).enable();
    return this;
  }

  /**
   * Enables the measured field relative chassis speeds logging.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withFieldRelativeChassisSpeeds() {
    structFields.get(StructTelemetryField.FieldRelativeChassisSpeeds).enable();
    return this;
  }

  /**
   * Enables the last-commanded wheel velocities logging.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withDesiredWheelVelocities() {
    structFields.get(StructTelemetryField.DesiredWheelVelocities).enable();
    return this;
  }

  /**
   * Enables the measured wheel velocities logging.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withCurrentWheelVelocities() {
    structFields.get(StructTelemetryField.CurrentWheelVelocities).enable();
    return this;
  }

  /**
   * Enables the wheel positions (distance each wheel has driven) logging.
   *
   * @return {@link MecanumDriveTelemetryConfig} for chaining.
   */
  public MecanumDriveTelemetryConfig withWheelPositions() {
    structFields.get(StructTelemetryField.WheelPositions).enable();
    return this;
  }

  /**
   * Escape hatch for unimplemented fields which should be enabled or disabled.
   *
   * @param field Field to configure
   * @param value Enable on true, Disable on false.
   * @return {@link MecanumDriveTelemetryConfig} for chaining
   */
  public MecanumDriveTelemetryConfig withCustom(DoubleTelemetryField field, boolean value) {
    if (value) {
      doubleFields.get(field).enable();
    } else {
      doubleFields.get(field).disable();
    }
    return this;
  }

  /**
   * Escape hatch for unimplemented fields which should be enabled or disabled.
   *
   * @param field Field to configure
   * @param value Enable on true, Disable on false.
   * @return {@link MecanumDriveTelemetryConfig} for chaining
   */
  public MecanumDriveTelemetryConfig withCustom(StructTelemetryField field, boolean value) {
    if (value) {
      structFields.get(field).enable();
    } else {
      structFields.get(field).disable();
    }
    return this;
  }

  /**
   * Escape hatch for unimplemented fields which should be enabled or disabled.
   *
   * @param field Field to configure
   * @param value Enable on true, Disable on false.
   * @return {@link MecanumDriveTelemetryConfig} for chaining
   */
  public MecanumDriveTelemetryConfig withCustom(BooleanTelemetryField field, boolean value) {
    if (value) {
      boolFields.get(field).enable();
    } else {
      boolFields.get(field).disable();
    }
    return this;
  }
}
