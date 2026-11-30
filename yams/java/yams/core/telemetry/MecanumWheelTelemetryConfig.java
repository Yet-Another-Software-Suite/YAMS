// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.telemetry;

import java.util.Arrays;
import java.util.Map;
import java.util.Optional;
import java.util.stream.Collectors;
import yams.core.mechanisms.mecanum.MecanumWheel;
import yams.core.telemetry.MecanumWheelTelemetry.DoubleTelemetryField;
import yams.core.telemetry.enums.TelemetryVerbosity;

/**
 * Mecanum wheel telemetry configuration.
 *
 * <p>Selects which {@link MecanumWheel} fields are published to NetworkTables and/or DataLog. Every
 * field is disabled by default; enable them one by one or with {@link #withTelemetryVerbosity}.
 *
 * <pre>{@code
 * MecanumWheelTelemetryConfig telemetryCfg = new MecanumWheelTelemetryConfig()
 *     .withVelocity()
 *     .withDistance();
 * }</pre>
 */
public class MecanumWheelTelemetryConfig {
  /** DataLog entry name. */
  private Optional<String> dataLogName = Optional.empty();
  /** Enable telemetry over network tables. */
  private boolean NT4Telemetry = true;
  /** {@link DoubleTelemetryField}s to enable or disable. */
  private final Map<DoubleTelemetryField, DoubleTelemetry<DoubleTelemetryField>> doubleFields = Arrays.stream(DoubleTelemetryField.values()).collect(Collectors.toMap(e -> e, DoubleTelemetryField::create));

  /** Default constructor. */
  public MecanumWheelTelemetryConfig() {
  }

  /**
   * Constructor with verbosity preset.
   *
   * @param verbosity {@link TelemetryVerbosity} to use.
   */
  public MecanumWheelTelemetryConfig(TelemetryVerbosity verbosity) {
    withTelemetryVerbosity(verbosity);
  }

  /**
   * Set up a DataLog entry for this {@link MecanumWheel}.
   *
   * @param dataLogName DataLog entry name.
   * @return {@link MecanumWheelTelemetryConfig} for chaining.
   */
  public MecanumWheelTelemetryConfig withDataLogName(String dataLogName) {
    this.dataLogName = Optional.ofNullable(dataLogName);
    return this;
  }

  /**
   * Enable or disable NT4 Telemetry.
   *
   * @param NT4Telemetry NT4 Boolean
   * @return {@link MecanumWheelTelemetryConfig} for chaining.
   */
  public MecanumWheelTelemetryConfig withNetworkTables(boolean NT4Telemetry) {
    this.NT4Telemetry = NT4Telemetry;
    return this;
  }

  /**
   * Disable NetworkTable output.
   *
   * @return {@link MecanumWheelTelemetryConfig} for chaining.
   */
  public MecanumWheelTelemetryConfig withoutNetworkTables() {
    this.NT4Telemetry = false;
    return this;
  }

  /**
   * Setup with {@link TelemetryVerbosity}.
   *
   * @param verbosity {@link TelemetryVerbosity} to use.
   * @return {@link MecanumWheelTelemetryConfig} for chaining.
   */
  public MecanumWheelTelemetryConfig withTelemetryVerbosity(TelemetryVerbosity verbosity) {
    switch (verbosity) {
      case HIGH:
        doubleFields.get(DoubleTelemetryField.Distance).enable();
      case MID:
      case LOW:
        doubleFields.get(DoubleTelemetryField.Velocity).enable();
    }
    return this;
  }

  /**
   * Get the entry name for the {@link MecanumWheel} in DataLog.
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
   * Get the configured double fields.
   *
   * @return Configured {@link DoubleTelemetry} for each {@link DoubleTelemetryField}.
   */
  public Map<DoubleTelemetryField, DoubleTelemetry<DoubleTelemetryField>> getDoubleFields() {
    return doubleFields;
  }

  /**
   * Enables the wheel velocity logging.
   *
   * @return {@link MecanumWheelTelemetryConfig} for chaining.
   */
  public MecanumWheelTelemetryConfig withVelocity() {
    doubleFields.get(DoubleTelemetryField.Velocity).enable();
    return this;
  }

  /**
   * Enables the wheel distance logging.
   *
   * @return {@link MecanumWheelTelemetryConfig} for chaining.
   */
  public MecanumWheelTelemetryConfig withDistance() {
    doubleFields.get(DoubleTelemetryField.Distance).enable();
    return this;
  }

  /**
   * Escape hatch for unimplemented fields which should be enabled or disabled.
   *
   * @param field Field to configure
   * @param value Enable on true, Disable on false.
   * @return {@link MecanumWheelTelemetryConfig} for chaining
   */
  public MecanumWheelTelemetryConfig withCustom(DoubleTelemetryField field, boolean value) {
    if (value) {
      doubleFields.get(field).enable();
    } else {
      doubleFields.get(field).disable();
    }
    return this;
  }
}
