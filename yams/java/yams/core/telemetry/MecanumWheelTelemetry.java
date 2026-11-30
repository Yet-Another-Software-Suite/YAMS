// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.telemetry;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import java.util.Map;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import yams.core.mechanisms.mecanum.MecanumWheel;

/**
 * Mecanum wheel telemetry.
 *
 * <p>Publishes the wheel's velocity and distance driven to NetworkTables and/or a WPILib DataLog,
 * and wires the drive {@link yams.core.motorcontrollers.SmartMotorController}'s own telemetry under
 * the same wheel subtable, {@code Mechanisms/<drive>/wheels/<wheel>}.
 *
 * <p>This class is managed internally by {@link MecanumWheel}. Configure it through
 * {@link yams.core.mechanisms.config.MecanumWheelConfig#withTelemetry(String, MecanumWheelTelemetryConfig)}
 * or
 * {@link yams.core.mechanisms.config.MecanumWheelConfig#withTelemetry(String, yams.core.telemetry.enums.TelemetryVerbosity)}.
 */
public class MecanumWheelTelemetry {
  private final MecanumWheelTelemetryConfig                                m_config;
  private Map<DoubleTelemetryField, DoubleTelemetry<DoubleTelemetryField>> m_doubleTelemetry;
  private NetworkTable                                                     m_dataNt;
  private NetworkTable                                                     m_tuningNt;

  /**
   * Create MecanumWheel telemetry for logging in NetworkTables and DataLog.
   *
   * @param config {@link MecanumWheelTelemetryConfig} to apply.
   */
  public MecanumWheelTelemetry(MecanumWheelTelemetryConfig config) {
    m_config = config;
  }

  /**
   * Setup telemetry for the wheel.
   *
   * @param mechName Telemetry name of the parent {@link yams.core.mechanisms.mecanum.MecanumDrive}.
   * @param wheel    {@link MecanumWheel} to use for telemetry.
   */
  public void setupTelemetry(String mechName, MecanumWheel wheel) {
    m_dataNt = NetworkTableInstance.getDefault().getTable("Mechanisms").getSubTable(mechName).getSubTable("wheels").getSubTable(wheel.getName());
    m_tuningNt = NetworkTableInstance.getDefault().getTable("Tuning").getSubTable(mechName).getSubTable("wheels").getSubTable(wheel.getName());
    m_doubleTelemetry = m_config.getDoubleFields();
    for (Map.Entry<DoubleTelemetryField, DoubleTelemetry<DoubleTelemetryField>> entry : m_doubleTelemetry.entrySet()) {
      var dt = entry.getValue();
      if (!dt.enabled) {
        continue;
      }
      if (m_config.getNT4Enabled()) {
        dt.setupNetworkTables(m_dataNt, m_tuningNt);
      }
      m_config.getDataLogName().ifPresent(dt::setupDataLog);
    }
    wheel.getDriveMotorController().setupTelemetry(m_dataNt, m_tuningNt);
  }

  /**
   * Publish telemetry to NetworkTables and DataLog.
   *
   * @param wheel {@link MecanumWheel} to publish telemetry from.
   */
  public void publish(MecanumWheel wheel) {
    for (Map.Entry<DoubleTelemetryField, DoubleTelemetry<DoubleTelemetryField>> entry : m_doubleTelemetry.entrySet()) {
      var dt = entry.getValue();
      if (!dt.enabled) {
        continue;
      }
      switch (dt.getField()) {
        case Velocity -> dt.set(wheel.getVelocity().in(MetersPerSecond));
        case Distance -> dt.set(wheel.getDistance().in(Meters));
      }
    }
  }

  /** Close and unpublish telemetry. */
  public void close() {
    if (m_doubleTelemetry != null) {
      for (Map.Entry<DoubleTelemetryField, DoubleTelemetry<DoubleTelemetryField>> entry : m_doubleTelemetry.entrySet()) {
        entry.getValue().close();
      }
    }
  }

  /** Double telemetry field for {@link MecanumWheel}s. */
  public enum DoubleTelemetryField {
    /** Measured velocity of the wheel, in meters per second. */
    Velocity("velocity", 0, false, "meters_per_second"),
    /** Distance driven by the wheel, in meters. */
    Distance("distance", 0, false, "meters");

    /** Default value of the double telemetry field. */
    private final double  defaultVal;
    /** Key that the telemetry is stored at. */
    private final String  key;
    /** Tunable field? */
    private final boolean tunable;
    /** Unit of the telemetry field. */
    private final String  unit;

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
}
