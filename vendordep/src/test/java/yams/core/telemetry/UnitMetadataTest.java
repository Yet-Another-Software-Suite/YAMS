// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.telemetry;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import yams.helpers.MockHardwareExtension;

/**
 * AdvantageScope and Elastic label and convert a field from its {@code "unit"} topic metadata. The
 * DataLog entry's metadata is checked in {@link DataLogTimestampTest}, which already writes a log.
 */
public class UnitMetadataTest {
  private NetworkTableInstance inst;

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
    inst = NetworkTableInstance.create();
  }

  @AfterEach
  void endTest() {
    inst.close();
    MockHardwareExtension.afterAll();
  }

  @Test
  void topicsCarryTheUnit() {
    NetworkTable data = inst.getTable("Data");
    NetworkTable tuning = inst.getTable("Tuning");

    DoubleTelemetry<String> measured = new DoubleTelemetry<>("position", 0, "position", false, "meters");
    measured.enable();
    measured.setupNetworkTables(data, tuning);
    DoubleTelemetry<String> tunable = new DoubleTelemetry<>("limit", 0, "limit", true, "amps");
    tunable.enable();
    tunable.setupNetworkTables(data, tuning);
    DoubleTelemetry<String> unitless = new DoubleTelemetry<>("kP", 0, "kP", true, "none");
    unitless.enable();
    unitless.setupNetworkTables(data, tuning);

    assertEquals("\"meters\"", data.getTopic("position").getProperty("unit"));
    assertEquals("\"amps\"", tuning.getTopic("limit").getProperty("unit"));
    assertEquals("null", tuning.getTopic("kP").getProperty("unit"));
  }
}
