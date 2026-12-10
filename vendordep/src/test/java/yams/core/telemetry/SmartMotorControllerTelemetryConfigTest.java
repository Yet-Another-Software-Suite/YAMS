// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.telemetry;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.util.Map;
import java.util.TreeMap;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import yams.core.telemetry.enums.TelemetryVerbosity;
import yams.helpers.MockHardwareExtension;

/**
 * The {@link SmartMotorControllerTelemetryConfig} constructor that takes a {@link TelemetryVerbosity}
 * turns on the same fields as {@code withTelemetryVerbosity}, so it can be written inline.
 */
public class SmartMotorControllerTelemetryConfigTest {

  @BeforeEach
  void startTest() {
    MockHardwareExtension.beforeAll();
  }

  @AfterEach
  void endTest() {
    MockHardwareExtension.afterAll();
  }

  /** Each field of a config, by name, and whether it's on. */
  private static Map<String, Boolean> enabledFields(SmartMotorControllerTelemetryConfig config) throws Exception {
    Map<String, Boolean> enabled = new TreeMap<>();
    for (String mapName : new String[] {"doubleFields", "boolFields"}) {
      Field field = SmartMotorControllerTelemetryConfig.class.getDeclaredField(mapName);
      field.setAccessible(true);
      Map<?, ?> fields = (Map<?, ?>) field.get(config);
      for (Map.Entry<?, ?> entry : fields.entrySet()) {
        Object telemetry = entry.getValue();
        boolean on = telemetry instanceof DoubleTelemetry<?> d ? d.isEnabled() : ((BooleanTelemetry<?>) telemetry).isEnabled();
        enabled.put(mapName + "." + entry.getKey(), on);
      }
    }
    return enabled;
  }

  @ParameterizedTest
  @EnumSource(TelemetryVerbosity.class)
  void constructorTurnsOnTheSameFieldsAsWithTelemetryVerbosity(TelemetryVerbosity verbosity) throws Exception {
    assertEquals(
        enabledFields(new SmartMotorControllerTelemetryConfig().withTelemetryVerbosity(verbosity)),
        enabledFields(new SmartMotorControllerTelemetryConfig(verbosity)));
  }

  @Test
  void constructorTurnsFieldsOn() throws Exception {
    assertTrue(enabledFields(new SmartMotorControllerTelemetryConfig(TelemetryVerbosity.HIGH)).containsValue(true));
    assertFalse(enabledFields(new SmartMotorControllerTelemetryConfig()).containsValue(true));
  }

  @Test
  void constructorChainsLikeTheBuilder() {
    SmartMotorControllerTelemetryConfig config =
        new SmartMotorControllerTelemetryConfig(TelemetryVerbosity.MID).withDataLogName("Arm/ArmMotor").withoutNetworkTables();
    assertEquals("Arm/ArmMotor", config.getDataLogName().orElseThrow());
    assertFalse(config.getNT4Enabled());
  }
}
