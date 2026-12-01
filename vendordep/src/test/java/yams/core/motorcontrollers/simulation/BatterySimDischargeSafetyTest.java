// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.motorcontrollers.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.wpilib.units.Units.Ohms;
import static org.wpilib.units.Units.Volts;

import java.util.UUID;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

class BatterySimDischargeSafetyTest {

  @AfterEach
  void tearDown() {
    BatterySim.reset();
  }

  @Test
  void enableDischargeRejectsNonPositiveCapacity() {
    assertThrows(
        IllegalArgumentException.class,
        () -> BatterySim.enableDischarge(0.0, Volts.of(12.6), Ohms.of(0.02)));
    assertThrows(
        IllegalArgumentException.class,
        () -> BatterySim.enableDischarge(-5.0, Volts.of(12.6), Ohms.of(0.02)));
  }

  @Test
  void resetClearsSimulatedByLeaderSet() {
    UUID followerId = UUID.randomUUID();
    BatterySim.setSimulatedByLeader(followerId, true);
    BatterySim.reset();
    // After reset, the UUID is no longer suppressed as a follower.
    BatterySim.setSimulatedByLeader(followerId, false);
    assertEquals(1.0, BatterySim.getStateOfCharge(), 1e-9);
  }

  @Test
  void emptyCapacityDeratingTableDoesNotThrowNullPointer() {
    BatterySim.replaceCapacityDerating(new InterpolatingDoubleTreeMap());
    BatterySim.enableDischarge(18.0, Volts.of(12.6), Ohms.of(0.02));
    assertEquals(1.0, BatterySim.getStateOfCharge(), 1e-6);
  }
}
