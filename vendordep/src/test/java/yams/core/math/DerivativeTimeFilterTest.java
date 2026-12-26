// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yams.core.math;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.Microseconds;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import java.util.concurrent.atomic.AtomicLong;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.system.RobotController;

class DerivativeTimeFilterTest {
  @AfterEach
  void restoreTheClock() {
    RobotController.setTimeSource(RobotController::getMonotonicTime);
  }

  /** The time between calls is measured with WPILib's clock, which counts nanoseconds. */
  @Test
  void measuresTheTimeBetweenCalls() {
    final AtomicLong nanos = new AtomicLong(1_000_000_000L);
    RobotController.setTimeSource(nanos::get);
    final DerivativeTimeFilter filter = new DerivativeTimeFilter(0, Milliseconds.of(20));
    double value = 0;
    for (int loop = 0; loop < 5; loop++) {
      // 3 units per second, sampled every 25 ms.
      nanos.addAndGet(25_000_000L);
      value += 3 * 0.025;
      assertEquals(3, filter.derivative(value) * Seconds.of(1).in(Microseconds), 1e-6);
    }
  }

  /** Given the time since the last call, it uses that instead. */
  @Test
  void usesTheGivenTime() {
    final AtomicLong nanos = new AtomicLong(1_000_000_000L);
    RobotController.setTimeSource(nanos::get);
    final DerivativeTimeFilter filter = new DerivativeTimeFilter(0, Milliseconds.of(20));
    nanos.addAndGet(25_000_000L);
    assertEquals(3, filter.derivative(3 * 0.02, Milliseconds.of(20)) * Seconds.of(1).in(Microseconds), 1e-6);
  }

  /** A call a moment too early is not counted, so the next one covers the time of both. */
  @Test
  void countsTheTimeOfACallThatCameTooEarly() {
    final AtomicLong nanos = new AtomicLong(1_000_000_000L);
    RobotController.setTimeSource(nanos::get);
    final DerivativeTimeFilter filter = new DerivativeTimeFilter(0, Milliseconds.of(20));
    double time = 0;
    double last = 0;
    // 3 units per second, called every 20 ms, but the first call comes 1 ms early.
    for (final double at : new double[] {0.019, 0.039, 0.059, 0.079}) {
      nanos.addAndGet(Math.round((at - time) * 1e9));
      time = at;
      last = filter.derivative(3 * at, Milliseconds.of(at < 0.02 ? 19 : 20));
      if (at > 0.02) {
        assertEquals(3, last * Seconds.of(1).in(Microseconds), 1e-6, "at " + at + " s");
      }
    }
  }
}
