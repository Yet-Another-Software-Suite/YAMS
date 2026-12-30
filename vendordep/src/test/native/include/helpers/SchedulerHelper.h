// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

// Mirrors Java SchedulerPumpHelper + TestWithScheduler.
// Pumps the WPILib CommandScheduler in fixed 20 ms steps for a given
// duration, advancing HAL simulation time each step.
//
// The simulated clock is paused and stepped by hand meanwhile. A simulated SPARK runs its firmware on
// that clock, and only when a paused clock is stepped (REVLib 2027.0.0-beta-1).

#include <chrono>
#include <functional>
#include <thread>
#include <wpi/commands2/Command.hpp>
#include <wpi/commands2/CommandScheduler.hpp>
#include <wpi/simulation/SimHooks.hpp>
#include <wpi/units/time.hpp>

namespace yams::test {

/** Pauses the simulated clock for as long as it exists. */
struct PausedClock {
  PausedClock() { wpi::sim::PauseTiming(); }
  ~PausedClock() { wpi::sim::ResumeTiming(); }
  PausedClock(const PausedClock&) = delete;
  PausedClock& operator=(const PausedClock&) = delete;
};

/**
 * Let simulated devices run for 200 ms without moving a mechanism, so a SPARK reports where its
 * encoder starts. REVLib turns on the encoder's status frame when the encoder is first read, so read
 * it before this.
 */
inline void LetDevicesRun() {
  const PausedClock pausedClock;
  for (int i = 0; i < 10; ++i) {
    wpi::sim::StepTiming(wpi::units::millisecond_t{20.0});
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

/** Let simulated devices run, as above, once the motor controller's encoder has been read. */
template <typename MotorController>
void LetDevicesRun(MotorController& motorController) {
  motorController.GetMechanismPosition();
  LetDevicesRun();
}

class SchedulerHelper {
 public:
  static void Schedule(wpi::cmd::Command* cmd) {
    wpi::cmd::CommandScheduler::GetInstance().Schedule(cmd);
  }

  // Run the scheduler for `duration`, calling `cycleCallback` at the end of
  // each 20 ms step.  Pass nullptr for cycleCallback to omit the callback.
  static void RunForDuration(wpi::units::second_t duration,
                             std::function<void()> cycleCallback = nullptr, int heartbeatMs = 20) {
    const PausedClock pausedClock;
    int steps = static_cast<int>(wpi::units::millisecond_t{duration}.value() / heartbeatMs);
    for (int i = 0; i < steps; ++i) {
      wpi::cmd::CommandScheduler::GetInstance().Run();
      wpi::sim::StepTiming(wpi::units::millisecond_t{static_cast<double>(heartbeatMs)});
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      if (cycleCallback) cycleCallback();
    }
  }

  static void Enable() { wpi::cmd::CommandScheduler::GetInstance().Enable(); }

  static void CancelAll() { wpi::cmd::CommandScheduler::GetInstance().CancelAll(); }
};

}  // namespace yams::test
