// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <string>
#include <thread>

#include "yams/mechanisms/SmartMechanism.hpp"
#include "yams/motorcontrollers/SmartMotorController.hpp"

namespace yams::test {

/**
 * Step the mechanism's simulation from its own thread every millisecond, as a Notifier does, while the robot loop
 * drives its motor, reads it and runs UpdateTelemetry() 300 times. Fails if the loop takes over 30 s, ending the test
 * run instead of hanging it, if the loop throws, or if the simulation never stepped.
 */
inline void CheckMechanismNeverLocksUp(mechanisms::SmartMechanism& mechanism,
                                       motorcontrollers::SmartMotorController* smc) {
  std::atomic<bool> running{true};
  std::atomic<int> simSteps{0};
  std::thread simulation([&] {
    while (running) {
      mechanism.SimIterate();
      ++simSteps;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });
  auto loop = std::async(std::launch::async, [&] {
    for (int i = 0; i < 300; ++i) {
      smc->SetDutyCycle(i % 100 < 50 ? 0.2 : -0.2);
      (void)smc->GetMechanismPosition();
      (void)smc->GetMechanismVelocity();
      mechanism.UpdateTelemetry();
      (void)mechanism.GetPose3d();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  });
  if (loop.wait_for(std::chrono::seconds(30)) != std::future_status::ready) {
    std::fprintf(stderr, "%s: the robot loop locked up while the simulation stepped\n",
                 mechanism.GetName().c_str());
    std::fflush(stderr);
    std::_Exit(1);
  }
  running = false;
  simulation.join();
  CHECK_NOTHROW(loop.get());
  CHECK(simSteps > 0);
}

}  // namespace yams::test
