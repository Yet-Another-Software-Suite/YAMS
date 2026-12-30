// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#pragma once

#include <wpi/framework/TimedRobot.hpp>
#include <wpi/commands2/CommandPtr.hpp>

#include <optional>

#include "RobotContainer.h"

class Robot : public wpi::TimedRobot {
 public:
  Robot();
  void RobotPeriodic() override;
  void DisabledStart() override;
  void DisabledPeriodic() override;
  void AutonomousStart() override;
  void AutonomousPeriodic() override;
  void TeleopStart() override;
  void TeleopPeriodic() override;
  void UtilityStart() override;
  void UtilityPeriodic() override;
  void SimulationStart() override;
  void SimulationPeriodic() override;

 private:
  // Have it empty by default so that if testing teleop it
  // doesn't have undefined behavior and potentially crash.
  std::optional<wpi::cmd::CommandPtr> m_autonomousCommand;

  RobotContainer m_container;
};
