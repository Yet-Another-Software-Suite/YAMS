// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "yams/motorcontrollers/simulation/ElevatorSimSupplier.hpp"

#include <wpi/driverstation/RobotState.hpp>
#include <wpi/simulation/SystemcoreSim.hpp>

#include "yams/motorcontrollers/SmartMotorController.hpp"
#include "yams/motorcontrollers/simulation/BatterySim.hpp"

namespace yams::motorcontrollers::simulation {

ElevatorSimSupplier::ElevatorSimSupplier(wpi::sim::ElevatorSim& sim, SmartMotorController& smc)
    : m_sim(sim),
      // A mechanism's motors apply each motor controller's own output.
      m_dutyCycleSupplier([&smc] { return smc.GetMechanismDutyCycle(smc.GetDutyCycle()); }),
      m_mechanismDutyCycle([&smc](double dutyCycle) { return smc.GetMechanismDutyCycle(dutyCycle); }),
      m_gearing(smc.GetConfig().GetMotorGearing().value_or(gearing::MechanismGearing::kOne)),
      m_period(smc.GetConfig().GetSimulationPeriod()),
      m_batteryKey(&smc),
      // Based off comment from https://github.com/wpilibsuite/allwpilib/issues/8691
      m_supplyCurrentFilter(wpi::math::LinearFilter<double>::SinglePoleIIR(0.1, m_period)),
      m_rotorAccelFilter(m_period),
      m_circumference(smc.GetConfig().ConvertFromMechanism(wpi::units::turn_t{1.0})) {}

void ElevatorSimSupplier::UpdateSim() {
  if (!IsInputFed()) {
    m_lastInputVoltage =
        wpi::units::volt_t{m_dutyCycleSupplier() * GetMechanismSupplyVoltage().value()};
    m_sim.SetInputVoltage(m_lastInputVoltage);
    wpi::sim::SystemcoreSim::SetVInVoltage(BatterySim::CalculateVoltage(m_batteryKey, GetSupplyCurrent()));
  }
  if (!m_simUpdated) {
    StarveInput();
    if (!wpi::RobotState::IsEnabled()) {
      // A disabled robot's motors get no power, so the mechanism coasts or falls.
      m_lastInputVoltage = wpi::units::volt_t{0};
      m_sim.SetInputVoltage(m_lastInputVoltage);
    }
    // Read before the step, which uses up the input voltage the current is drawn with.
    m_statorCurrent = m_sim.GetMotorCurrent();
    m_supplyCurrent = wpi::units::ampere_t{
        m_supplyCurrentFilter.Calculate(m_dutyCycleSupplier() * m_statorCurrent.value())};
    m_sim.Update(m_period);
    FeedUpdateSim();
  }
}

bool ElevatorSimSupplier::GetUpdatedSim() { return m_simUpdated; }

void ElevatorSimSupplier::FeedUpdateSim() { m_simUpdated = true; }

void ElevatorSimSupplier::StarveUpdateSim() { m_simUpdated = false; }

bool ElevatorSimSupplier::IsInputFed() { return m_inputFed; }

void ElevatorSimSupplier::FeedInput() { m_inputFed = true; }

void ElevatorSimSupplier::StarveInput() { m_inputFed = false; }

void ElevatorSimSupplier::SetMechanismStatorDutyCycle(double dutyCycle) {
  SetMechanismStatorVoltage(wpi::units::volt_t{dutyCycle * GetMechanismSupplyVoltage().value()});
}

wpi::units::volt_t ElevatorSimSupplier::GetMechanismSupplyVoltage() {
  return wpi::sim::SystemcoreSim::GetVInVoltage();
}

wpi::units::volt_t ElevatorSimSupplier::GetMechanismStatorVoltage() { return m_lastInputVoltage; }

void ElevatorSimSupplier::SetMechanismStatorVoltage(wpi::units::volt_t volts) {
  FeedInput();
  // A mechanism's motors apply each motor controller's own output.
  const double supplyVolts = GetMechanismSupplyVoltage().value();
  if (supplyVolts != 0) volts = supplyVolts * wpi::units::volt_t{m_mechanismDutyCycle(volts.value() / supplyVolts)};
  m_lastInputVoltage = volts;
  m_sim.SetInputVoltage(volts);
}

wpi::units::turn_t ElevatorSimSupplier::GetMechanismPosition() { return wpi::units::turn_t{m_sim.GetPosition().value() / m_circumference.value()}; }

wpi::units::turns_per_second_t ElevatorSimSupplier::GetMechanismVelocity() { return wpi::units::turns_per_second_t{m_sim.GetVelocity().value() / m_circumference.value()}; }

wpi::units::turns_per_second_squared_t ElevatorSimSupplier::GetMechanismAcceleration() {
  return GetRotorAcceleration() / m_gearing.GetMechanismToRotorRatio();
}

wpi::units::turn_t ElevatorSimSupplier::GetRotorPosition() {
  return GetMechanismPosition() * m_gearing.GetMechanismToRotorRatio();
}

wpi::units::turns_per_second_t ElevatorSimSupplier::GetRotorVelocity() {
  return GetMechanismVelocity() * m_gearing.GetMechanismToRotorRatio();
}

wpi::units::turns_per_second_squared_t ElevatorSimSupplier::GetRotorAcceleration() {
  return wpi::units::turns_per_second_squared_t{
      m_rotorAccelFilter.Derivative(GetRotorVelocity().value())};
}

void ElevatorSimSupplier::SetMechanismPosition(wpi::units::turn_t angle) { m_sim.SetState(wpi::units::meter_t{angle.value() * m_circumference.value()}, m_sim.GetVelocity()); }

void ElevatorSimSupplier::SetMechanismVelocity(wpi::units::turns_per_second_t velocity) {
  m_sim.SetState(m_sim.GetPosition(),
                 wpi::units::meters_per_second_t{velocity.value() * m_circumference.value()});
}

void ElevatorSimSupplier::SetRotorPosition(wpi::units::turn_t angle) {
  SetMechanismPosition(angle / m_gearing.GetMechanismToRotorRatio());
}

void ElevatorSimSupplier::SetRotorVelocity(wpi::units::turns_per_second_t velocity) {
  SetMechanismVelocity(velocity / m_gearing.GetMechanismToRotorRatio());
}

wpi::units::ampere_t ElevatorSimSupplier::GetStatorCurrent() { return m_statorCurrent; }

wpi::units::ampere_t ElevatorSimSupplier::GetSupplyCurrent() {
  // For a BLDC driven by a switching converter, power is conserved across the duty-cycle
  // transformation, so supplyCurrent = dutyCycle * statorCurrent.
  // It is filtered once per step, in UpdateSim().
  return m_supplyCurrent;
}

}  // namespace yams::motorcontrollers::simulation
