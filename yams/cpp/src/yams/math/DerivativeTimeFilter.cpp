// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "yams/math/DerivativeTimeFilter.hpp"

#include <wpi/system/RobotController.hpp>
#include <wpi/units/time.hpp>

namespace yams::math {

DerivativeTimeFilter::DerivativeTimeFilter(double initial, wpi::units::second_t debouncerPeriod)
    : m_last(initial),
      m_lastTimeNanos(wpi::RobotController::GetTime()),
      m_debouncePeriod(debouncerPeriod) {
  m_debouncer.Start();
}

DerivativeTimeFilter::DerivativeTimeFilter(wpi::units::second_t debouncerPeriod)
    : m_debouncePeriod(debouncerPeriod) {
  m_debouncer.Start();
}

double DerivativeTimeFilter::Derivative(double current, wpi::units::second_t dt) {
  if (m_debouncer.AdvanceIfElapsed(m_debouncePeriod)) {
    double derivative = (current - m_last) / dt.value();
    m_last = current;
    m_value = derivative;
    return derivative;
  }
  return m_value;
}

double DerivativeTimeFilter::Derivative(double current) {
  if (m_debouncer.HasElapsed(m_debouncePeriod)) {
    int64_t currentTimeNanos = wpi::RobotController::GetTime();
    double deriv = Derivative(
        current,
        wpi::units::nanosecond_t{static_cast<double>(currentTimeNanos - m_lastTimeNanos)});
    m_lastTimeNanos = currentTimeNanos;
    return deriv;
  }
  return m_value;
}

}  // namespace yams::math
