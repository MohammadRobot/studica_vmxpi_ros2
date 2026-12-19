// Copyright (c) 2026 studica_vmxpi_ros2 contributors
// SPDX-License-Identifier: Apache-2.0
//
// Physical status-LED patterns for the optional green (Start) and red (Stop)
// panel LEDs. Indicators only report state; they never authorize motion.

#ifndef STUDICA_VMXPI_ROS2__STATUS_LEDS_HPP_
#define STUDICA_VMXPI_ROS2__STATUS_LEDS_HPP_

#include <cmath>

#include "studica_vmxpi_ros2/local_enable_gate.hpp"

namespace studica_vmxpi_ros2::status_leds
{

enum class Pattern
{
  OFF,
  SOLID,
  SLOW_BLINK,  // 1 Hz
  FAST_BLINK,  // 4 Hz
};

struct Leds
{
  Pattern green{Pattern::OFF};
  Pattern red{Pattern::OFF};
};

// Starting up / waiting: red slow blink. Ready: green slow blink.
// Armed: green solid. Fault: red fast blink.
inline Leds leds_for(local_enable_gate::GateState state) noexcept
{
  switch (state) {
    case local_enable_gate::GateState::WAITING_FOR_SAFE_RELEASE:
      return {Pattern::OFF, Pattern::SLOW_BLINK};
    case local_enable_gate::GateState::READY:
      return {Pattern::SLOW_BLINK, Pattern::OFF};
    case local_enable_gate::GateState::ENABLED:
      return {Pattern::SOLID, Pattern::OFF};
    case local_enable_gate::GateState::FAULT_LATCHED:
      return {Pattern::OFF, Pattern::FAST_BLINK};
  }
  return {Pattern::OFF, Pattern::FAST_BLINK};
}

// Whether a pattern is lit at monotonic time `now_sec`.
inline bool lit(Pattern pattern, double now_sec) noexcept
{
  if (!std::isfinite(now_sec)) {
    return pattern == Pattern::SOLID;
  }
  switch (pattern) {
    case Pattern::OFF:
      return false;
    case Pattern::SOLID:
      return true;
    case Pattern::SLOW_BLINK:
      return std::fmod(now_sec, 1.0) < 0.5;
    case Pattern::FAST_BLINK:
      return std::fmod(now_sec, 0.25) < 0.125;
  }
  return false;
}

}  // namespace studica_vmxpi_ros2::status_leds

#endif  // STUDICA_VMXPI_ROS2__STATUS_LEDS_HPP_
