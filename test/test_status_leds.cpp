// Copyright (c) 2026 studica_vmxpi_ros2 contributors
// SPDX-License-Identifier: Apache-2.0

#include <limits>

#include "gtest/gtest.h"
#include "studica_vmxpi_ros2/status_leds.hpp"

namespace leds = studica_vmxpi_ros2::status_leds;
namespace gate = studica_vmxpi_ros2::local_enable_gate;

TEST(StatusLeds, EachStateHasItsOwnPattern)
{
  auto waiting = leds::leds_for(gate::GateState::WAITING_FOR_SAFE_RELEASE);
  EXPECT_EQ(waiting.green, leds::Pattern::OFF);
  EXPECT_EQ(waiting.red, leds::Pattern::SLOW_BLINK);

  auto ready = leds::leds_for(gate::GateState::READY);
  EXPECT_EQ(ready.green, leds::Pattern::SLOW_BLINK);
  EXPECT_EQ(ready.red, leds::Pattern::OFF);

  auto armed = leds::leds_for(gate::GateState::ENABLED);
  EXPECT_EQ(armed.green, leds::Pattern::SOLID);
  EXPECT_EQ(armed.red, leds::Pattern::OFF);

  auto fault = leds::leds_for(gate::GateState::FAULT_LATCHED);
  EXPECT_EQ(fault.green, leds::Pattern::OFF);
  EXPECT_EQ(fault.red, leds::Pattern::FAST_BLINK);
}

TEST(StatusLeds, BlinkTiming)
{
  EXPECT_FALSE(leds::lit(leds::Pattern::OFF, 0.1));
  EXPECT_TRUE(leds::lit(leds::Pattern::SOLID, 0.7));
  EXPECT_TRUE(leds::lit(leds::Pattern::SLOW_BLINK, 10.2));
  EXPECT_FALSE(leds::lit(leds::Pattern::SLOW_BLINK, 10.7));
  EXPECT_TRUE(leds::lit(leds::Pattern::FAST_BLINK, 10.05));
  EXPECT_FALSE(leds::lit(leds::Pattern::FAST_BLINK, 10.2));
  EXPECT_TRUE(leds::lit(leds::Pattern::FAST_BLINK, 10.3));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(leds::lit(leds::Pattern::FAST_BLINK, nan));
  EXPECT_TRUE(leds::lit(leds::Pattern::SOLID, nan));
}
