// Copyright 2026 Odin-Nav-Stack2 contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <stdexcept>

#include "sdk_command/velocity_policy.hpp"

using sdk_command::VelocityConfig;
using sdk_command::VelocityPolicy;
using namespace std::chrono_literals;

namespace
{
const auto kStart = VelocityPolicy::TimePoint{} + 100s;

void expectZero(const sdk_command::CommandSample & sample)
{
  EXPECT_DOUBLE_EQ(sample.velocity.vx, 0.0);
  EXPECT_DOUBLE_EQ(sample.velocity.vy, 0.0);
  EXPECT_DOUBLE_EQ(sample.velocity.wz, 0.0);
}
}  // namespace

TEST(VelocityPolicy, StartupHasNoMotion)
{
  VelocityPolicy policy{VelocityConfig{}};
  EXPECT_TRUE(policy.enabled());
  EXPECT_TRUE(policy.sample(kStart).timed_out);
  EXPECT_FALSE(policy.sample(kStart).ever_received);
  expectZero(policy.sample(kStart));
}

TEST(VelocityPolicy, ClampsAllThreeAxesLikeSw01)
{
  VelocityConfig config;
  config.max_linear_vel = 0.6;
  config.max_angular_vel = 0.4;
  VelocityPolicy policy{config};
  policy.receive({2.0, -3.0, 8.0}, kStart);
  const auto sample = policy.sample(kStart);
  EXPECT_FALSE(sample.timed_out);
  EXPECT_DOUBLE_EQ(sample.velocity.vx, 0.6);
  EXPECT_DOUBLE_EQ(sample.velocity.vy, -0.6);
  EXPECT_DOUBLE_EQ(sample.velocity.wz, 0.4);
  policy.receive({-2.0, 3.0, -8.0}, kStart);
  EXPECT_DOUBLE_EQ(policy.sample(kStart).velocity.vx, -0.6);
  EXPECT_DOUBLE_EQ(policy.sample(kStart).velocity.vy, 0.6);
  EXPECT_DOUBLE_EQ(policy.sample(kStart).velocity.wz, -0.4);
}

TEST(VelocityPolicy, NonfiniteComponentsBecomeZero)
{
  VelocityPolicy policy{VelocityConfig{}};
  policy.receive({std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}, kStart);
  expectZero(policy.sample(kStart));
  policy.receive({0.2, std::numeric_limits<double>::quiet_NaN(), -0.3}, kStart);
  EXPECT_DOUBLE_EQ(policy.sample(kStart).velocity.vx, 0.2);
  EXPECT_DOUBLE_EQ(policy.sample(kStart).velocity.vy, 0.0);
  EXPECT_DOUBLE_EQ(policy.sample(kStart).velocity.wz, -0.3);
}

TEST(VelocityPolicy, TimeoutBoundaryAndRecovery)
{
  VelocityPolicy policy{VelocityConfig{}};
  policy.receive({0.4, -0.3, 0.2}, kStart);
  EXPECT_DOUBLE_EQ(policy.sample(kStart + 499ms).velocity.vx, 0.4);
  EXPECT_TRUE(policy.sample(kStart + 500ms).timed_out);
  expectZero(policy.sample(kStart + 500ms));
  expectZero(policy.sample(kStart + 50s));
  policy.receive({-0.2, 0.5, -0.7}, kStart + 50s);
  EXPECT_FALSE(policy.sample(kStart + 50s).timed_out);
  EXPECT_DOUBLE_EQ(policy.sample(kStart + 50s).velocity.vy, 0.5);
}

TEST(VelocityPolicy, OptionalDecayScalesAllAxes)
{
  VelocityConfig config;
  config.cmd_vel_decay_window = 0.2;
  VelocityPolicy policy{config};
  policy.receive({0.8, -0.6, 0.4}, kStart);
  EXPECT_DOUBLE_EQ(policy.sample(kStart + 250ms).velocity.vx, 0.8);
  const auto sample = policy.sample(kStart + 400ms);
  EXPECT_NEAR(sample.velocity.vx, 0.4, 1e-12);
  EXPECT_NEAR(sample.velocity.vy, -0.3, 1e-12);
  EXPECT_NEAR(sample.velocity.wz, 0.2, 1e-12);
  expectZero(policy.sample(kStart + 500ms));
}

TEST(VelocityPolicy, DisableAndReenableCannotReplay)
{
  VelocityPolicy policy{VelocityConfig{}};
  policy.receive({0.8, 0.6, 0.4}, kStart);
  policy.setEnabled(false);
  policy.receive({0.9, 0.9, 0.9}, kStart + 10ms);
  expectZero(policy.sample(kStart + 20ms));
  policy.setEnabled(true);
  expectZero(policy.sample(kStart + 30ms));
  EXPECT_FALSE(policy.sample(kStart + 30ms).ever_received);
  policy.receive({0.2, 0.3, -0.4}, kStart + 40ms);
  EXPECT_DOUBLE_EQ(policy.sample(kStart + 40ms).velocity.vy, 0.3);
  policy.setEnabled(true);
  expectZero(policy.sample(kStart + 40ms));
}

TEST(VelocityPolicy, RequiredEnableDropsStartupCommands)
{
  VelocityConfig config;
  config.require_enable = true;
  VelocityPolicy policy{config};
  EXPECT_FALSE(policy.enabled());
  policy.receive({1.0, 1.0, 1.0}, kStart);
  policy.setEnabled(true);
  expectZero(policy.sample(kStart));
}

TEST(VelocityPolicy, SingleCacheNeverFallsBackToOlderSource)
{
  VelocityPolicy policy{VelocityConfig{}};
  policy.receive({0.8, 0.0, 0.0}, kStart);  // Navigation.
  policy.receive({0.0, 0.3, 0.0}, kStart + 10ms);  // Optional legacy web.
  EXPECT_DOUBLE_EQ(policy.sample(kStart + 20ms).velocity.vx, 0.0);
  EXPECT_DOUBLE_EQ(policy.sample(kStart + 20ms).velocity.vy, 0.3);
  policy.receive({}, kStart + 30ms);  // Latest source explicitly stops.
  expectZero(policy.sample(kStart + 40ms));
  expectZero(policy.sample(kStart + 600ms));
}

TEST(VelocityPolicy, NegativeAgeFailsClosed)
{
  VelocityPolicy policy{VelocityConfig{}};
  policy.receive({0.8, 0.0, 0.0}, kStart);
  expectZero(policy.sample(kStart - 1ms));
}

TEST(VelocityPolicy, RejectsUnsafeConfigurations)
{
  for (double invalid : {0.0, -1.0, 1.1, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    VelocityConfig config;
    config.max_linear_vel = invalid;
    EXPECT_THROW(VelocityPolicy{config}, std::invalid_argument);
    config = {};
    config.max_angular_vel = invalid;
    EXPECT_THROW(VelocityPolicy{config}, std::invalid_argument);
  }
  for (double invalid : {0.0, -1.0, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    VelocityConfig config;
    config.cmd_vel_timeout = invalid;
    EXPECT_THROW(VelocityPolicy{config}, std::invalid_argument);
  }
  for (double invalid : {-0.1, 0.6, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    VelocityConfig config;
    config.cmd_vel_decay_window = invalid;
    EXPECT_THROW(VelocityPolicy{config}, std::invalid_argument);
  }
}
