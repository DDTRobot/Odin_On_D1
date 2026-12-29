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

#ifndef SDK_COMMAND__VELOCITY_POLICY_HPP_
#define SDK_COMMAND__VELOCITY_POLICY_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace sdk_command
{

struct Velocity
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct VelocityConfig
{
  double max_linear_vel{1.0};
  double max_angular_vel{1.0};
  double cmd_vel_timeout{0.5};
  double cmd_vel_decay_window{0.0};
  bool require_enable{false};

  void validate() const
  {
    // Match SW01's per-axis motion envelope. Fail closed on invalid configuration.
    if (!std::isfinite(max_linear_vel) || max_linear_vel <= 0.0 || max_linear_vel > 1.0 ||
      !std::isfinite(max_angular_vel) || max_angular_vel <= 0.0 || max_angular_vel > 1.0)
    {
      throw std::invalid_argument("velocity limits must be finite and in (0, 1]");
    }
    if (!std::isfinite(cmd_vel_timeout) || cmd_vel_timeout <= 0.0 ||
      !std::isfinite(cmd_vel_decay_window) || cmd_vel_decay_window < 0.0 ||
      cmd_vel_decay_window > cmd_vel_timeout)
    {
      throw std::invalid_argument("require timeout > 0 and 0 <= decay_window <= timeout");
    }
  }
};

struct CommandSample
{
  Velocity velocity;
  bool timed_out{true};
  bool ever_received{false};
};

// Transport-independent SW01-style watchdog. Callers serialize access.
class VelocityPolicy
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit VelocityPolicy(const VelocityConfig & config)
  : config_(config), enabled_(!config.require_enable)
  {
    config_.validate();
  }

  static double clamp(double value, double limit)
  {
    return std::isfinite(value) ? std::clamp(value, -limit, limit) : 0.0;
  }

  void receive(const Velocity & velocity, TimePoint now)
  {
    if (!enabled_) {
      return;
    }
    command_ = {
      clamp(velocity.vx, config_.max_linear_vel),
      clamp(velocity.vy, config_.max_linear_vel),
      clamp(velocity.wz, config_.max_angular_vel)};
    last_command_ = now;
    received_ = true;
  }

  void setEnabled(bool enabled)
  {
    // Including repeated enable: never replay pre-enable/disabled commands.
    command_ = {};
    received_ = false;
    enabled_ = enabled;
  }

  bool enabled() const {return enabled_;}

  CommandSample sample(TimePoint now) const
  {
    CommandSample result;
    result.ever_received = received_;
    if (!enabled_ || !received_) {
      return result;
    }
    const double age = std::chrono::duration<double>(now - last_command_).count();
    if (age < 0.0 || age >= config_.cmd_vel_timeout) {
      return result;
    }
    double scale = 1.0;
    if (config_.cmd_vel_decay_window > 0.0 &&
      age > config_.cmd_vel_timeout - config_.cmd_vel_decay_window)
    {
      scale = (config_.cmd_vel_timeout - age) / config_.cmd_vel_decay_window;
    }
    result.velocity = {command_.vx * scale, command_.vy * scale, command_.wz * scale};
    result.timed_out = false;
    return result;
  }

private:
  VelocityConfig config_;
  Velocity command_;
  TimePoint last_command_{};
  bool enabled_;
  bool received_{false};
};

}  // namespace sdk_command

#endif  // SDK_COMMAND__VELOCITY_POLICY_HPP_
