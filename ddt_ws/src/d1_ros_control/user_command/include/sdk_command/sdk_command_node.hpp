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

#ifndef SDK_COMMAND__SDK_COMMAND_NODE_HPP_
#define SDK_COMMAND__SDK_COMMAND_NODE_HPP_

#include <memory>
#include <mutex>

#include "ddt_msgs/msg/user_command.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "sdk_command/velocity_policy.hpp"

class SDKCmdNode : public rclcpp::Node
{
public:
  explicit SDKCmdNode(const rclcpp::NodeOptions & options);
  ~SDKCmdNode() override;
  void shutdown() noexcept;

private:
  void onVelocity(const geometry_msgs::msg::Twist::ConstSharedPtr msg);
  void onControlTimer();
  void onEnable(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void publishVelocity(const sdk_command::Velocity & velocity);
  void publishEnabled();

  std::mutex mutex_;
  std::unique_ptr<sdk_command::VelocityPolicy> policy_;
  double body_height_{0.2};
  bool shutdown_{false};
  bool timed_out_{true};
  rclcpp::Publisher<ddt_msgs::msg::UserCommand>::SharedPtr user_sdk_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sent_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enabled_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr web_cmd_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

#endif  // SDK_COMMAND__SDK_COMMAND_NODE_HPP_
