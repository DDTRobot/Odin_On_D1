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

#include "sdk_command/sdk_command_node.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>

#include "d1_utils/topic_names.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

SDKCmdNode::SDKCmdNode(const rclcpp::NodeOptions & options)
: Node("user_command_node", options)
{
  // These safety settings are startup-only; don't accept ineffective runtime changes.
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  const auto cmd_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel", descriptor);
  const auto web_topic = declare_parameter<std::string>("web_cmd_vel_topic", "", descriptor);
  const auto output_topic = declare_parameter<std::string>(
    "command_topic", ros_topic::manager_use_command, descriptor);
  sdk_command::VelocityConfig config;
  config.max_linear_vel = declare_parameter("max_linear_vel", 1.0, descriptor);
  config.max_angular_vel = declare_parameter("max_angular_vel", 1.0, descriptor);
  config.cmd_vel_timeout = declare_parameter("cmd_vel_timeout", 0.5, descriptor);
  config.cmd_vel_decay_window = declare_parameter("cmd_vel_decay_window", 0.0, descriptor);
  config.require_enable = declare_parameter("require_enable", false, descriptor);
  const double control_rate = declare_parameter("control_rate", 50.0, descriptor);
  body_height_ = declare_parameter("body_height", 0.2, descriptor);
  config.validate();
  if (!std::isfinite(control_rate) || control_rate < 25.0 || control_rate > 250.0) {
    throw std::invalid_argument("control_rate must be finite and in [25, 250] Hz");
  }
  if (!std::isfinite(body_height_) || body_height_ <= 0.0) {
    throw std::invalid_argument("body_height must be finite and positive");
  }
  if (cmd_topic.empty() || output_topic.empty() ||
    (!web_topic.empty() && web_topic == cmd_topic))
  {
    throw std::invalid_argument("input/output topics must be nonempty; web input must differ");
  }
  // No self-feedback, including aliases such as /d1/cmd_vel versus cmd_vel.
  const auto resolved_cmd = get_node_topics_interface()->resolve_topic_name(cmd_topic);
  const auto resolved_output = get_node_topics_interface()->resolve_topic_name(output_topic);
  if (resolved_cmd == resolved_output || (!web_topic.empty() &&
    (get_node_topics_interface()->resolve_topic_name(web_topic) == resolved_cmd ||
    get_node_topics_interface()->resolve_topic_name(web_topic) == resolved_output)))
  {
    throw std::invalid_argument("resolved input and output topics must be distinct");
  }
  policy_ = std::make_unique<sdk_command::VelocityPolicy>(config);
  // Volatile depth-one queues: no retained/replayed motion commands for late subscribers.
  user_sdk_publisher_ = create_publisher<ddt_msgs::msg::UserCommand>(output_topic, 1);
  cmd_sent_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("~/cmd_sent", 1);
  rclcpp::PublisherOptions status_options;
  status_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  enabled_pub_ = create_publisher<std_msgs::msg::Bool>(
    "~/motion_enabled", rclcpp::QoS(1).transient_local(), status_options);
  const auto callback = std::bind(&SDKCmdNode::onVelocity, this, std::placeholders::_1);
  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(cmd_topic, 1, callback);
  if (!web_topic.empty()) {
    // Explicit opt-in legacy last-arrival-wins. One cache, no stale source fallback.
    web_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(web_topic, 1, callback);
    RCLCPP_WARN(
      get_logger(), "Web input enabled: last-arrival-wins, not manual priority; "
      "use an upstream mux");
  }
  enable_service_ = create_service<std_srvs::srv::SetBool>(
    "~/enable", std::bind(
      &SDKCmdNode::onEnable, this, std::placeholders::_1, std::placeholders::_2));
  control_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / control_rate)),
    std::bind(&SDKCmdNode::onControlTimer, this));
  publishEnabled();
  RCLCPP_INFO(
    get_logger(), "D1 bridge: %s -> %s, %.1f Hz, vx/vy <= %.2f m/s, wz <= %.2f rad/s, "
    "timeout %.2f s, require_enable=%s; no hardware authority/FSM feedback",
    cmd_vel_sub_->get_topic_name(), user_sdk_publisher_->get_topic_name(), control_rate,
    config.max_linear_vel, config.max_angular_vel, config.cmd_vel_timeout,
    config.require_enable ? "true" : "false");
}

SDKCmdNode::~SDKCmdNode()
{
  shutdown();
}

void SDKCmdNode::onVelocity(const geometry_msgs::msg::Twist::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (shutdown_) {
    return;
  }
  policy_->receive(
    {msg->linear.x, msg->linear.y, msg->angular.z}, sdk_command::VelocityPolicy::Clock::now());
}

void SDKCmdNode::onControlTimer()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (shutdown_) {
    return;
  }
  const auto sample = policy_->sample(sdk_command::VelocityPolicy::Clock::now());
  if (sample.timed_out && !timed_out_ && sample.ever_received) {
    RCLCPP_WARN(get_logger(), "cmd_vel timeout -> continuous zero velocity");
  }
  timed_out_ = sample.timed_out;
  publishVelocity(sample.velocity);
}

void SDKCmdNode::onEnable(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (shutdown_) {
    response->success = false;
    response->message = "bridge is shutting down";
    return;
  }
  policy_->setEnabled(request->data);
  timed_out_ = true;
  publishVelocity({});  // Immediately stop, including on re-enable (clear old commands).
  publishEnabled();
  response->success = true;
  response->message = request->data ?
    "software gate enabled; only new commands execute; hardware authority is NOT verified" :
    "software gate disabled; zero velocity published; this is NOT a hardware emergency stop";
}

void SDKCmdNode::publishVelocity(const sdk_command::Velocity & velocity)
{
  ddt_msgs::msg::UserCommand command;
  command.header.stamp = now();
  command.header.frame_id = "cmd";
  // Preserve D1 protocol. Never invent FSM values or automatically stand/change mode.
  command.pose.position.z = body_height_;
  command.twist.linear.x = velocity.vx;
  command.twist.linear.y = velocity.vy;
  command.twist.angular.z = velocity.wz;
  user_sdk_publisher_->publish(command);
  geometry_msgs::msg::TwistStamped sent;
  sent.header = command.header;
  sent.twist = command.twist;
  cmd_sent_pub_->publish(sent);  // Bridge output, not measured chassis velocity.
}

void SDKCmdNode::publishEnabled()
{
  std_msgs::msg::Bool enabled;
  enabled.data = policy_->enabled();
  enabled_pub_->publish(enabled);
}

void SDKCmdNode::shutdown() noexcept
{
  try {
    std::lock_guard<std::mutex> lock(mutex_);
    if (shutdown_) {
      return;
    }
    shutdown_ = true;
    control_timer_->cancel();
    policy_->setEnabled(false);
    // Main registers this before ROS context shutdown. Delivery is best effort only.
    if (get_node_base_interface()->get_context()->is_valid()) {
      publishVelocity({});
      publishEnabled();
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "Shutdown zero command failed: %s", error.what());
  }
}
