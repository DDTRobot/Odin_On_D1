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
#include <unistd.h>

#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "sdk_command/sdk_command_node.hpp"

using namespace std::chrono_literals;

namespace
{

bool isZero(const ddt_msgs::msg::UserCommand & command)
{
  return command.twist.linear.x == 0.0 && command.twist.linear.y == 0.0 &&
         command.twist.angular.z == 0.0;
}

class D1BridgeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    context_ = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions options;
    options.set_domain_id(232);
    context_->init(0, nullptr, options);
  }

  static void TearDownTestSuite()
  {
    context_->shutdown("offline D1 tests complete");
    context_.reset();
  }

  void TearDown() override
  {
    if (node_) {
      node_->shutdown();
    }
    executor_.reset();
    client_.reset();
    pub_.reset();
    sub_.reset();
    enabled_sub_.reset();
    node_.reset();
  }

  rclcpp::NodeOptions nodeOptions(const std::vector<rclcpp::Parameter> & extra = {})
  {
    static int counter = 0;
    const auto ns = "/d1_bridge_offline_" + std::to_string(getpid()) +
      "_" + std::to_string(counter++);
    std::vector<rclcpp::Parameter> parameters{
      {"cmd_vel_topic", "test_input"}, {"command_topic", "test_output"}};
    parameters.insert(parameters.end(), extra.begin(), extra.end());
    rclcpp::NodeOptions options;
    options.context(context_).use_intra_process_comms(true);
    options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    options.parameter_overrides(parameters);
    return options;
  }

  void start(const std::vector<rclcpp::Parameter> & extra = {})
  {
    node_ = std::make_shared<SDKCmdNode>(nodeOptions(extra));
    rclcpp::ExecutorOptions options;
    options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
    executor_->add_node(node_);
    sub_ = node_->create_subscription<ddt_msgs::msg::UserCommand>(
      "test_output", 10, [this](const ddt_msgs::msg::UserCommand::ConstSharedPtr msg) {
        output_.push_back(*msg);
      });
    rclcpp::SubscriptionOptions status_options;
    status_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    enabled_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "~/motion_enabled", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::Bool::ConstSharedPtr msg) {
        enabled_ = msg->data;
        enabled_received_ = true;
      }, status_options);
    pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("test_input", 1);
    client_ = node_->create_client<std_srvs::srv::SetBool>("~/enable");
    ASSERT_TRUE(pumpUntil([this]() {return !output_.empty() && enabled_received_;}));
  }

  bool pumpUntil(std::function<bool()> condition, std::chrono::milliseconds budget = 1500ms)
  {
    const auto end = std::chrono::steady_clock::now() + budget;
    do {
      executor_->spin_some();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    } while (std::chrono::steady_clock::now() < end);
    return false;
  }

  void send(double vx, double vy, double wz)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    msg.linear.y = vy;
    msg.angular.z = wz;
    pub_->publish(msg);
    executor_->spin_some();
  }

  void enable(bool value)
  {
    ASSERT_TRUE(client_->wait_for_service(1s));
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = value;
    const auto output_count = output_.size();
    auto future = client_->async_send_request(request);
    ASSERT_EQ(executor_->spin_until_future_complete(future, 1s), rclcpp::FutureReturnCode::SUCCESS);
    EXPECT_TRUE(future.get()->success);
    ASSERT_TRUE(pumpUntil([this, value, output_count]() {
      return enabled_ == value && output_.size() > output_count && isZero(output_.back());
    }));
  }

  static rclcpp::Context::SharedPtr context_;
  std::shared_ptr<SDKCmdNode> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<ddt_msgs::msg::UserCommand>::SharedPtr sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enabled_sub_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr client_;
  std::vector<ddt_msgs::msg::UserCommand> output_;
  bool enabled_{false};
  bool enabled_received_{false};
};

rclcpp::Context::SharedPtr D1BridgeTest::context_;

TEST_F(D1BridgeTest, ProtocolNamespaceAndClamping)
{
  start({{"max_linear_vel", 0.5}, {"max_angular_vel", 0.3}});
  EXPECT_TRUE(enabled_);
  EXPECT_TRUE(isZero(output_.back()));
  EXPECT_EQ(sub_->get_topic_name(), std::string(node_->get_namespace()) + "/test_output");
  EXPECT_EQ(node_->count_subscribers("/cmd_vel"), 0u);
  EXPECT_EQ(node_->count_subscribers("/web_cmd_vel"), 0u);
  send(2.0, -2.0, 2.0);
  ASSERT_TRUE(pumpUntil([this]() {return output_.back().twist.linear.y == -0.5;}));
  const auto & command = output_.back();
  EXPECT_DOUBLE_EQ(command.twist.linear.x, 0.5);
  EXPECT_DOUBLE_EQ(command.twist.angular.z, 0.3);
  EXPECT_DOUBLE_EQ(command.twist.linear.z, 0.0);
  EXPECT_DOUBLE_EQ(command.twist.angular.x, 0.0);
  EXPECT_DOUBLE_EQ(command.twist.angular.y, 0.0);
  EXPECT_DOUBLE_EQ(command.pose.position.z, 0.2);
  EXPECT_EQ(command.fsm_mode, "");
  EXPECT_EQ(command.header.frame_id, "cmd");
  EXPECT_GT(command.header.stamp.sec, 0);
}

TEST_F(D1BridgeTest, WallWatchdogWorksWithFrozenSimTime)
{
  start({{"cmd_vel_timeout", 0.10}, {"use_sim_time", true}});
  send(0.2, 0.3, -0.4);
  ASSERT_TRUE(pumpUntil([this]() {return output_.back().twist.linear.y == 0.3;}));
  ASSERT_TRUE(pumpUntil([this]() {return isZero(output_.back());}, 500ms));
  EXPECT_EQ(output_.back().header.stamp.sec, 0);
  const auto count = output_.size();
  ASSERT_TRUE(pumpUntil([this, count]() {return output_.size() >= count + 3;}));
  EXPECT_TRUE(isZero(output_.back()));
}

TEST_F(D1BridgeTest, EnableGateRequiresNewCommandsAndDisablesImmediately)
{
  start({{"require_enable", true}});
  EXPECT_FALSE(enabled_);
  send(0.8, 0.5, 0.2);
  enable(true);
  EXPECT_TRUE(isZero(output_.back()));
  send(0.2, -0.4, 0.3);
  ASSERT_TRUE(pumpUntil([this]() {return output_.back().twist.linear.y == -0.4;}));
  enable(false);
  ASSERT_TRUE(pumpUntil([this]() {return isZero(output_.back());}));
  send(0.9, 0.9, 0.9);
  enable(true);
  const auto count = output_.size();
  ASSERT_TRUE(pumpUntil([this, count]() {return output_.size() >= count + 3;}));
  EXPECT_TRUE(isZero(output_.back()));
}

TEST_F(D1BridgeTest, OptionalWebUsesSameWatchdogWithoutFallback)
{
  start({{"web_cmd_vel_topic", "test_web"}, {"cmd_vel_timeout", 0.10}});
  auto web = node_->create_publisher<geometry_msgs::msg::Twist>("test_web", 1);
  send(0.5, 0.0, 0.0);
  ASSERT_TRUE(pumpUntil([this]() {return output_.back().twist.linear.x == 0.5;}));
  geometry_msgs::msg::Twist command;
  command.linear.y = 0.3;
  web->publish(command);
  ASSERT_TRUE(pumpUntil([this]() {return output_.back().twist.linear.y == 0.3;}));
  EXPECT_DOUBLE_EQ(output_.back().twist.linear.x, 0.0);
  ASSERT_TRUE(pumpUntil([this]() {return isZero(output_.back());}, 500ms));
}

TEST_F(D1BridgeTest, NonfiniteInputAndStartupOnlyParameters)
{
  start();
  send(std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity());
  const auto count = output_.size();
  ASSERT_TRUE(pumpUntil([this, count]() {return output_.size() > count;}));
  EXPECT_TRUE(isZero(output_.back()));
  EXPECT_FALSE(node_->set_parameter({"max_linear_vel", 0.1}).successful);
}

TEST_F(D1BridgeTest, GracefulStopPublishesZeroAndCannotResume)
{
  start();
  send(0.5, 0.2, 0.3);
  ASSERT_TRUE(pumpUntil([this]() {return !isZero(output_.back());}));
  node_->shutdown();
  executor_->spin_some();
  EXPECT_TRUE(isZero(output_.back()));
  EXPECT_FALSE(enabled_);
  const auto count = output_.size();
  send(0.9, 0.9, 0.9);
  EXPECT_FALSE(pumpUntil([this, count]() {return output_.size() > count;}, 80ms));
  node_->shutdown();  // Idempotent.
}

TEST_F(D1BridgeTest, RejectsBadRateHeightAndTopicAliases)
{
  for (double rate : {0.0, 24.0, 251.0, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    EXPECT_THROW(std::make_shared<SDKCmdNode>(nodeOptions({{"control_rate", rate}})),
      std::invalid_argument);
  }
  EXPECT_THROW(std::make_shared<SDKCmdNode>(nodeOptions({{"body_height", -0.1}})),
    std::invalid_argument);
  EXPECT_THROW(std::make_shared<SDKCmdNode>(nodeOptions({{"web_cmd_vel_topic", "test_input"}})),
    std::invalid_argument);
  auto options = nodeOptions();
  const auto ns = options.arguments().back().substr(std::string("__ns:=").size());
  options.append_parameter_override("web_cmd_vel_topic", ns + "/test_input");
  EXPECT_THROW(std::make_shared<SDKCmdNode>(options), std::invalid_argument);
}

}  // namespace
