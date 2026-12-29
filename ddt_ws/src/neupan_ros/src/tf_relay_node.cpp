// SPDX-License-Identifier: Apache-2.0
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "neupan_ros/tf_frame_filter.hpp"

namespace neupan_ros
{
class TfRelayNode : public rclcpp::Node
{
public:
  TfRelayNode()
  : Node("neupan_tf_relay"), filter_(declare_parameter<std::vector<std::string>>(
      "target_frames", {"map", "base_link", "odin1_base_link"}))
  {
    const auto input = declare_parameter<std::string>("tf_in_topic", "/tf");
    const auto output = declare_parameter<std::string>("tf_out_topic", "/neupan/tf");
    if (input == output) {
      throw std::invalid_argument("TF relay input and output must differ");
    }
    publisher_ = create_publisher<tf2_msgs::msg::TFMessage>(
      output, rclcpp::QoS(10).best_effort());
    dynamic_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      input, rclcpp::QoS(100).best_effort(),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {onDynamic(*msg);});
    // Static TF stays on the original /tf_static. It is observed only to learn
    // the ancestors of base/sensor frames, not republished or periodically refreshed.
    static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {observe(*msg);});
    RCLCPP_INFO(get_logger(), "Navigation-only TF relay: %s -> %s (original timestamps retained)",
      input.c_str(), output.c_str());
  }

private:
  void observe(const tf2_msgs::msg::TFMessage & msg)
  {
    for (const auto & transform : msg.transforms) {
      filter_.observe(transform.header.frame_id, transform.child_frame_id);
    }
  }

  void onDynamic(const tf2_msgs::msg::TFMessage & msg)
  {
    observe(msg);
    tf2_msgs::msg::TFMessage filtered;
    for (const auto & transform : msg.transforms) {
      if (filter_.required(transform.child_frame_id)) {
        filtered.transforms.push_back(transform);
      }
    }
    if (!filtered.transforms.empty()) {publisher_->publish(filtered);}
  }

  TfFrameFilter filter_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr publisher_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr dynamic_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr static_sub_;
};
}  // namespace neupan_ros

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<neupan_ros::TfRelayNode>());
  rclcpp::shutdown();
  return 0;
}
