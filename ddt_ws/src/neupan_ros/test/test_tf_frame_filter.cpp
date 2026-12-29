// SPDX-License-Identifier: Apache-2.0
#include <cassert>
#include <stdexcept>
#include "neupan_ros/tf_frame_filter.hpp"

int main()
{
  using neupan_ros::TfFrameFilter;
  TfFrameFilter filter({"map", "base_link", "odin1_base_link"});
  filter.observe("odom", "map");
  filter.observe("odom", "imu");
  filter.observe("imu", "odin1_base_link");
  filter.observe("odin1_base_link", "base_link");
  filter.observe("odom", "/d15039687/base_link");
  filter.observe("d15039687/base_link", "d15039687/left_knee");
  assert(filter.required("map"));
  assert(filter.required("imu"));
  assert(filter.required("odom"));
  assert(filter.required("odin1_base_link"));
  assert(!filter.required("d15039687/base_link"));
  assert(!filter.required("d15039687/left_knee"));
  assert(!filter.required("camera_0"));
  // Unknown intermediate names are discovered, not hard-coded away.
  filter.observe("new_root", "new_sensor_parent");
  filter.observe("new_sensor_parent", "odin1_base_link");
  assert(filter.required("new_sensor_parent"));
  assert(filter.required("new_root"));
  assert(!filter.required("imu"));
  // Cycles must not hang, and matching tolerates slash-prefixed names.
  filter.observe("/base_link", "/new_root");
  assert(filter.required("/new_root"));
  assert(!filter.required("/d15039687/base_link"));
  bool rejected = false;
  try {TfFrameFilter empty({});} catch (const std::invalid_argument &) {rejected = true;}
  assert(rejected);
  return 0;
}
