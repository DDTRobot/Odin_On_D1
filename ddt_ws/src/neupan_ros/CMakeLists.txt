# Copyright 2026 Manifold Tech Ltd.(www.manifoldtech.com.co)
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#   http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.16)
project(neupan_ros)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
# Navigation actions (Nav / NavPath) are defined in the shared nav_interfaces package.
find_package(nav_interfaces REQUIRED)

add_executable(tf_relay_node src/tf_relay_node.cpp)
target_compile_features(tf_relay_node PRIVATE cxx_std_17)
target_include_directories(tf_relay_node PRIVATE include)
ament_target_dependencies(tf_relay_node rclcpp tf2_msgs)
install(TARGETS tf_relay_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  enable_testing()
  add_executable(test_tf_frame_filter test/test_tf_frame_filter.cpp)
  target_compile_features(test_tf_frame_filter PRIVATE cxx_std_17)
  target_include_directories(test_tf_frame_filter PRIVATE include)
  # Assert-based checks must remain active in release builds.
  target_compile_options(test_tf_frame_filter PRIVATE -UNDEBUG)
  add_test(NAME test_tf_frame_filter COMMAND test_tf_frame_filter)
  ament_add_pytest_test(test_navigation_tf_launch test/test_navigation_tf_launch.py
    ENV "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1")
  # Synthetic TF stays on dedicated topics and an isolated localhost-only domain.
  ament_add_pytest_test(test_tf_relay_integration test/test_tf_relay_integration.py
    TIMEOUT 30 ENV "ROS_DOMAIN_ID=119" "ROS_LOCALHOST_ONLY=1" "CYCLONEDDS_URI="
    "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1")
endif()

# Python action node (requires <repo>/NeuPAN on PYTHONPATH).
install(PROGRAMS
  scripts/neupan_action_node.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
