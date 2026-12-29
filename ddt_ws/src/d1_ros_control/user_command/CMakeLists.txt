cmake_minimum_required(VERSION 3.8)
project(user_command)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

include_directories(include)

ament_auto_add_library(${PROJECT_NAME}_lib SHARED
    src/sdk_command_node.cpp
)

ament_auto_add_executable(${PROJECT_NAME}_node
    src/main.cpp
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_velocity_policy test/test_velocity_policy.cpp)
  target_include_directories(test_velocity_policy PRIVATE include)
  ament_add_gtest(test_sdk_command_node test/test_sdk_command_node.cpp)
  target_link_libraries(test_sdk_command_node ${PROJECT_NAME}_lib)
  ament_target_dependencies(test_sdk_command_node rclcpp geometry_msgs ddt_msgs std_msgs std_srvs)
  # Teach cppcheck about TEST_F macros instead of suppressing test syntax errors.
  find_package(ament_cmake_cppcheck REQUIRED)
  ament_cppcheck(LIBRARIES googletest INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/include")
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cppcheck)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()
set(USE_SCOPED_HEADER_INSTALL_DIR ON)
ament_auto_package()

