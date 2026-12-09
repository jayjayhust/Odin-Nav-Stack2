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
project(l2w_ros_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)

# Optional vendor SDK, following the ONNX Runtime precedent: QUIET probes, no
# hard dependency, and a stub backend when the SDK is absent. The adapter itself
# is not implemented yet (see src/vendor/README.md); enabling this option before
# that file exists is a configuration error, not a silent mis-build.
find_path(L2W_VENDOR_INCLUDE_DIR NAMES robot_sdk/sdk_client.hpp QUIET)
find_library(L2W_VENDOR_LIBRARY NAMES robot_sdk QUIET)
option(L2W_WITH_VENDOR_SDK "Compile the Genisom L2 SDK adapter (not implemented yet)" OFF)
if(L2W_WITH_VENDOR_SDK)
  message(FATAL_ERROR
    "l2w_ros_control: L2W_WITH_VENDOR_SDK=ON, but src/vendor/l2w_vendor_sdk.cpp "
    "does not exist yet. The bridge builds and reports valid=false without it. "
    "See src/vendor/README.md for the mapping and the SDK access blockers.")
endif()
if(L2W_VENDOR_INCLUDE_DIR AND L2W_VENDOR_LIBRARY)
  message(STATUS "l2w_ros_control: vendor L2 SDK found (${L2W_VENDOR_INCLUDE_DIR}); "
                 "adapter not implemented, using stub")
else()
  message(STATUS "l2w_ros_control: vendor L2 SDK not found; mock/stub backend only")
endif()

# ROS-agnostic core: transport/codec, mock SDK, control state machine.
add_library(l2w_core STATIC
  src/l2w_types.cpp
  src/l2w_protocol.cpp
  src/l2w_mock_sdk.cpp
  src/l2w_bridge.cpp
  src/vendor/l2w_vendor_stub.cpp
)
target_include_directories(l2w_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(l2w_core PUBLIC Threads::Threads)
target_compile_definitions(l2w_core PUBLIC L2W_HAVE_VENDOR_SDK=0)

add_executable(l2w_bridge src/l2w_node.cpp)
target_link_libraries(l2w_bridge l2w_core)
ament_target_dependencies(l2w_bridge
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  tf2_ros
)

install(TARGETS l2w_bridge
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
install(TARGETS l2w_core
  EXPORT export_l2w_ros_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)
ament_export_targets(export_l2w_ros_control HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(Threads)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_l2w_core test/test_l2w_core.cpp TIMEOUT 120)
  target_link_libraries(test_l2w_core l2w_core)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_l2w_launch test/test_l2w_launch.py
    APPEND_ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
  )
endif()

ament_package()
