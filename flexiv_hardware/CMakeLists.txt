cmake_minimum_required(VERSION 3.16)
project(flexiv_hardware)

# ROS 2 Lyrical requires C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Keep the RDK lib dir on the installed RUNPATH
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(urdf REQUIRED)
find_package(flexiv_msgs REQUIRED)
find_package(flexiv_rdk REQUIRED)

add_library(
  ${PROJECT_NAME}
  SHARED
  src/flexiv_hardware_interface.cpp
  src/fault_recovery.cpp
  src/recovery_node.cpp
  src/joint_impedance_config_node.cpp
  src/cartesian_motion_force_config_node.cpp
  src/joint_motion_limits.cpp
  src/command_claims.cpp
)

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  flexiv::flexiv_rdk
  flexiv_msgs::flexiv_msgs
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  rclcpp_lifecycle::rclcpp_lifecycle
)

target_link_libraries(${PROJECT_NAME} PRIVATE
  urdf::urdf
)

pluginlib_export_plugin_description_file(hardware_interface flexiv_hardware_interface_plugin.xml)

# INSTALL
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY ros2_control urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_fault_recovery test/test_fault_recovery.cpp)
  target_include_directories(test_fault_recovery PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_fault_recovery ${PROJECT_NAME} flexiv::flexiv_rdk)

  ament_add_gtest(test_recovery_node test/test_recovery_node.cpp)
  target_include_directories(test_recovery_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_recovery_node ${PROJECT_NAME} flexiv::flexiv_rdk)

  ament_add_gtest(test_command_claims test/test_command_claims.cpp)
  target_include_directories(test_command_claims PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_command_claims ${PROJECT_NAME} flexiv::flexiv_rdk)

  ament_add_gtest(test_joint_impedance_config_node test/test_joint_impedance_config_node.cpp)
  target_include_directories(test_joint_impedance_config_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_joint_impedance_config_node ${PROJECT_NAME} flexiv::flexiv_rdk)

  ament_add_gtest(test_cartesian_motion_force_config_node test/test_cartesian_motion_force_config_node.cpp)
  target_include_directories(test_cartesian_motion_force_config_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_cartesian_motion_force_config_node ${PROJECT_NAME} flexiv::flexiv_rdk)

  ament_add_gtest(test_joint_motion_limits test/test_joint_motion_limits.cpp)
  target_include_directories(test_joint_motion_limits PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_joint_motion_limits ${PROJECT_NAME} flexiv::flexiv_rdk)
endif()

# EXPORTS
ament_export_include_directories(
  include
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_export_dependencies(
  flexiv_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
)

ament_package()
