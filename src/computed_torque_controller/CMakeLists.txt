cmake_minimum_required(VERSION 3.16)
project(computed_torque_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pinocchio REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ComputedTorqueDebug.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

set(CONTROLLER_LIBRARY ${PROJECT_NAME}_plugin)
add_library(${CONTROLLER_LIBRARY} SHARED
  src/cartesian_s_trajectory.cpp
  src/computed_torque_controller.cpp
)
target_include_directories(${CONTROLLER_LIBRARY} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${CONTROLLER_LIBRARY}
  controller_interface
  geometry_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(${CONTROLLER_LIBRARY} Eigen3::Eigen pinocchio::pinocchio_parsers
  tinyxml2::tinyxml2 "${cpp_typesupport_target}")

pluginlib_export_plugin_description_file(controller_interface computed_torque_controller.xml)

install(TARGETS ${CONTROLLER_LIBRARY}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch rviz urdf worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/auto_analyze.py
  scripts/analyze_bag.py
  scripts/trajectory_visualizer.py
  scripts/record_debug.sh
  scripts/replay_debug.sh
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_quintic_trajectory test/test_quintic_trajectory.cpp)
  target_include_directories(test_quintic_trajectory PRIVATE include)
  ament_add_gtest(test_cartesian_s_trajectory test/test_cartesian_s_trajectory.cpp)
  target_include_directories(test_cartesian_s_trajectory PRIVATE include)
  target_link_libraries(test_cartesian_s_trajectory Eigen3::Eigen)
endif()

ament_export_include_directories(include)
ament_export_dependencies(controller_interface pluginlib rclcpp rosidl_default_runtime)
ament_package()
