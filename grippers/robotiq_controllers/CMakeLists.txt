cmake_minimum_required(VERSION 3.22)
project(robotiq_controllers)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(robotiq_driver REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)

# dev/CMakeLists.txt builds robotiq_msgs in-tree, where there is no config file
# to find and the typesupport target already exists.
if(TARGET robotiq_msgs)
  rosidl_get_typesupport_target(robotiq_msgs_TARGETS robotiq_msgs "rosidl_typesupport_cpp")
else()
  find_package(robotiq_msgs REQUIRED)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  hardware_interface
  rclcpp_action
  realtime_tools
  robotiq_driver
  robotiq_msgs
  sensor_msgs
  std_srvs
)

include_directories(include)

add_library(${PROJECT_NAME} SHARED
  src/gripper_status.cpp
  src/gripper_status_broadcaster.cpp
  src/normalized_position_broadcaster.cpp
  src/object_status_goal.cpp
  src/reactivation_handshake.cpp
  src/robotiq_activation_controller.cpp
)

target_include_directories(${PROJECT_NAME}
  PRIVATE
  include
)

target_link_libraries(${PROJECT_NAME}
  # Carries the SDK. The plugin loader opens the same library: one SDK per process.
  robotiq_driver::robotiq_driver
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  rclcpp_action::rclcpp_action
  realtime_tools::realtime_tools
  ${robotiq_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
  tinyxml2::tinyxml2
)

pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

# The gripper action controller derives from parallel_gripper_controller, which
# arrived in Jazzy; on Humble its counterpart derives from the predecessor,
# gripper_controllers. Choose by ROS_DISTRO, as package.xml and the launch file
# do. ros_environment (a build_depend) sets it; an isolated package build has
# nothing else that does. Humble EOL: simplify — keep the else branch,
# unconditionally, and drop the check below.
if("$ENV{ROS_DISTRO}" STREQUAL "")
  message(FATAL_ERROR "ROS_DISTRO is not set: source the ROS setup, or install ros_environment.")
endif()

if("$ENV{ROS_DISTRO}" STREQUAL "humble")
  find_package(gripper_controllers REQUIRED)
  target_sources(${PROJECT_NAME} PRIVATE src/gripper_command_controller.cpp)
  target_link_libraries(${PROJECT_NAME}
    gripper_controllers::gripper_action_controller
  )
  list(APPEND THIS_PACKAGE_INCLUDE_DEPENDS gripper_controllers)
  pluginlib_export_plugin_description_file(controller_interface gripper_command_controller_plugins.xml)
else()
  find_package(parallel_gripper_controller REQUIRED)
  target_sources(${PROJECT_NAME} PRIVATE src/gripper_action_controller.cpp)
  target_link_libraries(${PROJECT_NAME}
    parallel_gripper_controller::parallel_gripper_action_controller
  )
  list(APPEND THIS_PACKAGE_INCLUDE_DEPENDS parallel_gripper_controller)
  pluginlib_export_plugin_description_file(controller_interface gripper_action_controller_plugins.xml)
endif()

# # INSTALL
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)

  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)

  # the following skips uncrustify
  # ament_uncrustify and ament_clang_format cannot both be satisfied
  set(ament_cmake_uncrustify_FOUND TRUE)

  # the following skips xmllint
  # ament_xmllint requires network and can timeout if on throttled networks
  set(ament_cmake_xmllint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()

  add_subdirectory(test)
endif()

# # EXPORTS
ament_export_include_directories(
  include
)
ament_export_libraries(
  ${PROJECT_NAME}
)
ament_export_targets(
  export_${PROJECT_NAME}
)
ament_export_dependencies(
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

ament_package()
