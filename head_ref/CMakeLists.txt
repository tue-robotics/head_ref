cmake_minimum_required(VERSION 3.8)
project(head_ref)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Werror=all)
  add_compile_options(-Wextra -Werror=extra)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(head_ref_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)
find_package(visualization_msgs REQUIRED)

# Head ref component, also available as the head_ref executable
add_library(head_reference SHARED
  src/HeadReference.cpp
)
target_include_directories(head_reference PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(head_reference
  PUBLIC
    geometry_msgs::geometry_msgs
    head_ref_interfaces::head_ref_interfaces__rosidl_typesupport_cpp
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    sensor_msgs::sensor_msgs
    std_msgs::std_msgs
    tf2_ros::tf2_ros
    visualization_msgs::visualization_msgs
  PRIVATE
    rclcpp_components::component
    tf2::tf2
    tf2_geometry_msgs::tf2_geometry_msgs
    urdf::urdf
)
# The generated main of the executable isn't linted
set(CMAKE_EXPORT_COMPILE_COMMANDS OFF)
rclcpp_components_register_node(head_reference
  PLUGIN "head_ref::HeadReference"
  EXECUTABLE head_ref
)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# TESTS
add_executable(test_client test/client.cpp)
target_link_libraries(test_client
  head_ref_interfaces::head_ref_interfaces__rosidl_typesupport_cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
)

# CLIENTS
add_executable(look_around_client clients/look_around_client.cpp)
target_link_libraries(look_around_client
  geometry_msgs::geometry_msgs
  head_ref_interfaces::head_ref_interfaces__rosidl_typesupport_cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
)

add_executable(cmd_vel_client clients/cmd_vel_client.cpp)
target_link_libraries(cmd_vel_client
  geometry_msgs::geometry_msgs
  head_ref_interfaces::head_ref_interfaces__rosidl_typesupport_cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
)

install(
  TARGETS head_reference
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS
    cmd_vel_client
    look_around_client
    test_client
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch parameters
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(tue_lint_config REQUIRED)
  find_package(ament_cmake_clang_format REQUIRED)
  find_package(ament_cmake_clang_tidy REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)
  ament_clang_format(
    CONFIG_FILE ${tue_lint_config_DIR}/../config/.clang-format
    --clang-format-version=21
  )
  ament_clang_tidy(
    CONFIG_FILE ${tue_lint_config_DIR}/../config/.clang-tidy
    --clang-tidy-version=21
    ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_BINARY_DIR}/compile_commands.json
  )
  ament_lint_cmake(MAX_LINE_LENGTH 120 "--filter=
    +convention/filename,
    +linelength,
    +package/consistency,
    +package/stdargs,
    +readability/logic,
    +readability/mixedcase,
    +readability/wonkycase,
    +syntax,+whitespace/eol,
    +whitespace/extra,
    +whitespace/indent,
    +whitespace/mismatch,
    +whitespace/newline,
    +whitespace/tabs"
  )
  ament_xmllint(MAX_LINE_LENGTH 120)
endif()

ament_package()
