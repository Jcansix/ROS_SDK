cmake_minimum_required(VERSION 3.5)
project(em_line_sensor)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(serial REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/EmLinePair.msg"
  DEPENDENCIES std_msgs
)

include_directories(include)

add_library(eml_protocol src/eml_protocol.cpp)
target_include_directories(eml_protocol PUBLIC include)

add_library(line_follower_control src/line_follower_control.cpp)
target_include_directories(line_follower_control PUBLIC include)

add_executable(em_line_sensor_node src/em_line_sensor_node.cpp)
target_link_libraries(em_line_sensor_node eml_protocol)
ament_target_dependencies(em_line_sensor_node rclcpp serial std_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(em_line_sensor_node "${cpp_typesupport_target}")

add_executable(em_line_follower_node src/em_line_follower_node.cpp)
target_link_libraries(em_line_follower_node line_follower_control "${cpp_typesupport_target}")
ament_target_dependencies(em_line_follower_node geometry_msgs rclcpp std_msgs)

install(TARGETS
  eml_protocol
  line_follower_control
  DESTINATION lib
)

install(TARGETS
  em_line_sensor_node
  em_line_follower_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  em_line_udev.sh
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_eml_protocol test/test_eml_protocol.cpp)
  target_link_libraries(test_eml_protocol eml_protocol)
  ament_add_gtest(test_line_follower_control test/test_line_follower_control.cpp)
  target_link_libraries(test_line_follower_control line_follower_control)
endif()

ament_package()
