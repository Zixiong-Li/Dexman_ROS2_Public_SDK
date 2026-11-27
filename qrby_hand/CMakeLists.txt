cmake_minimum_required(VERSION 3.20)
project(qrby_hand)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HandCommand.msg"
  "msg/Tactile.msg"
  "srv/SetForceControl.srv"
  DEPENDENCIES std_msgs
)

add_executable(hand_node src/hand_node.cpp)
target_include_directories(hand_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(hand_node
  rclcpp::rclcpp
  sensor_msgs::sensor_msgs
  std_srvs::std_srvs
  "${cpp_typesupport_target}"
)

install(TARGETS hand_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch udev
  DESTINATION share/${PROJECT_NAME}
  PATTERN "apply_udev.sh" EXCLUDE
)
install(PROGRAMS udev/apply_udev.sh
  DESTINATION share/${PROJECT_NAME}/udev
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
