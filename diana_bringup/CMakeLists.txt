cmake_minimum_required(VERSION 3.20)
project(diana_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(diana_api REQUIRED)
find_package(diana_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)
find_package(pinocchio REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(diana_node
  src/main.cpp
  src/diana_node.cpp
  src/diana_node_v34.cpp
  src/diana_sdk.cpp
  src/admittance_controller.cpp
  src/cartesian_impedance_controller.cpp
  src/dynamics_recorder.cpp
  src/dynamics_capture_runner.cpp
)

add_executable(push_rate_probe
  src/push_rate_probe.cpp
)

add_executable(diana_api_test
  src/diana_api_test.cpp
)

foreach(_diana_target diana_node push_rate_probe diana_api_test)
  target_include_directories(${_diana_target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  set_target_properties(${_diana_target} PROPERTIES
    BUILD_RPATH_USE_ORIGIN ON
    INSTALL_RPATH "$ORIGIN/.."
    BUILD_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/../diana_api/lib;$ORIGIN/.."
  )
endforeach()

target_link_libraries(diana_node
  diana_api::diana_sdk
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  sensor_msgs::sensor_msgs
  control_msgs::control_msgs
  trajectory_msgs::trajectory_msgs
  std_srvs::std_srvs
  diana_msgs::diana_msgs
  pinocchio::pinocchio
  ament_index_cpp::ament_index_cpp
  Threads::Threads
)

target_link_libraries(push_rate_probe
  diana_api::diana_sdk
  Threads::Threads
)

target_link_libraries(diana_api_test
  diana_api::diana_sdk
  Threads::Threads
)

install(TARGETS diana_node push_rate_probe diana_api_test
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cartesian_impedance
    test/test_cartesian_impedance.cpp
    src/cartesian_impedance_controller.cpp)
  if(TARGET test_cartesian_impedance)
    target_include_directories(test_cartesian_impedance PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    )
    target_link_libraries(test_cartesian_impedance
      diana_api::diana_sdk
      pinocchio::pinocchio
      Threads::Threads
    )
  endif()
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
