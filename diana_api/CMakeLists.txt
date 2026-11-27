cmake_minimum_required(VERSION 3.20)
project(diana_api)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

set(DIANA_SDK_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib)

add_library(diana_sdk INTERFACE)
add_library(diana_api::diana_sdk ALIAS diana_sdk)

target_include_directories(diana_sdk INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/diana_api>
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:include/diana_api>
)

target_link_directories(diana_sdk INTERFACE
  $<BUILD_INTERFACE:${DIANA_SDK_LIB_DIR}>
  $<INSTALL_INTERFACE:lib>
)

target_link_libraries(diana_sdk INTERFACE
  DianaApi
  BasicSdk
  ToolSdk
  GenericAlgorithm
  VersionApi
  xml2
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES
    lib/libBasicSdk.so
    lib/libDianaApi.so
    lib/libGenericAlgorithm.so
    lib/libToolSdk.so
    lib/libVersionApi.so
    lib/libxml2.so
  DESTINATION lib
)

install(TARGETS diana_sdk EXPORT diana_apiTargets)

install(
  EXPORT diana_apiTargets
  NAMESPACE diana_api::
  DESTINATION share/${PROJECT_NAME}/cmake
)

ament_export_targets(diana_apiTargets HAS_LIBRARY_TARGET)
ament_export_include_directories(include include/diana_api)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
