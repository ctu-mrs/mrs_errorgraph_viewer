cmake_minimum_required(VERSION 3.15.0)
project(mrs_errorgraph_viewer)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options("-Wall" "-Wextra" "-Wno-format-security")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mrs_msgs REQUIRED)
find_package(mrs_lib REQUIRED)
find_package(OpenCV REQUIRED)

## Library
add_library(errorgraph_dot STATIC
  src/errorgraph_dot.cpp
)

target_include_directories(errorgraph_dot PUBLIC
  ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(errorgraph_dot
  rclcpp::rclcpp
  ${mrs_msgs_TARGETS}
)

## Executable
add_executable(errorgraph_viewer
  src/errorgraph_viewer.cpp
)

target_link_libraries(errorgraph_viewer
  errorgraph_dot
  rclcpp::rclcpp
  mrs_lib::mrs_lib
  ${mrs_msgs_TARGETS}
  ${OpenCV_LIBRARIES}
)

## Install
install(
  TARGETS errorgraph_viewer
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

## --------------------------------------------------------------
## |                           testing                          |
## --------------------------------------------------------------

if(ENABLE_TESTS)

  if(NOT DEFINED ENV{IN_NIX_SHELL})
    message(WARNING "Compiling lint tests")
    find_package(ament_cmake_clang_format REQUIRED)
    ament_clang_format(CONFIG_FILE "${PROJECT_SOURCE_DIR}/.clang-format")
    find_package(ament_cmake_xmllint REQUIRED)
    ament_xmllint()
  endif()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_errorgraph_dot test/errorgraph_dot/test.cpp)
  target_link_libraries(test_errorgraph_dot errorgraph_dot)

endif()

ament_package()
