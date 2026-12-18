cmake_minimum_required(VERSION 3.8)
project(qrb_ros_nn_inference)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

include_directories(
  ./include
)

ament_auto_add_library(qrb_ros_inference_node SHARED src/qrb_ros_inference_node.cpp)

rclcpp_components_register_nodes(
  qrb_ros_inference_node
  PLUGIN "qrb_ros::nn_inference::QrbRosInferenceNode")

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  find_package(ament_cmake_test REQUIRED)
  find_program(CLANG_FORMAT_EXECUTABLE NAMES clang-format)
  if(NOT CLANG_FORMAT_EXECUTABLE)
    message(FATAL_ERROR "clang-format is required when BUILD_TESTING is enabled")
  endif()
  file(GLOB_RECURSE format_sources
    "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/*.cpp")
  ament_add_test(clang_format
    COMMAND "${CLANG_FORMAT_EXECUTABLE}" --dry-run --Werror --style=file ${format_sources}
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)

  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
