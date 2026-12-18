cmake_minimum_required(VERSION 3.8)
project(qrb_inference_manager VERSION 1.1.1)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

include_directories(
  include
)

set(SOURCES
  src/qrb_inference_manager.cpp
  src/qnn_inference/qnn_inference.cpp
  src/qnn_inference/qnn_inference_impl.cpp
  src/qnn_delegate_inference/qnn_delegate_inference.cpp
)

ament_auto_add_library(qrb_inference_manager SHARED ${SOURCES})
target_include_directories(qrb_inference_manager PRIVATE /usr/include/QNN)
target_link_libraries(qrb_inference_manager tensorflowlite_c QnnTFLiteDelegate)

set_target_properties(
  qrb_inference_manager PROPERTIES
  VERSION ${PROJECT_VERSION}
  SOVERSION 0
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../.clang-format")

  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tensor_copy test/test_tensor_copy.cpp)
  target_include_directories(test_tensor_copy PRIVATE include /usr/include/QNN)
  target_link_libraries(test_tensor_copy qrb_inference_manager)
endif()

ament_auto_package()
