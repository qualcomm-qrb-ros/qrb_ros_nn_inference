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

# QAIRT packages install QNN headers under include/QNN. Older SDK installs
# expose the same headers directly under include.
find_path(QNN_INCLUDE_DIR NAMES QnnInterface.h PATH_SUFFIXES QNN)
if(NOT QNN_INCLUDE_DIR)
  message(FATAL_ERROR "QNN headers not found. Install libqnn-dev or set QNN_INCLUDE_DIR.")
endif()

include_directories(
  include
)

# The qairt-headers package installs the QNN headers here.
if(EXISTS /usr/include/QNN)
  include_directories(/usr/include/QNN)
endif()

set(SOURCES
  src/qrb_inference_manager.cpp
  src/qnn_inference/qnn_inference.cpp
  src/qnn_inference/qnn_inference_impl.cpp
  src/qnn_delegate_inference/qnn_delegate_inference.cpp
)

ament_auto_add_library(qrb_inference_manager SHARED ${SOURCES})
target_include_directories(qrb_inference_manager SYSTEM PUBLIC ${QNN_INCLUDE_DIR})
target_link_libraries(qrb_inference_manager tensorflowlite_c QnnTFLiteDelegate)

set_target_properties(
  qrb_inference_manager PROPERTIES
  VERSION ${PROJECT_VERSION}
  SOVERSION 0
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
