cmake_minimum_required(VERSION 3.10)
project(cancel_command_dora_node)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()
find_package(Python3 COMPONENTS Interpreter REQUIRED)
find_package(Threads REQUIRED)

set(DORA_INCLUDE_DIR "$ENV{HOME}/dora-main/apis/c/node")
set(DORA_LIB_PATH "$ENV{HOME}/dora-main/target/release/libdora_node_api_c.a")
if(NOT EXISTS "${DORA_INCLUDE_DIR}/node_api.h" OR NOT EXISTS "${DORA_LIB_PATH}")
  message(FATAL_ERROR "Dora C API not found under $ENV{HOME}/dora-main")
endif()

add_executable(cancel_command_dora_node
  src/cancel_command_dora_node.cpp
  ../navigation_control/src/cancel_command.cpp)
target_include_directories(cancel_command_dora_node PRIVATE
  ../navigation_control/include ${DORA_INCLUDE_DIR})
target_link_libraries(cancel_command_dora_node PRIVATE
  ${DORA_LIB_PATH} Threads::Threads m rt dl pthread)
target_compile_options(cancel_command_dora_node PRIVATE -Wall -Wextra)

add_test(NAME cancel_bridge_source_boundary
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_source_boundary.py)
