cmake_minimum_required(VERSION 3.10)
project(navigation_status_bridge_dora_node)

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

add_executable(navigation_status_bridge_dora_node
  src/navigation_status_bridge_dora_node.cpp
  src/status_snapshot.cpp)
target_include_directories(navigation_status_bridge_dora_node PRIVATE
  src ${DORA_INCLUDE_DIR})
target_link_libraries(navigation_status_bridge_dora_node PRIVATE
  ${DORA_LIB_PATH} Threads::Threads m rt dl pthread)
target_compile_options(navigation_status_bridge_dora_node PRIVATE -Wall -Wextra)

add_executable(status_snapshot_test
  tests/status_snapshot_test.cpp
  src/status_snapshot.cpp)
target_include_directories(status_snapshot_test PRIVATE src)
target_compile_options(status_snapshot_test PRIVATE -Wall -Wextra)
add_test(NAME status_snapshot_test COMMAND status_snapshot_test)
add_test(
  NAME status_bridge_source_boundary
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_source_boundary.py)
