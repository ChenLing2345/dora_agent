cmake_minimum_required(VERSION 3.10)
project(goal_command_dora_node)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)

set(DORA_INCLUDE_DIR "$ENV{HOME}/dora-main/apis/c/node")
set(DORA_LIB_PATH "$ENV{HOME}/dora-main/target/release/libdora_node_api_c.a")
if(NOT EXISTS "${DORA_INCLUDE_DIR}/node_api.h" OR NOT EXISTS "${DORA_LIB_PATH}")
  message(FATAL_ERROR "Dora C API not found under $ENV{HOME}/dora-main")
endif()

add_executable(goal_command_dora_node src/goal_command_dora_node.cpp)
target_include_directories(goal_command_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_link_libraries(goal_command_dora_node PRIVATE
  ${DORA_LIB_PATH} Threads::Threads m rt dl pthread)
target_compile_options(goal_command_dora_node PRIVATE -Wall -Wextra)
