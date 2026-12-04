cmake_minimum_required(VERSION 3.10)
project(pose_goal_dora_node)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -Wall -Wextra")
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)

set(DORA_INCLUDE_DIR "")
set(DORA_OPERATOR_DIR "")
set(DORA_LIB_PATH "")

foreach(_dora_base
    "$ENV{HOME}/dora"
    "$ENV{HOME}/dora-main"
    "$ENV{HOME}/Public/dora"
)
    if(EXISTS "${_dora_base}/apis/c/node/node_api.h" AND NOT DORA_INCLUDE_DIR)
        set(DORA_INCLUDE_DIR "${_dora_base}/apis/c/node")
        set(DORA_OPERATOR_DIR "${_dora_base}/apis/c/operator")
    endif()
endforeach()

foreach(_dora_lib
    "$ENV{HOME}/dora/target/release/libdora_node_api_c.a"
    "$ENV{HOME}/dora-main/target/release/libdora_node_api_c.a"
    "$ENV{HOME}/Public/dora/target/release/libdora_node_api_c.a"
)
    if(EXISTS "${_dora_lib}" AND NOT DORA_LIB_PATH)
        set(DORA_LIB_PATH "${_dora_lib}")
    endif()
endforeach()

if(NOT DORA_INCLUDE_DIR)
    message(FATAL_ERROR "DORA C API headers not found")
endif()
if(NOT DORA_LIB_PATH)
    message(FATAL_ERROR "DORA C API library not found. Build dora-node-api-c first.")
endif()

include_directories(
  ${DORA_INCLUDE_DIR}
  ${DORA_OPERATOR_DIR}
)

add_executable(pose_goal_dora_node
  src/pose_goal_dora_node.cpp
  src/goal_command.cpp
  ../navigation_control/src/cancel_command.cpp
)

target_include_directories(pose_goal_dora_node PRIVATE
  include
  ../navigation_control/include)

target_link_libraries(pose_goal_dora_node
  Threads::Threads
  ${DORA_LIB_PATH}
  m
  rt
  dl
  pthread
  nlohmann_json::nlohmann_json
)

enable_testing()
add_executable(goal_command_test
  tests/goal_command_test.cpp
  src/goal_command.cpp
)
target_include_directories(goal_command_test PRIVATE include)
target_link_libraries(goal_command_test PRIVATE nlohmann_json::nlohmann_json)
add_test(NAME goal_command COMMAND goal_command_test)
