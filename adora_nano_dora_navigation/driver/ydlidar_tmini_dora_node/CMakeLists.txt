cmake_minimum_required(VERSION 3.10)
project(ydlidar_tmini_dora_node)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -Wall -Wextra")

find_package(Threads REQUIRED)

set(DORA_INCLUDE_DIR "")
set(DORA_OPERATOR_DIR "")
set(DORA_LIB_PATH "")
foreach(_dora_base "$ENV{HOME}/dora" "$ENV{HOME}/dora-main" "$ENV{HOME}/Public/dora")
  if(EXISTS "${_dora_base}/apis/c/node/node_api.h" AND NOT DORA_INCLUDE_DIR)
    set(DORA_INCLUDE_DIR "${_dora_base}/apis/c/node")
    set(DORA_OPERATOR_DIR "${_dora_base}/apis/c/operator")
  endif()
endforeach()
foreach(_dora_lib
    "$ENV{HOME}/dora/target/release/libdora_node_api_c.a"
    "$ENV{HOME}/dora-main/target/release/libdora_node_api_c.a"
    "$ENV{HOME}/Public/dora/target/release/libdora_node_api_c.a")
  if(EXISTS "${_dora_lib}" AND NOT DORA_LIB_PATH)
    set(DORA_LIB_PATH "${_dora_lib}")
  endif()
endforeach()

set(BUILD_EXAMPLES OFF CACHE BOOL "Disable YDLIDAR SDK examples" FORCE)
set(BUILD_TEST OFF CACHE BOOL "Disable YDLIDAR SDK tests" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "Build YDLIDAR SDK statically" FORCE)
add_subdirectory(sdk sdk_vendor)

enable_testing()
add_executable(scan_contract_test tests/scan_contract_test.cpp)
target_include_directories(scan_contract_test PRIVATE src)
add_test(NAME scan_contract COMMAND scan_contract_test)

add_executable(tmini_config_test tests/tmini_config_test.cpp)
target_include_directories(tmini_config_test PRIVATE src)
add_test(NAME tmini_config COMMAND tmini_config_test)

if(DORA_INCLUDE_DIR AND DORA_LIB_PATH)
  add_executable(ydlidar_tmini_dora_node src/ydlidar_tmini_dora_node.cpp)
  target_include_directories(ydlidar_tmini_dora_node PRIVATE
    src ${DORA_INCLUDE_DIR} ${DORA_OPERATOR_DIR} sdk sdk/core sdk/src
    ${CMAKE_CURRENT_BINARY_DIR}/sdk_vendor)
  target_link_libraries(ydlidar_tmini_dora_node PRIVATE
    ydlidar_sdk Threads::Threads ${DORA_LIB_PATH} m rt dl pthread)
else()
  message(FATAL_ERROR "Dora C API headers or library not found")
endif()
