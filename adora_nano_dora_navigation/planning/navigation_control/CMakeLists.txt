cmake_minimum_required(VERSION 3.10)
project(navigation_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()

add_library(navigation_control STATIC src/cancel_command.cpp)
target_include_directories(navigation_control PUBLIC include)
target_compile_options(navigation_control PRIVATE -Wall -Wextra)

add_executable(cancel_command_test tests/cancel_command_test.cpp)
target_include_directories(cancel_command_test PRIVATE include)
target_link_libraries(cancel_command_test PRIVATE navigation_control)
target_compile_options(cancel_command_test PRIVATE -Wall -Wextra)
add_test(NAME cancel_command_test COMMAND cancel_command_test)
