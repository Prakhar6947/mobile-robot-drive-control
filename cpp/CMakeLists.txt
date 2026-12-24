cmake_minimum_required(VERSION 3.14)
project(MobileRobotDriveControl LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(robot_pid_controller robot_pid_controller.cpp)

include(CTest)
if(BUILD_TESTING)
    add_executable(test_pid test_pid.cpp)
    add_test(NAME discrete_pid_tests COMMAND test_pid)
endif()
