cmake_minimum_required(VERSION 3.15)
project(px4_mavsdk_waypoint_mission LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(MAVSDK REQUIRED)

add_executable(waypoint_mission waypoint_mission.cpp)
target_link_libraries(waypoint_mission PRIVATE MAVSDK::mavsdk)
