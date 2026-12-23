cmake_minimum_required(VERSION 3.16)

project(mobile_robot_cascade_pid LANGUAGES CXX)

add_library(mobile_robot_cascade_pid SHARED
    core/bridge/CBridge.cpp
)

target_compile_features(mobile_robot_cascade_pid PRIVATE cxx_std_17)
target_include_directories(mobile_robot_cascade_pid PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/core"
)
set_target_properties(mobile_robot_cascade_pid PROPERTIES
    CXX_EXTENSIONS OFF
)
