cmake_minimum_required(VERSION 3.22.1)

# Trajectory output: AutoSteer's tracked ego path plus the rule-based speed
# profile, as one trajectory. No solver and no ONNX: it builds and runs on any
# CPU, the Arm targets included.
add_library(trajectory
        src/trajectory_generator.cpp
)

target_include_directories(trajectory
        PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)
