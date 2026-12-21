cmake_minimum_required(VERSION 3.22.1)

find_package(rclcpp REQUIRED)
find_package(autoware_planning_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_library(trajectory_ros2_interface
        src/trajectory_ros2_interface.cpp
)

target_include_directories(trajectory_ros2_interface
        PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(trajectory_ros2_interface
        PUBLIC
        trajectory
        logging
        rclcpp::rclcpp
        ${autoware_planning_msgs_TARGETS}
        ${nav_msgs_TARGETS}
)
