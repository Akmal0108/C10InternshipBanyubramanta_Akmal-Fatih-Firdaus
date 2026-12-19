cmake_minimum_required(VERSION 3.8)
project(mavlink_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)

add_executable(mavlink_bridge_node
    src/mavlink_bridge_node.cpp
)
target_compile_features(mavlink_bridge_node PUBLIC cxx_std_17)

ament_target_dependencies(mavlink_bridge_node
    rclcpp
    sensor_msgs
    geometry_msgs
    std_msgs
    mavros_msgs
)

install(
    TARGETS mavlink_bridge_node
    DESTINATION lib/${PROJECT_NAME}
)

install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

ament_package()