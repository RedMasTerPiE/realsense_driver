
cmake_minimum_required(VERSION 3.8)
project(realsense_driver)

# C++ standard
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

# Compiler warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS 2 dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)

# External dependencies
find_package(realsense2 REQUIRED)
find_package(OpenCV REQUIRED)

# Build executable
add_executable(driver_node
    src/driver_node.cpp
)

# ROS 2 dependencies
ament_target_dependencies(driver_node
    rclcpp
    sensor_msgs
    cv_bridge
)

# RealSense and OpenCV libraries
target_link_libraries(driver_node
    realsense2::realsense2
    ${OpenCV_LIBS}
)

# Include directories
target_include_directories(driver_node PRIVATE
    ${OpenCV_INCLUDE_DIRS}
)

# Install executable
install(TARGETS driver_node
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
