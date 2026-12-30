cmake_minimum_required(VERSION 3.8)

project(manipulator_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR
   CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)


add_executable(
    arm_control
    src/arm_control.cpp
)

ament_target_dependencies(
    arm_control
    rclcpp
    moveit_ros_planning_interface
    geometry_msgs
)


add_executable(
    scene_control
    src/scene_control.cpp
)

ament_target_dependencies(
    scene_control
    rclcpp
    moveit_ros_planning_interface
    moveit_msgs
    shape_msgs
    geometry_msgs
)


add_executable(
    pick_place
    src/pick_place.cpp
)

ament_target_dependencies(
    pick_place
    rclcpp
    moveit_ros_planning_interface
    moveit_msgs
    geometry_msgs
)


install(
    TARGETS
        arm_control
        scene_control
        pick_place
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
