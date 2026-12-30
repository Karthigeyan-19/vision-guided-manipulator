cmake_minimum_required(VERSION 3.8)

project(manipulator_bringup)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        launch
        urdf
        config
        worlds
    DESTINATION
        share/${PROJECT_NAME}
)

install(
    PROGRAMS
        scripts/system_ready.py
    DESTINATION
        lib/${PROJECT_NAME}
)

ament_package()
