import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    LogInfo,
)

from launch.event_handlers import OnProcessExit

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)

from launch_ros.actions import Node


def generate_launch_description():

    # Package paths
    bringup_share = get_package_share_directory(
        "manipulator_bringup"
    )

    panda_share = get_package_share_directory(
        "moveit_resources_panda_description"
    )

    gazebo_share = get_package_share_directory(
        "ros_gz_sim"
    )

    # File paths
    xacro_file = os.path.join(
        bringup_share,
        "urdf",
        "panda_gazebo.urdf.xacro"
    )

    controllers_file = os.path.join(
        bringup_share,
        "config",
        "ros2_controllers.yaml"
    )

    world_file = os.path.join(
        bringup_share,
        "worlds",
        "manipulation_world.sdf"
    )

    # Robot description for ROS and MoveIt
    robot_description = xacro.process_file(
        xacro_file,
        mappings={
            "anchor": "false",
            "controllers_file": controllers_file
        }
    ).toxml()

    # Anchored robot description for Gazebo
    gazebo_description = xacro.process_file(
        xacro_file,
        mappings={
            "anchor": "true",
            "controllers_file": controllers_file
        }
    ).toxml()

    # Robot mesh resource paths
    resource_path = os.pathsep.join(
        filter(
            None,
            [
                os.path.dirname(panda_share),
                os.environ.get("GZ_SIM_RESOURCE_PATH", "")
            ]
        )
    )

    resources = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        resource_path
    )

    # Launch our custom Gazebo world
    gazebo = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_share,
                "launch",
                "gz_sim.launch.py"
            )
        ),

        launch_arguments={
            "gz_args": "-r " + world_file
        }.items()
    )

    # Robot state publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True
        }]
    )

    # World-to-base transformation
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--frame-id", "world",
            "--child-frame-id", "panda_link0"
        ],
        output="screen"
    )

    # Gazebo simulation clock
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen"
    )

    # Spawn Panda in the custom world
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", "manipulation_world",
            "-name", "panda",
            "-string", gazebo_description
        ],
        output="screen"
    )

    # Load ROS 2 controllers
    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "panda_arm_controller",
            "panda_hand_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60"
        ],
        output="screen"
    )

    def on_robot_spawned(event, context):

        if event.returncode == 0:

            return [controller_spawner]

        return [
            LogInfo(
                msg="Robot spawning failed. Controllers not started."
            )
        ]

    spawn_event = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=on_robot_spawned
        )
    )

    return LaunchDescription([

        resources,
        gazebo,
        robot_state_publisher,
        static_tf,
        clock_bridge,
        spawn_event,
        spawn_robot

    ])
