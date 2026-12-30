import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node

from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    # Package directories
    bringup_share = get_package_share_directory(
        "manipulator_bringup"
    )

    panda_moveit_share = get_package_share_directory(
        "moveit_resources_panda_moveit_config"
    )

    # Our Gazebo-compatible robot description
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

    rviz_config = os.path.join(
        panda_moveit_share,
        "launch",
        "moveit.rviz"
    )

    # Load and configure MoveIt
    moveit_config = (

        MoveItConfigsBuilder(
            "moveit_resources_panda",
            package_name="moveit_resources_panda_moveit_config"
        )

        .robot_description(
            file_path=xacro_file,
            mappings={
                "anchor": "false",
                "controllers_file": controllers_file
            }
        )

        .robot_description_semantic(
            file_path="config/panda.srdf"
        )

        .robot_description_kinematics(
            file_path="config/kinematics.yaml"
        )

        .joint_limits(
            file_path="config/joint_limits.yaml"
        )

        .trajectory_execution(
            file_path="config/gripper_moveit_controllers.yaml"
        )

        .planning_pipelines(
            pipelines=["ompl"]
        )

        .planning_scene_monitor(
            publish_robot_description=False,
            publish_robot_description_semantic=True
        )

        .to_moveit_configs()
    )

    # MoveIt motion planning server
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": True
            }
        ]
    )

    # RViz visualisation
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {
                "use_sim_time": True
            }
        ]
    )

    return LaunchDescription([
        move_group,
        rviz
    ])
