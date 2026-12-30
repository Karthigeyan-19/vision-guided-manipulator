import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    ExecuteProcess,
    LogInfo
)

from launch.conditions import IfCondition

from launch.event_handlers import OnProcessExit

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    bringup_share = get_package_share_directory(
        'manipulator_bringup'
    )

    launch_directory = os.path.join(
        bringup_share,
        'launch'
    )

    # Configuration options
    dashboard = LaunchConfiguration(
        'dashboard'
    )

    run_pick_place = LaunchConfiguration(
        'run_pick_place'
    )

    dashboard_argument = DeclareLaunchArgument(
        'dashboard',
        default_value='false',
        description='Open perception dashboard'
    )

    pick_place_argument = DeclareLaunchArgument(
        'run_pick_place',
        default_value='false',
        description=(
            'Automatically execute one '
            'vision-guided pick-and-place operation'
        )
    )

    # Gazebo simulation
    gazebo = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(
                launch_directory,
                'gazebo.launch.py'
            )

        )

    )

    # Camera and TF2
    camera = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(
                launch_directory,
                'camera.launch.py'
            )

        )

    )

    # MoveIt and RViz
    moveit = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(
                launch_directory,
                'moveit.launch.py'
            )

        )

    )

    # OpenCV perception
    object_detector = Node(

        package='manipulator_perception',

        executable='object_detector',

        name='object_detector',

        output='screen',

        parameters=[{
            'use_sim_time': True
        }]

    )

    # Optional perception dashboard
    dashboard_view = ExecuteProcess(

        cmd=[
            'ros2',
            'run',
            'rqt_image_view',
            'rqt_image_view',
            '/perception/dashboard'
        ],

        condition=IfCondition(
            dashboard
        ),

        output='screen'

    )

    # Startup verification
    system_ready = Node(

        package='manipulator_bringup',

        executable='system_ready.py',

        name='system_ready',

        output='screen',

        parameters=[{
            'use_sim_time': True
        }]

    )

    # Optional autonomous manipulation
    pick_place = Node(

        package='manipulator_control',

        executable='pick_place',

        name='pick_place',

        output='screen',

        parameters=[{

            'use_sim_time': True,

            'vision_guided': True,

            'lift_only': False

        }],

        condition=IfCondition(
            run_pick_place
        )

    )

    # Called once system verification exits
    def on_system_ready(event, context):

        if event.returncode == 0:

            return [

                LogInfo(
                    msg=(
                        'System ready. '
                        'Workbench collision object registered.'
                    )
                ),

                pick_place

            ]

        return [

            LogInfo(
                msg=(
                    'System readiness verification failed. '
                    'Automatic robot motion will not start. '
                    'Inspect the startup logs.'
                )
            )

        ]

    readiness_handler = RegisterEventHandler(

        OnProcessExit(

            target_action=system_ready,

            on_exit=on_system_ready

        )

    )

    return LaunchDescription([

        dashboard_argument,

        pick_place_argument,

        readiness_handler,

        gazebo,

        camera,

        moveit,

        object_detector,

        dashboard_view,

        system_ready

    ])
