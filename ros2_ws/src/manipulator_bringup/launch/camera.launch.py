from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    camera_bridge = Node(

        package="ros_gz_bridge",

        executable="parameter_bridge",

        name="camera_bridge",

        output="screen",

        arguments=[

            "/camera/image"
            "@sensor_msgs/msg/Image"
            "[gz.msgs.Image",

            "/camera/depth_image"
            "@sensor_msgs/msg/Image"
            "[gz.msgs.Image",

            "/camera/camera_info"
            "@sensor_msgs/msg/CameraInfo"
            "[gz.msgs.CameraInfo"

        ],

        parameters=[{
            "use_sim_time": True,
            "override_frame_id": "camera_optical_frame"
        }]
    )


    camera_transform = Node(

        package="tf2_ros",

        executable="static_transform_publisher",

        name="camera_static_tf",

        output="screen",

        arguments=[

            "--x", "0.56",

            "--y", "0.0",

            "--z", "1.25",

            "--qx", "0.7071067812",

            "--qy", "-0.7071067812",

            "--qz", "0.0",

            "--qw", "0.0",

            "--frame-id", "panda_link0",

            "--child-frame-id", "camera_optical_frame"

        ],

        parameters=[{
            "use_sim_time": True
        }]
    )


    return LaunchDescription([

        camera_bridge,

        camera_transform

    ])
