from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


#odometria visual estereo (cuvslam) con las ir de la realsense, emisor apagado
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_tf", default_value="false"),
        DeclareLaunchArgument("debug_image", default_value="false"),
        Node(
            package="ninja_localization",
            executable="visual_odometry.py",
            output="screen",
            parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time"),
                         "publish_tf": LaunchConfiguration("publish_tf"),
                         "debug_image": LaunchConfiguration("debug_image")}],
            remappings=[
                ("left/image_rect", "/camera/camera/infra1/image_rect_raw"),
                ("left/camera_info", "/camera/camera/infra1/camera_info"),
                ("right/image_rect", "/camera/camera/infra2/image_rect_raw"),
                ("right/camera_info", "/camera/camera/infra2/camera_info"),
            ],
        ),
    ])
