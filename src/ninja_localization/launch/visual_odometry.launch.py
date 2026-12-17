from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


#odometria visual estereo (rtabmap stereo_odometry) con las ir de la realsense, emisor apagado
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("publish_tf", default_value="false"),
        Node(
            package="rtabmap_odom",
            executable="stereo_odometry",
            name="visual_odometry",
            output="screen",
            parameters=[
                PathJoinSubstitution([FindPackageShare("ninja_localization"), "config", "visual_odometry.yaml"]),
                {"use_sim_time": LaunchConfiguration("use_sim_time"),
                 "publish_tf": LaunchConfiguration("publish_tf")},
            ],
            remappings=[
                ("left/image_rect", "/camera/camera/infra1/image_rect_raw"),
                ("left/camera_info", "/camera/camera/infra1/camera_info"),
                ("right/image_rect", "/camera/camera/infra2/image_rect_raw"),
                ("right/camera_info", "/camera/camera/infra2/camera_info"),
                ("odom", "/visual_odometry"),
            ],
        ),
    ])
