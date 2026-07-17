from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(get_package_share_directory("rgbd_vo_bringup"), "config", "vo_ros.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("color_topic", default_value="/camera/color/image_raw"),
        DeclareLaunchArgument("depth_topic", default_value="/camera/depth/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/camera_info"),
        Node(package="rgbd_vo_ros", executable="rgbd_vo_node", name="rgbd_vo_node",
             parameters=[config], remappings=[
                 ("/camera/color/image_raw", LaunchConfiguration("color_topic")),
                 ("/camera/depth/image_raw", LaunchConfiguration("depth_topic")),
                 ("/camera/camera_info", LaunchConfiguration("camera_info_topic")),
             ], output="screen"),
    ])
