from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(get_package_share_directory("rgbd_vo_bringup"), "config", "vo_ros.yaml")
    dataset = LaunchConfiguration("dataset")
    max_frames = LaunchConfiguration("max_frames")
    rate = LaunchConfiguration("publish_rate_hz")
    return LaunchDescription([
        DeclareLaunchArgument("dataset"),
        DeclareLaunchArgument("max_frames", default_value="0"),
        DeclareLaunchArgument("publish_rate_hz", default_value="15.0"),
        Node(package="rgbd_vo_ros", executable="rgbd_vo_node", name="rgbd_vo_node",
             parameters=[config], output="screen"),
        Node(package="rgbd_vo_ros", executable="tum_rgbd_publisher", name="tum_rgbd_publisher",
             parameters=[{"dataset": dataset, "max_frames": max_frames,
                          "publish_rate_hz": rate, "shutdown_on_complete": False}], output="screen"),
    ])
