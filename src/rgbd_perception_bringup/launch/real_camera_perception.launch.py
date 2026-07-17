from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():
    p=os.path.join(get_package_share_directory('rgbd_perception_bringup'),'config','perception.yaml')
    return LaunchDescription([
      DeclareLaunchArgument('color_topic',default_value='/camera/color/image_raw'),DeclareLaunchArgument('depth_topic',default_value='/camera/depth/image_raw'),DeclareLaunchArgument('info_topic',default_value='/camera/camera_info'),
      Node(package='rgbd_perception_ros',executable='rgbd_to_cloud_node',parameters=[p],remappings=[('/camera/color/image_raw',LaunchConfiguration('color_topic')),('/camera/depth/image_raw',LaunchConfiguration('depth_topic')),('/camera/camera_info',LaunchConfiguration('info_topic'))]),
      Node(package='rgbd_perception_ros',executable='cloud_filter_node',parameters=[p]),Node(package='rgbd_perception_ros',executable='obstacle_detector_node',parameters=[p])])
