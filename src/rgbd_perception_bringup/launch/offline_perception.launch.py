from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
def generate_launch_description():
    share=get_package_share_directory('rgbd_perception_bringup')
    p=os.path.join(share,'config','perception.yaml'); c=os.path.join(share,'config','costmap.yaml')
    return LaunchDescription([DeclareLaunchArgument('sequence_path',default_value='data/sample_sequence'),
      Node(package='rgbd_perception_ros',executable='offline_rgbd_publisher',parameters=[os.path.join(share,'config','offline.yaml'),{'sequence_path':LaunchConfiguration('sequence_path')}]),
      Node(package='rgbd_perception_ros',executable='rgbd_to_cloud_node',parameters=[p]),Node(package='rgbd_perception_ros',executable='cloud_filter_node',parameters=[p]),Node(package='rgbd_perception_ros',executable='obstacle_detector_node',parameters=[p]),Node(package='rgbd_perception_ros',executable='local_occupancy_grid_node',parameters=[c])])
