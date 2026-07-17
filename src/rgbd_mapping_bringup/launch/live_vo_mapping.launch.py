from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    share = get_package_share_directory('rgbd_mapping_bringup')
    return LaunchDescription([
        Node(package='rgbd_vo_ros', executable='rgbd_vo_node', name='rgbd_vo_node'),
        Node(package='rgbd_mapping_ros', executable='vo_guided_mapping_node',
             parameters=[os.path.join(share, 'config', 'ros_mapping.yaml')]),
    ])
