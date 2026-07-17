from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    share = get_package_share_directory('rgbd_mapping_bringup')
    return LaunchDescription([
        Node(package='rgbd_vo_ros', executable='tum_rgbd_publisher', name='tum_rgbd_publisher',
             parameters=[{'dataset': os.path.abspath('data/tum_rgbd/rgbd_dataset_freiburg1_desk')}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'live_vo_mapping.launch.py'))),
    ])
