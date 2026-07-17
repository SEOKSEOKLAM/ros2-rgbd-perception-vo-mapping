from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory('rgbd_perception_bringup')
    perception = os.path.join(share, 'config', 'perception.yaml')
    costmap = os.path.join(share, 'config', 'costmap.yaml')
    return LaunchDescription([
        Node(package='rgbd_perception_ros', executable='rgbd_to_cloud_node', parameters=[perception]),
        Node(package='rgbd_perception_ros', executable='cloud_filter_node', parameters=[perception]),
        Node(package='rgbd_perception_ros', executable='obstacle_detector_node', parameters=[perception]),
        Node(package='rgbd_perception_ros', executable='local_occupancy_grid_node', parameters=[costmap]),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--yaw', '0', '--pitch', '0', '--roll', '0',
                '--frame-id', 'base_link', '--child-frame-id', 'camera_link',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--yaw', '0', '--pitch', '0', '--roll', '0',
                '--frame-id', 'local_map', '--child-frame-id', 'base_link',
            ],
        ),
    ])
