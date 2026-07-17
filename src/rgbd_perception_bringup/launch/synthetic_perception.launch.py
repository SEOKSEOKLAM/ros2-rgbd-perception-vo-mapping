from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    share = get_package_share_directory('rgbd_perception_bringup')
    default_perception = os.path.join(share, 'config', 'perception.yaml')
    costmap = os.path.join(share, 'config', 'costmap.yaml')
    synthetic = os.path.join(share, 'config', 'synthetic.yaml')
    scene, rviz = LaunchConfiguration('scene'), LaunchConfiguration('rviz')
    synthetic_fps = LaunchConfiguration('synthetic_fps')
    perception = LaunchConfiguration('perception_config')
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='multi_obstacle'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('synthetic_fps', default_value='10.0'),
        DeclareLaunchArgument('perception_config', default_value=default_perception),
        Node(package='rgbd_perception_ros', executable='synthetic_rgbd_publisher', parameters=[synthetic, {'scene': scene, 'fps': synthetic_fps}]),
        Node(package='rgbd_perception_ros', executable='rgbd_to_cloud_node', parameters=[perception]),
        Node(package='rgbd_perception_ros', executable='cloud_filter_node', parameters=[perception]),
        Node(package='rgbd_perception_ros', executable='obstacle_detector_node', parameters=[perception]),
        Node(package='rgbd_perception_ros', executable='local_occupancy_grid_node', parameters=[costmap]),
        Node(package='rgbd_perception_ros', executable='image_feature_node'),
        Node(package='rgbd_perception_ros', executable='benchmark_metrics_node'),
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--x','0','--y','0','--z','0','--yaw','0','--pitch','0','--roll','0','--frame-id','base_link','--child-frame-id','camera_link']),
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--x','0','--y','0','--z','0','--yaw','0','--pitch','0','--roll','0','--frame-id','local_map','--child-frame-id','base_link']),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share,'rviz','config.rviz')], condition=IfCondition(rviz)),
    ])
