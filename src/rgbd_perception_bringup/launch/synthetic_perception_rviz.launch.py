import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch_ros.actions import Node


def report_rviz_exit(context):
    if context.is_shutdown:
        return []
    get_logger('synthetic_perception_rviz').error(
        'RViz2 exited. If this was not caused by Ctrl+C, inspect the preceding '
        'rviz2 output for rendering, transformer, or plugin errors.'
    )
    return []


def generate_launch_description():
    share = get_package_share_directory('rgbd_perception_bringup')
    pipeline_launch = os.path.join(share, 'launch', 'synthetic_perception.launch.py')
    rviz_config = os.path.join(share, 'rviz', 'synthetic_perception.rviz')

    pipeline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pipeline_launch),
        launch_arguments={'rviz': 'false'}.items(),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='synthetic_perception_rviz',
        arguments=['-d', rviz_config],
        output='screen',
    )
    rviz_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=rviz,
            on_exit=[
                OpaqueFunction(function=report_rviz_exit),
            ],
        )
    )

    return LaunchDescription([pipeline, rviz, rviz_exit])
