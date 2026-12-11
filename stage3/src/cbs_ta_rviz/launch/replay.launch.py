from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """launch cbs_ta_replay node and rviz2 with case args"""
    pkg_share = Path(get_package_share_directory('cbs_ta_rviz'))
    cases_dir = pkg_share.parents[3] / 'cases'
    default_rviz = pkg_share / 'rviz' / 'replay.rviz'

    replay_node = Node(
        package='cbs_ta_rviz',
        executable='replay_node',
        name='cbs_ta_replay',
        output='screen',
        parameters=[{
            'input_file': LaunchConfiguration('input_file'),
            'trajectory_file': LaunchConfiguration('trajectory_file'),
            'pause_step': LaunchConfiguration('pause_step'),
            'step_period': LaunchConfiguration('step_period'),
            'loop': LaunchConfiguration('loop'),
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'input_file',
            default_value=str(cases_dir / 'input.yaml'),
            description='Path to input map YAML',
        ),
        DeclareLaunchArgument(
            'trajectory_file',
            default_value=str(cases_dir / 'case_a_root_conflict.yaml'),
            description='Path to trajectory YAML',
        ),
        DeclareLaunchArgument(
            'pause_step',
            default_value='3',
            description='Step index to pause replay (-1 for no pause)',
        ),
        DeclareLaunchArgument(
            'step_period',
            default_value='1.0',
            description='Seconds per planning step',
        ),
        DeclareLaunchArgument(
            'loop',
            default_value='false',
            description='Loop replay after reaching final step',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=str(default_rviz),
            description='Path to RViz2 config file',
        ),
        replay_node,
        rviz_node,
    ])
