from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # config: nome del file dentro rviz/ (wall_following.rviz con Fixed Frame odom,
    # slam.rviz con Fixed Frame map e la mappa: richiede lo SLAM acceso)
    rviz_cfg = PathJoinSubstitution([FindPackageShare('limo_wf_bringup'), 'rviz',
                                     LaunchConfiguration('config')])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('config', default_value='wall_following.rviz'),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': ParameterValue(
                 LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
