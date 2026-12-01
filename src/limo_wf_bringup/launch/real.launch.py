"""Robot reale: wall following + EKF + SLAM + conteggio giri, tutto acceso di default.
Il bringup del costruttore si lancia a parte; RViz sul PC con rviz.launch.py.

    ros2 launch limo_wf_bringup real.launch.py laps:=3
    ros2 launch limo_wf_bringup real.launch.py slam:=false ekf:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup = get_package_share_directory('limo_wf_bringup')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('laps', default_value='0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'wall_following.launch.py')),
            launch_arguments={'topic_map': 'topics_real.yaml',
                              'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'laps': LaunchConfiguration('laps')}.items()),

        DeclareLaunchArgument('ekf', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'ekf.launch.py')),
            launch_arguments={'topic_map': 'topics_real.yaml',
                              'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
            condition=IfCondition(LaunchConfiguration('ekf'))),

        # SLAM acceso di default, come in simulazione. Richiede un solo publisher di
        # odom -> base_link (l'EKF): vedi la sezione F della preparazione al laboratorio.
        DeclareLaunchArgument('slam', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'slam.launch.py')),
            launch_arguments={'topic_map': 'topics_real.yaml',
                              'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
            condition=IfCondition(LaunchConfiguration('slam'))),

    ])
