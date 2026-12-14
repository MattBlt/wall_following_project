"""Robot reale: wall following + EKF + SLAM + conteggio giri, tutto acceso di default.
Il bringup del costruttore si lancia a parte; RViz sul PC con rviz.launch.py.

    ros2 launch limo_wf_bringup real.launch.py laps:=3              # 3 giri, poi homing
    ros2 launch limo_wf_bringup real.launch.py laps:=3 homing:=false
    ros2 run limo_wf tastiera                                        # (sul PC) H = homing
    ros2 launch limo_wf_bringup real.launch.py slam:=false ekf:=false
    ros2 launch limo_wf_bringup real.launch.py laser_yaw_offset_deg:=-9.5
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
        DeclareLaunchArgument('homing', default_value='true'),
        # Calibrazione del LiDAR del LIMO di laboratorio (3/12/2026): a robot parallelo
        # alla parete angle valeva +0.155 rad, quindi -8.9 gradi. Da ricontrollare a
        # inizio sessione: robot parallelo alla parete, angle su /wall_info vicino a 0.
        DeclareLaunchArgument('laser_yaw_offset_deg', default_value='-8.9'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'wall_following.launch.py')),
            launch_arguments={'topic_map': 'topics_real.yaml',
                              'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'laps': LaunchConfiguration('laps'),
                              'homing': LaunchConfiguration('homing'),
                              'laser_yaw_offset_deg':
                                  LaunchConfiguration('laser_yaw_offset_deg')}.items()),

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
