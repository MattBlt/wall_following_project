"""Simulazione completa: Gazebo + wall following + EKF + SLAM + conteggio giri + RViz.

Tutto acceso di default; ogni blocco si spegne con il suo argomento:
    ros2 launch limo_wf_bringup sim.launch.py                    # tutto
    ros2 launch limo_wf_bringup sim.launch.py laps:=3            # parte da solo, si ferma dopo 3 giri
                                                                 # e torna sulla posa di partenza
    ros2 launch limo_wf_bringup sim.launch.py laps:=3 homing:=false    # senza homing a fine giri
    ros2 run limo_wf tastiera                                    # (altro terminale) H = homing
    ros2 param set /lap_counter laps 3                           # (ri)partenza da robot fermo
    ros2 launch limo_wf_bringup sim.launch.py slam:=false        # senza SLAM (e senza conteggio)
    ros2 launch limo_wf_bringup sim.launch.py ekf:=false         # senza EKF (lo SLAM non funziona)
    ros2 launch limo_wf_bringup sim.launch.py rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    sim = get_package_share_directory('limo_wf_sim')
    bringup = get_package_share_directory('limo_wf_bringup')
    slam = LaunchConfiguration('slam')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim, 'launch', 'gazebo.launch.py'))),

        # laps > 0: il robot parte da solo appena lo SLAM e' pronto e si ferma dopo
        # laps giri. laps = 0: nessuna partenza automatica (si parte con
        # ros2 param set /lap_counter laps N, o abilitando il controllore a mano)
        DeclareLaunchArgument('laps', default_value='0'),
        DeclareLaunchArgument('homing', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'wall_following.launch.py')),
            launch_arguments={'topic_map': 'topics_sim.yaml',
                              'use_sim_time': 'true',
                              'laps': LaunchConfiguration('laps'),
                              'homing': LaunchConfiguration('homing')}.items()),

        # con ekf:=false in simulazione non esiste la TF odom -> base_link
        # (il plugin non la pubblica piu'): RViz e SLAM restano senza odometria
        DeclareLaunchArgument('ekf', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'ekf.launch.py')),
            launch_arguments={'topic_map': 'topics_sim.yaml',
                              'use_sim_time': 'true'}.items(),
            condition=IfCondition(LaunchConfiguration('ekf'))),

        # SLAM acceso di default. Le prove batch che registrano la TF per rigiocarla
        # con run_slam.sh lo spengono esplicitamente (slam:=false in run_wf.sh).
        DeclareLaunchArgument('slam', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'slam.launch.py')),
            launch_arguments={'topic_map': 'topics_sim.yaml',
                              'use_sim_time': 'true'}.items(),
            condition=IfCondition(slam)),

        # configurazione di RViz scelta da sola: con lo SLAM la vista sulla mappa
        # (Fixed Frame map), senza la vista di sempre (Fixed Frame odom)
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PythonExpression(
                ["'slam.rviz' if '", slam, "'.lower() == 'true' else 'wall_following.rviz'"])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'rviz.launch.py')),
            launch_arguments={'use_sim_time': 'true',
                              'config': LaunchConfiguration('rviz_config')}.items(),
            condition=IfCondition(LaunchConfiguration('rviz'))),

    ])
