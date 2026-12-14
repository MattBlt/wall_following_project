"""Driver del LIMO reale: replica di limo_bringup/limo_start.launch.py con due differenze.

1. pub_odom_tf esposto come argomento. Con il nostro EKF acceso il TF odom->base_link
   lo deve pubblicare solo l'EKF, quindi qui il default e' False.
       ros2 launch limo_wf_bringup driver_real.launch.py                    # con EKF
       ros2 launch limo_wf_bringup driver_real.launch.py pub_odom_tf:=True  # senza EKF

2. TF base_link -> laser_link con lo yaw del LiDAR calibrato. Sul LIMO di laboratorio
   (3/12/2026), a robot parallelo alla parete, angle su /wall_info valeva +0.155 rad con
   il TF del costruttore (yaw 0): il sensore e' ruotato di circa -8.9 gradi. Correggendo
   il TF ne beneficiano sia wall_detection sia lo SLAM. Con questo driver
   laser_yaw_offset_deg di wall_detection deve restare 0 (default di real.launch.py),
   altrimenti la correzione si applica due volte.
   Controllo a inizio sessione: robot parallelo alla parete, angle vicino a 0.
       ros2 launch limo_wf_bringup driver_real.launch.py laser_yaw_deg:=-9.5

Il resto (base, LiDAR YDLIDAR, TF statici di camera e IMU) e' identico all'originale,
che non viene modificato: il robot e' condiviso.
"""
import math

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def static_tf(name, x, y, z, yaw, parent, child):
    # Foxy: x y z yaw pitch roll frame_id child_frame_id (angoli in radianti)
    return Node(package='tf2_ros', executable='static_transform_publisher', name=name,
                arguments=[str(x), str(y), str(z), str(yaw), '0', '0', parent, child])


def launch_setup(context, *args, **kwargs):
    laser_yaw = math.radians(float(LaunchConfiguration('laser_yaw_deg').perform(context)))
    return [
        static_tf('base_link_to_laser_link', 0.18, 0, 0.0, laser_yaw, 'base_link', 'laser_link'),
        static_tf('base_link_to_camera_link', 0.18, 0, 0.18, 0.0, 'base_link', 'camera_link'),
        static_tf('base_link_to_imu_link', 0, 0, 0, 0.0, 'base_link', 'imu_link'),
    ]


def generate_launch_description():
    limo_base_dir = get_package_share_directory('limo_base')
    ydlidar_dir = get_package_share_directory('ydlidar_ros2_driver')

    return LaunchDescription([
        DeclareLaunchArgument('pub_odom_tf', default_value='False'),
        DeclareLaunchArgument('laser_yaw_deg', default_value='-8.9'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([limo_base_dir, '/launch/limo_base.launch.py']),
            launch_arguments={'pub_odom_tf': LaunchConfiguration('pub_odom_tf')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([ydlidar_dir, '/launch/ydlidar_launch.py'])),
        OpaqueFunction(function=launch_setup),
    ])
