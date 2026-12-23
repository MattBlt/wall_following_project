"""Driver della LIMO reale per ROS 2 Humble (dal 16/12/2026).

Robot: LIMO Pro con Jetson Orin Nano, sistema di fabbrica Ubuntu 20.04 + Foxy. ROS 2 Humble
gira in una distrobox (`humble`, home ~/humble_home) con i driver AgileX compilati in
~/limo_ws: limo_ros2 (versione Humble) e ydlidar_ros2_driver (ramo humble, YDLidar-SDK in
/usr/local del container).

    ros2 launch limo_wf_bringup driver_real.launch.py                    # con EKF (default)
    ros2 launch limo_wf_bringup driver_real.launch.py pub_odom_tf:=true  # senza EKF
    ros2 launch limo_wf_bringup driver_real.launch.py laser_yaw_deg:=-6.0

Perche' non i launch del costruttore:
- limo_base/launch/limo_base.launch.py (Humble) e' scritto per la LIMO ROS2 col NUC: porta
  `ttylimo`, argomenti dichiarati ma non esportati, odometria rimappata su /wheel/odom.
  Qui il telaio e' su ttyTHS0 e l'odometria resta su /odom.
- limo_bringup/param/ydlidar.yaml del robot e' configurato per un X2 (115200 baud) e da'
  solo timeout. Il LiDAR e' un YDLIDAR T-mini Plus (230400 baud, 10 Hz, 4 kHz): si usa
  params/Tmini.yaml del driver, con porta e frame sovrascritti qui.

1. pub_odom_tf: con l'EKF acceso il TF odom->base_link lo pubblica solo l'EKF (default false).
2. TF base_link -> laser_link: x = 0.18 m come sulla LIMO Pro del 2-3/12 (stesso modello).
   Lo yaw va calibrato su ogni robot (sull'altra Pro era -8.9 gradi, su questa -5.6 il
   17/12): robot parallelo alla parete, `angle` su /wall_info vicino a 0. La correzione sta SOLO qui: wall_detection somma
   laser_yaw_offset_deg allo yaw del TF, quindi quell'argomento di real.launch.py resta 0.
3. TF base_link -> imu_link (frame dell'IMU verificato il 16/12).

La versione per la Pro del 2-3/12 (Foxy, launch del costruttore incluso) e' in git prima del
16/12/2026.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def static_tf(name, parent, child, x=0.0, y=0.0, z=0.0, yaw=0.0):
    # sintassi di Humble con le opzioni nominate (angoli in radianti)
    return Node(package='tf2_ros', executable='static_transform_publisher', name=name,
                arguments=['--x', str(x), '--y', str(y), '--z', str(z), '--yaw', str(yaw),
                           '--frame-id', parent, '--child-frame-id', child])


def launch_setup(context, *args, **kwargs):
    pub_tf = LC('pub_odom_tf').perform(context).lower() == 'true'
    laser_yaw = math.radians(float(LC('laser_yaw_deg').perform(context)))
    laser_x = float(LC('laser_x').perform(context))
    lidar_params = LC('lidar_params').perform(context) or os.path.join(
        get_package_share_directory('ydlidar_ros2_driver'), 'params', 'Tmini.yaml')

    return [
        Node(package='limo_base', executable='limo_base', name='limo_base_node',
             output='screen', emulate_tty=True,
             parameters=[{'port_name': LC('port_name').perform(context),
                          'odom_frame': 'odom',
                          'base_frame': 'base_link',
                          'pub_odom_tf': pub_tf,
                          'use_mcnamu': False}]),

        # su Humble il dizionario dopo il file vince: porta e frame del nostro robot
        Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
             name='ydlidar_ros2_driver_node', output='screen', emulate_tty=True,
             parameters=[lidar_params,
                         {'port': LC('lidar_port').perform(context),
                          'frame_id': 'laser_link',
                          'inverted': LC('lidar_inverted').perform(context).lower() == 'true',
                          'reversion': LC('lidar_reversion').perform(context).lower() == 'true',
                          'range_min': float(LC('lidar_range_min').perform(context))}]),

        static_tf('base_link_to_laser_link', 'base_link', 'laser_link',
                  x=laser_x, yaw=laser_yaw),
        static_tf('base_link_to_imu_link', 'base_link', 'imu_link'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pub_odom_tf', default_value='false'),
        DeclareLaunchArgument('port_name', default_value='ttyTHS0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ydlidar'),
        DeclareLaunchArgument('lidar_params', default_value='',
                              description='vuoto = params/Tmini.yaml di ydlidar_ros2_driver'),
        # Orientamento della scansione: inverted specchia, reversion ruota di 180 gradi.
        # Verificato il 17/12 col punto piu' vicino della scansione (0 gradi = davanti,
        # +90 = sinistra): con i valori di fabbrica (entrambi true) una mano davanti compariva
        # a 180 gradi e il muro a destra veniva visto a sinistra, cioe' scansione ruotata di
        # 180 gradi. Giusto: inverted true, reversion false.
        DeclareLaunchArgument('lidar_inverted', default_value='true'),
        DeclareLaunchArgument('lidar_reversion', default_value='false'),
        # Riflessi sulla scocca: due montanti posteriori a ~12 cm (a +-145 gradi). Con 0.15 m
        # il driver li scarta prima di wall_detection e dello SLAM.
        DeclareLaunchArgument('lidar_range_min', default_value='0.15'),
        DeclareLaunchArgument('laser_x', default_value='0.18'),
        # Calibrato il 17/12: robot parallelo alla parete, angle su /wall_info = +0.0983 rad
        # (5.63 gradi, dev. 0.50 gradi su 45 scansioni) con yaw 0; con -5.6 angle ~ 0.00.
        # Da ricontrollare a inizio sessione (robot parallelo, angle vicino a 0).
        DeclareLaunchArgument('laser_yaw_deg', default_value='-5.6'),
        OpaqueFunction(function=launch_setup),
    ])
