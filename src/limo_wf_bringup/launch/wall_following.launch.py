import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('limo_wf_bringup')

    # .perform(context) risolve l'argomento in una sola stringa vera
    topic_map = LaunchConfiguration('topic_map').perform(context)
    use_sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    laps = int(LaunchConfiguration('laps').perform(context))
    yaw_off = float(LaunchConfiguration('laser_yaw_offset_deg').perform(context))
    homing = LaunchConfiguration('homing').perform(context).lower() == 'true'

    with open(os.path.join(pkg, 'config', topic_map)) as f:
        cfg = yaml.safe_load(f)
    t, fr = cfg['topics'], cfg['frames']
    # parametri della piattaforma (identificati dalle bag): stessi algoritmi, robot diverso
    rb = cfg.get('robot', {})
    robot_det = {'control_point_x': float(rb.get('icr_x', 0.0))}
    robot_ctl = {'yaw_yield': float(rb.get('yaw_yield', 1.0)),
                 'actuator_lag': float(rb.get('actuator_lag', 0.0))}

    common = {'use_sim_time': use_sim}
    wall_detection_cfg = os.path.join(pkg, 'config', 'wall_detection.yaml')
    controller_cfg = os.path.join(pkg, 'config', 'wall_follow_controller.yaml')

    return [
        Node(package='limo_wf', executable='wall_detection', name='wall_detection',
             output='screen',
             parameters=[wall_detection_cfg, common,
                        {'laser_frame': fr['laser'], 'base_frame': fr['base'],
                         'laser_yaw_offset_deg': yaw_off}, robot_det],
             remappings=[('scan', t['scan']),
                         ('wall_info', '/wall_info'),
                         ('wall_markers', '/wall_markers')]),

        Node(package='limo_wf', executable='wall_follow_controller',
             name='wall_follow_controller', output='screen',
             parameters=[controller_cfg, common, robot_ctl],
             remappings=[('wall_info', '/wall_info'),
                         ('cmd_vel', t['cmd_vel']),
                         # lo stesso giroscopio che usa l'EKF (in simulazione con il bias)
                         ('imu', t['ekf_imu']),
                         ('yaw_yield_estimate', '/yaw_yield_estimate')]),

        # conta i giri sulla posa dello SLAM (map -> base_link) e disabilita il
        # controllore dopo 'laps' giri; laps = 0: conta soltanto. Senza SLAM non conta.
        Node(package='limo_wf', executable='lap_counter', name='lap_counter',
             output='screen',
             parameters=[common, {'laps': laps,
                                  'map_frame': fr['map'],
                                  'base_frame': fr['base'],
                                  'controller_node': '/wall_follow_controller'}],
             remappings=[('laps_completed', '/laps_completed'),
                         ('start_pose', '/start_pose'),
                         ('laps_done', '/laps_done'),
                         ('homing_status', '/homing_status')]),

        # homing (fase 5): percorso sulla mappa dello SLAM, poi aggancio con la legge di
        # Aicardi et al. 1994. Parte da solo a fine giri (homing:=false: no) e in qualsiasi
        # momento con il tasto H (ros2 run limo_wf tastiera, in un terminale a parte)
        Node(package='limo_wf', executable='homing', name='homing', output='screen',
             parameters=[common, {'auto': homing,
                                  'map_frame': fr['map'],
                                  'odom_frame': fr['odom'],
                                  'base_frame': fr['base'],
                                  'controller_node': '/wall_follow_controller',
                                  'icr_x': float(rb.get('icr_x', 0.0)),
                                  'actuator_lag': float(rb.get('actuator_lag', 0.0)),
                                  'yaw_yield': float(rb.get('yaw_yield', 1.0))}],
             remappings=[('cmd_vel', t['cmd_vel']),
                         ('start_pose', '/start_pose'),
                         ('laps_done', '/laps_done'),
                         ('homing_cmd', '/homing_cmd'),
                         ('homing_status', '/homing_status'),
                         ('homing_percorso', '/homing_percorso'),
                         ('homing_manovra', '/homing_manovra'),
                         ('scan', t['scan']),
                         ('map', '/map'),
                         ('yaw_yield_estimate', '/yaw_yield_estimate')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('topic_map', default_value='topics_sim.yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('laps', default_value='0'),
        # correzione dello yaw del LiDAR (gradi); 0 in simulazione, il reale la imposta
        DeclareLaunchArgument('laser_yaw_offset_deg', default_value='0.0'),
        # homing automatico a fine giri (fase 5), acceso di default
        DeclareLaunchArgument('homing', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
