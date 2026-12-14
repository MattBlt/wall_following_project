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

    with open(os.path.join(pkg, 'config', topic_map)) as f:
        cfg = yaml.safe_load(f)
    topics, frames = cfg['topics'], cfg['frames']

    # Unisco qui YAML e sostituzioni e passo al nodo un solo dizionario. Passarli come
    # [file, dict] funziona su Humble (il dizionario diventa -p sulla riga di comando e
    # vince), ma NON su Foxy: li' il dizionario finisce in un file con chiave /** e le
    # regole di rcl danno la precedenza alla chiave col nome del nodo, cioe' al YAML.
    # Sul robot (3/12/2026) l'EKF restava cosi' iscritto a odom_noisy e imu_noisy.
    with open(os.path.join(pkg, 'config', 'ekf.yaml')) as f:
        params = yaml.safe_load(f)['ekf_filter_node']['ros__parameters']
    # odometria con la velocità laterale del centro di rotazione (odom_icr_node.py): il
    # vincolo anolonomo vale nel centro di rotazione, icr_x davanti a base_link, non in
    # base_link. icr_x dalla sezione 'robot' del file dei topic; ekf_icr:=false per l'EKF
    # sull'odometria originale (v_y = 0), come fino al 10/12
    icr = LaunchConfiguration('ekf_icr').perform(context).lower() == 'true'
    icr_x = float(cfg.get('robot', {}).get('icr_x', 0.0))
    params.update({
        'use_sim_time': use_sim,
        'odom0': '/odom_icr' if icr else topics['ekf_odom'],
        'imu0': topics['ekf_imu'],
        'map_frame': frames['map'],
        'odom_frame': frames['odom'],
        'base_link_frame': frames['base'],
        'world_frame': frames['odom']})

    nodi = [
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[params]),
    ]
    if icr:
        nodi.append(Node(package='limo_wf', executable='odom_icr', name='odom_icr',
                         output='screen',
                         parameters=[{'use_sim_time': use_sim, 'icr_x': icr_x}],
                         remappings=[('odom_in', topics['ekf_odom']),
                                     ('imu', topics['ekf_imu']),
                                     ('odom_out', '/odom_icr')]))
    return nodi


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('topic_map', default_value='topics_sim.yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('ekf_icr', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
