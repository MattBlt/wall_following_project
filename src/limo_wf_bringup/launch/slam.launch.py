"""slam_toolbox con i frame e lo scan presi dal file dei topic, come gli altri nodi.

Argomenti:
  topic_map      topics_sim.yaml | topics_real.yaml
  use_sim_time   false di default (valore sicuro per il robot)
  sync           false: async_slam_toolbox_node (quello del piano, per l'uso dal vivo)
                 true:  sync_slam_toolbox_node, che elabora TUTTE le scansioni in coda
                        invece di saltare quelle arrivate mentre era occupato. Serve per
                        rigiocare le bag (run_slam.sh): stessa bag + stessi parametri =
                        stesso risultato, anche a velocità di riproduzione > 1.
                        L'algoritmo (scan matching, grafo, chiusura) è lo stesso.
  extra_params   percorso assoluto di un YAML con parametri che sovrascrivono
                 slam_toolbox.yaml (le varianti della taratura); vuoto = nessuno
"""
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory('limo_wf_bringup')

    topic_map = LaunchConfiguration('topic_map').perform(context)
    use_sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    sync = LaunchConfiguration('sync').perform(context).lower() == 'true'
    extra = LaunchConfiguration('extra_params').perform(context).strip()

    with open(os.path.join(pkg, 'config', topic_map)) as f:
        cfg = yaml.safe_load(f)
    topics, frames = cfg['topics'], cfg['frames']

    params = [os.path.join(pkg, 'config', 'slam_toolbox.yaml')]
    if extra:
        if not os.path.isfile(extra):
            raise RuntimeError(f'extra_params: file non trovato: {extra}')
        params.append(extra)
    # l'ultimo vince: frame e scan dal file dei topic, sopra a tutto il resto
    params.append({
        'use_sim_time': use_sim,
        'scan_topic': topics['scan'],
        'odom_frame': frames['odom'],
        'map_frame': frames['map'],
        'base_frame': frames['base'],
    })

    exe = 'sync_slam_toolbox_node' if sync else 'async_slam_toolbox_node'
    # name='slam_toolbox': deve coincidere con la chiave in cima a slam_toolbox.yaml,
    # altrimenti i parametri del file vengono ignorati senza errori
    return [Node(package='slam_toolbox', executable=exe, name='slam_toolbox',
                 output='screen', parameters=params)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('topic_map', default_value='topics_sim.yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('sync', default_value='false'),
        DeclareLaunchArgument('extra_params', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
