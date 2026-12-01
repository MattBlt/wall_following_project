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

    with open(os.path.join(pkg, 'config', topic_map)) as f:
        cfg = yaml.safe_load(f)
    t, fr = cfg['topics'], cfg['frames']

    common = {'use_sim_time': use_sim}
    wall_detection_cfg = os.path.join(pkg, 'config', 'wall_detection.yaml')
    controller_cfg = os.path.join(pkg, 'config', 'wall_follow_controller.yaml')

    return [
        Node(package='limo_wf', executable='wall_detection', name='wall_detection',
             output='screen',
             parameters=[wall_detection_cfg, common,
                        {'laser_frame': fr['laser'], 'base_frame': fr['base']}],
             remappings=[('scan', t['scan']),
                         ('wall_info', '/wall_info'),
                         ('wall_markers', '/wall_markers')]),

        Node(package='limo_wf', executable='wall_follow_controller',
             name='wall_follow_controller', output='screen',
             parameters=[controller_cfg, common],
             remappings=[('wall_info', '/wall_info'),
                         ('cmd_vel', t['cmd_vel'])]),

        # conta i giri sulla posa dello SLAM (map -> base_link) e disabilita il
        # controllore dopo 'laps' giri; laps = 0: conta soltanto. Senza SLAM non conta.
        Node(package='limo_wf', executable='lap_counter', name='lap_counter',
             output='screen',
             parameters=[common, {'laps': laps,
                                  'map_frame': fr['map'],
                                  'base_frame': fr['base'],
                                  'controller_node': '/wall_follow_controller'}],
             remappings=[('laps_completed', '/laps_completed')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('topic_map', default_value='topics_sim.yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('laps', default_value='0'),
        OpaqueFunction(function=launch_setup),
    ])
