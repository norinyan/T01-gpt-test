"""Start workstation RViz for T01 without starting simulated or real navigation."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_view(context):
    source = Path(LaunchConfiguration('rviz_config').perform(context))
    config = yaml.safe_load(source.read_text())
    manager = config['Visualization Manager']
    tools = manager.setdefault('Tools', [])
    if not any(tool['Class'] == 'sim_bringup/TrackingDebug' for tool in tools):
        tools.append({'Class': 'sim_bringup/TrackingDebug'})
    displays = manager.setdefault('Displays', [])
    if not any(display.get('Topic', {}).get('Value') == '/sim/tracking_debug/markers'
               for display in displays if isinstance(display.get('Topic'), dict)):
        displays.append({'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Control Plot',
                         'Enabled': True, 'Topic': {'Value': '/sim/tracking_debug/markers'}})
    temporary = TemporaryDirectory(prefix='t01-control-plot-')
    output = Path(temporary.name) / 'control_plot.rviz'
    output.write_text(yaml.safe_dump(config, sort_keys=False))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda _context: temporary.cleanup())])),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', str(output)], parameters=[{'use_sim_time': False}]),
    ]


def generate_launch_description():
    project = Path(os.environ.get('SIM_PROJECT_ROOT', '/home/agx/Hfun_Navi'))
    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value=str(project / 'src/bringup/config/full_robot.rviz')),
        OpaqueFunction(function=launch_view),
    ])
