"""Use the color-specific speech adapter in place of the normal chat node."""

import os
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def start(context):
    params = LaunchConfiguration('params_file').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    overrides = {}
    colors = LaunchConfiguration('colors').perform(context)
    if colors:
        overrides['colors'] = [color.strip().lower() for color in colors.split(',')]
    for name in ('cube_size_mm', 'distance_mm'):
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = float(value)
    actions = []
    parameters = [params] if params else []
    if overrides:
        parameters.append(overrides)
    package = 'stackchan_raspigibbon'
    actions.append(Node(package=package, executable='color_talk', parameters=parameters))
    if mode == 'hardware':
        actions.append(Node(package=package, executable='color_pick_and_place', output='screen',
                            parameters=parameters + [{'hardware': True}]))
    else:
        actions.append(Node(package=package, executable='color_position', output='screen',
                            parameters=parameters))
    containers = []
    for name, options in (
        ('agent', ['--net=host', 'microros/micro-ros-agent:jazzy', 'udp4', '--port', '8888']),
        ('voicevox', ['-p', '127.0.0.1:50021:50021', 'voicevox/voicevox_engine:cpu-latest']),
    ):
        if IfCondition(LaunchConfiguration(name)).evaluate(context):
            container = f'stackchan_color_{name}_{os.getpid()}'
            containers.append(container)
            actions.append(ExecuteProcess(
                cmd=['docker', 'run', '--rm', '--init', '--name', container, *options],
                output='screen'))

    def stop(context):
        # Docker may not forward SIGINT. Stop only this launch's containers.
        subprocess.run(['docker', 'stop', '-t', '2', *containers], capture_output=True)

    if containers:
        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=stop)])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='position',
                              choices=['position', 'hardware']),
        DeclareLaunchArgument('colors', default_value='', description='One or two colors, e.g. red,blue'),
        DeclareLaunchArgument('cube_size_mm', default_value='', description='Cube edge in mm (default 30)'),
        DeclareLaunchArgument('distance_mm', default_value='', description='Base axis to camera in mm (default 280)'),
        DeclareLaunchArgument('agent', default_value='false'),
        DeclareLaunchArgument('voicevox', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare('stackchan_raspigibbon'), 'config', 'scene.yaml'])),
        OpaqueFunction(function=start),
    ])
