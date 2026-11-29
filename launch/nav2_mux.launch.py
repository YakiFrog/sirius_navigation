"""Keep every Nav2 producer upstream of the Sirius velocity multiplexer."""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap


def include_nav2(context):
    navigation_only = LaunchConfiguration('navigation_only').perform(context).lower() in ('true', '1')
    filename = 'navigation_launch.py' if navigation_only else 'bringup_launch.py'
    upstream = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', filename)
    names = ['namespace', 'use_sim_time', 'params_file', 'autostart',
             'use_composition', 'use_respawn', 'log_level']
    if not navigation_only:
        names += ['use_namespace', 'slam', 'map', 'use_localization']
    arguments = {name: LaunchConfiguration(name).perform(context) for name in names}
    # Upstream launch uses PythonExpression, where lowercase 'false' is not valid.
    boolean_names = {'use_sim_time', 'autostart', 'use_composition', 'use_respawn',
                     'use_namespace', 'slam', 'use_localization'}
    for name in boolean_names.intersection(arguments):
        value = arguments[name].lower()
        if value not in ('true', 'false', '1', '0'):
            raise ValueError(f'{name} must be true or false')
        arguments[name] = 'True' if value in ('true', '1') else 'False'
    wait_for_localization = (
        LaunchConfiguration('wait_for_localization').perform(context).lower() in ('true', '1')
    )
    if wait_for_localization and arguments['autostart'] == 'True':
        actions = launch_with_localization_gate(arguments, navigation_only)
    else:
        actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(upstream),
                                            launch_arguments=arguments.items())]
    return [GroupAction(actions=[
        # Docking publishes cmd_vel directly in Nav2. Send it through the same
        # smoother -> collision_monitor -> cmd_vel_nav_safe route as controllers.
        # The scope excludes twist_mux and the motor driver.
        SetRemap(src='cmd_vel', dst='cmd_vel_nav'),
        *actions,
    ])]


def launch_with_localization_gate(arguments, navigation_only):
    if (navigation_only or arguments['slam'] != 'False' or
            arguments['use_localization'] != 'True' or arguments['use_composition'] != 'False' or
            not arguments['map']):
        raise ValueError('wait_for_localization requires a static map and standalone AMCL')
    launch_dir = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    common = {name: arguments[name] for name in (
        'namespace', 'use_sim_time', 'params_file', 'use_composition', 'use_respawn', 'log_level')}
    return [
        *([PushRosNamespace(arguments['namespace'])] if arguments['use_namespace'] == 'True' else []),
        GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'localization_launch.py')),
            launch_arguments={**common, 'map': arguments['map'], 'autostart': 'True'}.items())]),
        GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation_launch.py')),
            launch_arguments={**common, 'autostart': 'False'}.items())]),
        Node(executable=sys.executable, arguments=['-u', '-m', 'sirius_navigation.nav2_startup'],
             parameters=[{'use_sim_time': arguments['use_sim_time'] == 'True'}],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')], output='screen'),
    ]


def generate_launch_description():
    defaults = dict(navigation_only='false', namespace='', use_namespace='false',
                    slam='false', map='', use_localization='true', use_sim_time='false',
                    params_file=os.path.expanduser('~/sirius_jazzy_ws/params/nav2_params.yaml'),
                    autostart='true', wait_for_localization='false', use_composition='false', use_respawn='false', log_level='info')
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value)
                              for name, value in defaults.items()] + [OpaqueFunction(function=include_nav2)])
