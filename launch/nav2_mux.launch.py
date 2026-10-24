"""Keep every Nav2 producer upstream of the Sirius velocity multiplexer."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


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
    return [GroupAction(actions=[
        # Docking publishes cmd_vel directly in Nav2. Send it through the same
        # smoother -> collision_monitor -> cmd_vel_nav_safe route as controllers.
        # The scope excludes twist_mux and the motor driver.
        SetRemap(src='cmd_vel', dst='cmd_vel_nav'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(upstream),
                                 launch_arguments=arguments.items()),
    ])]


def generate_launch_description():
    defaults = dict(navigation_only='false', namespace='', use_namespace='false',
                    slam='false', map='', use_localization='true', use_sim_time='false',
                    params_file=os.path.expanduser('~/sirius_jazzy_ws/params/nav2_params.yaml'),
                    autostart='true', use_composition='false', use_respawn='false', log_level='info')
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value)
                              for name, value in defaults.items()] + [OpaqueFunction(function=include_nav2)])
