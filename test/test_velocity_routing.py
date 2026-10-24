"""Velocity arbitration must consume the collision-checked Nav2 output."""
import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch_ros.actions import SetRemap

ROOT = Path(__file__).resolve().parents[4]
NAV = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('name', ['nav2_params.yaml', 'nav2_params_humble.yaml', 'nav2_params_semantic.yaml',
                                  'nav2_params_sim.yaml', 'nav2_params_sim_no_semantic.yaml',
                                  'nav2_params_sim_slam.yaml'])
def test_navigation_cannot_bypass_mux(name):
    if not (ROOT/'params').is_dir():
        pytest.skip('workspace configuration is not checked out')
    cm = yaml.safe_load((ROOT/'params'/name).read_text())['collision_monitor']['ros__parameters']
    mux = yaml.safe_load((NAV/'config/twist_mux.yaml').read_text())['twist_mux']['ros__parameters']
    assert cm['cmd_vel_in_topic'] == 'cmd_vel_smoothed'
    assert cm['cmd_vel_out_topic'] == mux['topics']['navigation']['topic'] == 'cmd_vel_nav_safe'
    assert mux['topics']['web']['priority'] > mux['topics']['navigation']['priority']
    assert mux['locks']['stop']['priority'] > mux['topics']['web']['priority']
    assert cm['FootprintApproach']['enabled'] is True
    assert 'enable' not in cm


@pytest.mark.parametrize('navigation_only', ['false', 'true'])
def test_nav2_remapping_is_scoped_and_includes_docking(navigation_only):
    path = NAV/'launch/nav2_mux.launch.py'
    spec = importlib.util.spec_from_file_location('sirius_nav2_mux_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ctx = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    ctx.launch_configurations['navigation_only'] = navigation_only
    ctx.launch_configurations['use_composition'] = 'false'
    ctx.launch_configurations['slam'] = 'false'
    group, = module.include_nav2(ctx)
    entities = group.get_sub_entities()
    remap = next(e for e in entities if isinstance(e, SetRemap))
    included = next(e for e in entities if isinstance(e, IncludeLaunchDescription))
    remap.execute(ctx)
    assert ctx.launch_configurations['ros_remaps'] == [('cmd_vel', 'cmd_vel_nav')]
    assert entities.index(remap) < entities.index(included)
    arguments = dict(included.launch_arguments)
    assert arguments['use_composition'] == 'False'
    if navigation_only == 'false':
        assert arguments['slam'] == 'False'
