"""Normal route advancement must leave the independent E-stop untouched."""
from types import SimpleNamespace as NS
from time import monotonic
from sirius_navigation.move_goal import Nav2GoalClient, Waypoint


def test_normal_arrival_neither_sets_nor_releases_estop():
    client = object.__new__(Nav2GoalClient)
    client._waiting_until = None
    client._paused_by_user = client._cancelled_by_user = False
    client._person_area_stop_active = False
    client.count = client.loop_count = 0
    client.default_threshold = 2.0
    client.waypoints = [Waypoint(1, 0, 0, 0), Waypoint(2, 4, 0, 0)]
    client.tfBuffer = NS(
        get_latest_common_time=lambda *args: None,
        lookup_transform=lambda *args: NS(transform=NS(translation=NS(x=0, y=0))))
    client.get_logger = lambda: NS(
        info=lambda *args, **kwargs: None,
        warning=lambda *args, **kwargs: (_ for _ in ()).throw(AssertionError(args)))
    calls = []
    client.publish_stop_command = lambda *args: calls.append(('estop', args))
    client.send_goal = lambda: calls.append(('goal', client.count))
    client.get_position()
    assert client.count == 1
    assert calls == [('goal', 1)]


def test_timed_wait_cancels_nav_goal_without_touching_estop():
    import rclpy.time
    client = object.__new__(Nav2GoalClient)
    client._waiting_until = None
    client._paused_by_user = client._cancelled_by_user = False
    client._person_area_stop_active = False
    client.count = client.loop_count = 0
    client.default_threshold = 2.0
    client.waypoints = [Waypoint(13, 0, 0, 0, wait_time=10), Waypoint(14, 4, 0, 0)]
    client.tfBuffer = NS(get_latest_common_time=lambda *args: None,
                        lookup_transform=lambda *args: NS(transform=NS(translation=NS(x=0, y=0))))
    client.get_logger = lambda: NS(info=lambda *args, **kwargs: None,
        warning=lambda *args, **kwargs: (_ for _ in ()).throw(AssertionError(args)))
    calls = []
    now = [rclpy.time.Time(seconds=100)]
    client.get_clock = lambda: NS(now=lambda: now[0])
    client.current_goal_handle = NS(cancel_goal_async=lambda: calls.append(('cancel',)))
    client.publish_stop_command = lambda *args: calls.append(('estop', args))
    client.send_goal = lambda: calls.append(('goal', client.count))
    client.get_position()
    assert calls == [('cancel',)] and client.count == 0
    now[0] = rclpy.time.Time(seconds=105)
    client.get_position()
    assert calls == [('cancel',)]
    now[0] = rclpy.time.Time(seconds=111)
    client.get_position()
    assert calls == [('cancel',), ('goal', 1)]
    assert client._waiting_until is None


def test_navigation_pause_and_resume_do_not_publish_motor_stop():
    client = object.__new__(Nav2GoalClient)
    calls = []
    client.current_goal_handle = NS(cancel_goal_async=lambda: calls.append('cancel'))
    client.waypoints = [Waypoint(1, 0, 0, 0, stop=True)]
    client.get_logger = lambda: NS(info=lambda *args, **kwargs: None)
    client.stop_publisher = NS(publish=lambda m: calls.append(('motor-stop', m.data)))
    client.publish_stop_command(True, 0)
    assert client._paused_by_user and client.current_goal_handle is None
    client.publish_stop_command(False, 0)
    assert not client._paused_by_user
    assert calls == ['cancel']


def test_person_search_blocks_new_goal_dispatch():
    client = object.__new__(Nav2GoalClient)
    client._paused_by_user = client._cancelled_by_user = False
    client._person_area_stop_active = True
    client.get_logger = lambda: NS(info=lambda *args, **kwargs: None)
    # No action client is installed: attempting dispatch would fail this test.
    client.send_goal()


def test_explicit_waypoint_e_stop_requires_fresh_on_state_for_release():
    client = object.__new__(Nav2GoalClient)
    calls = []
    client.e_stop_publisher = NS(publish=lambda message: calls.append(message.data))
    client.get_logger = lambda: NS(info=lambda *args: None, warning=lambda *args: None)
    client._electronic_stop = None
    client._electronic_stop_observed_at = 0.0

    client.publish_waypoint_e_stop(True, 96)
    client.publish_waypoint_e_stop(False, 98)
    client.update_e_stop_state(NS(software_estop=True))
    client._electronic_stop_observed_at = monotonic() - 2
    client.publish_waypoint_e_stop(False, 98)
    client.update_e_stop_state(NS(software_estop=False))
    client.publish_waypoint_e_stop(False, 98)
    client.update_e_stop_state(NS(software_estop=True))
    client.publish_waypoint_e_stop(False, 98)

    assert calls == [True, False]


def test_e_stop_off_on_map_change_waits_until_initial_pose_completes():
    client = object.__new__(Nav2GoalClient)
    calls = []
    client.count = 0
    wp = Waypoint(98, 0, 0, 0, change_map='2f', e_stop=False)
    client._map_change_stop_release = 98
    client._waypoint_map = NS(busy=True, tick=lambda: None)
    client._pending_map_route = (NS(name='2f.yaml'), [Waypoint(1, 1, 1, 0)])
    client._paused_by_user = client._cancelled_by_user = client._person_area_stop_active = False
    client.log_initial_pose_settings = lambda _: None
    client.get_logger = lambda: NS(info=lambda _: None)
    client.change_map_command = lambda *args: True
    client.publish_waypoint_e_stop = lambda *args: calls.append(args)
    client.send_goal = lambda: calls.append('next-goal')
    client._finish_waypoint_arrival(wp)
    client.get_position()
    assert calls == []
    client._waypoint_map.tick = lambda: 'route_ready'
    client.get_position()
    assert calls == [(False, 98), 'next-goal']
