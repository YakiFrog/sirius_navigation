#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener, LookupException
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Quaternion, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from rcl_interfaces.srv import GetParameters
from roboteq_ros2_driver.msg import RoboteqDiagnostics
import yaml
import math
import time
import argparse
from dataclasses import dataclass
from typing import List, Optional
from .waypoint_initial_pose import WaypointInitialPose, parse_initial_pose
from .waypoint_map import WaypointMap, map_file
from .waypoint_speech import WaypointSpeechBridge, normalize_speech, SPEECH_TOPIC
from math import sin, cos, pi
import os
from pathlib import Path

@dataclass
class Waypoint:
    number: int
    x: float
    y: float
    angle_radians: float
    rotate: float = 0.0
    stop: bool = False
    wait_time: float = 0.0  # 待機時間（秒）
    change_map: str = ""  # 地図変更用のフィールド（地図名を指定）
    threshold: float = -1.0  # 個別の到達判定距離。マイナスの場合はデフォルト値を使用
    person_area: bool = False  # 人物探索エリア。到着後は明示的な再開指示まで停止
    initial_pose: Optional[dict] = None  # 到達後にAMCLだけを再初期化（x/y/yaw）
    speech: str = ''  # 到達時の発話文（毎周1回）
    e_stop: Optional[bool] = None
    
class Nav2GoalClient(Node):
    def __init__(self, count = 1, loop = False, default_threshold = 2.0):
        super().__init__('nav2_goal_client')
        # Allow overriding the waypoint file via env var SIRIUS_WAYPOINTS for flexibility
        file_path = os.environ.get(
            'SIRIUS_WAYPOINTS', "~/sirius_jazzy_ws/maps_waypoints/waypoints/waypoints.yaml"
        )
        self.waypoints = self.load_waypoints(file_path)
        self.loop = loop
        self.log_initial_pose_settings(file_path)
        
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # Only explicit waypoint e_stop actions can command the motor E-stop.
        self.stop_state_sub = self.create_subscription(
            Bool, '/stop', self.stop_state_callback, 10
        )
        self._electronic_stop = None
        self._electronic_stop_observed_at = 0.0
        self._map_change_stop_release = None
        self.e_stop_publisher = self.create_publisher(Bool, '/stop', 10)
        self.e_stop_diagnostics_sub = self.create_subscription(
            RoboteqDiagnostics, '/roboteq/diagnostics', self.update_e_stop_state, 10
        )
        person_area_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.person_area_arrived_publisher = self.create_publisher(
            Bool, '/person_area_arrived', person_area_qos
        )
        self.nav_control_sub = self.create_subscription(String, '/nav_control', self.nav_control_callback, 10)
        self.odom_publisher = self.create_publisher(Odometry, 'target_odom', 10)
        self.speech_publisher = self.create_publisher(String, SPEECH_TOPIC, 10)
        self._speech_bridge = WaypointSpeechBridge(self)
        self._spoken_arrival = None
        # bt_navigatorが選択中のBT(モード切替がdefault_nav_to_pose_bt_xmlを設定する)。
        # default_nav_to_pose_bt_xmlはゴール毎には再読込されないため、ゴールの
        # behavior_treeフィールドで明示指定する。
        self._behavior_tree = self.fetch_default_bt()
        self._last_navigation_mode = None
        if self._behavior_tree:
            self.get_logger().info(
                f"Navigation BT: {os.path.basename(self._behavior_tree)}"
            )
        mode_qos = QoSProfile(depth=1)
        mode_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        mode_qos.reliability = ReliabilityPolicy.RELIABLE
        self.navigation_mode_sub = self.create_subscription(
            String, '/sirius/navigation_mode', self.on_navigation_mode, mode_qos
        )
        
        while not self._action_client.wait_for_server(timeout_sec = 1.0):
            self.get_logger().info("Waiting for action server...")
        
        self.tfBuffer = Buffer()
        self.listener = TransformListener(self.tfBuffer, self)
        
        self.count = count - 1
        self.loop = loop
        self.default_threshold = default_threshold
        self.loop_count = 0
        self.distance = float('inf')
        self.positions_list = []
        self.current_goal_index = None
        self.current_goal_handle = None
        self._goal_serial = 0
        self._waiting_until = None  # 待機終了時刻
        self._paused_by_user = False
        self._cancelled_by_user = False
        self._person_area_arrived = False
        self._person_area_stop_active = False
        self._person_area_hold_goal_index = None
        self.publish_person_area_arrived(False, force=True)
        self._initial_pose_reset = WaypointInitialPose(self, self.tfBuffer)
        self._initial_pose_kind = None
        self._waypoint_map = WaypointMap(self, self._initial_pose_reset)
        self._pending_map_route = None
        self._map_goal_generation = 0
        self.timer = self.create_timer(0.1, self.get_position)  # 10Hz (0.1秒周期) に変更して応答性を向上
        
    def load_waypoints(self, file_path: str) -> List[Waypoint]:
        # Expand ~ and resolve absolute path
        expanded = os.path.expanduser(file_path)
        path = Path(expanded).resolve()
 
        # If file not found, try typical workspace-relative location (cwd) as a fallback
        if not path.exists():
            fallback = Path.cwd() / 'maps_waypoints' / 'waypoints' / 'waypoints.yaml'
            if fallback.exists():
                path = fallback.resolve()
            else:
                # Provide a helpful error message with attempted locations
                tried = [str(path), str(fallback)]
                raise FileNotFoundError(
                    f"Waypoint file not found. Tried the following locations: {tried}.\n"
                    "Set the SIRIUS_WAYPOINTS environment variable or create the file at one of these paths."
                )
 
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
        for wp in data['waypoints']:
            if 'e_stop' in wp and type(wp['e_stop']) is not bool:
                raise ValueError(f"[WP:{wp['number']}] e_stop must be true or false")
        return [Waypoint(
            number = wp['number'],
            x = wp['x'],
            y = wp['y'],
            angle_radians = wp['angle_radians'],
            rotate = wp.get('rotate', 0.0),  # キーが存在しない場合は0.0を返す
            stop = wp.get('stop', False),  # キーが存在しない場合はFalseを返す
            e_stop = wp.get('e_stop'),
            person_area = wp.get('person_area', False),  # 人物探索エリアかどうか
            wait_time = float(wp.get('wait_time', 0.0)),  # 待機時間（秒）
            change_map = wp.get('change_map', ""),  # キーが存在しない場合は空文字を返す
            initial_pose = parse_initial_pose(wp.get('initial_pose'), map_change=bool(wp.get('change_map'))),
            speech = normalize_speech(wp.get('speech', '')),
            threshold = float(wp.get('threshold', -1.0))  # キーが存在しない場合は-1.0を返す
        ) for wp in data['waypoints']]
        
    def euler_to_quaternion(self, yaw):
        """
        オイラー角（Yaw）からQuaternionに変換
        """
        return [
            0.0,  # x
            0.0,  # y
            sin(yaw / 2.0),  # z
            cos(yaw / 2.0)   # w
        ]

    def fetch_default_bt(self) -> str:
        """Query bt_navigator's active default BT (set by the nav-mode switch)."""
        probe = rclpy.create_node('bt_param_probe')
        try:
            client = probe.create_client(GetParameters, '/bt_navigator/get_parameters')
            if not client.wait_for_service(timeout_sec=3.0):
                self.get_logger().warning(
                    "bt_navigator get_parameters unavailable; using default BT"
                )
                return ""
            request = GetParameters.Request()
            request.names = ["default_nav_to_pose_bt_xml"]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(probe, future, timeout_sec=3.0)
            if future.done() and future.result() and future.result().values:
                return str(future.result().values[0].string_value)
        except Exception as exc:
            self.get_logger().warning(f"Failed to query bt_navigator BT: {exc}")
        finally:
            probe.destroy_node()
        return ""

    def current_behavior_tree(self) -> str:
        """Return the BT path for the current navigation mode (empty = nav2 default)."""
        return self._behavior_tree

    def on_navigation_mode(self, message: String):
        """Refresh the BT before the next goal after a driving-mode change."""
        mode = str(message.data or '').strip()
        if not mode or mode == self._last_navigation_mode:
            return
        self._last_navigation_mode = mode
        behavior_tree = self.fetch_default_bt()
        if behavior_tree:
            self._behavior_tree = behavior_tree
            self.get_logger().info(
                f"Navigation mode {mode}: BT="
                f"{os.path.basename(behavior_tree)}"
            )

    def send_goal(self):
        waypoint_map = getattr(self, '_waypoint_map', None)
        if ((waypoint_map is not None and waypoint_map.busy) or self._paused_by_user or self._cancelled_by_user or self._person_area_stop_active or
                (getattr(self, '_initial_pose_reset', None) is not None and self._initial_pose_reset.active)):
            self.get_logger().info("Goal dispatch suppressed because navigation is paused/cancelled.")
            return

        if self.count >= len(self.waypoints):
            if self.loop:
                self.get_logger().info("Loop mode active: returning to the first waypoint.")
                self.count = 0
                self._spoken_arrival = None
            else:
                self.get_logger().info(f"All {len(self.waypoints)} waypoints completed. Exiting node...")
                if hasattr(self, 'timer') and self.timer:
                    self.timer.destroy()
                rclpy.shutdown()
                return
        
        previous_handle = self.current_goal_handle
        previous_index = self.current_goal_index
        if previous_handle is not None and previous_index != self.count:
            try:
                previous_handle.cancel_goal_async()
            except Exception as e:
                self.get_logger().warning(f"Failed to cancel previous goal: {e}")
            self.current_goal_handle = None

        wp = self.waypoints[self.count]
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(wp.x)
        goal_msg.pose.pose.position.y = float(wp.y)
        goal_msg.pose.pose.position.z = 0.0
        
        # 四元数の計算
        quat = self.euler_to_quaternion(float(wp.angle_radians))
        goal_msg.pose.pose.orientation.x = quat[0]
        goal_msg.pose.pose.orientation.y = quat[1]
        goal_msg.pose.pose.orientation.z = quat[2]
        goal_msg.pose.pose.orientation.w = quat[3]
        goal_msg.behavior_tree = self.current_behavior_tree()
        if goal_msg.behavior_tree:
            self.get_logger().info(
                f"Using wait behavior tree: {os.path.basename(goal_msg.behavior_tree)}"
            )
        
        # capture and store the current goal index for callbacks and logging
        self.current_goal_index = self.count
        self.get_logger().info(
            f"[WP:{wp.number}] {self.count + 1}/{len(self.waypoints)} -> pos=({float(wp.x):.2f},{float(wp.y):.2f}) yaw={float(wp.angle_radians):.2f}"
        )
        # Pass the goal index through a lambda so the callback can log the specific waypoint
        generation = getattr(self, '_map_goal_generation', 0)
        self._goal_serial += 1
        serial = self._goal_serial
        self._action_client.send_goal_async(goal_msg).add_done_callback(
            lambda fut, idx=self.current_goal_index, serial=serial:
                self.goal_response_callback(fut, idx, generation, serial)
        )
        # Also publish odometry for the target when sending a goal so the first waypoint odom is not missed
        try:
            self.send_odom()
        except Exception as e:
            self.get_logger().warning(f"Failed to publish odom for goal {wp.number}: {str(e)}")
        
    def send_odom(self):
        if self.count >= len(self.waypoints):
            self.get_logger().info(f"All {len(self.waypoints)} waypoints completed.")
            return
        
        wp = self.waypoints[self.count]
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'sirius3/odom'
        odom_msg.child_frame_id = 'target_frame'
        
        odom_msg.pose.pose.position.x = float(wp.x)
        odom_msg.pose.pose.position.y = float(wp.y)
        odom_msg.pose.pose.position.z = 0.0
        
        quat = self.euler_to_quaternion(float(wp.angle_radians))
        
        odom_msg.pose.pose.orientation = Quaternion(
            x = quat[0],
            y = quat[1],
            z = quat[2],
            w = quat[3]
        )
        
        self.odom_publisher.publish(odom_msg)
        self.get_logger().info(
            f"[WP:{wp.number}] odom pos=({odom_msg.pose.pose.position.x:.2f},{odom_msg.pose.pose.position.y:.2f})"
        )
        
    def goal_response_callback(self, future, goal_index=None, map_generation=None, goal_serial=None):
        """Handle the action server's goal response. Uses a captured goal_index for accurate logging."""
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().warning(f"Error getting goal response: {e}")
            return

        wp = None
        if goal_index is not None and goal_index < len(self.waypoints):
            wp = self.waypoints[goal_index]

        name = f"[WP:{wp.number}] " if wp else "[WP:?] "
        if goal_handle.accepted:
            waypoint_map = getattr(self, '_waypoint_map', None)
            if waypoint_map is not None and waypoint_map.busy:
                waypoint_map.cancel_goal(goal_handle)
                return
            if map_generation is not None and map_generation != getattr(self, '_map_goal_generation', 0):
                goal_handle.cancel_goal_async()
                return
            reset = getattr(self, '_initial_pose_reset', None)
            if reset is not None and reset.active:
                reset.cancel_late_goal(goal_handle)
                return
            if ((goal_index is not None and goal_index != self.count) or
                    self._paused_by_user or self._cancelled_by_user or self._person_area_stop_active):
                goal_handle.cancel_goal_async()
                return
            self.get_logger().info(name + "Goal accepted by action server.")
            self.current_goal_handle = goal_handle
            self.distance = float('inf')  # reset distance for new goal
            try:
                goal_handle.get_result_async().add_done_callback(
                    lambda fut, idx=goal_index, serial=goal_serial:
                        self.goal_result_callback(fut, idx, serial)
                )
            except Exception as e:
                self.get_logger().warning(f"Failed to monitor goal result: {e}")
        else:
            self.get_logger().warning(name + "Goal REJECTED by action server.")

    def goal_result_callback(self, future, goal_index=None, goal_serial=None):
        """Clear the active handle only for the current goal generation."""
        if goal_serial is not None and goal_serial != self._goal_serial:
            return
        if goal_index is not None and goal_index != self.current_goal_index:
            return
        try:
            result = future.result()
            status = int(result.status)
        except Exception as e:
            self.get_logger().warning(f"Goal result unavailable: {e}")
            return
        self.current_goal_handle = None
        if status != int(GoalStatus.STATUS_SUCCEEDED):
            self.get_logger().info(
                f"[WP:{self.waypoints[goal_index].number}] goal ended with status {status}; retry enabled."
            )

    def publish_stop_command(
        self,
        should_stop: bool,
        goal_index: int = None,
        pause_navigation: bool = True,
    ):
        # Retain this helper for navigation callers, but never publish /stop.
        # A normal pause cancels Nav2 motion without latching the motor E-stop.
        if should_stop and self.current_goal_handle is not None:
            self.current_goal_handle.cancel_goal_async()
            self.current_goal_handle = None
        if pause_navigation:
            self._paused_by_user = should_stop
            if not should_stop:
                self._cancelled_by_user = False
        wp = None
        if goal_index is not None and goal_index < len(self.waypoints):
            wp = self.waypoints[goal_index]
        prefix = f"[WP:{wp.number}] " if wp else "[WP:?] "
        if should_stop:
            mode = "Navigation paused" if pause_navigation else "Navigation held for person search"
            self.get_logger().info(prefix + mode)
        else:
            self.get_logger().info(prefix + "RESUME sent")

    def stop_state_callback(self, msg: Bool):
        """Clear person-area state when another node releases /stop."""
        if msg.data or not self._person_area_stop_active:
            return

        arrived_goal_index = self._person_area_hold_goal_index
        self._person_area_stop_active = False
        self.publish_person_area_arrived(False, arrived_goal_index)
        self._person_area_hold_goal_index = None
        self.get_logger().info(
            "/stop=false received: person search finished; Nav2 motion released."
        )
        self.send_goal()

    def update_e_stop_state(self, msg: RoboteqDiagnostics):
        self._electronic_stop = msg.software_estop
        self._electronic_stop_observed_at = time.monotonic()

    def publish_waypoint_e_stop(self, enabled: bool, wp_number: int):
        prefix = f'[WP:{wp_number}]'
        if not enabled:
            if (self._electronic_stop is None or
                    time.monotonic() - self._electronic_stop_observed_at > 1.0):
                self.get_logger().warning(f'{prefix} E-STOP OFF skipped: Roboteq state unavailable or stale')
                return
            if not self._electronic_stop:
                self.get_logger().info(f'{prefix} E-STOP already OFF')
                return
        self.e_stop_publisher.publish(Bool(data=enabled))
        self.get_logger().info(f'{prefix} E-STOP {"ON" if enabled else "OFF"} requested on /stop')

    def publish_person_area_arrived(
        self, arrived: bool, goal_index: int = None, force: bool = False
    ):
        """Publish the arrival state for a person search area."""
        if not force and self._person_area_arrived == arrived:
            return

        arrived_msg = Bool()
        arrived_msg.data = arrived
        self.person_area_arrived_publisher.publish(arrived_msg)
        self._person_area_arrived = arrived

        wp = None
        if goal_index is not None and goal_index < len(self.waypoints):
            wp = self.waypoints[goal_index]
        prefix = f"[WP:{wp.number}] " if wp else "[WP:?] "
        self.get_logger().info(
            prefix + f"/person_area_arrived={str(arrived).lower()}"
        )

    def get_arrival_threshold(self, waypoint: Waypoint) -> float:
        """Return the arrival threshold for a waypoint's meaning."""
        if (waypoint.stop or getattr(waypoint, 'e_stop', None) is not None or
                waypoint.person_area or waypoint.wait_time > 0 or
                getattr(waypoint, 'initial_pose', None) is not None or
                waypoint.change_map):
            return 0.5
        if waypoint.threshold > 0.0:
            return waypoint.threshold
        return self.default_threshold

    def hold_at_person_area(self, goal_index: int):
        """Hold navigation until person search completes, without motor E-stop."""
        self._person_area_stop_active = True
        self._person_area_hold_goal_index = goal_index
        self.publish_stop_command(
            True, goal_index, pause_navigation=False
        )
        self.publish_person_area_arrived(True, goal_index)
        self.count += 1
        self.loop_count = 0
        if self.count < len(self.waypoints):
            self.get_logger().info(
                "Person search area reached. Navigation is held; "
                "resume navigation after person detection."
            )
        else:
            self.get_logger().info(
                "Final person search area reached; no following Nav2 goal exists."
            )

    def nav_control_callback(self, msg: String):
        """LLM側やUI側からの明示制御を受ける"""
        cmd = msg.data.strip().lower()
        if cmd in ('pause','stop','hold','cancel','abort','clear','cancel_silent','abort_silent','clear_silent','pause_silent','hold_silent','stop_silent'):
            reset = getattr(self, '_initial_pose_reset', None)
            waypoint_map = getattr(self, '_waypoint_map', None)
            if reset is not None and not (waypoint_map is not None and waypoint_map.busy):
                reset.abort()
                self._initial_pose_kind = None
        if cmd in ["pause", "stop", "hold"]:
            self.get_logger().info(f"nav_control received: {cmd}")
            self._paused_by_user = True
            self.publish_stop_command(True, self.count)
        elif cmd in ["resume", "start", "continue"]:
            self.get_logger().info(f"nav_control received: {cmd}")
            self.resume_current_goal()
        elif cmd in ["cancel", "abort", "clear"]:
            self.get_logger().info(f"nav_control received: {cmd}")
            self.cancel_current_goal()
        elif cmd in ["cancel_silent", "abort_silent", "clear_silent"]:
            self.get_logger().info(f"nav_control received: {cmd}")
            self.cancel_current_goal(emit_stop=False)
        elif cmd in ["pause_silent", "hold_silent", "stop_silent"]:
            self.get_logger().info(f"nav_control received: {cmd}")
            self.pause_current_goal(emit_stop=False)
        elif cmd in ["resend", "reload"]:
            self.get_logger().info(f"nav_control received: {cmd}")
            self.resend_current_goal()

    def resend_current_goal(self):
        """Cancel and resend the current waypoint after a navigation-mode change.

        bt_navigator rejects a preemption that changes the BT XML, so a mode
        switch while a goal is active must start a fresh goal. This preserves
        the current waypoint and lets the new controller/BT take effect.
        """
        if self.current_goal_handle is None:
            self.get_logger().info("Mode resend skipped: no active Nav2 goal.")
            return
        if (self._paused_by_user or self._cancelled_by_user or
                self._person_area_stop_active or self._waiting_until is not None):
            self.get_logger().info("Mode resend skipped: navigation is paused/held.")
            return

        try:
            self.current_goal_handle.cancel_goal_async()
        except Exception as e:
            self.get_logger().warning(f"Failed to cancel goal for mode resend: {e}")
        self.current_goal_handle = None
        # Refresh the BT from bt_navigator after the mode parameter update.
        self._behavior_tree = self.fetch_default_bt()
        self.get_logger().info(
            "Resending current waypoint for new navigation mode: "
            f"{os.path.basename(self._behavior_tree) if self._behavior_tree else 'default BT'}"
        )
        self.send_goal()

    def cancel_current_goal(self, emit_stop: bool = True):
        """現在の経路を完全に取り消し、再送も止める"""
        self._paused_by_user = False
        self._cancelled_by_user = True
        self._map_change_stop_release = None
        if self.current_goal_handle is not None:
            try:
                self.current_goal_handle.cancel_goal_async()
            except Exception as e:
                self.get_logger().warning(f"Failed to cancel current action goal: {e}")
            self.current_goal_handle = None
        if emit_stop:
            self.publish_stop_command(True, self.count)
        self.get_logger().info("Current waypoint goal cancelled; future goal resend disabled.")

    def pause_current_goal(self, emit_stop: bool = True):
        """現在の経路を一時停止する。resume で同じ waypoint を再送できる。"""
        self._paused_by_user = True
        self._cancelled_by_user = False
        if self.current_goal_handle is not None:
            try:
                self.current_goal_handle.cancel_goal_async()
            except Exception as e:
                self.get_logger().warning(f"Failed to pause current action goal: {e}")
            self.current_goal_handle = None
        if emit_stop:
            self.publish_stop_command(True, self.count)
        self.get_logger().info("Current waypoint goal paused; resume will resend the current waypoint.")

    def resume_current_goal(self):
        """停止中の経路を再開する"""
        if self._cancelled_by_user:
            self.get_logger().warning("Resume ignored because current goal was cancelled.")
            return
        waypoint_map = getattr(self, '_waypoint_map', None)
        if waypoint_map is not None and waypoint_map.busy:
            waypoint_map.retry()
            return
        reset = getattr(self, '_initial_pose_reset', None)
        if reset is not None and reset.active:
            if reset.phase == 'failed':
                self.get_logger().info('Retrying pending InitialPose; navigation remains held')
                reset.start(reset.target, required_map_after=reset.required_map_after)
            return
        arrived_goal_index = self._person_area_hold_goal_index
        self._person_area_stop_active = False
        self.publish_person_area_arrived(False, arrived_goal_index)
        self._person_area_hold_goal_index = None
        self._paused_by_user = False
        self.publish_stop_command(False, self.count)
        # A person-area hold takes precedence over an explicit motor release.
        if arrived_goal_index is not None:
            arrived_wp = self.waypoints[arrived_goal_index]
            if getattr(arrived_wp, 'e_stop', None) is False:
                self.publish_waypoint_e_stop(False, arrived_wp.number)
        self._release_map_waypoint_stop()
        self.send_goal()
    
    def log_initial_pose_settings(self, filename):
        configured=[w for w in self.waypoints if w.initial_pose is not None]
        self.get_logger().info(
            f'InitialPose設定読込: {filename} / 周回={self.loop} / {len(configured)}点 '
            '(AMCLのみ再初期化・Odom維持・電子停止不使用)')
        for w in configured:
            p=w.initial_pose
            if p.get('position_mode') == 'first_waypoint':
                self.get_logger().info(f'[WP:{w.number}] 地図切り替え後InitialPose: 新地図の先頭WPの位置・現在の向きを維持')
                continue
            heading = ('現在の向きを維持（送信直前に取得）' if p.get('yaw_mode') == 'current'
                       else f"yaw={p['yaw']:.5f}rad ({math.degrees(p['yaw']):.1f}deg)")
            self.get_logger().info(
                f"[WP:{w.number}] 到達後InitialPose: x={p['x']:.3f}, y={p['y']:.3f}, "
                f"{heading}")

    def _start_initial_pose(self, target, kind='waypoint', required_map_after=0., map_yaw_offset=None):
        self._initial_pose_kind=kind
        self._initial_pose_reset.start(target, self.current_goal_handle, required_map_after, map_yaw_offset)
        self.current_goal_handle=None
        self.get_logger().info(f'[WP:{self.waypoints[self.count].number}] InitialPose sequence started: {target}')

    def _cancel_goal_for_map(self):
        self._map_goal_generation += 1
        if self.current_goal_handle is not None:
            self._waypoint_map.cancel_goal(self.current_goal_handle)
            self.current_goal_handle = None

    def hold_for_map_recovery(self):
        self._paused_by_user = True
        self._cancel_goal_for_map()

    def change_map_command(self, map_name: str, goal_index: int) -> bool:
        """Prepare the destination route and queue its map without blocking ROS callbacks."""
        wp = self.waypoints[goal_index]
        workspace = Path.home() / 'sirius_jazzy_ws' / 'maps_waypoints'
        waypoints_path = workspace / 'waypoints' / f'{map_name}.yaml'
        try:
            path = map_file(map_name, workspace / 'maps')
            if not waypoints_path.is_file():
                raise FileNotFoundError(f'destination waypoint file not found: {waypoints_path}')
            waypoints = self.load_waypoints(str(waypoints_path))
            if not waypoints:
                raise ValueError('destination waypoint file is empty')
            first = waypoints[0]
            target = {'x': first.x, 'y': first.y, 'yaw': first.angle_radians}
            yaw_offset = None
            if wp.initial_pose and wp.initial_pose.get('yaw_mode') == 'current':
                yaw_offset = self._initial_pose_reset.capture_map_yaw_offset()
                target = {'x': first.x, 'y': first.y, 'yaw_mode': 'current'}
            target = parse_initial_pose(target)
        except Exception as exc:
            self.get_logger().error(f'[WP:{wp.number}] Cannot prepare map switch to {map_name}: {exc}')
            self.pause_current_goal(emit_stop=False)
            return False

        self._pending_map_route = (waypoints_path, waypoints)
        self._map_change_stop_release = wp.number if wp.e_stop is False else None
        self._waypoint_map.begin(path, target, yaw_offset)
        self._cancel_goal_for_map()
        self.get_logger().info(f'[WP:{wp.number}] Switching to {map_name}; waiting for map and InitialPose')
        return True

    def _release_map_waypoint_stop(self):
        wp = getattr(self, '_map_change_stop_release', None)
        if wp is not None:
            self._map_change_stop_release = None
            self.publish_waypoint_e_stop(False, wp)

    def _commit_map_route(self):
        path, self.waypoints = self._pending_map_route
        self._pending_map_route = None
        self.count = self.loop_count = 0
        self._spoken_arrival = None
        self.distance = float('inf')
        self.log_initial_pose_settings(path)
        self.get_logger().info(f'Loaded new waypoints from {path.name} ({len(self.waypoints)} waypoints)')
        if not (self._paused_by_user or self._cancelled_by_user or self._person_area_stop_active):
            self._release_map_waypoint_stop()
            self.send_goal()

    def publish_arrival_speech(self, waypoint):
        text = getattr(waypoint, 'speech', '')
        # This token is cleared only after a different waypoint is observed.
        # Holds, retries and repeated 10Hz arrival checks cannot replay speech.
        token = (id(self.waypoints), self.count)
        if not text or getattr(self, '_spoken_arrival', None) == token:
            return
        self._spoken_arrival = token
        self.speech_publisher.publish(String(data=text))
        self.get_logger().info(f'[WP:{waypoint.number}] {SPEECH_TOPIC}: {text}')

    def _finish_waypoint_arrival(self, current_wp):
        e_stop = getattr(current_wp, 'e_stop', None)
        if e_stop is True:
            self.publish_waypoint_e_stop(True, current_wp.number)
        # 人物探索エリアでは到着通知と停止を行い、明示的な再開指示を待つ
        if current_wp.person_area:
            self.hold_at_person_area(self.count)
            return

        # wait_time属性の処理（優先）
        if hasattr(current_wp, 'wait_time') and current_wp.wait_time > 0:
            self.get_logger().info(f"Starting wait for {current_wp.wait_time} seconds.")
            # Cancel Nav2 motion for the wait without latching or
            # releasing the independent motor emergency stop.
            if self.current_goal_handle is not None:
                self.current_goal_handle.cancel_goal_async()
                self.current_goal_handle = None
            self._waiting_until = self.get_clock().now() + \
                                rclpy.duration.Duration(seconds=current_wp.wait_time)
            if e_stop is False:
                self.publish_waypoint_e_stop(False, current_wp.number)
            return # ここで終了し、次の get_position で待機チェックに入る

        if current_wp.change_map:
            self.change_map_command(current_wp.change_map, self.count)
            if current_wp.stop:
                self.publish_stop_command(True, self.count)
            return
        if current_wp.stop:
            self.publish_stop_command(True, self.count)
        if e_stop is False:
            self.publish_waypoint_e_stop(False, current_wp.number)

        self.count += 1
        self._spoken_arrival = None

        # Send the next goal (if any) and log it from send_goal
        self.send_goal()



    def get_position(self):
        try:
            waypoint_map = getattr(self, '_waypoint_map', None)
            if waypoint_map is not None:
                if waypoint_map.tick() == 'route_ready':
                    self._commit_map_route()
                    return
                if waypoint_map.busy:
                    return
            reset = getattr(self, '_initial_pose_reset', None)
            if reset is not None and reset.active:
                if reset.tick() == 'done':
                    self._initial_pose_kind = None
                    self._finish_waypoint_arrival(self.waypoints[self.count])
                return
            # 待機中かどうかのチェック
            if self._waiting_until is not None:
                current_time = self.get_clock().now()
                if current_time < self._waiting_until:
                    remaining = (self._waiting_until - current_time).nanoseconds / 1e9
                    self.get_logger().info(f"Waiting... {remaining:.1f}s remaining", throttle_duration_sec=2.0)
                    return
                else:
                    self.get_logger().info("Wait time finished. Resuming.")
                    self._waiting_until = None
                    # Timed waypoint waits do not own the electronic E-stop.
                    self.count += 1
                    self._spoken_arrival = None
                    self.send_goal()
                    return

            # 最新のtransformを取得
            when = self.tfBuffer.get_latest_common_time('map', 'sirius3/base_footprint')
            transform = self.tfBuffer.lookup_transform(
                'map',
                'sirius3/base_footprint',
                when
            )
            translation = transform.transform.translation
            self.position = [translation.x, translation.y]

            # waypointsとpositions_listの長さをチェック
            if self.count < len(self.waypoints):
                current_wp = self.waypoints[self.count]
                if getattr(self, '_spoken_arrival', None) != (id(self.waypoints), self.count):
                    self._spoken_arrival = None
                x_goal = current_wp.x
                y_goal = current_wp.y
                x_distance = x_goal - self.position[0]
                y_distance = y_goal - self.position[1]
                self.distance = math.sqrt(x_distance**2 + y_distance**2)
                # Log the current distance to the active goal with formatting (throttle log to prevent console flood)
                current_wp_info = f"[WP:{current_wp.number}] ({self.count + 1}/{len(self.waypoints)})"

                if self._cancelled_by_user:
                    self.get_logger().info(
                        f"{current_wp_info} navigation cancelled; holding position.",
                        throttle_duration_sec=2.0
                    )
                    return

                if self._paused_by_user:
                    self.get_logger().info(f"{current_wp_info} navigation paused; holding position.", throttle_duration_sec=2.0)
                    return

                if self._person_area_stop_active:
                    self.get_logger().info(
                        f"{current_wp_info} navigation held for person search; waiting for resume.",
                        throttle_duration_sec=2.0
                    )
                    if self.loop_count % 100 == 0:
                        self.send_goal()
                    self.loop_count += 1
                    return

                self.get_logger().info(f"{current_wp_info} dist={self.distance:.2f}m", throttle_duration_sec=1.0)
                
                threshold_distance = self.get_arrival_threshold(current_wp)

                if self.distance < threshold_distance:
                    self.get_logger().info(
                        f"{current_wp_info} reached (thr={threshold_distance:.2f}m) dist={self.distance:.2f}m"
                    )

                    self.publish_arrival_speech(current_wp)
                    if current_wp.initial_pose is not None and not current_wp.change_map:
                        self._start_initial_pose(current_wp.initial_pose)
                        return
                    self._finish_waypoint_arrival(current_wp)

                # ゴールが無いときは1秒、走行中でも10秒で復旧用に再送する。
                elif ((self.current_goal_handle is None and self.loop_count % 10 == 0)
                      or self.loop_count % 100 == 0):
                    if self._paused_by_user or self._cancelled_by_user:
                        self.get_logger().info(f"{current_wp_info} resend skipped because navigation is paused/cancelled.", throttle_duration_sec=5.0)
                    else:
                        self.get_logger().info(f"{current_wp_info} Resending...")
                        self.send_goal()
                
                self.loop_count += 1

        except LookupException:
            self.get_logger().warning("Transform lookup failed. Retrying...")
        except Exception as e:
            self.get_logger().warning(f"Transform error: {str(e)}")
            
        # 10Hzの周期を維持するため、タイマー書き換え処理は削除
            
def main(args = None):
    parser = argparse.ArgumentParser(description='Nav2 waypoint follower with map switching support.')
    parser.add_argument('--count', type=int, default=1, 
                        help='Starting waypoint index (default: 1)')
    parser.add_argument('--waypoints', '-w', type=str, default=None,
                        help='Waypoints file path or name (e.g., "waypoints.yaml" or "atc_1F")')
    parser.add_argument('--loop', '-l', action='store_true',
                        help='Loop waypoints infinitely')
    parser.add_argument('--threshold', '-t', type=float, default=2.0,
                        help='Default threshold distance to waypoints (default: 2.0)')
    parsed_args = parser.parse_args()
    
    # ウェイポイントファイルのパスを決定
    # 優先順位: 1. コマンドライン引数 2. 環境変数 3. デフォルト
    if parsed_args.waypoints:
        waypoints_input = parsed_args.waypoints
        # .yaml が含まれていなければ追加
        if not waypoints_input.endswith('.yaml'):
            waypoints_input = waypoints_input + '.yaml'
        # 絶対パスでなければ waypoints ディレクトリからの相対パスとして扱う
        if not waypoints_input.startswith('/') and not waypoints_input.startswith('~'):
            waypoints_file = f"~/sirius_jazzy_ws/maps_waypoints/waypoints/{waypoints_input}"
        else:
            waypoints_file = waypoints_input
    else:
        waypoints_file = os.environ.get(
            'SIRIUS_WAYPOINTS', 
            "~/sirius_jazzy_ws/maps_waypoints/waypoints/waypoints.yaml"
        )
    
    # 環境変数に設定（Nav2GoalClientで使用）
    os.environ['SIRIUS_WAYPOINTS'] = os.path.expanduser(waypoints_file)
    
    rclpy.init(args=args)
    node = Nav2GoalClient(count=parsed_args.count, loop=parsed_args.loop, default_threshold=parsed_args.threshold)
    node.get_logger().info(
        f"Starting Nav2GoalClient: {len(node.waypoints)} waypoints from '{waypoints_file}', "
        f"starting from index {parsed_args.count}, default threshold={parsed_args.threshold:.2f}m"
    )
    node.send_goal()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node._speech_bridge.close()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
    
if __name__ == '__main__':
    main()
