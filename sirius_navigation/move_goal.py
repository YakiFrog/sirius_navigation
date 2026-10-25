#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener, LookupException
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, Quaternion, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from rcl_interfaces.srv import GetParameters
import yaml
import math
import time
import argparse
from dataclasses import dataclass
from typing import List, Optional
from .waypoint_initial_pose import WaypointInitialPose, parse_initial_pose
from .waypoint_speech import WaypointSpeechBridge, normalize_speech, SPEECH_TOPIC
from math import sin, cos, pi
import os
from pathlib import Path
import subprocess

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
        
        # Waypoint navigation never owns the independent motor E-stop.
        self.stop_state_sub = self.create_subscription(
            Bool, '/stop', self.stop_state_callback, 10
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
        if self._behavior_tree:
            self.get_logger().info(
                f"Navigation BT: {os.path.basename(self._behavior_tree)}"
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
        self._waiting_until = None  # 待機終了時刻
        self._paused_by_user = False
        self._cancelled_by_user = False
        self._person_area_arrived = False
        self._person_area_stop_active = False
        self._person_area_hold_goal_index = None
        self.publish_person_area_arrived(False, force=True)
        self._initial_pose_reset = WaypointInitialPose(self, self.tfBuffer)
        self._initial_pose_kind = None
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
            if wp.get('initial_pose') is not None and wp.get('change_map'):
                raise ValueError(f"WP {wp['number']}: initial_pose and change_map must be separate waypoints")
        return [Waypoint(
            number = wp['number'],
            x = wp['x'],
            y = wp['y'],
            angle_radians = wp['angle_radians'],
            rotate = wp.get('rotate', 0.0),  # キーが存在しない場合は0.0を返す
            stop = wp.get('stop', False),  # キーが存在しない場合はFalseを返す
            person_area = wp.get('person_area', False),  # 人物探索エリアかどうか
            wait_time = float(wp.get('wait_time', 0.0)),  # 待機時間（秒）
            change_map = wp.get('change_map', ""),  # キーが存在しない場合は空文字を返す
            initial_pose = parse_initial_pose(wp.get('initial_pose')),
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

    def send_goal(self):
        if (self._paused_by_user or self._cancelled_by_user or self._person_area_stop_active or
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
        self._action_client.send_goal_async(goal_msg).add_done_callback(
            lambda fut, idx=self.current_goal_index: self.goal_response_callback(fut, idx)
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
        
    def goal_response_callback(self, future, goal_index = None):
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
        else:
            self.get_logger().warning(name + "Goal REJECTED by action server.")
        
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
        if (waypoint.stop or waypoint.person_area or waypoint.wait_time > 0 or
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
            if reset is not None:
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

    def cancel_current_goal(self, emit_stop: bool = True):
        """現在の経路を完全に取り消し、再送も止める"""
        self._paused_by_user = False
        self._cancelled_by_user = True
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
        reset = getattr(self, '_initial_pose_reset', None)
        if reset is not None and reset.active:
            if reset.phase == 'failed':
                self.get_logger().info('Retrying pending InitialPose; navigation remains held')
                reset.start(reset.target, required_map_after=reset.required_map_after)
            return
        if self._cancelled_by_user:
            self.get_logger().warning("Resume ignored because current goal was cancelled.")
            return
        arrived_goal_index = self._person_area_hold_goal_index
        self._person_area_stop_active = False
        self.publish_person_area_arrived(False, arrived_goal_index)
        self._person_area_hold_goal_index = None
        self._paused_by_user = False
        self.publish_stop_command(False, self.count)
        self.send_goal()
    
    def log_initial_pose_settings(self, filename):
        configured=[w for w in self.waypoints if w.initial_pose is not None]
        self.get_logger().info(
            f'InitialPose設定読込: {filename} / 周回={self.loop} / {len(configured)}点 '
            '(AMCLのみ再初期化・Odom維持・電子停止不使用)')
        for w in configured:
            p=w.initial_pose
            heading = ('現在の向きを維持（送信直前に取得）' if p.get('yaw_mode') == 'current'
                       else f"yaw={p['yaw']:.5f}rad ({math.degrees(p['yaw']):.1f}deg)")
            self.get_logger().info(
                f"[WP:{w.number}] 到達後InitialPose: x={p['x']:.3f}, y={p['y']:.3f}, "
                f"{heading}")

    def _start_initial_pose(self, target, kind='waypoint', required_map_after=0.):
        self._initial_pose_kind=kind
        self._initial_pose_reset.start(target, self.current_goal_handle, required_map_after)
        self.current_goal_handle=None
        self.get_logger().info(f'[WP:{self.waypoints[self.count].number}] InitialPose sequence started: {target}')

    def publish_initial_pose(self, x, y, yaw, prefix='', required_map_after=0.):
        """Legacy map-switch entry point; use AMCL service instead of /initialpose."""
        self._start_initial_pose({'x':x,'y':y,'yaw':yaw}, 'map_change', required_map_after)

    def change_map_command(self, map_name: str, goal_index: int = None) -> bool:
        """
        地図を切り替えるコマンドを実行し、対応するウェイポイントファイルも読み込む
        
        Returns:
            bool: 地図切り替えが成功した場合はTrue
        """
        wp = None
        if goal_index is not None and goal_index < len(self.waypoints):
            wp = self.waypoints[goal_index]
        prefix = f"[WP:{wp.number}] " if wp else "[WP:?] "
        
        if not map_name:
            return False
        
        self.get_logger().info(prefix + f"Changing map to: {map_name}")
        
        # シェルスクリプトを呼び出して地図を切り替え
        script_path = os.path.expanduser("~/sirius_jazzy_ws/bash/startup_bash/change_map_simple.sh")
        
        try:
            map_request_start = time.monotonic()
            result = subprocess.run(
                ['bash', script_path, map_name],
                capture_output=True,
                text=True,
                timeout=60  # 60秒でタイムアウト
            )
            
            if result.returncode == 0:
                self.get_logger().info(prefix + f"Map changed successfully to: {map_name}")
                
                # 地図名と同じ名前のウェイポイントファイルを読み込む
                waypoints_path = f"~/sirius_jazzy_ws/maps_waypoints/waypoints/{map_name}.yaml"
                try:
                    new_waypoints = self.load_waypoints(waypoints_path)
                    self.waypoints = new_waypoints
                    self.count = 0  # ウェイポイントのインデックスをリセット
                    self.loop_count = 0
                    self.distance = float('inf')
                    self.log_initial_pose_settings(waypoints_path)
                    self.get_logger().info(
                        prefix + f"Loaded new waypoints from {map_name}.yaml ({len(new_waypoints)} waypoints)"
                    )
                    
                    # 最初のウェイポイントの座標でイニシャルポーズを発行
                    if len(new_waypoints) > 0:
                        first_wp = new_waypoints[0]
                        self.publish_initial_pose(
                            first_wp.x, 
                            first_wp.y, 
                            first_wp.angle_radians,
                            prefix + "[InitialPose] ", required_map_after=map_request_start
                        )
                    
                    return True
                except FileNotFoundError:
                    self.get_logger().warn(
                        prefix + f"Waypoints file not found: {waypoints_path}. Continuing with current waypoints."
                    )
                    return True
                except Exception as e:
                    self.get_logger().error(prefix + f"Failed to load waypoints: {str(e)}")
                    return True
            else:
                self.get_logger().error(prefix + f"Failed to change map: {result.stdout} {result.stderr}")
                return False
        except subprocess.TimeoutExpired:
            self.get_logger().error(prefix + f"Map change timed out for: {map_name}")
            return False
        except Exception as e:
            self.get_logger().error(prefix + f"Error changing map: {str(e)}")
            return False
            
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
            return # ここで終了し、次の get_position で待機チェックに入る

        # stop属性の処理
        if hasattr(current_wp, 'stop') and current_wp.stop is not None:
            if current_wp.stop:  # stopがTrueの場合
                self.publish_stop_command(True, self.count)  # 停止コマンドを送信
            # Normal arrivals must not release an independent E-stop.
            # A redundant /stop=false can itself latch a stop when
            # drive voltage is below the manual recovery threshold.

        # change_map属性の処理（地図切り替え + ウェイポイント切り替え）
        map_changed = False
        if hasattr(current_wp, 'change_map') and current_wp.change_map:
            map_changed = self.change_map_command(current_wp.change_map, self.count)

        # 地図が切り替わった場合は count は change_map_command 内でリセット済み
        # 切り替わらなかった場合のみ count を増やす
        if not map_changed:
            self.count += 1
            self._spoken_arrival = None

        # Send the next goal (if any) and log it from send_goal
        self.send_goal()



    def get_position(self):
        try:
            reset = getattr(self, '_initial_pose_reset', None)
            if reset is not None and reset.active:
                if reset.tick() == 'done':
                    kind=self._initial_pose_kind
                    self._initial_pose_kind=None
                    if kind=='waypoint':
                        self._finish_waypoint_arrival(self.waypoints[self.count])
                    else:
                        self.send_goal()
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
                    if current_wp.initial_pose is not None:
                        self._start_initial_pose(current_wp.initial_pose)
                        return
                    self._finish_waypoint_arrival(current_wp)

                # 定期的にゴールを再送信 (10Hzのため100ループ=10秒毎)
                elif self.loop_count % 100 == 0:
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
