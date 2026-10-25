#!/usr/bin/env python3
import rclpy
import time
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

class TwistMuxMonitor(Node):
    def __init__(self):
        super().__init__('twist_mux_monitor')
        
        # 最後にメッセージを受信した時刻を保持
        self.last_web_time = 0.0
        self.last_teleop_time = 0.0
        self.last_direct_time = 0.0
        self.last_nav_time = 0.0
        self.is_stopped = False
        self.last_stop_time = 0.0
        self.nav_motion_seen = None
        self.output_seen = None
        self.lock_seen = None
        self.mux_locked = False
        self.blocked_since = None
        self.blocked_error = False
        
        # 現在の勝者
        self.current_winner = "IDLE"
        self.current_priority = 0
        
        # 購読設定
        self.create_subscription(Twist, 'cmd_vel_web', self.web_callback, 10)
        self.create_subscription(Twist, 'cmd_vel_teleop', self.teleop_callback, 10)
        self.create_subscription(Twist, 'cmd_vel_direct', self.direct_callback, 10)
        self.create_subscription(Twist, 'cmd_vel_nav_safe', self.nav_callback, 10)
        self.create_subscription(Bool, '/stop', self.stop_callback, 10)
        # Read-only monitoring; never clear locks or change velocity routing.
        self.create_subscription(DiagnosticArray, '/diagnostics', self.mux_diagnostics_callback, 10)
        self.create_subscription(Twist, '/cmd_vel', self.output_callback, 10)
        
        # Idle出力用のパブリッシャー
        self.idle_pub = self.create_publisher(Twist, 'cmd_vel_idle', 10)
        
        # 10Hzで状態チェック
        self.create_timer(0.1, self.check_status)
        
        self.get_logger().info('✅ TwistMux Monitor started')

    def web_callback(self, msg):
        self.last_web_time = self.get_clock().now().nanoseconds / 1e9

    def teleop_callback(self, msg):
        self.last_teleop_time = self.get_clock().now().nanoseconds / 1e9

    def direct_callback(self, msg):
        self.last_direct_time = self.get_clock().now().nanoseconds / 1e9

    def nav_callback(self, msg):
        self.last_nav_time = self.get_clock().now().nanoseconds / 1e9
        if abs(msg.linear.x) > 0.001 or abs(msg.angular.z) > 0.001:
            self.nav_motion_seen = time.monotonic()
        else:
            self.nav_motion_seen = None

    def output_callback(self, msg):
        self.output_seen = time.monotonic()

    def mux_diagnostics_callback(self, msg):
        for status in msg.status:
            if status.name != 'twist_mux: Twist mux status':
                continue
            for value in status.values:
                if value.key == 'lock locks.stop':
                    self.mux_locked = value.value.strip().startswith('locked ')
                    self.lock_seen = time.monotonic()

    def check_output_health(self):
        now = time.monotonic()
        blocked = (self.mux_locked and self.lock_seen is not None
                   and now - self.lock_seen < 3.0
                   and self.nav_motion_seen is not None
                   and now - self.nav_motion_seen < 0.5
                   and (self.output_seen is None or now - self.output_seen > 0.5))
        if blocked:
            if self.blocked_since is None:
                self.blocked_since = now
            if now - self.blocked_since >= 2.0 and not self.blocked_error:
                self.get_logger().error(
                    '[TwistMux] Nav2速度指令あり・/cmd_vel出力なし: '
                    'muxの /stop ロックが残っています。ドライバ側の解除状態も確認してください。'
                    '監視のみで、自動解除は行いません。')
                self.blocked_error = True
        else:
            self.blocked_since = None
            if self.blocked_error:
                self.get_logger().info('[TwistMux] 停止ロックによる出力遮断の検出条件が解消しました。')
                self.blocked_error = False

    def stop_callback(self, msg):
        self.is_stopped = msg.data
        if self.is_stopped:
            self.last_stop_time = self.get_clock().now().nanoseconds / 1e9

    def check_status(self):
        self.check_output_health()
        now = self.get_clock().now().nanoseconds / 1e9
        timeout = 0.5  # yamlのtimeout設定に合わせる
        
        winner = "IDLE"
        priority = 0
        
        # 常にIDLE（速度0）を投げ続ける
        idle_msg = Twist()
        self.idle_pub.publish(idle_msg)

        # 優先順位が高い順にチェック
        # 1. STOP (255)
        if self.is_stopped:
            winner = "STOP (LOCKED)"
            priority = 255
        # 2. DIRECT (110)
        elif (now - self.last_direct_time < timeout):
            winner = "DIRECT (Manual)"
            priority = 110
        elif (now - self.last_web_time < timeout):
            winner = "WEB (Manual)"
            priority = 105
        # 3. TELEOP (100)
        elif (now - self.last_teleop_time < timeout):
            winner = "TELEOP (Manual)"
            priority = 100
        # 4. NAVIGATION (10)
        elif (now - self.last_nav_time < timeout):
            winner = "NAVIGATION (Auto)"
            priority = 10
            
        # 状態が変わった時だけログ出力
        if winner != self.current_winner:
            self.current_winner = winner
            self.current_priority = priority
            
            icon = "⚪"
            if priority == 255: icon = "🛑"
            elif priority in (100, 105, 110): icon = "🎮"
            elif priority == 10: icon = "🤖"
            
            self.get_logger().info(f'[TwistMux] {icon} Active Source: {winner} (Priority: {priority})')

def main(args=None):
    rclpy.init(args=args)
    node = TwistMuxMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
