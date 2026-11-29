"""Start the real Nav2 navigation servers once AMCL can localize the robot."""
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class NavigationStartup(Node):
    def __init__(self):
        super().__init__('sirius_nav2_startup')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.started = self.get_clock().now().nanoseconds
        self.pose_stamp = None
        self.pose_subscription = self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._amcl_pose,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.manager = self.create_client(
            ManageLifecycleNodes, 'lifecycle_manager_navigation/manage_nodes')

    def _amcl_pose(self, msg):
        if msg.header.frame_id == 'map':
            self.pose_stamp = Time.from_msg(msg.header.stamp).nanoseconds

    def _fresh_robot_transform(self, frame):
        try:
            transform = self.buffer.lookup_transform(frame, 'sirius3/base_footprint', Time())
        except TransformException:
            return False
        age = (self.get_clock().now().nanoseconds -
               Time.from_msg(transform.header.stamp).nanoseconds) / 1e9
        return -.1 <= age <= .5

    def waiting_reason(self):
        if not self._fresh_robot_transform('sirius3/odom'):
            return 'オドメトリTF（odom → base_footprint）待ちです。'
        if self.pose_stamp is None or self.pose_stamp < self.started:
            return 'AMCLの初期姿勢待ちです。地図上で InitialPose を設定してください。'
        if not self._fresh_robot_transform('map'):
            return 'AMCLのTF（map → odom）待ちです。'
        if not self.manager.service_is_ready():
            return 'Nav2 Lifecycle Managerの起動待ちです。'
        return None

    def run(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.1)
            reason = self.waiting_reason()
            if reason is None:
                break
            self.get_logger().info(reason, throttle_duration_sec=5.)
        else:
            return 0

        self.get_logger().info('AMCLとTFを確認しました。Nav2の走行サーバーを有効化します。')
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.STARTUP
        future = self.manager.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if not rclpy.ok():
            return 0
        if not future.result().success:
            self.get_logger().error('Nav2の有効化に失敗しました。Lifecycle Managerのログを確認してください。')
            return 1
        self.get_logger().info('Nav2の走行サーバーが有効になりました。')
        return 0


def main():
    rclpy.init()
    node = NavigationStartup()
    try:
        return node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
