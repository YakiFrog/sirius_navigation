"""AMCL-only waypoint reinitialization; local odometry and motor stops are untouched."""
import math
import time

import rclpy.time
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import SetInitialPose
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Header
from std_srvs.srv import Empty


def parse_initial_pose(value, *, map_change=False):
    if value is None:
        return None
    if not isinstance(value, dict):
        raise ValueError('initial_pose must be a mapping with x, y, yaw (rad)')
    mode = value.get('yaw_mode', 'fixed')
    if mode not in ('fixed', 'current'):
        raise ValueError('initial_pose.yaw_mode must be fixed or current')
    if map_change or 'position_mode' in value:
        if map_change and value == {'position_mode': 'first_waypoint', 'yaw_mode': 'current'}:
            return dict(value)
        raise ValueError('initial_pose with change_map requires the first waypoint and current heading')
    result = {'yaw_mode': 'current'} if mode == 'current' else {}
    for key in (('x', 'y') if mode == 'current' else ('x', 'y', 'yaw')):
        raw = value.get(key)
        if isinstance(raw, bool) or raw is None:
            raise ValueError(f'initial_pose.{key} must be a finite number')
        result[key] = float(raw)
        if not math.isfinite(result[key]):
            raise ValueError(f'initial_pose.{key} must be finite')
    return result


def pose_error(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1]), abs(math.atan2(math.sin(a[2]-b[2]), math.cos(a[2]-b[2])))


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class WaypointInitialPose:
    """Nonblocking cancel -> stationary -> active AMCL -> confirmed pose sequence."""
    def __init__(self, node, buffer):
        self.node, self.buffer = node, buffer
        self.phase = 'idle'
        self.target = None
        self.error = ''
        self.map = None
        self.map_received = 0.
        self.ready_map_header = None
        self.map_ready_received = 0.
        self.cancel_futures = []
        self.client = node.create_client(SetInitialPose, '/set_initial_pose')
        self.state_client = node.create_client(GetState, '/amcl/get_state')
        self.nomotion_client = node.create_client(Empty, '/request_nomotion_update')
        self.map_sub = node.create_subscription(OccupancyGrid, '/map', self._map,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ready_map_sub = node.create_subscription(Header, '/amcl/map_ready', self._map_ready,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pose_sub = node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._pose,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    @property
    def active(self):
        return self.phase not in ('idle', 'done')

    def _map(self, msg):
        if (self.phase in ('service', 'confirm') and self.map is not None and
                msg.header.stamp != self.map.header.stamp):
            self.fail('map changed during InitialPose; retry on the new map')
        self.map, self.map_received = msg, time.monotonic()

    def _map_ready(self, header):
        self.ready_map_header = header
        self.map_ready_received = time.monotonic()

    def amcl_has_current_map(self, now):
        return (self.map is not None and self.ready_map_header == self.map.header and
                self.map_ready_received >= self.map_received and
                now - self.map_ready_received <= 1.5)

    def start(self, target, handle=None, required_map_after=0., map_yaw_offset=None,
              *, wait_for_map_ready=False):
        self.target = parse_initial_pose(target)
        self.map_yaw_offset = map_yaw_offset
        self.phase, self.error = 'cancel', ''
        self.started = time.monotonic()
        self.required_map_after = required_map_after
        self.wait_for_map_ready = wait_for_map_ready
        self.cancel_futures = []
        self.state_future = self.request_future = self.nomotion_future = None
        self.last_odom = self.reference_odom = None
        self.stable_since = None
        self.good_poses = 0
        self.request_stamp = self.pose_received = self.last_nomotion = 0.
        self.last_log = 0.
        if handle is not None:
            self.cancel_late_goal(handle)

    def cancel_late_goal(self, handle):
        try:
            self.cancel_futures.append(handle.cancel_goal_async())
            if self.phase in ('service', 'confirm'):
                self.fail('late navigation goal accepted during InitialPose; retry while held')
            elif self.phase == 'settle':
                self.phase='cancel'
                self.stable_since=None
        except Exception as exc:
            self.fail(f'Nav2 goal cancellation failed: {exc}')

    def abort(self):
        self.phase = 'idle'
        self.target = None

    def fail(self, reason):
        self.phase, self.error = 'failed', reason
        self.node.get_logger().error('InitialPose failed; navigation held: '+reason)
        return 'failed'

    def _odom(self):
        t = self.buffer.lookup_transform('sirius3/odom', 'sirius3/base_footprint', rclpy.time.Time())
        stamp = t.header.stamp.sec+t.header.stamp.nanosec/1e9
        now = self.node.get_clock().now().nanoseconds/1e9
        if not -.1 <= now-stamp <= .5:
            raise ValueError('odometry TF is stale or future-dated')
        p, q = t.transform.translation, t.transform.rotation
        return stamp, (p.x, p.y, yaw(q))

    def _current_map_transform(self):
        transform = self.buffer.lookup_transform('map', 'sirius3/base_footprint', rclpy.time.Time())
        stamp = transform.header.stamp.sec+transform.header.stamp.nanosec/1e9
        if not -.1 <= self.node.get_clock().now().nanoseconds/1e9-stamp <= .5:
            raise ValueError('map TF is stale or future-dated')
        heading = yaw(transform.transform.rotation)
        if not math.isfinite(heading):
            raise ValueError('map TF has invalid heading')
        return transform, heading

    def capture_map_yaw_offset(self):
        transform, heading = self._current_map_transform()
        odom = self.buffer.lookup_transform('sirius3/odom', 'sirius3/base_footprint',
                                            rclpy.time.Time.from_msg(transform.header.stamp))
        offset = heading - yaw(odom.transform.rotation)
        if not math.isfinite(offset):
            raise ValueError('odometry TF has invalid heading')
        return offset

    def _pose(self, msg):
        if self.phase != 'confirm' or msg.header.frame_id != 'map':
            return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if stamp < self.request_stamp:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        dist, angle = pose_error((p.x, p.y, yaw(q)), tuple(self.target[k] for k in ('x','y','yaw')))
        cov = msg.pose.covariance
        good = (dist <= .5 and angle <= math.radians(10) and
                all(math.isfinite(cov[i]) and 0 <= cov[i] <= limit
                    for i, limit in ((0,.25),(7,.25),(35,.05))))
        self.good_poses = self.good_poses+1 if good else 0
        self.pose_received = time.monotonic()

    def _target_on_map(self):
        m = self.map
        if m is None or self.map_received < self.required_map_after:
            return False
        # Nav2 map files normally have an identity orientation; support rotated origins too.
        q = m.info.origin.orientation
        a = -yaw(q);dx=self.target['x']-m.info.origin.position.x;dy=self.target['y']-m.info.origin.position.y
        x=math.floor((math.cos(a)*dx-math.sin(a)*dy)/m.info.resolution)
        y=math.floor((math.sin(a)*dx+math.cos(a)*dy)/m.info.resolution)
        if not (0 <= x < m.info.width and 0 <= y < m.info.height):
            self.fail('requested InitialPose is outside the loaded map')
            return False
        cell=m.data[y*m.info.width+x]
        if cell < 0 or cell >= 65:
            self.fail('requested InitialPose is unknown/occupied on the loaded map')
            return False
        return True

    def tick(self):
        if self.phase == 'failed':
            return 'failed'
        if not self.active:
            return 'done'
        now = time.monotonic()
        if now-self.started > 30.:
            if (self.phase == 'settle' and self.wait_for_map_ready and
                    not self.amcl_has_current_map(now)):
                return self.fail('timeout waiting for AMCL to process the selected map')
            return self.fail('timeout waiting for '+self.phase)
        if now-self.last_log > 2.:
            self.node.get_logger().info(f'InitialPose waiting: {self.phase} (local odometry preserved)')
            self.last_log = now
        try:
            odom_stamp, odom = self._odom()
        except Exception:
            self.stable_since = None
            return 'pending'
        if self.reference_odom is not None:
            d,a=pose_error(odom,self.reference_odom)
            if d > .20 or a > math.radians(5):
                return self.fail('local odometry moved/jumped during InitialPose; no next goal dispatched')
        if self.phase == 'cancel':
            for f in self.cancel_futures:
                if not f.done():
                    return 'pending'
                try:
                    if f.result().return_code == 1:
                        return self.fail('Nav2 rejected goal cancellation')
                except Exception as exc:
                    return self.fail(str(exc))
            self.phase = 'settle'
        if self.phase == 'settle':
            moving = False
            if self.last_odom is not None and odom_stamp > self.last_odom[0]:
                dt=odom_stamp-self.last_odom[0];d,a=pose_error(odom,self.last_odom[1])
                moving = d/dt > .03 or a/dt > .03
            self.last_odom=(odom_stamp,odom)
            if moving or self.stable_since is None:
                self.stable_since=now
            if now-self.stable_since < .7:
                return 'pending'
            if not self._target_on_map():
                return 'failed' if self.phase=='failed' else 'pending'
            if self.wait_for_map_ready and not self.amcl_has_current_map(now):
                self.node.get_logger().info('Waiting for AMCL to process the selected map',
                                            throttle_duration_sec=3.0)
                self.state_future = None
                return 'pending'
            if not self.client.service_is_ready() or not self.state_client.service_is_ready():
                return 'pending'
            if self.state_future is None:
                self.state_future=self.state_client.call_async(GetState.Request())
                return 'pending'
            if not self.state_future.done():
                return 'pending'
            try:
                active=self.state_future.result().current_state.id==3
            except Exception as exc:
                return self.fail(str(exc))
            self.state_future=None
            if not active:
                return 'pending'
            if self.target.get('yaw_mode') == 'current':
                if self.map_yaw_offset is None:
                    try:
                        _, heading = self._current_map_transform()
                    except Exception:
                        return 'pending'
                else:
                    # Keep the pre-switch map alignment and include any rotation before settling.
                    heading = self.map_yaw_offset + odom[2]
                    heading = math.atan2(math.sin(heading), math.cos(heading))
                self.target['yaw'] = heading
            req=SetInitialPose.Request();msg=req.pose
            msg.header.frame_id='map';msg.header.stamp=self.node.get_clock().now().to_msg()
            self.request_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            msg.pose.pose.position.x=self.target['x'];msg.pose.pose.position.y=self.target['y']
            msg.pose.pose.orientation.z=math.sin(self.target['yaw']/2)
            msg.pose.pose.orientation.w=math.cos(self.target['yaw']/2)
            msg.pose.covariance[0]=msg.pose.covariance[7]=.0625
            msg.pose.covariance[35]=math.radians(5)**2
            self.reference_odom=odom
            self.request_future=self.client.call_async(req);self.phase='service'
            self.node.get_logger().info('InitialPose sent to AMCL /set_initial_pose only: '+str(self.target))
            return 'pending'
        if self.phase == 'service':
            if not self.request_future.done():
                return 'pending'
            try:
                self.request_future.result()
            except Exception as exc:
                return self.fail(str(exc))
            self.phase='confirm';self.good_poses=0
        if self.phase == 'confirm':
            if (self.nomotion_client.service_is_ready() and now-self.last_nomotion>.3 and
                    (self.nomotion_future is None or self.nomotion_future.done())):
                self.nomotion_future=self.nomotion_client.call_async(Empty.Request());self.last_nomotion=now
            if self.good_poses >= 3 and now-self.pose_received < .5:
                try:
                    t=self.buffer.lookup_transform('map','sirius3/base_footprint',rclpy.time.Time())
                    tf_stamp=t.header.stamp.sec+t.header.stamp.nanosec/1e9
                    if tf_stamp < self.request_stamp:
                        return 'pending'
                    p,q=t.transform.translation,t.transform.rotation
                    d,a=pose_error((p.x,p.y,yaw(q)),tuple(self.target[k] for k in ('x','y','yaw')))
                    if d>.5 or a>math.radians(10):
                        return 'pending'
                except Exception:
                    return 'pending'
                self.phase='done'
                self.node.get_logger().info('InitialPose confirmed by fresh AMCL poses and TF; local odometry unchanged')
                return 'done'
        return 'pending'
