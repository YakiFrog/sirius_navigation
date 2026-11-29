"""Keep map selection and AMCL initialization together for waypoint navigation."""
import hashlib
import time
from pathlib import Path

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import LoadMap

from .waypoint_initial_pose import parse_initial_pose, yaw


def map_file(name, root):
    """Resolve both a relative path and the traditional name/name.yaml layout."""
    path = root / f'{name}.yaml'
    if not path.is_file() and '/' not in name:
        path = root / name / f'{name}.yaml'
    if not path.is_file():
        raise FileNotFoundError(f'map YAML not found: {path}')
    return path.resolve()


def map_identity(msg):
    info = msg.info
    return (
        msg.header.frame_id, info.width, info.height, info.resolution, info.origin,
        hashlib.sha256(memoryview(msg.data)).digest(),
    )


class WaypointMap:
    """Load, verify and recover only the map selected by this waypoint client."""

    def __init__(self, node, reset):
        self.node, self.reset = node, reset
        self.client = node.create_client(LoadMap, '/map_server/load_map')
        self.pose_sub = node.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self._operator_pose, 10)
        self.phase = 'idle'
        self.route_pending = False
        self.path = self.target = self.yaw_offset = self.expected = self.generation = None
        self.recoveries = 0
        self.recovery_odom = None
        self.observed_message = self.observed_identity = None
        self.cancel_futures = []

    @property
    def busy(self):
        return self.phase not in ('idle', 'tracking')

    def cancel_goal(self, handle):
        try:
            self.cancel_futures.append(handle.cancel_goal_async())
            self.cancel_by = time.monotonic() + 10.
            if self.phase == 'localizing' and self.reset.phase in ('service', 'confirm'):
                self.reset.fail('late navigation goal accepted during map recovery')
        except Exception as exc:
            self.fail(f'goal cancellation failed: {exc}')

    def begin(self, path: Path, target, yaw_offset):
        self.path, self.target, self.yaw_offset = path, target, yaw_offset
        self.expected = None
        self.route_pending = True
        self.recoveries = 0
        self.recovery_odom = None
        self._load()

    def _load(self):
        self.phase = 'loading'
        self.deadline = time.monotonic() + 45.
        self.next_attempt = self.published_by = 0.
        self.attempts = 0
        self.load_future = None
        self.load_generation = None

    def fail(self, reason):
        self.phase = 'failed'
        self.node.get_logger().error(f'Waypoint map: {reason}; navigation held')

    def retry(self):
        if self.phase == 'failed':
            self.recoveries = 0
            self._load()
        elif self.phase == 'localizing' and self.reset.phase == 'failed':
            if self.route_pending:
                self.recovery_odom = self.reset.reference_odom
            self._map_ready(self.generation)
        elif self.phase == 'awaiting_pose':
            self.node.get_logger().info('Set InitialPose on the restored map before resuming.')

    def _operator_pose(self, msg):
        if self.phase != 'awaiting_pose' or msg.header.frame_id != 'map':
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp != (0, 0) and stamp <= self.generation:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        try:
            target = parse_initial_pose({'x': p.x, 'y': p.y, 'yaw': yaw(q)})
        except ValueError as exc:
            self.node.get_logger().warning(f'Invalid recovery InitialPose: {exc}')
            return
        self._localize(target)

    def _publication(self):
        msg = self.reset.map
        if msg is None:
            return None, None
        if msg is not self.observed_message:
            self.observed_message = msg
            self.observed_identity = map_identity(msg)
        stamp = msg.header.stamp
        return (stamp.sec, stamp.nanosec), self.observed_identity

    def _localize(self, target, yaw_offset=None):
        self.reset.start(target, required_map_after=self.reset.map_received,
                         map_yaw_offset=yaw_offset, wait_for_map_ready=True)
        if self.route_pending:
            self.reset.reference_odom = self.recovery_odom
        self.phase = 'localizing'

    def _map_ready(self, generation):
        self.generation = generation
        if self.route_pending:
            self._localize(self.target, self.yaw_offset)
        else:
            self.phase = 'awaiting_amcl'
            self.deadline = time.monotonic() + 30.
            self.node.get_logger().info(f'Restored {self.path.name}; waiting for AMCL map readiness.')

    def _tick_load(self, generation, identity):
        now = time.monotonic()
        if now >= self.deadline:
            self.fail(f'timed out loading or verifying {self.path.name}')
            return
        if self.load_future is not None:
            if not self.load_future.done():
                return
            future, self.load_future = self.load_future, None
            try:
                response = future.result()
            except Exception as exc:
                self.node.get_logger().warning(f'LoadMap response failed: {exc}')
                return
            if response.result != LoadMap.Response.RESULT_SUCCESS:
                self.node.get_logger().warning(f'LoadMap returned {response.result} for {self.path.name}')
                return
            expected = map_identity(response.map)
            if self.expected is not None and expected != self.expected:
                self.fail(f'{self.path.name} contents changed on disk')
                return
            self.expected = expected
            stamp = response.map.header.stamp
            self.load_generation = (stamp.sec, stamp.nanosec)
            self.published_by = now + 3.
        if self.load_generation is not None:
            if generation is not None and generation >= self.load_generation and identity == self.expected:
                self._map_ready(generation)
                return
            if now < self.published_by:
                return
            self.load_generation = None
        if self.attempts >= 3:
            self.fail(f'{self.path.name} was not confirmed after {self.attempts} attempts')
        elif now >= self.next_attempt and self.client.service_is_ready():
            request = LoadMap.Request(map_url=str(self.path))
            self.attempts += 1
            self.next_attempt = now + 1.
            try:
                self.load_future = self.client.call_async(request)
            except Exception as exc:
                self.node.get_logger().warning(f'LoadMap request failed: {exc}')

    def tick(self):
        if self.phase in ('idle', 'failed'):
            return
        generation, identity = self._publication()
        if self.phase != 'loading' and (generation != self.generation or identity != self.expected):
            self.node.get_logger().warning(f'/map changed; verifying or restoring {self.path.name}')
            if self.phase == 'tracking':
                self.recoveries = 0
                self.node.hold_for_map_recovery()
                if self.phase == 'failed':
                    return
            if self.recoveries >= 2:
                self.fail('map changed repeatedly during recovery')
                return
            self.recoveries += 1
            if self.route_pending and self.phase == 'localizing':
                self.recovery_odom = self.reset.reference_odom
            self.reset.abort()
            self._load()
            if identity == self.expected:
                # A new publication of the same map still invalidates the old AMCL confirmation.
                self.load_generation = generation
                self.published_by = self.deadline
        if self.cancel_futures:
            if not all(f.done() for f in self.cancel_futures):
                if time.monotonic() >= self.cancel_by:
                    self.fail('timed out waiting for goal cancellation')
                return
            futures, self.cancel_futures = self.cancel_futures, []
            try:
                if any(f.result().return_code == 1 for f in futures):
                    self.fail('Nav2 rejected goal cancellation')
                    return
            except Exception as exc:
                self.fail(f'goal cancellation failed: {exc}')
                return
        if self.phase == 'loading':
            self._tick_load(generation, identity)
        elif self.phase == 'awaiting_amcl':
            now = time.monotonic()
            if self.reset.amcl_has_current_map(now):
                self.phase = 'awaiting_pose'
                self.node.get_logger().warning(
                    f'AMCL ready on {self.path.name}; set InitialPose on this map, then resume.')
            elif now >= self.deadline:
                self.fail(f'AMCL did not become ready on {self.path.name}')
        elif self.phase == 'localizing':
            result = self.reset.tick()
            if result == 'done':
                self.phase = 'tracking'
                if self.route_pending:
                    self.route_pending = False
                    return 'route_ready'
