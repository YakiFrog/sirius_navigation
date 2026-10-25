"""Plain ROS speech text -> existing SiriusFace RPC, outside navigation callbacks."""
import fcntl
import json
import os
from pathlib import Path
import queue
import subprocess
import threading

from std_msgs.msg import String

SPEECH_TOPIC = '/sirius/speech_text'


def normalize_speech(value):
    if value is None:
        return ''
    if not isinstance(value, str):
        raise ValueError('speech must be text')
    value = value.strip()
    if len(value) > 200 or '[' in value or ']' in value:
        raise ValueError('speech must be at most 200 characters without command tags')
    return value


class WaypointSpeechBridge:
    def __init__(self, node):
        self.node = node
        self.queue = queue.Queue(maxsize=4)
        self.closed = threading.Event()
        self.thread = self.sub = None
        self.status = node.create_publisher(String, '/sirius/speech_status', 10)
        # One speaker per host/user/domain, including a temporary standalone bridge.
        runtime = Path(os.environ.get('XDG_RUNTIME_DIR', f'/run/user/{os.getuid()}'))
        self.lock = (runtime / f'sirius-speech-{node.context.get_domain_id()}.lock').open('a')
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.lock.close()
            self.lock = None
            node.get_logger().info('Speech bridge already running; publishing to existing receiver')
            return
        self.sub = node.create_subscription(String, SPEECH_TOPIC, self.receive, 10)
        self.thread = threading.Thread(target=self.work, daemon=True, name='waypoint-speech')
        self.thread.start()

    def report(self, state, text, error=''):
        self.status.publish(String(data=json.dumps(dict(state=state, text=text, error=error), ensure_ascii=False)))

    def receive(self, msg):
        if self.closed.is_set():
            return
        try:
            text = normalize_speech(msg.data)
            if text:
                self.queue.put_nowait(text)
        except (ValueError, queue.Full) as exc:
            self.node.get_logger().warning(f'Speech rejected: {exc}')
            self.report('error', msg.data, 'Invalid text or speech queue is full')

    def send(self, text):
        root = Path(os.environ.get('SIRIUS_FACE_ROOT', str(Path.home()/'sirius_face_anim2')))
        worker = Path.home()/'sirius_jazzy_ws/other_programs/sirius_launcher/face_worker.py'
        result = subprocess.run([str(root/'venv/bin/python'), str(worker), str(root)],
            input=json.dumps(dict(action='speak', text=text)), text=True,
            capture_output=True, timeout=6, check=True)
        response = json.loads(result.stdout.strip().splitlines()[-1])
        if not response.get('ok'):
            raise RuntimeError(response.get('error', 'Speech API rejected request'))

    def work(self):
        while not self.closed.is_set():
            try:
                text = self.queue.get(timeout=.2)
            except queue.Empty:
                continue
            try:
                self.send(text)
                self.report('accepted', text)
                self.node.get_logger().info(f'SiriusFace accepted speech: {text}')
            except Exception as exc:
                self.report('error', text, str(exc))
                self.node.get_logger().warning(f'Speech failed (navigation continues): {exc}')

    def close(self):
        self.closed.set()
        if self.thread:
            self.thread.join(timeout=7)
        if self.lock:
            self.lock.close()
            self.lock = None


def main():
    import rclpy
    from rclpy.node import Node
    rclpy.init()
    node = Node('sirius_speech_bridge')
    bridge = WaypointSpeechBridge(node)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
