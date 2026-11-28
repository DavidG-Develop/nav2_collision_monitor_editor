"""Exercise the isolated demo with the actual Nav2 Collision Monitor and RViz."""
import os
import signal
import subprocess
import tempfile
import time

from geometry_msgs.msg import PolygonStamped, TwistStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import CollisionMonitorState
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    """Verify demo messages, monitor lifecycle and process shutdown."""
    rclpy.init()
    node = rclpy.create_node('collision_editor_demo_test')
    counts = {'scan': 0, 'footprint': 0, 'output': 0, 'state': 0}
    subscriptions = []

    def received(role):
        def callback(message):
            counts[role] += 1
            if role in ('scan', 'footprint'):
                assert message.header.frame_id == 'demo_base'
        return callback

    for role, message_type, topic in [
        ('scan', LaserScan, '/collision_editor_demo/scan'),
        ('footprint', PolygonStamped, '/collision_editor_demo/footprint'),
        ('output', TwistStamped, '/collision_editor_demo/filtered'),
        ('state', CollisionMonitorState, '/collision_editor_demo/state'),
    ]:
        subscriptions.append(node.create_subscription(
            message_type, topic, received(role), qos_profile_sensor_data))
    lifecycle = node.create_client(GetState, '/collision_editor_demo/collision_monitor/get_state')
    request = None
    active = False
    with tempfile.TemporaryFile(mode='w+') as log:
        child = subprocess.Popen([
            'ros2', 'launch', 'nav2_collision_monitor_editor', 'demo.launch.py',
            'run_monitor:=true', 'publish_demo_velocity:=true'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            started = time.monotonic()
            while time.monotonic() - started < 18:
                rclpy.spin_once(node, timeout_sec=0.1)
                if child.poll() is not None:
                    raise RuntimeError('Demo exited during initialization')
                if request is None and lifecycle.service_is_ready():
                    request = lifecycle.call_async(GetState.Request())
                if request is not None and request.done():
                    active = request.result().current_state.label == 'active'
                    request = None
                if active and all(counts.values()) and time.monotonic() - started > 5:
                    break
            if not active or not all(counts.values()):
                raise RuntimeError(f'Demo did not become active: {active}, messages {counts}')
            print(f'Actual monitor active; observed messages: {counts}')
        finally:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=5)
            log.seek(0)
            print(log.read())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
