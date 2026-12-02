"""Exercise the isolated demo with the actual Nav2 Collision Monitor and RViz."""
import os
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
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
    next_state_request = 0.0
    request_started = 0.0
    rviz = None
    with tempfile.TemporaryFile(mode='w+') as log:
        child = subprocess.Popen([
            'ros2', 'launch', 'nav2_collision_monitor_editor', 'demo.launch.py',
            'run_monitor:=true', 'publish_demo_velocity:=true', 'start_rviz:=false'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            started = time.monotonic()
            while time.monotonic() - started < 18:
                rclpy.spin_once(node, timeout_sec=0.1)
                if child.poll() is not None:
                    raise RuntimeError('Demo exited during initialization')
                now = time.monotonic()
                if request is None and now >= next_state_request and lifecycle.service_is_ready():
                    request = lifecycle.call_async(GetState.Request())
                    request_started = now
                    next_state_request = now + 1.0
                if request is not None and not request.done() and now - request_started > 3:
                    lifecycle.remove_pending_request(request)
                    raise RuntimeError('Demo lifecycle state request timed out')
                if request is not None and request.done():
                    active = request.result().current_state.label == 'active'
                    request = None
                if active and all(counts.values()) and time.monotonic() - started > 5:
                    break
            if not active or not all(counts.values()):
                raise RuntimeError(f'Demo did not become active: {active}, messages {counts}')
            print(f'Actual monitor active; observed messages: {counts}')
            # Start software-rendered RViz after bringup rather than competing with
            # Nav2's bounded lifecycle service requests on a small CI runner.
            config = os.path.join(get_package_share_directory(
                'nav2_collision_monitor_editor'), 'config', 'collision_monitor_demo.rviz')
            before = counts.copy()
            executable = os.path.join(get_package_prefix('rviz2'), 'lib', 'rviz2', 'rviz2')
            rviz = subprocess.Popen([executable, '-d', config],
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            started = time.monotonic()
            while time.monotonic() - started < 12:
                rclpy.spin_once(node, timeout_sec=0.1)
                if rviz.poll() is not None or child.poll() is not None:
                    raise RuntimeError('Demo or RViz exited during visualization check')
            if any(counts[role] <= before[role] for role in ('scan', 'footprint', 'output')):
                raise RuntimeError(f'Demo streams stopped with RViz running: {counts}')
            print('Demo streams continued while real RViz was running.')
        finally:
            shutdown_failures = []
            for process in (rviz, child):
                if process is None:
                    continue
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait(timeout=5)
                if process.returncode not in (0, -signal.SIGINT, 128 + signal.SIGINT):
                    shutdown_failures.append(process.returncode)
            log.seek(0)
            output = log.read()
            print(output)
            node.destroy_node()
            rclpy.shutdown()
            if shutdown_failures:
                raise RuntimeError(f'Demo processes failed during shutdown: {shutdown_failures}')
        bad = ('PluginlibFactory: The plugin', 'Failed to load library',
               'Segmentation fault', 'terminate called', 'context is invalid',
               'Failed to bring up all requested nodes',
               'Message Filter dropping message', 'requesting incompatible QoS')
        if any(value in output for value in bad):
            raise RuntimeError('Demo reported lifecycle, visualization or QoS errors')
        if 'OpenGl version' not in output and 'OpenGL version' not in output:
            raise RuntimeError('Demo RViz rendering initialization was not observed')


if __name__ == '__main__':
    main()
