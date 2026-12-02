"""Exercise the isolated demo with the actual Nav2 Collision Monitor and RViz."""
import faulthandler
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PolygonStamped, TwistStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import CollisionMonitorState
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rviz_process import interrupt_rviz, start_rviz
from sensor_msgs.msg import LaserScan


def main():
    """Verify demo messages, monitor lifecycle and process shutdown."""
    faulthandler.dump_traceback_later(75)
    print('Demo smoke: initializing ROS observer', flush=True)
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
        print('Demo smoke: starting monitor launch', flush=True)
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
            print('Demo smoke: starting RViz', flush=True)
            rviz = start_rviz(config, log)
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
            for role, process in (('rviz', rviz), ('launch', child)):
                if process is None:
                    continue
                if process.poll() is None:
                    print(f'Demo smoke: stopping {role} (pid {process.pid})', flush=True)
                    if role == 'rviz':
                        interrupt_rviz(process)
                    else:
                        process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait(timeout=5)
                print(f'Demo smoke: {role} exited with {process.returncode}', flush=True)
                if process.returncode not in (0, -signal.SIGINT, 128 + signal.SIGINT):
                    shutdown_failures.append(f'{role}: {process.returncode}')
            log.seek(0)
            output = log.read()
            print(output)
            artifacts = os.environ.get('EDITOR_ARTIFACT_DIR')
            if artifacts:
                Path(artifacts).mkdir(parents=True, exist_ok=True)
                suffix = '-gdb' if os.environ.get('EDITOR_GDB') == '1' else ''
                (Path(artifacts) / f'demo{suffix}.log').write_text(output)
            print('Demo smoke: destroying observer', flush=True)
            node.destroy_node()
            print('Demo smoke: shutting down observer context', flush=True)
            rclpy.shutdown()
            print('Demo smoke: observer shutdown complete', flush=True)
            faulthandler.cancel_dump_traceback_later()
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
