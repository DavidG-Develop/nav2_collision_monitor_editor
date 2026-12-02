"""Initialize the real RViz plugins under a bounded, headless process."""
import os
import signal
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory


def main():
    """Fail on early process exit or RViz plugin initialization errors."""
    share = get_package_share_directory('nav2_collision_monitor_editor')
    config = os.path.join(share, 'config', 'collision_monitor_editor.rviz')
    with tempfile.TemporaryFile(mode='w+') as log:
        executable = os.path.join(get_package_prefix('rviz2'), 'lib', 'rviz2', 'rviz2')
        child = subprocess.Popen(
            [executable, '-d', config],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            try:
                code = child.wait(timeout=12)
                raise RuntimeError(f'RViz exited before smoke interval: {code}')
            except subprocess.TimeoutExpired:
                pass
        finally:
            screenshot = os.environ.get('EDITOR_SCREENSHOT')
            if screenshot and child.poll() is None:
                from PyQt5.QtWidgets import QApplication
                app = QApplication([])
                app.processEvents()
                if not app.primaryScreen().grabWindow(0).save(screenshot):
                    raise RuntimeError('Failed to save real desktop screenshot')
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=5)
            log.seek(0)
            output = log.read()
            print(output)
        if child.returncode not in (0, -signal.SIGINT, 128 + signal.SIGINT):
            raise RuntimeError(f'RViz failed during shutdown: {child.returncode}')
        bad = ['could not be loaded', 'Failed to load library',
               'PluginlibFactory: The plugin', 'Segmentation fault',
               'terminate called', 'context is invalid', 'Aborted', 'Failed to create display']
        if any(value in output for value in bad):
            raise RuntimeError('RViz plugin initialization failed')
        if 'OpenGl version' not in output and 'OpenGL version' not in output:
            raise RuntimeError('RViz rendering initialization was not observed')
        print('Real RViz initialized all plugins and survived the smoke interval.')


if __name__ == '__main__':
    main()
