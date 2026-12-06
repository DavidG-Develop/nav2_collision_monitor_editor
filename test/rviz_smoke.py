"""Initialize the real RViz plugins under a bounded, headless process."""
import faulthandler
import os
from pathlib import Path
import signal
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory


def start_rviz(config, log):
    """Keep normal runs direct; debugger reruns retain fatal signals and backtraces."""
    executable = os.path.join(get_package_prefix('rviz2'), 'lib', 'rviz2', 'rviz2')
    command = [executable, '-d', config]
    if os.environ.get('EDITOR_GDB') == '1':
        command = ['gdb', '--batch', '--return-child-result',
                   '-ex', 'set pagination off', '-ex', 'handle SIGINT nostop noprint pass',
                   '-ex', 'run', '-ex', 'thread apply all bt full', '--args'] + command
    return subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def interrupt_rviz(process):
    """Send one interrupt to RViz; leave GDB alive to report a crash."""
    if os.environ.get('EDITOR_GDB') != '1':
        process.send_signal(signal.SIGINT)
        return
    children = Path(f'/proc/{process.pid}/task/{process.pid}/children')
    pids = children.read_text().split() if children.exists() else []
    if pids:
        os.kill(int(pids[0]), signal.SIGINT)
    else:
        process.send_signal(signal.SIGINT)


def main():
    """Fail on early process exit or RViz plugin initialization errors."""
    faulthandler.dump_traceback_later(45)
    print('RViz smoke: starting RViz', flush=True)
    share = get_package_share_directory('nav2_collision_monitor_editor')
    config = os.path.join(share, 'config', 'collision_monitor_editor.rviz')
    with tempfile.TemporaryFile(mode='w+') as log:
        child = start_rviz(config, log)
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
            print(f'RViz smoke: stopping RViz (pid {child.pid})', flush=True)
            interrupt_rviz(child)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=5)
            print(f'RViz smoke: exited with {child.returncode}', flush=True)
            faulthandler.cancel_dump_traceback_later()
            log.seek(0)
            output = log.read()
            print(output)
            artifacts = os.environ.get('EDITOR_ARTIFACT_DIR')
            if artifacts:
                Path(artifacts).mkdir(parents=True, exist_ok=True)
                suffix = '-gdb' if os.environ.get('EDITOR_GDB') == '1' else ''
                (Path(artifacts) / f'rviz{suffix}.log').write_text(output)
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
