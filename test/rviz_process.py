"""Start real RViz, optionally under GDB when diagnosing a failed CI smoke test."""
import os
from pathlib import Path
import signal
import subprocess

from ament_index_python.packages import get_package_prefix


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
