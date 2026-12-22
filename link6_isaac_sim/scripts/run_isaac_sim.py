#!/usr/bin/env python3
# Copyright (c) 2026 Kinova inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Run a Python module with the Python interpreter of Isaac Sim.

Usage: run_isaac_sim.py <python executable of Isaac Sim> <module> [arguments...]

- Isaac Sim uses its own Python version, which cannot load the Python packages of ROS: only the
  link6_isaac_sim package is made available to it. The ROS libraries come from the environment.
- python.sh does not forward signals to the simulation, so it runs in its own process group and
  the whole group is stopped when this script is.
"""

import os
import signal
import subprocess
import sys
import time

import link6_isaac_sim

STOP_TIMEOUT = 15.0  # s


def main():
    python, module, *arguments = sys.argv[1:]
    parent = os.getppid()
    stopping = []
    env = os.environ.copy()
    env['PYTHONPATH'] = os.path.dirname(os.path.dirname(link6_isaac_sim.__file__))
    env['PYTHONUNBUFFERED'] = '1'
    # An active conda environment would make python.sh print irrelevant warnings
    env.pop('CONDA_PREFIX', None)

    process = subprocess.Popen(
        [python, '-m', module] + arguments, env=env, start_new_session=True)

    def stop(*_):
        stopping.append(True)
        try:
            os.killpg(process.pid, signal.SIGTERM)
            signal.signal(signal.SIGALRM, lambda *_: os.killpg(process.pid, signal.SIGKILL))
            signal.setitimer(signal.ITIMER_REAL, STOP_TIMEOUT)
        except ProcessLookupError:
            pass

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    while process.poll() is None:
        if os.getppid() != parent and not stopping:
            stop()  # the launch was killed: do not leave a simulation publishing /clock behind
        time.sleep(0.1)
    # When stopped, python.sh exits before the simulation: wait until the whole group is finished
    while group_is_running(process.pid):
        time.sleep(0.1)
    return 0 if stopping else process.returncode


def group_is_running(process_group):
    """Ignore the zombies: in a container without an init process, they are never removed."""
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/stat', encoding='utf-8', errors='replace') as file:
                # Fields after the command name, which can contain spaces: state, ppid, pgrp...
                state, _, group = file.read().rpartition(')')[2].split()[:3]
        except (FileNotFoundError, ProcessLookupError):
            continue  # the process has just finished
        if int(group) == process_group and state not in 'ZX':
            return True
    return False


if __name__ == '__main__':
    sys.exit(main())
