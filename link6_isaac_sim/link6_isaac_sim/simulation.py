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
Standalone simulation of a robot on a ground plane. Runs in the Python interpreter of Isaac Sim.

Started by link6_isaac_sim.launch.py, through run_isaac_sim.py.
"""

import argparse
import signal
import sys
import tempfile
import time

from isaacsim import SimulationApp

PHYSICS_RATE = 120  # Hz
RENDERING_RATE = 30  # Hz


def parse_arguments():
    parser = argparse.ArgumentParser(description='Simulate a robot in Isaac Sim')
    parser.add_argument('--urdf', required=True, help='URDF file of the robot')
    parser.add_argument('--headless', action='store_true', help='run without the GUI')
    return parser.parse_args()


def run(app, urdf_path, headless):
    # These modules can only be imported once the SimulationApp has been created
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.api.objects.ground_plane import GroundPlane
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.viewports import set_camera_view
    import omni.usd
    from pxr import UsdLux

    enable_extension('isaacsim.ros2.bridge')
    enable_extension('isaacsim.asset.importer.urdf')
    app.update()

    from link6_isaac_sim import isaac_robot

    context = SimulationContext(
        physics_dt=1.0 / PHYSICS_RATE, rendering_dt=1.0 / RENDERING_RATE, stage_units_in_meters=1.0)
    stage = omni.usd.get_context().get_stage()
    GroundPlane('/World/ground_plane')
    UsdLux.DomeLight.Define(stage, '/World/light').CreateIntensityAttr(1000.0)
    if not headless:
        set_camera_view(eye=[2.0, 2.0, 1.5], target=[0.0, 0.0, 0.5])

    stop_requested = []
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop_requested.append(True))

    with tempfile.TemporaryDirectory(prefix='link6_isaac_sim_') as usd_directory:
        isaac_robot.add_robot(stage, urdf_path, usd_directory)
        context.initialize_physics()
        context.play()
        print('Isaac Sim: simulation running', flush=True)

        # Physics steps are spread evenly in real time: each one publishes /clock, which paces
        # ros2_control. The simulation slows down if the computer cannot keep up.
        step = 0
        next_step_time = time.monotonic()
        while app.is_running() and not stop_requested:
            if context.is_playing():
                context.step(render=False)
            if step % (PHYSICS_RATE // RENDERING_RATE) == 0:
                context.render()
            step += 1
            next_step_time += 1.0 / PHYSICS_RATE
            delay = next_step_time - time.monotonic()
            if delay > 0.0:
                time.sleep(delay)
            elif delay < -0.1:
                next_step_time = time.monotonic()  # too late to catch up
        context.stop()


def main():
    arguments = parse_arguments()
    config = {'headless': arguments.headless, 'width': 1280, 'height': 720}
    if arguments.headless:
        # Without a viewport the RTX renderer is not started: only the physics is needed
        config['extra_args'] = [
            '--/exts/omni.kit.viewport.window/startup/disableWindowOnLoad=true']
    app = SimulationApp(config)
    try:
        run(app, arguments.urdf, arguments.headless)
    except Exception:
        # app.close() ends the process: print the error before
        import traceback
        traceback.print_exc()
        sys.stderr.flush()
    app.close()


if __name__ == '__main__':
    main()
