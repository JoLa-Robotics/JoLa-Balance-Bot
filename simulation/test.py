# this file executes the simulation

import mujoco
import mujoco.viewer
import math
import time
import numpy as np

from controller import BalanceController

# load scene and init sim data
model = mujoco.MjModel.from_xml_path("simulation/robot/scene.xml")
data = mujoco.MjData(model)

# load controller
controller = BalanceController()

# init sim
mujoco.mj_forward(model, data)

# register controller
mujoco.set_mjcb_control(controller.control_callback)

# keyboard controls
def key_callback(keycode):

    if keycode == ord("7"):
        controller.velocity_setpoint -= math.radians(10)
    elif keycode == ord("8"):
        controller.velocity_setpoint = 0.0
    elif keycode == ord("9"):
        controller.velocity_setpoint += math.radians(10)
    else:
        return
    
    # -max_tilt <= setpoint <= max_tilt
    controller.velocity_setpoint = np.clip (
        controller.velocity_setpoint, -controller.max_tilt, controller.max_tilt
    )

    # prints setpoint in degrees to one decimal point (:.nf for n decimal points)
    print(f"Setpoint: {math.degrees(controller.velocity_setpoint):.1f}")

# launch viewer from Mujoco python documentation mujoco.readthedocs.io/en/stable/python.html#passive-viewer
with mujoco.viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
    while viewer.is_running():
        step_start = time.perf_counter()

        # advance the sim
        mujoco.mj_step(model, data)

        # update viewer
        viewer.sync()

        # maintain approx real-time simulation
        remaining = model.opt.timestep - (time.perf_counter() - step_start)

        if remaining > 0:
            time.sleep(remaining)