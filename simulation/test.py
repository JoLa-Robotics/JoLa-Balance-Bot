import mujoco
import mujoco.viewer


robot_model = mujoco.MjModel.from_xml_path("simulation/robot/robot.xml")
scene_model = mujoco.MjModel.from_xml_path("simulation/robot/scene.xml")

mujoco.viewer.launch(scene_model)
