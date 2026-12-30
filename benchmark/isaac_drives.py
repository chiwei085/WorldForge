"""Drives a Nova Carter along the courses that fidelity.py chose, in one scene, with Isaac Sim 5.1:

    <isaac-sim python> benchmark/isaac_drives.py scene.usda courses.npy result.json
"""
import json
import os
import sys
import time
import traceback

from isaacsim import SimulationApp

scene, courses, output = map(os.path.abspath, sys.argv[1:4])
sys.argv = sys.argv[:1]  # Kit would read them too
app = SimulationApp({"headless": True, "sync_loads": True})
sys.excepthook = lambda *e: (traceback.print_exception(*e), os._exit(2))  # Kit would exit 0 after a traceback

import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.utils.stage import is_stage_loading
from isaacsim.robot.wheeled_robots.controllers.differential_controller import DifferentialController
from isaacsim.robot.wheeled_robots.robots import WheeledRobot
from isaacsim.storage.native import get_assets_root_path
from pxr import UsdGeom

omni.usd.get_context().open_stage(scene)
app.update()
while is_stage_loading():
    app.update()
stage = omni.usd.get_context().get_stage()
triangles = len(UsdGeom.Mesh(stage.GetPrimAtPath("/World/Collision")).GetFaceVertexCountsAttr().Get())
world = World(stage_units_in_meters=1.0)
robot = world.scene.add(
    WheeledRobot(
        "/World/Carter",
        name="carter",
        wheel_dof_names=["joint_wheel_left", "joint_wheel_right"],
        create_robot=True,
        usd_path=get_assets_root_path() + "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd",
        position=np.array([0, 0, 50.0]),
    )
)
world.reset()
control = DifferentialController("drive", wheel_radius=0.14, wheel_base=0.4132)  # Nova Carter
SPEED = 0.5  # m/s
travelled, tilt, took = [], [], []
for x, y, floor, yaw, clear in np.load(courses):
    at, ahead = np.array([x, y, floor + 0.03]), np.array([np.cos(yaw), np.sin(yaw), 0])
    robot.set_world_pose(at, np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]))
    robot.set_linear_velocity(np.zeros(3))
    robot.set_angular_velocity(np.zeros(3))
    robot.set_joint_positions(np.zeros(robot.num_dof))
    robot.set_joint_velocities(np.zeros(robot.num_dof))
    worst = 0
    for step in range(int(60 * (clear + 0.5) / SPEED)):  # at 60 Hz, long enough to pass the obstacle
        position, (w, qx, qy, qz) = robot.get_world_pose()
        off = (yaw - np.arctan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)) + np.pi) % (2 * np.pi) - np.pi
        robot.apply_wheel_actions(control.forward([SPEED, 2 * off]))
        begin = time.perf_counter()
        world.step(render=False)
        took.append(time.perf_counter() - begin)
        if step > 30 and (position - at) @ ahead < clear - 0.1:  # landed, and not yet against the obstacle
            worst = max(worst, np.degrees(np.arccos(np.clip(1 - 2 * (qx * qx + qy * qy), -1, 1))))
    travelled.append(float((robot.get_world_pose()[0] - at) @ ahead))
    tilt.append(float(worst))
json.dump({"travelled": travelled, "tilt": tilt, "step_ms": float(np.median(took) * 1000), "triangles": triangles}, open(output, "w"))
os._exit(0)
