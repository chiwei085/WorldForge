"""Load a WorldForge scene in Isaac Sim 5.1, check its collider and drive a robot into a wall:

    <isaac-sim python> examples/isaac_sim.py scene.usda [--gui] [--image view.png]

Loading follows NVIDIA's standalone example load_stage.py; the robot is their Nova Carter, fetched from the Isaac Sim
asset server on first use. The scene brings no lights, physics settings or robot, so this adds them, as your own
simulation would. Exits 0 if every check passes.
"""

import argparse
import os
import sys
import traceback

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("scene")
parser.add_argument("--gui", action="store_true", help="show the window and keep it open")
parser.add_argument("--image", help="save a picture from where the robot started")
args = parser.parse_args()
sys.argv = sys.argv[:1]  # Kit would read them too
app = SimulationApp({"headless": not args.gui, "sync_loads": True})
sys.excepthook = lambda *e: (traceback.print_exception(*e), os._exit(2))  # Kit would exit 0 after a traceback

import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.utils.stage import is_stage_loading
from isaacsim.robot.wheeled_robots.controllers.differential_controller import DifferentialController
from isaacsim.robot.wheeled_robots.robots import WheeledRobot
from isaacsim.storage.native import get_assets_root_path
from omni.physx import get_physx_scene_query_interface
from pxr import UsdGeom, UsdLux

failed = False


def check(ok, what):
    global failed
    failed |= not ok
    print("ok    " if ok else "FAILED", what, flush=True)


if not omni.usd.get_context().open_stage(os.path.abspath(args.scene)):
    print(f"cannot open {args.scene}", file=sys.stderr, flush=True)
    os._exit(2)
app.update()
app.update()
while is_stage_loading():
    app.update()
stage = omni.usd.get_context().get_stage()

mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/World/Collision"))
p = np.array(mesh.GetPointsAttr().Get(), dtype=float)
t = p[np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)]
world = World(stage_units_in_meters=1.0)
world.reset()
world.step(render=False)

# PhysX must hold the triangles the USD does: rays onto random faces must meet the plane of the face they report.
query = get_physx_scene_query_interface()
rng = np.random.default_rng(0)
ray = lambda at, to, reach: query.raycast_closest(tuple(map(float, at)), tuple(map(float, to)), float(reach))
normal = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
area = np.linalg.norm(normal, axis=1)
sample = rng.choice(len(t), 10000, p=area / area.sum())
GAP = 0.01  # m: where rays start, in front of the face
wrong = 0
for i in sample:
    n = normal[i] / area[i]
    hit = ray(t[i].mean(0) + GAP * n, -n, 2 * GAP)
    f = hit.get("faceIndex", len(t))  # another face, or the ground, can be nearer
    if not hit["hit"] or hit["collision"] != "/World/Ground":
        wrong += f >= len(t) or abs((np.array(hit["position"]) - t[f, 0]) @ normal[f]) > 1e-3 * area[f]
check(not wrong, f"PhysX holds the collider's {len(t)} triangles ({wrong} of {len(sample)} rays disagree)")

# A spot on measured floor with room for the robot, and a heading blocked 1 to 2.5 m on.
BOX = np.array([0.5, 0.35, 0.3])  # m: half extents, more than the robot's; its origin is on the wheel axle
if not stage.GetPrimAtPath("/World/Ground"):
    raise RuntimeError("the scene has no floor to drive on")
floor = np.array(UsdGeom.Mesh(stage.GetPrimAtPath("/World/Ground")).GetPointsAttr().Get())[:, 2].mean()
centre = t.mean(1)
spots = centre[(normal[:, 2] > 0.99 * area) & (np.abs(centre[:, 2] - floor) < 0.03)]


def course():
    for at in rng.permutation(spots)[:5000]:
        yaw = rng.uniform(-np.pi, np.pi)
        ahead = np.array([np.cos(yaw), np.sin(yaw), 0])
        xyzw = (0.0, 0.0, float(np.sin(yaw / 2)), float(np.cos(yaw / 2)))
        box = tuple(map(float, BOX)), tuple(map(float, at + [0, 0, BOX[2] + 0.05])), xyzw
        if query.overlap_box(*box, lambda hit: False, True):
            continue
        hit = query.sweep_box_closest(*box, tuple(map(float, ahead)), 2.5)
        if not hit["hit"] or hit["distance"] < 1:
            continue
        # Facing the robot's middle, so that it is stopped rather than turned aside.
        middle = [ray(at + [0, 0, up], ahead, 4) for up in (0.15, 0.3)]
        if all(m["hit"] and np.dot(m["normal"], ahead) < -0.85 for m in middle):
            return at, yaw, ahead, hit["distance"], min(m["distance"] for m in middle)
    raise RuntimeError("no clear floor with an obstacle ahead")


at, yaw, ahead, room, wall = course()
# The reconstructed room is closed, so light from outside, such as a dome light's, does not reach into it.
lamp = UsdLux.SphereLight.Define(stage, "/World/Lamp")
lamp.CreateIntensityAttr(300000)
lamp.CreateRadiusAttr(0.1)
UsdGeom.XformCommonAPI(lamp).SetTranslate(tuple(map(float, at + [0, 0, 1.5])))
robot = world.scene.add(
    WheeledRobot(
        "/World/Carter",
        name="carter",
        wheel_dof_names=["joint_wheel_left", "joint_wheel_right"],
        create_robot=True,
        usd_path=get_assets_root_path() + "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd",
        position=at + [0, 0, 0.02],
        orientation=np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]),
    )
)
world.reset()
control = DifferentialController("drive", wheel_radius=0.14, wheel_base=0.4132)  # Nova Carter
SPEED = 0.5  # m/s
height, tilt = [], []
for step in range(int(60 * (wall + 1) / SPEED)):  # at 60 Hz, long enough to pass the obstacle
    position, (w, x, y, z) = robot.get_world_pose()
    off = (yaw - np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) + np.pi) % (2 * np.pi) - np.pi
    robot.apply_wheel_actions(control.forward([SPEED, 2 * off]))
    world.step(render=args.gui)
    height.append(position[2] - at[2])
    tilt.append(np.degrees(np.arccos(1 - 2 * (x * x + y * y))))
travelled = (robot.get_world_pose()[0] - at) @ ahead
check(np.abs(height).max() < 0.05, f"the robot stays on the floor ({min(height):+.3f}..{max(height):+.3f} m)")
# The box is larger than the robot, whose front is ahead of its axle.
check(travelled < wall, f"it does not drive through the obstacle (axle stops at {travelled:.2f} m, obstacle at {wall:.2f} m)")
check(travelled > room - 0.05, f"nothing on the floor stops it before that ({room:.2f} m are clear above 5 cm)")
print(f"      it tilts up to {max(tilt):.1f} degrees on the way", flush=True)

if args.image:
    import omni.replicator.core as rep
    from PIL import Image

    eye = at + [0, 0, 1.2]
    camera = rep.create.camera(position=tuple(map(float, eye)), look_at=tuple(map(float, at + 2 * ahead)))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach(rep.create.render_product(camera, (1280, 720)))
    while rgb.get_data().ndim != 3:  # the first frame can come late
        rep.orchestrator.step(rt_subframes=32)
    Image.fromarray(rgb.get_data()[:, :, :3]).save(args.image)
while args.gui and app.is_running():
    world.step()
os._exit(failed)  # SimulationApp.close() exits 0 whatever the result
