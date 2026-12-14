"""Drop boxes on a WorldForge scene's floor in Isaac Sim: python tools/isaac_check.py scene.usda

Run with Isaac Sim's Python (pip isaacsim 5.x) and OMNI_KIT_ACCEPT_EULA=YES. Uses only the physics the
USD carries: every box must come to rest on the floor plane.
"""

import os
import sys
import traceback

from isaacsim import SimulationApp

app = SimulationApp({"headless": True})
sys.excepthook = lambda *e: (traceback.print_exception(*e), os._exit(2))  # Kit would exit 0 after a traceback

import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid
from pxr import UsdGeom

SIZE, DROP, CLEAR = 0.2, 0.5, 0.15  # m: box edge, drop height above the floor, half-width of the clear column

omni.usd.get_context().open_stage(sys.argv[1])
stage = omni.usd.get_context().get_stage()
g = np.array(UsdGeom.Mesh(stage.GetPrimAtPath("/World/Ground")).GetPointsAttr().Get(), dtype=float)
normal = np.cross(g[1] - g[0], g[2] - g[0])


def floor_z(xy):  # the ground plane's height under xy
    return g[0, 2] - (normal[0] * (xy[..., 0] - g[0, 0]) + normal[1] * (xy[..., 1] - g[0, 1])) / normal[2]


mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/World/Collision"))
p = np.array(mesh.GetPointsAttr().Get())
t = np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
lo, hi = p[t].min(1), p[t].max(1)

# Spots whose column holds nothing above the floor up to above the drop.
rng = np.random.default_rng(0)
candidates = p.min(0)[:2] + rng.random((4096, 2)) * (p.max(0) - p.min(0))[:2]
raised = hi[:, 2] > floor_z(p[t].mean(1)[:, :2]) + 1e-4
spots = []
for c in candidates:
    blocked = (raised & (lo[:, 0] < c[0] + CLEAR) & (hi[:, 0] > c[0] - CLEAR) & (lo[:, 1] < c[1] + CLEAR)
               & (hi[:, 1] > c[1] - CLEAR) & (lo[:, 2] < floor_z(c) + DROP + SIZE))
    if not blocked.any() and all(np.abs(c - s).max() > 2 * CLEAR for s in spots):
        spots.append(c)
    if len(spots) == 32:
        break
assert spots, "no clear floor to drop on"

world = World(stage_units_in_meters=1.0)
boxes = [world.scene.add(DynamicCuboid(f"/World/Probe{i}", name=f"probe{i}", position=[*c, floor_z(c) + DROP], size=SIZE))
         for i, c in enumerate(spots)]
world.reset()
for _ in range(240):  # 4 s at 60 Hz
    world.step(render=False)
rest = np.array([b.get_world_pose()[0][2] - floor_z(np.array(c)) for b, c in zip(boxes, spots)]) - SIZE / 2
speed = np.array([np.linalg.norm(b.get_linear_velocity()) for b in boxes])
print(f"floor z {floor_z(g[:, :2]).mean():.3f}: {len(spots)} boxes rest {rest.min() * 1000:+.1f}..{rest.max() * 1000:+.1f} mm off the floor, "
      f"max speed {speed.max():.4f} m/s", flush=True)
ok = np.abs(rest).max() < 0.005 and speed.max() < 0.01  # PhysX contact settles within millimetres
print("ok" if ok else "FAILED", flush=True)
os._exit(0 if ok else 1)  # SimulationApp.close() exits 0 whatever the result
