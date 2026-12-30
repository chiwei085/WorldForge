"""Does a robot meet the same world in the scene as in the real room? Prints JSON lines.

  collide  OUT NAME=MESH...    where the robot fits, the floor under it and the obstacles that got lost
  evidence OUT NAME=SCENE...   whether the observed and inferred labels are right
  courses  OUT                 courses.npy: straight drives chosen in the real room, for isaac_drives.py
  export   OUT MESH SCENE      a mesh as a scene that isaac_drives.py can load
  drives   REAL NAME=RESULT... the same drives in the real room and in a scene, from isaac_drives.py

MESH is as for icl_nuim.py; MESH@floor adds a perfect floor plane, for tools that make none. The robot is NVIDIA's
Nova Carter: its outline and the 5 cm map cell are those of their Nav2 settings (carter_navigation_params.yaml), and the
obstacle heights those of the occupancy map in their Isaac Sim navigation tutorial.
"""
import json
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from icl_nuim import load_mesh, load_poses, sample, scene_of, seen
from scipy import ndimage
from scipy.signal import fftconvolve

REAR, FRONT, HALF_WIDTH = -0.607, 0.14, 0.25  # m, from the middle of the wheel axle
LOW, HIGH = 0.10, 0.62  # m above the floor: an obstacle has surface between them
CELL = 0.05  # m: the robot's own map cannot tell obstacles closer than this apart
GRID, TURNS = 0.02, 16


def outline(turn, pad):
    """Grid cells the robot covers at a heading, with the axle on the middle cell."""
    n = int(np.ceil(1 / GRID))
    x, y = np.mgrid[-n:n + 1, -n:n + 1] * GRID
    a = 2 * np.pi * turn / TURNS
    ahead, left = x * np.cos(a) + y * np.sin(a), y * np.cos(a) - x * np.sin(a)
    return ((ahead > REAR - pad) & (ahead < FRONT + pad) & (abs(left) < HALF_WIDTH + pad)).astype(np.float32)


class Room:
    def __init__(self, out):
        self.poses, self.truth = load_poses(out), load_mesh(f"{out}/truth.ply")
        self.objects = np.load(f"{out}/objects.npy")
        self.scene = scene_of(*self.truth)
        walls = self.truth[0][self.truth[1][self.objects == "room_molding"]].reshape(-1, 3)
        self.low, high = walls.min(0)[:2], walls.max(0)[:2]
        self.shape = tuple(np.ceil((high - self.low) / GRID).astype(int))
        self.xy = self.low + (np.stack(np.mgrid[:self.shape[0], :self.shape[1]], -1) + 0.5) * GRID
        down = self.down(self.scene, 1.0, 2.0)
        self.floor = np.median(down[down < walls[:, 2].min() + 0.02])
        self.points, face = sample(*self.truth, 4e4, with_face=True)
        self.names = self.objects[face]
        self.seen = seen(self.points, self.scene, self.poses)
        self.blocked = self.collisions(self.points)
        self.blocked_seen = self.collisions(self.points[self.seen])
        self.reach = self.reachable(~self.blocked, ~self.blocked)

    def load(self, spec):
        spec, *floor = spec.split("@")
        vertices, faces = load_mesh(spec)
        if floor:
            plane = np.array([[x, y, self.floor] for x, y in [(-9, -9), (9, -9), (9, 9), (-9, 9)]])
            faces = np.concatenate([faces, np.array([[0, 1, 2], [0, 2, 3]]) + len(vertices)])
            vertices = np.concatenate([vertices, plane])
        return vertices, faces

    def down(self, scene, top, reach):
        """Height of the first surface below `top`, over the grid."""
        rays = np.zeros((*self.shape, 6), np.float32)
        rays[..., :2], rays[..., 2], rays[..., 5] = self.xy, top, -1
        t = scene.cast_rays(rays)["t_hit"].numpy()
        return np.where(t < reach, top - t, np.inf)

    def collisions(self, points, pad=0.0):
        """Per heading and axle position: whether the robot, `pad` larger on every side, touches one of the points."""
        height = points[:, 2] - self.floor
        margin = int(np.ceil(1 / GRID))
        cell = np.floor((points[(height > LOW) & (height < HIGH)][:, :2] - self.low) / GRID).astype(int) + margin
        size = np.array(self.shape) + 2 * margin
        cell = cell[((cell >= 0) & (cell < size)).all(1)]
        hit = np.zeros(size, np.float32)
        hit[tuple(cell.T)] = 1
        touch = lambda t: fftconvolve(hit, outline(t, pad)[::-1, ::-1], "valid") > 0.5
        with ThreadPoolExecutor() as pool:
            return np.stack(list(pool.map(touch, range(TURNS))))

    @staticmethod
    def reachable(free, start):
        """Poses connected through free ones to the largest region of `start`; headings wrap around."""
        label, regions = ndimage.label(free & start)
        if not regions:
            return np.zeros_like(free)
        reach = label == np.argmax(np.bincount(label.ravel())[1:]) + 1
        while True:
            wrap = lambda a: np.concatenate([a[-1:], a, a[:1]])
            grown = ndimage.binary_propagation(wrap(reach), mask=wrap(free))[1:-1]
            if (grown == reach).all():
                return reach
            reach = grown


def collide(out, *named):
    room = Room(out)
    covered = np.any([fftconvolve(room.reach[t], outline(t, 0), "same") > 0.5 for t in range(TURNS)], 0)
    real_floor = room.down(room.scene, room.floor + LOW, 2 * LOW)
    clear, inside = ~room.collisions(room.points, CELL), room.collisions(room.points, -CELL)
    known = ~room.blocked | room.blocked_seen  # no scene can know what only unseen surface blocks
    inside_seen = room.collisions(room.points[room.seen], -CELL)
    for entry in named:
        name, spec = entry.split("=", 1)
        vertices, faces = room.load(spec)
        scene = scene_of(vertices, faces)
        blocked = room.collisions(sample(vertices, faces, 4e4))
        reach = room.reachable(~blocked & known, room.reach)
        below = room.down(scene, room.floor + LOW, 2 * LOW)[covered]
        hole = ~np.isfinite(below)
        step = abs(below - real_floor[covered])[~hole]
        distance = scene.compute_distance(room.points[room.seen].astype(np.float32)).numpy()
        lost = {n: (distance[room.names[room.seen] == n] > CELL).mean() for n in np.unique(room.names[room.seen])}
        result = {
            "name": name,
            "false_collision": blocked[room.reach].mean(),
            "false_collision_beyond_cell": blocked[room.reach & clear].mean(),
            "missing_collision": (~blocked)[room.blocked].mean(),
            "missing_collision_beyond_cell": (~blocked)[inside].mean(),
            "missing_seen_collision": (~blocked)[room.blocked_seen].mean(),
            "missing_seen_collision_beyond_cell": (~blocked)[inside_seen].mean(),
            "traversable_iou": (reach & room.reach).sum() / (reach | room.reach).sum(),
            "floor_error_median_cm": np.median(step) * 100, "floor_error_95_cm": np.percentile(step, 95) * 100,
            "floor_error_max_cm": step.max() * 100, "floor_missing": hole.mean(),
            "lost_objects": {n: round(float(x), 3) for n, x in sorted(lost.items(), key=lambda i: -i[1])[:5]},
        }
        print(json.dumps({k: round(float(v), 4) if isinstance(v, np.floating) else v for k, v in result.items()}), flush=True)


def evidence(out, *named):
    """A face is truly observed if real surface that a camera saw lies within a map cell of it."""
    poses, truth = load_poses(out), load_mesh(f"{out}/truth.ply")
    points = sample(*truth)
    from scipy.spatial import cKDTree
    real = cKDTree(points[seen(points, scene_of(*truth), poses)])
    for entry in named:
        name, path = entry.split("=", 1)
        result = {"name": name}
        for label in ("observed", "inferred"):
            faces = sample(*load_mesh(f"{path}:/World/Scene:{label}"))
            near = np.isfinite(real.query(faces, distance_upper_bound=CELL)[0])
            result |= {f"{label}_m2": len(faces) / 1e4, f"{label}_right": near.mean() if label == "observed" else 1 - near.mean()}
        print(json.dumps({k: round(float(v), 4) if k != "name" else v for k, v in result.items()}))


def courses(out, count=40, longest=3.0):
    """Starts with a cell to spare on every side and at least 1 m ahead: x, y, floor, yaw and the clear distance."""
    room, rng, found = Room(out), np.random.default_rng(0), []
    turn, x, y = np.nonzero(room.reach & ~room.collisions(room.points, CELL))
    while len(found) < count:
        i = rng.integers(len(turn))
        yaw = 2 * np.pi * turn[i] / TURNS
        at = np.array([x[i], y[i]]) + np.arange(0, longest, GRID)[:, None] / GRID * [np.cos(yaw), np.sin(yaw)]
        cell = np.round(at).astype(int)
        inside = ((cell >= 0) & (cell < room.shape)).all(1)
        cell = cell[inside]
        hit = np.flatnonzero(room.blocked[turn[i], cell[:, 0], cell[:, 1]])
        if not len(hit) and not inside.all():  # it leaves the room by an open side
            continue
        clear = hit[0] * GRID if len(hit) else longest
        seen_end = not len(hit) or room.blocked_seen[turn[i], *cell[hit[0]]]  # no scene has what no camera saw
        if clear >= 1 and seen_end:
            found.append([*room.xy[x[i], y[i]], room.floor, yaw, clear])
    np.save(f"{out}/courses.npy", found)


def export(out, mesh, path):
    from pxr import Usd, UsdGeom, UsdPhysics
    vertices, faces = Room(out).load(mesh)
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    prim = UsdGeom.Mesh.Define(stage, "/World/Collision")
    prim.CreatePointsAttr(np.asarray(vertices, np.float32))
    prim.CreateFaceVertexIndicesAttr(np.asarray(faces, np.int32).ravel())
    prim.CreateFaceVertexCountsAttr(np.full(len(faces), 3, np.int32))
    prim.CreateSubdivisionSchemeAttr("none")
    UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(prim.GetPrim()).CreateApproximationAttr("none")
    stage.Save()


def drives(real, *named):
    real = json.load(open(real))
    travelled = np.array(real["travelled"])
    for entry in [f"real={sys.argv[2]}", *named]:
        name, path = entry.split("=", 1)
        run = json.load(open(path))
        error = np.array(run["travelled"]) - travelled
        result = {"name": name, "drives": len(error), "same": (abs(error) <= CELL).mean(), "stopped_early": (error < -CELL).mean(),
                  "went_too_far": (error > CELL).mean(), "tilt_95_deg": np.percentile(run["tilt"], 95),
                  "tilt_max_deg": np.max(run["tilt"]), "step_ms": run["step_ms"], "triangles": run["triangles"]}
        print(json.dumps({k: round(float(v), 4) if isinstance(v, np.floating) else v for k, v in result.items()}))


if __name__ == "__main__":
    {"collide": collide, "evidence": evidence, "courses": courses, "export": export, "drives": drives}[sys.argv[1]](*sys.argv[2:])
