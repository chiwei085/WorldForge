"""ICL-NUIM's living room as ground truth, and the geometric accuracy of a mesh of it; run.sh drives this.

  prepare SEQ_DIR MODEL_OBJ OUT        poses.txt, truth.ply and objects.npy, in the model's frame, z up
  tsdf    SEQ_DIR POSES VOXEL MESH     Open3D's TSDF fusion of the frames in POSES, as a baseline
  tidy    MESH OUT [TRIANGLES]         without loose pieces, and simplified to a number of triangles
  score   OUT NAME=MESH...             accuracy and completeness of each mesh, as JSON lines
"""
import json
import pathlib
import sys

import numpy as np
import open3d as o3d

FX, FY, CX, CY, W, H = 481.2, 480.0, 319.5, 239.5, 640, 480
RATE = 30  # Hz
# ICL-NUIM's cameras are left-handed, y up (its negative fy). Mirroring y makes them the usual right-handed, y down.
MIRROR = np.diag([1.0, -1, 1])
Z_UP = np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]])  # the model has y up
# First camera of each trajectory to the model, from the dataset's own evaluation tool (github.com/mp3guy/SurfReg).
MODEL_FROM_START = {
    "livingRoom2": [[0.999822, 0.0034419, 0.0185526, -0.786316], [-0.00350915, 0.999987, 0.00359374, 1.28433],
                    [0.01854, 0.00365819, -0.999821, 1.45583], [0, 0, 0, 1]],
    "livingRoom3": [[0.999778, -0.000715914, 0.0210893, -1.13311], [0.000583688, 0.99998, 0.0062754, 1.26825],
                    [0.0210934, 0.0062617, -0.999758, 0.901866], [0, 0, 0, 1]],
}


def ears(points):
    """Triangles of a planar simple polygon."""
    left, out = list(range(len(points))), []
    normal = sum(np.cross(points[i] - points[0], points[i + 1] - points[0]) for i in range(1, len(points) - 1))
    turn = lambda a, b, c: np.cross(points[b] - points[a], points[c] - points[a]) @ normal
    while len(left) > 3:
        for i in range(len(left)):
            a, b, c = left[i - 1], left[i], left[(i + 1) % len(left)]
            if turn(a, b, c) > 0 and not any(
                    min(turn(a, b, p), turn(b, c, p), turn(c, a, p)) >= 0 for p in left if p not in (a, b, c)):
                break
        else:  # only collinear corners are left
            i = min(range(len(left)), key=lambda i: abs(turn(left[i - 1], left[i], left[(i + 1) % len(left)])))
        out.append((left[i - 1], left[i], left[(i + 1) % len(left)]))
        del left[i]
    return out + [tuple(left)]


def load_obj(path):
    """Open3D's reader drops faces with more than three corners."""
    vertices, faces, objects, names = [], [], [], []
    for line in open(path):
        kind, *rest = line.split() or [""]
        if kind == "v":
            vertices.append([float(x) for x in rest[:3]])
        elif kind == "f":
            corner = [int(x.split("/")[0]) - 1 for x in rest]
            triangles = ears(np.array([vertices[c] for c in corner]))
            faces += [[corner[i] for i in t] for t in triangles]
            objects += [len(names) - 1] * len(triangles)
        elif kind == "o":
            names.append(rest[0])
    return np.array(vertices), np.array(faces), np.array(names)[objects]


def scene_of(vertices, faces):
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(np.asarray(vertices, np.float32), np.asarray(faces, np.uint32))
    return scene


def depth_of(seq, frame):
    return np.asarray(o3d.io.read_image(f"{seq}/depth/{frame}.png")) / 5000.0


def refine(model_from_world, frames, seq, scene):
    """Point-to-plane alignment of the noise-free depth to the model: SurfReg's matrix is only a start for its ICP."""
    y, x = np.mgrid[0:H:8, 0:W:8]
    points = []
    for frame, pose in frames:
        d = depth_of(seq, frame)[y, x]
        camera = np.stack([(x - CX) / FX * d, (y - CY) / -FY * d, d], -1)[d > 0]
        points.append(camera @ pose[:3, :3].T + pose[:3, 3])
    points = np.concatenate(points)
    for _ in range(50):
        p = points @ model_from_world[:3, :3].T + model_from_world[:3, 3]
        near = scene.compute_closest_points(p.astype(np.float32))
        n, e = near["primitive_normals"].numpy(), p - near["points"].numpy()
        error = (e * n).sum(1)
        use = np.linalg.norm(e, axis=1) < 3 * np.median(np.linalg.norm(e, axis=1)) + 1e-4
        J = np.concatenate([np.cross(p, n), n], 1)[use]
        step = np.linalg.lstsq(J, -error[use], rcond=None)[0]
        turn = np.eye(4)
        turn[:3, :3] = o3d.geometry.get_rotation_matrix_from_axis_angle(step[:3])
        turn[:3, 3] = step[3:]
        model_from_world = turn @ model_from_world
    print(f"depth to model: median {np.median(abs(error)) * 1000:.2f} mm, 90% {np.percentile(abs(error), 90) * 1000:.2f} mm")
    return model_from_world


def prepare(seq, obj, out):
    vertices, faces, objects = load_obj(obj)
    frames, path = [], next(pathlib.Path(seq).glob("*.gt.freiburg"))
    for index, *t, qx, qy, qz, qw in np.loadtxt(path):
        pose = np.eye(4)
        pose[:3, :3] = o3d.geometry.get_rotation_matrix_from_quaternion([qw, qx, qy, qz])
        pose[:3, 3] = t
        frames.append((int(index), pose))
    start = MODEL_FROM_START[path.name.split(".")[0]] @ np.linalg.inv(frames[0][1])
    model_from_world = refine(start, frames[::RATE], seq, scene_of(vertices, faces))
    out = pathlib.Path(out)
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "poses.txt", "w") as f:
        for index, pose in frames:
            m = model_from_world @ pose
            m = np.concatenate([Z_UP @ m[:3, :3] @ MIRROR, Z_UP @ m[:3, 3:]], 1)
            print(index, *(f"{x:.9g}" for x in m.ravel()), file=f)
    truth = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices @ Z_UP.T), o3d.utility.Vector3iVector(faces))
    o3d.io.write_triangle_mesh(str(out / "truth.ply"), truth)
    np.save(out / "objects.npy", objects)  # per triangle


def load_poses(out):
    """The frames that make the map: RTAB-Map's default rate, one per second."""
    return [(int(row[0]), row[1:].reshape(3, 4)) for row in np.loadtxt(pathlib.Path(out) / "poses.txt")][::RATE]


def tsdf(seq, poses, voxel, mesh):
    voxel, trunc = float(voxel), 4.0  # voxels; nvblox's default
    core, far = o3d.core, 100.0
    grid = o3d.t.geometry.VoxelBlockGrid(("tsdf", "weight"), (core.float32, core.float32), ((1), (1)), voxel, 16, 10000)
    camera = core.Tensor([[FX, 0, CX], [0, FY, CY], [0, 0, 1]])
    for row in np.loadtxt(poses):
        frame, pose = int(row[0]), row[1:].reshape(3, 4)
        depth = o3d.t.geometry.Image(core.Tensor(depth_of(seq, frame).astype(np.float32)))
        camera_from_world = core.Tensor(np.linalg.inv(np.vstack([pose, [0, 0, 0, 1]])))
        blocks = grid.compute_unique_block_coordinates(depth, camera, camera_from_world, 1.0, far, trunc)
        grid.integrate(blocks, depth, camera, camera_from_world, 1.0, far, trunc)
    # Weight 0 keeps surface that a single frame saw; the default of 3 would cost it completeness.
    o3d.io.write_triangle_mesh(mesh, grid.extract_triangle_mesh(0).to_legacy())


def tidy(mesh, out, triangles=0):
    mesh = o3d.io.read_triangle_mesh(mesh)
    piece, size, _ = mesh.cluster_connected_triangles()
    mesh.remove_triangles_by_mask(np.asarray(size)[np.asarray(piece)] < 50)  # as Wanderland (arXiv 2511.20620)
    mesh.remove_unreferenced_vertices()
    if triangles:
        mesh = mesh.simplify_quadric_decimation(int(triangles))
    o3d.io.write_triangle_mesh(out, mesh)


def load_mesh(spec):
    """MESH.ply, or SCENE.usda:PRIM[+PRIM...] with an optional :SUBSET of the faces of a single prim."""
    path, *prims = spec.split(":")
    if not prims:
        mesh = o3d.io.read_triangle_mesh(path)
        return np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    from pxr import Usd, UsdGeom
    stage, parts = Usd.Stage.Open(path), []
    for prim in prims[0].split("+"):
        mesh = UsdGeom.Mesh(stage.GetPrimAtPath(prim))
        faces = np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, mesh.GetFaceVertexCountsAttr().Get()[0])
        if prims[1:]:
            faces = faces[np.array(UsdGeom.Subset(mesh.GetPrim().GetChild(prims[1])).GetIndicesAttr().Get())]
        fan = [faces[:, [0, i, i + 1]] for i in range(1, faces.shape[1] - 1)]
        parts.append((np.array(mesh.GetPointsAttr().Get()), np.concatenate(fan)))
    first = np.cumsum([0] + [len(p) for p, _ in parts])
    return np.concatenate([p for p, _ in parts]), np.concatenate([f + n for (_, f), n in zip(parts, first)])


def sample(vertices, faces, per_m2=1e4, with_face=False):
    """One point per square centimetre, as in GO-Surf (arXiv 2206.14735)."""
    rng = np.random.default_rng(0)
    a, b, c = (vertices[faces[:, i]] for i in range(3))
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    face = rng.choice(len(faces), int(area.sum() * per_m2), p=area / area.sum())
    u, v = np.sqrt(rng.random(len(face)))[:, None], rng.random(len(face))[:, None]
    points = (1 - u) * a[face] + u * (1 - v) * b[face] + u * v * c[face]
    return (points, face) if with_face else points


def seen(points, scene, poses):
    """Points that some camera sees on this very surface; the rest was never observable and does not count."""
    visible = np.zeros(len(points), bool)
    for _, pose in poses:
        c = (points - pose[:, 3]) @ pose[:, :3]
        z = np.maximum(c[:, 2], 1e-9)
        u, v = FX * c[:, 0] / z + CX, FY * c[:, 1] / z + CY
        ask = np.flatnonzero(~visible & (c[:, 2] > 0) & (u > -.5) & (u < W - .5) & (v > -.5) & (v < H - .5))
        ray = points[ask] - pose[:, 3]
        rays = np.concatenate([np.broadcast_to(pose[:, 3], ray.shape), ray], 1).astype(np.float32)
        hit = scene.cast_rays(rays)["t_hit"].numpy()
        visible[ask] = (1 - hit) * np.linalg.norm(ray, axis=1) < 1e-3
    return visible


def score(out, *named):
    poses = load_poses(out)
    truth = load_mesh(f"{out}/truth.ply")
    truth_scene, truth_points = scene_of(*truth), sample(*truth)
    truth_points = truth_points[seen(truth_points, truth_scene, poses)]
    for entry in named:
        name, spec = entry.split("=", 1)
        mesh = load_mesh(spec)
        scene, points = scene_of(*mesh), sample(*mesh)
        every = truth_scene.compute_distance(points.astype(np.float32)).numpy()
        accuracy = every[seen(points, scene, poses)]
        completion = scene.compute_distance(truth_points.astype(np.float32)).numpy()
        result = {"name": name, "triangles": len(mesh[1]), "accuracy_cm": accuracy.mean() * 100,
                  "accuracy_median_cm": np.median(accuracy) * 100, "completion_cm": completion.mean() * 100}
        for limit in (0.05, 0.02):
            p, r, cm = (accuracy < limit).mean(), (completion < limit).mean(), round(limit * 100)
            result |= {f"precision_{cm}cm": p, f"recall_{cm}cm": r, f"f_{cm}cm": 2 * p * r / (p + r)}
        result["precision_5cm_with_unseen"] = (every < 0.05).mean()
        print(json.dumps({k: round(float(v), 4) if isinstance(v, np.floating) else v for k, v in result.items()}))


if __name__ == "__main__":
    {"prepare": prepare, "tsdf": tsdf, "tidy": tidy, "score": score}[sys.argv[1]](*sys.argv[2:])
