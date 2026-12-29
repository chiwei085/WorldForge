R"WFUSD(
import sys, struct
try:
    from pxr import Usd, UsdGeom, UsdShade, Vt, Gf
except ImportError:
    sys.exit('wf: USD inspection requires Python OpenUSD (install usd-core)')

path, destination = sys.argv[1:]
stage = Usd.Stage.Open(path)
if not stage or UsdGeom.GetStageUpAxis(stage) != 'Z' or UsdGeom.GetStageMetersPerUnit(stage) != 1:
    sys.exit('wf: expected a WorldForge USD stage in metres with Z up')
cache = UsdGeom.XformCache()

def mesh_data(name, visual=False):
    prim = stage.GetPrimAtPath('/World/' + name)
    if not prim or not prim.IsA(UsdGeom.Mesh):
        if name == 'Ground':
            return Vt.Vec3fArray(), Vt.IntArray(), b'', Vt.Vec2fArray()
        raise ValueError('missing WorldForge mesh: ' + name)
    mesh = UsdGeom.Mesh(prim)
    if (visual and mesh.GetSubdivisionSchemeAttr().Get() != 'none') or mesh.GetOrientationAttr().Get() != 'rightHanded':
        raise ValueError('unsupported mesh subdivision or orientation: ' + name)
    if mesh.GetHoleIndicesAttr().Get():
        raise ValueError('mesh holes are unsupported: ' + name)
    points = mesh.GetPointsAttr().Get()
    counts = mesh.GetFaceVertexCountsAttr().Get()
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    valid, why = UsdGeom.Mesh.ValidateTopology(indices, counts, len(points))
    if not valid:
        raise ValueError(why)
    transform = cache.GetLocalToWorldTransform(prim)
    if transform != Gf.Matrix4d(1):
        if transform.GetDeterminant() <= 0:
            raise ValueError('reflected or singular mesh transform: ' + name)
        points = Vt.Vec3fArray([Gf.Vec3f(transform.Transform(Gf.Vec3d(p))) for p in points])
    if visual:
        valid, why = UsdGeom.Subset.ValidateFamily(mesh, 'face', 'evidence')
        if not valid:
            raise ValueError(why)
        labels = bytearray([255]) * len(counts)
        for subset in UsdGeom.Subset.GetGeomSubsets(mesh, 'face', 'evidence'):
            label = {'observed': 0, 'inferred': 1}.get(subset.GetPrim().GetName())
            if label is None:
                raise ValueError('unknown evidence label')
            for i in subset.GetIndicesAttr().Get():
                labels[i] = label
        if 255 in labels:
            raise ValueError('missing evidence labels')
        st = UsdGeom.PrimvarsAPI(mesh).GetPrimvar('st')
        if st.GetInterpolation() != 'faceVarying':
            raise ValueError('expected face-varying UVs')
        uv = st.ComputeFlattened()
        if len(uv) != len(indices):
            raise ValueError('invalid UV count')
        if any(n != 3 for n in counts):
            raise ValueError('expected triangular visual mesh')
        return points, indices, labels, uv
    if any(n != 3 for n in counts):
        if name != 'Ground' or len(counts) != 1 or counts[0] != 4:
            raise ValueError('expected triangular collision mesh')
        a,b,c,d = indices
        indices = Vt.IntArray([a,b,c,a,c,d])
    return points, indices, b'', Vt.Vec2fArray()

def array(out, values, count):
    out.write(struct.pack('=Q', count))
    if count:
        out.write(memoryview(values).cast('B'))

def string(out, value):
    value = value.encode('utf-8')
    array(out, value, len(value))

try:
    scene = mesh_data('Scene', True)
    collision = mesh_data('Collision')
    ground = mesh_data('Ground')
    material, _ = UsdShade.MaterialBindingAPI(stage.GetPrimAtPath('/World/Scene')).ComputeBoundMaterial()
    if not material or material.GetPath() != '/World/Looks/Albedo':
        raise ValueError('missing WorldForge material')
    shader = material.ComputeSurfaceSource()[0]
    if not shader or shader.GetIdAttr().Get() != 'UsdPreviewSurface':
        raise ValueError('unsupported WorldForge surface shader')
    connected = shader.GetInput('diffuseColor').GetConnectedSource()
    if not connected or connected[1] != 'rgb':
        raise ValueError('missing diffuse texture connection')
    sampler = UsdShade.Shader(connected[0].GetPrim())
    if sampler.GetIdAttr().Get() != 'UsdUVTexture':
        raise ValueError('unsupported diffuse sampler')
    texture = sampler.GetInput('file').Get()
    if not texture or not texture.resolvedPath:
        raise ValueError('unresolved albedo texture')
    metadata = stage.GetRootLayer().customLayerData.get('worldforge', '')
    if not isinstance(metadata, str):
        raise ValueError('invalid WorldForge provenance')
    with open(destination, 'wb') as out:
        for points, indices, labels, uv in (scene, collision, ground):
            array(out, points, len(points))
            array(out, indices, len(indices)//3)
            array(out, labels, len(labels))
            array(out, uv, len(uv)//3)
        precision = UsdGeom.PrimvarsAPI(UsdGeom.Mesh(stage.GetPrimAtPath('/World/Scene'))).GetPrimvar('wfPrecision')
        values = precision.ComputeFlattened() if precision else Vt.FloatArray()
        if values and (precision.GetInterpolation() != 'uniform' or len(values) != len(scene[2])):
            raise ValueError('invalid face precision')
        array(out, values, len(values))
        string(out, texture.resolvedPath)
        string(out, metadata)
except Exception as e:
    sys.exit('wf: ' + str(e))
)WFUSD"
