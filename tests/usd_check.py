"""Validate a WorldForge USD scene with OpenUSD: python3 tests/usd_check.py scene.usda

Needs the pxr module (pip install usd-core); WorldForge itself does not.
"""

import sys

from pxr import Usd, UsdGeom, UsdShade, UsdValidation

path = sys.argv[1]
stage = Usd.Stage.Open(path)
assert stage, f"cannot open {path}"
assert UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1

mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/World/Scene"))
counts = mesh.GetFaceVertexCountsAttr().Get()
indices = mesh.GetFaceVertexIndicesAttr().Get()
points = mesh.GetPointsAttr().Get()
valid, why = UsdGeom.Mesh.ValidateTopology(indices, counts, len(points))
assert valid, why

st = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st")
assert st.GetInterpolation() == "faceVarying" and len(st.Get()) == len(indices)

valid, why = UsdGeom.Subset.ValidateFamily(mesh, "face", "evidence")
assert valid, why
subsets = {s.GetPrim().GetName(): len(s.GetIndicesAttr().Get()) for s in UsdGeom.Subset.GetGeomSubsets(mesh, "face", "evidence")}
assert set(subsets) == {"observed", "inferred"}, subsets

material, _ = UsdShade.MaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial()
assert material.GetPath() == "/World/Looks/Albedo"
texture = UsdShade.Shader(stage.GetPrimAtPath("/World/Looks/Albedo/Texture")).GetInput("file").Get()
assert texture.resolvedPath, f"texture {texture.path} does not resolve"

context = UsdValidation.ValidationContext(UsdValidation.ValidationRegistry().GetOrLoadAllValidators())
errors = context.Validate(stage)
assert not errors, [e.GetMessage() for e in errors]

print(f"{path}: {len(counts)} faces ({subsets['observed']} observed), {len(points)} points; valid")
