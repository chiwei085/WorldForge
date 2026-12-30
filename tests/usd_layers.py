"""Check `wf`'s scene reader against OpenUSD: python3 tests/usd_layers.py /path/to/wf scene.usda

Needs the pxr module (pip install usd-core). OpenUSD writes stages that compose the scene in different ways, as text and
binary; `wf` must report of each what it reports of the same stage flattened by OpenUSD.
"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from pxr import Gf, Sdf, Usd, UsdGeom

wf, scene = Path(sys.argv[1]).resolve(), str(Path(sys.argv[2]).resolve())


def inspect(file):
    result = subprocess.run([wf, "inspect", file], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, (file, result.stderr)
    return {k: v for k, v in json.loads(result.stdout).items() if k in ("visual", "collision", "ground")}


def move(stage, x):
    UsdGeom.Xformable(stage.OverridePrim("/World/Scene")).AddTranslateOp().Set(Gf.Vec3d(x, 2, 3))


def sublayer(stage):
    stage.GetRootLayer().subLayerPaths.append(scene)
    move(stage, 1)


def reference(stage):
    stage.OverridePrim("/World").GetReferences().AddReference(scene)
    move(stage, 2)


def payload(stage):
    stage.OverridePrim("/World").GetPayloads().AddPayload(scene)


def instance(stage):
    reference(stage)  # the edit below an instance must not count
    stage.GetPrimAtPath("/World").SetInstanceable(True)


def variants(stage):
    stage.GetRootLayer().subLayerPaths.append(scene)
    choices = stage.OverridePrim("/World").GetVariantSets().AddVariantSet("place")
    for name, x in (("near", 4), ("far", 5)):
        choices.AddVariant(name)
        choices.SetVariantSelection(name)
        with choices.GetVariantEditContext():
            move(stage, x)
    choices.SetVariantSelection("near")


seen = set()
with tempfile.TemporaryDirectory(prefix="wf-layers-") as directory:
    for compose in (sublayer, reference, payload, instance, variants):
        for form in ("usda", "usdc"):
            file = Path(directory) / f"{compose.__name__}.{form}"
            stage = Usd.Stage.CreateNew(str(file))
            stage.SetDefaultPrim(stage.OverridePrim("/World"))
            UsdGeom.SetStageMetersPerUnit(stage, 1)
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            compose(stage)
            stage.GetRootLayer().Save()
            # From the file again: the stage above may still show edits that an instance ignores.
            flat = Path(directory) / f"{compose.__name__}_flat.{form}"
            Usd.Stage.Open(Sdf.Layer.OpenAsAnonymous(str(file))).Flatten().Export(str(flat))
            report = inspect(file)
            assert report == inspect(flat), (file.name, report, inspect(flat))
            seen.add(json.dumps(report["visual"]["bounds_m"]))
assert len(seen) == 4, seen  # payload and instance leave the scene in place
print("USD layers agree with OpenUSD")
