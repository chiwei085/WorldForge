"""CLI integration checks: python3 tests/cli.py /path/to/wf [writer-fixture-directory]"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

binary = Path(sys.argv[1]).resolve()
checks = 0


def check(args, code, *, stdout=(), stderr=(), structured=False):
    global checks
    result = subprocess.run([str(binary), *map(str, args)], capture_output=True, text=True, timeout=60)
    assert result.returncode == code, (args, result.returncode, result.stdout, result.stderr)
    assert all(text in result.stdout for text in stdout), (args, result.stdout)
    assert all(text in result.stderr for text in stderr), (args, result.stderr)
    if code != 0:
        assert not result.stdout, (args, result.stdout)
    checks += 1
    return json.loads(result.stdout) if structured else result.stdout

help_text = check(["--help"], 0, stdout=("inspect", "preview", "compare", "reconstruct", "residual"))
assert "ingest" not in help_text
for command in ("inspect", "preview", "compare", "reconstruct", "residual"):
    check([command, "--help"], 0)
check(["reconstruct", "--help"], 0, stdout=("--add", "--depth-scale", "--voxel", "--depth-noise", "--no-cache", "--jobs"))
check(["residual", "--help"], 0, stdout=("scene", "--every", "--reference"))

with tempfile.TemporaryDirectory(prefix="wf-cli-") as directory:
    database = Path(directory) / "missing map.db"
    scene = Path(directory) / "missing.usda"
    output = Path(directory) / "scene.usda"
    for args in ([], ["unknown"], ["--unknown"], ["ingest", database], ["evidence", database],
                 ["inspect"], ["preview", scene], ["compare", scene], ["reconstruct"], ["reconstruct", database],
                 ["residual"], ["residual", scene, "--every", "0"], ["residual", scene, "--voxel", "0.05"], ["compare", scene, scene, "--residual"], ["inspect", database, "--unknown"],
                 ["reconstruct", database, output, "3", "extra"]):
        check(args, 2)
    for value in ("bad", "3junk", "1e1000", "nan", "inf", "-inf"):
        check(["reconstruct", database, output, value], 2)
    for option in (["--voxel", "0"], ["--voxel", "-1"], ["--depth-noise", "-1"], ["--depth-noise", "bad"],
                   ["--max-depth", "0"], ["--jobs", "0"], ["--jobs", "-1"], ["--jobs", "bad"], ["--depth-scale", "0"], ["--depth-scale", "1,bad"], ["--add"]):
        check(["reconstruct", database, output, *option], 2)
    for args in (["inspect", database], ["reconstruct", database, output], ["reconstruct", database, output, "3.25"],
                 ["reconstruct", database, output, "-1.25"], ["reconstruct", database, output, "--add", database, "--aligned"],
                 ["inspect", scene], ["preview", scene, directory], ["compare", scene, scene], ["residual", scene]):
        check(args, 1, stderr=("wf:",))
    assert not output.exists(), "invalid input must not produce an output file"
    if len(sys.argv) > 2:
        fixture = Path(sys.argv[2]) / "scene.usda"
        no_ground = Path(sys.argv[2]) / "no_ground.usda"
        report = check(["inspect", fixture], 0, structured=True)
        assert report["visual"]["triangles"] == 2 and report["visual"]["observed_triangles"] == 1
        assert report["collision"]["triangles"] == 1 and report["ground"]["triangles"] == 2
        report = check(["inspect", no_ground], 0, structured=True)
        assert report["ground"]["triangles"] == 0
        report = check(["inspect", fixture, "--region", "100,100,100,101,101,101"], 0, structured=True)
        assert report["visual"]["triangles"] == 0
        # An edit in a stronger layer, as an OpenUSD application saves it.
        def layered(name, opinion):
            layer = Path(directory) / name
            layer.write_text(f'#usda 1.0\n(\n    metersPerUnit = 1\n    subLayers = [@{fixture.resolve()}@]\n    upAxis = "Z"\n)\n'
                             f'over "World"\n{{\n    over "Scene"\n    {{\n        {opinion}\n    }}\n}}\n')
            return layer
        flat = check(["inspect", fixture], 0, structured=True)["visual"]
        moved = check(["inspect", layered("moved.usda", 'double3 xformOp:translate = (1, 2, 3)\n        '
                                          'uniform token[] xformOpOrder = ["xformOp:translate"]')], 0, structured=True)["visual"]
        assert moved["bounds_m"] == [[c + d for c, d in zip(corner, (1, 2, 3))] for corner in flat["bounds_m"]], (flat, moved)
        check(["inspect", layered("mirrored.usda", 'double3 xformOp:scale = (-1, 1, 1)\n        '
                                  'uniform token[] xformOpOrder = ["xformOp:scale"]')], 1, stderr=("reflected",))
        check(["inspect", layered("holes.usda", "int[] holeIndices = [0]")], 1, stderr=("holes",))
        directory = Path(directory) / "preview"
        preview = check(["preview", fixture, directory, "--eye", "1,0.5,3", "--target", "1,0.5,0", "--width", "64"], 0, structured=True)
        assert len(preview["views"]) == 1
        for image in preview["views"][0]["images"].values():
            assert (directory / image).read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
        compare = check(["compare", fixture, fixture, "--same-frame", "--views", directory / "views.json", "--output", directory / "compare"], 0, structured=True)
        result = compare["views"][0]["visual"]
        assert result["common_pixels"] > 0 and result["mean_abs_depth_delta_m"] == 0
        assert (directory / "overview.png").is_file() and (directory / "compare" / result["image"]).is_file()
        check(["compare", fixture, no_ground], 1, stderr=("--same-frame",))
        check(["residual", no_ground], 1, stderr=("provenance",))
print(f"{checks} CLI checks passed")
