"""CLI integration checks: python3 tests/cli.py /path/to/wf"""

from pathlib import Path
import subprocess
import sys
import tempfile


binary = Path(sys.argv[1]).resolve()
checks = 0


def check(args, code, *, stdout=(), stderr=()):
    global checks
    result = subprocess.run([str(binary), *args], capture_output=True, text=True, timeout=10)
    assert result.returncode == code, (args, result.returncode, result.stdout, result.stderr)
    assert all(text in result.stdout for text in stdout), (args, result.stdout)
    assert all(text in result.stderr for text in stderr), (args, result.stderr)
    if code == 0:
        assert not result.stderr, (args, result.stderr)
    else:
        assert not result.stdout, (args, result.stdout)
    checks += 1


check(["--help"], 0, stdout=("ingest", "evidence", "reconstruct", "residual"))
check(["-h"], 0, stdout=("WorldForge",))
for command in ("ingest", "evidence", "reconstruct", "residual"):
    check([command, "--help"], 0, stdout=("database", "--add", "--depth-scale", "--max-depth", "--aligned", "--source-config"))
check(["reconstruct", "--help"], 0, stdout=("output", "ceiling_m", "--ceiling", "--voxel", "--depth-noise", "--smooth"))
check(["residual", "--help"], 0, stdout=("--ceiling", "--smooth", "--every"))

with tempfile.TemporaryDirectory(prefix="wf-cli-") as directory:
    database = str(Path(directory) / "missing map.db")
    output = str(Path(directory) / "scene.obj")
    for args in (
        [], ["unknown"], ["--unknown"], ["ingest"], ["evidence"],
        ["reconstruct"], ["reconstruct", database],
        ["ingest", database, "extra"],
        ["evidence", database, output, "extra"],
        ["reconstruct", database, output, "3", "extra"],
        ["ingest", database, "--unknown"],
        ["residual"], ["residual", database, "--every", "0"],
        ["ingest", database, "evidence", database],
    ):
        check(args, 2)
    for value in ("bad", "3junk", "1e1000", "nan", "inf", "-inf"):
        check(["reconstruct", database, output, value], 2)
    for option in (["--voxel", "0"], ["--voxel", "-1"], ["--depth-noise", "-1"], ["--depth-noise", "bad"],
                   ["--max-depth", "0"]):
        check(["evidence", database, *option], 2)
    for option in (["--depth-scale", "0"], ["--depth-scale", "1,bad"], ["--add"]):
        check(["residual", database, *option], 2)
    for args in (
        ["ingest", database],
        ["evidence", database],
        ["evidence", database, output],
        ["reconstruct", database, output],
        ["reconstruct", database, output, "3.25"],
        ["reconstruct", database, output, "-1.25"],
        ["reconstruct", database, output, "--voxel", "0.1", "--depth-noise", "0"],
        ["residual", database],
        ["residual", database, "--every", "5"],
        ["residual", database, "--ceiling", "3.25"],
        ["evidence", database, output, "--add", database, "--depth-scale", "1,0.94"],
        ["ingest", database, "--add", database, "--aligned"],
        ["residual", database, "--add", database, "--depth-scale", "1,0.94", "--max-depth", "10", "--aligned"],
        ["ingest", "--", database],
    ):
        check(args, 1, stderr=("wf:",))
    assert not Path(output).exists(), "invalid input must not produce an output file"

print(f"{checks} CLI checks passed")
