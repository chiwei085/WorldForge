#!/bin/sh
# Everything that must pass before a commit: formatting, unit tests, CLI checks.
# With WF_TEST_DB=/path/to/rtabmap.db also runs the pipeline on that map: the ingest test, a
# reconstruction to USD, its residual, and OpenUSD validation when the pxr module is installed.
set -eu
cd "$(dirname "$0")/.."

clang-format --dry-run -Werror $(git ls-files 'src/*.cpp' 'src/*.cppm' 'tests/*.cpp')
mcpp test
wf=$(mcpp run --release --print-launch --message-format json wf | tail -n 1 |
    python3 -c 'import json, sys; print(json.load(sys.stdin)["data"]["argv"][0])')
python3 tests/cli.py "$wf"

[ -n "${WF_TEST_DB:-}" ] || { echo "WF_TEST_DB not set: map checks skipped"; exit 0; }
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
"$wf" reconstruct "$WF_TEST_DB" "$out/scene.usda"
"$wf" residual "$WF_TEST_DB"
if python3 -c 'import pxr' 2>/dev/null; then
    python3 tests/usd_check.py "$out/scene.usda"
else
    echo "pxr not installed (pip install usd-core): USD validation skipped"
fi
