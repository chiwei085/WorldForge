#!/bin/sh
# Everything that must pass before a commit. Needs clang-format 18, and usd-core for Python.
# With WF_TEST_DB=/path/to/rtabmap.db it also takes that map through every command.
set -eu
cd "$(dirname "$0")/.."

clang-format --dry-run -Werror $(git ls-files --cached --others --exclude-standard 'src/*.cpp' 'src/*.cppm' 'tests/*.cpp' 'tests/*.hpp' 'benchmark/*.cpp')
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
# WF_IO_OUT keeps the small scenes the tests write.
export WF_IO_OUT="${WF_IO_OUT:-$out/scenes}"
mcpp test
python3 tests/usd_check.py "$WF_IO_OUT/scene.usda"
python3 tests/usd_check.py "$WF_IO_OUT/no_ground.usda"
wf=$(mcpp run --release --print-launch --message-format json wf | tail -n 1 |
    python3 -c 'import json, sys; print(json.load(sys.stdin)["data"]["argv"][0])')
python3 tests/cli.py "$wf" "$WF_IO_OUT"
python3 tests/usd_layers.py "$wf" "$WF_IO_OUT/scene.usda"

[ -n "${WF_TEST_DB:-}" ] || { echo "WF_TEST_DB not set: map checks skipped"; exit 0; }
"$wf" inspect "$WF_TEST_DB"
"$wf" reconstruct "$WF_TEST_DB" "$out/scene.usda"
"$wf" residual "$out/scene.usda" & residual=$!
python3 tests/usd_check.py "$out/scene.usda" & valid=$!
"$wf" inspect "$out/scene.usda"
"$wf" preview "$out/scene.usda" "$out/preview" --width 320
"$wf" compare "$out/scene.usda" "$out/scene.usda" --views "$out/preview/views.json" --width 320
wait "$residual"
wait "$valid"
