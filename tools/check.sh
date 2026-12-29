#!/bin/sh
# Everything that must pass before a commit: formatting, unit tests, CLI checks, and OpenUSD validation
# of the writers' output on hand-built scenes.
# WF_STRICT=1: a missing tool fails instead of skipping its checks (CI). The real-map checks stay
# optional either way: with WF_TEST_DB=/path/to/rtabmap.db they run the input inspection, a
# reconstruction to USD, its inspection, preview, residual, comparison and OpenUSD validation.
# WF_TEST_REPORT=<file>: also writes each test program's result there as NDJSON (mcpp's json format).
set -eu
cd "$(dirname "$0")/.."

clang-format --dry-run -Werror $(git ls-files --cached --others --exclude-standard 'src/*.cpp' 'src/*.cppm' 'tests/*.cpp' 'tests/*.hpp' 'src/*.hpp')
if [ -n "${WF_TEST_REPORT:-}" ]; then
    status=0
    mcpp test --message-format json > "$WF_TEST_REPORT" || status=$?
    python3 -c '
import json, sys
for line in open(sys.argv[1]):
    r = json.loads(line)
    if "test" in r:
        print(r["test"], "...", r["status"])
        sys.stdout.write(r["compile_output"] + r["run_output"])
    else:
        print(r["summary"])' "$WF_TEST_REPORT"
    [ "$status" = 0 ]
else
    mcpp test
fi
wf=$(mcpp run --release --print-launch --message-format json wf | tail -n 1 |
    python3 -c 'import json, sys; print(json.load(sys.stdin)["data"]["argv"][0])')

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
usd=
if python3 -c 'import pxr' 2>/dev/null; then
    usd=yes
elif [ -n "${WF_STRICT:-}" ]; then
    echo "pxr not installed (pip install usd-core): required under WF_STRICT" >&2
    exit 1
else
    echo "pxr not installed (pip install usd-core): USD validation skipped" >&2
fi
if [ -n "$usd" ]; then
    WF_IO_OUT="$out/writers" mcpp test writers -- usd
    python3 tests/usd_check.py "$out/writers/scene.usda"
    python3 tests/usd_check.py "$out/writers/no_ground.usda"
    python3 tests/cli.py "$wf" "$out/writers"
else
    python3 tests/cli.py "$wf"
fi

[ -n "${WF_TEST_DB:-}" ] || { echo "WF_TEST_DB not set: map checks skipped"; exit 0; }
"$wf" inspect "$WF_TEST_DB"
"$wf" reconstruct "$WF_TEST_DB" "$out/scene.usda"
if [ -n "$usd" ]; then
    "$wf" inspect "$out/scene.usda"
    "$wf" preview "$out/scene.usda" "$out/preview" --width 320
    "$wf" residual "$out/scene.usda"
    "$wf" compare "$out/scene.usda" "$out/scene.usda" --views "$out/preview/views.json" --width 320
fi
[ -z "$usd" ] || python3 tests/usd_check.py "$out/scene.usda"
