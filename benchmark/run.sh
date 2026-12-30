#!/usr/bin/env bash
# Usage: benchmark/run.sh WF [OUT]
# Scores WF, RTAB-Map's mesh export and Open3D's TSDF fusion against the true surface of ICL-NUIM's living room.
# Downloads 1 GB once. Needs the prefix of third_party/refbuild/build.sh, and `pip install open3d usd-core`.
set -euo pipefail
WF=$(realpath "$1") HERE=$(cd "$(dirname "$0")" && pwd)
CACHE=${WF_BENCHMARK:-$HOME/.cache/worldforge/benchmark}/icl-nuim
REF=${WF_REFBUILD:-$HOME/.cache/worldforge/refbuild}
mkdir -p "$CACHE" "${2:-$CACHE/results}"
OUT=$(realpath "${2:-$CACHE/results}")

fetch() {  # URL SHA256 DIR
  [[ ! -d $CACHE/$3 ]] || return 0
  local archive=$CACHE/${1##*/}
  [[ -f $archive ]] || { curl -fL "$1" -o "$archive.part" && mv "$archive.part" "$archive"; }
  echo "$2  $archive" | sha256sum -c --quiet
  mkdir "$CACHE/$3.part" && tar -xzf "$archive" -C "$CACHE/$3.part" && mv "$CACHE/$3.part" "$CACHE/$3"
}
SITE=http://www.doc.ic.ac.uk/~ahanda
fetch $SITE/VaFRIC/living_room_obj_mtl.tar.gz a5d00735438d8f06ba424f86ce7e674a0352f3ae1a4d43fddcfc67fd6f82126f model
fetch $SITE/living_room_traj2_frei_png.tar.gz 1b94a59ab814d9202d0d33369d123ecf734c3503298990319cc336b9aecf54d8 clean
fetch $SITE/living_room_traj2n_frei_png.tar.gz 786ad24c85d06a03755ba0b48649a4e22049747348a0a17ce68b95eeb64a56cc noisy

WF_PREFIX=$REF/prefix cmake -S "$HERE" -B "$CACHE/build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE="$HERE/../third_party/refbuild/toolchain.cmake" -DCMAKE_PREFIX_PATH="$REF/prefix" \
  -DRTABMAP_SOURCE="$REF/src/rtabmap" > "$OUT/build.log"
cmake --build "$CACHE/build" >> "$OUT/build.log"

bench() { python3 "$HERE/icl_nuim.py" "$@"; }
bench prepare "$CACHE/clean" "$CACHE/model/living-room.obj" "$OUT"
for input in clean noisy; do
  o=$OUT/$input && mkdir -p "$o"
  "$CACHE/build/icl_to_db" "$CACHE/$input" "$OUT/poses.txt" "$o/map.db"
  "$CACHE/build/rtabmap-export" --mesh --opt 2 --output rtabmap --output_dir "$o" "$o/map.db" > "$o/rtabmap.log" 2>&1
  meshes=("rtabmap-export=$o/rtabmap_mesh.ply")
  for voxel in 0.05 0.02; do
    "$WF" reconstruct "$o/map.db" "$o/wf-$voxel.usda" --voxel $voxel --no-cache > "$o/wf-$voxel.json" 2> "$o/wf-$voxel.log"
    bench tsdf "$CACHE/$input" "$OUT" "$o/open3d-$voxel.ply" $voxel
    meshes+=("wf-collider-$voxel=$o/wf-$voxel.usda:/World/Collision" "wf-visual-$voxel=$o/wf-$voxel.usda:/World/Scene"
             "wf-observed-$voxel=$o/wf-$voxel.usda:/World/Scene:observed" "open3d-$voxel=$o/open3d-$voxel.ply")
  done
  echo "== $input"
  bench score "$OUT" "${meshes[@]}" | tee "$o/score.jsonl"
done
