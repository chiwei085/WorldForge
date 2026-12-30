#!/usr/bin/env bash
# Usage: benchmark/run.sh WF [OUT]
# Compares scenes that WF, RTAB-Map's mesh export and Open3D's TSDF fusion make of ICL-NUIM's living room with the real
# one: its geometry, where a robot fits and, with ISAAC_PYTHON set to Isaac Sim 5.1's, how a robot drives.
# Downloads 2.3 GB once. Needs the prefix of third_party/refbuild/build.sh, and `pip install open3d usd-core`.
set -euo pipefail
WF=$(realpath "$1") HERE=$(cd "$(dirname "$0")" && pwd)
CACHE=${WF_BENCHMARK:-$HOME/.cache/worldforge/benchmark}/icl-nuim
REF=${WF_REFBUILD:-$HOME/.cache/worldforge/refbuild}
mkdir -p "$CACHE" "${2:-$CACHE/results}"
OUT=$(realpath "${2:-$CACHE/results}")
export PYTHONDONTWRITEBYTECODE=1

fetch() {  # URL SHA256 DIR
  [[ ! -d $CACHE/$3 ]] || return 0
  local archive=$CACHE/${1##*/}
  [[ -f $archive ]] || { curl -fL "$1" -o "$archive.part" && mv "$archive.part" "$archive"; }
  echo "$2  $archive" | sha256sum -c --quiet
  mkdir "$CACHE/$3.part" && tar -xzf "$archive" -C "$CACHE/$3.part" && mv "$CACHE/$3.part" "$CACHE/$3"
}
SITE=http://www.doc.ic.ac.uk/~ahanda
fetch $SITE/VaFRIC/living_room_obj_mtl.tar.gz a5d00735438d8f06ba424f86ce7e674a0352f3ae1a4d43fddcfc67fd6f82126f model
fetch $SITE/living_room_traj2_frei_png.tar.gz 1b94a59ab814d9202d0d33369d123ecf734c3503298990319cc336b9aecf54d8 kt2-clean
fetch $SITE/living_room_traj2n_frei_png.tar.gz 786ad24c85d06a03755ba0b48649a4e22049747348a0a17ce68b95eeb64a56cc kt2-noisy
fetch $SITE/living_room_traj3_frei_png.tar.gz 97f2b2ed373263b9ef82990b41d74e612a7a0c87676a60abbc328d2191079b90 kt3-clean
fetch $SITE/living_room_traj3n_frei_png.tar.gz 5f115fd7b45c24de4295dd9fb876f0e4e8c6e8fbb7f94818f3e18d669eb9a5c6 kt3-noisy

WF_PREFIX=$REF/prefix cmake -S "$HERE" -B "$CACHE/build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE="$HERE/../third_party/refbuild/toolchain.cmake" -DCMAKE_PREFIX_PATH="$REF/prefix" \
  -DRTABMAP_SOURCE="$REF/src/rtabmap" > "$OUT/build.log"
cmake --build "$CACHE/build" >> "$OUT/build.log"

icl() { python3 "$HERE/icl_nuim.py" "$@"; }
fidelity() { python3 "$HERE/fidelity.py" "$@"; }

compare() {  # SEQUENCE NOISE POSES
  local room=$OUT/$1 o=$OUT/$1/$2-$3 images=$CACHE/$1-$2 voxel
  mkdir -p "$o"
  "$CACHE/build/icl_to_db" "$images" "$room/poses.txt" "$o/map.db" "$3" > "$o/poses.txt"
  "$CACHE/build/rtabmap-export" --mesh --opt 2 --output rtabmap --output_dir "$o" "$o/map.db" > "$o/rtabmap.log" 2>&1
  local meshes=("rtabmap-export=$o/rtabmap_mesh.ply") worlds=("rtabmap-export=$o/rtabmap_mesh.ply@floor") labels=()
  for voxel in 0.05 0.02; do
    local wf=$o/wf-$voxel.usda open3d=$o/open3d-$voxel
    "$WF" reconstruct "$o/map.db" "$wf" --voxel $voxel --no-cache > "$o/wf-$voxel.json" 2> "$o/wf-$voxel.log"
    icl tsdf "$images" "$o/poses.txt" $voxel "$open3d-raw.ply"
    icl tidy "$open3d-raw.ply" "$open3d.ply"
    icl tidy "$open3d-raw.ply" "$open3d-simplified.ply" \
      "$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["collision_triangles"])' "$o/wf-$voxel.json")"
    meshes+=("wf-collider-$voxel=$wf:/World/Collision" "wf-visual-$voxel=$wf:/World/Scene"
             "wf-observed-$voxel=$wf:/World/Scene:observed")
    worlds+=("wf-$voxel=$wf:/World/Collision+/World/Ground")
    labels+=("wf-$voxel=$wf")
    for name in open3d-$voxel-raw open3d-$voxel open3d-$voxel-simplified; do
      meshes+=("$name=$o/$name.ply") worlds+=("$name=$o/$name.ply@floor")
    done
  done
  icl score "$room" "${meshes[@]}" > "$o/geometry.jsonl"
  fidelity collide "$room" "${worlds[@]}" > "$o/collide.jsonl"
  fidelity evidence "$room" "${labels[@]}" > "$o/evidence.jsonl"
}

drive() {  # ROOM SCENE RESULT
  "$ISAAC_PYTHON" "$HERE/isaac_drives.py" "$2" "$1/courses.npy" "$3" > "${3%.json}.log" 2>&1
}

jobs=()
for sequence in kt2 kt3; do
  room=$OUT/$sequence
  icl prepare "$CACHE/$sequence-clean" "$CACHE/model/living-room.obj" "$room"
  for condition in "clean true" "noisy true" "noisy slam"; do
    compare $sequence $condition & jobs+=($!)
  done
done
for job in "${jobs[@]}"; do wait "$job"; done

[[ -z ${ISAAC_PYTHON:-} ]] || for sequence in kt2 kt3; do
  room=$OUT/$sequence
  fidelity courses "$room"
  fidelity export "$room" "$room/truth.ply" "$room/real.usda"
  drive "$room" "$room/real.usda" "$room/real.json"
  for o in "$room"/*-*/; do
    results=()
    for name in rtabmap_mesh open3d-0.05; do
      fidelity export "$room" "$o$name.ply@floor" "$o$name.usda"
    done
    for name in wf-0.05 open3d-0.05 rtabmap_mesh; do  # one at a time, for the step times
      drive "$room" "$o$name.usda" "$o$name-drives.json"
      results+=("$name=$o$name-drives.json")
    done
    fidelity drives "$room/real.json" "${results[@]}" > "${o}drives.jsonl"
  done
done
tail -n +1 "$OUT"/kt*/*/*.jsonl
