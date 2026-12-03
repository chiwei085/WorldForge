#!/bin/sh
# Release artifacts for this machine's architecture, into the directory given (default: dist):
#   wf-<version>-linux-<arch>          one executable; unpacks itself into ~/.cache on first run
#   wf-<version>-linux-<arch>.tar.gz   the same program as a directory with a ./wf launcher
#   wf-<version>-linux-<arch>.sha256   their checksums
# Both carry their own C runtime, so they run on any Linux distribution of that architecture.
set -eu
cd "$(dirname "$0")/.."
out=${1:-dist}
version=$(sed -n 's/^version *= *"\(.*\)"/\1/p' mcpp.toml | head -n 1)
name=wf-$version-linux-$(uname -m)

mkdir -p "$out"
out=$(cd "$out" && pwd)
mcpp pack --mode self-contained --pkg-format tar -o "$out/$name.tar.gz"
mcpp pack --mode self-contained --pkg-format single-file -o "$out/$name"
(cd "$out" && sha256sum "$name" "$name.tar.gz" > "$name.sha256")
ls -l "$out"
