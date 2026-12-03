#!/bin/sh
# third_party/index describes the stack's x86-64 build. On another architecture the CI image
# regenerates it from a CMake reference build with mcpp's toolchain (tools/refbuild).
set -eu
apt-get update
apt-get install -y --no-install-recommends pkg-config
rm -rf /var/lib/apt/lists/*
mcpp fetch
tools/refbuild/build.sh
tools/refbuild/gen_mcpp.py
rm -rf "$HOME/.cache/worldforge"
