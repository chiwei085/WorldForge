#!/bin/sh
# Runs the artifacts of tools/package.sh inside other distributions' containers (needs docker):
# old and new glibc, musl, rolling releases. Each must start, parse its command line, and reach
# the RTAB-Map/SQLite code. usage: tools/smoke.sh [dist] [image...]
set -eu
dist=$(cd "${1:-dist}" && pwd)
[ $# -gt 0 ] && shift
[ $# -gt 0 ] || set -- centos:7 rockylinux:8 debian:11 ubuntu:20.04 ubuntu:22.04 ubuntu:24.04 fedora:latest \
    opensuse/leap:15 alpine:3.20 $([ "$(uname -m)" != x86_64 ] || echo archlinux:latest)  # Arch publishes x86-64 only

(cd "$dist" && sha256sum -c wf-*-linux-"$(uname -m)".sha256)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
tar -xzf "$dist"/wf-*-linux-"$(uname -m)".tar.gz -C "$work"
cp "$dist"/wf-*-linux-"$(uname -m)" "$work/wf-single"
chmod +x "$work/wf-single"
mv "$work"/wf-*/ "$work/wf-tree"

for image in "$@"; do
    for wf in /work/wf-single /work/wf-tree/wf; do
        echo "== $image $wf"
        docker run --rm -v "$work:/work:ro" "$image" sh -euc '
            wf=$1
            "$wf" --help | grep -q reconstruct
            touch /tmp/empty.db
            # an empty database must be opened, found wanting, and refused: exit 1 with a message
            status=0
            "$wf" inspect /tmp/empty.db 2>/tmp/err || status=$?
            [ "$status" = 1 ] && grep -q "^wf:" /tmp/err || { echo "exit $status"; cat /tmp/err; exit 1; }
        ' sh "$wf"
    done
done
echo "ok: $# distributions"
