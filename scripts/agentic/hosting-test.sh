#!/usr/bin/env bash
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
#
# The hosting test (rule H-16 of the Jigwork hosting contract): runs an AppImage
# in a container with the limits of a pod. No network, a read-only system, an
# ordinary user without capabilities, one processor, 2 GB of memory and 256
# processes. The tests bring their own servers, for downloads too.
#
# With RUNSC=/path/to/runsc the container runs under gVisor, without a change to
# Docker's settings, but also without the limits of processor, memory and processes.
#
# Usage: scripts/agentic/hosting-test.sh APPIMAGE
set -euo pipefail

if [ $# -ne 1 ]; then
  echo "usage: $0 APPIMAGE" >&2
  exit 2
fi
APPIMAGE="$(realpath "$1")"
SOURCE="$(realpath "$(dirname "$0")/../..")"
IMAGE=agentic-mujoco-hosting
WORK="$(mktemp -d)"
trap 'chmod -R u+w "$WORK"; rm -rf "$WORK"' EXIT
(cd "$WORK" && "$APPIMAGE" --appimage-extract > /dev/null)
chmod -R a+rX "$WORK"

docker build --quiet --tag "$IMAGE" - > /dev/null << 'IMAGE_END'
FROM ubuntu:22.04
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates libegl-mesa0 \
    libegl1 libgl1 libgl1-mesa-dri libopengl0 openssl python3 && rm -rf /var/lib/apt/lists/*
IMAGE_END

TESTS='set -e; export HOME=/nonexistent PYTHONDONTWRITEBYTECODE=1 XDG_CACHE_HOME=/tmp/cache
for test in launch project view sim library hosting; do
  echo "== $test"; python3 /src/test/agentic/${test}_check.py /app/AppRun; done'

if [ -z "${RUNSC:-}" ]; then
  docker run --rm --network=none --read-only --tmpfs /tmp:rw,mode=1777,size=512m \
    --user 10001:10001 --cap-drop=ALL --security-opt=no-new-privileges \
    --cpus=1 --memory=2g --pids-limit=256 \
    -v "$WORK/squashfs-root:/app:ro" -v "$SOURCE:/src:ro" "$IMAGE" bash -c "$TESTS"
else
  mkdir -p "$WORK/bundle/rootfs"
  container="$(docker create "$IMAGE")"
  docker export "$container" | tar -x -C "$WORK/bundle/rootfs" --exclude='dev/*'
  docker rm "$container" > /dev/null
  # Docker adds this file when a container starts
  echo "127.0.0.1 localhost" > "$WORK/bundle/rootfs/etc/hosts"
  mkdir -p "$WORK/bundle/rootfs/app" "$WORK/bundle/rootfs/src"
  # no user mapping but the caller's own, so the user is 0 inside
  TESTS="$TESTS" APP="$WORK/squashfs-root" SOURCE="$SOURCE" python3 - > "$WORK/bundle/config.json" << 'CONFIG_END'
import json
import os

mount = lambda to, kind, source, *options: {
    "destination": to, "type": kind, "source": source, "options": list(options)}
print(json.dumps({
    "ociVersion": "1.0.0",
    "process": {
        "user": {"uid": 0, "gid": 0}, "cwd": "/", "noNewPrivileges": True,
        "args": ["bash", "-c", os.environ["TESTS"]],
        "env": ["PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"],
        "capabilities": {}},
    "root": {"path": "rootfs", "readonly": True},
    "mounts": [
        mount("/proc", "proc", "proc"), mount("/dev", "tmpfs", "tmpfs"),
        mount("/tmp", "tmpfs", "tmpfs", "mode=1777", "size=512m"),
        mount("/app", "bind", os.environ["APP"], "ro"),
        mount("/src", "bind", os.environ["SOURCE"], "ro")],
    "linux": {"namespaces": [{"type": kind} for kind in ("pid", "ipc", "uts", "mount", "network")]},
}))
CONFIG_END
  # an ordinary user may not set up the limits of processor and memory
  "$RUNSC" --rootless --ignore-cgroups --network=none --root "$WORK/state" run --bundle "$WORK/bundle" "hosting-$$"
fi
echo "hosting test OK"
