#!/usr/bin/env bash
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
#
# Checks that a source tarball builds by itself, without git, reports the
# version, and passes the fork's tests.
#
# Usage: scripts/agentic/release-test-source.sh TARBALL VERSION WORKDIR
set -euo pipefail

if [ $# -ne 3 ]; then
  echo "usage: $0 TARBALL VERSION WORKDIR" >&2
  exit 2
fi
TARBALL="$(realpath "$1")"
VERSION="$2"
mkdir -p "$3"
cd "$3"
tar -xzf "$TARBALL"
cd "agentic-mujoco-$VERSION"
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF -DMUJOCO_BUILD_EXAMPLES=OFF \
  -DMUJOCO_BUILD_SIMULATE=OFF -DMUJOCO_BUILD_STUDIO=OFF -DMUJOCO_BUILD_AGENTIC=ON
cmake --build build --target agentic_mujoco agentic_tests
REPORTED="$(build/bin/agentic-mujoco --version)"
echo "$REPORTED"
[[ "$REPORTED" == *"$VERSION"* ]] || { echo "error: not version $VERSION" >&2; exit 1; }
ctest --test-dir build -R '^agentic' --output-on-failure --parallel "${JOBS:-4}"
echo "source tarball OK"
