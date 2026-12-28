#!/usr/bin/env bash
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
#
# Tests an AppImage on this system: its version, and all end-to-end tests that
# need nothing but Python, Xvfb and openssl. Works without FUSE.
#
# Usage: scripts/agentic/release-test-appimage.sh APPIMAGE VERSION
set -euo pipefail

if [ $# -ne 2 ]; then
  echo "usage: $0 APPIMAGE VERSION" >&2
  exit 2
fi
APPIMAGE="$(realpath "$1")"
VERSION="$2"
TESTS="$(realpath "$(dirname "$0")/../../test/agentic")"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
export PYTHONDONTWRITEBYTECODE=1 LIBGL_ALWAYS_SOFTWARE=1

REPORTED="$(APPIMAGE_EXTRACT_AND_RUN=1 "$APPIMAGE" --version)"
echo "$REPORTED"
[[ "$REPORTED" == *"$VERSION"* ]] || { echo "error: not version $VERSION" >&2; exit 1; }
# unpacked once, because the tests start the program often
(cd "$WORK" && "$APPIMAGE" --appimage-extract > /dev/null)
cat "$WORK/squashfs-root/usr/share/agentic-mujoco/BUILD-INFO.txt"
for test in launch project model view edit sim design library docs hosting viewer; do
  echo "== $test"
  python3 "$TESTS/${test}_check.py" "$WORK/squashfs-root/AppRun"
done
echo "AppImage OK"
