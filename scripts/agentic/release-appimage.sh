#!/usr/bin/env bash
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
#
# Builds OUTDIR/agentic-mujoco-VERSION-x86_64.AppImage in a container from the
# source tarball made by release-source.sh.
#
# Usage: scripts/agentic/release-appimage.sh TARBALL VERSION OUTDIR
set -euo pipefail

if [ $# -ne 3 ]; then
  echo "usage: $0 TARBALL VERSION OUTDIR" >&2
  exit 2
fi
TARBALL="$(realpath "$1")"
VERSION="$2"
mkdir -p "$3"
OUTDIR="$(realpath "$3")"
FOLDER="$(realpath "$(dirname "$0")")/appimage"
docker build --tag agentic-mujoco-appimage "$FOLDER"
docker run --rm -e VERSION="$VERSION" -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
  -v "$TARBALL:/in/src.tar.gz:ro" -v "$FOLDER:/in/appimage:ro" -v "$OUTDIR:/out" \
  agentic-mujoco-appimage /in/appimage/build.sh
ls -l "$OUTDIR/agentic-mujoco-$VERSION-x86_64.AppImage"
