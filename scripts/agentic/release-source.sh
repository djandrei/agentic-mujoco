#!/usr/bin/env bash
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
#
# Makes the source tarball of a release from the commit that is checked out:
#   OUTDIR/agentic-mujoco-VERSION-src.tar.gz
# It holds every tracked file, with the version in agentic/VERSION and the
# commit in agentic/COMMIT, so that a build without git reports both. The same
# commit always gives the same bytes. The libraries that MuJoCo's build
# downloads, at fixed versions, are not in it.
#
# Usage: scripts/agentic/release-source.sh VERSION OUTDIR
set -euo pipefail

if [ $# -ne 2 ]; then
  echo "usage: $0 VERSION OUTDIR" >&2
  exit 2
fi
VERSION="$1"
NAME="agentic-mujoco-$VERSION"
mkdir -p "$2"
OUTDIR="$(realpath "$2")"
cd "$(git -C "$(dirname "$0")" rev-parse --show-toplevel)"
if ! git diff --quiet HEAD --; then
  echo "error: tracked files differ from the commit" >&2
  exit 1
fi

STAGE="$(mktemp -d)"
trap 'rm -rf "$STAGE"' EXIT
git archive --format=tar --prefix="$NAME/" HEAD | tar -x -C "$STAGE"
echo "$VERSION" > "$STAGE/$NAME/agentic/VERSION"
git rev-parse --short=9 HEAD > "$STAGE/$NAME/agentic/COMMIT"
tar -C "$STAGE" --sort=name --mtime="$(git log -1 --format=%cI)" --owner=0 --group=0 \
  --numeric-owner --mode=u+rw,go=rX -cf - "$NAME" | gzip -n -9 > "$OUTDIR/$NAME-src.tar.gz"
ls -l "$OUTDIR/$NAME-src.tar.gz"
