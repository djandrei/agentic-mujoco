#!/usr/bin/env bash
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
#
# Runs in the build image, started by release-appimage.sh: /in/src.tar.gz is
# the source, /in/appimage this folder, /out the output folder.
set -euo pipefail

mkdir -p /tmp/work && cd /tmp/work
tar -xzf /in/src.tar.gz
SRC="$PWD/agentic-mujoco-$VERSION"
# OpenSSL is built in, because newer systems have another version of it
cmake -S "$SRC" -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF -DMUJOCO_BUILD_EXAMPLES=OFF \
  -DMUJOCO_BUILD_SIMULATE=OFF -DMUJOCO_BUILD_STUDIO=OFF -DMUJOCO_BUILD_TESTS=OFF \
  -DMUJOCO_TEST_PYTHON_UTIL=OFF -DMUJOCO_BUILD_AGENTIC=ON -DOPENSSL_USE_STATIC_LIBS=ON
cmake --build build --target agentic_mujoco

mkdir -p AppDir/usr/bin AppDir/usr/lib AppDir/usr/share/agentic-mujoco
cp build/bin/agentic-mujoco AppDir/usr/bin/
cp -L build/lib/libmujoco.so.* AppDir/usr/lib/
strip AppDir/usr/bin/agentic-mujoco AppDir/usr/lib/*
patchelf --set-rpath '$ORIGIN/../lib' AppDir/usr/bin/agentic-mujoco
cp "$SRC/LICENSE" "$SRC/agentic/hosts.json" AppDir/usr/share/agentic-mujoco/
# licences of the libraries in the program
mkdir AppDir/usr/share/agentic-mujoco/licenses
for folder in build/_deps/*-src; do
  name="$(basename "$folder" -src)"
  find "$folder" -maxdepth 1 -type f \( -iname 'license*' -o -iname 'copying*' \) \
    -exec cp {} "AppDir/usr/share/agentic-mujoco/licenses/$name.txt" \;
done
cp /usr/share/doc/libssl-dev/copyright AppDir/usr/share/agentic-mujoco/licenses/openssl.txt
cp /usr/share/doc/libboost-dev/copyright AppDir/usr/share/agentic-mujoco/licenses/boost.txt
install -m 755 /in/appimage/AppRun AppDir/
cp /in/appimage/agentic-mujoco.desktop /in/appimage/agentic-mujoco.svg AppDir/

# what it was built with (hosting rule H-15)
{
  echo "agentic-mujoco $VERSION, commit $(cat "$SRC/agentic/COMMIT")"
  echo "compiler: $("$CXX" --version | head -1)"
  echo "OpenSSL: $(openssl version 2>/dev/null || dpkg-query -W -f '${Version}' libssl-dev)"
  echo "pictures: OpenGL through EGL of the system, without a display"
  echo "needs glibc $(objdump -T AppDir/usr/bin/* AppDir/usr/lib/* | grep -oE 'GLIBC_[0-9.]+' | sort -uV | tail -1)"
} | tee AppDir/usr/share/agentic-mujoco/BUILD-INFO.txt

mksquashfs AppDir image.squashfs -root-owned -noappend -comp zstd -quiet \
  -mkfs-time "$(stat -c %Y "$SRC/agentic/VERSION")" -all-time "$(stat -c %Y "$SRC/agentic/VERSION")"
OUT="/out/agentic-mujoco-$VERSION-x86_64.AppImage"
cat /runtime image.squashfs > "$OUT"
chmod 755 "$OUT"
chown "$HOST_UID:$HOST_GID" "$OUT"
