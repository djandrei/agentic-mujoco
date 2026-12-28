# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
#
# Builds the AppImage. An old system, so that the program runs on newer ones.
FROM ubuntu:22.04
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ca-certificates cmake curl g++-12 gcc-12 git libboost-dev libssl-dev ninja-build patchelf pkg-config \
    python3 squashfs-tools xz-utils \
    libgl-dev libwayland-dev libx11-dev libxcursor-dev libxi-dev libxinerama-dev \
    libxkbcommon-dev libxrandr-dev wayland-protocols \
  && rm -rf /var/lib/apt/lists/*
# the first part of every AppImage, which mounts or unpacks the rest
RUN curl -fsSL -o /runtime https://github.com/AppImage/type2-runtime/releases/download/20251108/runtime-x86_64 \
  && echo "2fca8b443c92510f1483a883f60061ad09b46b978b2631c807cd873a47ec260d  /runtime" | sha256sum -c
ENV CC=gcc-12 CXX=g++-12
