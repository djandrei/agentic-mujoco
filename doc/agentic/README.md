# Agentic-MuJoCo

Agentic-MuJoCo is a fork of [MuJoCo](https://mujoco.org) with a built-in
[Model Context Protocol](https://modelcontextprotocol.io) (MCP) server, so that
AI agents can design, simulate and check robots and mechanisms.

- [Connecting an agent](client-setup.md)
- [All tools](tools.md)
- [Security and hosting](hosting.md)
- [How the fork follows upstream MuJoCo](upstream-merge.md)

## Install

Releases have an AppImage for x86_64 Linux with glibc 2.35 or newer (Ubuntu
22.04, Fedora 36, Debian 12). Make it executable and run it. Without FUSE, as in
most containers, set `APPIMAGE_EXTRACT_AND_RUN=1`. There is no build for Windows
or macOS.

## Build

Needs CMake, a C++20 compiler, Python 3.8 or newer, OpenSSL 3, Boost (headers,
1.74 or newer), and the development files of X11 and Wayland. On Ubuntu:

```bash
sudo apt install cmake ninja-build g++ python3 pkg-config libboost-dev libssl-dev \
  libgl-dev libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev \
  libwayland-dev libxkbcommon-dev
```

```bash
cmake -S . -B build/agentic -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF -DMUJOCO_BUILD_EXAMPLES=OFF \
  -DMUJOCO_BUILD_SIMULATE=OFF -DMUJOCO_BUILD_AGENTIC=ON
cmake --build build/agentic --target agentic_mujoco agentic_tests
ctest --test-dir build/agentic -R '^agentic' --output-on-failure
```

`agentic/testing/Fuzz_test.cc` runs for a second per test; set
`AGENTIC_FUZZ_SECONDS` and `AGENTIC_FUZZ_SEED` for more.

## Acceptance designs

`acceptance/` holds four designs that agents made with nothing but this server's
tools: an arm, a gripper, a balancing robot, and a CAD bracket on a UR5e. Each has
its request. `acceptance/verify.py` measures them again with DeepMind's own MuJoCo.

## Release

1. Merge upstream if it moved, as `upstream-merge.md` says.
2. Write the notes, `releases/agentic-YYYY.MM.N.md`, and commit them.
3. Try it: *Actions > Agentic release > Run workflow* builds and tests everything
   and publishes nothing. The same locally: `scripts/agentic/release-source.sh`,
   `release-test-source.sh`, `release-appimage.sh`, `release-test-appimage.sh`
   and `hosting-test.sh`.
4. Tag the commit on `agentic` and push the tag. The workflow then publishes the
   source tarball, the AppImage and `SHA256SUMS`.

## Origin of the code

The MCP protocol, transport, project and file code comes from
[agentic-openscad](https://github.com/djandrei/agentic-openscad). Its only
author released it here under the Apache License 2.0. Nothing written by the
OpenSCAD project is included.
