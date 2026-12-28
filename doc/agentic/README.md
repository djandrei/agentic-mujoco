# Agentic-MuJoCo

Agentic-MuJoCo is a fork of [MuJoCo](https://mujoco.org) with a built-in
[Model Context Protocol](https://modelcontextprotocol.io) (MCP) server, so that
AI agents can design, simulate and check robots and mechanisms.

It is under construction. `upstream-merge.md` explains how the fork follows
upstream MuJoCo.

## Build

Needs CMake, a C++20 compiler, Boost (headers, 1.74 or newer) and OpenSSL.

```bash
cmake -S . -B build/agentic -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF -DMUJOCO_BUILD_EXAMPLES=OFF \
  -DMUJOCO_BUILD_SIMULATE=OFF -DMUJOCO_BUILD_AGENTIC=ON
cmake --build build/agentic --target agentic_mujoco agentic_tests
ctest --test-dir build/agentic -R '^agentic' --output-on-failure
```

## Origin of the code

The MCP protocol, transport, project and file code comes from
[agentic-openscad](https://github.com/djandrei/agentic-openscad). Its only
author released it here under the Apache License 2.0. Nothing written by the
OpenSCAD project is included.
