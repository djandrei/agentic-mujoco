#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Pictures through a real client, with no display.

Usage: view_check.py BINARY
"""

import base64
import os
import struct
import sys
import tempfile

from mcp_client import HttpServer, StdioClient

BINARY = os.path.abspath(sys.argv[1])
MODEL = """<mujoco>
  <worldbody>
    <light pos="0 0 3"/>
    <geom type="plane" size="1 1 0.1"/>
    <body name="box" pos="0 0 0.2"><freejoint/>
      <geom type="box" size="0.1 0.1 0.1" rgba="1 0 0 1"/></body>
  </worldbody>
</mujoco>
"""


def picture_size(result):
    content = result["content"][0]
    assert content["type"] == "image" and content["mimeType"] == "image/png"
    data = base64.b64decode(content["data"])
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    return struct.unpack(">II", data[16:24])


def check(client):
    status = client.call("status")
    assert status["captures"], status
    assert status["renderer"]
    client.call("file_write", path="main.xml", content=MODEL)
    assert picture_size(client.raw("view_capture")) == (640, 480)
    client.call("camera_set", view="top")
    client.call("view_options", labels="body")
    assert picture_size(client.raw("view_capture", width=300, height=200)) == (300, 200)
    assert client.call("camera_get")["camera"]["elevation"] == -90


environment = {name: value for name, value in os.environ.items()
               if name not in ("DISPLAY", "WAYLAND_DISPLAY")}
with tempfile.TemporaryDirectory() as project:
    client = StdioClient([BINARY, "--mcp-stdio", "--require-capture", "--project", project],
                         env=environment)
    client.initialize()
    check(client)
    client.close()
    print("ok stdio")
    server = HttpServer(BINARY, "--project", project)
    check(server.client())
    server.stop()
    print("ok http")

    # a computer that cannot draw still does everything else, and says why
    broken = dict(environment, __EGL_VENDOR_LIBRARY_FILENAMES="/nonexistent.json")
    client = StdioClient([BINARY, "--mcp-stdio", "--project", project], env=broken)
    client.initialize()
    status = client.call("status")
    assert not status["captures"] and status["captureProblem"], status
    assert "cannot draw" in str(client.fails("view_capture"))
    assert client.call("model_check")["ok"]
    client.close()
    print("ok without OpenGL")
