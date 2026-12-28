#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Checking and describing models through a real client, over stdio and HTTP.

Usage: model_check.py BINARY
"""

import os
import sys
import tempfile

from mcp_client import HttpServer, StdioClient

BINARY = os.path.abspath(sys.argv[1])
MODEL = """<mujoco>
  <worldbody>
    <body name="arm">
      <joint name="shoulder" axis="0 1 0" damping="1"/>
      <geom name="link" type="capsule" fromto="0 0 0 0.3 0 0" size="0.02"/>
    </body>
  </worldbody>
</mujoco>
"""


def check(client, root):
    secret = os.path.join(root, "secret.xml")
    with open(secret, "w") as file:
        file.write(MODEL)
    client.call("file_write", path="main.xml", content=MODEL)
    assert client.call("model_check")["ok"]
    assert client.call("model_tree")["bodies"][1]["name"] == "arm"
    assert client.call("model_element", type="geom", name="link")["source"] == "main.xml:5"
    assert client.call("geometry_info")["massKg"] > 0

    client.call("file_write", path="main.xml", content=MODEL.replace("damping", "dampin"))
    result = client.call("model_check")
    assert not result["ok"] and result["errors"][0]["line"] == 4, result

    client.call("file_write", path="main.xml",
                content='<mujoco><include file="../secret.xml"/></mujoco>')
    result = client.call("model_check")
    assert not result["ok"] and "outside the project" in result["errors"][0]["text"]
    assert result["files"] == ["main.xml"]


with tempfile.TemporaryDirectory() as root:
    project = os.path.join(root, "project")
    os.mkdir(project)
    client = StdioClient([BINARY, "--mcp-stdio", "--project", project])
    client.initialize()
    check(client, root)
    client.close()
    print("ok stdio")
    server = HttpServer(BINARY, "--project", project)
    check(server.client(), root)
    server.stop()
    print("ok http")
