#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Editing models, CAD meshes, URDF and export through a real client.

Usage: edit_check.py BINARY
"""

import os
import shutil
import sys
import tempfile

from mcp_client import HttpServer, StdioClient

BINARY = os.path.abspath(sys.argv[1])
DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
MODEL = """<mujoco>
  <!-- a CAD part on a hinge -->
  <asset><mesh name="bracket" file="bracket.stl" inertia="exact"/></asset>
  <worldbody>
    <body name="arm"><joint name="hinge" axis="0 1 0" damping="0.1"/>
      <geom name="part" type="mesh" mesh="bracket"/></body>
  </worldbody>
</mujoco>
"""
URDF = """<robot name="r"><link name="a"/><link name="b">
<inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
<visual><geometry><mesh filename="package://r/bracket.stl" scale=".001 .001 .001"/></geometry></visual>
</link><joint name="j" type="continuous"><parent link="a"/><child link="b"/></joint></robot>
"""


def close(a, b, tolerance=0.01):
    return abs(a - b) <= tolerance * abs(b)


def check(client, project):
    shutil.copy(os.path.join(DATA, "freecad_bracket.stl"), os.path.join(project, "bracket.stl"))
    # exported by FreeCAD in millimetres; its solid has a volume of 16748.7 mm3
    info = client.call("mesh_info", path="bracket.stl")
    assert info["likelyUnit"] == "millimetre" and info["closed"], info
    assert close(info["volume"], 16748.7), info
    assert info["bounds"]["size"] == [60, 40, 30], info

    client.call("file_write", path="main.xml", content=MODEL)
    warnings = client.call("model_check")["warnings"]
    assert "mesh-units" in [w.get("code") for w in warnings], warnings
    result = client.call("model_set", edits=[
        {"target": "mesh:bracket", "set": {"scale": info["suggestedScale"]}},
        {"target": "geom:part", "set": {"density": 2700}}])
    assert close(result["totalMassKg"]["after"], 16748.7e-9 * 2700), result
    assert client.call("model_check")["warnings"] == []
    text = client.call("file_read", path="main.xml")["content"]
    expected = MODEL.replace('inertia="exact"', 'inertia="exact" scale="0.001 0.001 0.001"')
    expected = expected.replace('mesh="bracket"/>', 'mesh="bracket" density="2700"/>')
    assert text == expected, text

    client.call("file_write", path="r.urdf", content=URDF)
    client.call("urdf_import", path="r.urdf", output="robot/r.xml", replace=True)
    assert client.call("model_check", file="robot/r.xml")["ok"]
    for form, name in (("mjcf", "flat.xml"), ("mjb", "m.mjb"), ("masses", "m.csv")):
        client.call("export", format=form, path=name, replace=True)
        assert os.path.getsize(os.path.join(project, name)) > 100


with tempfile.TemporaryDirectory() as project:
    client = StdioClient([BINARY, "--mcp-stdio", "--project", project])
    client.initialize()
    check(client, project)
    client.close()
    print("ok stdio")
    server = HttpServer(BINARY, "--project", project)
    check(server.client(), project)
    server.stop()
    print("ok http")
