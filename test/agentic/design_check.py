#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Designs a small arm with the design checks: its motor, reach, clearance and base.

    design_check.py PROGRAM
"""

import math
import sys
import tempfile

from mcp_client import HttpServer, StdioClient

BINARY = sys.argv[1]
MODEL = """<mujoco>
  <compiler angle="radian"/>
  <worldbody>
    <light pos="0 0 3"/>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="base" pos="0 0 0.05"><freejoint/>
      <geom type="box" size="0.1 0.1 0.05" mass="3"/>
      <body name="arm" pos="0 0 0.1">
        <joint name="shoulder" axis="0 -1 0" range="-0.2 1.5" damping="0.1"/>
        <geom type="capsule" fromto="0.03 0 0 0.3 0 0" size="0.02" mass="0.3"/>
        <site name="tip" pos="0.3 0 0"/>
      </body>
    </body>
    <geom name="shelf" type="box" size="0.1 0.1 0.01" pos="0.25 0 0.5"/>
  </worldbody>
  <!-- the gear is still to be chosen -->
  <actuator><motor name="lift" joint="shoulder" gear="1" ctrlrange="-1 1"/></actuator>
</mujoco>
"""


def check(client):
    client.call("file_write", path="main.xml", content=MODEL)
    payload = {"massKg": 0.5, "site": "tip"}
    weak = client.call("check_torque", payload=payload)
    needed = weak["joints"][0]["neededNm"]
    assert abs(needed - 9.81 * (0.3 * 0.165 + 0.5 * 0.3)) < 1e-3 and not weak["ok"], weak

    sweep = client.call("design_sweep", vary=[{"target": "actuator:lift", "attribute": "gear",
                                               "values": [1, 2, 3, 4]}],
                        measure={"signal": "joint:shoulder.position", "of": "max"}, goal="max",
                        durationS=0.3, controllers=[{"type": "constant", "actuator": "lift",
                                                     "value": 1}])
    assert sweep["best"]["values"] == [4] and "at the end" in sweep["note"], sweep
    assert client.call("file_read", path="main.xml")["content"] == MODEL
    client.call("model_set", edits=[{"target": "actuator:lift", "set": {"gear": 4}}])
    assert client.call("check_torque", payload=payload, anyPose=True)["ok"]

    reach = client.call("check_reach", site="tip", targets=[[0.3, 0, 0.15], [0.3, 0, 0.4]])
    assert [t["reachable"] for t in reach["targets"]] == [True, False], reach
    clearance = client.call("check_clearance", a=["arm"], ranges=[{"joint": "shoulder"}],
                            minimumM=0.06)
    # from the shoulder to the shelf's corner, less the arm's length and radius
    gap = math.hypot(0.15, 0.34) - 0.32
    assert abs(clearance["distanceM"] - gap) < 1e-4 and not clearance["ok"], clearance
    standing = client.call("check_stability", minimumTipDeg=10)
    assert standing["ok"] and standing["body"] == "base", standing
    for reply in (weak, sweep, reach, clearance, standing):
        assert reply["assumptions"], reply


with tempfile.TemporaryDirectory() as project:
    client = StdioClient([BINARY, "--mcp-stdio", "--project", project])
    client.initialize()
    check(client)
    client.close()
    print("ok stdio")
with tempfile.TemporaryDirectory() as project:
    server = HttpServer(BINARY, "--project", project)
    check(server.client())
    server.stop()
    print("ok http")
