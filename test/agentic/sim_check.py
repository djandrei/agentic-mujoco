#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Simulation through a real client: run, read, plot, balance, cancel.

Usage: sim_check.py BINARY
"""

import base64
import os
import sys
import tempfile
import time

from mcp_client import HttpServer, StdioClient

BINARY = os.path.abspath(sys.argv[1])
MODEL = """<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <light pos="0 0 3"/>
    <geom type="plane" size="3 3 0.1" pos="0 0 -0.7"/>
    <body name="cart"><joint name="slide" type="slide" axis="1 0 0"/>
      <geom type="box" size="0.1 0.05 0.03" mass="1"/>
      <body name="pole"><joint name="tilt" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 0.6" size="0.01" mass="0.2"
              contype="0" conaffinity="0"/></body></body>
  </worldbody>
  <actuator><motor name="push" joint="slide" gear="20" ctrlrange="-1 1"/></actuator>
</mujoco>
"""


def save_picture(result, name):
    content = result["content"][0]
    assert content["type"] == "image", content
    data = base64.b64decode(content["data"])
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    if folder := os.environ.get("AGENTIC_TEST_PICTURES"):
        with open(os.path.join(folder, name), "wb") as file:
            file.write(data)


def check(client):
    client.call("file_write", path="main.xml", content=MODEL)
    assert "sim_run first" in str(client.fails("sim_state"))
    start = {"joints": {"tilt": 0.087}}
    fallen = client.call("sim_run", durationS=3, start=start)
    assert fallen["joints"]["tilt"]["maxRad"] > 2, fallen
    balance = client.call("controller_balance", savePath="balance.json", replace=True)
    assert balance["unstableWithoutControl"]
    checked = client.call("controller_check", controllersFile="balance.json")
    assert checked["ok"], checked
    push = {"body": "pole", "forceN": [2, 0, 0], "atS": 2, "durationS": 0.1}
    run = client.call("sim_run", durationS=6, start=start, controllersFile="balance.json",
                      pushes=[push], signals=["body:pole.tilt"])
    assert run["stable"] and abs(run["final"]["joints"]["tilt"]["angleRad"]) < 0.01, run
    signals = ["joint:tilt.position", "joint:slide.position", "actuator:push.force"]
    data = client.call("sim_data", signals=signals, maxRows=5)
    assert len(data["timesS"]) == 5 and len(data["signals"]) == 3, data
    csv = client.call("sim_data", signals=signals, csvPath="run.csv", replace=True)
    assert csv["samples"] == 601, csv
    save_picture(client.raw("sim_plot", signals=signals + ["body:pole.tilt"]), "plot.png")
    save_picture(client.raw("view_sequence", timesS=[0, 0.3, 1, 2.1, 2.5, 6]), "sequence.png")
    state = client.call("sim_state", timeS=2.05, bodies=["pole"])
    assert state["bodies"]["pole"], state

    # a cancelled run ends soon and keeps what it had
    started = time.time()
    client.cancel_after(0.5, "sim_run", durationS=20000)
    assert client.call("sim_state")["timeS"] > 0
    assert time.time() - started < 5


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
