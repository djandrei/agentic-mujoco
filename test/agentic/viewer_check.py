#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""The viewer under a virtual display: everything works as without a window, and
nothing that the person does reaches the agent.

Usage: viewer_check.py BINARY
"""

import base64
import os
import subprocess
import sys
import tempfile

from mcp_client import HttpServer
from xvfb import virtual_display

BINARY = os.path.abspath(sys.argv[1])
HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = """<mujoco>
  <worldbody>
    <light pos="0 0 3"/>
    <geom type="plane" size="1 1 0.1"/>
    <body name="arm" pos="0 0 0.3"><joint name="hinge" axis="0 1 0" damping="0.01"/>
      <geom type="box" size="0.02 0.02 0.1" pos="0 0 -0.1" rgba="1 0.4 0 1"/></body>
  </worldbody>
</mujoco>
"""


class Viewer:
    """The running viewer, the agent's client and the person's hands."""

    def __init__(self, project, env):
        self.server = HttpServer(BINARY, "--project", project, headless=False, env=env)
        self.client = self.server.client()

    def state(self, *events):
        return self.client.call("viewer_state", input=list(events))

    def click(self, label):
        x, y, width, height = self.state()["buttons"][label]
        return self.state({"move": [x + width / 2, y + height / 2]}, {"down": 0}, {"up": 0})

    def drag(self, start, end, button=0):
        return self.state({"move": start}, {"down": button}, {"move": end}, {"up": button})

    def save_screenshot(self, name):
        if folder := os.environ.get("AGENTIC_TEST_PICTURES"):
            result = self.client.raw("viewer_state", screenshot=True)
            with open(os.path.join(folder, name), "wb") as file:
                file.write(base64.b64decode(result["content"][-1]["data"]))


def picture(client, **arguments):
    return client.raw("view_capture", **arguments)["content"][0]["data"]


def check_view(viewer):
    """The person's camera is their own."""
    client = viewer.client
    assert client.call("status")["mode"] == "viewer"
    state = viewer.state()
    assert state["file"] == "main.xml" and state["ownCamera"] is None, state
    before, camera = picture(client), client.call("camera_get")
    viewer.save_screenshot("viewer-agent.png")
    state = viewer.drag([500, 300], [700, 350])
    assert state["ownCamera"], state
    turned = state["ownCamera"]
    assert viewer.state({"wheel": 3})["ownCamera"]["distance"] < turned["distance"]
    viewer.save_screenshot("viewer-own.png")
    assert picture(client) == before, "the person's camera changed the agent's picture"
    assert client.call("camera_get") == camera
    assert viewer.click("Agent's view")["ownCamera"] is None
    viewer.drag([500, 300], [600, 300], button=1)
    client.call("camera_set", azimuth=90)
    assert viewer.state()["ownCamera"] is None, "the agent's next camera wins"


with virtual_display() as env:
    env["AGENTIC_TEST_HOOKS"] = "1"
    with tempfile.TemporaryDirectory() as project:
        viewer = Viewer(project, env)
        assert viewer.state()["file"] is None
        viewer.client.call("file_write", path="main.xml", content=MODEL)
        viewer.client.call("model_check")
        assert viewer.state()["file"] == "main.xml"
        viewer.server.stop()
        print("ok empty project")

    with tempfile.TemporaryDirectory() as project:
        with open(os.path.join(project, "main.xml"), "w") as file:
            file.write(MODEL)
        viewer = Viewer(project, env)
        check_view(viewer)
        code, seconds = viewer.server.stop()
        assert code == 0 and seconds < 5, (code, seconds, viewer.server.stderr())
        print("ok view")

    # the other checks, with a window
    env["AGENTIC_TEST_VIEWER"] = "1"
    del env["AGENTIC_TEST_HOOKS"]
    for name in ("project", "model", "view", "edit", "sim"):
        subprocess.run([sys.executable, os.path.join(HERE, name + "_check.py"), BINARY], env=env,
                       check=True, timeout=300)
    print("ok same as without a window")
