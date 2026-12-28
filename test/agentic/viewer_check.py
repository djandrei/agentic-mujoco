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
import time

from mcp_client import HttpClient, HttpServer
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
        x, y, width, height = self.state()["places"][label]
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
    state = viewer.drag([500, 200], [700, 250])
    assert state["ownCamera"], state
    turned = state["ownCamera"]
    assert viewer.state({"wheel": 3})["ownCamera"]["distance"] < turned["distance"]
    viewer.save_screenshot("viewer-own.png")
    assert picture(client) == before, "the person's camera changed the agent's picture"
    assert client.call("camera_get") == camera
    assert viewer.click("Agent's view")["ownCamera"] is None
    viewer.drag([500, 200], [600, 200], button=1)
    client.call("camera_set", azimuth=90)
    assert viewer.state()["ownCamera"] is None, "the agent's next camera wins"


def check_following(viewer):
    """Every event reaches its panel; a paused agent can do nothing."""
    client = viewer.client
    client.call("file_write", path="main.xml", content=MODEL.replace("0.3", "0.4"))
    client.fails("model_element", type="joint", name="nothing")
    client.call("file_write", path="bad.xml", content="<mujoco><worldbody><geom/></worldbody></mujoco>")
    client.call("model_check", file="bad.xml")
    state = viewer.state()
    calls = [(call["tool"], bool(call["error"])) for call in state["calls"][-4:]]
    assert calls == [("file_write", False), ("model_element", True), ("file_write", False),
                     ("model_check", False)], calls
    change = state["changes"][-2]
    assert "0.3" in change["removed"][0] and "0.4" in change["added"][0], change
    assert any(message["file"] == "bad.xml" and message["severity"] == "error"
               for message in state["messages"]), state["messages"]
    assert state["file"] == "main.xml", "a model that fails leaves the last one on screen"
    viewer.save_screenshot("viewer-panels.png")

    assert viewer.click("Pause agent")["paused"]
    problem = client.fails("file_write", path="main.xml", content="lost")
    assert "paused" in str(problem), problem
    client.call("status")
    assert not viewer.click("Resume agent")["paused"]
    assert "lost" not in client.call("file_read", path="main.xml")["content"]


def check_choosing(viewer):
    """Looking at files and parts is the person's own business."""
    client = viewer.client
    client.call("file_write", path="notes.txt", content="one\ntwo\nthree\n")
    client.call("file_write", path="notes.txt", edits=[{"old": "two", "new": "2"}])
    state = viewer.state()
    assert state["source"]["path"] == "notes.txt" and state["source"]["marked"] == [2, 2], state
    for path in ("a/b/deep.txt", "a/near.txt", "libraries/arm/arm.xml", "zoo/last.txt"):
        client.call("file_write", path=path, content="x")
    places = viewer.state()["places"]
    assert {"file:a/b/deep.txt", "file:a/near.txt", "file:zoo/last.txt"} <= set(places), places
    assert "file:libraries/arm/arm.xml" not in places, "libraries start folded"
    status, before = client.call("status"), picture(client)
    changes = client.call("changes_get")
    state = viewer.click("file:main.xml")
    assert state["source"]["path"] == "main.xml" and state["source"]["lines"] > 5, state["source"]
    state = viewer.click("joint:hinge")
    assert state["selection"]["properties"]["properties"]["damping"] == 0.01, state["selection"]
    viewer.save_screenshot("viewer-selection.png")
    viewer.click("Show source")
    x, y, width, height = state["places"]["view"]
    middle = {"move": [x + width / 2, y + height / 2]}
    state = viewer.state({"move": [x + 5, y + 5]}, {"down": 0}, {"up": 0})
    assert state["selection"] is None, state["selection"]
    state = viewer.state(middle, {"down": 0}, {"up": 0})
    assert state["selection"]["name"] == "arm", state["selection"]
    assert client.call("status") == status and picture(client) == before
    assert client.call("changes_get") == changes


def check_runs(viewer):
    """A run is shown while it computes, then replayed; the agent notices nothing."""
    client = viewer.client
    client.call("sim_run", durationS=4, start={"joints": {"hinge": 1}})
    first = viewer.state()["playback"]
    assert first["playing"] and round(first["endS"], 6) == 4, first
    time.sleep(0.5)
    second = viewer.state()["playback"]
    assert 0.4 < second["timeS"] - first["timeS"] < 1.5, (first, second)

    last, before = client.call("sim_state"), picture(client)
    x, y, width, height = viewer.state()["places"]["time"]
    row = y + height / 2
    state = viewer.drag([x + width / 4, row], [x + width / 2, row])
    playback = state["playback"]
    assert not playback["playing"] and 1.8 < playback["timeS"] < 2.2, playback
    assert abs(playback["shownTimeS"] - playback["timeS"]) < 0.02, playback
    assert viewer.click("Contacts") and viewer.click("Forces")
    assert client.call("sim_state") == last and picture(client) == before
    for _ in range(100):
        state = viewer.state()
        if state["plot"][0]["points"] == 401:  # all are read
            break
    else:
        raise AssertionError("the plot is never finished")
    assert state["plot"][0]["signal"] == "joint:hinge.position", state["plot"]
    viewer.click("tab:Values")
    viewer.click("tab:Plots")
    x, y, width, height = viewer.state()["places"]["plot"]
    state = viewer.drag([x + width / 8, y + 9], [x + width / 4, y + 9])
    assert 0.8 < state["playback"]["timeS"] < 1.2, state["playback"]
    # the view, the values and the plot all show the same moment as the agent's sim_state
    moment = client.call("sim_state", timeS=state["playback"]["timeS"])
    angle = moment["joints"]["hinge"]["angleRad"]
    assert abs(state["qpos"][0] - angle) < 1e-5, (state["qpos"], angle)
    assert abs(state["plot"][0]["now"] - angle) < 1e-5, (state["plot"], angle)
    viewer.save_screenshot("viewer-run.png")
    viewer.click("Play")
    assert viewer.state()["playback"]["playing"]

    # a long run gives the window its turns, and can be cancelled
    turns, started = viewer.state()["liveTurns"], time.time()
    client.cancel_after(1.5, "sim_run", durationS=30000)
    assert time.time() - started < 4
    turns = viewer.state()["liveTurns"] - turns
    assert turns > 5, turns
    client.call("file_write", path="main.xml", content=MODEL)
    client.call("model_check")
    assert viewer.state()["playback"] is None, "a new model ends the replay"


def check_panels(viewer):
    """Panels close and come back; hidden ones say when there is news."""
    client = viewer.client
    viewer.click("tab:Messages")
    assert viewer.state()["panels"]["Messages"]["visible"]
    state = viewer.click("Messages")
    assert not state["panels"]["Messages"]["open"], state["panels"]
    view = viewer.state()["places"]["view"]
    client.call("model_check", file="bad.xml")
    assert viewer.state()["panels"]["Messages"]["dot"] == "error"
    viewer.save_screenshot("viewer-dot.png")
    state = viewer.state({"key": "F11"})
    assert state["viewOnly"] and not any(p["visible"] for p in state["panels"].values()), state
    assert viewer.state()["places"]["view"][2] == state["window"][0], "the view fills the window"
    state = viewer.state({"key": "F11"}, {"move": [700, 100]})
    assert state["places"]["view"] == view and not state["panels"]["Messages"]["open"], state
    state = viewer.click("Messages")
    assert state["panels"]["Messages"] == {"open": True, "visible": True, "dot": ""}, state


def check_tokens(viewer):
    """Tokens can be added and revoked, for this session only."""
    server = viewer.server
    viewer.click("Tokens...")
    viewer.click("token label")
    viewer.state({"text": "second"})
    viewer.click("Add")
    second = viewer.click("Copy token")["clipboard"]
    assert len(second) == 32 and second != server.token, second
    command = viewer.click("Copy claude mcp add")["clipboard"]
    assert command == (f"claude mcp add --transport http mujoco {server.url} "
                       f"--header \"Authorization: Bearer {second}\""), command
    other = HttpClient(server.url, second)
    other.initialize()
    other.call("status")
    viewer.save_screenshot("viewer-tokens.png")
    viewer.click("Delete")
    viewer.click("Delete token")
    status, _, _ = other.post({"jsonrpc": "2.0", "id": 1, "method": "ping"})
    assert status == 401, status
    viewer.client.call("status")
    viewer.click("Tokens...")


def check_layout_is_kept(project, env):
    """The next start looks like the last one."""
    viewer = Viewer(project, env)
    viewer.state()
    viewer.click("Files")
    viewer.click("Changes" if viewer.state()["panels"]["Changes"]["visible"] else "tab:Changes")
    panels = {name: panel["open"] for name, panel in viewer.state()["panels"].items()}
    assert not panels["Files"], panels
    viewer.server.stop()
    viewer = Viewer(project, env)
    state = viewer.state()
    assert {name: panel["open"] for name, panel in state["panels"].items()} == panels, state
    viewer.server.stop()
    saved = os.path.join(env["XDG_CONFIG_HOME"], "agentic-mujoco", "viewer.ini")
    with open(saved) as file:
        text = file.read()
    assert "Closed=Files" in text and viewer.server.token not in text, text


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
        check_following(viewer)
        check_choosing(viewer)
        check_runs(viewer)
        check_panels(viewer)
        check_tokens(viewer)
        code, seconds = viewer.server.stop()
        assert code == 0 and seconds < 5, (code, seconds, viewer.server.stderr())
        print("ok view")
        check_layout_is_kept(project, env)
        print("ok layout")

    # the other checks, with a window
    env["AGENTIC_TEST_VIEWER"] = "1"
    del env["AGENTIC_TEST_HOOKS"]
    for name in ("project", "model", "view", "edit", "sim"):
        subprocess.run([sys.executable, os.path.join(HERE, name + "_check.py"), BINARY], env=env,
                       check=True, timeout=300)
    print("ok same as without a window")
