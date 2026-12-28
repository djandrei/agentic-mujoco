#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Rules H-7, H-8 and H-12 of the Jigwork hosting contract: where the program
writes, files after a kill, and pictures. The other rules are in
launch_check.py and library_check.py. scripts/agentic/hosting-test.sh runs all
of them in a container with the limits of a pod.

Usage: hosting_check.py BINARY
"""

import os
import sys
import tempfile
import threading
import time

from mcp_client import HttpServer, McpError

BINARY = os.path.abspath(sys.argv[1])

MODEL = """<mujoco><worldbody><light pos="0 0 3"/>
<geom type="plane" size="1 1 .1"/>
<body name="ball" pos="0 0 1"><freejoint/><geom name="ball" size=".1" rgba="1 0 0 1"/></body>
</worldbody></mujoco>
"""


def files(folder):
    return sorted(os.path.relpath(os.path.join(at, name), folder)
                  for at, _, names in os.walk(folder) for name in names)


def test_where_it_writes():
    with tempfile.TemporaryDirectory() as top:
        places = {name: os.path.join(top, name)
                  for name in ("home", "config", "data", "cache", "state", "tmp", "cwd", "project")}
        for place in places.values():
            os.mkdir(place)
        env = {**os.environ, "HOME": places["home"], "TMPDIR": places["tmp"],
               "XDG_CONFIG_HOME": places["config"], "XDG_DATA_HOME": places["data"],
               "XDG_CACHE_HOME": places["cache"], "XDG_STATE_HOME": places["state"]}
        here = os.getcwd()
        os.chdir(places["cwd"])
        try:
            server = HttpServer(BINARY, "--project", places["project"], env=env)
        finally:
            os.chdir(here)
        client = server.client()
        client.call("file_write", path="main.xml", content=MODEL)
        client.call("sim_run", durationS=0.5)
        picture = client.raw("view_capture")["content"]
        assert any(part["type"] == "image" and len(part["data"]) > 1000 for part in picture)
        client.call("export", format="mjcf", path="out/flat.xml")
        code, _ = server.stop()
        assert code == 0
        for name in ("home", "cwd"):
            assert not files(places[name]), (name, files(places[name]))
        assert not files(places["tmp"]), files(places["tmp"])
        assert "main.xml" in files(places["project"])
        for name in ("config", "data", "cache", "state"):
            print("  written in", name + ":", files(places[name])[:5])


def test_kill_while_saving():
    """After SIGKILL every file has the old or the new contents, all of it."""
    size = 6_000_000
    contents = [f"<!-- {letter} -->" + letter * size for letter in "abcdefgh"]
    with tempfile.TemporaryDirectory() as project:
        path = os.path.join(project, "notes.txt")
        left_over = 0
        for _ in range(12):
            before = os.listdir(project)
            server = HttpServer(BINARY, "--project", project)
            client = server.client()
            saved = threading.Event()

            def write_on():
                try:
                    while True:
                        for text in contents:
                            client.call("file_write", path="notes.txt", content=text)
                            saved.set()
                except (McpError, OSError, ValueError):
                    pass

            thread = threading.Thread(target=write_on)
            thread.start()
            assert saved.wait(20)
            # kill while a file is being written
            end = time.time() + 20
            while not any(".agentic-tmp-" in name for name in os.listdir(project)
                          if name not in before):
                assert time.time() < end, "nothing is written"
            server.proc.kill()
            server.proc.wait()
            thread.join()
            with open(path) as file:
                assert file.read() in contents, "a partly written file"
            left_over = sum(".agentic-tmp-" in name for name in files(project))
        # the next start works, whatever the kill left
        server = HttpServer(BINARY, "--project", project)
        listed = server.client().call("file_list")
        assert ".agentic-tmp-" not in str(listed), listed
        server.stop()
        assert left_over, "no kill hit a write"
        print("  temporary files left by the kills:", left_over)


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
            print("ok", name)
