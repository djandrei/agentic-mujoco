#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Projects and files (hosting rules H-3, H-7 and H-8).

Usage: project_check.py BINARY
"""

import os
import random
import subprocess
import sys
import tempfile
import threading
import time

from mcp_client import HttpServer, McpError, StdioClient

BINARY = os.path.abspath(sys.argv[1])


def test_missing_project_is_refused():
    run = subprocess.run([BINARY, "--mcp-stdio", "--project", "/nonexistent/p"],
                         capture_output=True, text=True, timeout=20, stdin=subprocess.DEVNULL)
    assert run.returncode != 0 and "/nonexistent/p" in run.stderr.splitlines()[0]
    assert not os.path.exists("/nonexistent")


def test_two_clients_conflict():
    with tempfile.TemporaryDirectory() as project:
        server = HttpServer(BINARY, "--project", project)
        one, two = server.client(), server.client()
        version = one.call("file_write", path="main.xml", content="<mujoco/>\n")["version"]
        two.call("file_write", path="main.xml", content="<mujoco model='two'/>\n",
                 baseVersion=version)
        failure = one.fails("file_write", path="main.xml", content="lost", baseVersion=version)
        assert failure.data["currentVersion"] != version
        assert "two" in one.call("file_read", path="main.xml")["content"]
        server.stop()


def test_killed_while_writing():
    """A kill leaves each file as it was before or after the call."""
    texts = {letter: letter * 3_000_000 for letter in "ab"}
    with tempfile.TemporaryDirectory() as project:
        for _ in range(8):
            client = StdioClient([BINARY, "--mcp-stdio", "--project", project])
            client.initialize()
            client.call("file_write", path="main.xml", content=texts["a"])

            def write():
                try:
                    while True:
                        for text in texts.values():
                            client.call("file_write", path="main.xml", content=text)
                except (McpError, OSError, ValueError):
                    pass

            thread = threading.Thread(target=write)
            thread.start()
            time.sleep(0.1 + random.random() * 0.2)
            client.proc.kill()
            client.proc.wait()
            thread.join()
            with open(os.path.join(project, "main.xml")) as file:
                assert file.read() in texts.values()


def test_state_stays_in_the_project():
    with tempfile.TemporaryDirectory() as root:
        folders = {name: os.path.join(root, name) for name in ("home", "cwd", "project")}
        for folder in folders.values():
            os.mkdir(folder)
        client = StdioClient([BINARY, "--mcp-stdio", "--project", folders["project"]],
                             env={"PATH": os.environ["PATH"], "HOME": folders["home"]},
                             cwd=folders["cwd"])
        client.initialize()
        client.call("file_write", path="a/b.xml", content="x")
        client.close()
        assert os.listdir(folders["home"]) == [] and os.listdir(folders["cwd"]) == []
        assert sorted(os.listdir(folders["project"])) == [".mujoco-project.json", "a"]


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
            print("ok", name)
