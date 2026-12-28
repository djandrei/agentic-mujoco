#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Launch, transport and shutdown rules of the Jigwork hosting contract (H-1 to
H-6, H-11, H-13, H-14).

Usage: launch_check.py BINARY
"""

import json
import os
import socket
import stat
import subprocess
import sys
import tempfile
import threading
import time

from mcp_client import HttpServer, McpError, StdioClient, free_port

BINARY = os.path.abspath(sys.argv[1])
ENV = {**os.environ, "AGENTIC_TEST_HOOKS": "1"}
ENV.pop("AGENTIC_CAPABILITIES_OFF", None)


def refused(*options, saying):
    run = subprocess.run([BINARY, *options], capture_output=True, text=True, timeout=20, env=ENV,
                         stdin=subprocess.DEVNULL)
    assert run.returncode != 0, options
    assert saying in run.stderr.splitlines()[0], (options, run.stderr)
    assert run.stdout == ""


def test_refused_options():
    for port in ("0", "-1", "65536", "abc"):
        refused("--mcp-headless", "--mcp-port", port, saying="--mcp-port")
    refused("--mcp-stdio", "--mcp-token", "x", saying="--mcp-stdio")
    refused("--mcp-stdio", "--mcp-token-file", "x", saying="--mcp-stdio")
    refused("--mcp-headless", "--mcp-token-file", "/nonexistent/token",
            "--mcp-port", str(free_port()), saying="token file")
    with socket.socket() as taken:
        taken.bind(("127.0.0.1", 0))
        taken.listen()
        with tempfile.TemporaryDirectory() as folder:
            token = os.path.join(folder, "token")
            refused("--mcp-headless", "--mcp-port", str(taken.getsockname()[1]),
                    "--mcp-token-file", token, saying="cannot listen")
            assert not os.path.exists(token)


def test_token_file_replaces_a_link():
    with tempfile.TemporaryDirectory() as folder:
        victim, link = os.path.join(folder, "victim"), os.path.join(folder, "token")
        with open(victim, "w") as file:
            file.write("keep")
        os.symlink(victim, link)
        proc = subprocess.Popen([BINARY, "--mcp-headless", "--mcp-port", str(free_port()),
                                 "--mcp-token-file", link], stderr=subprocess.PIPE, text=True)
        end = time.time() + 20
        while os.path.islink(link) and time.time() < end:
            time.sleep(0.02)
        assert stat.S_IMODE(os.lstat(link).st_mode) == 0o600
        with open(link) as file:
            token = file.read().strip()
        with open(victim) as file:
            assert file.read() == "keep"
        proc.terminate()
        _, stderr = proc.communicate(timeout=20)
        assert proc.returncode == 0
        assert len(token) >= 32 and token not in stderr
        assert os.listdir(folder) == ["victim"]


def test_authentication():
    server = HttpServer(BINARY, env=ENV)
    client = server.client()
    ping = client.message("ping")
    assert client.post(ping)[0] == 200
    assert client.post(ping, {"Authorization": "Bearer wrong"})[0] == 401
    assert client.post(ping, {"Authorization": ""})[0] == 401
    assert client.post(ping, {"Origin": "https://evil.example"})[0] == 403
    assert client.post(ping, {"Origin": "http://localhost:3000"})[0] == 200
    assert server.stop()[0] == 0


def test_clients_do_not_block_each_other():
    server = HttpServer(BINARY, env=ENV)
    client = server.client()
    idle = [socket.create_connection(("127.0.0.1", server.port)) for _ in range(8)]
    start = time.time()
    client.call("version")  # not status, whose first call starts OpenGL
    assert time.time() - start < 1
    status, headers, _ = client.post(client.message("ping"))
    assert status == 200 and headers["Connection"] == "close"
    for connection in idle:
        connection.close()
    server.stop()


def test_long_calls():
    server = HttpServer(BINARY, env=ENV)
    client = server.client()
    start = time.time()
    result = client.cancel_after(0.3, "test_sleep", seconds=20)
    assert result["structuredContent"]["cancelled"] and time.time() - start < 3
    client.request("tools/call", {"name": "test_sleep", "arguments": {"seconds": 2.5}},
                   progress=True)
    assert client.notifications and client.notifications[0]["method"] == "notifications/progress"
    server.stop()


def test_sigterm_during_a_call():
    server = HttpServer(BINARY, env=ENV)
    client = server.client()
    outcome = []

    def call():
        try:
            outcome.append(client.call("test_sleep", seconds=60))
        except (McpError, OSError) as error:
            outcome.append(error)

    thread = threading.Thread(target=call)
    thread.start()
    time.sleep(0.5)
    code, seconds = server.stop()
    thread.join(timeout=10)
    assert code == 0 and seconds < 5, (code, seconds)
    assert not os.path.exists(server.token_file)
    assert server.token not in server.stderr()


def test_stdio():
    client = StdioClient([BINARY, "--mcp-stdio"], env=ENV)
    info = client.initialize()
    assert info["serverInfo"]["name"] == "agentic-mujoco"
    for word in ("claude", "viewer", "pause"):
        assert word not in info["instructions"].lower()
    version = client.call("version")
    assert version["mujoco"] and version["commit"]
    assert version["hosts"] == ["raw.githubusercontent.com"]
    start = time.time()
    client.cancel_after(0.3, "test_sleep", seconds=20)
    assert time.time() - start < 3
    client.proc.stdin.write("this is not JSON\n")
    client.proc.stdin.flush()
    assert json.loads(client.proc.stdout.readline())["error"]["code"] == -32700
    client.call("status")
    assert client.close() == 0


def test_stdio_sigterm():
    client = StdioClient([BINARY, "--mcp-stdio"], env=ENV)
    client.initialize()
    client.proc.terminate()
    assert client.proc.wait(timeout=10) == 0


def test_capabilities_off():
    client = StdioClient([BINARY, "--mcp-stdio"],
                         env={**ENV, "AGENTIC_CAPABILITIES_OFF": "network,foo"})
    client.initialize()
    assert client.call("status")["capabilitiesOff"] == ["network"]
    client.close()


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
            print("ok", name)
