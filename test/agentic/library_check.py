#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Installs robots from a local https server, and from one that misbehaves.

    library_check.py PROGRAM

With AGENTIC_TEST_NETWORK=1 also installs one robot from the real site.
"""

import contextlib
import hashlib
import http.server
import json
import os
import select
import socket
import ssl
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import unquote

from mcp_client import HttpServer, StdioClient

BINARY = sys.argv[1]

# An arm of two links with a mesh, as models in Menagerie are laid out.
ARM = """<mujoco model="arm">
  <compiler meshdir="assets"/>
  <asset><mesh name="link" file="link+1,0.obj"/></asset>
  <worldbody>
    <body name="link" pos="0 0 0.5">
      <joint name="shoulder" axis="0 1 0" range="-90 90" damping="1"/>
      <geom type="mesh" mesh="link" mass="0.5"/>
      <site name="attachment_site" pos="0.3 0 0"/>
    </body>
  </worldbody>
  <actuator><motor name="shoulder" joint="shoulder" gear="10" ctrlrange="-1 1"/></actuator>
</mujoco>
"""
SCENE = """<mujoco><include file="arm.xml"/>
  <worldbody><light pos="0 0 3"/><geom type="plane" size="1 1 0.1"/></worldbody></mujoco>
"""
CORNERS = [(x, y, z) for x in (0, 0.3) for y in (-0.02, 0.02) for z in (-0.02, 0.02)]
FILES = {
    "LICENSE": b"MIT License\n",
    "arm.xml": ARM.encode(),
    "assets/link+1,0.obj": ("".join("v %g %g %g\n" % c for c in CORNERS) + "f 1 2 3\nf 2 4 3\n"
                            "f 5 7 6\nf 6 7 8\nf 1 5 2\nf 2 5 6\nf 3 4 7\nf 4 8 7\nf 1 3 5\n"
                            "f 3 7 5\nf 2 6 4\nf 4 6 8\n").encode(),
    "assets/big.bin": bytes(300000),
    "scene.xml": SCENE.encode(),
}


class Handler(http.server.BaseHTTPRequestHandler):
    """Serves FILES, except for the file and the fault named by the test."""

    protocol_version = "HTTP/1.1"
    connections = 0
    fault = None
    tunnel_to = None  # what the proxy connects to; None: it refuses
    tunnels = 0

    def setup(self):
        super().setup()
        Handler.connections += 1

    def log_message(self, *args):
        pass

    def do_CONNECT(self):
        if self.tunnel_to:
            Handler.tunnels += 1
            with socket.create_connection(self.tunnel_to) as other:
                self.send_response(200)
                self.end_headers()
                sockets = [self.connection, other]
                while True:
                    for ready in select.select(sockets, [], [])[0]:
                        data = ready.recv(65536)
                        if not data:
                            self.close_connection = True
                            return
                        sockets[ready is self.connection].sendall(data)
        self.send_response(403)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self):
        assert "+" not in self.path and "," not in self.path, "paths are escaped"
        name = unquote(self.path).split("/arm/", 1)[1]
        data = FILES[name]
        fault = self.fault if name == "assets/big.bin" else None
        if fault == "missing":
            self.send_error(404)
            return
        if fault == "redirect":
            self.send_response(302)
            self.send_header("Location", "http://localhost:1/file")
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        if fault == "changed":
            data = b"x" + data[1:]
        if fault == "longer":
            data += b"x"
        self.send_response(200)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        if fault in ("interrupted", "stalled"):
            self.wfile.write(data[:100000])
            self.wfile.flush()
            if fault == "stalled":
                time.sleep(3)
            self.close_connection = True
            return
        self.wfile.write(data)


@contextlib.contextmanager
def serve(certificate=None):
    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    server.daemon_threads = True
    server.handle_error = lambda *_: None  # clients that hang up
    if certificate:
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(certificate)
        server.socket = context.wrap_socket(server.socket, server_side=True)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        yield server.server_address[1]
    finally:
        server.shutdown()
        server.server_close()


def make_certificate(folder, name):
    path = os.path.join(folder, name + ".pem")
    subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "2",
                    "-subj", "/CN=" + name, "-addext", "subjectAltName=DNS:" + name,
                    "-keyout", path + ".key", "-out", path], check=True, capture_output=True)
    with open(path, "a", encoding="ascii") as file, open(path + ".key", encoding="ascii") as key:
        file.write(key.read())
    return path


def environment(folder, url, **more):
    """An environment whose catalogue has one robot, at `url`."""
    catalogue = os.path.join(folder, "catalogue.json")
    files = [[name, len(data), hashlib.sha256(data).hexdigest()] for name, data in FILES.items()]
    with open(catalogue, "w", encoding="utf-8") as file:
        json.dump({"source": "test", "commit": "0123456789abcdef", "url": url, "models": [
            {"name": "arm", "title": "Test Arm", "category": "Arms", "dofs": "1",
             "license": "MIT", "files": files}]}, file)
    env = {k: v for k, v in os.environ.items() if not k.lower().endswith("_proxy")}
    env.update(AGENTIC_TEST_HOOKS="1", AGENTIC_TEST_CATALOGUE=catalogue, **more)
    return env


@contextlib.contextmanager
def session(env):
    with tempfile.TemporaryDirectory() as project:
        client = StdioClient([BINARY, "--mcp-stdio", "--project", project], env=env)
        client.initialize()
        yield client, project
        client.close()


def expect_nothing(client, project):
    assert not os.path.exists(os.path.join(project, "libraries")), os.listdir(project)
    assert client.call("library_installed")["libraries"] == []


def check_use(client):
    """An installed arm runs with a gripper of our own, which was the point."""
    found = client.call("library_catalog", query="arm mit")
    assert found["models"][0]["name"] == "arm" and found["count"] == 1, found
    reply = client.call("library_install", name="arm")
    assert reply["models"] == ["libraries/arm/arm.xml", "libraries/arm/scene.xml"], reply
    assert client.call("model_check", file="libraries/arm/scene.xml")["ok"]
    arm = client.call("file_read", path="libraries/arm/arm.xml")["content"]
    ours = arm.replace('meshdir="assets"', 'meshdir="libraries/arm/assets"').replace(
        "</body>", """<body name="gripper" pos="0.3 0 0">
        <geom type="box" size="0.02 0.03 0.01" mass="0.1"/>
        <joint name="finger" type="slide" axis="0 1 0" range="0 0.03" damping="1"/></body></body>
        """, 1)
    client.call("file_write", path="main.xml", content=ours)
    assert client.call("model_check")["ok"]
    run = client.call("sim_run", durationS=0.5)
    assert run["stable"] and "finger" in run["final"]["joints"], run
    client.call("view_capture")

    assert "exists already" in str(client.fails("library_install", name="arm"))
    client.call("file_write", path="libraries/arm/own.txt", content="mine")
    client.call("library_install", name="arm", replace=True)
    files = client.call("library_files", name="arm", filter=".xml")["files"]
    assert [f["path"] for f in files] == reply["models"], files
    entry = client.call("library_installed")["libraries"][0]
    assert entry["present"] and entry["license"] == "MIT" and entry["commit"], entry
    client.call("library_remove", name="arm")
    assert client.call("library_installed")["libraries"] == []
    assert "not installed" in str(client.fails("library_remove", name="arm"))
    assert "library_catalog" in str(client.fails("library_install", name="../arm"))


def check_faults(folder, url):
    with session(environment(folder, url)) as (client, project):
        for fault, message in (("changed", "SHA-256"), ("longer", "larger than"),
                               ("interrupted", "Cannot download"), ("missing", "HTTP 404"),
                               ("redirect", "only https://")):
            Handler.fault = fault
            assert message in str(client.fails("library_install", name="arm")), fault
            expect_nothing(client, project)
        # a working copy survives a failed replacement
        Handler.fault = None
        client.call("library_install", name="arm")
        Handler.fault = "changed"
        client.fails("library_install", name="arm", replace=True)
        assert client.call("model_check", file="libraries/arm/scene.xml")["ok"]
        assert os.listdir(os.path.join(project, "libraries")) == ["arm"]
        client.call("library_remove", name="arm")
        # cancelling while the server is silent
        Handler.fault = "stalled"
        started = time.time()
        client.cancel_after(0.5, "library_install", name="arm")
        client.call("status")
        assert time.time() - started < 2, "cancelling took too long"
        assert os.listdir(os.path.join(project, "libraries")) == []
        Handler.fault = None

    # a limit on the size of files stands in for a disk that is full
    with tempfile.TemporaryDirectory() as project:
        client = StdioClient([sys.executable, "-c", "import signal,resource,os,sys;"
                              "signal.signal(signal.SIGXFSZ, signal.SIG_IGN);"
                              "resource.setrlimit(resource.RLIMIT_FSIZE, (100000, 100000));"
                              "os.execv(sys.argv[1], sys.argv[1:])",
                              BINARY, "--mcp-stdio", "--project", project],
                             env=environment(folder, url))
        client.initialize()
        assert "disk full" in str(client.fails("library_install", name="arm"))
        expect_nothing(client, project)
        client.close()


def check_refusals(folder, url):
    def refused(message, url=url, **more):
        with session(environment(folder, url, **more)) as (client, project):
            text = str(client.fails("library_install", name="arm"))
            assert message in text, text
            expect_nothing(client, project)
    refused("must be a whole number", AGENTIC_MUJOCO_MAX_DOWNLOAD_MB="lots")
    refused("only https://", url="http://localhost:1/")
    with serve() as proxy:
        refused("proxy refused to connect to example.invalid:443", url="https://example.invalid/",
                HTTPS_PROXY=f"http://127.0.0.1:{proxy}")
    with session(environment(folder, url, AGENTIC_CAPABILITIES_OFF="network")) as (client, _):
        assert "library_install" not in client.schemas
        assert client.call("library_catalog")["count"] == 1


def check_tls(folder):
    good, other = make_certificate(folder, "localhost"), make_certificate(folder, "elsewhere")
    with serve(good) as port:
        url = f"https://localhost:{port}/"
        with session(environment(folder, url, SSL_CERT_FILE=good)) as (client, _):
            Handler.connections = 0
            client.call("library_install", name="arm")
            assert Handler.connections == 1, "all files come over one connection"
        with serve() as proxy:
            Handler.tunnel_to = ("127.0.0.1", port)
            settings = {"SSL_CERT_FILE": good, "HTTPS_PROXY": f"http://127.0.0.1:{proxy}"}
            with session(environment(folder, url, **settings)) as (client, _):
                client.call("library_install", name="arm")
                assert Handler.tunnels == 1, Handler.tunnels
            with session(environment(folder, url, NO_PROXY="localhost", **settings)) as (client, _):
                client.call("library_install", name="arm")
                assert Handler.tunnels == 1, "NO_PROXY goes past the proxy"
            Handler.tunnel_to = None
        with session(environment(folder, url, SSL_CERT_FILE=other)) as (client, project):
            assert "certificate of localhost is not valid" in str(client.fails("library_install", name="arm"))
            expect_nothing(client, project)
    with serve(other) as port:
        env = environment(folder, f"https://localhost:{port}/", SSL_CERT_FILE=other)
        with session(env) as (client, project):  # trusted, but for another name
            assert "certificate of localhost is not valid" in str(client.fails("library_install", name="arm"))
            expect_nothing(client, project)


def check_real_site():
    with session(dict(os.environ)) as (client, _):
        client.call("library_install", name="franka_emika_panda")
        assert client.call("model_check", file="libraries/franka_emika_panda/scene.xml")["ok"]
        run = client.call("sim_run", file="libraries/franka_emika_panda/scene.xml", durationS=1)
        assert run["stable"], run


with tempfile.TemporaryDirectory() as folder:
    with serve() as port:
        url = f"http://127.0.0.1:{port}/"
        with session(environment(folder, url)) as (client, _):
            check_use(client)
        print("ok stdio")
        with tempfile.TemporaryDirectory() as project:
            server = HttpServer(BINARY, "--project", project, env=environment(folder, url))
            check_use(server.client())
            server.stop()
        print("ok http")
        check_faults(folder, url)
        print("ok faults")
        check_refusals(folder, url)
        print("ok refusals")
    check_tls(folder)
    print("ok tls")
if os.environ.get("AGENTIC_TEST_NETWORK") == "1":
    check_real_site()
    print("ok real site")
