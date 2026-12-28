# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""A small MCP client for the end-to-end tests (standard library only)."""

import json
import os
import signal
import socket
import subprocess
import tempfile
import threading
import time
import urllib.error
import urllib.request


class McpError(Exception):
    pass


class ToolFailure(McpError):
    """A tool replied with isError. `data` is its structured content."""

    def __init__(self, message, data=None):
        super().__init__(message)
        self.data = data


class Client:
    """What both transports share."""

    def __init__(self):
        self.next_id = 1
        self.notifications = []
        self.schemas = {}

    def message(self, method, params=None, progress=False):
        params = dict(params or {})
        if progress:
            params["_meta"] = {"progressToken": self.next_id}
        text = {"jsonrpc": "2.0", "id": self.next_id, "method": method, "params": params}
        self.next_id += 1
        return text

    def request(self, method, params=None, progress=False):
        reply = self.send(self.message(method, params, progress))
        if "error" in reply:
            raise McpError(reply["error"]["message"])
        return reply["result"]

    def initialize(self):
        result = self.request("initialize", {
            "protocolVersion": "2025-06-18", "capabilities": {},
            "clientInfo": {"name": "agentic-test", "version": "1"}})
        self.notify("notifications/initialized")
        for tool in self.request("tools/list")["tools"]:
            self.schemas[tool["name"]] = tool.get("outputSchema")
        return result

    def call(self, tool, /, **arguments):
        """Calls a tool; returns its structured content, or the whole result
        when it has none. Raises ToolFailure when the tool reports an error."""
        return self.unpack(tool, self.request("tools/call",
                                              {"name": tool, "arguments": arguments}))

    def unpack(self, name, result):
        data = result.get("structuredContent")
        if result.get("isError"):
            raise ToolFailure(result["content"][0]["text"], data)
        if self.schemas.get(name) and data is not None:
            check_schema(self.schemas[name], data, name)
        return result if data is None else data

    def raw(self, tool, /, **arguments):
        """Calls a tool and returns the whole result, with its pictures."""
        result = self.request("tools/call", {"name": tool, "arguments": arguments})
        self.unpack(tool, result)
        return result

    def fails(self, tool, /, **arguments):
        """Calls a tool that must fail; returns the ToolFailure."""
        try:
            data = self.call(tool, **arguments)
        except ToolFailure as failure:
            return failure
        raise AssertionError(f"{tool}({arguments}) should have failed: {data}")


class StdioClient(Client):
    def __init__(self, command, env=None, cwd=None):
        super().__init__()
        self.proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, text=True, env=env, cwd=cwd)
        self.stderr = []
        threading.Thread(target=lambda: self.stderr.extend(self.proc.stderr), daemon=True).start()

    def write(self, message):
        self.proc.stdin.write(json.dumps(message) + "\n")
        self.proc.stdin.flush()

    def send(self, message):
        self.write(message)
        while True:
            line = self.proc.stdout.readline()
            if not line:
                time.sleep(0.2)
                raise McpError("the server closed stdout: " + "".join(self.stderr))
            reply = json.loads(line)
            if "id" in reply:
                assert reply["id"] == message["id"], (reply, message)
                return reply
            self.notifications.append(reply)

    def notify(self, method, params=None):
        self.write({"jsonrpc": "2.0", "method": method, "params": params or {}})

    def cancel_after(self, delay, name, /, **arguments):
        """Cancels a call. Over stdio, a cancelled call gets no reply."""
        message = self.message("tools/call", {"name": name, "arguments": arguments})
        self.write(message)
        time.sleep(delay)
        self.notify("notifications/cancelled", {"requestId": message["id"]})
        self.request("ping")

    def close(self):
        self.proc.stdin.close()
        return self.proc.wait(timeout=20)


class HttpClient(Client):
    def __init__(self, url, token):
        super().__init__()
        self.url, self.token = url, token

    def post(self, message, headers=None):
        """Returns (status, headers, body text)."""
        request = urllib.request.Request(self.url, data=json.dumps(message).encode(), headers={
            "Content-Type": "application/json", "Accept": "application/json, text/event-stream",
            "Authorization": "Bearer " + self.token, **(headers or {})})
        try:
            with urllib.request.urlopen(request, timeout=600) as reply:
                return reply.status, reply.headers, reply.read().decode()
        except urllib.error.HTTPError as error:
            return error.code, error.headers, error.read().decode()

    def send(self, message):
        status, headers, body = self.post(message)
        if status != 200:
            raise McpError(f"HTTP {status}: {body}")
        if headers.get("Content-Type") == "text/event-stream":
            events = [json.loads(line[6:]) for line in body.splitlines()
                      if line.startswith("data: ")]
            self.notifications += events[:-1]
            return events[-1]
        return json.loads(body)

    def notify(self, method, params=None):
        self.post({"jsonrpc": "2.0", "method": method, "params": params or {}})

    def cancel_after(self, delay, name, /, **arguments):
        """Cancels a call from a second connection; returns its result."""
        message = self.message("tools/call", {"name": name, "arguments": arguments})
        replies = []
        thread = threading.Thread(target=lambda: replies.append(self.send(message)))
        thread.start()
        time.sleep(delay)
        self.notify("notifications/cancelled", {"requestId": message["id"]})
        thread.join()
        if "error" in replies[0]:
            raise McpError(replies[0]["error"]["message"])
        return replies[0]["result"]

    def close(self):
        pass


def free_port():
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


class HttpServer:
    """Starts the program as an HTTP server, as Jigwork does.

    With AGENTIC_TEST_VIEWER=1 it opens the viewer instead, unless the caller chooses.
    """

    def __init__(self, binary, *options, env=None, headless=None, wait=30):
        if headless is None:
            headless = os.environ.get("AGENTIC_TEST_VIEWER") != "1"
        self.folder = tempfile.TemporaryDirectory(prefix="agentic-mujoco-server-")
        self.token_file = os.path.join(self.folder.name, "token")
        self.log_path = os.path.join(self.folder.name, "stderr")
        self.port = free_port()
        command = [binary, "--mcp-port", str(self.port), "--mcp-token-file", self.token_file]
        command += (["--mcp-headless"] if headless else []) + list(options)
        self.log = open(self.log_path, "w")
        self.proc = subprocess.Popen(command, stderr=self.log, stdout=self.log, env=env,
                                     stdin=subprocess.DEVNULL)
        end = time.time() + wait
        while not os.path.exists(self.token_file):
            if self.proc.poll() is not None or time.time() > end:
                self.proc.kill()
                raise McpError("the server did not start: " + self.stderr())
            time.sleep(0.02)
        with open(self.token_file) as file:
            self.token = file.read().strip()

    @property
    def url(self):
        return f"http://127.0.0.1:{self.port}/mcp"

    def stderr(self):
        with open(self.log_path) as file:
            return file.read()

    def client(self):
        client = HttpClient(self.url, self.token)
        client.initialize()
        return client

    def stop(self):
        """Sends SIGTERM; returns (exit code, seconds it took)."""
        start = time.time()
        self.proc.send_signal(signal.SIGTERM)
        code = self.proc.wait(timeout=30)
        return code, time.time() - start


TYPES = {"object": dict, "array": list, "string": str, "boolean": bool,
         "number": (int, float), "integer": int, "null": type(None)}


def check_schema(schema, value, path):
    """Checks a reply as a strict client would."""
    kinds = schema.get("type", [])
    kinds = [kinds] if isinstance(kinds, str) else kinds
    if kinds:
        good = any(isinstance(value, TYPES[kind]) and
                   not (isinstance(value, bool) and kind in ("number", "integer"))
                   for kind in kinds)
        assert good, f"{path}: {value!r} is not {kinds}"
    if isinstance(value, dict):
        for name in schema.get("required", []):
            assert name in value, f"{path}: missing {name}"
        for name, item in value.items():
            if name in schema.get("properties", {}):
                check_schema(schema["properties"][name], item, f"{path}.{name}")
    if isinstance(value, list) and "items" in schema:
        for index, item in enumerate(value):
            check_schema(schema["items"], item, f"{path}[{index}]")
