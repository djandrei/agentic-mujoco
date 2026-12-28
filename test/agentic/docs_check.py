#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Reads the built-in documentation as an agent would.

    docs_check.py PROGRAM
"""

import sys
import tempfile

from mcp_client import HttpServer, StdioClient

BINARY = sys.argv[1]


def check(client, instructions):
    assert "docs_page guide/first-robot" in instructions
    # no word about clients, windows or a person at the screen (hosting rule H-14)
    for word in ("claude", "viewer", "window", "pause"):
        assert word not in instructions.lower(), word
    named = {word.strip(".,") for word in instructions.split() if "_" in word}
    assert named <= set(client.schemas), named - set(client.schemas)
    found = client.call("docs_search", query="how strong must the motor be")["results"]
    page = client.call("docs_page", page=found[0]["page"])
    assert page["page"] == "guide/choosing-motors" and "check_torque" in page["text"], page
    element = client.call("docs_element", element="actuator/motor")
    assert "gear" in {a["name"] for a in element["attributes"]}, element
    assert client.call("docs_page", page=element["page"])["text"]
    status = client.call("docs_status")
    # tools that a guide names exist
    for guide in status["guides"]:
        text = client.call("docs_page", page=guide["page"])["text"]
        for tool in ("check_", "sim_", "model_", "view_", "docs_", "file_", "mesh_", "design_"):
            for word in text.replace("`", " ").replace(",", " ").split():
                if word.startswith(tool):
                    assert word.strip(".;:)") in client.schemas, (guide, word)
    prompts = {p["name"] for p in client.request("prompts/list")["prompts"]}
    assert prompts == {"design-robot", "review-design"}, prompts
    prompt = client.request("prompts/get", {"name": "design-robot",
                                            "arguments": {"request": "a crane"}})
    assert "a crane" in prompt["messages"][0]["content"]["text"], prompt


client = StdioClient([BINARY, "--mcp-stdio"])
check(client, client.initialize()["instructions"])
client.close()
print("ok stdio")
with tempfile.TemporaryDirectory() as project:
    server = HttpServer(BINARY, "--project", project)
    client = server.client()
    check(client, client.initialize()["instructions"])
    server.stop()
    print("ok http")
