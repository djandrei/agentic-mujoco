#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Writes the catalogue of robots from a checkout of MuJoCo Menagerie.

    git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie.git
    python3 scripts/agentic/make_catalogue.py mujoco_menagerie agentic/library/menagerie.json

The catalogue names the commit that is checked out, and size and SHA-256 of
every file. library_install downloads from that commit and accepts nothing else.
"""

import hashlib
import json
import os
import re
import subprocess
import sys

SOURCE = "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/"


def git(checkout, *arguments):
    return subprocess.run(["git", "-C", checkout, *arguments], check=True, capture_output=True,
                          text=True).stdout


def listed_models(readme):
    """The rows of the README's tables: folder, title, category, degrees of freedom, licence."""
    category = ""
    for line in readme.splitlines():
        if heading := re.fullmatch(r"\*\*(.+)\.\*\*", line):
            category = heading[1]
        row = re.fullmatch(r"\| .* \| (.+?) \| (.+?) \| \[(.+?)\]\((.+?)/LICENSE\) \|", line)
        if row:
            yield row[4], {"title": row[1], "category": category, "dofs": row[2],
                           "license": row[3]}


def unlisted_model(folder):
    """The same for a model that is not in the tables yet, from its own README."""
    with open(os.path.join(folder, "README.md"), encoding="utf-8") as file:
        readme = file.read()
    title = re.match(r"#+ (.+?)(?: Description)?(?: \(MJCF\))?\n", readme)[1]
    license = re.search(r"\[(\S+?)(?: License)?\]\((?:\./)?LICENSE\)", readme)
    return {"title": title, "category": "Not classified yet", "dofs": "not given",
            "license": license[1] if license else "see its LICENSE file"}


def main():
    checkout, output = sys.argv[1:]
    if git(checkout, "status", "--porcelain"):
        sys.exit("The checkout has local changes")
    with open(os.path.join(checkout, "README.md"), encoding="utf-8") as file:
        known = dict(listed_models(file.read()))
    for folder in sorted(os.listdir(checkout)):
        path = os.path.join(checkout, folder)
        if folder not in known and os.path.exists(os.path.join(path, "LICENSE")):
            if any(name.endswith(".xml") for name in os.listdir(path)):
                known[folder] = unlisted_model(path)
    folders = {}
    # mode, object, stage and path of each file
    for line in git(checkout, "ls-files", "-s", "-z").split("\0"):
        if not line:
            continue
        mode, path = line.split(" ", 1)[0], line.split("\t", 1)[1]
        folder, _, rest = path.partition("/")
        if folder not in known:
            continue
        if mode not in ("100644", "100755"):
            sys.exit(f"{path} is not a plain file")
        with open(os.path.join(checkout, path), "rb") as file:
            data = file.read()
        folders.setdefault(folder, []).append(
            [rest, len(data), hashlib.sha256(data).hexdigest()])
    missing = set(known) - set(folders)
    if missing or not known:
        sys.exit(f"No files for {sorted(missing)}")
    for folder, files in folders.items():
        if not any(path == "LICENSE" for path, _, _ in files):
            sys.exit(f"{folder} has no LICENSE")
    commit = git(checkout, "rev-parse", "HEAD").strip()
    with open(output, "w", encoding="utf-8") as file:
        # one model per line, so that a change shows as such
        file.write('{"source": "MuJoCo Menagerie", "commit": "%s",\n"url": "%s",\n"models": [\n'
                   % (commit, SOURCE + commit + "/"))
        file.write(",\n".join(json.dumps({"name": name, **known[name], "files": folders[name]})
                              for name in sorted(folders)))
        file.write("\n]}\n")
    print(f"{len(folders)} models, {sum(map(len, folders.values()))} files, commit {commit}")


if __name__ == "__main__":
    main()
