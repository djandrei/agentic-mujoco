#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Makes the manual that is built into the program, from MuJoCo's own documentation.

    make_manual.py SOURCE_ROOT OUTPUT.json

Splits the .rst files into one page for each section, as plain text, and
describes every MJCF element from mjcf.schema. Uses upstream's parser of the
schema. Runs as part of the build, so the manual always matches the version.
"""

import json
import os
import re
import sys

ROOT, OUTPUT = sys.argv[1:]
sys.dont_write_bytecode = True  # leave upstream's folders as they are
sys.path.insert(0, os.path.join(ROOT, "doc", "generate"))
import mjcf_schema  # noqa: E402

FILES = ["overview", "modeling", "XMLreference", "computation/index", "computation/fluid",
         "programming/simulation", "programming/extension"]
# directives whose content is not text
SKIPPED = {"figure", "image", "raw", "youtube", "only", "include", "container"}
UNDERLINES = "=-~^\".`"


# Everyday words for what MuJoCo's documentation calls otherwise, by page.
KEYWORDS = {
    "Units": "measurement metres kilograms millimetres scale",
    "CSolver": "solref solimp stiffness softness of contacts",
    "equality-connect": "closed loop chain linkage four-bar parallel mechanism pin",
    "equality-joint": "gears coupled mimic joint rack pinion ratio",
    "equality-weld": "glue fix fasten bolt",
    "replicate": "repeat copies pattern array",
    "body-freejoint": "floating mobile base unattached",
    "body-inertial": "mass centre of gravity moment of inertia",
    "body-geom": "shape box sphere cylinder capsule density",
    "body-site": "marker point mounting position",
    "actuator-position": "servo",
    "actuator-dcmotor": "electric motor voltage current back-emf",
    "actuator-cylinder": "pneumatic hydraulic",
    "tendon-fixed": "differential underactuated coupled fingers",
    "tendon-spatial": "cable rope string pulley",
    "asset-mesh": "stl obj import",
    "asset-hfield": "terrain rough ground",
    "contact-exclude": "ignore disable collision between bodies",
    "sensor-accelerometer": "imu",
    "sensor-gyro": "imu",
    "keyframe-key": "saved pose starting position",
}


def is_underline(line, title):
    return (len(line) >= 3 and line[0] in UNDERLINES and line == line[0] * len(line)
            and bool(title.strip()) and not title.startswith(" "))


def plain(text):
    """Text without the markup inside its lines."""
    text = re.sub(r"\|[-*!?@]\|", "", text)
    text = text.replace("|br|", "").replace("(world)body", "body")
    # a link keeps its target, which docs_page takes
    text = re.sub(r":(?:ref|doc):`([^`<]*?)\s*<([^`>]+)>`", r"\1 [\2]", text, flags=re.S)
    text = re.sub(r":(?:ref|doc):`([^`]+)`", r"[\1]", text)
    text = re.sub(r":[a-z-]+:`([^`]*)`", r"\1", text)
    text = re.sub(r"`([^`<]+?)\s*<(https?://[^`>]+)>`__?", r"\1 (\2)", text, flags=re.S)
    text = re.sub(r"(?<!\*)\*\*([^*]+)\*\*", r"\1", text)
    text = re.sub(r"\\([ |*_])", lambda m: m[1].strip(), text)
    return text


def body_text(lines):
    """The text of a section. Pictures and the like are left out."""
    out, code, index = [], None, 0
    text = []

    def flush():
        out.extend(plain("\n".join(text)).split("\n"))
        text.clear()

    while index < len(lines):
        line = lines[index]
        index += 1
        directive = re.match(r"(\s*)\.\. ([\w-]+)::\s*(.*)", line)
        indent = len(line) - len(line.lstrip())
        if code is not None:
            if line.strip() and indent <= code:
                out.append("```")
                code = None
            else:
                out.append(line)
                continue
        if directive:
            depth, name, argument = len(directive[1]), directive[2], directive[3]
            block = index
            while block < len(lines) and (not lines[block].strip()
                                          or len(lines[block]) - len(lines[block].lstrip()) > depth):
                block += 1
            if name in SKIPPED:
                index = block
                continue
            while index < block and re.match(r"\s*:[\w-]+:", lines[index]):
                index += 1  # options
            if name in ("code-block", "code"):
                flush()
                out.append("```" + argument)
                code = depth
            elif name in ("note", "warning", "admonition", "collapse", "math"):
                title = {"admonition": argument, "collapse": argument,
                         "math": argument}.get(name, name.capitalize())
                text.append(directive[1] + title + ("" if name == "math" else ":"))
            continue
        if re.match(r"\s*\.\. _[^:]+:\s*$", line) or re.match(r"\s*\.\. \|", line):
            continue
        if re.match(r"\s*\.\.(\s|$)", line):  # a comment, with what is indented below
            while index < len(lines) and lines[index].startswith(" " * (indent + 1)):
                index += 1
            continue
        text.append(line)
    flush()
    if code is not None:
        out.append("```")
    return re.sub(r"\n\s*\n(\s*\n)+", "\n\n", "\n".join(l.rstrip() for l in out)).strip()


def slug(title):
    return re.sub(r"[^a-z0-9]+", "-", title.lower()).strip("-")


def split(name, source):
    """The sections of a file: label, title, chapter, all labels and lines of each."""
    lines = source.split("\n")
    # the first heading is the title of the file
    start = next(i for i in range(1, len(lines)) if is_underline(lines[i], lines[i - 1]))
    chapter = lines[start - 1].strip()
    sections = [{"title": chapter, "labels": [], "lines": [], "level": 0}]
    levels, pending, index = [], [], start + 1
    while index < len(lines):
        line = lines[index]
        follows = lines[index + 1] if index + 1 < len(lines) else ""
        if label := re.match(r"\.\. _([^:]+):\s*$", line):
            pending.append(label[1])
            index += 1
            continue
        if is_underline(follows, line):
            if follows[0] not in levels:
                levels.append(follows[0])
            sections.append({"title": re.sub(r"\s+", "", plain(line)) if "|" in line
                             else plain(line).strip().strip("`"), "labels": pending, "lines": [],
                             "level": levels.index(follows[0]) + 1})
            pending = []
            index += 2
            continue
        if line.strip() and pending:
            sections[-1]["labels"] += pending
            pending = []
        sections[-1]["lines"].append(line)
        index += 1
    for section in sections:
        section["chapter"] = chapter
    return sections


def make_pages():
    pages, anchors = [], {}
    for name in FILES:
        with open(os.path.join(ROOT, "doc", name + ".rst"), encoding="utf-8") as file:
            source = file.read()
        labels_of_headings = set(re.findall(r"^\.\. _([^:]+):\n\n?.+\n[-=~^\".`]{3,}\n", source,
                                            re.M))
        path = []
        for section in split(name, source):
            path = path[:section["level"]] + [section["title"]]
            heading = [l for l in section["labels"] if l in labels_of_headings]
            text = body_text(section["lines"])
            page = heading[0] if heading else f"{name.split('/')[0]}/{slug(section['title'])}"
            for label in section["labels"]:
                anchors[label] = page
            if len(text) < 40 and pages:
                continue  # a heading with only sections below it
            if page.startswith("XMLreference/default-"):
                continue  # these only say that the element has defaults
            pages.append({"id": page, "title": section["title"],
                          "path": " > ".join(path[:-1]) or section["chapter"],
                          "scope": "reference" if name == "XMLreference" else "manual",
                          "text": text})
        anchors.setdefault(name, f"{name.split('/')[0]}/{slug(section['chapter'])}")
    for page in pages:
        if page["id"] in KEYWORDS:
            page["keywords"] = KEYWORDS[page["id"]]
    if missing := set(KEYWORDS) - {page["id"] for page in pages}:
        sys.exit(f"No pages for the keywords of {sorted(missing)}")
    known = {page["id"] for page in pages}
    if len(known) != len(pages):
        seen = set()
        for page in pages:  # two sections with the same title
            base, count = page["id"], 2
            while page["id"] in seen:
                page["id"] = f"{base}-{count}"
                count += 1
            seen.add(page["id"])
        known = seen
    return pages, {label: page for label, page in anchors.items() if page in known}


SI = {"L": "m", "M": "kg", "T": "s", "A": "rad"}


def resolve(component, element):
    """Replaces a component's U and Y by what they are for this element."""
    powers = {}
    for symbol, power in component:
        inner = element.dims.get(symbol)
        if inner is None:
            powers[symbol] = powers.get(symbol, 0) + power
        elif inner.kind != "product":
            return None
        else:
            for name, exponent in inner.components[0]:
                powers[name] = powers.get(name, 0) + exponent * power
    return {s: p for s, p in powers.items() if p}


def unit_text(powers):
    """SI units, for a hinge and for a slide where that makes a difference."""
    def one(turning):
        total = {}
        for symbol, power in powers.items():
            parts = {"F": {"M": 1, "L": 2 if turning else 1, "T": -2},
                     "Q": {"A": 1} if turning else {"L": 1}}.get(symbol, {symbol: 1})
            for name, exponent in parts.items():
                total[name] = total.get(name, 0) + exponent * power
        words = []
        if powers.get("F") == 1 or total == {"M": 1, "L": 1, "T": -2}:
            # keep forces and torques recognisable, as in N m s / rad
            torque = turning and "F" in powers
            words.append("N m" if torque else "N")
            for symbol, power in (("M", 1), ("L", 2 if torque else 1), ("T", -2)):
                total[symbol] = total.get(symbol, 0) - power
        words += [SI[s] + (f"^{p}" if p != 1 else "") for s, p in total.items() if p]
        return " ".join(words) or "1"
    hinge, slide = one(True), one(False)
    return hinge if hinge == slide else f"{hinge} (turning) or {slide} (sliding)"


def unit_of(attr, element):
    if attr.dim is None:
        return ""
    if attr.dim.kind != "product":
        return {"solref": "s, 1 (or negative: stiffness, damping)", "custom": "varies",
                "opaque": "none"}[attr.dim.kind]
    # these are the only angles that follow compiler/angle
    follows = attr.name in ("euler", "axisangle") or (
        element.xml_name() == "joint" and attr.name in ("range", "ref", "springref"))
    units = []
    for component in attr.dim.components:
        powers = resolve(component, element)
        units.append("varies" if powers is None else unit_text(powers))
    text = units[0] if len(set(units)) == 1 else ", ".join(units)
    if follows:
        text = text.replace("rad", "degrees, or rad with compiler angle=\"radian\"")
    return "" if text == "1" else text


def describe_attribute(schema, attr, element):
    result = {"name": attr.name}
    if attr.type in ("enum", "flags"):
        result["type"] = "keyword" if attr.type == "enum" else "keywords"
        result["values"] = schema.enums[attr.target].keywords()
    elif attr.type in ("id", "ref"):
        result["type"] = "new name" if attr.type == "id" else f"name of a {attr.target}"
    else:
        result["type"] = {"double": "number", "float": "number", "int": "integer",
                          "bool": "true or false", "chars": "text",
                          "string": "text"}.get(attr.type, attr.type)
    if not attr.arity.is_scalar():
        low, high = attr.arity.lo, attr.arity.hi
        result["count"] = str(low) if low == high else f"{low} to {high or 'any'}"
    if attr.default is not None:
        value = attr.default
        if isinstance(value, tuple):
            value = " ".join(f"{v:g}" for v in value)
        elif isinstance(value, float):
            value = f"{value:g}"
        result["default"] = str(value)
    if unit := unit_of(attr, element):
        result["unit"] = unit
    if attr.facets.get("required"):
        result["required"] = True
    return result


def attribute_texts(lines):
    """What the reference says about each attribute, by its label."""
    texts = {}
    for index, line in enumerate(lines):
        label = re.match(r"\.\. _([^:]+):\s*$", line)
        if not label:
            continue
        start = index + 1
        while start < len(lines) and re.match(r"\s*$|\.\. |\s+:", lines[start]):
            start += 1
        if start >= len(lines) or not lines[start].startswith(":at:"):
            continue
        end = start
        while end < len(lines) and lines[end].startswith(":at:"):
            end += 1
        first = end
        while end < len(lines) and (not lines[end].strip() or lines[end].startswith(" ")):
            end += 1
        block = [l[3:] if l.startswith("   ") else l.lstrip() for l in lines[first:end]]
        texts[label[1]] = body_text(block)
    return texts


def make_elements(schema, anchors, texts):
    """Every element at the first place where the reference describes it."""
    elements, seen = [], set()

    def is_body(element):
        return element.name == "body" or element.facets.get("alias") == "body"

    def visit(element, parents, card):
        tag = element.xml_name()
        parent = parents[-1] if parents else ""
        if parent in ("worldbody", "frame", "replicate"):  # they hold what a body holds
            parent = "body"
        path = f"{parent}/{tag}" if len(parents) > 1 and not is_body(element) else tag
        prefixes = [tag] if is_body(element) or len(parents) <= 1 else [f"{parent}-{tag}", tag]
        page = next((anchors[p] for p in prefixes if p in anchors), "")
        if is_body(element) and tag == "worldbody":
            page = anchors["body"]
        if element.name in seen:
            return
        seen.add(element.name)
        attributes = []
        for attr in schema.expanded_attrs(element):
            entry = describe_attribute(schema, attr, element)
            text = next((texts[f"{p}-{attr.name}"] for p in prefixes + SAME_AS.get(parent, [])
                         if f"{p}-{attr.name}" in texts), "")
            if text:
                entry["text"] = text
            attributes.append(entry)
        elements.append({"path": path, "tag": tag, "in": parent,
                         "count": card, "page": page, "attributes": attributes,
                         "children": [{"tag": schema.elements[c.name].xml_name(), "count": COUNT[c.card]}
                                      for c in element.children()]})
        children = [(child.name, COUNT[child.card]) for child in element.children()]
        if tag == "mujoco":  # the schema lists the top body as a body
            children.insert(0, ("worldbody", "any number"))
        # classes of defaults repeat elements that belong elsewhere
        for name, count in sorted(children, key=lambda child: child[0] == "default"):
            visit(schema.elements[name], parents + [tag], count)

    visit(schema.elements["mujoco"], [], "one")
    missing = set(schema.elements) - seen
    if missing:
        sys.exit(f"Elements without a description: {sorted(missing)}")
    return elements


# where the reference explains attributes that several elements share
SAME_AS = {"actuator": ["actuator-general"], "tendon": ["tendon-spatial"],
           "flexcomp": ["deformable-flex", "flex-contact", "flex-elasticity"]}
COUNT = {"?": "at most one", "!": "exactly one", "*": "any number", "R": "any number"}


def main():
    pages, anchors = make_pages()
    with open(os.path.join(ROOT, "doc", "XMLreference.rst"), encoding="utf-8") as file:
        texts = attribute_texts(file.read().split("\n"))
    schema = mjcf_schema.parse_file(os.path.join(ROOT, "src", "xml", "mjcf.schema"))
    elements = make_elements(schema, anchors, texts)
    with open(OUTPUT, "w", encoding="utf-8") as file:
        json.dump({"pages": pages, "anchors": anchors, "elements": elements}, file,
                  ensure_ascii=False, separators=(",", ":"))


if __name__ == "__main__":
    main()
