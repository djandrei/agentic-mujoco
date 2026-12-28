#!/usr/bin/env python3
# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""Checks the four acceptance designs with DeepMind's own MuJoCo.

An agent that has only this server's tools makes each design from the request in
NAME/request.txt. This script then measures the result again, without this fork: it needs
the `mujoco` package from PyPI and has its own version of the controllers.

The folders here hold the designs made for the first release. The one with the
bracket needs the arm first: library_install universal_robots_ur5e.

Usage: verify.py arm|gripper|balancer|bracket FOLDER
"""

import itertools
import json
import math
import os
import sys

import mujoco
import numpy as np

name, folder = sys.argv[1:]
os.chdir(folder)
m = mujoco.MjModel.from_xml_path("main.xml")
d = mujoco.MjData(m)
problems = []


def require(what, value, good):
    print(f"{'ok  ' if good else 'FAIL'} {what}: {value}")
    if not good:
        problems.append(what)


def signal(c, t):
    """Value and slope of a table, or of a constant target."""
    if "times" not in c:
        return c["target"], 0.0
    times, values = c["times"], c["values"]
    if t >= times[-1] or t < times[0]:
        return (values[-1] if t >= times[-1] else values[0]), 0.0
    i = max(k for k in range(len(times)) if times[k] <= t)
    slope = (values[i + 1] - values[i]) / (times[i + 1] - times[i])
    return values[i] + slope * (t - times[i]), slope


def control(controllers):
    for c in controllers:
        t = d.time - c.get("fromS", 0)
        if t < 0 or d.time >= c.get("untilS", math.inf):
            continue
        if c["type"] == "stateFeedback":
            difference = np.zeros(m.nv)
            mujoco.mj_differentiatePos(m, difference, 1, np.array(c["qpos"], float), d.qpos)
            u = np.array(c["control"]) - np.array(c["gain"]) @ np.concatenate([difference, d.qvel])
            for actuator, value in zip(c["actuators"], u):
                d.actuator(actuator).ctrl = value
        elif c["type"] == "constant":
            d.actuator(c["actuator"]).ctrl = c["value"]
        elif c["type"] == "sine":
            d.actuator(c["actuator"]).ctrl = c.get("offset", 0) + c["amplitude"] * math.sin(
                2 * math.pi * c["frequencyHz"] * t + c.get("phaseRad", 0))
        elif c["type"] == "position" and "kp" in c:
            joint, target = d.joint(c["joint"]), signal(c, t)
            torque = c["kp"] * (target[0] - joint.qpos[0]) + c["kd"] * (target[1] - joint.qvel[0])
            if c.get("gravityCompensation", True):
                torque += joint.qfrc_bias[0] - joint.qfrc_passive[0]
            motor = m.actuator(c["actuator"])
            d.actuator(c["actuator"]).ctrl = torque / (motor.gear[0] * motor.gainprm[0])
        else:
            raise SystemExit(f"this script does not know the controller {c}")


def run(seconds, each):
    """Simulates; calls each() after every step."""
    controllers = json.load(open("controllers.json"))
    if isinstance(controllers, dict):
        controllers = controllers["controllers"]
    mujoco.mj_forward(m, d)
    while d.time < seconds:
        control(controllers)
        each(False)
        mujoco.mj_step(m, d)
        each(True)
    bad = sum(w.number for w in d.warning)
    require("warnings of the engine", bad, bad == 0)


def check_arm():
    angles, peak = {}, np.zeros(m.nu)
    joints = [m.joint(j).name for j in range(m.njnt)]
    load = [b for b in range(m.nbody) if abs(m.body_mass[b] - 0.5) < 1e-9]
    require("joints", joints, len(joints) == 2 and m.nv == 2)
    require("a load of 0.5 kg", [m.body(b).name for b in load], len(load) == 1)
    first = np.empty(3)
    held = []

    def each(after):
        if not after:
            if d.time == 0:
                first[:] = d.xpos[load[0]] - d.xanchor[0]
            return
        peak[:] = np.maximum(peak, np.abs(d.actuator_force))
        if d.time >= 2:
            held.append(d.qpos.copy())

    run(6, each)
    held = np.degrees(np.array(held))
    arm = d.xpos[load[0]] - d.xanchor[0]
    require("starts straight down, m", first.round(3), np.hypot(first[0], first[1]) < 0.05 and first[2] < -0.5)
    level = math.degrees(math.atan2(arm[2], np.hypot(arm[0], arm[1])))
    require("angle of the load above horizontal at the end, degrees", round(level, 2), abs(level) < 2)
    require("reach at the end, m", round(np.hypot(arm[0], arm[1]), 3), np.hypot(arm[0], arm[1]) > 0.55)
    goal = held[-1].round(0)
    require("largest error after 2 s, degrees", np.abs(held - goal).max(0).round(3),
            np.abs(held - goal).max() < 2 and set(np.abs(goal)) == {0, 90})
    limits = m.actuator_forcerange[:, 1]
    require("peak torque, N m", peak.round(3), True)
    require("share of the limit used", (peak / limits).round(3), (peak <= 0.7 * limits).all())


def check_gripper():
    gripper, cup = m.body("gripper").id, m.body("cup").id
    require("mass of the cup, kg", round(m.body_mass[cup], 4), abs(m.body_mass[cup] - 0.2) < 1e-3)
    require("friction of what touches it", m.geom_friction[:, 0].max(), m.geom_friction[:, 0].max() <= 1.0)
    speeds, places, touching = [], [], [math.inf]

    def each(after):
        if not after:
            return
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_XBODY, gripper, velocity, 0)
        speeds.append(velocity[3:])
        frame = d.xmat[gripper].reshape(3, 3)
        places.append(frame.T @ (d.xpos[cup] - d.xpos[gripper]))
        force = np.zeros(6)
        total = 0
        for i in range(d.ncon):
            if cup in m.geom_bodyid[d.contact[i].geom]:
                mujoco.mj_contactForce(m, d, i, force)
                total += force[0]
        if d.time > 0.5:
            touching[0] = min(touching[0], total)

    run(7, each)
    # change of the speed over 5 ms, so that no spike of one step counts
    step = max(1, round(0.005 / m.opt.timestep))
    speeds = np.array(speeds)
    acceleration = (speeds[step:] - speeds[:-step]) / (step * m.opt.timestep) / 9.81
    direction = np.abs(acceleration).max(0).argmax()
    sideways = acceleration[:, direction]
    swings = {side: [i for i in range(len(sideways)) if sideways[i] * side >= 1] for side in (1, -1)}
    require("direction of the shake", "xyz"[direction], direction != 2)
    require("peak acceleration, g", (round(sideways.min(), 3), round(sideways.max(), 3)),
            sideways.min() <= -1 and sideways.max() >= 1)
    for side, hits in swings.items():
        times = np.array(hits) * m.opt.timestep
        require(f"  1 g reached in direction {side:+d} over, s", round(times.max() - times.min(), 2),
                times.max() - times.min() >= 2.5 and np.diff(times).max() < 1)
    slip = np.linalg.norm(np.array(places) - places[0], axis=1).max() * 1000
    require("largest slip from the start, mm", round(slip, 3), slip < 2)
    require("smallest total grip after 0.5 s, N", round(touching[0], 2), touching[0] > 0)


def check_balancer():
    chassis, top = m.body("chassis").id, m.site("top").id
    mass = m.body_subtreemass[chassis]
    require("mass, kg", round(mass, 3), abs(mass - 3) < 0.3)
    push_at = 3.0
    tilt, height, away, motor = [], [], [], [0]
    start = []

    def each(after):
        if after:
            up = d.xmat[chassis].reshape(3, 3)[2, 2]
            tilt.append((d.time, math.degrees(math.acos(min(1, up)))))
            height.append(d.site_xpos[top][2])
            away.append(np.linalg.norm(d.xpos[chassis][:2] - start[0]))
            motor[0] = max(motor[0], np.abs(d.actuator_force).max())
            return
        if not start:
            start.append(d.xpos[chassis][:2].copy())
        d.qfrc_applied[:] = 0
        if push_at <= d.time < push_at + 0.1:
            # 20 N along the ground at the site itself, forward
            forward = d.xmat[chassis].reshape(3, 3)[:, 0] * [1, 1, 0]
            force = 20 * forward / np.linalg.norm(forward)
            mujoco.mj_applyFT(m, d, force, np.zeros(3), d.site_xpos[top], chassis, d.qfrc_applied)

    run(push_at + 10, each)
    before = max(a for t, a in tilt if t < push_at)
    require("largest tilt before the push, degrees", round(before, 2), before < 3)
    require("height of the top at the start, m", round(height[0], 3), 0.35 < height[0] < 0.45)
    require("largest tilt, degrees", round(max(a for _, a in tilt), 1), max(a for _, a in tilt) < 60)
    late = max(a for t, a in tilt if t > push_at + 5)
    require("largest tilt from 5 s after the push, degrees", round(late, 3), late < 3)
    require("farthest from the start, m", round(max(away), 3), max(away) < 1)
    require("at the end, m", round(away[-1], 3), away[-1] < 1)
    require("largest motor torque, N m", round(motor[0], 3), motor[0] <= m.actuator_forcerange[:, 1].max() + 1e-9)


def check_bracket():
    bracket = m.body("bracket").id
    ranges = json.load(open("working-range.json"))
    for joint, (low, high) in ranges.items():
        require(f"range of {joint}, degrees", round(math.degrees(high - low), 1), high - low >= math.radians(60))
    require("joints", len(ranges), len(ranges) == m.njnt == 6)
    own = [g for g in range(m.ngeom) if m.geom_bodyid[g] == bracket and m.geom_contype[g]]
    require("mass of the bracket, kg", round(m.body_mass[bracket], 4), True)
    require("shapes of the bracket that collide", len(own), len(own) > 0)
    # flat against the flange: the bracket's z axis is that of the arm's flange
    flange = m.body_parentid[bracket]
    require("carried by", m.body(flange).name, "wrist_3" in m.body(flange).name)
    # The library's simple shape of wrist 2 reaches the plane of the flange, so it touches
    # whatever is mounted there. MuJoCo leaves out such neighbours; use the drawn meshes.
    neighbour = m.body_parentid[flange]
    others = [g for g in range(m.ngeom) if m.geom_bodyid[g] not in (bracket, flange)
              and bool(m.geom_contype[g]) == (m.geom_bodyid[g] != neighbour)]
    low, high = np.array([ranges[m.joint(j).name] for j in range(6)]).T
    chance = np.random.default_rng(1)
    corners = [low + (high - low) * np.array(c) for c in itertools.product((0, 0.5, 1), repeat=6)]
    poses = corners + list(chance.uniform(low, high, (20000, 6)))
    contacts, closest = set(), {}
    for q in poses:
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_collision(m, d)
        for i in range(d.ncon):
            if d.contact[i].dist < 0:
                contacts.add(tuple(m.body(m.geom_bodyid[g]).name for g in d.contact[i].geom))
        for g in others if len(closest) < 1 or chance.random() < 0.2 else []:
            key = m.body(m.geom_bodyid[g]).name
            distance = min(mujoco.mj_geomDistance(m, d, o, g, 2, None) for o in own)
            closest[key] = min(closest.get(key, 2), distance)
    require(f"collisions in {len(poses)} poses", contacts or "none", not contacts)
    for key, distance in closest.items():
        require(f"bracket to {key}, mm", round(distance * 1000, 1), distance > 0)


{"arm": check_arm, "gripper": check_gripper, "balancer": check_balancer, "bracket": check_bracket}[name]()
sys.exit(1 if problems else 0)
