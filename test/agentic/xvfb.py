# Copyright 2026 Andrei Dimitrief-Jianu
# SPDX-License-Identifier: Apache-2.0
"""A virtual display for tests of the viewer."""

import contextlib
import os
import subprocess
import tempfile


@contextlib.contextmanager
def virtual_display(size="1400x860x24"):
    """Yields an environment in which windows open on a display of their own, with an empty profile
    folder.

    The Wayland variables have to go: GLFW would otherwise open its window on the desktop of whoever
    runs the test.
    """
    read, write = os.pipe()
    server = subprocess.Popen(["Xvfb", "-displayfd", str(write), "-screen", "0", size,
                               "-nolisten", "tcp"], pass_fds=[write], stderr=subprocess.DEVNULL)
    os.close(write)
    profile = tempfile.TemporaryDirectory(prefix="agentic-mujoco-profile-")
    try:
        with os.fdopen(read) as pipe:
            number = pipe.readline().strip()
        assert number, "Xvfb did not start"
        env = {name: value for name, value in os.environ.items() if name != "WAYLAND_DISPLAY"}
        env.update(DISPLAY=":" + number, XDG_SESSION_TYPE="x11", LIBGL_ALWAYS_SOFTWARE="1",
                   __GLX_VENDOR_LIBRARY_NAME="mesa", XDG_CONFIG_HOME=profile.name)
        yield env
    finally:
        server.terminate()
        server.wait()
        profile.cleanup()
