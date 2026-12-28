Fixes and small additions from the first agents that used Agentic-MuJoCo on a
hosted server. Based on the same MuJoCo as 2026.12.1 (4.2.1, development version,
upstream commit `f282b9457`).

- **Pictures as files:** `view_capture`, `view_sequence` and `sim_plot` take a
  `path` to save the picture as a PNG file in the project too, and `replace` to
  overwrite one. These tools are therefore no longer announced as read-only, so
  some clients may ask before they call them.
- **Keyframes are in radians:** the server's instructions wrongly said that all
  angles in model files are in degrees by default. Only orientations and the
  `range`, `ref` and `springref` of joints are; keyframes and actuator ranges are
  always in radians. `model_check` has a new warning, `keyframe-degrees`, for
  keyframes that look as if they were written in degrees.
- **Periods:** `sim_data` takes `crossings`, a value, and gives the times at which
  each signal rises and falls through it, and the mean period.
- **Clearer message:** `check_clearance` says what to send with `lastRun`.

Known problem, also in 2026.12.1: `sim_plot` fails with an OpenGL error when the
picture leaves less than about 60 pixels of height for each plot.

Files: the source, and an AppImage for x86_64 Linux with glibc 2.35 or newer
(tested on Ubuntu 24.04 and Fedora). There is no build for Windows or macOS.
