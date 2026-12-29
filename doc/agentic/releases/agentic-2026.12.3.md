Clearer limits and messages, from further use of Agentic-MuJoCo by agents on a
hosted server. Based on the same MuJoCo as 2026.12.2 (4.2.1, development version,
upstream commit `f282b9457`).

- **Small plots:** `sim_plot` needs at least 100 x 100 pixels for each plot, and
  there is one plot for each unit. A smaller picture is refused with the size that
  is needed. Before, it failed with an OpenGL error or showed an empty plot without
  saying so. This was the known problem of 2026.12.2.
- **Runs stopped by their time limit:** the `notes` of `sim_run` say which
  `timeoutSeconds` applied, how much was simulated, and how to continue or allow
  more time.
- **Length of a run:** `sim_run` and `design_sweep` say in their descriptions that a
  run can take at most 20 million time steps. The limit is not new.
- **Large pictures:** when the picture of `view_sequence` would be too large, the
  message gives its size and the most that is possible, 4096 x 4096 pixels.

Files: the source, and an AppImage for x86_64 Linux with glibc 2.35 or newer
(tested on Ubuntu 24.04 and Fedora). There is no build for Windows or macOS.
