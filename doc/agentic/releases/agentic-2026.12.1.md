The first release of Agentic-MuJoCo, based on MuJoCo 4.2.1 (development version,
upstream commit `f282b9457`).

- **Models:** write and check MJCF with errors by file and line, change
  attributes in place, inspect the model tree, import URDF files and CAD meshes.
- **Simulation:** runs with ready-made controllers, pushes and other events,
  recorded signals, plots, and computed gains for balancing.
- **Design checks:** motor torque, reach, clearance, stability, and sweeps over
  up to 200 variants.
- **Pictures:** views from any side and frames of a run, without a
  display or graphics card.
- **Library:** 74 robots of MuJoCo Menagerie, with their licences.
- **Manual:** MuJoCo's documentation and five design guides, searchable offline.
- **Viewer:** a window that shows what the agent does.

Files: the source, and an AppImage for x86_64 Linux with glibc 2.35 or newer
(tested on Ubuntu 24.04 and Fedora). There is no build for Windows or macOS.
