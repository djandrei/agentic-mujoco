# Security and hosting

## What the server protects

| Boundary | Rule |
|---|---|
| Network | Listens on 127.0.0.1 only. Every request needs the token of this start; requests from web pages of other origins are refused |
| Files | Every path stays inside the project, after links are resolved. This includes the files that a model names: meshes, textures, included models |
| Downloads | `https` only, redirects included, with a size limit and a checksum for every file. Proxies are honoured |
| Code | No tool runs code. Controllers are data, and only MuJoCo's own plugins are loaded |
| Time and memory | Runs stop after a number of steps and a time, and recorded data is limited |

What it does not protect against:

- Another program of the same user can read the token file and the project.
- One compile of a model cannot be interrupted. A very large model can take long
  or use much memory, so a host should set its own limits, and kill the server
  when it does not end.
- The mesh and picture readers are MuJoCo's. Run the server in a container when
  the files come from people you do not trust.

## Running it for others

It is made for the hosting contract of Jigwork. `scripts/agentic/hosting-test.sh APPIMAGE` checks the rules in a
container without a network, with a read-only system and an ordinary user.

| | |
|---|---|
| Start | `--mcp-headless --mcp-port PORT --mcp-token-file FILE --project DIR`. The token file appears when the server is ready. A problem at the start ends it with an error on the first line |
| End | `SIGTERM`: exit code 0. It can be killed at any time: every saved file is then the old or the new one |
| Pictures | No display and no graphics card needed: OpenGL through EGL, which Mesa draws on the processor. Packages on Ubuntu: `libegl1 libegl-mesa0 libgl1 libopengl0 libgl1-mesa-dri`. `--require-capture` makes a missing one an error at the start; otherwise only the picture tools fail |
| Tools off | `AGENTIC_CAPABILITIES_OFF=network` removes the tools that download. `code` is accepted, and changes nothing because no tool runs code |
| Hosts | `hosts.json` lists every host that the tools connect to; the tool `version` reports them too |
| Proxy | `HTTPS_PROXY` and `NO_PROXY`. Only `http://` proxies |
| Size limit | `AGENTIC_MUJOCO_MAX_DOWNLOAD_MB` for one library, 256 when not set |
| Certificates | The AppImage finds those of the system. `SSL_CERT_FILE` chooses others |

Files are written only here:

| Place | What |
|---|---|
| The project folder | Models, libraries, exports, and the project's settings in `.mujoco-project.json`. A kill in the middle of saving can leave a hidden `.NAME.agentic-tmp-*` file, which can be deleted |
| `$XDG_CACHE_HOME`, or `~/.cache` | `mesa_shader_cache`, written by Mesa. `MESA_SHADER_CACHE_DISABLE=true` stops it |
| `$XDG_CONFIG_HOME/agentic-mujoco/viewer.ini` | The panels of the viewer; never without a window |
| The path of `--mcp-token-file` | The token |
