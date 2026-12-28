# Connecting an agent

`agentic-mujoco` below is the AppImage of a release (`chmod +x` it first) or
`build/agentic/bin/agentic-mujoco` of your own build.

## Claude Code, without a window

Claude Code starts the server itself and talks to it over standard input and
output:

```bash
claude mcp add mujoco -- /path/to/agentic-mujoco --mcp-stdio --project /path/to/project
```

The project folder must exist. Without `--project` the agent chooses one with
`project_open`.

## Claude Code with the viewer

Start the viewer, which also serves the agent:

```bash
agentic-mujoco --project /path/to/project      # http://127.0.0.1:7647/mcp
```

It prints the command that connects Claude Code, with the access token of this
start:

```bash
claude mcp add --transport http mujoco http://127.0.0.1:7647/mcp --header "Authorization: Bearer <token>"
```

*Tokens* in the status bar adds and revokes tokens and copies this command.
*Pause agent* makes every call of the agent fail until you resume.

You only look; the agent works. You can turn the view, click a part to see its
properties, and replay the last run. The agent's own camera does not change.
`F11` hides all panels.

## HTTP without a window

```bash
agentic-mujoco --mcp-headless --mcp-port 7647 --mcp-token-file FILE --project /path/to/project
```

`FILE` appears once the server listens, readable by you only, and is removed
when the server ends. The token is then not printed. `SIGTERM` ends the server
in order: it stops the call in progress and exits with code 0.

Any MCP client that speaks stdio or Streamable HTTP works. Send
`Authorization: Bearer <token>` with every request.

## Good requests

Two prompts come with the server: `design-robot`, which leads an agent from a
request to a tested design, and `review-design`, which checks an existing one.
In Claude Code: `/mcp__mujoco__design-robot`.

Say what the robot must do in numbers: the load, the reach, the time, the margin
that the motors must keep. The agent can then prove each of them with a
simulation.
