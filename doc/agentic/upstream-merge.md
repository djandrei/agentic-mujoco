# Tracking upstream MuJoCo

Agentic-MuJoCo is a fork of https://github.com/google-deepmind/mujoco that
merges upstream `main` from time to time. To keep merges cheap, fork code lives
in its own folders and touches upstream files only where listed here. Keep this
list current.

## Branches

- `main` mirrors upstream exactly and never holds fork commits. It is only ever
  fast-forwarded, so it is always the merge base of the fork.
- `agentic` holds all fork work. It was created from upstream `f282b9457`
  (2026-12-23).
- What the fork changes: `git diff main...agentic`.
- Fork CI (`agentic-ci.yml`) runs on pushes and pull requests to `agentic`.
  Upstream's workflows run on `main`; disable the ones you do not want in the
  GitHub Actions settings of the fork, not in the files.

## Fork-only locations

| Path | Purpose |
|---|---|
| `agentic/` | The MCP server and the viewer |
| `test/agentic/` | End-to-end tests and fixture projects |
| `doc/agentic/` | Fork documentation |
| `scripts/agentic/` | Release scripts |
| `.github/workflows/agentic-*.yml` | Fork CI and releases |

## Changes to upstream files

| File | Change | Stage |
|---|---|---|
| `CMakeLists.txt` | `option(MUJOCO_BUILD_AGENTIC ... OFF)` beside the other options | 0 |
| `CMakeLists.txt` | `add_subdirectory(agentic)` under that option, before `MUJOCO_WITH_USD` | 0 |
| `README.md` | A section about the fork above upstream's text | 10 |

No engine source is changed. The fork uses MuJoCo's public C API only.

## Merge procedure

Merge at the end of a stage, never in the middle. Merge, do not rebase.

```bash
git fetch upstream
git switch agentic
git merge upstream/main
git fetch . upstream/main:main     # fast-forward the mirror; refuses anything else
cmake --build build/agentic
ctest --test-dir build/agentic -R '^agentic' --output-on-failure
```

Then compare the upstream tests with `baseline-tests.txt`, and check these
points, which depend on upstream behaviour:

- `SourceCheck` covers every file attribute in `src/xml/mjcf.schema` (a unit
  test fails if a new one appears).
- `XmlSource` agrees with tinyxml2 on every upstream XML file (a unit test).
- The structured error reader still recognises the compiler's messages (a unit
  test with broken models).
