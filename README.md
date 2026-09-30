# Impulse Engine

Impulse Engine is a C++17 3D rigid-body simulation prototype. Its physics
core remains headless and includes quaternion body orientation, body/world
inertia transforms, gravity and point-force integration, sphere and box
contacts, static planes, friction, and a deterministic spatial-grid
broad-phase. On Windows, the sandbox provides an OpenGL wireframe view with
ImGui scenario and diagnostics panels; other platforms build the command-line
scenario runner.

The collision implementation is an early foundation: box-box contact
manifolds are approximate and convex hulls, a free-fly camera, and a modern
shader-based renderer are not implemented yet. See [06_ROADMAP.md](06_ROADMAP.md)
for the remaining milestones.

## Build

```bash
cmake -S . -B build -DBUILD_TESTING=ON -DBUILD_SANDBOX=ON
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

The project has no third-party runtime dependencies for the engine or
scenario runner.

## Run scenarios

```bash
./build/ImpulseSandbox --list
./build/ImpulseSandbox --scenario 2 --steps 600
```

On Windows, launch `build/Release/ImpulseSandbox.exe` (Visual Studio) or
`build/ImpulseSandbox.exe` (single-configuration generators) to open the
interactive window. Select scenarios from the ImGui panel, tune gravity,
pause, single-step, reset, and inspect per-phase timings and stability.

On non-Windows platforms, `ImpulseSandbox` runs in the terminal. Scenario
indexes are printed by `--list`; select `grid` or `brute` with
`--broad-phase` to compare modes.

## Layout

- `src/engine/` contains the headless math, shapes, rigid bodies, and world.
- `src/sandbox/` contains named scenarios and the command-line runner.
- `src/tests/unit_tests/` contains the unit test executable.
- Root-level numbered Markdown files describe scope, architecture, testing,
  workflow, and roadmap.
