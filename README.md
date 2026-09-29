# Impulse Engine

A real-time 3D rigid-body physics simulation engine written in C++ with
OpenGL rendering, structurally modeled on
[projectchrono/chrono](https://github.com/projectchrono/chrono).

Impulse Engine models 3D rigid-body dynamics under gravity and applied
forces/torques, detects and resolves collisions with an impulse-based
solver, and ships with an interactive sandbox for building and
stress-testing scenarios.

Impulse Engine provides:

- 3D rigid-body dynamics: position, quaternion orientation, linear/angular
  velocity, mass, body-frame inertia tensor
- broad-phase + narrow-phase collision detection for spheres, boxes (OBB),
  and convex polyhedra
- impulse-based collision response (sequential impulses) with restitution
  and Coulomb friction, including torque from off-center contacts
- a fixed-timestep simulation loop decoupled from render rate
- an interactive sandbox (ImGui + free camera) for spawning bodies, tuning
  parameters, and loading stress-test scenarios
- diagnostics: per-phase frame timing, live FPS/body/pair counts, and an
  instability detector covering both numerical blow-up *and* quaternion
  norm drift

**Permanently out of scope** (this is what keeps Impulse Engine a portfolio
rigid-body engine rather than a Chrono re-implementation): finite element
analysis, granular/DEM dynamics, fluid-solid interaction, a vehicle module,
sensor/ROS integration. See `docs/01_SCOPE_AND_REQUIREMENTS.md` §3.

This is a from-scratch implementation — no external physics library
(Bullet, PhysX, Chrono itself, etc.) is used for the simulation core.

> **Note:** this project pivoted from an earlier 2D implementation. That
> code is preserved on the `legacy-2d` branch rather than deleted — the
> broad-phase/solver lessons learned there (see its edge-case register)
> carry over conceptually even though the 3D math is a rewrite, not a port.

## Repository Structure

```
impulse-engine/
├── src/
│   ├── engine/          # Physics core: bodies, shapes, collision, solver, world (headless)
│   ├── render/          # OpenGL renderer: shapes, camera, debug overlays
│   ├── sandbox/         # Interactive ImGui application + scenario library
│   ├── diagnostics/     # Frame-time profiler, instability + norm-drift detector
│   └── tests/           # Unit tests (Catch2) + headless scenario/stress tests
├── data/                # Scenario configs, shaders, fonts/assets for ImGui
├── cmake/               # CMake helper modules
├── contrib/             # Third-party sources (GLFW, glad, ImGui, Catch2, a math lib if used)
├── docs/                # Design docs and module manuals
├── CMakeLists.txt
├── CMakePresets.json
└── AGENTS.md
```

## Documentation

| Doc | Purpose |
|---|---|
| [`docs/01_SCOPE_AND_REQUIREMENTS.md`](./docs/01_SCOPE_AND_REQUIREMENTS.md) | Functional/non-functional requirements, acceptance criteria, permanent out-of-scope list |
| [`docs/02_ARCHITECTURE.md`](./docs/02_ARCHITECTURE.md) | Engine module manual: 3D data flow, quaternion integration, inertia tensor handling, solver design |
| [`docs/03_USER_FLOW.md`](./docs/03_USER_FLOW.md) | Sandbox usage guide + 3D scenario library (also the stress-test suite) |
| [`docs/04_TESTING_AND_PROFILING.md`](./docs/04_TESTING_AND_PROFILING.md) | Test strategy, profiling methodology, edge-case register |
| [`docs/06_ROADMAP.md`](./docs/06_ROADMAP.md) | Milestones and future work |
| [`AGENTS.md`](./AGENTS.md) | Repository guidelines for contributors and coding agents |

## Build, Test, and Development

```bash
git submodule update --init --recursive
cmake -S . -B build -G Ninja -DBUILD_TESTING=ON -DBUILD_SANDBOX=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

`CMakePresets.json` defines `debug`, `release`, and `debug-asan` — prefer
`--preset=<name>` over hand-assembled flags.

```bash
./build/bin/ImpulseSandbox
```

## Agent Guidance

Read [`AGENTS.md`](./AGENTS.md) first. If using Claude Code locally:

```bash
ln -s AGENTS.md CLAUDE.md
```

## License

Not yet set — see `LICENSE`.
