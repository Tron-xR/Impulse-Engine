# Repository Guidelines

Read [ARCHITECTURE.md](ARCHITECTURE.md) for modules and invariants and
[FLOW.md](FLOW.md) for the order of a step before changing `src/engine`.

## Project Structure

- `src/engine/`: header-only physics core. **Zero rendering dependencies; it must
  build and run headlessly.** This boundary is what lets the tests run without a
  GPU and is not to be violated for convenience.
- `src/editor/`: `Editor.h` holds state and logic without UI code, `EditorUi` the
  ImGui panels.
- `src/render/`: Win32 window, OpenGL scene renderer and orbit camera.
- `src/sandbox/`: scenario library and command-line runner.
- `src/tests/`: unit, scenario and stress tests.
- `imgui/`, `glad/`: third-party code. Do not edit. `imgui/` is 1.91.8, docking
  branch, with a small MinGW patch in `backends/imgui_impl_win32.cpp`.

## Build and Test

- `cmake -S . -B build`
- `cmake --build build --config Release --parallel`
- `ctest --test-dir build -C Release -j 8 --output-on-failure`
- One group only: add `-L unit`, `-L scenario` or `-L stress`.
- Check rendering: `ImpulseSandbox.exe --scenario 12 --frames 200 --screenshot out.bmp`

Own code builds at `/W4` or `-Wall -Wextra`; keep it free of warnings.

## Build System Conventions

- **Fixed-timestep physics, variable-rate render.** The accumulator lives in the
  application, not in `World::step()`.
- **No external physics or math library** in `src/engine`. Collision and solver
  logic must be original.

## 3D-Specific Architecture Invariants

These are non-negotiable:

- **Quaternion hygiene.** Orientation is stored as a unit quaternion.
  Integrate angular velocity as `q' = normalize(q + 0.5 * dt * ω_quat * q)`
  — never accumulate raw Euler-angle increments, which drift and gimbal-lock.
  Norm drift (`|q| ≠ 1` beyond a small epsilon) is tracked as an explicit
  instability class (NFR-7), not folded into the generic NaN detector.
- **Inertia tensor frame discipline.** The inertia tensor is constant in
  body-local space; the world-space inverse inertia used in the solver is
  `R * I_body⁻¹ * Rᵀ`, recomputed from the current orientation each step (or
  cached and invalidated on rotation change). Never apply a body-frame
  inertia tensor directly to world-frame angular quantities — this
  distinction must be visible at the type level or in naming
  (`invInertiaBody` vs. `invInertiaWorld`), not just in a comment.
- **Bottleneck attribution over aggregate numbers.** If a scenario shows a
  low broad-phase optimization multiplier, diagnose *why* (broad-phase-bound
  vs. solver-bound vs. narrow-phase-bound) with real per-phase profiling
  before writing a number down — don't report an aggregate speedup without
  knowing what it means.
- **Branch before pivot.** Major scope changes (like 2D → 3D) are handled by
  branching the prior working implementation, not overwriting it in place.

## Coding Style & Naming Conventions

- C++17+, RAII, no raw owning pointers.
- `PascalCase` types, `camelCase` functions/methods, `snake_case` locals and
  paths.
- `clang-format`, formatting only changed lines.
- Test prefixes: `utest_*` (unit), `stest_*` (headless scenario/stress).

## Testing Guidelines

- Every new piece of physics ships with a unit test in the same change. Prefer
  checks against a formula over checks against recorded output.
- A new scenario goes into `ScenarioLibrary.h` and the `foreach` range in
  `CMakeLists.txt`. Its test asserts no NaN/Inf, no quaternion drift, grid and
  brute force agreeing bit for bit, and no body escaping a container.
- A bug fix starts with a test that fails.
- All tests must pass before a change is complete.

## Commit Guidelines

Short, imperative, capitalized subjects (e.g. `Add hinge joint`, `Fix inertia
frame mismatch in torque application`). Ask before adding a dependency or
breaking a rule in this file.

## Roles

Take the matching role for a task. Review your own change as the Reviewer last.

| Role | Owns | Always checks |
| --- | --- | --- |
| Solver | `World.h`, `ContactSolver.h`, `Joint.h` | Tall stack still sleeps, pendulum keeps its energy |
| Collision | `Polyhedron.h`, `NarrowPhase.h`, `BroadPhase.h`, `RayCast.h` | Normal goes from a to b, grid equals brute force |
| Editor | `src/editor/`, `src/render/` | `utest_editor_ui` covers the interaction, screenshots in edit and play mode |
| Performance | Any | Per-phase timings before and after, same scenario and machine |
| Reviewer | The whole diff | Rules in this file, missing tests, code that can be deleted |

## Ponytail

Follow [.agents/rules/ponytail.md](.agents/rules/ponytail.md) for every change:
understand first, then write the least code that fully solves the problem. It
comes from [Ponytail](https://github.com/DietrichGebert/ponytail) (MIT).

## Token-Saving Tools

Optional tools that each developer installs for themselves. Use one if it is
available, and never fail a task because it is missing.

| Tool | Type | Use it for |
| --- | --- | --- |
| [Caveman](https://github.com/JuliusBrussee/caveman) | Plugin, optional proxy | Short agent replies |
| [RTK](https://github.com/rtk-ai/rtk) | Command hook | Build, test and git output: `rtk git log` |
| [Headroom](https://github.com/headroomlabs-ai/headroom) | Local proxy | Long, tool-heavy sessions |
| [Context Mode](https://github.com/mksglu/context-mode) | Plugin | Very large tool results |
| [CodeGraph](https://github.com/colbymchenry/codegraph) | Local index | Finding callers: run `codegraph init` once |
| [Graphify](https://github.com/Graphify-Labs/graphify) | Knowledge graph | Questions across code and docs: `/graphify .` |

- RTK, Headroom and Context Mode all shrink tool output. Pick one, so output is
  not compressed twice.
- CodeGraph and Graphify overlap too. CodeGraph suits this repository better: it
  is small and changes often. Exclude `imgui/` from any index.
- Read failing test output and compiler errors uncompressed.
