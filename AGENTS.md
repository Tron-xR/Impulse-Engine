# Repository Guidelines

## Developers vs. Users

Solo/portfolio project. `Developer` mode: modifying the engine itself
(`src/engine`, `src/render`, `src/sandbox`, `src/tests`) and its docs.
`User` mode: consuming Impulse Engine as a library from an external
project — no `template_project/` exists yet; don't build one before the
core engine (see Roadmap) is stable.

## Project Structure & Module Organization

- `src/engine/` — physics core: `RigidBody` (position, quaternion
  orientation, linear/angular velocity, mass, body-frame inertia tensor),
  `Shape` (`SphereShape`, `BoxShape`, `ConvexHullShape`), collision
  (`broadphase/`, `narrowphase/`), the impulse solver, and `World`.
  **Zero rendering dependencies — must build and run headlessly.**
- `src/render/` — OpenGL renderer: shape drawing, free-fly camera, debug
  overlay (AABBs, contact points/normals, angular-velocity vectors).
- `src/sandbox/` — application: window/context, ImGui panels, scenario
  library (`docs/03_USER_FLOW.md` §3).
- `src/diagnostics/` — frame-time profiler (per-phase timers) and the
  instability detector, which must check **both** numerical blow-up (NaN/
  Inf/threshold) **and** quaternion norm drift (NFR-7).
- `src/tests/unit_tests/` — Catch2 unit tests + headless scenario/stress
  tests.
- `data/`, `contrib/`, `docs/` — as in a standard Chrono-style layout.

The `src/engine` headless boundary is load-bearing: it's what lets the test
suite run without a GPU and is not to be violated for convenience.

## Build, Test, and Development Commands

- `git submodule update --init --recursive`
- `cmake -S . -B build -G Ninja -DBUILD_TESTING=ON -DBUILD_SANDBOX=ON`
- `cmake --build build -j`
- `ctest --test-dir build --output-on-failure`
- `CMakePresets.json`: `debug`, `release`, `debug-asan`
  (`-fsanitize=address,undefined` on Linux/Clang; `/RTC1` + debug heap on
  MSVC). Use `debug-asan` for anything that looks like memory corruption.

## Build System Conventions

- **Physics core stays headless.** Same rule as the prior 2D scope; do not
  relax it for the 3D rewrite.
- **Fixed-timestep physics, variable-rate render**, accumulator pattern
  lives in `src/sandbox`, not in `World::step()`.
- **No external physics library** in `src/engine`. A small header-only math
  library (vectors, quaternions, 3x3/4x4 matrices) is acceptable if it adds
  no runtime dependency; the collision and solver logic itself must be
  original.

## 3D-Specific Architecture Invariants

These are non-negotiable and apply to every milestone from M1 onward — see
`docs/02_ARCHITECTURE.md` for the full rationale:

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

- Every new piece of physics math ships with a unit test in the same PR,
  including quaternion integration and inertia-tensor transform tests
  specifically (these are the classes of bug that are easy to get subtly
  wrong in 3D and hard to catch visually).
- Headless scenario tests: every scenario in `docs/03_USER_FLOW.md` §3, run
  for a fixed step count, asserting no NaN/Inf, no quaternion norm drift
  beyond tolerance, and no body escaping a bounded container.
- Log new bugs found via sandbox testing in `docs/04_TESTING_AND_PROFILING.md`
  §5 with a regression test, before considering them fixed.
- `ctest --test-dir build --output-on-failure` must pass before any
  milestone is considered complete.

## Commit & Milestone Guidelines

Short, imperative, capitalized commit subjects (e.g. `Add quaternion norm-drift
detector`, `Fix inertia tensor frame mismatch in torque application`).
Commit at each milestone boundary (`docs/06_ROADMAP.md`) describing what
became true. If a milestone requires deviating from `docs/02_ARCHITECTURE.md`
or adding a dependency, stop and ask first.
