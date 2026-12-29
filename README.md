# Impulse Engine

A 3D rigid-body physics engine in C++17, written from scratch. The physics core
is header-only, has no dependencies, and runs without a window or GPU. A Windows
sandbox shows it in 3D and lets you grab, throw and shoot at things.

![Dominoes toppling around a ring](docs/images/dominoes.png)

| Rope bridge (ball joints) | Wrecking ball (distance joint) | Convex rubble (hulls) |
| --- | --- | --- |
| ![Rope bridge](docs/images/rope-bridge.png) | ![Wrecking ball](docs/images/wrecking-ball.png) | ![Convex rubble](docs/images/convex-rubble.png) |

## Features

- **Bodies:** dynamic, static and kinematic, with quaternion orientation, full
  inertia tensors and optional damping.
- **Shapes:** sphere, box, infinite plane, and convex hull built from up to 64
  points, with exact volume, centroid and inertia.
- **Collision:** spatial-grid broad phase, separating-axis tests on faces and
  edges, and clipped contact manifolds of up to four points.
- **Solver:** warm-started sequential impulses, Coulomb friction, restitution, and
  position correction that adds no energy.
- **Joints:** ball, hinge and distance.
- **Sleeping:** groups of touching bodies at rest stop costing solver time.
- **Queries:** raycasts, the contact list, and begin/end contact events.
- **Diagnostics:** per-phase timings and a detector for NaN, runaway values and
  quaternion drift.
- **Deterministic:** the same build and input give the same result, and the grid
  matches brute force bit for bit in every scenario.

## Build

You need CMake 3.16+ and a C++17 compiler.

```bash
cmake -S . -B build
cmake --build build --config Release --parallel
ctest --test-dir build -C Release -j 8 --output-on-failure
```

## Use the engine

```cpp
#include "engine/World.h"

World world;

auto ground = std::make_unique<RigidBody>(Vec3(0, 0, 0), Quat::identity(), 0.0f);  // mass 0 = static
ground->setShape(std::make_shared<PlaneShape>(Vec3(0, 1, 0)));
world.addBody(std::move(ground));

auto box = std::make_unique<RigidBody>(Vec3(0, 5, 0), Quat::identity(), 2.0f);     // 2 kg
box->setShape(std::make_shared<BoxShape>(Vec3(0.5f, 0.5f, 0.5f)));                 // half extents
RigidBody* falling = world.addBody(std::move(box));

for (int i = 0; i < 240; ++i) world.step(1.0f / 120.0f);
// falling->position is now resting on the ground

if (RayHit hit = world.raycast(Vec3(0, 10, 0), Vec3(0, -1, 0))) { /* hit.body, hit.point, hit.normal */ }
```

From another CMake project:

```cmake
add_subdirectory(Impulse-Engine)
target_link_libraries(my_game PRIVATE engine_core)
```

Step with a fixed time step; 1/120 s is what the tests use. [FLOW.md](FLOW.md)
shows the usual accumulator loop.

## Sandbox (Windows)

Run `build/Release/ImpulseSandbox.exe`.

| Input | Action |
| --- | --- |
| Left drag | Grab and pull a body |
| Right drag / middle drag / wheel | Orbit / pan / zoom |
| F | Fire a heavy ball |
| Space, `.` | Pause, single step |
| R, Tab | Reset, next scenario |

The panel switches between 16 scenarios, changes gravity, and shows contacts,
bounding boxes and timings. For an automated screenshot:

```bash
ImpulseSandbox.exe --scenario 14 --frames 110 --screenshot dominoes.bmp
```

A command-line runner works on every platform. It is called `ImpulseSandboxCLI`
on Windows and `ImpulseSandbox` elsewhere:

```bash
ImpulseSandboxCLI --list
ImpulseSandboxCLI --scenario 3 --steps 1200 --broad-phase brute
```

## Known limits

- No continuous collision: very fast, small bodies can pass through thin ones.
- No concave meshes, capsules or compound shapes.
- Gyroscopic torque is ignored, so a spinning asymmetric body does not wobble.
- Single-threaded.

## Documentation

- [ARCHITECTURE.md](ARCHITECTURE.md): modules, design decisions and invariants
- [FLOW.md](FLOW.md): what happens in a step, a frame and a contact's life
- [AGENTS.md](AGENTS.md): rules and tools for coding agents working here

The sandbox UI uses [Dear ImGui](imgui/LICENSE.txt) (MIT), included in `imgui/`.

Created by [Tron-xR](https://github.com/Tron-xR).
