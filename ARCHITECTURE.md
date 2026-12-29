# Architecture

## Layers

```mermaid
flowchart TD
    App["src/render/Win32Sandbox.cpp: window and main loop"] --> Ui
    Ui["src/editor/EditorUi: panels"] --> Editor["src/editor/Editor.h: editor state"]
    Ui --> Render["src/render/SceneRenderer: OpenGL"]
    Editor --> Sandbox
    Render --> Engine
    CLI["src/sandbox/main.cpp: command line"] --> Sandbox
    Tests["src/tests"] --> Sandbox
    Tests --> Engine
    Tests --> Ui
    Sandbox["src/sandbox/ScenarioLibrary.h"] --> Engine["src/engine: physics core"]
```

Dependencies only point down. `src/engine` never includes anything from the
other folders, which is what lets every test run without a GPU.

## Engine modules

| File | Responsibility |
| --- | --- |
| `Math3D.h` | `Vec3`, `Mat3`, `Quat` |
| `Polyhedron.h` | Convex solids: hull building, mass properties |
| `Shape.h` | `SphereShape`, `BoxShape`, `ConvexHullShape`, `PlaneShape` |
| `RigidBody.h` | State, mass, forces, impulses, sleep flag |
| `BroadPhase.h` | Finds pairs whose bounding boxes overlap |
| `NarrowPhase.h` | `collide(a, b, manifold)`: exact contact points |
| `ContactSolver.h` | Impulses for one contact manifold |
| `Joint.h` | `BallJoint`, `HingeJoint`, `DistanceJoint` |
| `RayCast.h` | Ray against one body |
| `World.h` | Owns everything, runs the step, sleeping, events |

## Editor modules

| File | Responsibility |
| --- | --- |
| `editor/Editor.h` | Play state, snapshot, selection, picking, create and delete. No UI code |
| `editor/Gizmo.h` | Mouse-ray maths for the move and rotate handles |
| `editor/EditorUi.*` | Dockable panels, theme and input |
| `render/OrbitCamera.h` | Camera maths |
| `render/SceneRenderer.*` | Draws a world into a rectangle and restores OpenGL state |
| `render/Win32Sandbox.cpp` | Window, OpenGL context, main loop, command-line options |

Leaving Edit copies every body. Stop writes the copies back, removes bodies added
since, and clears stored impulses so the next run is identical. Joints are not part
of the copy, which is why bodies cannot be deleted while playing.

The scene is drawn by a callback inside the Viewport panel's draw list, so other
panels can float over it.

## Ownership

`World` owns bodies and joints through `unique_ptr`. The raw pointers it returns
stay valid until that body or joint is removed. Shapes are shared, so a thousand
equal boxes can use one `BoxShape`. Removing a body also removes its joints.

## Design decisions

**One polyhedron path.** Boxes and hulls both expose a `Polyhedron`, so there is
one separating-axis test and one clipping routine rather than one per shape pair.

**Contacts start 2 cm early.** A contact is created when shapes come within
`speculative_margin`. The solver lets them close the gap but not cross it.
Resting contacts therefore persist instead of flickering on and off.

**Warm starting.** Contacts inherit the previous step's impulses. Ten iterations
per step would not be enough to carry a ten-box stack from zero every time.

**Alternating sweeps.** The velocity solver visits contacts forwards, then
backwards. With one fixed direction, a ten-box tower swayed without ever settling.

**Position correction is separate.** Overlap is removed by moving bodies, not by
adding velocity, so it cannot inject energy.

**Restitution is the larger of the two values.** Friction is the geometric mean.
Approach speeds below 0.5 m/s do not bounce.

**Islands sleep together.** Bodies linked by contacts or joints form an island. It
sleeps once every member has been slow for half a second, and wakes on impact,
applied force, or removal of any body. Call `wakeAll()` after moving a static body.

## Invariants

- Orientation is a unit quaternion, renormalized on every change.
- `invInertiaBody` is in body space and `invInertiaWorld` in world space. The
  solver uses only the latter.
- Contact normals point from body `a` to body `b`.
- Candidate pairs are sorted before use, so hash order never affects results.
- A body with NaN state is left out of collision, so it cannot infect others.

## Performance

Release build, 120 steps per simulated second, average over 10 simulated seconds,
one thread, on the development PC:

| Scenario | Bodies | ms per step |
| --- | --- | --- |
| Sphere Pit | 155 | 0.26 |
| High-Restitution Chaos | 69 | 0.27 |
| Pyramid | 16 | 0.06 |

The broad phase takes most of the time in the first two. It rebuilds its grid
every step, so that is the first place to optimize.
