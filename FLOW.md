# Flow

## One physics step

`World::step(dt)` in `src/engine/World.h`:

```mermaid
flowchart TD
    A[Apply gravity, forces and damping to velocities] --> B[Broad phase: find candidate pairs]
    B --> C[Narrow phase: build contact manifolds]
    C --> D[Inherit last step's impulses]
    D --> E[Wake bodies touched by active ones]
    E --> F[Warm start, then 10 velocity iterations over joints and contacts]
    F --> G[Restitution, then begin/end events]
    G --> H[Move bodies with the solved velocities]
    H --> I[4 position iterations remove overlap and joint drift]
    I --> J[Put resting islands to sleep]
```

Velocities are solved before bodies move, so an approaching body is stopped at
the surface instead of being pushed back out afterwards.

## One sandbox frame

```mermaid
flowchart LR
    A[Window messages] --> B[Panel and mouse input] --> C[Zero or more fixed steps] --> D[Draw world] --> E[Draw panel] --> F[Swap buffers]
```

Rendering runs at any rate while physics always steps by 1/120 s:

```cpp
accumulator = std::min(accumulator + frame_time, 0.25f);  // drop time after a long stall
for (; accumulator >= fixed_step; accumulator -= fixed_step) world.step(fixed_step);
```

Dragging a body applies a damped spring force at the grabbed point before each
step, so dragged bodies still collide with everything.

## Life of a contact

```mermaid
stateDiagram-v2
    [*] --> Near: gap under 2 cm
    Near --> Touching: overlap or impulse (Begin event)
    Touching --> Near: no overlap, no impulse (End event)
    Touching --> [*]: shapes separate (End event)
    Near --> [*]: shapes separate
```

Read events after the step; they are replaced by the next one:

```cpp
world.step(dt);
for (const ContactEvent& event : world.contactEvents())
    if (event.type == ContactEvent::Type::Begin) playSound(event.a, event.b);
```

Removing a body drops its contacts without an End event.

## Narrow phase choice

| Pair | Method |
| --- | --- |
| Sphere with sphere or plane | Distance |
| Sphere with box or hull | Closest point on the solid, or nearest face if inside |
| Box or hull with plane | Every vertex near the plane, reduced to four |
| Box or hull with box or hull | Separating axes, then face clipping or an edge crossing |
