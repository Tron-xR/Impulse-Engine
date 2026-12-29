#pragma once

#include "engine/World.h"
#include "render/OrbitCamera.h"

struct ViewOptions {
    bool grid = true;
    bool shadows = true;
    bool joints = true;
    bool contacts = false;
    bool bounds = false;
    bool wireframe = false;
};

// Draws into the given window rectangle (pixels, origin at the bottom left) and
// leaves all OpenGL state as it was, so it can run in the middle of UI drawing.
void renderScene(const World& world, const OrbitCamera& camera, const ViewOptions& options,
                 const RigidBody* selected, int x, int y, int width, int height);
