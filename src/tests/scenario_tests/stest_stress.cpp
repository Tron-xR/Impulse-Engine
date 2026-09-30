#include "sandbox/ScenarioLibrary.h"

#include <cmath>
#include <iostream>

int main() {
    World world;
    loadScenario(world, ScenarioId::SpherePit);
    constexpr int steps = 1800;
    constexpr float fixed_step = 1.0f / 120.0f;

    for (int step = 0; step < steps; ++step) world.step(fixed_step);

    int failures = 0;
    const StabilityReport report = world.stability();
    if (!report.valid) {
        std::cerr << "Sphere Pit became numerically unstable\n";
        ++failures;
    }
    if (world.bodyCount() < 150) {
        std::cerr << "Stress scenario did not contain at least 150 bodies\n";
        ++failures;
    }
    for (size_t index = 0; index < world.bodyCount(); ++index) {
        const RigidBody* body = world.body(index);
        if (body->isStatic) continue;
        if (std::abs(body->position.x) > 5.25f ||
            std::abs(body->position.z) > 5.25f || body->position.y < -0.25f) {
            std::cerr << "Sphere Pit body escaped at index " << index << '\n';
            ++failures;
            break;
        }
    }

    std::cout << "Stress bodies: " << world.bodyCount() << ", steps: " << steps
              << ", failures: " << failures << '\n';
    return failures == 0 ? 0 : 1;
}
