#include "sandbox/ScenarioLibrary.h"

#include <cmath>
#include <iostream>

namespace {

bool isContainerScenario(ScenarioId id) {
    return id == ScenarioId::SpherePit || id == ScenarioId::HighRestitutionChaos ||
           id == ScenarioId::MixedShapesMosaic || id == ScenarioId::ExplosionImpulse;
}

}

int main() {
    int failures = 0;
    constexpr int steps = 600;
    constexpr float fixed_step = 1.0f / 120.0f;

    for (const ScenarioDefinition& scenario : scenarioDefinitions()) {
        World world;
        loadScenario(world, scenario.id);
        for (int step = 0; step < steps; ++step) world.step(fixed_step);

        const StabilityReport report = world.stability();
        if (!report.valid) {
            std::cerr << scenario.name << ": instability detected\n";
            ++failures;
        }
        if (report.maxNormDrift > report.driftTolerance) {
            std::cerr << scenario.name << ": quaternion drift exceeded tolerance\n";
            ++failures;
        }
        if (isContainerScenario(scenario.id)) {
            for (size_t index = 0; index < world.bodyCount(); ++index) {
                const RigidBody* body = world.body(index);
                if (body->isStatic) continue;
                if (std::abs(body->position.x) > 5.25f ||
                    std::abs(body->position.z) > 5.25f || body->position.y < -0.25f) {
                    std::cerr << scenario.name << ": body escaped the container at index "
                              << index << '\n';
                    ++failures;
                    break;
                }
            }
        }
    }

    std::cout << "Scenarios checked: " << scenarioDefinitions().size()
              << ", failures: " << failures << '\n';
    return failures == 0 ? 0 : 1;
}
