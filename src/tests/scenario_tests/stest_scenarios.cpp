#include "sandbox/ScenarioLibrary.h"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

bool isContainerScenario(ScenarioId id) {
    return id == ScenarioId::SpherePit || id == ScenarioId::HighRestitutionChaos ||
           id == ScenarioId::MixedShapesMosaic || id == ScenarioId::ExplosionImpulse ||
           id == ScenarioId::ConvexRubble || id == ScenarioId::SpinningPaddle;
}

// The grid is only an optimization: results must be bit-for-bit identical.
bool gridMatchesBruteForce(ScenarioId id) {
    World grid, brute;
    loadScenario(grid, id);
    loadScenario(brute, id);
    brute.setBroadPhaseMode(BroadPhaseMode::BruteForce);
    for (int step = 0; step < 240; ++step) {
        grid.step(1.0f / 120.0f);
        brute.step(1.0f / 120.0f);
    }
    for (size_t index = 0; index < grid.bodyCount(); ++index) {
        const Vec3 p = grid.body(index)->position, q = brute.body(index)->position;
        if (p.x != q.x || p.y != q.y || p.z != q.z) return false;
    }
    return true;
}

}

// Runs every scenario, or only the one whose index is given.
int main(int argc, char** argv) {
    const auto& all = scenarioDefinitions();
    size_t first = 0, last = all.size();
    if (argc > 1) {
        first = std::strtoul(argv[1], nullptr, 10);
        last = first + 1;
        if (last > all.size()) return 2;
    }
    int failures = 0;
    constexpr int steps = 600;
    constexpr float fixed_step = 1.0f / 120.0f;

    for (size_t current = first; current < last; ++current) {
        const ScenarioDefinition& scenario = all[current];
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
        if (!gridMatchesBruteForce(scenario.id)) {
            std::cerr << scenario.name << ": spatial grid and brute force diverged\n";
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

    std::cout << "Scenarios checked: " << last - first
              << ", failures: " << failures << '\n';
    return failures == 0 ? 0 : 1;
}
