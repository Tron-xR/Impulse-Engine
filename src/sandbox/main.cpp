#include "sandbox/ScenarioLibrary.h"

#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

void printUsage(const char* executable) {
    std::cout << "Usage: " << executable
              << " [--list] [--scenario INDEX] [--steps COUNT] [--broad-phase grid|brute]\n";
}

bool parseUnsigned(const char* value, unsigned long& result) {
    char* end = nullptr;
    result = std::strtoul(value, &end, 10);
    return end != value && *end == '\0';
}

}

int main(int argc, char** argv) {
    unsigned long scenario_index = static_cast<unsigned long>(ScenarioId::BoxStack);
    unsigned long steps = 600;
    BroadPhaseMode broad_phase_mode = BroadPhaseMode::SpatialGrid;
    const char* broad_phase_name = "grid";
    bool list_scenarios = false;

    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--list") {
            list_scenarios = true;
        } else if (argument == "--scenario" && index + 1 < argc) {
            if (!parseUnsigned(argv[++index], scenario_index)) {
                printUsage(argv[0]);
                return 2;
            }
        } else if (argument == "--steps" && index + 1 < argc) {
            if (!parseUnsigned(argv[++index], steps) || steps == 0) {
                printUsage(argv[0]);
                return 2;
            }
        } else if (argument == "--broad-phase" && index + 1 < argc) {
            const std::string mode = argv[++index];
            if (mode == "grid") {
                broad_phase_mode = BroadPhaseMode::SpatialGrid;
                broad_phase_name = "grid";
            } else if (mode == "brute") {
                broad_phase_mode = BroadPhaseMode::BruteForce;
                broad_phase_name = "brute force";
            } else {
                printUsage(argv[0]);
                return 2;
            }
        } else {
            printUsage(argv[0]);
            return 2;
        }
    }

    const auto& definitions = scenarioDefinitions();
    if (list_scenarios) {
        for (size_t index = 0; index < definitions.size(); ++index)
            std::cout << index << ": " << definitions[index].name << '\n';
        return 0;
    }
    if (scenario_index >= definitions.size()) {
        std::cerr << "Scenario index is out of range. Use --list to see available scenarios.\n";
        return 2;
    }

    World world;
    loadScenario(world, definitions[scenario_index].id);
    world.setBroadPhaseMode(broad_phase_mode);
    constexpr float fixed_step = 1.0f / 120.0f;
    StepTimings phase_totals;
    const auto start = std::chrono::steady_clock::now();
    for (unsigned long step = 0; step < steps; ++step) {
        world.step(fixed_step);
        const StepTimings& timings = world.lastStepTimings();
        phase_totals.integrationMilliseconds += timings.integrationMilliseconds;
        phase_totals.broadPhaseMilliseconds += timings.broadPhaseMilliseconds;
        phase_totals.narrowPhaseMilliseconds += timings.narrowPhaseMilliseconds;
        phase_totals.solverMilliseconds += timings.solverMilliseconds;
    }
    const auto finish = std::chrono::steady_clock::now();
    const double elapsed_ms = std::chrono::duration<double, std::milli>(finish - start).count();
    const StabilityReport report = world.stability();

    const size_t body_count = world.bodyCount();
    const size_t brute_force_pairs = body_count * (body_count > 0 ? body_count - 1 : 0) / 2;
    std::cout << std::fixed << std::setprecision(4)
              << "Scenario: " << definitions[scenario_index].name << '\n'
              << "Broad phase: " << broad_phase_name << '\n'
              << "Bodies: " << world.bodyCount() << '\n'
              << "Candidate pairs: " << world.lastCandidatePairCount() << " of "
              << brute_force_pairs << " brute-force pairs\n"
              << "Steps: " << steps << " (" << steps * fixed_step << " simulated seconds)\n"
              << "Elapsed: " << elapsed_ms << " ms ("
              << elapsed_ms / steps << " ms/step)\n"
              << "Average phases (ms): integration " << phase_totals.integrationMilliseconds / steps
              << ", broad phase " << phase_totals.broadPhaseMilliseconds / steps
              << ", narrow phase " << phase_totals.narrowPhaseMilliseconds / steps
              << ", solver " << phase_totals.solverMilliseconds / steps << '\n'
              << "Stability: " << (report.valid ? "valid" : "unstable")
              << ", non-finite bodies: " << report.nonFiniteBodies
              << ", out-of-range bodies: " << report.outOfRangeBodies
              << ", max quaternion norm drift: " << report.maxNormDrift << '\n';
    return report.valid ? 0 : 1;
}
