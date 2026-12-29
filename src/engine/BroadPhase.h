#pragma once

#include "engine/RigidBody.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

// Contacts are created slightly before shapes touch, which keeps resting
// contacts alive from step to step.
constexpr float speculative_margin = 0.02f;

enum class BroadPhaseMode {
    BruteForce,
    SpatialGrid
};

struct BodyPair {
    size_t first;
    size_t second;

    bool operator<(const BodyPair& other) const {
        return first < other.first || (first == other.first && second < other.second);
    }
    bool operator==(const BodyPair& other) const {
        return first == other.first && second == other.second;
    }
};

namespace broad_phase_detail {

struct Cell {
    int x;
    int y;
    int z;

    bool operator==(const Cell& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct CellHash {
    size_t operator()(const Cell& cell) const {
        uint64_t hash = static_cast<uint32_t>(cell.x) * 0x9e3779b185ebca87ULL;
        hash ^= static_cast<uint32_t>(cell.y) * 0xc2b2ae3d27d4eb4fULL;
        hash ^= static_cast<uint32_t>(cell.z) * 0x165667b19e3779f9ULL;
        return static_cast<size_t>(hash);
    }
};

struct Bounds {
    Vec3 minimum;
    Vec3 maximum;
};

inline bool boundsFor(const RigidBody& body, Bounds& bounds) {
    if (!body.shape || body.shape->type() == ShapeType::Plane) return false;
    if (const Polyhedron* solid = body.shape->polyhedron()) {
        const Mat3 rotation = body.orientation.toMat3();
        bounds.minimum = bounds.maximum = rotation.transform(solid->vertices[0]);
        for (const Vec3& vertex : solid->vertices) {
            const Vec3 v = rotation.transform(vertex);
            bounds.minimum = Vec3(std::min(bounds.minimum.x, v.x), std::min(bounds.minimum.y, v.y),
                                  std::min(bounds.minimum.z, v.z));
            bounds.maximum = Vec3(std::max(bounds.maximum.x, v.x), std::max(bounds.maximum.y, v.y),
                                  std::max(bounds.maximum.z, v.z));
        }
    } else {
        const float radius = static_cast<const SphereShape&>(*body.shape).radius;
        bounds.maximum = Vec3(radius, radius, radius);
        bounds.minimum = -bounds.maximum;
    }
    const Vec3 margin(speculative_margin, speculative_margin, speculative_margin);
    bounds.minimum += body.position - margin;
    bounds.maximum += body.position + margin;
    return true;
}

inline bool overlaps(const Bounds& a, const Bounds& b) {
    return a.minimum.x <= b.maximum.x && b.minimum.x <= a.maximum.x &&
           a.minimum.y <= b.maximum.y && b.minimum.y <= a.maximum.y &&
           a.minimum.z <= b.maximum.z && b.minimum.z <= a.maximum.z;
}

inline std::vector<BodyPair> candidatePairs(const std::vector<RigidBody*>& bodies,
                                             BroadPhaseMode mode, float cell_size = 1.0f) {
    std::vector<BodyPair> pairs;
    const auto add_pair = [&](size_t first, size_t second) {
        if (first == second) return;
        const RigidBody& a = *bodies[first];
        const RigidBody& b = *bodies[second];
        if (!a.isDynamic() && !b.isDynamic()) return;
        if (!a.shape || !b.shape) return;
        // A broken body must not spread NaN to its neighbours.
        if (!a.isFinite() || !b.isFinite()) return;
        if (first > second) std::swap(first, second);
        pairs.push_back({first, second});
    };

    if (mode == BroadPhaseMode::BruteForce || !(cell_size > 0.0f)) {
        for (size_t first = 0; first < bodies.size(); ++first)
            for (size_t second = first + 1; second < bodies.size(); ++second)
                add_pair(first, second);
        return pairs;
    }

    std::vector<Bounds> all_bounds(bodies.size());
    std::unordered_map<Cell, std::vector<size_t>, CellHash> grid;
    std::vector<size_t> planes;
    std::vector<size_t> oversized;
    for (size_t index = 0; index < bodies.size(); ++index) {
        const RigidBody& body = *bodies[index];
        if (!body.shape || !body.isFinite()) continue;
        if (body.shape->type() == ShapeType::Plane) {
            planes.push_back(index);
            continue;
        }

        Bounds& bounds = all_bounds[index];
        if (!boundsFor(body, bounds)) continue;
        const Vec3 low = bounds.minimum / cell_size;
        const Vec3 high = bounds.maximum / cell_size;
        constexpr float coordinate_limit = 1000000.0f;
        if (std::abs(low.x) > coordinate_limit || std::abs(low.y) > coordinate_limit ||
            std::abs(low.z) > coordinate_limit || std::abs(high.x) > coordinate_limit ||
            std::abs(high.y) > coordinate_limit || std::abs(high.z) > coordinate_limit) {
            oversized.push_back(index);
            continue;
        }
        const int min_x = static_cast<int>(std::floor(low.x));
        const int min_y = static_cast<int>(std::floor(low.y));
        const int min_z = static_cast<int>(std::floor(low.z));
        const int max_x = static_cast<int>(std::floor(high.x));
        const int max_y = static_cast<int>(std::floor(high.y));
        const int max_z = static_cast<int>(std::floor(high.z));
        const int64_t cell_count = static_cast<int64_t>(max_x - min_x + 1) *
                                    (max_y - min_y + 1) * (max_z - min_z + 1);
        if (cell_count > 4096) {
            oversized.push_back(index);
            continue;
        }
        for (int x = min_x; x <= max_x; ++x)
            for (int y = min_y; y <= max_y; ++y)
                for (int z = min_z; z <= max_z; ++z)
                    grid[{x, y, z}].push_back(index);
    }

    for (const auto& cell_entry : grid) {
        const std::vector<size_t>& occupants = cell_entry.second;
        for (size_t first = 0; first < occupants.size(); ++first)
            for (size_t second = first + 1; second < occupants.size(); ++second)
                if (overlaps(all_bounds[occupants[first]], all_bounds[occupants[second]]))
                    add_pair(occupants[first], occupants[second]);
    }
    for (size_t plane : planes)
        for (size_t index = 0; index < bodies.size(); ++index)
            if (bodies[index]->shape && bodies[index]->shape->type() != ShapeType::Plane)
                add_pair(plane, index);
    for (size_t large : oversized)
        for (size_t index = 0; index < bodies.size(); ++index)
            add_pair(large, index);

    // Hash-map order is unspecified; sorting keeps the simulation deterministic.
    std::sort(pairs.begin(), pairs.end());
    pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
    return pairs;
}

}
