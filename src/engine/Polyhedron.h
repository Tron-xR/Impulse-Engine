#pragma once

#include "engine/Math3D.h"

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

constexpr size_t max_hull_vertices = 64;
constexpr size_t max_hull_faces = 2 * max_hull_vertices - 4;

// Closed convex solid. Face loops are counter-clockwise seen from outside.
struct Polyhedron {
    struct Face {
        Vec3 normal;
        std::vector<int> loop;
    };
    struct Edge {
        int start, end;
        int faceA, faceB;
    };

    std::vector<Vec3> vertices;
    std::vector<Face> faces;
    std::vector<Edge> edges;
};

struct MassProperties {
    float volume = 0.0f;
    Vec3 centroid;
    Mat3 unitInertia;  // about the centroid, for a total mass of 1
};

namespace polyhedron_detail {

inline void buildEdges(Polyhedron& solid) {
    solid.edges.clear();
    for (size_t face = 0; face < solid.faces.size(); ++face) {
        const std::vector<int>& loop = solid.faces[face].loop;
        for (size_t i = 0; i < loop.size(); ++i) {
            const int start = loop[i];
            const int end = loop[(i + 1) % loop.size()];
            // The neighbouring face walks a shared edge in the opposite direction.
            auto twin = std::find_if(solid.edges.begin(), solid.edges.end(),
                [&](const Polyhedron::Edge& e) { return e.start == end && e.end == start; });
            if (twin != solid.edges.end()) twin->faceB = static_cast<int>(face);
            else solid.edges.push_back({start, end, static_cast<int>(face), -1});
        }
    }
}

// Convex outline (monotone chain) of coplanar points, dropping interior and collinear ones.
inline std::vector<int> convexLoop(const std::vector<Vec3>& points, std::vector<int> indices,
                                   const Vec3& normal, float tolerance) {
    Vec3 u, v;
    makeTangents(normal, u, v);
    std::sort(indices.begin(), indices.end(), [&](int l, int r) {
        const float lu = points[l].dot(u), ru = points[r].dot(u);
        return lu < ru || (lu == ru && points[l].dot(v) < points[r].dot(v));
    });
    const auto turns_left = [&](int a, int b, int c) {
        const Vec3 ab = points[b] - points[a];
        return ab.cross(points[c] - points[a]).dot(normal) > tolerance * ab.length();
    };
    std::vector<int> loop;
    const auto extend = [&](int index, size_t base) {
        while (loop.size() >= base + 2 &&
               !turns_left(loop[loop.size() - 2], loop.back(), index)) loop.pop_back();
        loop.push_back(index);
    };
    for (int index : indices) extend(index, 0);
    const size_t base = loop.size() - 1;
    for (size_t i = indices.size() - 1; i-- > 0;) extend(indices[i], base);
    loop.pop_back();
    return loop;
}

}

inline Polyhedron makeBoxPolyhedron(const Vec3& h) {
    Polyhedron box;
    for (int i = 0; i < 8; ++i)
        box.vertices.push_back(Vec3((i & 1) ? h.x : -h.x, (i & 2) ? h.y : -h.y,
                                    (i & 4) ? h.z : -h.z));
    box.faces = {{Vec3(-1, 0, 0), {0, 4, 6, 2}}, {Vec3(1, 0, 0), {1, 3, 7, 5}},
                 {Vec3(0, -1, 0), {0, 1, 5, 4}}, {Vec3(0, 1, 0), {2, 6, 7, 3}},
                 {Vec3(0, 0, -1), {0, 2, 3, 1}}, {Vec3(0, 0, 1), {4, 5, 7, 6}}};
    polyhedron_detail::buildEdges(box);
    return box;
}

// Throws std::invalid_argument when the points do not span a volume.
// shortcut: O(n^4) face search, switch to quickhull if max_hull_vertices grows.
inline Polyhedron makeConvexHull(const std::vector<Vec3>& input) {
    if (input.size() > max_hull_vertices)
        throw std::invalid_argument("convex hull: too many points");
    float extent = 0.0f;
    for (const Vec3& p : input) {
        if (!p.isFinite()) throw std::invalid_argument("convex hull: non-finite point");
        extent = std::max(extent, (p - input[0]).length());
    }
    const float tolerance = 1e-5f * extent;

    std::vector<Vec3> points;
    for (const Vec3& p : input) {
        const bool duplicate = std::any_of(points.begin(), points.end(), [&](const Vec3& q) {
            return (p - q).length() <= 4.0f * tolerance;
        });
        if (!duplicate) points.push_back(p);
    }

    Polyhedron hull;
    const int count = static_cast<int>(points.size());
    for (int i = 0; i < count; ++i)
        for (int j = i + 1; j < count; ++j)
            for (int k = j + 1; k < count; ++k) {
                Vec3 normal = (points[j] - points[i]).cross(points[k] - points[i]);
                if (normal.length() <= tolerance * extent) continue;
                normal = normal.normalized();
                float low = 0.0f, high = 0.0f;
                for (const Vec3& p : points) {
                    const float distance = (p - points[i]).dot(normal);
                    low = std::min(low, distance);
                    high = std::max(high, distance);
                }
                if (low >= -tolerance && high <= tolerance)
                    throw std::invalid_argument("convex hull: points are coplanar");
                if (low < -tolerance && high > tolerance) continue;
                if (high > tolerance) normal = -normal;

                std::vector<int> coplanar;
                for (int p = 0; p < count; ++p)
                    if (std::abs((points[p] - points[i]).dot(normal)) <= tolerance)
                        coplanar.push_back(p);
                const bool known = std::any_of(hull.faces.begin(), hull.faces.end(),
                    [&](const Polyhedron::Face& face) {
                        size_t shared = 0;
                        for (int p : coplanar)
                            shared += std::count(face.loop.begin(), face.loop.end(), p);
                        return shared >= 3;
                    });
                if (known) continue;
                std::vector<int> loop = polyhedron_detail::convexLoop(points, coplanar, normal, tolerance);
                if (loop.size() >= 3) hull.faces.push_back({normal, std::move(loop)});
            }
    if (hull.faces.size() < 4) throw std::invalid_argument("convex hull: points span no volume");

    std::vector<int> remap(points.size(), -1);
    for (Polyhedron::Face& face : hull.faces)
        for (int& index : face.loop) {
            if (remap[index] < 0) {
                remap[index] = static_cast<int>(hull.vertices.size());
                hull.vertices.push_back(points[index]);
            }
            index = remap[index];
        }
    polyhedron_detail::buildEdges(hull);
    for (const Polyhedron::Edge& edge : hull.edges)
        if (edge.faceB < 0) throw std::invalid_argument("convex hull: degenerate points");
    return hull;
}

// Sums signed tetrahedra between the first vertex and every face triangle.
inline MassProperties massProperties(const Polyhedron& solid) {
    const Vec3 origin = solid.vertices[0];
    float volume = 0.0f;
    Vec3 weighted;
    Mat3 second_moment;
    const auto add_outer = [&](const Vec3& v, float scale) {
        const float c[3] = {v.x, v.y, v.z};
        for (int row = 0; row < 3; ++row)
            for (int col = 0; col < 3; ++col) second_moment.at(row, col) += scale * c[row] * c[col];
    };
    for (const Polyhedron::Face& face : solid.faces)
        for (size_t i = 1; i + 1 < face.loop.size(); ++i) {
            const Vec3 a = solid.vertices[face.loop[0]] - origin;
            const Vec3 b = solid.vertices[face.loop[i]] - origin;
            const Vec3 c = solid.vertices[face.loop[i + 1]] - origin;
            const float determinant = a.dot(b.cross(c));
            const Vec3 sum = a + b + c;
            volume += determinant / 6.0f;
            weighted += sum * (determinant / 24.0f);
            for (const Vec3& v : {a, b, c, sum}) add_outer(v, determinant / 120.0f);
        }

    MassProperties result;
    result.volume = volume;
    if (!(volume > 0.0f)) return result;
    const Vec3 center = weighted / volume;
    result.centroid = origin + center;
    add_outer(center, -volume);
    const float trace = second_moment.at(0, 0) + second_moment.at(1, 1) + second_moment.at(2, 2);
    result.unitInertia = (Mat3::identity() * trace + second_moment * -1.0f) * (1.0f / volume);
    return result;
}
