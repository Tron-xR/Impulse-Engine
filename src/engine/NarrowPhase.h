#pragma once

#include "engine/BroadPhase.h"
#include "engine/RigidBody.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

struct ManifoldPoint {
    Vec3 position;
    float separation = 0.0f;  // negative while the shapes overlap
};

struct Manifold {
    Vec3 normal;  // unit length, from the first body to the second
    std::array<ManifoldPoint, 4> points;
    int count = 0;

    void add(const Vec3& position, float separation) {
        points[count].position = position;
        points[count++].separation = separation;
    }
};

namespace narrow_phase_detail {

inline Vec3 closestOnSegment(const Vec3& p, const Vec3& a, const Vec3& b) {
    const Vec3 ab = b - a;
    const float t = (p - a).dot(ab) / std::max(ab.lengthSq(), 1e-12f);
    return a + ab * std::max(0.0f, std::min(t, 1.0f));
}

inline Vec3 closestOnFace(const Vec3& p, const Polyhedron& solid, const Polyhedron::Face& face) {
    const Vec3 projected = p - face.normal * (p - solid.vertices[face.loop[0]]).dot(face.normal);
    Vec3 best = projected;
    float best_distance = std::numeric_limits<float>::max();
    for (size_t i = 0; i < face.loop.size(); ++i) {
        const Vec3& a = solid.vertices[face.loop[i]];
        const Vec3& b = solid.vertices[face.loop[(i + 1) % face.loop.size()]];
        if ((projected - a).dot((b - a).cross(face.normal)) <= 0.0f) continue;
        const Vec3 candidate = closestOnSegment(p, a, b);
        const float distance = (candidate - p).lengthSq();
        if (distance < best_distance) {
            best_distance = distance;
            best = candidate;
        }
    }
    return best;
}

// Keeps the deepest point and the three that span the largest area around it.
inline void addReduced(Manifold& manifold, const std::vector<ManifoldPoint>& points) {
    if (points.size() <= 4) {
        for (const ManifoldPoint& p : points) manifold.add(p.position, p.separation);
        return;
    }
    const auto pick = [&](auto&& score) {
        size_t best = 0;
        for (size_t i = 1; i < points.size(); ++i)
            if (score(points[i]) > score(points[best])) best = i;
        manifold.add(points[best].position, points[best].separation);
        return points[best].position;
    };
    const Vec3 a = pick([](const ManifoldPoint& p) { return -p.separation; });
    const Vec3 b = pick([&](const ManifoldPoint& p) { return (p.position - a).lengthSq(); });
    const auto area = [&](const Vec3& s, const Vec3& e, const Vec3& p) {
        return (e - s).cross(p - s).dot(manifold.normal);
    };
    const Vec3 c = pick([&](const ManifoldPoint& p) { return std::abs(area(a, b, p.position)); });
    // Largest area outside the triangle, whichever way it winds.
    const float winding = area(a, b, c) >= 0.0f ? 1.0f : -1.0f;
    pick([&](const ManifoldPoint& p) {
        return -std::min({winding * area(a, b, p.position), winding * area(b, c, p.position),
                          winding * area(c, a, p.position)});
    });
}

inline bool sphereSphere(const RigidBody& a, const RigidBody& b, Manifold& manifold) {
    const float radius_a = static_cast<const SphereShape&>(*a.shape).radius;
    const float radius_b = static_cast<const SphereShape&>(*b.shape).radius;
    const Vec3 delta = b.position - a.position;
    const float distance = delta.length();
    const float separation = distance - radius_a - radius_b;
    if (separation > speculative_margin) return false;
    manifold.normal = distance > 1e-6f ? delta / distance : Vec3(1, 0, 0);
    manifold.add(a.position + manifold.normal * (radius_a + 0.5f * separation), separation);
    return true;
}

inline bool spherePlane(const RigidBody& sphere, const RigidBody& plane, Manifold& manifold) {
    const float radius = static_cast<const SphereShape&>(*sphere.shape).radius;
    const Vec3 up = static_cast<const PlaneShape&>(*plane.shape).normal;
    const float height = (sphere.position - plane.position).dot(up);
    if (height - radius > speculative_margin) return false;
    manifold.normal = -up;
    manifold.add(sphere.position - up * height, height - radius);
    return true;
}

inline bool spherePolyhedron(const RigidBody& sphere, const RigidBody& body, Manifold& manifold) {
    const float radius = static_cast<const SphereShape&>(*sphere.shape).radius;
    const Polyhedron& solid = *body.shape->polyhedron();
    const Vec3 center = body.toLocal(sphere.position);

    float face_distance = -std::numeric_limits<float>::max();
    const Polyhedron::Face* nearest = nullptr;
    for (const Polyhedron::Face& face : solid.faces) {
        const float distance = (center - solid.vertices[face.loop[0]]).dot(face.normal);
        if (distance > radius + speculative_margin) return false;
        if (distance > face_distance) {
            face_distance = distance;
            nearest = &face;
        }
    }

    Vec3 outward = nearest->normal;
    Vec3 surface = center - outward * face_distance;
    float distance = face_distance;
    if (face_distance > 1e-6f) {
        float best = std::numeric_limits<float>::max();
        for (const Polyhedron::Face& face : solid.faces) {
            if ((center - solid.vertices[face.loop[0]]).dot(face.normal) <= 0.0f) continue;
            const Vec3 candidate = closestOnFace(center, solid, face);
            const float candidate_distance = (center - candidate).lengthSq();
            if (candidate_distance < best) {
                best = candidate_distance;
                surface = candidate;
            }
        }
        distance = std::sqrt(best);
        if (distance > radius + speculative_margin) return false;
        outward = (center - surface) / distance;
    }
    manifold.normal = -body.orientation.rotate(outward);
    manifold.add(body.toWorld(surface), distance - radius);
    return true;
}

inline bool polyhedronPlane(const RigidBody& body, const RigidBody& plane, Manifold& manifold) {
    const Vec3 up = static_cast<const PlaneShape&>(*plane.shape).normal;
    std::vector<ManifoldPoint> points;
    for (const Vec3& local : body.shape->polyhedron()->vertices) {
        const Vec3 vertex = body.toWorld(local);
        const float height = (vertex - plane.position).dot(up);
        if (height <= speculative_margin) points.push_back({vertex - up * height, height});
    }
    if (points.empty()) return false;
    manifold.normal = -up;
    addReduced(manifold, points);
    return true;
}

// Polyhedron with its vertices and face normals rotated into world space.
struct WorldSolid {
    explicit WorldSolid(const RigidBody& body)
        : solid(*body.shape->polyhedron()), center(body.position) {
        const Mat3 rotation = body.orientation.toMat3();
        for (size_t i = 0; i < solid.vertices.size(); ++i)
            vertices[i] = center + rotation.transform(solid.vertices[i]);
        for (size_t i = 0; i < solid.faces.size(); ++i)
            normals[i] = rotation.transform(solid.faces[i].normal);
    }

    const Polyhedron& solid;
    Vec3 center;
    std::array<Vec3, max_hull_vertices> vertices;
    std::array<Vec3, max_hull_faces> normals;
};

struct FaceAxis {
    float separation = -std::numeric_limits<float>::max();
    size_t face = 0;
};

inline FaceAxis deepestFace(const WorldSolid& reference, const WorldSolid& other) {
    FaceAxis best;
    for (size_t face = 0; face < reference.solid.faces.size(); ++face) {
        const Vec3& normal = reference.normals[face];
        float support = std::numeric_limits<float>::max();
        for (size_t v = 0; v < other.solid.vertices.size(); ++v)
            support = std::min(support, normal.dot(other.vertices[v]));
        const float separation =
            support - normal.dot(reference.vertices[reference.solid.faces[face].loop[0]]);
        if (separation > best.separation) best = {separation, face};
        if (best.separation > speculative_margin) break;
    }
    return best;
}

struct EdgeAxis {
    float separation = -std::numeric_limits<float>::max();
    Vec3 normal;
    size_t edgeA = 0;
    size_t edgeB = 0;
};

// Only edge pairs whose normal arcs cross on the Gauss map can form a face of
// the Minkowski difference, so all other pairs are skipped without projection.
inline EdgeAxis deepestEdgePair(const WorldSolid& a, const WorldSolid& b) {
    EdgeAxis best;
    for (size_t i = 0; i < a.solid.edges.size(); ++i) {
        const Polyhedron::Edge& edge_a = a.solid.edges[i];
        const Vec3& a1 = a.normals[edge_a.faceA];
        const Vec3& a2 = a.normals[edge_a.faceB];
        const Vec3 arc_a = a2.cross(a1);
        const Vec3& start_a = a.vertices[edge_a.start];
        const Vec3 direction_a = a.vertices[edge_a.end] - start_a;
        for (size_t j = 0; j < b.solid.edges.size(); ++j) {
            const Polyhedron::Edge& edge_b = b.solid.edges[j];
            const Vec3 b1 = -b.normals[edge_b.faceA];
            const Vec3 b2 = -b.normals[edge_b.faceB];
            const float b1_side = b1.dot(arc_a);
            const float b2_side = b2.dot(arc_a);
            if (b1_side * b2_side >= 0.0f) continue;
            const Vec3 arc_b = b2.cross(b1);
            const float a1_side = a1.dot(arc_b);
            const float a2_side = a2.dot(arc_b);
            if (a1_side * a2_side >= 0.0f || b1_side * a2_side <= 0.0f) continue;

            const Vec3& start_b = b.vertices[edge_b.start];
            const Vec3 direction_b = b.vertices[edge_b.end] - start_b;
            Vec3 normal = direction_a.cross(direction_b);
            const float length = normal.length();
            if (length < 1e-3f * direction_a.length() * direction_b.length()) continue;
            normal = normal / length;
            if (normal.dot(start_a - a.center) < 0.0f) normal = -normal;
            const float separation = normal.dot(start_b - start_a);
            if (separation > best.separation) best = {separation, normal, i, j};
        }
    }
    return best;
}

inline void addEdgeContact(const WorldSolid& a, const WorldSolid& b, const EdgeAxis& axis,
                           Manifold& manifold) {
    const Polyhedron::Edge& edge_a = a.solid.edges[axis.edgeA];
    const Polyhedron::Edge& edge_b = b.solid.edges[axis.edgeB];
    const Vec3 p = a.vertices[edge_a.start], u = a.vertices[edge_a.end] - p;
    const Vec3 q = b.vertices[edge_b.start], v = b.vertices[edge_b.end] - q;
    const float uu = u.dot(u), uv = u.dot(v), vv = v.dot(v);
    const Vec3 offset = p - q;
    float s = (uv * v.dot(offset) - vv * u.dot(offset)) / (uu * vv - uv * uv);
    s = std::max(0.0f, std::min(s, 1.0f));
    const Vec3 on_a = p + u * s;
    const Vec3 on_b = closestOnSegment(on_a, q, q + v);
    manifold.normal = axis.normal;
    manifold.add((on_a + on_b) * 0.5f, axis.separation);
}

// Clips the most opposed face of `other` against the side planes of the reference face.
inline void addFaceContacts(const WorldSolid& reference, const WorldSolid& other, size_t face,
                            Manifold& manifold) {
    const Vec3& normal = reference.normals[face];
    size_t incident = 0;
    for (size_t i = 1; i < other.solid.faces.size(); ++i)
        if (other.normals[i].dot(normal) < other.normals[incident].dot(normal)) incident = i;

    std::vector<Vec3> polygon, clipped;
    for (int index : other.solid.faces[incident].loop) polygon.push_back(other.vertices[index]);
    const std::vector<int>& loop = reference.solid.faces[face].loop;
    for (size_t i = 0; i < loop.size() && !polygon.empty(); ++i) {
        const Vec3& start = reference.vertices[loop[i]];
        const Vec3 outward = (reference.vertices[loop[(i + 1) % loop.size()]] - start).cross(normal);
        clipped.clear();
        for (size_t k = 0; k < polygon.size(); ++k) {
            const Vec3& p = polygon[k];
            const Vec3& next = polygon[(k + 1) % polygon.size()];
            const float distance = (p - start).dot(outward);
            const float next_distance = (next - start).dot(outward);
            if (distance <= 0.0f) clipped.push_back(p);
            if ((distance < 0.0f && next_distance > 0.0f) || (distance > 0.0f && next_distance < 0.0f))
                clipped.push_back(p + (next - p) * (distance / (distance - next_distance)));
        }
        polygon.swap(clipped);
    }

    std::vector<ManifoldPoint> points;
    for (const Vec3& p : polygon) {
        const float separation = (p - reference.vertices[loop[0]]).dot(normal);
        if (separation <= speculative_margin)
            points.push_back({p - normal * (0.5f * separation), separation});
    }
    addReduced(manifold, points);
}

inline bool polyhedronPolyhedron(const RigidBody& body_a, const RigidBody& body_b, Manifold& manifold) {
    const WorldSolid a(body_a), b(body_b);
    const FaceAxis face_a = deepestFace(a, b);
    if (face_a.separation > speculative_margin) return false;
    const FaceAxis face_b = deepestFace(b, a);
    if (face_b.separation > speculative_margin) return false;
    const EdgeAxis edge = deepestEdgePair(a, b);
    if (edge.separation > speculative_margin) return false;

    // The bias stops the chosen feature from flipping between near-equal axes.
    constexpr float bias = 0.001f;
    if (edge.separation > std::max(face_a.separation, face_b.separation) + bias) {
        addEdgeContact(a, b, edge, manifold);
    } else if (face_b.separation > face_a.separation + bias) {
        manifold.normal = -b.normals[face_b.face];
        addFaceContacts(b, a, face_b.face, manifold);
    } else {
        manifold.normal = a.normals[face_a.face];
        addFaceContacts(a, b, face_a.face, manifold);
    }
    return manifold.count > 0;
}

}

// Fills `manifold` and returns true when the bodies touch or nearly touch.
inline bool collide(const RigidBody& a, const RigidBody& b, Manifold& manifold) {
    using namespace narrow_phase_detail;
    const auto rank = [](const RigidBody& body) {
        return body.shape->polyhedron() ? 1 : body.shape->type() == ShapeType::Plane ? 2 : 0;
    };
    const int rank_a = rank(a), rank_b = rank(b);
    if (rank_a > rank_b) {
        const bool hit = collide(b, a, manifold);
        manifold.normal = -manifold.normal;
        return hit;
    }
    if (rank_a == 2) return false;
    if (rank_b == 2) return rank_a == 0 ? spherePlane(a, b, manifold) : polyhedronPlane(a, b, manifold);
    if (rank_a == 1) return polyhedronPolyhedron(a, b, manifold);
    return rank_b == 0 ? sphereSphere(a, b, manifold) : spherePolyhedron(a, b, manifold);
}
