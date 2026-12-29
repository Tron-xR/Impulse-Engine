#pragma once

#include "engine/RigidBody.h"

#include <cmath>

struct RayHit {
    RigidBody* body = nullptr;  // null when nothing was hit
    Vec3 point;
    Vec3 normal;
    float distance = 0.0f;

    explicit operator bool() const { return body != nullptr; }
};

// `direction` must be unit length. A ray that starts inside a shape misses it.
inline bool raycastBody(const RigidBody& body, const Vec3& origin, const Vec3& direction,
                        float max_distance, float& distance, Vec3& normal) {
    if (!body.shape) return false;
    if (body.shape->type() == ShapeType::Plane) {
        normal = static_cast<const PlaneShape&>(*body.shape).normal;
        const float height = (origin - body.position).dot(normal);
        const float approach = -direction.dot(normal);
        if (height < 0.0f || approach <= 1e-8f) return false;
        distance = height / approach;
        return distance <= max_distance;
    }
    if (body.shape->type() == ShapeType::Sphere) {
        const float radius = static_cast<const SphereShape&>(*body.shape).radius;
        const Vec3 offset = origin - body.position;
        const float along = offset.dot(direction);
        const float gap = offset.lengthSq() - radius * radius;
        const float discriminant = along * along - gap;
        if (gap < 0.0f || along > 0.0f || discriminant < 0.0f) return false;
        distance = -along - std::sqrt(discriminant);
        normal = (offset + direction * distance).normalized();
        return distance <= max_distance;
    }

    const Polyhedron& solid = *body.shape->polyhedron();
    const Vec3 start = body.toLocal(origin);
    const Vec3 heading = body.orientation.conjugate().rotate(direction);
    float enter = -1.0f, leave = max_distance;
    const Polyhedron::Face* entry = nullptr;
    for (const Polyhedron::Face& face : solid.faces) {
        const float height = (start - solid.vertices[face.loop[0]]).dot(face.normal);
        const float slope = heading.dot(face.normal);
        if (std::abs(slope) < 1e-8f) {
            if (height > 0.0f) return false;
            continue;
        }
        const float t = -height / slope;
        if (slope > 0.0f) {
            leave = std::fmin(leave, t);
        } else if (t > enter) {
            enter = t;
            entry = &face;
        }
        if (enter > leave) return false;
    }
    if (!entry || enter < 0.0f) return false;
    distance = enter;
    normal = body.orientation.rotate(entry->normal);
    return true;
}
