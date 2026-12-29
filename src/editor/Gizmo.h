#pragma once

#include "engine/Math3D.h"

#include <cmath>

// Where along the line `point + t * axis` the ray passes closest.
// False when the ray runs almost parallel to the axis.
inline bool closestOnAxis(const Vec3& origin, const Vec3& ray, const Vec3& point, const Vec3& axis, float& t) {
    const Vec3 offset = point - origin;
    const float along = axis.dot(ray);
    const float denominator = 1.0f - along * along;
    if (denominator < 1e-3f) return false;
    t = (along * ray.dot(offset) - axis.dot(offset)) / denominator;
    return true;
}

// Angle around `axis` where the ray crosses the plane through `center`.
inline bool angleOnPlane(const Vec3& origin, const Vec3& ray, const Vec3& center, const Vec3& axis, float& angle) {
    const float slope = ray.dot(axis);
    if (std::abs(slope) < 1e-3f) return false;
    const float distance = (center - origin).dot(axis) / slope;
    if (distance < 0.0f) return false;
    Vec3 u, v;
    makeTangents(axis, u, v);
    const Vec3 arm = origin + ray * distance - center;
    angle = std::atan2(arm.dot(v), arm.dot(u));
    return true;
}

// Euler angles in radians, applied in the order Z, X, Y.
inline Vec3 toEuler(const Quat& q) {
    const Mat3 m = q.toMat3();
    return Vec3(std::asin(std::fmax(-1.0f, std::fmin(-m.at(1, 2), 1.0f))),
                std::atan2(m.at(0, 2), m.at(2, 2)), std::atan2(m.at(1, 0), m.at(1, 1)));
}

inline Quat fromEuler(const Vec3& euler) {
    return Quat::fromAxisAngle(Vec3(0, 1, 0), euler.y) * Quat::fromAxisAngle(Vec3(1, 0, 0), euler.x) *
           Quat::fromAxisAngle(Vec3(0, 0, 1), euler.z);
}
