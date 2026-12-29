#pragma once

#include "engine/Math3D.h"

#include <algorithm>
#include <cmath>

// Camera circling a target point. Pure math, so it is testable without a window.
class OrbitCamera {
public:
    Vec3 target = Vec3(0, 2, 0);
    float yaw = 0.6f;
    float pitch = 0.35f;
    float distance = 16.0f;
    float halfFovTangent = 0.45f;  // vertical

    Vec3 forward() const {
        return Vec3(-std::sin(yaw) * std::cos(pitch), -std::sin(pitch), -std::cos(yaw) * std::cos(pitch));
    }
    Vec3 right() const { return Vec3(std::cos(yaw), 0, -std::sin(yaw)); }
    Vec3 up() const { return right().cross(forward()); }
    Vec3 position() const { return target - forward() * distance; }

    void orbit(float dx, float dy) {
        yaw -= dx * 0.006f;
        pitch = std::max(-1.5f, std::min(pitch + dy * 0.006f, 1.5f));
    }
    void pan(float dx, float dy) { target += (up() * dy - right() * dx) * (distance * 0.0012f); }
    void zoom(float notches) {
        distance = std::max(1.5f, std::min(distance * std::pow(0.88f, notches), 80.0f));
    }

    // Inverse of rayThrough; false for points behind the camera.
    bool project(const Vec3& point, float aspect, float& x, float& y) const {
        const Vec3 offset = point - position();
        const float depth = offset.dot(forward());
        if (depth < 0.05f) return false;
        x = offset.dot(right()) / (depth * halfFovTangent * aspect);
        y = offset.dot(up()) / (depth * halfFovTangent);
        return true;
    }

    // Screen coordinates run from -1 to 1, with y up.
    Vec3 rayThrough(float x, float y, float aspect) const {
        return (forward() + right() * (x * halfFovTangent * aspect) + up() * (y * halfFovTangent)).normalized();
    }
};
