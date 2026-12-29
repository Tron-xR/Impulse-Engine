#pragma once

#include "engine/Math3D.h"
#include "engine/Polyhedron.h"

#include <memory>
#include <utility>
#include <vector>

enum class ShapeType {
    Sphere,
    Box,
    ConvexHull,
    Plane
};

class Shape {
public:
    virtual ~Shape() = default;
    virtual ShapeType type() const = 0;
    virtual Mat3 inertia(float mass) const = 0;
    // Boxes and hulls share one collision path through this geometry.
    virtual const Polyhedron* polyhedron() const { return nullptr; }
};

class SphereShape final : public Shape {
public:
    explicit SphereShape(float radius_) : radius(radius_) {}

    ShapeType type() const override { return ShapeType::Sphere; }
    Mat3 inertia(float mass) const override {
        return Mat3::identity() * (0.4f * mass * radius * radius);
    }

    float radius;
};

class BoxShape final : public Shape {
public:
    explicit BoxShape(const Vec3& half_extents_)
        : halfExtents(half_extents_), geometry_(makeBoxPolyhedron(half_extents_)) {}

    ShapeType type() const override { return ShapeType::Box; }
    Mat3 inertia(float mass) const override {
        const float a = halfExtents.x;
        const float b = halfExtents.y;
        const float c = halfExtents.z;
        return Mat3((mass / 3.0f) * (b * b + c * c), 0, 0,
                    0, (mass / 3.0f) * (a * a + c * c), 0,
                    0, 0, (mass / 3.0f) * (a * a + b * b));
    }
    const Polyhedron* polyhedron() const override { return &geometry_; }

    const Vec3 halfExtents;

private:
    Polyhedron geometry_;
};

// Vertices are re-centred on the centroid so that body.position is the centre
// of mass; `centroid` is where that centre was in the input coordinates.
class ConvexHullShape final : public Shape {
public:
    explicit ConvexHullShape(const std::vector<Vec3>& points)
        : geometry_(makeConvexHull(points)) {
        const MassProperties properties = massProperties(geometry_);
        centroid = properties.centroid;
        unit_inertia_ = properties.unitInertia;
        for (Vec3& vertex : geometry_.vertices) vertex -= centroid;
    }

    ShapeType type() const override { return ShapeType::ConvexHull; }
    Mat3 inertia(float mass) const override { return unit_inertia_ * mass; }
    const Polyhedron* polyhedron() const override { return &geometry_; }

    Vec3 centroid;

private:
    Polyhedron geometry_;
    Mat3 unit_inertia_;
};

// Infinite half-space through the body's position; `normal` is in world space.
class PlaneShape final : public Shape {
public:
    explicit PlaneShape(const Vec3& normal_) : normal(normal_.normalized()) {}

    ShapeType type() const override { return ShapeType::Plane; }
    Mat3 inertia(float) const override { return Mat3::zero(); }

    Vec3 normal;
};
