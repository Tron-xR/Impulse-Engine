#pragma once

#include "engine/Math3D.h"
#include "engine/Shape.h"

#include <memory>
#include <utility>

inline Mat3 makeBoxInertia(float mass, const Vec3& halfExtents) {
    float a = halfExtents.x, b = halfExtents.y, c = halfExtents.z;
    return Mat3(
        (1.0f / 3.0f) * mass * (b * b + c * c), 0, 0,
        0, (1.0f / 3.0f) * mass * (a * a + c * c), 0,
        0, 0, (1.0f / 3.0f) * mass * (a * a + b * b));
}

inline Mat3 makeSphereInertia(float mass, float radius) {
    float ij = (2.0f / 5.0f) * mass * radius * radius;
    return Mat3(ij, 0, 0, 0, ij, 0, 0, 0, ij);
}

class RigidBody {
public:
    Vec3 position;
    Quat orientation;

    Vec3 linearVelocity;
    Vec3 angularVelocity;

    float mass = 1.0f;
    float invMass = 1.0f;
    bool isStatic = false;

    Mat3 inertiaBody;
    Mat3 invInertiaBody;
    Mat3 invInertiaWorld;

    std::shared_ptr<Shape> shape;
    float restitution = 0.2f;
    float friction = 0.5f;
    float attractorStrength = 0.0f;

    Vec3 force;
    Vec3 torque;

    RigidBody(const Vec3& position_, const Quat& orientation_ = Quat::identity(),
              float mass_ = 1.0f, const Mat3& inertiaBody_ = Mat3::identity())
        : position(position_) {
        setOrientation(orientation_);
        setMassInertia(mass_, inertiaBody_);
    }

    void setMassInertia(float mass_, const Mat3& inertiaBody_) {
        mass = mass_;
        invMass = mass_ > 0.0f ? 1.0f / mass_ : 0.0f;
        isStatic = invMass == 0.0f;
        inertiaBody = inertiaBody_;
        invInertiaBody = isStatic ? Mat3::zero() : inertiaBody.inverse();
        updateInertiaWorld();
    }

    void setInertiaFromShape(float mass_, const Mat3& inertiaBody_) {
        setMassInertia(mass_, inertiaBody_);
    }

    void setShape(std::shared_ptr<Shape> shape_) {
        shape = std::move(shape_);
        if (shape) setMassInertia(mass, shape->inertia(mass));
    }

    void updateInertiaWorld() {
        Mat3 r = orientation.toMat3();
        invInertiaWorld = r * invInertiaBody * r.transpose();
    }

    void setOrientation(const Quat& q) {
        orientation = q.normalized();
        updateInertiaWorld();
    }

    void applyForce(const Vec3& f) { force += f; }
    void applyTorque(const Vec3& t) { torque += t; }
    void clearAccumulators() { force = Vec3::zero(); torque = Vec3::zero(); }

    bool isFinite() const {
        return position.isFinite() && linearVelocity.isFinite() &&
               angularVelocity.isFinite() && force.isFinite() && torque.isFinite() &&
               std::isfinite(orientation.w) && std::isfinite(orientation.x) &&
               std::isfinite(orientation.y) && std::isfinite(orientation.z);
    }
};
