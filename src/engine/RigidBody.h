#pragma once

#include "engine/Math3D.h"
#include "engine/Shape.h"

#include <cstdint>
#include <memory>
#include <string>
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
    bool isKinematic = false;  // moved only by its own velocity, never by contacts

    Mat3 inertiaBody;
    Mat3 invInertiaBody;
    Mat3 invInertiaWorld;

    std::shared_ptr<Shape> shape;
    std::string name;  // optional label for tools
    float restitution = 0.2f;
    float friction = 0.5f;
    float attractorStrength = 0.0f;
    float linearDamping = 0.0f;
    float angularDamping = 0.0f;
    bool allowSleep = true;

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
        invMass = mass_ > 0.0f && !isKinematic ? 1.0f / mass_ : 0.0f;
        isStatic = invMass == 0.0f && !isKinematic;
        inertiaBody = inertiaBody_;
        invInertiaBody = invMass == 0.0f ? Mat3::zero() : inertiaBody.inverse();
        updateInertiaWorld();
    }

    void setInertiaFromShape(float mass_, const Mat3& inertiaBody_) {
        setMassInertia(mass_, inertiaBody_);
    }

    void setShape(std::shared_ptr<Shape> shape_) {
        shape = std::move(shape_);
        if (shape) setMassInertia(mass, shape->inertia(mass));
    }

    void setKinematic() {
        isKinematic = true;
        setMassInertia(mass, inertiaBody);
    }

    bool isDynamic() const { return !isStatic && !isKinematic; }
    float effectiveInvMass() const { return isDynamic() ? invMass : 0.0f; }
    Mat3 effectiveInvInertia() const { return isDynamic() ? invInertiaWorld : Mat3::zero(); }

    Vec3 toWorld(const Vec3& local) const { return position + orientation.rotate(local); }
    Vec3 toLocal(const Vec3& world) const {
        return orientation.conjugate().rotate(world - position);
    }
    Vec3 velocityAt(const Vec3& point) const {
        return linearVelocity + angularVelocity.cross(point - position);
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
    void applyForceAt(const Vec3& f, const Vec3& point) {
        force += f;
        torque += (point - position).cross(f);
    }
    // Instant velocity change; `offset` runs from the centre of mass to the point.
    void applyImpulse(const Vec3& impulse, const Vec3& offset) {
        if (!isDynamic()) return;
        linearVelocity += impulse * invMass;
        angularVelocity += invInertiaWorld.transform(offset.cross(impulse));
    }
    // Same as applyImpulse, but moves the body instead of changing its velocity.
    void applyPositionImpulse(const Vec3& impulse, const Vec3& offset) {
        if (!isDynamic()) return;
        position += impulse * invMass;
        rotateBy(invInertiaWorld.transform(offset.cross(impulse)));
    }
    void rotateBy(const Vec3& small_rotation) {
        const Quat d = Quat(0.0f, small_rotation.x, small_rotation.y, small_rotation.z) * orientation;
        setOrientation(Quat(orientation.w + 0.5f * d.w, orientation.x + 0.5f * d.x,
                            orientation.y + 0.5f * d.y, orientation.z + 0.5f * d.z));
    }

    bool isSleeping() const { return sleeping_; }
    void wake() {
        sleeping_ = false;
        rest_time_ = 0.0f;
    }
    void clearAccumulators() { force = Vec3::zero(); torque = Vec3::zero(); }

    bool isFinite() const {
        return position.isFinite() && linearVelocity.isFinite() &&
               angularVelocity.isFinite() && force.isFinite() && torque.isFinite() &&
               std::isfinite(orientation.w) && std::isfinite(orientation.x) &&
               std::isfinite(orientation.y) && std::isfinite(orientation.z);
    }

private:
    friend class World;
    uint32_t id_ = 0;       // unique within its World, survives removals
    size_t index_ = 0;      // slot in World's body list, refreshed every step
    float rest_time_ = 0.0f;
    bool sleeping_ = false;
};
