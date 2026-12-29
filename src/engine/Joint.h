#pragma once

#include "engine/RigidBody.h"

#include <algorithm>

// Constraint between two bodies. Anchors are given in world space at creation
// time. Use a static body as one side to pin something to the world.
class Joint {
public:
    Joint(RigidBody& a_, RigidBody& b_) : a(a_), b(b_) {}
    virtual ~Joint() = default;

    virtual void prepare() = 0;  // builds masses and re-applies last step's impulse
    virtual void solveVelocity() = 0;
    virtual void solvePosition() = 0;
    virtual void resetImpulses() = 0;

    RigidBody& a;
    RigidBody& b;
    bool collideConnected = false;
};

namespace joint_detail {

// Maps an impulse at the anchors to the relative anchor velocity it causes.
inline Mat3 pointResponse(const RigidBody& a, const RigidBody& b, const Vec3& ra, const Vec3& rb) {
    const Mat3 sa = Mat3::skew(ra), sb = Mat3::skew(rb);
    return Mat3::identity() * (a.effectiveInvMass() + b.effectiveInvMass()) +
           (sa * a.effectiveInvInertia() * sa + sb * b.effectiveInvInertia() * sb) * -1.0f;
}

inline float axisResponse(const RigidBody& a, const RigidBody& b, const Vec3& ra, const Vec3& rb,
                          const Vec3& axis) {
    const Vec3 ca = ra.cross(axis), cb = rb.cross(axis);
    return a.effectiveInvMass() + b.effectiveInvMass() +
           ca.dot(a.effectiveInvInertia().transform(ca)) +
           cb.dot(b.effectiveInvInertia().transform(cb));
}

}

// Keeps two anchor points together; rotation stays free.
class BallJoint : public Joint {
public:
    BallJoint(RigidBody& a_, RigidBody& b_, const Vec3& anchor)
        : Joint(a_, b_), local_a_(a_.toLocal(anchor)), local_b_(b_.toLocal(anchor)) {}

    Vec3 anchorA() const { return a.toWorld(local_a_); }
    Vec3 anchorB() const { return b.toWorld(local_b_); }

    void prepare() override {
        ra_ = anchorA() - a.position;
        rb_ = anchorB() - b.position;
        mass_ = joint_detail::pointResponse(a, b, ra_, rb_).inverse();
        a.applyImpulse(-impulse_, ra_);
        b.applyImpulse(impulse_, rb_);
    }

    void solveVelocity() override {
        const Vec3 drift = b.linearVelocity + b.angularVelocity.cross(rb_) -
                           a.linearVelocity - a.angularVelocity.cross(ra_);
        const Vec3 impulse = mass_.transform(-drift);
        impulse_ += impulse;
        a.applyImpulse(-impulse, ra_);
        b.applyImpulse(impulse, rb_);
    }

    void solvePosition() override {
        const Vec3 ra = anchorA() - a.position;
        const Vec3 rb = anchorB() - b.position;
        const Vec3 error = b.position + rb - a.position - ra;
        const Vec3 impulse = joint_detail::pointResponse(a, b, ra, rb).inverse().transform(-error);
        a.applyPositionImpulse(-impulse, ra);
        b.applyPositionImpulse(impulse, rb);
    }

    void resetImpulses() override { impulse_ = Vec3::zero(); }

private:
    Vec3 local_a_, local_b_;
    Vec3 ra_, rb_;
    Mat3 mass_;
    Vec3 impulse_;
};

// Ball joint that also only allows rotation about one shared axis.
class HingeJoint final : public BallJoint {
public:
    HingeJoint(RigidBody& a_, RigidBody& b_, const Vec3& anchor, const Vec3& axis)
        : BallJoint(a_, b_, anchor),
          local_axis_a_(a_.orientation.conjugate().rotate(axis.normalized())),
          local_axis_b_(b_.orientation.conjugate().rotate(axis.normalized())) {}

    Vec3 axisA() const { return a.orientation.rotate(local_axis_a_); }
    Vec3 axisB() const { return b.orientation.rotate(local_axis_b_); }

    void prepare() override {
        BallJoint::prepare();
        makeTangents(axisA(), tangents_[0], tangents_[1]);
        for (int i = 0; i < 2; ++i) {
            const float response = twistResponse(tangents_[i]);
            angular_mass_[i] = response > 0.0f ? 1.0f / response : 0.0f;
            twist(tangents_[i] * angular_impulse_[i]);
        }
    }

    void solveVelocity() override {
        for (int i = 0; i < 2; ++i) {
            const float speed = (b.angularVelocity - a.angularVelocity).dot(tangents_[i]);
            const float impulse = -speed * angular_mass_[i];
            angular_impulse_[i] += impulse;
            twist(tangents_[i] * impulse);
        }
        BallJoint::solveVelocity();
    }

    void solvePosition() override {
        const Vec3 error = axisA().cross(axisB());
        const float response = twistResponse(error.normalized());
        if (response > 0.0f) {
            const Vec3 correction = error * (-1.0f / response);
            if (a.isDynamic()) a.rotateBy(a.invInertiaWorld.transform(-correction));
            if (b.isDynamic()) b.rotateBy(b.invInertiaWorld.transform(correction));
        }
        BallJoint::solvePosition();
    }

    void resetImpulses() override {
        BallJoint::resetImpulses();
        angular_impulse_[0] = angular_impulse_[1] = 0.0f;
    }

private:
    float twistResponse(const Vec3& axis) const {
        return axis.dot((a.effectiveInvInertia() + b.effectiveInvInertia()).transform(axis));
    }
    void twist(const Vec3& impulse) {
        a.angularVelocity -= a.effectiveInvInertia().transform(impulse);
        b.angularVelocity += b.effectiveInvInertia().transform(impulse);
    }

    Vec3 local_axis_a_, local_axis_b_;
    Vec3 tangents_[2];
    float angular_mass_[2] = {0.0f, 0.0f};
    float angular_impulse_[2] = {0.0f, 0.0f};
};

// Rigid massless rod: holds the anchors at the distance they had at creation.
class DistanceJoint final : public Joint {
public:
    DistanceJoint(RigidBody& a_, RigidBody& b_, const Vec3& anchor_a, const Vec3& anchor_b)
        : Joint(a_, b_), length((anchor_b - anchor_a).length()),
          local_a_(a_.toLocal(anchor_a)), local_b_(b_.toLocal(anchor_b)) {}

    Vec3 anchorA() const { return a.toWorld(local_a_); }
    Vec3 anchorB() const { return b.toWorld(local_b_); }

    void prepare() override {
        ra_ = anchorA() - a.position;
        rb_ = anchorB() - b.position;
        axis_ = (anchorB() - anchorA()).normalized();
        mass_ = 1.0f / joint_detail::axisResponse(a, b, ra_, rb_, axis_);
        a.applyImpulse(axis_ * -impulse_, ra_);
        b.applyImpulse(axis_ * impulse_, rb_);
    }

    void solveVelocity() override {
        const Vec3 drift = b.linearVelocity + b.angularVelocity.cross(rb_) -
                           a.linearVelocity - a.angularVelocity.cross(ra_);
        const float impulse = -drift.dot(axis_) * mass_;
        impulse_ += impulse;
        a.applyImpulse(axis_ * -impulse, ra_);
        b.applyImpulse(axis_ * impulse, rb_);
    }

    void solvePosition() override {
        const Vec3 ra = anchorA() - a.position;
        const Vec3 rb = anchorB() - b.position;
        const Vec3 delta = b.position + rb - a.position - ra;
        const Vec3 axis = delta.normalized();
        const float impulse = (length - delta.length()) /
                              joint_detail::axisResponse(a, b, ra, rb, axis);
        a.applyPositionImpulse(axis * -impulse, ra);
        b.applyPositionImpulse(axis * impulse, rb);
    }

    void resetImpulses() override { impulse_ = 0.0f; }

    float length;

private:
    Vec3 local_a_, local_b_;
    Vec3 ra_, rb_;
    Vec3 axis_;
    float mass_ = 0.0f;
    float impulse_ = 0.0f;
};
