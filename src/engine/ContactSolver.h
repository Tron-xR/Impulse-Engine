#pragma once

#include "engine/NarrowPhase.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

// One manifold as seen by the solver. Impulses survive from step to step
// (warm starting), which is what lets tall stacks settle.
struct ContactConstraint {
    struct Point {
        Vec3 position;
        Vec3 localA, localB;
        Vec3 ra, rb;
        float separation = 0.0f;
        float normalMass = 0.0f;
        float tangentMass[2] = {0.0f, 0.0f};
        float normalImpulse = 0.0f;
        Vec3 frictionImpulse;
        float approachSpeed = 0.0f;
    };

    RigidBody* a = nullptr;
    RigidBody* b = nullptr;
    Vec3 normal;
    Vec3 tangents[2];
    float friction = 0.0f;
    float restitution = 0.0f;
    Point points[4];
    int count = 0;
    bool touching = false;  // updated after each velocity solve

    ContactConstraint() = default;
    ContactConstraint(RigidBody& a_, RigidBody& b_, const Manifold& manifold)
        : a(&a_), b(&b_), normal(manifold.normal), count(manifold.count) {
        for (int i = 0; i < count; ++i) {
            points[i].position = manifold.points[i].position;
            points[i].separation = manifold.points[i].separation;
            points[i].localA = a->toLocal(points[i].position);
            points[i].localB = b->toLocal(points[i].position);
        }
    }

    bool isLoaded() const {
        return std::any_of(points, points + count, [](const Point& p) {
            return p.separation <= 0.0f || p.normalImpulse > 0.0f;
        });
    }

    // shortcut: matches points by distance, use feature ids if centimetre-sized shapes matter.
    void inherit(const ContactConstraint& previous) {
        touching = previous.touching;
        constexpr float match_distance_sq = 0.02f * 0.02f;
        for (int i = 0; i < count; ++i)
            for (int j = 0; j < previous.count; ++j) {
                const Point& old = previous.points[j];
                if ((old.localA - points[i].localA).lengthSq() > match_distance_sq) continue;
                points[i].normalImpulse = old.normalImpulse;
                points[i].frictionImpulse =
                    old.frictionImpulse - normal * old.frictionImpulse.dot(normal);
                break;
            }
    }

    // Must run for every contact before any warmStart: it samples the approach speed.
    void prepare() {
        makeTangents(normal, tangents[0], tangents[1]);
        friction = std::sqrt(std::max(0.0f, a->friction * b->friction));
        restitution = std::max(a->restitution, b->restitution);
        for (int i = 0; i < count; ++i) {
            Point& p = points[i];
            p.ra = p.position - a->position;
            p.rb = p.position - b->position;
            p.normalMass = 1.0f / response(p.ra, p.rb, normal);
            p.tangentMass[0] = 1.0f / response(p.ra, p.rb, tangents[0]);
            p.tangentMass[1] = 1.0f / response(p.ra, p.rb, tangents[1]);
            p.approachSpeed = relativeVelocity(p).dot(normal);
        }
    }

    void warmStart() {
        for (int i = 0; i < count; ++i)
            apply(points[i], normal * points[i].normalImpulse + points[i].frictionImpulse);
    }

    void solveVelocity(float inverse_dt) {
        for (int i = 0; i < count; ++i) {
            Point& p = points[i];
            const Vec3 slip = relativeVelocity(p);
            Vec3 target = p.frictionImpulse;
            for (int t = 0; t < 2; ++t)
                target -= tangents[t] * (slip.dot(tangents[t]) * p.tangentMass[t]);
            const float limit = friction * p.normalImpulse;
            const float length = target.length();
            if (length > limit) target *= limit / length;
            apply(p, target - p.frictionImpulse);
            p.frictionImpulse = target;
        }
        for (int i = 0; i < count; ++i) {
            // A positive gap may still be closed during this step, but not crossed.
            const float allowed = std::max(points[i].separation, 0.0f) * inverse_dt;
            addNormalImpulse(points[i], allowed);
        }
    }

    void applyRestitution() {
        constexpr float bounce_threshold = 0.5f;
        for (int i = 0; i < count; ++i) {
            Point& p = points[i];
            if (p.approachSpeed > -bounce_threshold || p.normalImpulse <= 0.0f) continue;
            addNormalImpulse(p, restitution * p.approachSpeed);
        }
    }

    // Pushes overlapping bodies apart without adding velocity, so no energy is gained.
    void solvePosition() {
        constexpr float slop = 0.005f;
        constexpr float rate = 0.3f;
        constexpr float max_correction = 0.2f;
        for (int i = 0; i < count; ++i) {
            const Point& p = points[i];
            const Vec3 on_a = a->toWorld(p.localA);
            const Vec3 on_b = b->toWorld(p.localB);
            const float separation = p.separation + (on_b - on_a).dot(normal);
            const float correction = std::min(-rate * (separation + slop), max_correction);
            if (correction <= 0.0f) continue;
            const Vec3 ra = on_a - a->position;
            const Vec3 rb = on_b - b->position;
            const Vec3 impulse = normal * (correction / response(ra, rb, normal));
            a->applyPositionImpulse(-impulse, ra);
            b->applyPositionImpulse(impulse, rb);
        }
    }

private:
    float response(const Vec3& ra, const Vec3& rb, const Vec3& axis) const {
        float sum = 0.0f;
        const auto add = [&](const RigidBody& body, const Vec3& offset) {
            if (!body.isDynamic()) return;
            const Vec3 lever = offset.cross(axis);
            sum += body.invMass + lever.dot(body.invInertiaWorld.transform(lever));
        };
        add(*a, ra);
        add(*b, rb);
        return sum;
    }

    Vec3 relativeVelocity(const Point& p) const {
        return b->linearVelocity + b->angularVelocity.cross(p.rb) -
               a->linearVelocity - a->angularVelocity.cross(p.ra);
    }

    void apply(const Point& p, const Vec3& impulse) {
        a->applyImpulse(-impulse, p.ra);
        b->applyImpulse(impulse, p.rb);
    }

    // Drives the normal velocity to at least -allowed_speed; never pulls.
    void addNormalImpulse(Point& p, float allowed_speed) {
        const float speed = relativeVelocity(p).dot(normal) + allowed_speed;
        const float total = std::max(0.0f, p.normalImpulse - speed * p.normalMass);
        apply(p, normal * (total - p.normalImpulse));
        p.normalImpulse = total;
    }
};
