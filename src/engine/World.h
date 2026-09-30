#pragma once

#include "engine/BroadPhase.h"
#include "engine/RigidBody.h"

#include <memory>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

struct StabilityReport {
    bool valid = true;
    int nonFiniteBodies = 0;
    int outOfRangeBodies = 0;
    float maxNormDrift = 0.0f;
    float driftTolerance = 1e-3f;
    float magnitudeTolerance = 1e6f;
};

struct StepTimings {
    double integrationMilliseconds = 0.0;
    double broadPhaseMilliseconds = 0.0;
    double narrowPhaseMilliseconds = 0.0;
    double solverMilliseconds = 0.0;
};

class World {
public:
    Vec3 gravity = Vec3(0.0f, -9.81f, 0.0f);

    RigidBody* addBody(std::unique_ptr<RigidBody> body) {
        if (!body) return nullptr;
        RigidBody* result = body.get();
        bodies.push_back(std::move(body));
        return result;
    }

    bool removeBody(size_t i) {
        if (i >= bodies.size()) return false;
        bodies.erase(bodies.begin() + static_cast<std::ptrdiff_t>(i));
        return true;
    }

    RigidBody* body(size_t i) { return i < bodies.size() ? bodies[i].get() : nullptr; }
    const RigidBody* body(size_t i) const { return i < bodies.size() ? bodies[i].get() : nullptr; }
    size_t bodyCount() const { return bodies.size(); }

    void setGravity(const Vec3& g) { gravity = g; }
    void setBroadPhaseMode(BroadPhaseMode mode) { broadPhaseMode_ = mode; }
    BroadPhaseMode broadPhaseMode() const { return broadPhaseMode_; }
    const StepTimings& lastStepTimings() const { return lastStepTimings_; }
    size_t lastCandidatePairCount() const { return lastCandidatePairCount_; }

    void step(float dt) {
        if (!(dt > 0.0f) || !std::isfinite(dt)) return;
        lastStepTimings_ = StepTimings();
        auto phase_start = std::chrono::steady_clock::now();
        for (auto& body : bodies) {
            if (body->isStatic) {
                body->clearAccumulators();
                continue;
            }

            Vec3 acceleration = body->force * body->invMass + gravity;
            for (const auto& source : bodies) {
                if (source.get() == body.get() || source->attractorStrength <= 0.0f) continue;
                Vec3 toward_source = source->position - body->position;
                float distance_sq = toward_source.lengthSq();
                if (distance_sq > 1e-8f)
                    acceleration += toward_source *
                        (source->attractorStrength / (distance_sq * std::sqrt(distance_sq)));
            }
            body->linearVelocity += acceleration * dt;
            body->updateInertiaWorld();
            body->angularVelocity += body->invInertiaWorld.transform(body->torque) * dt;
            body->position += body->linearVelocity * dt;

            integrateOrientation(*body, dt);
            body->clearAccumulators();
        }
        lastStepTimings_.integrationMilliseconds = elapsedMilliseconds(phase_start);

        resolveCollisions();
    }

    StabilityReport stability() const {
        StabilityReport r;
        for (const auto& body : bodies) {
            if (!body->isFinite()) {
                r.valid = false;
                ++r.nonFiniteBodies;
            }
            const float norm_drift = std::abs(body->orientation.norm() - 1.0f);
            if (norm_drift > r.maxNormDrift) r.maxNormDrift = norm_drift;
            const float largest_component = std::max({
                std::abs(body->position.x), std::abs(body->position.y), std::abs(body->position.z),
                std::abs(body->linearVelocity.x), std::abs(body->linearVelocity.y),
                std::abs(body->linearVelocity.z), std::abs(body->angularVelocity.x),
                std::abs(body->angularVelocity.y), std::abs(body->angularVelocity.z)});
            if (largest_component > r.magnitudeTolerance) {
                r.valid = false;
                ++r.outOfRangeBodies;
            }
        }
        r.maxNormDrift = std::max(r.maxNormDrift, globalMaxNormDrift);
        if (r.maxNormDrift > r.driftTolerance) r.valid = false;
        return r;
    }

    float maxNormDrift() const { return globalMaxNormDrift; }

private:
    static double elapsedMilliseconds(std::chrono::steady_clock::time_point start) {
        return std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
    }

    struct Contact {
        Contact(RigidBody* body_a, RigidBody* body_b, const Vec3& contact_point,
                const Vec3& contact_normal, float contact_penetration)
            : a(body_a), b(body_b), point(contact_point), normal(contact_normal),
              penetration(contact_penetration) {}

        RigidBody* a;
        RigidBody* b;
        Vec3 point;
        Vec3 normal;
        float penetration;
        float normalImpulse = 0.0f;
        Vec3 tangentImpulse;
    };

    static Vec3 velocityAt(const RigidBody& body, const Vec3& point) {
        return body.linearVelocity + body.angularVelocity.cross(point - body.position);
    }

    static void applyImpulse(RigidBody& body, const Vec3& impulse, const Vec3& point) {
        if (body.isStatic) return;
        body.linearVelocity += impulse * body.invMass;
        body.angularVelocity += body.invInertiaWorld.transform((point - body.position).cross(impulse));
    }

    static float effectiveInverseMass(const RigidBody& body) {
        return body.isStatic ? 0.0f : body.invMass;
    }

    void resolveCollisions() {
        std::vector<Contact> contacts;
        std::vector<RigidBody*> body_pointers;
        body_pointers.reserve(bodies.size());
        for (auto& body : bodies) body_pointers.push_back(body.get());
        auto phase_start = std::chrono::steady_clock::now();
        const std::vector<BodyPair> candidate_pairs = broad_phase_detail::candidatePairs(
            body_pointers, broadPhaseMode_);
        lastCandidatePairCount_ = candidate_pairs.size();
        lastStepTimings_.broadPhaseMilliseconds = elapsedMilliseconds(phase_start);

        phase_start = std::chrono::steady_clock::now();
        for (const auto& candidate : candidate_pairs) {
                RigidBody& a = *bodies[candidate.first];
                RigidBody& b = *bodies[candidate.second];

                if (a.shape->type() == ShapeType::Sphere && b.shape->type() == ShapeType::Sphere) {
                    const float radius_a = static_cast<SphereShape&>(*a.shape).radius;
                    const float radius_b = static_cast<SphereShape&>(*b.shape).radius;
                    Vec3 delta = b.position - a.position;
                    float distance_sq = delta.lengthSq();
                    float radius_sum = radius_a + radius_b;
                    if (distance_sq >= radius_sum * radius_sum) continue;
                    float distance = std::sqrt(distance_sq);
                    Vec3 normal = distance > 1e-6f ? delta / distance : Vec3(1, 0, 0);
                    Vec3 point = a.position + normal * (radius_a - 0.5f * (radius_sum - distance));
                    contacts.push_back({&a, &b, point, normal, radius_sum - distance});
                } else if (a.shape->type() == ShapeType::Sphere && b.shape->type() == ShapeType::Box) {
                    addSphereBoxContact(a, b, contacts);
                } else if (a.shape->type() == ShapeType::Box && b.shape->type() == ShapeType::Sphere) {
                    addSphereBoxContact(b, a, contacts);
                } else if (a.shape->type() == ShapeType::Box && b.shape->type() == ShapeType::Box) {
                    addBoxBoxContact(a, b, contacts);
                } else if (a.shape->type() == ShapeType::Sphere && b.shape->type() == ShapeType::Plane) {
                    addSpherePlaneContact(a, b, contacts);
                } else if (a.shape->type() == ShapeType::Plane && b.shape->type() == ShapeType::Sphere) {
                    addSpherePlaneContact(b, a, contacts);
                } else if (a.shape->type() == ShapeType::Box && b.shape->type() == ShapeType::Plane) {
                    addBoxPlaneContacts(a, b, contacts);
                } else if (a.shape->type() == ShapeType::Plane && b.shape->type() == ShapeType::Box) {
                    addBoxPlaneContacts(b, a, contacts);
                }
        }
        lastStepTimings_.narrowPhaseMilliseconds = elapsedMilliseconds(phase_start);

        constexpr int solver_iterations = 8;
        phase_start = std::chrono::steady_clock::now();
        for (int iteration = 0; iteration < solver_iterations; ++iteration) {
          for (Contact& contact : contacts) {
            RigidBody& a = *contact.a;
            RigidBody& b = *contact.b;
            const float inverse_mass_a = effectiveInverseMass(a);
            const float inverse_mass_b = effectiveInverseMass(b);
            float inverse_mass_sum = inverse_mass_a + inverse_mass_b;
            if (inverse_mass_sum <= 0.0f) continue;
            if (iteration == 0) {
                const float correction = std::max(contact.penetration - 0.001f, 0.0f) * 0.8f / inverse_mass_sum;
                int count_a = 0;
                int count_b = 0;
                for (const Contact& other : contacts) {
                    if (other.a == &a || other.b == &a) ++count_a;
                    if (other.a == &b || other.b == &b) ++count_b;
                }
                if (!a.isStatic) a.position -= contact.normal *
                    (correction * inverse_mass_a / std::max(count_a, 1));
                if (!b.isStatic) b.position += contact.normal *
                    (correction * inverse_mass_b / std::max(count_b, 1));
            }

            Vec3 relative_velocity = velocityAt(b, contact.point) - velocityAt(a, contact.point);
            float normal_speed = relative_velocity.dot(contact.normal);
            Vec3 ra = contact.point - a.position;
            Vec3 rb = contact.point - b.position;
            Vec3 ra_cross_n = ra.cross(contact.normal);
            Vec3 rb_cross_n = rb.cross(contact.normal);
            float denominator = inverse_mass_sum +
                ra_cross_n.dot(a.invInertiaWorld.transform(ra_cross_n)) +
                rb_cross_n.dot(b.invInertiaWorld.transform(rb_cross_n));
            if (normal_speed < 0.0f && denominator > 1e-8f) {
                const float restitution = std::min(a.restitution, b.restitution);
                const float proposed_impulse = -(1.0f + restitution) * normal_speed / denominator;
                const float new_normal_impulse = std::max(0.0f,
                    contact.normalImpulse + proposed_impulse);
                const float impulse_delta = new_normal_impulse - contact.normalImpulse;
                contact.normalImpulse = new_normal_impulse;
                Vec3 impulse = contact.normal * impulse_delta;
                applyImpulse(a, -impulse, contact.point);
                applyImpulse(b, impulse, contact.point);
            }
            if (contact.normalImpulse <= 0.0f) continue;

            relative_velocity = velocityAt(b, contact.point) - velocityAt(a, contact.point);
            Vec3 tangent = relative_velocity - contact.normal * relative_velocity.dot(contact.normal);
            const float tangent_length = tangent.length();
            if (tangent_length > 1e-6f) {
                tangent = tangent / tangent_length;
                Vec3 ra_cross_t = ra.cross(tangent);
                Vec3 rb_cross_t = rb.cross(tangent);
                float tangent_denominator = inverse_mass_sum +
                    ra_cross_t.dot(a.invInertiaWorld.transform(ra_cross_t)) +
                    rb_cross_t.dot(b.invInertiaWorld.transform(rb_cross_t));
                if (tangent_denominator > 1e-8f) {
                    float coefficient = std::sqrt(std::max(0.0f, a.friction * b.friction));
                    Vec3 proposed_tangent_impulse = contact.tangentImpulse +
                        tangent * (-relative_velocity.dot(tangent) / tangent_denominator);
                    const float max_friction_impulse = coefficient * contact.normalImpulse;
                    const float proposed_length = proposed_tangent_impulse.length();
                    if (proposed_length > max_friction_impulse)
                        proposed_tangent_impulse = proposed_tangent_impulse *
                            (max_friction_impulse / proposed_length);
                    Vec3 tangent_impulse_delta = proposed_tangent_impulse - contact.tangentImpulse;
                    contact.tangentImpulse = proposed_tangent_impulse;
                    applyImpulse(a, -tangent_impulse_delta, contact.point);
                    applyImpulse(b, tangent_impulse_delta, contact.point);
                }
            }
          }
        }
        lastStepTimings_.solverMilliseconds = elapsedMilliseconds(phase_start);
    }

    static void addSpherePlaneContact(RigidBody& sphere, RigidBody& plane,
                                      std::vector<Contact>& contacts) {
        const float radius = static_cast<SphereShape&>(*sphere.shape).radius;
        Vec3 normal = static_cast<PlaneShape&>(*plane.shape).normal;
        float distance = (sphere.position - plane.position).dot(normal);
        float penetration = radius - distance;
        if (penetration <= 0.0f) return;
        Vec3 point = sphere.position - normal * radius;
        contacts.push_back({&sphere, &plane, point, -normal, penetration});
    }

    static Vec3 boxAxes(const RigidBody& box, int axis) {
        return box.orientation.rotate(axis == 0 ? Vec3(1, 0, 0) :
                                     axis == 1 ? Vec3(0, 1, 0) : Vec3(0, 0, 1));
    }

    static void addBoxPlaneContacts(RigidBody& box, RigidBody& plane,
                                    std::vector<Contact>& contacts) {
        const Vec3 extents = static_cast<BoxShape&>(*box.shape).halfExtents;
        const Vec3 normal = static_cast<PlaneShape&>(*plane.shape).normal;
        for (int x_sign : {-1, 1}) {
            for (int y_sign : {-1, 1}) {
                for (int z_sign : {-1, 1}) {
                    Vec3 local_vertex(extents.x * x_sign, extents.y * y_sign,
                                      extents.z * z_sign);
                    Vec3 world_vertex = box.position + box.orientation.rotate(local_vertex);
                    float distance = (world_vertex - plane.position).dot(normal);
                    if (distance >= 0.0f) continue;
                    Vec3 point = world_vertex - normal * distance;
                    contacts.push_back({&box, &plane, point, -normal, -distance});
                }
            }
        }
    }

    static float boxProjectionRadius(const RigidBody& box, const Vec3& axis) {
        const Vec3 extents = static_cast<BoxShape&>(*box.shape).halfExtents;
        return extents.x * std::abs(boxAxes(box, 0).dot(axis)) +
               extents.y * std::abs(boxAxes(box, 1).dot(axis)) +
               extents.z * std::abs(boxAxes(box, 2).dot(axis));
    }

    static void addSphereBoxContact(RigidBody& sphere, RigidBody& box,
                                    std::vector<Contact>& contacts) {
        const float radius = static_cast<SphereShape&>(*sphere.shape).radius;
        const Vec3 extents = static_cast<BoxShape&>(*box.shape).halfExtents;
        const Vec3 local_center = box.orientation.conjugate().rotate(sphere.position - box.position);
        const Vec3 closest(std::max(-extents.x, std::min(local_center.x, extents.x)),
                           std::max(-extents.y, std::min(local_center.y, extents.y)),
                           std::max(-extents.z, std::min(local_center.z, extents.z)));
        Vec3 toward_box_local = closest - local_center;
        float distance_sq = toward_box_local.lengthSq();
        float penetration = radius - std::sqrt(distance_sq);
        if (distance_sq < 1e-12f) {
            const Vec3 face_distance(extents.x - std::abs(local_center.x),
                                     extents.y - std::abs(local_center.y),
                                     extents.z - std::abs(local_center.z));
            if (face_distance.x <= face_distance.y && face_distance.x <= face_distance.z) {
                toward_box_local = Vec3(local_center.x >= 0 ? -1.0f : 1.0f, 0, 0);
                penetration = radius + face_distance.x;
            } else if (face_distance.y <= face_distance.z) {
                toward_box_local = Vec3(0, local_center.y >= 0 ? -1.0f : 1.0f, 0);
                penetration = radius + face_distance.y;
            } else {
                toward_box_local = Vec3(0, 0, local_center.z >= 0 ? -1.0f : 1.0f);
                penetration = radius + face_distance.z;
            }
        }
        if (penetration <= 0.0f) return;
        Vec3 normal = box.orientation.rotate(toward_box_local.normalized());
        Vec3 point = box.position + box.orientation.rotate(closest);
        contacts.push_back({&sphere, &box, point, normal, penetration});
    }

    static void addBoxBoxContact(RigidBody& a, RigidBody& b,
                                 std::vector<Contact>& contacts) {
        const Vec3 delta = b.position - a.position;
        float min_penetration = std::numeric_limits<float>::max();
        Vec3 best_axis;
        for (int axis_index = 0; axis_index < 6; ++axis_index) {
                Vec3 axis = axis_index < 3 ? boxAxes(a, axis_index) : boxAxes(b, axis_index - 3);
                float overlap = boxProjectionRadius(a, axis) + boxProjectionRadius(b, axis) -
                                std::abs(delta.dot(axis));
                if (overlap <= 0.0f) return;
                if (overlap < min_penetration) {
                    min_penetration = overlap;
                    best_axis = axis;
                }
        }
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                Vec3 axis = boxAxes(a, i).cross(boxAxes(b, j));
                float axis_length = axis.length();
                if (axis_length < 1e-6f) continue;
                axis = axis / axis_length;
                float overlap = boxProjectionRadius(a, axis) + boxProjectionRadius(b, axis) -
                                std::abs(delta.dot(axis));
                if (overlap <= 0.0f) return;
                if (overlap < min_penetration) {
                    min_penetration = overlap;
                    best_axis = axis;
                }
            }
        }
        if (delta.dot(best_axis) < 0.0f) best_axis = -best_axis;
        const size_t first_contact = contacts.size();
        const auto add_vertex_if_inside = [&](const RigidBody& target, const Vec3& vertex) {
            const Vec3 local = target.orientation.conjugate().rotate(vertex - target.position);
            const Vec3 extents = static_cast<BoxShape&>(*target.shape).halfExtents;
            constexpr float tolerance = 1e-4f;
            if (std::abs(local.x) > extents.x + tolerance ||
                std::abs(local.y) > extents.y + tolerance ||
                std::abs(local.z) > extents.z + tolerance) return;
            for (size_t index = first_contact; index < contacts.size(); ++index) {
                if ((contacts[index].point - vertex).lengthSq() < tolerance * tolerance) return;
            }
            contacts.push_back({&a, &b, vertex, best_axis, min_penetration});
        };
        const auto add_vertices = [&](const RigidBody& source, const RigidBody& target) {
            const Vec3 extents = static_cast<BoxShape&>(*source.shape).halfExtents;
            for (int x_sign : {-1, 1})
                for (int y_sign : {-1, 1})
                    for (int z_sign : {-1, 1}) {
                        Vec3 local(extents.x * x_sign, extents.y * y_sign, extents.z * z_sign);
                        add_vertex_if_inside(target,
                            source.position + source.orientation.rotate(local));
                    }
        };
        add_vertices(a, b);
        add_vertices(b, a);
        if (contacts.size() == first_contact) {
            contacts.push_back({&a, &b, (a.position + b.position) * 0.5f,
                                best_axis, min_penetration});
        } else if (contacts.size() - first_contact > 4) {
            contacts.erase(contacts.begin() + static_cast<std::ptrdiff_t>(first_contact + 4),
                           contacts.end());
        }
    }

    void integrateOrientation(RigidBody& body, float dt) {
        constexpr int orientation_substeps = 4;
        const float substep = dt / orientation_substeps;
        for (int index = 0; index < orientation_substeps; ++index) {
            Quat omegaQuat(0.0f, body.angularVelocity.x, body.angularVelocity.y,
                           body.angularVelocity.z);
            Quat dQ = omegaQuat * body.orientation;
            Quat q = Quat(body.orientation.w + 0.5f * substep * dQ.w,
                          body.orientation.x + 0.5f * substep * dQ.x,
                          body.orientation.y + 0.5f * substep * dQ.y,
                          body.orientation.z + 0.5f * substep * dQ.z);
            reportDrift(q);
            body.setOrientation(q.normalized());
        }
    }

    void reportDrift(const Quat& q) {
        float drift = std::abs(q.norm() - 1.0f);
        if (drift > globalMaxNormDrift) globalMaxNormDrift = drift;
    }

    std::vector<std::unique_ptr<RigidBody>> bodies;
    float globalMaxNormDrift = 0.0f;
    StepTimings lastStepTimings_;
    size_t lastCandidatePairCount_ = 0;
    BroadPhaseMode broadPhaseMode_ = BroadPhaseMode::SpatialGrid;
};
