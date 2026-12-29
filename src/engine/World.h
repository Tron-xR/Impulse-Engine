#pragma once

#include "engine/BroadPhase.h"
#include "engine/ContactSolver.h"
#include "engine/Joint.h"
#include "engine/NarrowPhase.h"
#include "engine/RayCast.h"
#include "engine/RigidBody.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numeric>
#include <unordered_map>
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

struct ContactEvent {
    enum class Type { Begin, End };
    Type type;
    RigidBody* a;
    RigidBody* b;
};

class World {
public:
    Vec3 gravity = Vec3(0.0f, -9.81f, 0.0f);

    RigidBody* addBody(std::unique_ptr<RigidBody> body) {
        if (!body) return nullptr;
        body->id_ = ++last_body_id_;
        bodies.push_back(std::move(body));
        return bodies.back().get();
    }

    // Also removes every joint attached to the body.
    bool removeBody(size_t i) {
        if (i >= bodies.size()) return false;
        const RigidBody* body = bodies[i].get();
        const auto involves = [body](const auto& link) { return link.a == body || link.b == body; };
        joints_.erase(std::remove_if(joints_.begin(), joints_.end(), [body](const auto& joint) {
            return &joint->a == body || &joint->b == body;
        }), joints_.end());
        contacts_.erase(std::remove_if(contacts_.begin(), contacts_.end(), involves), contacts_.end());
        events_.erase(std::remove_if(events_.begin(), events_.end(), involves), events_.end());
        bodies.erase(bodies.begin() + static_cast<std::ptrdiff_t>(i));
        wakeAll();
        return true;
    }

    RigidBody* body(size_t i) { return i < bodies.size() ? bodies[i].get() : nullptr; }
    const RigidBody* body(size_t i) const { return i < bodies.size() ? bodies[i].get() : nullptr; }
    size_t bodyCount() const { return bodies.size(); }

    // Returns null when neither body can move. Both bodies must be in this world.
    Joint* addJoint(std::unique_ptr<Joint> joint) {
        if (!joint || (!joint->a.isDynamic() && !joint->b.isDynamic())) return nullptr;
        joint->a.wake();
        joint->b.wake();
        joints_.push_back(std::move(joint));
        return joints_.back().get();
    }
    bool removeJoint(const Joint* joint) {
        const auto found = std::find_if(joints_.begin(), joints_.end(),
            [joint](const auto& owned) { return owned.get() == joint; });
        if (found == joints_.end()) return false;
        joints_.erase(found);
        wakeAll();
        return true;
    }
    const std::vector<std::unique_ptr<Joint>>& joints() const { return joints_; }

    // Contacts and begin/end events of the last step. Valid until the next step.
    const std::vector<ContactConstraint>& contacts() const { return contacts_; }
    const std::vector<ContactEvent>& contactEvents() const { return events_; }

    // Nearest hit along the ray; `direction` does not need to be normalized.
    RayHit raycast(const Vec3& origin, const Vec3& direction, float max_distance = 1000.0f) const {
        RayHit nearest;
        const Vec3 heading = direction.normalized();
        if (heading.lengthSq() == 0.0f) return nearest;
        for (const auto& body : bodies) {
            float distance = 0.0f;
            Vec3 normal;
            if (!raycastBody(*body, origin, heading, max_distance, distance, normal)) continue;
            max_distance = distance;
            nearest = {body.get(), origin + heading * distance, normal, distance};
        }
        return nearest;
    }

    void setGravity(const Vec3& g) {
        gravity = g;
        wakeAll();
    }
    // Call after moving or resizing a static body that others may rest on.
    void wakeAll() {
        for (auto& body : bodies) body->wake();
    }
    // Forgets contacts and stored impulses. Call after putting bodies back to an
    // earlier state, so that the simulation replays exactly.
    void resetSolverState() {
        contacts_.clear();
        events_.clear();
        for (auto& joint : joints_) joint->resetImpulses();
        globalMaxNormDrift = 0.0f;
        lastStepTimings_ = StepTimings();
    }
    size_t sleepingCount() const {
        return static_cast<size_t>(std::count_if(bodies.begin(), bodies.end(),
            [](const auto& body) { return body->isSleeping(); }));
    }

    void setBroadPhaseMode(BroadPhaseMode mode) { broadPhaseMode_ = mode; }
    BroadPhaseMode broadPhaseMode() const { return broadPhaseMode_; }
    const StepTimings& lastStepTimings() const { return lastStepTimings_; }
    size_t lastCandidatePairCount() const { return lastCandidatePairCount_; }

    void step(float dt) {
        if (!(dt > 0.0f) || !std::isfinite(dt)) return;
        lastStepTimings_ = StepTimings();

        auto phase_start = std::chrono::steady_clock::now();
        integrateVelocities(dt);
        lastStepTimings_.integrationMilliseconds = elapsedMilliseconds(phase_start);

        updateContacts();

        phase_start = std::chrono::steady_clock::now();
        solveVelocities(dt);
        lastStepTimings_.solverMilliseconds = elapsedMilliseconds(phase_start);

        phase_start = std::chrono::steady_clock::now();
        integratePositions(dt);
        lastStepTimings_.integrationMilliseconds += elapsedMilliseconds(phase_start);

        phase_start = std::chrono::steady_clock::now();
        solvePositions();
        updateSleep(dt);
        lastStepTimings_.solverMilliseconds += elapsedMilliseconds(phase_start);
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
    static constexpr int velocity_iterations = 10;
    static constexpr int position_iterations = 4;
    static constexpr float sleep_linear_speed = 0.05f;
    static constexpr float sleep_angular_speed = 0.1f;
    static constexpr float sleep_delay = 0.5f;

    static double elapsedMilliseconds(std::chrono::steady_clock::time_point start) {
        return std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
    }

    static bool isMoving(const RigidBody& body) {
        return body.linearVelocity.lengthSq() + body.angularVelocity.lengthSq() > 0.0f;
    }

    // Active bodies can start or change a contact; two inactive ones cannot.
    static bool isActive(const RigidBody& body) {
        return body.isDynamic() ? !body.isSleeping() : body.isKinematic && isMoving(body);
    }

    static uint64_t pairKey(const RigidBody& a, const RigidBody& b) {
        return (static_cast<uint64_t>(std::min(a.id_, b.id_)) << 32) | std::max(a.id_, b.id_);
    }

    void integrateVelocities(float dt) {
        for (auto& body : bodies) {
            if (body->isDynamic()) {
                if (body->isSleeping() && (isMoving(*body) || body->force.lengthSq() > 0.0f ||
                                           body->torque.lengthSq() > 0.0f)) body->wake();
                if (!body->isSleeping()) {
                    Vec3 acceleration = body->force * body->invMass + gravity;
                    for (const auto& source : bodies) {
                        if (source.get() == body.get() || source->attractorStrength <= 0.0f) continue;
                        const Vec3 toward_source = source->position - body->position;
                        const float distance_sq = toward_source.lengthSq();
                        if (distance_sq > 1e-8f)
                            acceleration += toward_source *
                                (source->attractorStrength / (distance_sq * std::sqrt(distance_sq)));
                    }
                    body->updateInertiaWorld();
                    body->linearVelocity += acceleration * dt;
                    body->angularVelocity += body->invInertiaWorld.transform(body->torque) * dt;
                    body->linearVelocity *= 1.0f / (1.0f + dt * body->linearDamping);
                    body->angularVelocity *= 1.0f / (1.0f + dt * body->angularDamping);
                }
            }
            body->clearAccumulators();
        }
    }

    void updateContacts() {
        auto phase_start = std::chrono::steady_clock::now();
        std::vector<RigidBody*> body_pointers;
        body_pointers.reserve(bodies.size());
        for (auto& body : bodies) {
            body->index_ = body_pointers.size();
            body_pointers.push_back(body.get());
        }
        const std::vector<BodyPair> candidate_pairs =
            broad_phase_detail::candidatePairs(body_pointers, broadPhaseMode_);
        lastCandidatePairCount_ = candidate_pairs.size();
        lastStepTimings_.broadPhaseMilliseconds = elapsedMilliseconds(phase_start);

        phase_start = std::chrono::steady_clock::now();
        std::vector<uint64_t> unlinked;
        for (const auto& joint : joints_)
            if (!joint->collideConnected) unlinked.push_back(pairKey(joint->a, joint->b));
        std::sort(unlinked.begin(), unlinked.end());

        std::unordered_map<uint64_t, size_t> previous;
        previous.reserve(contacts_.size());
        for (size_t i = 0; i < contacts_.size(); ++i)
            previous.emplace(pairKey(*contacts_[i].a, *contacts_[i].b), i);
        std::vector<char> kept(contacts_.size(), 0);

        events_.clear();
        std::vector<ContactConstraint> updated;
        updated.reserve(contacts_.size());
        for (const BodyPair& pair : candidate_pairs) {
            RigidBody& a = *bodies[pair.first];
            RigidBody& b = *bodies[pair.second];
            const uint64_t key = pairKey(a, b);
            const auto old = previous.find(key);
            const bool known = old != previous.end();
            if (!isActive(a) && !isActive(b)) {
                if (!known) continue;
                updated.push_back(contacts_[old->second]);
                kept[old->second] = 1;
                continue;
            }
            if (std::binary_search(unlinked.begin(), unlinked.end(), key)) continue;
            Manifold manifold;
            if (!collide(a, b, manifold)) continue;
            ContactConstraint contact(a, b, manifold);
            if (known) {
                contact.inherit(contacts_[old->second]);
                kept[old->second] = 1;
            }
            updated.push_back(contact);
        }
        for (size_t i = 0; i < contacts_.size(); ++i)
            if (!kept[i] && contacts_[i].touching)
                events_.push_back({ContactEvent::Type::End, contacts_[i].a, contacts_[i].b});
        contacts_.swap(updated);
        lastStepTimings_.narrowPhaseMilliseconds = elapsedMilliseconds(phase_start);
    }

    void solveVelocities(float dt) {
        active_contacts_.clear();
        for (ContactConstraint& contact : contacts_) {
            if (!isActive(*contact.a) && !isActive(*contact.b)) continue;
            if (contact.a->isSleeping()) contact.a->wake();
            if (contact.b->isSleeping()) contact.b->wake();
            active_contacts_.push_back(&contact);
        }
        active_joints_.clear();
        for (auto& joint : joints_) {
            if (!isActive(joint->a) && !isActive(joint->b)) continue;
            if (joint->a.isSleeping()) joint->a.wake();
            if (joint->b.isSleeping()) joint->b.wake();
            active_joints_.push_back(joint.get());
        }

        for (ContactConstraint* contact : active_contacts_) contact->prepare();
        for (Joint* joint : active_joints_) joint->prepare();
        for (ContactConstraint* contact : active_contacts_) contact->warmStart();
        for (int i = 0; i < velocity_iterations; ++i) {
            for (Joint* joint : active_joints_) joint->solveVelocity();
            for (ContactConstraint* contact : active_contacts_) contact->solveVelocity(1.0f / dt);
            // One fixed sweep direction is biased and makes tall stacks sway forever.
            std::reverse(active_contacts_.begin(), active_contacts_.end());
        }
        for (ContactConstraint* contact : active_contacts_) {
            contact->applyRestitution();
            const bool loaded = contact->isLoaded();
            if (loaded != contact->touching)
                events_.push_back({loaded ? ContactEvent::Type::Begin : ContactEvent::Type::End,
                                   contact->a, contact->b});
            contact->touching = loaded;
        }
    }

    void integratePositions(float dt) {
        for (auto& body : bodies) {
            if (body->isStatic || body->isSleeping()) continue;
            body->position += body->linearVelocity * dt;
            integrateOrientation(*body, dt);
        }
    }

    void solvePositions() {
        for (int i = 0; i < position_iterations; ++i) {
            for (Joint* joint : active_joints_) joint->solvePosition();
            for (ContactConstraint* contact : active_contacts_) contact->solvePosition();
        }
    }

    // Bodies linked by contacts or joints form an island and fall asleep together.
    void updateSleep(float dt) {
        std::vector<size_t> parent(bodies.size());
        std::iota(parent.begin(), parent.end(), size_t{0});
        const auto root = [&parent](size_t i) {
            while (parent[i] != i) i = parent[i] = parent[parent[i]];
            return i;
        };
        for (auto& body : bodies) {
            const bool slow =
                body->linearVelocity.lengthSq() < sleep_linear_speed * sleep_linear_speed &&
                body->angularVelocity.lengthSq() < sleep_angular_speed * sleep_angular_speed;
            body->rest_time_ = slow && body->allowSleep ? body->rest_time_ + dt : 0.0f;
        }
        const auto link = [&](RigidBody& a, RigidBody& b) {
            if (a.isDynamic() && b.isDynamic()) parent[root(a.index_)] = root(b.index_);
            else if (a.isKinematic && isMoving(a)) b.rest_time_ = 0.0f;
            else if (b.isKinematic && isMoving(b)) a.rest_time_ = 0.0f;
        };
        for (ContactConstraint* contact : active_contacts_) link(*contact->a, *contact->b);
        for (Joint* joint : active_joints_) link(joint->a, joint->b);

        std::vector<float> island_rest(bodies.size(), sleep_delay);
        for (size_t i = 0; i < bodies.size(); ++i)
            if (bodies[i]->isDynamic())
                island_rest[root(i)] = std::min(island_rest[root(i)], bodies[i]->rest_time_);
        for (size_t i = 0; i < bodies.size(); ++i) {
            RigidBody& body = *bodies[i];
            if (!body.isDynamic() || body.isSleeping() || island_rest[root(i)] < sleep_delay) continue;
            body.sleeping_ = true;
            body.linearVelocity = Vec3::zero();
            body.angularVelocity = Vec3::zero();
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
    std::vector<std::unique_ptr<Joint>> joints_;
    std::vector<ContactConstraint> contacts_;
    std::vector<ContactConstraint*> active_contacts_;
    std::vector<Joint*> active_joints_;
    std::vector<ContactEvent> events_;
    uint32_t last_body_id_ = 0;
    float globalMaxNormDrift = 0.0f;
    StepTimings lastStepTimings_;
    size_t lastCandidatePairCount_ = 0;
    BroadPhaseMode broadPhaseMode_ = BroadPhaseMode::SpatialGrid;
};
