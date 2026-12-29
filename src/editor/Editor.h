#pragma once

#include "render/OrbitCamera.h"
#include "sandbox/ScenarioLibrary.h"

#include <algorithm>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

enum class PlayState { Edit, Playing, Paused };
enum class Tool { Select, Move, Rotate };
enum class Preset { Sphere, Box, Plank, Rock };

// Editor state without any window or UI code, so tests can drive it.
class Editor {
public:
    static constexpr float fixed_step = 1.0f / 120.0f;
    static constexpr size_t history_length = 480;

    World world;
    OrbitCamera camera;
    size_t scenario = static_cast<size_t>(ScenarioId::Dominoes);
    RigidBody* selected = nullptr;
    Tool tool = Tool::Move;
    float timeScale = 1.0f;
    std::deque<StepTimings> history;

    Editor() { load(scenario); }

    PlayState state() const { return state_; }
    double simulatedSeconds() const { return steps_ * static_cast<double>(fixed_step); }

    void load(size_t index) {
        forget();
        scenario = index;
        loadScenario(world, scenarioDefinitions()[index].id);
        frameAll();
    }

    void newScene() {
        forget();
        world = World();
        scenario = static_cast<size_t>(ScenarioId::EmptyWorld);
        scenario_detail::addGround(world);
        frameAll();
    }

    // Leaving Edit takes a snapshot; stop() returns to it.
    void play() {
        if (state_ == PlayState::Edit) takeSnapshot();
        state_ = PlayState::Playing;
    }
    void pause() {
        if (state_ == PlayState::Playing) state_ = PlayState::Paused;
    }
    void stepOnce() {
        if (state_ == PlayState::Edit) takeSnapshot();
        state_ = PlayState::Paused;
        step();
    }
    void stop() {
        if (state_ == PlayState::Edit) return;
        // Bodies cannot be deleted while playing, so anything past the snapshot is new.
        while (world.bodyCount() > snapshot_.size()) {
            const RigidBody* extra = world.body(world.bodyCount() - 1);
            if (selected == extra) selected = nullptr;
            world.removeBody(world.bodyCount() - 1);
        }
        for (size_t i = 0; i < snapshot_.size(); ++i) *world.body(i) = snapshot_[i];
        world.gravity = snapshot_gravity_;
        world.resetSolverState();
        release();
        snapshot_.clear();
        history.clear();
        accumulator_ = 0.0f;
        steps_ = 0;
        state_ = PlayState::Edit;
    }

    void advance(float frame_time) {
        if (state_ != PlayState::Playing) return;
        accumulator_ = std::min(accumulator_ + frame_time * timeScale, 0.1f);
        for (; accumulator_ >= fixed_step; accumulator_ -= fixed_step) step();
    }

    void step() {
        if (grabbed_) {
            // Damped spring pulling the grabbed point to the cursor.
            const Vec3 point = grabbed_->toWorld(grab_local_);
            grabbed_->wake();
            grabbed_->applyForceAt(((grab_target_ - point) * 60.0f - grabbed_->velocityAt(point) * 10.0f) *
                                   grabbed_->mass, point);
            grabbed_->angularVelocity *= 0.98f;
        }
        world.step(fixed_step);
        ++steps_;
        history.push_back(world.lastStepTimings());
        if (history.size() > history_length) history.pop_front();
    }

    // Prefers movable bodies, so things inside a see-through container can be picked.
    RayHit pick(const Vec3& origin, const Vec3& ray) {
        RayHit movable, fixed;
        for (size_t i = 0; i < world.bodyCount(); ++i) {
            RigidBody& body = *world.body(i);
            if (!body.shape || body.shape->type() == ShapeType::Plane) continue;
            RayHit& best = body.isStatic ? fixed : movable;
            float distance = 0.0f;
            Vec3 normal;
            const float limit = best ? best.distance : 1000.0f;
            if (raycastBody(body, origin, ray, limit, distance, normal))
                best = {&body, origin + ray * distance, normal, distance};
        }
        return movable ? movable : fixed;
    }

    void grab(const RayHit& hit) {
        if (!hit || !hit.body->isDynamic()) return;
        grabbed_ = hit.body;
        grab_local_ = hit.body->toLocal(hit.point);
        grab_distance_ = hit.distance;
        grab_target_ = hit.point;
    }
    void moveGrab(const Vec3& origin, const Vec3& ray) { grab_target_ = origin + ray * grab_distance_; }
    void release() { grabbed_ = nullptr; }
    const RigidBody* grabbed() const { return grabbed_; }
    Vec3 grabPoint() const { return grabbed_ ? grabbed_->toWorld(grab_local_) : Vec3(); }
    Vec3 grabTarget() const { return grab_target_; }

    RigidBody& create(Preset preset, const Vec3& position) {
        using namespace scenario_detail;
        RigidBody* body = nullptr;
        switch (preset) {
        case Preset::Sphere: body = &addSphere(world, position); break;
        case Preset::Box: body = &addBox(world, position, Vec3(0.5f, 0.5f, 0.5f)); break;
        case Preset::Plank: body = &addBox(world, position, Vec3(1.5f, 0.1f, 0.4f)); break;
        case Preset::Rock: body = &addRock(world, position, 0.6f, static_cast<int>(world.bodyCount())); break;
        }
        return *(selected = body);
    }

    void fireBall() {
        RigidBody& ball = scenario_detail::addSphere(world, camera.position(), 0.35f, 8.0f);
        ball.name = "Fired ball";
        ball.linearVelocity = camera.forward() * 25.0f;
        play();
    }

    bool canDelete() const { return selected && state_ == PlayState::Edit; }
    void deleteSelected() {
        if (!canDelete()) return;
        for (size_t i = 0; i < world.bodyCount(); ++i)
            if (world.body(i) == selected) {
                world.removeBody(i);
                break;
            }
        selected = nullptr;
    }

    // Joints are not copied.
    void duplicateSelected() {
        if (!selected || !selected->shape || selected->shape->type() == ShapeType::Plane) return;
        auto copy = std::make_unique<RigidBody>(*selected);
        copy->position += Vec3(0.6f, 0.6f, 0.0f);
        copy->wake();
        selected = world.addBody(std::move(copy));
    }

    void focusSelected() {
        broad_phase_detail::Bounds bounds;
        if (selected && broad_phase_detail::boundsFor(*selected, bounds)) frame(bounds, 3.0f);
    }

    void frameAll() {
        constexpr float big = std::numeric_limits<float>::max();
        broad_phase_detail::Bounds all{Vec3(big, big, big), Vec3(-big, -big, -big)};
        bool any = false;
        for (size_t i = 0; i < world.bodyCount(); ++i) {
            broad_phase_detail::Bounds b;
            if (!broad_phase_detail::boundsFor(*world.body(i), b)) continue;
            any = true;
            all.minimum = Vec3(std::min(all.minimum.x, b.minimum.x), std::min(all.minimum.y, b.minimum.y),
                               std::min(all.minimum.z, b.minimum.z));
            all.maximum = Vec3(std::max(all.maximum.x, b.maximum.x), std::max(all.maximum.y, b.maximum.y),
                               std::max(all.maximum.z, b.maximum.z));
        }
        if (any) frame(all, 1.0f);
        else camera = OrbitCamera();
    }

    // "Box 3" style label when the body has no name of its own.
    static std::string label(const RigidBody& body, size_t index) {
        if (!body.name.empty()) return body.name;
        if (!body.shape) return "Body " + std::to_string(index);
        switch (body.shape->type()) {
        case ShapeType::Sphere: return "Sphere " + std::to_string(index);
        case ShapeType::Box: return "Box " + std::to_string(index);
        case ShapeType::ConvexHull: return "Hull " + std::to_string(index);
        case ShapeType::Plane: return "Ground " + std::to_string(index);
        }
        return "Body";
    }

private:
    void forget() {
        selected = nullptr;
        release();
        snapshot_.clear();
        history.clear();
        accumulator_ = 0.0f;
        steps_ = 0;
        state_ = PlayState::Edit;
    }

    void takeSnapshot() {
        snapshot_.clear();
        for (size_t i = 0; i < world.bodyCount(); ++i) snapshot_.push_back(*world.body(i));
        snapshot_gravity_ = world.gravity;
        world.resetSolverState();
    }

    void frame(const broad_phase_detail::Bounds& bounds, float padding) {
        camera.target = (bounds.minimum + bounds.maximum) * 0.5f;
        const float radius = (bounds.maximum - bounds.minimum).length() * 0.5f;
        camera.distance = std::max(3.0f, std::min(radius * padding / camera.halfFovTangent, 60.0f));
    }

    PlayState state_ = PlayState::Edit;
    std::vector<RigidBody> snapshot_;
    Vec3 snapshot_gravity_;
    float accumulator_ = 0.0f;
    size_t steps_ = 0;
    RigidBody* grabbed_ = nullptr;
    Vec3 grab_local_;
    Vec3 grab_target_;
    float grab_distance_ = 0.0f;
};
