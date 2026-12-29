#pragma once

#include "engine/World.h"

#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

enum class ScenarioId {
    EmptyWorld,
    SingleBounce,
    BoxStack,
    SpherePit,
    Pyramid,
    OrbitingBodies,
    FrictionRamp,
    HighRestitutionChaos,
    TumblingBoxes,
    MixedShapesMosaic,
    ExplosionImpulse,
    ConvexRubble,
    RopeBridge,
    WreckingBall,
    Dominoes,
    SpinningPaddle
};

struct ScenarioDefinition {
    ScenarioId id;
    const char* name;
};

inline const std::vector<ScenarioDefinition>& scenarioDefinitions() {
    static const std::vector<ScenarioDefinition> definitions = {
        {ScenarioId::EmptyWorld, "Empty World"},
        {ScenarioId::SingleBounce, "Single Bounce"},
        {ScenarioId::BoxStack, "Box Stack"},
        {ScenarioId::SpherePit, "Sphere Pit"},
        {ScenarioId::Pyramid, "Pyramid"},
        {ScenarioId::OrbitingBodies, "Orbiting Bodies"},
        {ScenarioId::FrictionRamp, "Friction Ramp"},
        {ScenarioId::HighRestitutionChaos, "High-Restitution Chaos"},
        {ScenarioId::TumblingBoxes, "Tumbling Boxes"},
        {ScenarioId::MixedShapesMosaic, "Mixed Shapes Mosaic"},
        {ScenarioId::ExplosionImpulse, "Explosion / Impulse Burst"},
        {ScenarioId::ConvexRubble, "Convex Rubble"},
        {ScenarioId::RopeBridge, "Rope Bridge"},
        {ScenarioId::WreckingBall, "Wrecking Ball"},
        {ScenarioId::Dominoes, "Dominoes"},
        {ScenarioId::SpinningPaddle, "Spinning Paddle"}
    };
    return definitions;
}

namespace scenario_detail {

inline RigidBody& addSphere(World& world, const Vec3& position, float radius = 0.5f,
                            float mass = 1.0f, float restitution = 0.2f,
                            float friction = 0.5f) {
    auto body = std::make_unique<RigidBody>(position);
    body->setShape(std::make_shared<SphereShape>(radius));
    body->setMassInertia(mass, body->shape->inertia(mass));
    body->restitution = restitution;
    body->friction = friction;
    body->angularDamping = 0.3f;  // stands in for rolling resistance
    return *world.addBody(std::move(body));
}

inline RigidBody& addBox(World& world, const Vec3& position, const Vec3& half_extents,
                         float mass = 1.0f, const Quat& orientation = Quat::identity(),
                         float restitution = 0.1f, float friction = 0.7f) {
    auto body = std::make_unique<RigidBody>(position, orientation, mass);
    body->setShape(std::make_shared<BoxShape>(half_extents));
    body->setMassInertia(mass, body->shape->inertia(mass));
    body->restitution = restitution;
    body->friction = friction;
    return *world.addBody(std::move(body));
}

// Irregular rock: points on a golden-angle spiral with a repeatable wobble.
inline RigidBody& addRock(World& world, const Vec3& position, float size, int seed) {
    std::vector<Vec3> points;
    for (int i = 0; i < 14; ++i) {
        const float y = 1.0f - 2.0f * (i + 0.5f) / 14.0f;
        const float ring = std::sqrt(1.0f - y * y);
        const float angle = i * 2.39996323f + seed;
        const float reach = size * (0.8f + 0.2f * std::sin(seed * 7.0f + i * 3.0f));
        points.push_back(Vec3(ring * std::cos(angle), y * 0.8f, ring * std::sin(angle)) * reach);
    }
    auto body = std::make_unique<RigidBody>(position);
    body->setShape(std::make_shared<ConvexHullShape>(points));
    body->friction = 0.7f;
    body->restitution = 0.05f;
    return *world.addBody(std::move(body));
}

inline void addGround(World& world) {
    auto ground = std::make_unique<RigidBody>(Vec3(0, 0, 0), Quat::identity(), 0.0f,
                                               Mat3::zero());
    ground->setShape(std::make_shared<PlaneShape>(Vec3(0, 1, 0)));
    world.addBody(std::move(ground));
}

inline void addContainer(World& world, float half_width = 5.0f, float wall_height = 3.0f) {
    addGround(world);
    const float thickness = 0.25f;
    addBox(world, Vec3(-half_width, wall_height, 0),
           Vec3(thickness, wall_height, half_width), 0.0f);
    addBox(world, Vec3(half_width, wall_height, 0),
           Vec3(thickness, wall_height, half_width), 0.0f);
    addBox(world, Vec3(0, wall_height, -half_width),
           Vec3(half_width, wall_height, thickness), 0.0f);
    addBox(world, Vec3(0, wall_height, half_width),
           Vec3(half_width, wall_height, thickness), 0.0f);
}

}

inline void loadScenario(World& world, ScenarioId id) {
    world = World();
    using namespace scenario_detail;

    switch (id) {
    case ScenarioId::EmptyWorld:
        break;
    case ScenarioId::SingleBounce:
        addGround(world);
        addSphere(world, Vec3(0, 4, 0), 0.5f, 1.0f, 0.8f);
        break;
    case ScenarioId::BoxStack:
        addGround(world);
        for (int index = 0; index < 10; ++index)
            addBox(world, Vec3(0, 0.5f + index * 1.01f, 0), Vec3(0.5f, 0.5f, 0.5f));
        break;
    case ScenarioId::SpherePit:
        addContainer(world);
        for (int index = 0; index < 150; ++index) {
            const int layer = index / 25;
            const int slot = index % 25;
            const float x = (slot % 5 - 2) * 0.55f;
            const float z = (slot / 5 - 2) * 0.55f;
            addSphere(world, Vec3(x, 0.35f + layer * 0.5f, z), 0.2f);
        }
        break;
    case ScenarioId::Pyramid:
        addGround(world);
        for (int row = 0; row < 5; ++row)
            for (int column = 0; column < 5 - row; ++column)
                addBox(world, Vec3((column - (4 - row) * 0.5f) * 1.02f,
                                   0.5f + row * 1.01f, 0), Vec3(0.5f, 0.5f, 0.5f));
        break;
    case ScenarioId::OrbitingBodies:
        world.setGravity(Vec3::zero());
        addSphere(world, Vec3(0, 0, 0), 0.6f, 0.0f).attractorStrength = 20.0f;
        for (int index = 0; index < 8; ++index) {
            const float angle = index * 0.78539816339f;
            RigidBody& body = addSphere(world, Vec3(4.0f * std::cos(angle), 0,
                                                   4.0f * std::sin(angle)), 0.2f);
            body.linearVelocity = Vec3(-std::sin(angle), 0, std::cos(angle)) * 1.5f;
        }
        break;
    case ScenarioId::FrictionRamp:
        addGround(world);
        addBox(world, Vec3(0, 0.5f, 0), Vec3(4, 0.25f, 2), 0.0f,
               Quat::fromAxisAngle(Vec3(0, 0, 1), -0.2f));
        for (int index = 0; index < 6; ++index)
            addSphere(world, Vec3(-2.5f + index, 1.2f, 0), 0.25f, 1, 0.1f,
                      0.05f + index * 0.18f);
        break;
    case ScenarioId::HighRestitutionChaos:
        addContainer(world, 6.0f, 5.0f);
        for (int index = 0; index < 64; ++index) {
            const int column = index % 8;
            const int row = index / 8;
            addSphere(world, Vec3((column - 3.5f) * 0.65f, 0.5f + row * 0.55f,
                                 (row % 2) * 0.7f), 0.25f, 1, 0.98f, 0.4f);
        }
        break;
    case ScenarioId::TumblingBoxes:
        addGround(world);
        for (int index = 0; index < 12; ++index) {
            RigidBody& body = addBox(world, Vec3((index % 4 - 1.5f) * 1.2f,
                2.0f + (index / 4) * 1.5f, 0), Vec3(0.35f, 0.6f, 0.45f));
            body.angularVelocity = Vec3(0.7f + index * 0.03f, -0.4f, 1.1f);
        }
        break;
    case ScenarioId::MixedShapesMosaic:
        addContainer(world);
        for (int index = 0; index < 24; ++index) {
            const float x = (index % 6 - 2.5f) * 0.8f;
            const float z = (index / 6 - 1.5f) * 0.8f;
            if (index % 2 == 0)
                addSphere(world, Vec3(x, 1.0f + (index / 12), z), 0.3f);
            else
                addBox(world, Vec3(x, 1.0f + (index / 12), z), Vec3(0.3f, 0.3f, 0.3f));
        }
        break;
    case ScenarioId::ExplosionImpulse:
        addContainer(world);
        for (int index = 0; index < 40; ++index) {
            const float angle = index * 2.39996323f;
            const float height = 0.5f + (index % 5) * 0.35f;
            RigidBody& body = addSphere(world,
                Vec3(std::cos(angle), height, std::sin(angle)), 0.22f);
            Vec3 radial(body.position.x, 0.5f, body.position.z);
            body.linearVelocity = radial.normalized() * 8.0f;
        }
        break;
    case ScenarioId::ConvexRubble:
        addContainer(world, 4.0f, 2.0f);
        for (int index = 0; index < 60; ++index)
            addRock(world, Vec3((index % 5 - 2) * 1.2f, 1.0f + (index / 25) * 1.4f,
                                (index / 5 % 5 - 2) * 1.2f), 0.45f + (index % 3) * 0.08f, index);
        break;
    case ScenarioId::RopeBridge: {
        addGround(world);
        constexpr int planks = 12;
        RigidBody& left = addBox(world, Vec3(-5.5f, 1.5f, 0), Vec3(1, 1.5f, 1.2f), 0.0f);
        RigidBody& right = addBox(world, Vec3(5.5f, 1.5f, 0), Vec3(1, 1.5f, 1.2f), 0.0f);
        RigidBody* previous = &left;
        for (int index = 0; index <= planks; ++index) {
            const float edge_x = -4.5f + index * 0.75f;
            RigidBody& next = index == planks ? right :
                addBox(world, Vec3(edge_x + 0.375f, 2.9f, 0), Vec3(0.34f, 0.08f, 1.0f), 2.0f);
            for (float side : {-0.9f, 0.9f})
                world.addJoint(std::make_unique<BallJoint>(*previous, next, Vec3(edge_x, 2.9f, side)));
            previous = &next;
        }
        for (int index = 0; index < 5; ++index)
            addBox(world, Vec3(-2.0f + index, 4.0f + index * 0.5f, 0), Vec3(0.3f, 0.3f, 0.3f));
        break;
    }
    case ScenarioId::WreckingBall: {
        addGround(world);
        for (int row = 0; row < 6; ++row)
            for (int column = 0; column < 5; ++column)
                addBox(world, Vec3(0, 0.4f + row * 0.8f, (column - 2) * 0.82f), Vec3(0.4f, 0.4f, 0.4f));
        RigidBody& hook = addBox(world, Vec3(-1.5f, 9, 0), Vec3(0.3f, 0.3f, 0.3f), 0.0f);
        RigidBody& ball = addSphere(world, Vec3(-8.0f, 6.0f, 0), 0.8f, 15.0f);
        world.addJoint(std::make_unique<DistanceJoint>(hook, ball, hook.position, ball.position));
        break;
    }
    case ScenarioId::Dominoes:
        addGround(world);
        for (int index = 0; index < 30; ++index) {
            const float angle = index * 0.18f;
            RigidBody& domino = addBox(world, Vec3(4.5f * std::cos(angle), 0.75f, 4.5f * std::sin(angle)),
                Vec3(0.35f, 0.75f, 0.09f), 1.0f, Quat::fromAxisAngle(Vec3(0, 1, 0), -angle));
            domino.friction = 0.4f;
            if (index == 0) domino.angularVelocity = Vec3(2.5f, 0, 0);
        }
        break;
    case ScenarioId::SpinningPaddle: {
        addContainer(world, 4.0f, 2.0f);
        RigidBody& paddle = addBox(world, Vec3(0, 0.6f, 0), Vec3(3.0f, 0.4f, 0.15f));
        paddle.setKinematic();
        paddle.angularVelocity = Vec3(0, 1.5f, 0);
        for (int index = 0; index < 48; ++index) {
            const Vec3 position((index % 6 - 2.5f) * 0.9f, 1.6f + (index / 24) * 0.8f,
                                (index / 6 % 4 - 1.5f) * 0.9f);
            if (index % 3 == 0) addRock(world, position, 0.35f, index);
            else if (index % 3 == 1) addSphere(world, position, 0.3f);
            else addBox(world, position, Vec3(0.25f, 0.25f, 0.25f));
        }
        break;
    }
    }
}
