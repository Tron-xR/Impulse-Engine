#include "engine/World.h"

#include <cmath>
#include <iostream>

static int failures = 0;
static int checks = 0;

static void expect(bool cond, const char* label) {
    ++checks;
    if (!cond) {
        ++failures;
        std::cout << "FAIL: " << label << "\n";
    }
}

static bool approx(float a, float b, float eps = 1e-4f) {
    return std::abs(a - b) <= eps;
}

static bool approx(const Vec3& a, const Vec3& b, float eps = 1e-4f) {
    return approx(a.x, b.x, eps) && approx(a.y, b.y, eps) && approx(a.z, b.z, eps);
}

static void quatAxisAngleUnitNorm() {
    Quat q = Quat::fromAxisAngle(Vec3(1, 2, 3), 0.7f);
    expect(approx(q.norm(), 1.0f, 1e-6f), "axis-angle quat is unit norm");
}

static void quatRotatesVector() {
    Quat q = Quat::fromAxisAngle(Vec3(0, 0, 1), 3.14159265358979f / 2.0f);
    Vec3 r = q.rotate(Vec3(1, 0, 0));
    expect(approx(r, Vec3(0, 1, 0)), "Z-90 rotation maps +X to +Y");
}

static void quatToMat3() {
    Quat q = Quat::fromAxisAngle(Vec3(0, 0, 1), 3.14159265358979f / 2.0f);
    Mat3 m = q.toMat3();
    Vec3 r = m.transform(Vec3(1, 0, 0));
    expect(approx(r, Vec3(0, 1, 0)), "toMat3 Z-90 maps +X to +Y");
    Mat3 i = Quat::identity().toMat3();
    expect(approx(i.transform(Vec3(4, -2, 7)), Vec3(4, -2, 7)), "identity quat gives identity matrix");
}

static void mat3MultiplyComposesRotations() {
    Quat q90 = Quat::fromAxisAngle(Vec3(0, 0, 1), 3.14159265358979f / 2.0f);
    Mat3 twice = q90.toMat3() * q90.toMat3();
    Vec3 r = twice.transform(Vec3(1, 0, 0));
    expect(approx(r, Vec3(-1, 0, 0)), "double Z-90 maps +X to -X");
    Mat3 transposeIsInverse = q90.toMat3() * q90.toMat3().transpose();
    expect(approx(transposeIsInverse.transform(Vec3(2, 3, -4)), Vec3(2, 3, -4)),
           "R * R^T is identity for a rotation");
}

static void quaternionIntegrationFullTurn() {
    World w;
    w.setGravity(Vec3::zero());
    w.addBody(std::make_unique<RigidBody>(Vec3(0, 0, 0)));
    RigidBody* b = w.body(0);
    b->angularVelocity = Vec3(0, 0, 6.28318530718f);

    const float dt = 1.0f / 120.0f;
    for (int i = 0; i < 120; ++i) w.step(dt);

    expect(approx(std::abs(b->orientation.w), 1.0f, 0.02f), "full turn returns to identity orientation");
    expect(b->orientation.x * b->orientation.x + b->orientation.y * b->orientation.y +
                   b->orientation.z * b->orientation.z < 0.02f * 0.02f,
           "full turn leaves ~zero rotation axis");
    expect(approx(b->linearVelocity, Vec3(0, 0, 0)), "pure spin no translation");
    expect(approx(b->position, Vec3(0, 0, 0)), "pure spin no displacement");
}

static void normDriftStaysTinyDuringLongSpin() {
    World w;
    w.setGravity(Vec3::zero());
    w.addBody(std::make_unique<RigidBody>(Vec3(0, 0, 0)));
    RigidBody* b = w.body(0);
    b->angularVelocity = Vec3(1.0f, -2.0f, 3.0f);

    for (int i = 0; i < 1000; ++i) w.step(1.0f / 120.0f);

    expect(w.maxNormDrift() < 1e-5f, "quaternion norm drift stays tiny after renormalization");
    expect(w.stability().valid, "stability valid after long spin");
}

static void inertiaTensorWorldTransform() {
    RigidBody b(Vec3(0, 0, 0), Quat::identity(), 1.0f, makeBoxInertia(1.0f, Vec3(1, 2, 3)));
    expect(approx(b.invInertiaWorld.at(0, 0), 3.0f / 13.0f), "identity orientation: invInertiaWorld = invInertiaBody");
    expect(approx(b.invInertiaWorld.at(1, 1), 0.3f), "identity orientation: y entry");
    expect(approx(b.invInertiaWorld.at(2, 2), 0.6f), "identity orientation: z entry");

    b.setOrientation(Quat::fromAxisAngle(Vec3(0, 0, 1), 3.14159265358979f / 2.0f));
    expect(approx(b.invInertiaWorld.at(0, 0), 0.3f), "Z-90 rotation swaps x/y inertia entries");
    expect(approx(b.invInertiaWorld.at(1, 1), 3.0f / 13.0f), "Z-90 rotation swaps x/y inertia entries (y)");
    expect(approx(b.invInertiaWorld.at(2, 2), 0.6f), "Z-90 leaves z inertia entry unchanged");
    expect(approx(b.invInertiaWorld.at(0, 1), 0.0f, 1e-5f), "off-diagonal stays zero for rotated box");
}

static void sphereBouncesOffPlane() {
    World world;
    world.setGravity(Vec3::zero());
    auto sphere = std::make_unique<RigidBody>(Vec3(0, 0.4f, 0));
    sphere->setShape(std::make_shared<SphereShape>(0.5f));
    sphere->linearVelocity = Vec3(0, -1, 0);
    sphere->restitution = 1.0f;
    world.addBody(std::move(sphere));

    auto ground = std::make_unique<RigidBody>(Vec3(0, 0, 0));
    ground->setMassInertia(0.0f, Mat3::zero());
    ground->setShape(std::make_shared<PlaneShape>(Vec3(0, 1, 0)));
    ground->restitution = 1.0f;
    world.addBody(std::move(ground));

    world.step(1.0f / 60.0f);
    expect(world.body(0)->linearVelocity.y > 0.9f, "sphere rebounds from static plane");
    expect(world.body(0)->position.y > 0.47f, "sphere-plane penetration is corrected");
}

static void boxRestsOnPlane() {
    World world;
    world.setGravity(Vec3::zero());
    auto box = std::make_unique<RigidBody>(Vec3(0, 0.45f, 0));
    box->setShape(std::make_shared<BoxShape>(Vec3(0.5f, 0.5f, 0.5f)));
    world.addBody(std::move(box));

    auto ground = std::make_unique<RigidBody>(Vec3(0, 0, 0));
    ground->setMassInertia(0.0f, Mat3::zero());
    ground->setShape(std::make_shared<PlaneShape>(Vec3(0, 1, 0)));
    world.addBody(std::move(ground));

    world.step(1.0f / 60.0f);
    expect(world.body(0)->position.y > 0.45f, "box-plane manifold lifts penetrating box");
    expect(world.body(0)->angularVelocity.length() < 1e-4f,
           "symmetric box-plane contacts do not create spurious spin");
}

static void frictionSlowsAndSpinsSphere() {
    World world;
    auto sphere = std::make_unique<RigidBody>(Vec3(0, 0.5f, 0));
    sphere->setShape(std::make_shared<SphereShape>(0.5f));
    sphere->linearVelocity = Vec3(1, 0, 0);
    sphere->friction = 1.0f;
    world.addBody(std::move(sphere));

    auto ground = std::make_unique<RigidBody>(Vec3(0, 0, 0), Quat::identity(),
                                               0.0f, Mat3::zero());
    ground->setShape(std::make_shared<PlaneShape>(Vec3(0, 1, 0)));
    ground->friction = 1.0f;
    world.addBody(std::move(ground));

    world.step(1.0f / 60.0f);
    expect(world.body(0)->linearVelocity.x < 1.0f, "ground friction slows horizontal motion");
    expect(std::abs(world.body(0)->angularVelocity.z) > 1e-3f,
           "off-center friction impulse produces angular velocity");
}

static void spatialGridMatchesBruteForceContacts() {
    const auto populate = [](World& world, BroadPhaseMode mode) {
        world.setGravity(Vec3::zero());
        world.setBroadPhaseMode(mode);
        auto first = std::make_unique<RigidBody>(Vec3(0, 0.4f, 0));
        first->setShape(std::make_shared<SphereShape>(0.5f));
        world.addBody(std::move(first));
        auto second = std::make_unique<RigidBody>(Vec3(0.8f, 0.4f, 0));
        second->setShape(std::make_shared<SphereShape>(0.5f));
        world.addBody(std::move(second));
        auto distant = std::make_unique<RigidBody>(Vec3(8, 0.4f, 0));
        distant->setShape(std::make_shared<SphereShape>(0.5f));
        world.addBody(std::move(distant));
        auto ground = std::make_unique<RigidBody>(Vec3(0, 0, 0), Quat::identity(),
                                                   0.0f, Mat3::zero());
        ground->setShape(std::make_shared<PlaneShape>(Vec3(0, 1, 0)));
        world.addBody(std::move(ground));
    };

    World grid_world;
    World brute_world;
    populate(grid_world, BroadPhaseMode::SpatialGrid);
    populate(brute_world, BroadPhaseMode::BruteForce);
    grid_world.step(1.0f / 60.0f);
    brute_world.step(1.0f / 60.0f);

    expect(grid_world.lastCandidatePairCount() < brute_world.lastCandidatePairCount(),
           "spatial grid prunes distant candidate pairs");
    for (size_t index = 0; index < grid_world.bodyCount(); ++index) {
        expect(approx(grid_world.body(index)->position, brute_world.body(index)->position),
               "grid and brute force resolve equivalent contact positions");
        expect(approx(grid_world.body(index)->linearVelocity, brute_world.body(index)->linearVelocity),
               "grid and brute force resolve equivalent velocities");
    }
}

static void freeFallMatchesAnalytic() {
    World w;
    w.addBody(std::make_unique<RigidBody>(Vec3(0, 0, 0)));
    RigidBody* b = w.body(0);

    const float dt = 1.0f / 120.0f;
    const float t = 0.5f;
    const int steps = static_cast<int>(t / dt);
    for (int i = 0; i < steps; ++i) w.step(dt);

    expect(approx(b->linearVelocity.y, -9.81f * dt * steps, 1e-3f), "semi-implicit velocity matches discrete free fall");
    const float expected_position = -9.81f * dt * dt * steps * (steps + 1) * 0.5f;
    expect(approx(b->position.y, expected_position, 1e-3f), "semi-implicit position matches discrete free fall");
    expect(approx(b->orientation.w, 1.0f), "free fall no rotation");
}

static void staticBodyImmovable() {
    World w;
    auto b = std::make_unique<RigidBody>(Vec3(5, 5, 5));
    b->setMassInertia(1.0f, Mat3::identity());
    b->isStatic = true;
    w.addBody(std::move(b));

    for (int i = 0; i < 60; ++i) w.step(1.0f / 120.0f);

    expect(approx(w.body(0)->position, Vec3(5, 5, 5)), "static body does not move");
    expect(approx(w.body(0)->linearVelocity, Vec3(0, 0, 0)), "static body has no velocity");
}

static void nonFiniteBodyFlagsInstability() {
    World w;
    w.addBody(std::make_unique<RigidBody>(Vec3(0, 0, 0)));
    w.body(0)->position = Vec3(0, std::numeric_limits<float>::quiet_NaN(), 0);
    for (int i = 0; i < 5; ++i) w.step(1.0f / 120.0f);

    StabilityReport r = w.stability();
    expect(!r.valid, "non-finite position flags instability");
    expect(r.nonFiniteBodies == 1, "nan body counted");
}

static void normDriftFlagsInstability() {
    World w;
    w.setGravity(Vec3::zero());
    w.addBody(std::make_unique<RigidBody>(Vec3(0, 0, 0)));
    w.body(0)->orientation = Quat(1.5f, 0, 0, 0);
    w.step(1.0f / 120.0f);

    StabilityReport r = w.stability();
    expect(r.maxNormDrift > 0.49f, "non-unit orientation reported as norm drift (NFR-7)");
    expect(!r.valid, "norm drift beyond tolerance flags instability");
}

int main() {
    quatAxisAngleUnitNorm();
    quatRotatesVector();
    quatToMat3();
    mat3MultiplyComposesRotations();
    quaternionIntegrationFullTurn();
    normDriftStaysTinyDuringLongSpin();
    inertiaTensorWorldTransform();
    sphereBouncesOffPlane();
    boxRestsOnPlane();
    frictionSlowsAndSpinsSphere();
    spatialGridMatchesBruteForceContacts();
    freeFallMatchesAnalytic();
    staticBodyImmovable();
    nonFiniteBodyFlagsInstability();
    normDriftFlagsInstability();

    std::cout << checks << " checks, " << failures << " failures\n";
    return failures == 0 ? 0 : 1;
}
