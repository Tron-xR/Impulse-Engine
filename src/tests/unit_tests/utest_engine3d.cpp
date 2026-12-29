#include "editor/Editor.h"
#include "editor/Gizmo.h"
#include "engine/World.h"
#include "render/OrbitCamera.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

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

static RigidBody& addTo(World& world, std::shared_ptr<Shape> shape, const Vec3& position,
                        float mass = 1.0f, const Quat& orientation = Quat::identity()) {
    auto body = std::make_unique<RigidBody>(position, orientation, mass);
    body->setShape(std::move(shape));
    return *world.addBody(std::move(body));
}

static RigidBody& addFloor(World& world) {
    return addTo(world, std::make_shared<PlaneShape>(Vec3(0, 1, 0)), Vec3(0, 0, 0), 0.0f);
}

static std::vector<Vec3> cubePoints(float h) {
    std::vector<Vec3> points = makeBoxPolyhedron(Vec3(h, h, h)).vertices;
    points.push_back(Vec3(0, 0, 0));      // interior
    points.push_back(Vec3(h, 0, 0));      // middle of a face
    points.push_back(Vec3(h, h, 0));      // middle of an edge
    points.push_back(points[0]);          // duplicate
    return points;
}

static void tinyBodyKeepsItsInertia() {
    const Mat3 inertia = makeSphereInertia(0.01f, 0.01f);
    const Mat3 product = inertia * inertia.inverse();
    expect(approx(product.at(0, 0), 1.0f, 1e-3f), "inverse works for very small inertia tensors");
}

static void hullOfCubePointsIsCube() {
    const ConvexHullShape hull(cubePoints(0.5f));
    const Polyhedron& solid = *hull.polyhedron();
    expect(solid.vertices.size() == 8, "hull drops interior, collinear and duplicate points");
    expect(solid.faces.size() == 6, "coplanar triangles merge into 6 faces");
    expect(solid.edges.size() == 12, "cube hull has 12 edges");
    const Mat3 expected = makeBoxInertia(2.0f, Vec3(0.5f, 0.5f, 0.5f));
    const Mat3 actual = hull.inertia(2.0f);
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            expect(approx(actual.at(row, col), expected.at(row, col), 1e-4f),
                   "hull inertia matches the box formula");
}

static void hullIsCentredOnItsCentroid() {
    const std::vector<Vec3> tetrahedron = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(0, 4, 0), Vec3(0, 0, 4)};
    const ConvexHullShape hull(tetrahedron);
    expect(approx(hull.centroid, Vec3(1, 1, 1)), "tetrahedron centroid is the vertex average");
    expect(approx(massProperties(*hull.polyhedron()).centroid, Vec3(0, 0, 0)),
           "stored hull vertices are re-centred");
    for (const Polyhedron::Face& face : hull.polyhedron()->faces)
        expect(hull.polyhedron()->vertices[face.loop[0]].dot(face.normal) > 0.0f,
               "hull normals point outward");
}

static void hullRejectsBadInput() {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const std::vector<std::vector<Vec3>> bad = {
        {},
        {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0)},
        {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(1, 1, 0)},
        {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, nan)}};
    for (const auto& points : bad) {
        bool threw = false;
        try { makeConvexHull(points); } catch (const std::invalid_argument&) { threw = true; }
        expect(threw, "degenerate hull input is rejected");
    }
}

static void faceManifoldHasFourCorners() {
    World world;
    const auto cube = std::make_shared<BoxShape>(Vec3(0.5f, 0.5f, 0.5f));
    RigidBody& a = addTo(world, cube, Vec3(0, 0, 0));
    RigidBody& b = addTo(world, cube, Vec3(0.2f, 0.99f, 0));
    Manifold manifold;
    expect(collide(a, b, manifold), "stacked boxes collide");
    expect(manifold.count == 4, "face contact yields four points");
    expect(approx(manifold.normal, Vec3(0, 1, 0)), "normal points from a to b");
    for (int i = 0; i < manifold.count; ++i) {
        const Vec3& p = manifold.points[i].position;
        expect(approx(manifold.points[i].separation, -0.01f, 1e-3f), "face separation is exact");
        expect(p.x > -0.301f && p.x < 0.501f, "contacts are clipped to the shared area");
    }
}

static void crossedEdgesGiveOneContact() {
    World world;
    const float quarter = 0.78539816339f;
    const auto bar = std::make_shared<BoxShape>(Vec3(0.5f, 0.5f, 2.0f));
    const float edge = 0.5f * std::sqrt(2.0f);
    RigidBody& a = addTo(world, bar, Vec3(0, 0, 0), 1.0f, Quat::fromAxisAngle(Vec3(0, 0, 1), quarter));
    RigidBody& b = addTo(world, bar, Vec3(0, 2.0f * edge - 0.05f, 0), 1.0f,
        Quat::fromAxisAngle(Vec3(0, 1, 0), 2.0f * quarter) * Quat::fromAxisAngle(Vec3(0, 0, 1), quarter));
    Manifold manifold;
    expect(collide(a, b, manifold), "crossed bars collide");
    expect(manifold.count == 1, "edge-edge contact is a single point");
    expect(approx(manifold.normal, Vec3(0, 1, 0), 1e-3f), "edge-edge normal is the cross product axis");
    expect(approx(manifold.points[0].separation, -0.05f, 1e-3f), "edge-edge depth is exact");
    expect(approx(manifold.points[0].position, Vec3(0, edge - 0.025f, 0), 1e-2f),
           "edge-edge contact lies where the edges cross");
}

static void sphereHitsHullCorner() {
    World world;
    RigidBody& hull = addTo(world, std::make_shared<ConvexHullShape>(cubePoints(0.5f)), Vec3(0, 0, 0));
    const Vec3 diagonal = Vec3(1, 1, 1).normalized();
    RigidBody& ball = addTo(world, std::make_shared<SphereShape>(0.5f),
                            Vec3(0.5f, 0.5f, 0.5f) + diagonal * 0.4f);
    Manifold manifold;
    expect(collide(hull, ball, manifold), "sphere touches the corner");
    expect(approx(manifold.normal, diagonal, 1e-3f), "corner normal points along the diagonal");
    expect(approx(manifold.points[0].separation, -0.1f, 1e-3f), "corner depth is exact");
    ball.position = Vec3(0.5f, 0.5f, 0.5f) + diagonal * 0.6f;
    Manifold miss;
    expect(!collide(hull, ball, miss), "sphere near the corner does not collide");
}

static void tallStackSettlesAndSleeps() {
    World world;
    addFloor(world);
    const auto cube = std::make_shared<BoxShape>(Vec3(0.5f, 0.5f, 0.5f));
    for (int i = 0; i < 10; ++i) addTo(world, cube, Vec3(0, 0.5f + i, 0));
    for (int i = 0; i < 480; ++i) world.step(1.0f / 120.0f);
    const RigidBody& top = *world.body(10);
    expect(std::abs(top.position.x) < 0.05f && std::abs(top.position.z) < 0.05f, "stack does not lean");
    expect(approx(top.position.y, 9.5f, 0.06f), "stack does not compress");
    expect(world.sleepingCount() == 10, "whole stack falls asleep");

    world.removeBody(1);
    for (int i = 0; i < 60; ++i) world.step(1.0f / 120.0f);
    expect(world.body(9)->position.y < 9.0f, "removing the bottom box wakes the stack");
}

static void impactWakesSleepingBody() {
    World world;
    addFloor(world);
    RigidBody& box = addTo(world, std::make_shared<BoxShape>(Vec3(0.5f, 0.5f, 0.5f)), Vec3(0, 0.5f, 0));
    for (int i = 0; i < 120; ++i) world.step(1.0f / 120.0f);
    expect(box.isSleeping(), "resting box sleeps");
    RigidBody& ball = addTo(world, std::make_shared<SphereShape>(0.3f), Vec3(-2, 0.5f, 0), 5.0f);
    ball.linearVelocity = Vec3(8, 0, 0);
    for (int i = 0; i < 60; ++i) world.step(1.0f / 120.0f);
    expect(box.position.x > 0.2f, "sleeping box is pushed by an impact");
}

static void frictionConeHoldsOrSlides() {
    const auto slide = [](float friction) {
        World world;
        const float angle = 0.4f;  // tan = 0.42
        const Quat tilt = Quat::fromAxisAngle(Vec3(0, 0, 1), angle);
        RigidBody& ramp = addTo(world, std::make_shared<BoxShape>(Vec3(10, 0.5f, 2)), Vec3(0, 0, 0), 0.0f, tilt);
        RigidBody& box = addTo(world, std::make_shared<BoxShape>(Vec3(0.5f, 0.25f, 0.5f)),
                               tilt.rotate(Vec3(0, 0.75f, 0)), 1.0f, tilt);
        ramp.friction = box.friction = friction;
        const Vec3 start = box.position;
        for (int i = 0; i < 120; ++i) world.step(1.0f / 120.0f);
        return (box.position - start).length();
    };
    expect(slide(0.5f) < 0.01f, "box sticks when friction exceeds the slope");
    const float expected = 0.5f * 9.81f * (std::sin(0.4f) - 0.2f * std::cos(0.4f));
    expect(approx(slide(0.2f), expected, 0.05f), "sliding distance matches Coulomb friction");
}

static void restitutionSetsBounceHeight() {
    World world;
    addFloor(world).restitution = 0.0f;
    RigidBody& ball = addTo(world, std::make_shared<SphereShape>(0.5f), Vec3(0, 2.5f, 0));
    ball.restitution = 0.8f;
    float peak = 0.0f;
    bool bounced = false;
    for (int i = 0; i < 180; ++i) {
        world.step(1.0f / 120.0f);
        if (ball.linearVelocity.y > 0.0f) bounced = true;
        if (bounced) peak = std::max(peak, ball.position.y);
    }
    expect(approx(peak, 0.5f + 2.0f * 0.64f, 0.08f), "bounce height is restitution squared");
}

static void contactEventsBeginAndEnd() {
    World world;
    addFloor(world);
    RigidBody& ball = addTo(world, std::make_shared<SphereShape>(0.5f), Vec3(0, 1, 0));
    ball.restitution = 0.8f;
    int begins = 0, ends = 0;
    for (int i = 0; i < 70; ++i) {
        world.step(1.0f / 120.0f);
        for (const ContactEvent& event : world.contactEvents())
            ++(event.type == ContactEvent::Type::Begin ? begins : ends);
    }
    expect(begins == 1 && ends == 1, "one bounce gives one begin and one end event");
}

static void kinematicBodyCarriesOthers() {
    World world;
    RigidBody& platform = addTo(world, std::make_shared<BoxShape>(Vec3(3, 0.25f, 3)), Vec3(0, 0, 0));
    platform.setKinematic();
    platform.linearVelocity = Vec3(1, 0, 0);
    platform.friction = 1.0f;
    RigidBody& box = addTo(world, std::make_shared<BoxShape>(Vec3(0.25f, 0.25f, 0.25f)), Vec3(0, 0.5f, 0));
    box.friction = 1.0f;
    for (int i = 0; i < 240; ++i) world.step(1.0f / 120.0f);
    expect(approx(platform.position, Vec3(2, 0, 0), 1e-3f), "kinematic body follows its velocity only");
    expect(approx(box.position.x, 2.0f, 0.1f), "friction carries the passenger");
}

static void jointsHoldTheirConstraints() {
    World world;
    const auto ball = std::make_shared<SphereShape>(0.1f);
    RigidBody& pivot = addTo(world, ball, Vec3(0, 5, 0), 0.0f);
    RigidBody& bob = addTo(world, ball, Vec3(2, 5, 0));
    auto* rod = static_cast<DistanceJoint*>(
        world.addJoint(std::make_unique<DistanceJoint>(pivot, bob, pivot.position, bob.position)));

    RigidBody& link = addTo(world, std::make_shared<BoxShape>(Vec3(0.5f, 0.1f, 0.1f)), Vec3(0.5f, 5, 4));
    auto* socket = static_cast<BallJoint*>(
        world.addJoint(std::make_unique<BallJoint>(pivot, link, Vec3(0, 5, 4))));

    RigidBody& door = addTo(world, std::make_shared<BoxShape>(Vec3(0.5f, 1, 0.05f)), Vec3(0.5f, 5, -4));
    auto* hinge = static_cast<HingeJoint*>(
        world.addJoint(std::make_unique<HingeJoint>(pivot, door, Vec3(0, 5, -4), Vec3(0, 1, 0))));
    door.angularVelocity = Vec3(1, 2, 1);

    float rod_error = 0.0f, socket_error = 0.0f, hinge_error = 0.0f, fastest = 0.0f;
    for (int i = 0; i < 480; ++i) {
        world.step(1.0f / 120.0f);
        rod_error = std::max(rod_error, std::abs((rod->anchorB() - rod->anchorA()).length() - 2.0f));
        socket_error = std::max(socket_error, (socket->anchorB() - socket->anchorA()).length());
        hinge_error = std::max(hinge_error, hinge->axisA().cross(hinge->axisB()).length());
        fastest = std::max(fastest, bob.linearVelocity.length());
    }
    expect(rod_error < 0.01f, "distance joint keeps its length");
    expect(socket_error < 0.01f, "ball joint keeps anchors together");
    expect(hinge_error < 0.02f, "hinge keeps its axis aligned");
    // Joining the edge to the pivot adds m*r^2 to the inertia, which slows the free spin.
    const float inertia = door.inertiaBody.at(1, 1);
    expect(approx(door.angularVelocity.y, 2.0f * inertia / (inertia + 0.25f), 0.05f),
           "hinge leaves its own axis free");
    expect(approx(fastest, std::sqrt(2.0f * 9.81f * 2.0f), 0.15f), "pendulum speed conserves energy");

    expect(world.joints().size() == 3, "three joints exist");
    world.removeBody(0);
    expect(world.joints().empty(), "removing a body removes its joints");
}

static void raycastFindsNearestSurface() {
    World world;
    addFloor(world);
    RigidBody& box = addTo(world, std::make_shared<BoxShape>(Vec3(1, 1, 1)), Vec3(0, 2, 0));
    RigidBody& ball = addTo(world, std::make_shared<SphereShape>(0.5f), Vec3(0, 6, 0));
    const Vec3 down(0, -3, 0);
    RayHit hit = world.raycast(Vec3(0, 10, 0), down);
    expect(hit.body == &ball && approx(hit.distance, 3.5f), "ray hits the sphere first");
    hit = world.raycast(Vec3(0.9f, 10, 0), down);
    expect(hit.body == &box && approx(hit.point, Vec3(0.9f, 3, 0)), "ray hits the box top");
    expect(approx(hit.normal, Vec3(0, 1, 0)), "box hit reports the face normal");
    hit = world.raycast(Vec3(5, 10, 0), down);
    expect(hit && approx(hit.distance, 10.0f), "ray hits the ground");
    expect(!world.raycast(Vec3(5, 10, 0), down, 9.0f), "ray respects its maximum distance");
    expect(!world.raycast(Vec3(0, 10, 0), Vec3(0, 1, 0)), "ray away from everything misses");
}

static void cameraRaysMatchItsView() {
    OrbitCamera camera;
    camera.target = Vec3(1, 2, 3);
    camera.yaw = 0.8f;
    camera.pitch = 0.4f;
    const Vec3 to_target = (camera.target - camera.position()).normalized();
    expect(approx(camera.rayThrough(0, 0, 1.5f), to_target), "centre ray points at the target");
    expect(approx((camera.target - camera.position()).length(), camera.distance, 1e-3f),
           "camera orbits at its distance");
    expect(camera.rayThrough(0, 1, 1.5f).y > to_target.y, "upper screen rays point higher");
    const Vec3 point = camera.position() + camera.rayThrough(0.3f, -0.6f, 1.5f) * 7.0f;
    float x = 0.0f, y = 0.0f;
    expect(camera.project(point, 1.5f, x, y) && approx(x, 0.3f, 1e-3f) && approx(y, -0.6f, 1e-3f),
           "project is the inverse of rayThrough");
    expect(!camera.project(camera.position() - camera.forward(), 1.5f, x, y), "points behind are rejected");
    expect(camera.rayThrough(1, 0, 1.5f).dot(camera.right()) > 0.0f, "right screen rays point right");
}

static void stopRestoresTheScene() {
    Editor editor;
    for (size_t id = 0; id < scenarioDefinitions().size(); ++id) {
        editor.load(id);
        std::vector<Vec3> start, first_run;
        for (size_t i = 0; i < editor.world.bodyCount(); ++i) start.push_back(editor.world.body(i)->position);
        const auto run = [&editor] {
            editor.play();
            for (int i = 0; i < 90; ++i) editor.step();
        };
        const auto matches = [&editor](const std::vector<Vec3>& expected) {
            for (size_t i = 0; i < expected.size(); ++i) {
                const Vec3 p = editor.world.body(i)->position;
                if (p.x != expected[i].x || p.y != expected[i].y || p.z != expected[i].z) return false;
            }
            return true;
        };
        run();
        for (size_t i = 0; i < start.size(); ++i) first_run.push_back(editor.world.body(i)->position);
        editor.fireBall();
        editor.selected = editor.world.body(editor.world.bodyCount() - 1);
        editor.world.setGravity(Vec3(0, 5, 0));
        for (int i = 0; i < 30; ++i) editor.step();
        editor.stop();
        expect(editor.state() == PlayState::Edit, "stop returns to editing");
        expect(editor.world.bodyCount() == start.size(), "stop removes bodies added while playing");
        expect(editor.selected == nullptr, "stop drops a selection that no longer exists");
        expect(matches(start), "stop restores every position");
        run();
        expect(matches(first_run), "a second run replays the first exactly");
    }
}

static void editorEditsBodies() {
    Editor editor;
    editor.newScene();
    RigidBody& box = editor.create(Preset::Box, Vec3(0, 3, 0));
    box.name = "Crate";
    editor.duplicateSelected();
    expect(editor.world.bodyCount() == 3 && editor.selected != &box, "duplicate adds and selects a copy");
    expect(Editor::label(*editor.selected, 2) == "Crate", "duplicate keeps the name");
    const RayHit hit = editor.pick(Vec3(0, 3, 10), Vec3(0, 0, -1));
    expect(hit.body == &box, "pick finds the body under the ray");
    expect(!editor.pick(Vec3(0, 10, 9), Vec3(0, -1, 0)), "pick ignores the ground");
    editor.play();
    editor.deleteSelected();
    expect(editor.world.bodyCount() == 3, "bodies cannot be deleted while playing");
    editor.stop();
    editor.deleteSelected();
    expect(editor.world.bodyCount() == 2 && !editor.selected, "delete removes the selected body");

    editor.play();
    editor.grab(editor.pick(Vec3(0, 3, 10), Vec3(0, 0, -1)));
    for (int i = 0; i < 240; ++i) editor.step();
    expect(approx(editor.grabPoint(), editor.grabTarget(), 0.3f), "a grabbed body hangs at the cursor");
}

static void gizmoMathIsConsistent() {
    float t = 0.0f;
    const Vec3 eye(3, 4, 10);
    const Vec3 on_axis(2.5f, 1, 0);
    expect(closestOnAxis(eye, (on_axis - eye).normalized(), Vec3(0, 1, 0), Vec3(1, 0, 0), t) && approx(t, 2.5f, 1e-3f),
           "a ray through the axis finds that point");
    expect(!closestOnAxis(eye, Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(1, 0, 0), t), "parallel rays are rejected");
    float from = 0.0f, to = 0.0f;
    const Vec3 axis(0, 1, 0);
    const Quat quarter = Quat::fromAxisAngle(axis, 0.5f);
    const Vec3 arm(1, 0, 0);
    angleOnPlane(eye, (arm - eye).normalized(), Vec3(0, 0, 0), axis, from);
    angleOnPlane(eye, (quarter.rotate(arm) - eye).normalized(), Vec3(0, 0, 0), axis, to);
    expect(approx(to - from, 0.5f, 1e-3f), "plane angle follows a rotation about the axis");
    const Vec3 euler(0.4f, -1.1f, 2.0f);
    expect(approx(toEuler(fromEuler(euler)), euler, 1e-3f), "euler angles survive a round trip");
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
    tinyBodyKeepsItsInertia();
    hullOfCubePointsIsCube();
    hullIsCentredOnItsCentroid();
    hullRejectsBadInput();
    faceManifoldHasFourCorners();
    crossedEdgesGiveOneContact();
    sphereHitsHullCorner();
    tallStackSettlesAndSleeps();
    impactWakesSleepingBody();
    frictionConeHoldsOrSlides();
    restitutionSetsBounceHeight();
    contactEventsBeginAndEnd();
    kinematicBodyCarriesOthers();
    jointsHoldTheirConstraints();
    raycastFindsNearestSurface();
    cameraRaysMatchItsView();
    stopRestoresTheScene();
    editorEditsBodies();
    gizmoMathIsConsistent();

    std::cout << checks << " checks, " << failures << " failures\n";
    return failures == 0 ? 0 : 1;
}
