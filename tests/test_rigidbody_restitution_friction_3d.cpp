#include <iostream>
#include <cmath>
#include "TestCheck.h"
#include "core/VelcoxECS.h"
#include "physics3d/PhysicsSystem3D.h"

using namespace Velox;

static void TestSphereRestitution3D() {
    std::cout << "[Test] 3D Bouncing Sphere Restitution... ";

    EntityManager em;
    PhysicsSystem3D physics;
    physics.Gravity = Vec3(0.0f, -9.81f, 0.0f);
    physics.SubSteps = 8;

    // Floor
    EntityID floor = em.CreateEntity();
    auto& tFloor = em.AddComponent<Transform3DComponent>(floor);
    tFloor.Position = Vec3(0, -1.0f, 0);
    auto& rbFloor = em.AddComponent<RigidBody3DComponent>(floor);
    rbFloor.IsStatic = true;
    rbFloor.InverseMass = 0.0f;
    auto& colFloor = em.AddComponent<Collider3DComponent>(floor);
    colFloor.Type = Collider3DType::Box;
    colFloor.Data.BoxHalfExtents = Vec3(20, 1, 20);
    auto& matFloor = em.AddComponent<PhysicalMaterial3DComponent>(floor);
    matFloor.Restitution = 0.8f;

    // Sphere dropped from 5.0m
    EntityID ball = em.CreateEntity();
    auto& tBall = em.AddComponent<Transform3DComponent>(ball);
    tBall.Position = Vec3(0, 5.0f, 0);
    auto& movBall = em.AddComponent<Movement3DComponent>(ball);
    movBall.LinearDamping = 0.0f;
    auto& rbBall = em.AddComponent<RigidBody3DComponent>(ball);
    rbBall.SetMass(1.0f, Mat3::SphereInertia(1.0f, 0.5f));
    auto& colBall = em.AddComponent<Collider3DComponent>(ball);
    colBall.Type = Collider3DType::Sphere;
    colBall.Data.Radius = 0.5f;
    auto& matBall = em.AddComponent<PhysicalMaterial3DComponent>(ball);
    matBall.Restitution = 0.8f;

    Real maxHeightAfterBounce = 0.0f;
    bool bounced = false;

    const float dt = 1.0f / 60.0f;
    for (int step = 0; step < 180; ++step) {
        physics.Step(em, dt);
        if (movBall.Velocity.y > 1.0f) {
            bounced = true;
        }
        if (bounced) {
            maxHeightAfterBounce = std::max(maxHeightAfterBounce, tBall.Position.y);
        }
    }

    VELOX_CHECK(bounced);
    // Dropped from 5m, sphere radius 0.5m (falls 4.5m), with e=0.8 expected peak bounce height is around 2.5m - 3.6m (strictly < 5.0m, no energy gain)
    VELOX_CHECK(maxHeightAfterBounce > 2.0f && maxHeightAfterBounce < 4.5f);

    std::cout << "PASSED\n";
}

int main() {
    std::cout << "========================================================\n";
    std::cout << "  VELOX 3D RESTITUTION & DYNAMICS (PHASE 4)\n";
    std::cout << "========================================================\n";

    TestSphereRestitution3D();

    std::cout << "\n✅ ALL 3D RESTITUTION & DYNAMICS TESTS PASSED!\n";
    return 0;
}
