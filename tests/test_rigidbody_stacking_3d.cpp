#include <iostream>
#include <cmath>
#include <vector>
#include "TestCheck.h"
#include "core/VelcoxECS.h"
#include "physics3d/PhysicsSystem3D.h"

using namespace Velox;

static void TestBoxStacking3D() {
    std::cout << "[Test] 3D Rigid Body 5-Box Stacking Stability... ";

    EntityManager em;
    PhysicsSystem3D physics;
    physics.Gravity = Vec3(0.0f, -9.81f, 0.0f);
    physics.SubSteps = 8;

    // Create static floor box at y = 0
    EntityID floor = em.CreateEntity();
    auto& tFloor = em.AddComponent<Transform3DComponent>(floor);
    tFloor.Position = Vec3(0, -1.0f, 0);

    auto& rbFloor = em.AddComponent<RigidBody3DComponent>(floor);
    rbFloor.IsStatic = true;
    rbFloor.InverseMass = 0.0f;

    auto& colFloor = em.AddComponent<Collider3DComponent>(floor);
    colFloor.Type = Collider3DType::Box;
    colFloor.Data.BoxHalfExtents = Vec3(50.0f, 1.0f, 50.0f);

    auto& matFloor = em.AddComponent<PhysicalMaterial3DComponent>(floor);
    matFloor.StaticFriction = 0.6f;
    matFloor.DynamicFriction = 0.4f;
    matFloor.Restitution = 0.0f;

    // Stack 5 boxes (size 1.0m, halfExtents 0.5m)
    const int boxCount = 5;
    std::vector<EntityID> boxes;

    for (int i = 0; i < boxCount; ++i) {
        EntityID b = em.CreateEntity();
        boxes.push_back(b);

        auto& t = em.AddComponent<Transform3DComponent>(b);
        t.Position = Vec3(0, 0.6f + i * 1.05f, 0); // initial slight separation

        auto& mov = em.AddComponent<Movement3DComponent>(b);
        mov.LinearDamping = 0.1f;
        mov.AngularDamping = 0.1f;

        auto& rb = em.AddComponent<RigidBody3DComponent>(b);
        rb.SetMass(1.0f, Mat3::BoxInertia(1.0f, Vec3(0.5f, 0.5f, 0.5f)));

        auto& col = em.AddComponent<Collider3DComponent>(b);
        col.Type = Collider3DType::Box;
        col.Data.BoxHalfExtents = Vec3(0.5f, 0.5f, 0.5f);

        auto& mat = em.AddComponent<PhysicalMaterial3DComponent>(b);
        mat.StaticFriction = 0.6f;
        mat.DynamicFriction = 0.4f;
        mat.Restitution = 0.0f;
    }

    // Step physics for 120 steps (2 seconds at 60Hz)
    const float dt = 1.0f / 60.0f;
    for (int step = 0; step < 120; ++step) {
        physics.Step(em, dt);
    }

    // Verify stack order and stability (no tunneling, boxes resting on top of each other)
    for (int i = 0; i < boxCount; ++i) {
        const auto& t = em.GetComponent<Transform3DComponent>(boxes[i]);
        const auto& mov = em.GetComponent<Movement3DComponent>(boxes[i]);

        Real expectedY = 0.5f + i * 1.0f;
        // Verify position is near expected resting height
        VELOX_CHECK(std::abs(t.Position.y - expectedY) < 0.25f);
        // Verify horizontal drift is minimal
        VELOX_CHECK(std::abs(t.Position.x) < 0.1f);
        VELOX_CHECK(std::abs(t.Position.z) < 0.1f);
        // Verify residual velocity is small
        VELOX_CHECK(mov.Velocity.Magnitude() < 0.5f);
    }

    std::cout << "PASSED\n";
}

static void TestBoxStackingSubSteps4AndWakeUp() {
    std::cout << "[Test] 3D Stacking (SubSteps=4) & Sleep Wake-Up... ";

    EntityManager em;
    PhysicsSystem3D physics;
    physics.Gravity = Vec3(0.0f, -9.81f, 0.0f);
    physics.SubSteps = 4;

    EntityID floor = em.CreateEntity();
    em.AddComponent<Transform3DComponent>(floor).Position = Vec3(0, -1.0f, 0);
    auto& rbFloor = em.AddComponent<RigidBody3DComponent>(floor);
    rbFloor.IsStatic = true; rbFloor.InverseMass = 0.0f;
    auto& colFloor = em.AddComponent<Collider3DComponent>(floor);
    colFloor.Type = Collider3DType::Box; colFloor.Data.BoxHalfExtents = Vec3(50, 1, 50);
    auto& matFloor = em.AddComponent<PhysicalMaterial3DComponent>(floor);
    matFloor.StaticFriction = 0.7f; matFloor.DynamicFriction = 0.5f; matFloor.Restitution = 0.0f;

    EntityID box = em.CreateEntity();
    em.AddComponent<Transform3DComponent>(box).Position = Vec3(0, 0.501f, 0);
    em.AddComponent<Movement3DComponent>(box);
    em.AddComponent<RigidBody3DComponent>(box).SetMass(1.0f, Mat3::BoxInertia(1.0f, Vec3(0.5f, 0.5f, 0.5f)));
    auto& colBox = em.AddComponent<Collider3DComponent>(box);
    colBox.Type = Collider3DType::Box; colBox.Data.BoxHalfExtents = Vec3(0.5f, 0.5f, 0.5f);
    auto& matBox = em.AddComponent<PhysicalMaterial3DComponent>(box);
    matBox.StaticFriction = 0.7f; matBox.DynamicFriction = 0.5f; matBox.Restitution = 0.0f;

    // Step 1.5s -> box must settle and fall asleep
    for (int i = 0; i < 90; ++i) physics.Step(em, 1.0f / 60.0f);
    VELOX_CHECK(em.GetComponent<RigidBody3DComponent>(box).IsSleeping);

    // Fire a fast sphere into the sleeping box -> must wake up and move
    EntityID striker = em.CreateEntity();
    em.AddComponent<Transform3DComponent>(striker).Position = Vec3(-3.0f, 0.5f, 0.0f);
    auto& movS = em.AddComponent<Movement3DComponent>(striker);
    movS.Velocity = Vec3(12.0f, 0.0f, 0.0f);
    em.AddComponent<RigidBody3DComponent>(striker).SetMass(2.0f, Mat3::SphereInertia(2.0f, 0.4f));
    auto& colS = em.AddComponent<Collider3DComponent>(striker);
    colS.Type = Collider3DType::Sphere; colS.Data.Radius = 0.4f;

    for (int i = 0; i < 30; ++i) physics.Step(em, 1.0f / 60.0f);
    VELOX_CHECK(!em.GetComponent<RigidBody3DComponent>(box).IsSleeping);
    VELOX_CHECK(em.GetComponent<Transform3DComponent>(box).Position.x > 0.2f);

    std::cout << "PASSED\n";
}

int main() {
    std::cout << "===============================================\n";
    std::cout << "  VELOX 3D RIGID BODY STACKING (PHASE 4)\n";
    std::cout << "===============================================\n";

    TestBoxStacking3D();
    TestBoxStackingSubSteps4AndWakeUp();

    std::cout << "\n✅ ALL 3D RIGID BODY STACKING TESTS PASSED!\n";
    return 0;
}
