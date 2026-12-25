#include <iostream>
#include <cmath>
#include "TestCheck.h"
#include "core/VelcoxECS.h"
#include "physics3d/PhysicsSystem3D.h"
#include "physics3d/Joints3D.h"

using namespace Velox;

static void TestDistanceJoint3D() {
    std::cout << "[Test] 3D XPBD Distance Joint Pendulum... ";

    EntityManager em;
    PhysicsSystem3D physics;
    physics.Gravity = Vec3(0, -9.81f, 0);
    physics.SubSteps = 8;

    // Anchor static body at (0, 10, 0)
    EntityID anchor = em.CreateEntity();
    auto& tA = em.AddComponent<Transform3DComponent>(anchor);
    tA.Position = Vec3(0, 10.0f, 0);
    auto& rbA = em.AddComponent<RigidBody3DComponent>(anchor);
    rbA.IsStatic = true;
    rbA.InverseMass = 0.0f;

    // Bob dynamic body at (3, 10, 0)
    EntityID bob = em.CreateEntity();
    auto& tB = em.AddComponent<Transform3DComponent>(bob);
    tB.Position = Vec3(3.0f, 10.0f, 0);
    auto& movB = em.AddComponent<Movement3DComponent>(bob);
    auto& rbB = em.AddComponent<RigidBody3DComponent>(bob);
    rbB.SetMass(1.0f, Mat3::SphereInertia(1.0f, 0.5f));

    // Distance joint of length 3.0m
    EntityID jointEntity = em.CreateEntity();
    auto& joint = em.AddComponent<Joint3DComponent>(jointEntity);
    joint.Type = Joint3DType::Distance;
    joint.BodyA = anchor;
    joint.BodyB = bob;
    joint.LocalAnchorA = Vec3::Zero();
    joint.LocalAnchorB = Vec3::Zero();
    joint.TargetDistance = 3.0f;
    joint.Compliance = 0.0f; // Rigid

    // Step physics for 120 steps (2 seconds)
    const float dt = 1.0f / 60.0f;
    for (int step = 0; step < 120; ++step) {
        physics.Step(em, dt);
        Real d = (tB.Position - tA.Position).Magnitude();
        // Verify distance remains 3.0m with zero drift
        VELOX_CHECK(std::abs(d - 3.0f) < 0.05f);
    }

    std::cout << "PASSED\n";
}

static void TestBallAndSocketJoint3D() {
    std::cout << "[Test] 3D Ball-and-Socket Joint Chain... ";

    EntityManager em;
    PhysicsSystem3D physics;
    physics.Gravity = Vec3(0, -9.81f, 0);
    physics.SubSteps = 8;

    // Static Base
    EntityID base = em.CreateEntity();
    auto& tBase = em.AddComponent<Transform3DComponent>(base);
    tBase.Position = Vec3(0, 5.0f, 0);
    auto& rbBase = em.AddComponent<RigidBody3DComponent>(base);
    rbBase.IsStatic = true;
    rbBase.InverseMass = 0.0f;

    // Dynamic link
    EntityID link = em.CreateEntity();
    auto& tLink = em.AddComponent<Transform3DComponent>(link);
    tLink.Position = Vec3(0, 4.0f, 0);
    auto& movLink = em.AddComponent<Movement3DComponent>(link);
    auto& rbLink = em.AddComponent<RigidBody3DComponent>(link);
    rbLink.SetMass(1.0f, Mat3::BoxInertia(1.0f, Vec3(0.1f, 0.5f, 0.1f)));

    EntityID jointEntity = em.CreateEntity();
    auto& joint = em.AddComponent<Joint3DComponent>(jointEntity);
    joint.Type = Joint3DType::BallAndSocket;
    joint.BodyA = base;
    joint.BodyB = link;
    joint.LocalAnchorA = Vec3(0, 0, 0);
    joint.LocalAnchorB = Vec3(0, 1.0f, 0);

    const float dt = 1.0f / 60.0f;
    for (int step = 0; step < 60; ++step) {
        physics.Step(em, dt);
        Vec3 pAnchorA = tBase.Position + tBase.Orientation.Rotate(joint.LocalAnchorA);
        Vec3 pAnchorB = tLink.Position + tLink.Orientation.Rotate(joint.LocalAnchorB);
        VELOX_CHECK((pAnchorA - pAnchorB).Magnitude() < 0.05f);
    }

    std::cout << "PASSED\n";
}

static void TestHingeJoint3D() {
    std::cout << "[Test] 3D Revolute Hinge Axis Alignment... ";

    EntityManager em;
    PhysicsSystem3D physics;
    physics.Gravity = Vec3(0, -9.81f, 0);
    physics.SubSteps = 8;

    EntityID base = em.CreateEntity();
    auto& tBase = em.AddComponent<Transform3DComponent>(base);
    tBase.Position = Vec3(0, 5.0f, 0);
    auto& rbBase = em.AddComponent<RigidBody3DComponent>(base);
    rbBase.IsStatic = true;
    rbBase.InverseMass = 0.0f;

    EntityID flap = em.CreateEntity();
    auto& tFlap = em.AddComponent<Transform3DComponent>(flap);
    tFlap.Position = Vec3(1.0f, 5.0f, 0);
    auto& movFlap = em.AddComponent<Movement3DComponent>(flap);
    auto& rbFlap = em.AddComponent<RigidBody3DComponent>(flap);
    rbFlap.SetMass(1.0f, Mat3::BoxInertia(1.0f, Vec3(0.5f, 0.1f, 0.5f)));

    // Hinge rotating around Z axis
    EntityID jointEntity = em.CreateEntity();
    auto& joint = em.AddComponent<Joint3DComponent>(jointEntity);
    joint.Type = Joint3DType::Hinge;
    joint.BodyA = base;
    joint.BodyB = flap;
    joint.LocalAnchorA = Vec3(0, 0, 0);
    joint.LocalAnchorB = Vec3(-1.0f, 0, 0);
    joint.LocalAxisA = Vec3(0, 0, 1);
    joint.LocalAxisB = Vec3(0, 0, 1);

    const float dt = 1.0f / 60.0f;
    for (int step = 0; step < 60; ++step) {
        physics.Step(em, dt);
        Vec3 axisA = tBase.Orientation.Rotate(joint.LocalAxisA).Normalized();
        Vec3 axisB = tFlap.Orientation.Rotate(joint.LocalAxisB).Normalized();
        // Alignment cross product should be approximately zero
        VELOX_CHECK(axisA.Cross(axisB).Magnitude() < 0.05f);
    }

    std::cout << "PASSED\n";
}

int main() {
    std::cout << "===============================================\n";
    std::cout << "  VELOX 3D CONSTRAINTS & JOINTS (PHASE 5)\n";
    std::cout << "===============================================\n";

    TestDistanceJoint3D();
    TestBallAndSocketJoint3D();
    TestHingeJoint3D();

    std::cout << "\n✅ ALL 3D CONSTRAINTS & JOINTS TESTS PASSED!\n";
    return 0;
}
