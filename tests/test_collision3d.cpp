#include <iostream>
#include <cmath>
#include "TestCheck.h"
#include "physics3d/Components3D.h"
#include "physics3d/CollisionDispatch3D.h"
#include "physics3d/GJK_EPA.h"

using namespace Velox;

static void TestSphereSphere() {
    std::cout << "[Test] 3D Sphere-Sphere Collision... ";

    Collider3DComponent sA, sB;
    sA.Type = Collider3DType::Sphere; sA.Data.Radius = 1.0f;
    sB.Type = Collider3DType::Sphere; sB.Data.Radius = 1.0f;

    Transform3DComponent tA, tB;
    tA.Position = Vec3(0, 0, 0);
    tB.Position = Vec3(0, 1.5f, 0); // Overlapping by 0.5f along Y

    ContactManifold3D manifold;
    bool hit = CollisionDispatch3D::TestSphereSphere(1, sA, tA, 2, sB, tB, manifold);

    VELOX_CHECK(hit);
    VELOX_CHECK(manifold.pointCount == 1);
    VELOX_CHECK(std::abs(manifold.points[0].penetration - 0.5f) < 1e-4f);
    VELOX_CHECK(std::abs(manifold.normal.y - 1.0f) < 1e-4f);

    // Separated
    tB.Position = Vec3(0, 3.0f, 0);
    VELOX_CHECK(!CollisionDispatch3D::TestSphereSphere(1, sA, tA, 2, sB, tB, manifold));

    std::cout << "PASSED\n";
}

static void TestSpherePlane() {
    std::cout << "[Test] 3D Sphere-Plane Collision... ";

    Collider3DComponent sphere, plane;
    sphere.Type = Collider3DType::Sphere; sphere.Data.Radius = 1.0f;
    plane.Type = Collider3DType::Plane; plane.Data.PlaneNormal = Vec3(0, 1, 0); plane.Data.PlaneDistance = 0.0f;

    Transform3DComponent tSphere, tPlane;
    tSphere.Position = Vec3(0, 0.8f, 0); // Penetrating ground by 0.2f
    tPlane.Position = Vec3(0, 0, 0);

    ContactManifold3D manifold;
    bool hit = CollisionDispatch3D::TestSpherePlane(1, sphere, tSphere, 2, plane, tPlane, manifold);

    VELOX_CHECK(hit);
    VELOX_CHECK(manifold.pointCount == 1);
    VELOX_CHECK(std::abs(manifold.points[0].penetration - 0.2f) < 1e-4f);

    std::cout << "PASSED\n";
}

static void TestSphereBox() {
    std::cout << "[Test] 3D Sphere-Box Collision... ";

    Collider3DComponent sphere, box;
    sphere.Type = Collider3DType::Sphere; sphere.Data.Radius = 1.0f;
    box.Type = Collider3DType::Box; box.Data.BoxHalfExtents = Vec3(2, 2, 2);

    Transform3DComponent tSphere, tBox;
    tBox.Position = Vec3(0, 0, 0);
    tSphere.Position = Vec3(0, 2.8f, 0); // Touching top face (y=2), depth=0.2

    ContactManifold3D manifold;
    bool hit = CollisionDispatch3D::TestSphereBox(1, sphere, tSphere, 2, box, tBox, manifold);

    VELOX_CHECK(hit);
    VELOX_CHECK(manifold.pointCount == 1);
    VELOX_CHECK(std::abs(manifold.points[0].penetration - 0.2f) < 1e-3f);

    std::cout << "PASSED\n";
}

static void TestBoxBox() {
    std::cout << "[Test] 3D Box-Box SAT & Manifold Generation... ";

    Collider3DComponent bA, bB;
    bA.Type = Collider3DType::Box; bA.Data.BoxHalfExtents = Vec3(1, 1, 1);
    bB.Type = Collider3DType::Box; bB.Data.BoxHalfExtents = Vec3(1, 1, 1);

    Transform3DComponent tA, tB;
    tA.Position = Vec3(0, 0, 0);
    tB.Position = Vec3(0, 1.9f, 0); // Stacking with 0.1 penetration along Y

    ContactManifold3D manifold;
    bool hit = CollisionDispatch3D::TestBoxBox(1, bA, tA, 2, bB, tB, manifold);

    VELOX_CHECK(hit);
    VELOX_CHECK(manifold.pointCount == 4);
    for (int p = 0; p < manifold.pointCount; ++p) {
        VELOX_CHECK(std::abs(manifold.points[p].penetration - 0.1f) < 1e-3f);
        Vec3 pA = tA.Position + tA.Orientation.Rotate(manifold.points[p].localPointA);
        Vec3 pB = tB.Position + tB.Orientation.Rotate(manifold.points[p].localPointB);
        VELOX_CHECK(std::abs((pB - pA).Dot(manifold.normal) + 0.1f) < 1e-3f);
    }

    // Rotated 45-degree Box-Box clipping (must produce 4 clipped contact points with exact depth)
    tB.Orientation = Quat::FromAxisAngle(Vec3(0, 1, 0), 3.14159265f * 0.25f);
    manifold.Clear();
    hit = CollisionDispatch3D::TestBoxBox(1, bA, tA, 2, bB, tB, manifold);
    VELOX_CHECK(hit);
    VELOX_CHECK(manifold.pointCount == 4);
    VELOX_CHECK(std::abs(manifold.normal.y - 1.0f) < 1e-3f);

    // Edge-Edge contact: two boxes rotated 45 deg meeting at edges
    tA.Position = Vec3(0, 0, 0);
    tA.Orientation = Quat::FromAxisAngle(Vec3(0, 0, 1), 3.14159265f * 0.25f);
    tB.Position = Vec3(0, 2.75f, 0); // sqrt(2)*2 = 2.828 -> ~0.078 overlap
    tB.Orientation = Quat::FromAxisAngle(Vec3(1, 0, 0), 3.14159265f * 0.25f);
    manifold.Clear();
    hit = CollisionDispatch3D::TestBoxBox(1, bA, tA, 2, bB, tB, manifold);
    VELOX_CHECK(hit);
    VELOX_CHECK(manifold.pointCount >= 1);
    VELOX_CHECK(manifold.normal.y > 0.9f);

    // Separated along X
    tA.Orientation = Quat::Identity();
    tB.Orientation = Quat::Identity();
    tB.Position = Vec3(2.5f, 0, 0);
    manifold.Clear();
    VELOX_CHECK(!CollisionDispatch3D::TestBoxBox(1, bA, tA, 2, bB, tB, manifold));

    std::cout << "PASSED\n";
}

static void TestGJKEPA() {
    std::cout << "[Test] 3D GJK/EPA General Convex Collision... ";

    Collider3DComponent cA, cB;
    cA.Type = Collider3DType::ConvexMesh;
    // Simple tetrahedron vertices
    cA.Vertices = { Vec3(-1, 0, -1), Vec3(1, 0, -1), Vec3(0, 0, 1), Vec3(0, 2, 0) };

    cB.Type = Collider3DType::Sphere;
    cB.Data.Radius = 1.0f;

    Transform3DComponent tA, tB;
    tA.Position = Vec3(0, 0, 0);
    tB.Position = Vec3(0, 1.5f, 0);

    ContactManifold3D manifold;
    bool hit = GJK_EPA::TestConvexCollision(1, cA, tA, 2, cB, tB, manifold);

    VELOX_CHECK(hit);
    VELOX_CHECK(manifold.pointCount > 0);
    VELOX_CHECK(manifold.points[0].penetration > 0.0f);

    std::cout << "PASSED\n";
}

int main() {
    std::cout << "===============================================\n";
    std::cout << "  VELOX 3D NARROWPHASE & COLLISION (PHASE 3)\n";
    std::cout << "===============================================\n";

    TestSphereSphere();
    TestSpherePlane();
    TestSphereBox();
    TestBoxBox();
    TestGJKEPA();

    std::cout << "\n✅ ALL 3D NARROWPHASE & COLLISION TESTS PASSED!\n";
    return 0;
}
