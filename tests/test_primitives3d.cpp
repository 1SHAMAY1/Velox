#include <iostream>
#include <vector>
#include "TestCheck.h"
#include "physics3d/Components3D.h"
#include "physics3d/DynamicTree3D.h"
#include "physics3d/SpatialHash3D.h"

using namespace Velox;

static void TestComponents3D() {
    std::cout << "[Test] 3D Components & Bounding Volume Computations... ";

    Transform3DComponent transform;
    transform.Position = Vec3(10.0f, 20.0f, 30.0f);
    transform.Orientation = Quat::FromAxisAngle(Vec3(0, 1, 0), 3.14159265f / 2.0f);

    RigidBody3DComponent rb;
    rb.SetMass(5.0f, Mat3::BoxInertia(5.0f, Vec3(1.0f, 2.0f, 3.0f)));
    VELOX_CHECK(!rb.IsStatic);
    VELOX_CHECK(std::abs(rb.Mass - 5.0f) < 1e-5f);
    VELOX_CHECK(std::abs(rb.InverseMass - 0.2f) < 1e-5f);

    Collider3DComponent boxCollider;
    boxCollider.Type = Collider3DType::Box;
    boxCollider.Data.BoxHalfExtents = Vec3(1.0f, 1.0f, 1.0f);

    AABB3D worldAABB = boxCollider.ComputeWorldAABB(transform);
    VELOX_CHECK(worldAABB.Contains(transform.Position));
    VELOX_CHECK(std::abs(worldAABB.Center().x - 10.0f) < 1e-3f);
    VELOX_CHECK(std::abs(worldAABB.Center().y - 20.0f) < 1e-3f);
    VELOX_CHECK(std::abs(worldAABB.Center().z - 30.0f) < 1e-3f);

    std::cout << "PASSED\n";
}

static void TestDynamicTree3D() {
    std::cout << "[Test] 3D Dynamic AABB Tree Insertion, Query & Raycast... ";

    DynamicTree3D tree;
    AABB3D b1(Vec3(0, 0, 0), Vec3(2, 2, 2));
    AABB3D b2(Vec3(10, 10, 10), Vec3(12, 12, 12));
    AABB3D b3(Vec3(20, 20, 20), Vec3(22, 22, 22));

    int32_t leaf1 = tree.InsertLeaf(101, b1);
    int32_t leaf2 = tree.InsertLeaf(102, b2);
    int32_t leaf3 = tree.InsertLeaf(103, b3);

    VELOX_CHECK(tree.GetNodeCount() > 0);

    // Query overlapping b1
    std::vector<uint32_t> queryResults;
    AABB3D searchBox(Vec3(1, 1, 1), Vec3(3, 3, 3));
    tree.Query(searchBox, [&](uint32_t entity) {
        queryResults.push_back(entity);
        return true;
    });

    VELOX_CHECK(queryResults.size() == 1);
    VELOX_CHECK(queryResults[0] == 101);

    // Raycast through b2
    Vec3 rayOrigin(11, 0, 11);
    Vec3 rayDir(0, 1, 0); // Shooting straight up along Y
    uint32_t hitEntity = 0;
    Real minHitT = 1000.0f;

    tree.Raycast(rayOrigin, rayDir, 50.0f, [&](uint32_t entity, Real hitT) {
        hitEntity = entity;
        minHitT = hitT;
        return hitT; // Clip ray
    });

    VELOX_CHECK(hitEntity == 102);
    VELOX_CHECK(minHitT >= 9.8f && minHitT <= 10.2f); // Hits bottom face at y=10 (with fat margin)

    // Move leaf
    AABB3D movedB1(Vec3(100, 100, 100), Vec3(102, 102, 102));
    tree.MoveLeaf(leaf1, movedB1, Vec3(0, 0, 0));

    queryResults.clear();
    tree.Query(searchBox, [&](uint32_t entity) {
        queryResults.push_back(entity);
        return true;
    });
    VELOX_CHECK(queryResults.empty()); // No longer at old position

    // Remove leaf
    tree.RemoveLeaf(leaf2);
    tree.RemoveLeaf(leaf3);
    tree.RemoveLeaf(leaf1);

    std::cout << "PASSED\n";
}

static void TestSpatialHash3D() {
    std::cout << "[Test] 3D Flat Spatial Hash Grid Partitioning... ";

    SpatialHash3D grid(4.0f, 1024);
    AABB3D sphereAABB(Vec3(1, 1, 1), Vec3(3, 3, 3));
    AABB3D farAABB(Vec3(50, 50, 50), Vec3(52, 52, 52));

    grid.Insert(1, sphereAABB);
    grid.Insert(2, farAABB);

    std::vector<uint32_t> results;
    grid.Query(AABB3D(Vec3(0, 0, 0), Vec3(2, 2, 2)), [&](uint32_t e) {
        results.push_back(e);
        return true;
    });

    VELOX_CHECK(!results.empty());
    VELOX_CHECK(results[0] == 1);

    grid.Clear();
    results.clear();
    grid.Query(AABB3D(Vec3(0, 0, 0), Vec3(2, 2, 2)), [&](uint32_t e) {
        results.push_back(e);
        return true;
    });
    VELOX_CHECK(results.empty());

    std::cout << "PASSED\n";
}

int main() {
    std::cout << "===============================================\n";
    std::cout << "  VELOX 3D ECS & SPATIAL BROADPHASE (PHASE 2)\n";
    std::cout << "===============================================\n";

    TestComponents3D();
    TestDynamicTree3D();
    TestSpatialHash3D();

    std::cout << "\n✅ ALL 3D ECS & SPATIAL BROADPHASE TESTS PASSED!\n";
    return 0;
}
