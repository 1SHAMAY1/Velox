#include <iostream>
#include <cmath>
#include <vector>
#include "TestCheck.h"
#include <velox/Velox3DAPI.h>

int main() {
    std::cout << "===============================================\n";
    std::cout << "  VELOX 3D FLAT C API TESTS (PHASE 6)\n";
    std::cout << "===============================================\n";

    VeloxWorld3D* world = Velox3D_CreateWorld();
    VELOX_CHECK(world != nullptr);
    Velox3D_SetGravity(world, 0.0f, -9.81f, 0.0f);
    Velox3D_SetSubSteps(world, 8);

    // Floor
    Velox::EntityID floor = Velox3D_CreateEntity(world);
    Velox3D_AddTransform(world, floor, 0, -1.0f, 0, 1.0f, 0, 0, 0);
    Velox3D_AddRigidBody(world, floor, 0.0f, true);
    Velox3D_AddBoxCollider(world, floor, 50.0f, 1.0f, 50.0f);
    Velox3D_AddPhysicalMaterial(world, floor, 0.5f, 0.3f, 0.0f);

    // Dynamic Sphere
    Velox::EntityID ball = Velox3D_CreateEntity(world);
    Velox3D_AddTransform(world, ball, 0, 5.0f, 0, 1.0f, 0, 0, 0);
    Velox3D_AddMovement(world, ball);
    Velox3D_AddRigidBody(world, ball, 1.0f, false);
    Velox3D_AddSphereCollider(world, ball, 0.5f);
    Velox3D_AddPhysicalMaterial(world, ball, 0.5f, 0.3f, 0.5f);

    // Step world
    for (int i = 0; i < 60; ++i) {
        Velox3D_Step(world, 1.0f / 60.0f);
    }

    float x, y, z, qw, qx, qy, qz;
    Velox3D_GetTransform(world, ball, &x, &y, &z, &qw, &qx, &qy, &qz);
    VELOX_CHECK(y < 5.0f && y > 0.0f); // Ball fell due to gravity and stayed above floor

    // Raycast query (sphere / floor)
    Velox::EntityID hitEntity = 0;
    float hx, hy, hz, nx, ny, nz, dist;
    bool hit = Velox3D_Raycast(world, 0, 10.0f, 0, 0, -1.0f, 0, 20.0f, &hitEntity, &hx, &hy, &hz, &nx, &ny, &nz, &dist);
    VELOX_CHECK(hit);
    VELOX_CHECK(hitEntity == ball || hitEntity == floor);

    // Rotated OBB Box Raycast check (45 deg around Y)
    Velox::EntityID rotBox = Velox3D_CreateEntity(world);
    float halfAngle = 3.14159265f * 0.25f * 0.5f;
    Velox3D_AddTransform(world, rotBox, 10.0f, 2.0f, 0.0f, std::cos(halfAngle), 0.0f, std::sin(halfAngle), 0.0f);
    Velox3D_AddRigidBody(world, rotBox, 0.0f, true);
    Velox3D_AddBoxCollider(world, rotBox, 1.0f, 1.0f, 1.0f);
    Velox3D_Step(world, 1.0f / 60.0f); // Refresh broadphase
    // Ray along -X aimed at corner offset (10, 2, 1.2) -> misses true rotated box if outside diamond, hits at (10, 2, 0.5)
    bool hitRot = Velox3D_Raycast(world, 15.0f, 2.0f, 0.5f, -1.0f, 0.0f, 0.0f, 10.0f, &hitEntity, &hx, &hy, &hz, &nx, &ny, &nz, &dist);
    VELOX_CHECK(hitRot && hitEntity == rotBox);
    // Normal of 45-deg rotated face must be ~(+0.707, 0, +0.707)
    VELOX_CHECK(std::abs(nx - 0.7071f) < 0.05f && std::abs(nz - 0.7071f) < 0.05f);

    // Capsule Raycast check
    Velox::EntityID cap = Velox3D_CreateEntity(world);
    Velox3D_AddTransform(world, cap, -10.0f, 2.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world, cap, 0.0f, true);
    Velox3D_AddCapsuleCollider(world, cap, 0.5f, 1.0f);
    Velox3D_Step(world, 1.0f / 60.0f);
    bool hitCap = Velox3D_Raycast(world, -15.0f, 2.0f, 0.0f, 1.0f, 0.0f, 0.0f, 10.0f, &hitEntity, &hx, &hy, &hz, &nx, &ny, &nz, &dist);
    VELOX_CHECK(hitCap && hitEntity == cap && std::abs(dist - 4.5f) < 0.05f);

    // Pressure/Volume conservation check on an octahedron
    VeloxWorld3D* pWorld = Velox3D_CreateWorld();
    Velox3D_SetGravity(pWorld, 0.0f, 0.0f, 0.0f);
    float octVerts[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    std::vector<Velox::EntityID> octNodes;
    for (int i = 0; i < 6; ++i) {
        auto n = Velox3D_CreateEntity(pWorld);
        Velox3D_AddTransform(pWorld, n, octVerts[i][0], octVerts[i][1], octVerts[i][2], 1, 0, 0, 0);
        Velox3D_AddMovement(pWorld, n);
        Velox3D_AddRigidBody(pWorld, n, 0.5f, false);
        octNodes.push_back(n);
    }
    int octTris[] = {
        0,2,4, 4,2,1, 1,2,5, 5,2,0,
        4,3,0, 1,3,4, 5,3,1, 0,3,5
    };
    Velox3D_AddPressureConstraint(pWorld, octNodes.data(), 6, octTris, 24, 1.25f, 0.0001f);
    for (int i = 0; i < 30; ++i) Velox3D_Step(pWorld, 1.0f / 60.0f);
    Velox3D_GetTransform(pWorld, octNodes[0], &x, &y, &z, &qw, &qx, &qy, &qz);
    VELOX_CHECK(x > 1.04f && x < 1.3f); // Inflated radially under 1.25x target volume
    Velox3D_DestroyWorld(pWorld);

    // Clean up
    Velox3D_DestroyWorld(world);

    std::cout << "\n✅ ALL 3D FLAT C API TESTS PASSED SUCCESSFULLY!\n";
    return 0;
}
