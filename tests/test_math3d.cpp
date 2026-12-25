#include <iostream>
#include <cmath>
#include "TestCheck.h"
#include "math/Vec3.h"
#include "math/Mat3.h"
#include "math/Quat.h"
#include "math/AABB3D.h"

using namespace Velox;

static void TestVec3() {
    std::cout << "[Test] Vec3 SIMD & Vector Math... ";
    Vec3 a(1.0f, 2.0f, 3.0f);
    Vec3 b(4.0f, 5.0f, 6.0f);

    Vec3 add = a + b;
    VELOX_CHECK(std::abs(add.x - 5.0f) < 1e-5f);
    VELOX_CHECK(std::abs(add.y - 7.0f) < 1e-5f);
    VELOX_CHECK(std::abs(add.z - 9.0f) < 1e-5f);

    Vec3 sub = b - a;
    VELOX_CHECK(std::abs(sub.x - 3.0f) < 1e-5f);
    VELOX_CHECK(std::abs(sub.y - 3.0f) < 1e-5f);
    VELOX_CHECK(std::abs(sub.z - 3.0f) < 1e-5f);

    Real dot = a.Dot(b);
    VELOX_CHECK(std::abs(dot - 32.0f) < 1e-5f); // 1*4 + 2*5 + 3*6 = 4 + 10 + 18 = 32

    Vec3 cross = a.Cross(b);
    // (2*6 - 3*5, 3*4 - 1*6, 1*5 - 2*4) = (-3, 6, -3)
    VELOX_CHECK(std::abs(cross.x - (-3.0f)) < 1e-5f);
    VELOX_CHECK(std::abs(cross.y - 6.0f) < 1e-5f);
    VELOX_CHECK(std::abs(cross.z - (-3.0f)) < 1e-5f);

    Vec3 v(3.0f, 0.0f, 4.0f);
    VELOX_CHECK(std::abs(v.Magnitude() - 5.0f) < 1e-5f);
    Vec3 norm = v.Normalized();
    VELOX_CHECK(std::abs(norm.x - 0.6f) < 1e-5f);
    VELOX_CHECK(std::abs(norm.z - 0.8f) < 1e-5f);

    std::cout << "PASSED\n";
}

static void TestQuat() {
    std::cout << "[Test] Quat Rotation, Slerp & Angular Velocity Integration... ";
    // Rotate 90 degrees around Y axis
    Quat q = Quat::FromAxisAngle(Vec3(0, 1, 0), 3.14159265f / 2.0f);
    Vec3 v(1, 0, 0);
    Vec3 rotated = q.Rotate(v);
    VELOX_CHECK(std::abs(rotated.x) < 1e-4f);
    VELOX_CHECK(std::abs(rotated.y) < 1e-4f);
    VELOX_CHECK(std::abs(rotated.z - (-1.0f)) < 1e-4f);

    Vec3 unrotated = q.Unrotate(rotated);
    VELOX_CHECK(std::abs(unrotated.x - 1.0f) < 1e-4f);
    VELOX_CHECK(std::abs(unrotated.y) < 1e-4f);
    VELOX_CHECK(std::abs(unrotated.z) < 1e-4f);

    // Matrix conversion
    Mat3 rotMat = q.ToRotationMatrix();
    Vec3 matRotated = rotMat * v;
    VELOX_CHECK(std::abs(matRotated.x - rotated.x) < 1e-4f);
    VELOX_CHECK(std::abs(matRotated.y - rotated.y) < 1e-4f);
    VELOX_CHECK(std::abs(matRotated.z - rotated.z) < 1e-4f);

    // Slerp
    Quat qStart = Quat::Identity();
    Quat qEnd = Quat::FromAxisAngle(Vec3(0, 1, 0), 3.14159265f);
    Quat qMid = Quat::Slerp(qStart, qEnd, 0.5f);
    Vec3 midRot = qMid.Rotate(v);
    VELOX_CHECK(std::abs(midRot.x) < 1e-3f);
    VELOX_CHECK(std::abs(std::abs(midRot.z) - 1.0f) < 1e-3f);

    // Angular velocity integration
    Quat qInt = Quat::Identity();
    Vec3 omega(0, 1.0f, 0); // 1 rad/s around Y
    qInt.IntegrateAngularVelocity(omega, 0.1f);
    VELOX_CHECK(std::abs(qInt.Magnitude() - 1.0f) < 1e-5f);

    std::cout << "PASSED\n";
}

static void TestMat3() {
    std::cout << "[Test] Mat3 Inversion & Inertia Tensors... ";
    Mat3 I = Mat3::Identity();
    VELOX_CHECK(std::abs(I.Determinant() - 1.0f) < 1e-5f);

    Mat3 A(
        1, 2, 3,
        0, 1, 4,
        5, 6, 0
    );
    Real det = A.Determinant();
    VELOX_CHECK(std::abs(det - 1.0f) < 1e-5f);

    Mat3 invA = A.Inverse();
    Mat3 prod = A * invA;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            Real expected = (r == c) ? 1.0f : 0.0f;
            VELOX_CHECK(std::abs(prod.m[r][c] - expected) < 1e-4f);
        }
    }

    // Box Inertia
    Mat3 boxInertia = Mat3::BoxInertia(12.0f, Vec3(1, 2, 3)); // m=12, h=(1,2,3)
    // Ix = (1/3)*12*(4+9) = 4*13 = 52
    // Iy = (1/3)*12*(1+9) = 4*10 = 40
    // Iz = (1/3)*12*(1+4) = 4*5 = 20
    VELOX_CHECK(std::abs(boxInertia.m[0][0] - 52.0f) < 1e-4f);
    VELOX_CHECK(std::abs(boxInertia.m[1][1] - 40.0f) < 1e-4f);
    VELOX_CHECK(std::abs(boxInertia.m[2][2] - 20.0f) < 1e-4f);

    // Sphere Inertia
    Mat3 sphereInertia = Mat3::SphereInertia(10.0f, 2.0f); // (2/5)*10*4 = 16
    VELOX_CHECK(std::abs(sphereInertia.m[0][0] - 16.0f) < 1e-4f);
    VELOX_CHECK(std::abs(sphereInertia.m[1][1] - 16.0f) < 1e-4f);
    VELOX_CHECK(std::abs(sphereInertia.m[2][2] - 16.0f) < 1e-4f);

    std::cout << "PASSED\n";
}

static void TestAABB3D() {
    std::cout << "[Test] AABB3D Overlap & Slab Raycast... ";
    AABB3D aabb1(Vec3(-1, -1, -1), Vec3(1, 1, 1));
    AABB3D aabb2(Vec3(0.5f, 0.5f, 0.5f), Vec3(2, 2, 2));
    AABB3D aabb3(Vec3(3, 3, 3), Vec3(4, 4, 4));

    VELOX_CHECK(aabb1.Overlaps(aabb2));
    VELOX_CHECK(!aabb1.Overlaps(aabb3));

    // Raycast hit
    Vec3 rayOrigin(0, 0, -5);
    Vec3 rayDir(0, 0, 1);
    Real hitT = 0;
    bool hit = aabb1.Raycast(rayOrigin, rayDir, 10.0f, hitT);
    VELOX_CHECK(hit);
    VELOX_CHECK(std::abs(hitT - 4.0f) < 1e-4f); // Enters at z = -1

    // Raycast miss
    Vec3 missOrigin(5, 5, -5);
    bool miss = aabb1.Raycast(missOrigin, rayDir, 10.0f, hitT);
    VELOX_CHECK(!miss);

    std::cout << "PASSED\n";
}

int main() {
    std::cout << "========================================\n";
    std::cout << "  VELOX 3D MATH FOUNDATION TESTS (PHASE 1)\n";
    std::cout << "========================================\n";

    TestVec3();
    TestQuat();
    TestMat3();
    TestAABB3D();

    std::cout << "\n✅ ALL 3D MATH UNIT TESTS PASSED SUCCESSFULLY!\n";
    return 0;
}
