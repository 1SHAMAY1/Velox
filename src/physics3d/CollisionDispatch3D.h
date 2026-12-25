#pragma once

/**
 * @file CollisionDispatch3D.h
 * @brief High-performance 3D narrowphase collision dispatcher with specialized analytical tests and GJK/EPA fallback.
 */

#include "Components3D.h"
#include "ContactManifold3D.h"
#include "GJK_EPA.h"

namespace Velox {

    class CollisionDispatch3D {
    public:
        static bool Collide(
            uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA, const PhysicalMaterial3DComponent* matA,
            uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB, const PhysicalMaterial3DComponent* matB,
            ContactManifold3D& outManifold
        );

        // Analytical Narrowphase Tests
        static bool TestSphereSphere(
            uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
            uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
            ContactManifold3D& outManifold
        );

        static bool TestSpherePlane(
            uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
            uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
            ContactManifold3D& outManifold
        );

        static bool TestSphereBox(
            uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
            uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
            ContactManifold3D& outManifold
        );

        static bool TestSphereCapsule(
            uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
            uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
            ContactManifold3D& outManifold
        );

        static bool TestCapsuleCapsule(
            uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
            uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
            ContactManifold3D& outManifold
        );

        static bool TestBoxPlane(
            uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
            uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
            ContactManifold3D& outManifold
        );

        static bool TestBoxBox(
            uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
            uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
            ContactManifold3D& outManifold
        );
    };

}
