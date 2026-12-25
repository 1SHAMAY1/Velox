#pragma once

/**
 * @file GJK_EPA.h
 * @brief Gilbert-Johnson-Keerthi (GJK) and Expanding Polytope Algorithm (EPA) for general convex 3D collisions.
 */

#include "../math/Vec3.h"
#include "Components3D.h"
#include "ContactManifold3D.h"

namespace Velox {

    struct GJKSupportPoint {
        Vec3 pointA;     ///< Point on Body A in world space
        Vec3 pointB;     ///< Point on Body B in world space
        Vec3 v;          ///< Minkowski difference: pointA - pointB
    };

    struct GJKSimplex {
        GJKSupportPoint points[4];
        int size = 0;

        void Push(const GJKSupportPoint& p) {
            points[3] = points[2];
            points[2] = points[1];
            points[1] = points[0];
            points[0] = p;
            if (size < 4) size++;
        }

        void Set(const GJKSupportPoint& a) {
            points[0] = a;
            size = 1;
        }

        void Set(const GJKSupportPoint& a, const GJKSupportPoint& b) {
            points[0] = a; points[1] = b;
            size = 2;
        }

        void Set(const GJKSupportPoint& a, const GJKSupportPoint& b, const GJKSupportPoint& c) {
            points[0] = a; points[1] = b; points[2] = c;
            size = 3;
        }

        void Set(const GJKSupportPoint& a, const GJKSupportPoint& b, const GJKSupportPoint& c, const GJKSupportPoint& d) {
            points[0] = a; points[1] = b; points[2] = c; points[3] = d;
            size = 4;
        }
    };

    class GJK_EPA {
    public:
        static Vec3 GetSupportPoint(const Collider3DComponent& col, const Transform3DComponent& trans, const Vec3& dir);

        static GJKSupportPoint GetMinkowskiSupport(
            const Collider3DComponent& colA, const Transform3DComponent& transA,
            const Collider3DComponent& colB, const Transform3DComponent& transB,
            const Vec3& dir
        );

        /// Determines if two convex shapes intersect using 3D GJK.
        static bool Intersects(
            const Collider3DComponent& colA, const Transform3DComponent& transA,
            const Collider3DComponent& colB, const Transform3DComponent& transB,
            GJKSimplex& outSimplex
        );

        /// Runs EPA on the GJK simplex to find minimum penetration depth, normal, and contact points.
        static bool RunEPA(
            const Collider3DComponent& colA, const Transform3DComponent& transA,
            const Collider3DComponent& colB, const Transform3DComponent& transB,
            GJKSimplex& simplex,
            Vec3& outNormal, Real& outDepth, Vec3& outPointA, Vec3& outPointB
        );

        /// High-level GJK+EPA collision test populating a ContactManifold3D
        static bool TestConvexCollision(
            uint32_t entityA, const Collider3DComponent& colA, const Transform3DComponent& transA,
            uint32_t entityB, const Collider3DComponent& colB, const Transform3DComponent& transB,
            ContactManifold3D& outManifold
        );

    private:
        static bool UpdateSimplex(GJKSimplex& simplex, Vec3& dir);
        static bool DoLine(GJKSimplex& simplex, Vec3& dir);
        static bool DoTriangle(GJKSimplex& simplex, Vec3& dir);
        static bool DoTetrahedron(GJKSimplex& simplex, Vec3& dir);
    };

}
