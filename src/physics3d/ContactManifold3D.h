#pragma once

/**
 * @file ContactManifold3D.h
 * @brief 3D Multi-point contact manifold structure for stable rigid body contact resolution.
 */

#include "../math/Vec3.h"
#include <cstdint>

namespace Velox {

    struct ContactPoint3D {
        Vec3 position = Vec3::Zero();      ///< Contact point in world space
        Vec3 localPointA = Vec3::Zero();  ///< Contact point relative to body A center
        Vec3 localPointB = Vec3::Zero();  ///< Contact point relative to body B center
        Real penetration = 0.0f;          ///< Penetration depth (positive when overlapping)
        Real normalImpulse = 0.0f;        ///< Accumulated normal impulse / XPBD lambda
        Real tangentImpulse[2] = {0, 0};  ///< Accumulated friction impulses
    };

    struct ContactManifold3D {
        uint32_t entityA = 0;
        uint32_t entityB = 0;
        uint32_t slotA = 0xFFFFFFFFu;
        uint32_t slotB = 0xFFFFFFFFu;
        Vec3 normal = Vec3(0, 1, 0);      ///< Contact normal pointing from body A to body B
        int pointCount = 0;               ///< Up to 4 contact points for stable planar face contacts
        ContactPoint3D points[4];
        Real friction = 0.4f;
        Real dynamicFriction = 0.3f;
        Real restitution = 0.0f;
        Real rollingFriction = 0.01f;
        bool isSensor = false;

        void AddContactPoint(const Vec3& pos, const Vec3& localA, const Vec3& localB, Real depth) {
            if (depth <= 0.0f) return;
            if (pointCount < 4) {
                points[pointCount].position = pos;
                points[pointCount].localPointA = localA;
                points[pointCount].localPointB = localB;
                points[pointCount].penetration = depth;
                points[pointCount].normalImpulse = 0.0f;
                points[pointCount].tangentImpulse[0] = 0.0f;
                points[pointCount].tangentImpulse[1] = 0.0f;
                pointCount++;
            }
        }

        void Flip() {
            std::swap(entityA, entityB);
            std::swap(slotA, slotB);
            normal = -normal;
            for (int i = 0; i < pointCount; ++i) {
                std::swap(points[i].localPointA, points[i].localPointB);
            }
        }

        void Clear() {
            pointCount = 0;
        }
    };

}
