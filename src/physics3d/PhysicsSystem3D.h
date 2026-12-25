#pragma once

/**
 * @file PhysicsSystem3D.h
 * @brief Sub-stepped XPBD 3D physics simulation system for rigid bodies and colliders.
 */

#include "../core/VelcoxECS.h"
#include "../core/Containers.h"
#include "../math/Vec3.h"
#include "../math/Quat.h"
#include "../math/Mat3.h"
#include "Components3D.h"
#include "DynamicTree3D.h"
#include "SpatialHash3D.h"
#include "ContactManifold3D.h"
#include "CollisionDispatch3D.h"
#include <vector>
#include <unordered_set>

namespace Velox {

    struct RaycastHit3D {
        bool hit = false;
        uint32_t entity = 0;
        Vec3 point = Vec3::Zero();
        Vec3 normal = Vec3(0, 1, 0);
        Real distance = 0.0f;
    };

    class PhysicsSystem3D {
    public:
        Vec3 Gravity = Vec3(0.0f, -9.81f, 0.0f);
        int SubSteps = 4;
        bool EnableSleeping = true;
        Real SleepVelocityThreshold = 0.05f;
        Real SleepTimeThreshold = 0.5f;

        PhysicsSystem3D() : m_tree(512), m_spatialHash(2.0f, 16384) {}

        /// Execute one full physics step with sub-stepped XPBD integration
        void Step(EntityManager& em, Real dt);

        /// Cast a ray against all 3D colliders in the world
        bool Raycast(EntityManager& em, const Vec3& origin, const Vec3& dir, Real maxDist, RaycastHit3D& outHit);

        /// Get active contact manifolds for debug rendering / inspection
        const std::vector<ContactManifold3D>& GetManifolds() const { return m_manifolds; }

        DynamicTree3D& GetBroadphaseTree() { return m_tree; }

    private:
        void IntegrateVelocities(EntityManager& em, Real dtSub);
        void UpdateBroadphase(EntityManager& em, Real dtHint);
        void DetectCollisions(EntityManager& em);
        void SolvePositionsXPBD(EntityManager& em, Real dtSub);
        void SolvePressureConstraints(EntityManager& em, Real dtSub);
        void UpdateVelocitiesAndRestitution(EntityManager& em, Real dtSub);
        void UpdateSleeping(EntityManager& em, Real dt);

        DynamicTree3D m_tree;
        SpatialHash3D m_spatialHash;
        std::vector<ContactManifold3D> m_manifolds;
        std::vector<uint32_t> m_activeEntities;
        std::vector<uint32_t> m_prevTrackedEntities;
        std::vector<int32_t> m_entityToLeaf;
        std::vector<uint32_t> m_entityStamp;
        uint32_t m_broadphaseStamp = 0;
    };

}
