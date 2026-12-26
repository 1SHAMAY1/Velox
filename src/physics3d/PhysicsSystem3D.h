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
#include "ContactManifold3D.h"
#include "CollisionDispatch3D.h"
#include <vector>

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
        Real SleepVelocityThreshold = 0.10f;
        Real SleepTimeThreshold = 0.5f;

        PhysicsSystem3D() : m_tree(128) {}

        /// Execute one full physics step with sub-stepped XPBD integration
        void Step(EntityManager& em, Real dt);

        /// Cast a ray against all 3D colliders in the world
        bool Raycast(EntityManager& em, const Vec3& origin, const Vec3& dir, Real maxDist, RaycastHit3D& outHit);

        /// Get active contact manifolds for debug rendering / inspection
        const std::vector<ContactManifold3D>& GetManifolds() const { return m_manifolds; }

        DynamicTree3D& GetBroadphaseTree() { return m_tree; }

    private:
        struct BodySolveSlot {
            uint32_t entity = 0;
            Transform3DComponent* trans = nullptr;
            Movement3DComponent* mov = nullptr;
            RigidBody3DComponent* rb = nullptr;
            Collider3DComponent* col = nullptr;
            const PhysicalMaterial3DComponent* mat = nullptr;
            Real invMass = 0.0f;
            bool isStatic = true;
            bool isSleeping = false;
            bool fixedRotation = true;
            bool isSphere = false;
            bool isIsotropicInertia = false;
        };

        struct BroadphasePair3D {
            uint32_t slotA = 0;
            uint32_t slotB = 0;
        };

        static void WakeSlot(BodySolveSlot& s);
        void BuildFrameCache(EntityManager& em);
        void UpdateBroadphase(Real dtFrame);
        void GatherBroadphasePairs();
        void IntegrateVelocities(Real dtSub);
        void DetectCollisions(Real dtFrame, bool fullSweep);
        void SolvePositionsXPBD(EntityManager& em, Real dtSub, int subStepIndex);
        void SolvePressureConstraints(EntityManager& em, Real dtSub);
        void UpdateVelocitiesAndRestitution(Real dtSub, int subStepIndex);
        void UpdateSleeping(Real dt);

        DynamicTree3D m_tree;
        std::vector<ContactManifold3D> m_manifolds;
        std::vector<BodySolveSlot> m_bodyCache;
        std::vector<uint32_t> m_awakeSlots;
        std::vector<uint32_t> m_entityToSlot;
        std::vector<BroadphasePair3D> m_broadphasePairs;
        std::vector<BroadphasePair3D> m_fastPairs;
        std::vector<uint32_t> m_activeEntities;
        std::vector<uint32_t> m_prevTrackedEntities;
        std::vector<int32_t> m_entityToLeaf;
        std::vector<uint32_t> m_entityStamp;
        uint32_t m_broadphaseStamp = 0;

        // Reusable scratch buffers for soft-body pressure constraints
        std::vector<Vec3> m_pressureRelPos;
        std::vector<Vec3> m_pressureGrads;
        std::vector<Real> m_pressureInvMasses;
    };

}
