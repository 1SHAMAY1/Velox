/**
 * @file PhysicsSystem.cpp
 * @brief XPBD physics pipeline implementation for the Velox engine.
 *
 * Execution order each sub-step:
 *   ApplyRules → Integrate → SolveConstraints → DeriveVelocities → ResolveVelocities
 *
 * Collision dispatch matrix (narrowphase):
 *   Circle  vs {Circle, Box, Polygon, Chain}
 *   Box     vs {Circle, Box, Polygon, Chain}
 *   Polygon vs {Circle, Box, Polygon, Chain}
 *
 * Chain collision uses a half-space / support-point test rather
 * than SAT, because a zero-thickness segment has no reliable volume for SAT overlap.
 */
#include "PhysicsSystem.h"
#include "CCD.h"
#include <iostream>
#include <unordered_map>
#include <cmath>
#include <algorithm>
#include <bit>
#include <cstdint>
#if defined(VELOX_SIMD) && defined(__AVX2__)
    #define VELOX_USE_AVX2 1
    #include <immintrin.h>
#endif

namespace Velox {

    // --- Sleep Constants ---
    constexpr Real SLEEP_LINEAR_THRESHOLD  = 10.0f;   // px/s (~0.16 px/frame at 60Hz)
    constexpr Real SLEEP_ANGULAR_THRESHOLD = 0.15f;   // rad/s
    constexpr Real SLEEP_TIME_THRESHOLD    = 0.5f;    // seconds before sleeping
    constexpr Real SLEEP_ISLAND_ENERGY_THRESHOLD = 0.5f * SLEEP_LINEAR_THRESHOLD * SLEEP_LINEAR_THRESHOLD; // mass-normalized specific KE
    constexpr Real PI_VAL                  = 3.14159265358979323846f;
    constexpr Real TWO_PI                  = 6.2831853071795864769f;
    constexpr Real INV_TWO_PI              = 1.0f / TWO_PI;

    // Volatile integer IEEE-754 exponent check; prevents LLVM from folding it away under -ffast-math / /fp:fast.
    static inline bool IsFiniteFloat(float v) noexcept {
        volatile uint32_t bits = std::bit_cast<uint32_t>(v);
        return (bits & 0x7F800000u) != 0x7F800000u;
    }

    // O(1) angle wrap into [-pi, pi] that returns 0 for non-finite inputs instead of looping forever.
    static inline Real WrapAngle(Real angle) noexcept {
        if (!IsFiniteFloat(angle)) return 0.0f;
        if (angle >= -PI_VAL && angle <= PI_VAL) return angle;
        return angle - TWO_PI * std::floor((angle + PI_VAL) * INV_TWO_PI);
    }

    PhysicsSystem::PhysicsSystem(std::shared_ptr<EntityManager> entityManager)
        : m_entityManager(entityManager) {
        if (m_entityManager) {
            m_entityManager->AddDestroyCallback([this](EntityID id) {
                OnEntityDestroyed(id);
            });
        }
    }

    void PhysicsSystem::OnEntityDestroyed(EntityID entity) {
        if (!m_entityManager) return;
        auto deactivateJoints = [&](auto* arr) {
            if (!arr) return;
            const auto& ids = arr->GetDenseEntities();
            for (EntityID jid : ids) {
                auto& j = arr->GetData(jid);
                if (j.EntityA == entity || j.EntityB == entity) {
                    j.IsActive = false;
                }
            }
        };
        deactivateJoints(m_entityManager->GetComponentArrayFast<JointComponent>());
        deactivateJoints(m_entityManager->GetComponentArrayFast<RevoluteJointComponent>());
        deactivateJoints(m_entityManager->GetComponentArrayFast<PrismaticJointComponent>());
        deactivateJoints(m_entityManager->GetComponentArrayFast<GearJointComponent>());
        deactivateJoints(m_entityManager->GetComponentArrayFast<PulleyJointComponent>());
    }

    /// Advances the full simulation by `dt`, snapshotting pre-integration velocities
    /// (needed for restitution) before running the sub-stepped XPBD pipeline.
    void PhysicsSystem::Step(Real dt) {
        if (!IsFiniteFloat(dt) || dt <= 0.0f) return;

        // 1. Execute all registered Pre-Step & Force Application behaviors
        const auto& behaviors = PhysicsBehaviorRegistry::Get().GetBehaviors();
        for (const auto& b : behaviors) {
            b->OnPreStep(*m_entityManager, dt);
        }

        ApplyRules(dt);

        for (const auto& b : behaviors) {
            b->OnApplyForces(*m_entityManager, dt);
        }

        const auto& entities = m_entityManager->GetEntitiesWithComponent<RigidBodyComponent>();

        // Run Broadphase & build conflict-free color batches ONCE per frame
        UpdateBroadphase(dt);
        BuildConstraintBatches();

        // Run 4 sub-steps for optimal XPBD convergence at ultra-high FPS (>1,000 FPS)
        const int subSteps = 4;
        Real subDt = dt / (Real)subSteps;

        // Initialize island manager sized strictly to live EntityID high-water mark (no +1024 waste)
        size_t maxIdCap = std::max<size_t>(m_entityManager->GetMaxEntityID(), 1);
        m_islandManager.Initialize(maxIdCap);

        auto* softBodyArray = m_entityManager->GetComponentArrayFast<SoftBodyComponent>();
        auto* jointArray = m_entityManager->GetComponentArrayFast<JointComponent>();
        auto* revArray = m_entityManager->GetComponentArrayFast<RevoluteJointComponent>();
        auto* prismArray = m_entityManager->GetComponentArrayFast<PrismaticJointComponent>();
        auto* gearArray = m_entityManager->GetComponentArrayFast<GearJointComponent>();
        auto* pulleyArray = m_entityManager->GetComponentArrayFast<PulleyJointComponent>();
        auto* colArrayStep = m_entityManager->GetComponentArrayFast<ColliderComponent>();

        bool hasSoftBodies = softBodyArray && !softBodyArray->GetDenseEntities().empty();
        bool hasRevJoints = revArray && !revArray->GetDenseEntities().empty();
        bool hasPrismJoints = prismArray && !prismArray->GetDenseEntities().empty();
        bool hasGearJoints = gearArray && !gearArray->GetDenseEntities().empty();
        bool hasPulleyJoints = pulleyArray && !pulleyArray->GetDenseEntities().empty();

        const bool hasCallbacks = (m_collisionBeginCb != nullptr || m_collisionEndCb != nullptr || m_sensorCb != nullptr);
        m_currentContacts.Clear();
        m_currentSensors.Clear();

        for (int s = 0; s < subSteps; ++s) {
            // PrevVelocity snapshot is fused directly into Integrate() for zero extra passes/barriers
            Integrate(subDt);

            for (const auto& b : behaviors) {
                b->OnSolveConstraints(*m_entityManager, subDt);
            }

            m_contacts.Clear();
            if (hasSoftBodies) SolveSoftBodies(subDt);
            SolveConstraints(subDt);

            // Accumulate contacts & sensors (all substeps if callbacks are registered, else final substep for sleep/islands)
            if (hasCallbacks || s == subSteps - 1) {
                for (size_t ci = 0; ci < m_contacts.Size(); ++ci) {
                    const auto& contact = m_contacts[ci];
                    bool swapped = contact.idA > contact.idB;
                    EntityID a = swapped ? contact.idB : contact.idA;
                    EntityID b = swapped ? contact.idA : contact.idB;
                    uint64_t key = (static_cast<uint64_t>(a) << 32) | static_cast<uint64_t>(b);
                    Vec2 orientedNormal = swapped ? (contact.normal * -1.0f) : contact.normal;

                    bool isSensor = false;
                    if (colArrayStep) {
                        if (colArrayStep->HasData(a) && colArrayStep->GetData(a).IsSensor) isSensor = true;
                        if (colArrayStep->HasData(b) && colArrayStep->GetData(b).IsSensor) isSensor = true;
                    }

                    if (isSensor) {
                        m_currentSensors.PushBack(key);
                    } else {
                        m_currentContacts.PushBack({key, orientedNormal});
                    }
                }
            }

            if (hasRevJoints) SolveRevoluteJoints(subDt);
            if (hasPrismJoints) SolvePrismaticJoints(subDt);
            if (hasGearJoints) SolveGearJoints(subDt);
            if (hasPulleyJoints) SolvePulleyJoints(subDt);
            DeriveVelocities(subDt);
            ResolveVelocities(subDt);
        }

        // Sort & deduplicate flat contact/sensor arrays once per frame (zero heap alloc)
        if (m_currentContacts.Size() > 1) {
            std::sort(m_currentContacts.Data(), m_currentContacts.Data() + m_currentContacts.Size(),
                      [](const ContactPairRecord& lhs, const ContactPairRecord& rhs) { return lhs.key < rhs.key; });
            size_t write = 0;
            for (size_t read = 0; read < m_currentContacts.Size(); ++read) {
                if (write == 0 || m_currentContacts[read].key != m_currentContacts[write - 1].key) {
                    m_currentContacts[write++] = m_currentContacts[read];
                } else {
                    m_currentContacts[write - 1].normal = m_currentContacts[read].normal;
                }
            }
            m_currentContacts.Resize(write);
        }
        if (m_currentSensors.Size() > 1) {
            std::sort(m_currentSensors.Data(), m_currentSensors.Data() + m_currentSensors.Size());
            size_t write = 0;
            for (size_t read = 0; read < m_currentSensors.Size(); ++read) {
                if (write == 0 || m_currentSensors[read] != m_currentSensors[write - 1]) {
                    m_currentSensors[write++] = m_currentSensors[read];
                }
            }
            m_currentSensors.Resize(write);
        }

        // Island-level sleep propagation: union contacts AND active joints
        auto* rbArray = m_entityManager->GetComponentArrayFast<RigidBodyComponent>();
        auto unionDynamicPair = [&](EntityID a, EntityID b) {
            bool aDyn = rbArray && rbArray->HasData(a) && !rbArray->GetData(a).IsStatic;
            bool bDyn = rbArray && rbArray->HasData(b) && !rbArray->GetData(b).IsStatic;
            if (aDyn && bDyn) {
                m_islandManager.Union(static_cast<int32_t>(a), static_cast<int32_t>(b));
            }
        };

        for (size_t i = 0; i < m_currentContacts.Size(); ++i) {
            unionDynamicPair(m_currentContacts[i].IdA(), m_currentContacts[i].IdB());
        }
        auto unionJointArray = [&](auto* arr) {
            if (!arr) return;
            for (EntityID jid : arr->GetDenseEntities()) {
                const auto& j = arr->GetData(jid);
                if (j.IsActive) unionDynamicPair(j.EntityA, j.EntityB);
            }
        };
        unionJointArray(jointArray);
        unionJointArray(revArray);
        unionJointArray(prismArray);
        unionJointArray(gearArray);
        unionJointArray(pulleyArray);

        for (auto id : entities) {
            if (!m_entityManager->HasComponent<MovementComponent>(id)) continue;
            auto& move = m_entityManager->GetComponent<MovementComponent>(id);
            auto& rb = m_entityManager->GetComponent<RigidBodyComponent>(id);
            if (rb.IsStatic) continue;

            // Mass-normalized specific kinetic energy so heavy resting bodies sleep at the same speed threshold as light ones
            Real specificRotTerm = (rb.Mass > 1e-6f) ? (rb.Inertia * rb.InverseMass) : 1.0f;
            float specificKE = 0.5f * move.Velocity.MagnitudeSqr()
                             + 0.5f * specificRotTerm * move.AngularVelocity * move.AngularVelocity;
            m_islandManager.AddKineticEnergy(static_cast<int32_t>(id), specificKE);
        }

        // Single-source island-lockstep sleep evaluation (once per frame)
        // Pass 1: Update per-body SleepTimer and record minimum timer per island
        for (auto id : entities) {
            auto& rb = m_entityManager->GetComponent<RigidBodyComponent>(id);
            if (rb.IsStatic) continue;

            bool canSleep = rb.AllowSleep && !m_entityManager->HasComponent<SoftBodyComponent>(id);
            if (canSleep && m_entityManager->HasComponent<ColliderComponent>(id)) {
                if (m_entityManager->GetComponent<ColliderComponent>(id).GroupId != -1) canSleep = false;
            }

            if (!canSleep) {
                rb.SleepTimer = 0.0f;
                m_islandManager.RecordSleepTimer(static_cast<int32_t>(id), 0.0f);
                continue;
            }

            if (rb.IsSleeping) {
                m_islandManager.RecordSleepTimer(static_cast<int32_t>(id), SLEEP_TIME_THRESHOLD);
                continue;
            }

            bool bodySlow = true;
            if (m_entityManager->HasComponent<MovementComponent>(id)) {
                const auto& move = m_entityManager->GetComponent<MovementComponent>(id);
                bodySlow = (move.Velocity.MagnitudeSqr() < SLEEP_LINEAR_THRESHOLD * SLEEP_LINEAR_THRESHOLD)
                        && (std::abs(move.AngularVelocity) < SLEEP_ANGULAR_THRESHOLD);
            }

            if (bodySlow && m_islandManager.IsIslandSettled(static_cast<int32_t>(id), SLEEP_ISLAND_ENERGY_THRESHOLD)) {
                rb.SleepTimer += dt;
            } else {
                rb.SleepTimer = 0.0f;
            }
            m_islandManager.RecordSleepTimer(static_cast<int32_t>(id), rb.SleepTimer);
        }

        // Pass 2: Put entire settled islands to sleep in lockstep so neighbors don't wake each other
        for (auto id : entities) {
            auto& rb = m_entityManager->GetComponent<RigidBodyComponent>(id);
            if (rb.IsStatic || rb.IsSleeping || !rb.AllowSleep) continue;
            if (rb.SleepTimer >= SLEEP_TIME_THRESHOLD &&
                m_islandManager.IsIslandReadyToSleep(static_cast<int32_t>(id), SLEEP_TIME_THRESHOLD)) {
                rb.IsSleeping = true;
                if (m_entityManager->HasComponent<MovementComponent>(id)) {
                    auto& move = m_entityManager->GetComponent<MovementComponent>(id);
                    move.Velocity = {0.0f, 0.0f};
                    move.AngularVelocity = 0.0f;
                }
            }
        }

        for (const auto& b : behaviors) {
            b->OnPostStep(*m_entityManager, dt);
        }

        // --- Event-Based Architecture & Broken Contact Wake-Up (Zero-Heap Sorted Merge) ---
        {
            size_t pi = 0, ci = 0;
            const size_t pSize = m_persistentContacts.Size();
            const size_t cSize = m_currentContacts.Size();
            while (pi < pSize && ci < cSize) {
                uint64_t pk = m_persistentContacts[pi].key;
                uint64_t ck = m_currentContacts[ci].key;
                if (pk < ck) {
                    EntityID a = m_persistentContacts[pi].IdA();
                    EntityID b = m_persistentContacts[pi].IdB();
                    WakeBody(a);
                    WakeBody(b);
                    if (m_collisionEndCb) {
                        const Vec2& n = m_persistentContacts[pi].normal;
                        m_collisionEndCb(a, b, n.x, n.y, m_collisionEndUserData);
                    }
                    ++pi;
                } else if (ck < pk) {
                    if (m_collisionBeginCb) {
                        const Vec2& n = m_currentContacts[ci].normal;
                        m_collisionBeginCb(m_currentContacts[ci].IdA(), m_currentContacts[ci].IdB(), n.x, n.y, m_collisionBeginUserData);
                    }
                    ++ci;
                } else {
                    ++pi;
                    ++ci;
                }
            }
            while (pi < pSize) {
                EntityID a = m_persistentContacts[pi].IdA();
                EntityID b = m_persistentContacts[pi].IdB();
                WakeBody(a);
                WakeBody(b);
                if (m_collisionEndCb) {
                    const Vec2& n = m_persistentContacts[pi].normal;
                    m_collisionEndCb(a, b, n.x, n.y, m_collisionEndUserData);
                }
                ++pi;
            }
            if (m_collisionBeginCb) {
                while (ci < cSize) {
                    const Vec2& n = m_currentContacts[ci].normal;
                    m_collisionBeginCb(m_currentContacts[ci].IdA(), m_currentContacts[ci].IdB(), n.x, n.y, m_collisionBeginUserData);
                    ++ci;
                }
            }
        }

        if (m_sensorCb) {
            size_t pi = 0, ci = 0;
            const size_t pSize = m_persistentSensors.Size();
            const size_t cSize = m_currentSensors.Size();
            while (pi < pSize && ci < cSize) {
                uint64_t pk = m_persistentSensors[pi];
                uint64_t ck = m_currentSensors[ci];
                if (pk < ck) {
                    m_sensorCb(static_cast<EntityID>(pk >> 32), static_cast<EntityID>(pk & 0xFFFFFFFFu), false, m_sensorUserData);
                    ++pi;
                } else if (ck < pk) {
                    m_sensorCb(static_cast<EntityID>(ck >> 32), static_cast<EntityID>(ck & 0xFFFFFFFFu), true, m_sensorUserData);
                    ++ci;
                } else {
                    ++pi;
                    ++ci;
                }
            }
            while (pi < pSize) {
                uint64_t pk = m_persistentSensors[pi++];
                m_sensorCb(static_cast<EntityID>(pk >> 32), static_cast<EntityID>(pk & 0xFFFFFFFFu), false, m_sensorUserData);
            }
            while (ci < cSize) {
                uint64_t ck = m_currentSensors[ci++];
                m_sensorCb(static_cast<EntityID>(ck >> 32), static_cast<EntityID>(ck & 0xFFFFFFFFu), true, m_sensorUserData);
            }
        }

        std::swap(m_persistentContacts, m_currentContacts);
        std::swap(m_persistentSensors, m_currentSensors);
    }

    /// Drives non-collision gameplay behaviours each frame: force fields, rotation
    /// motors, oscillators, and projectile facing. Runs once per Step(), before sub-stepping.
    void PhysicsSystem::ApplyRules(Real dt) {
        const auto& fieldEntities = m_entityManager->GetEntitiesWithComponent<ForceFieldComponent>();
        const auto& rotEntities = m_entityManager->GetEntitiesWithComponent<RotationComponent>();
        const auto& oscEntities = m_entityManager->GetEntitiesWithComponent<OscillationComponent>();
        const auto& projEntities = m_entityManager->GetEntitiesWithComponent<ProjectileComponent>();

        if (fieldEntities.empty() && rotEntities.empty() && oscEntities.empty() && projEntities.empty()) {
            return;
        }

        // Apply Force Fields
        // 1. Gather all Force Fields
        std::vector<ForceFieldComponent> fields;
        std::vector<Vec2> fieldPositions; // For PointGravity

        if (!fieldEntities.empty()) {
            fields.reserve(fieldEntities.size());
            fieldPositions.reserve(fieldEntities.size());
            for (auto id : fieldEntities) {
                fields.push_back(m_entityManager->GetComponent<ForceFieldComponent>(id));
                if (m_entityManager->HasComponent<TransformComponent>(id)) {
                    fieldPositions.push_back(m_entityManager->GetComponent<TransformComponent>(id).Position);
                } else {
                    fieldPositions.push_back({0,0});
                }
            }
        }

        // 2. Apply RotationComponent (Motor)
        for (auto id : rotEntities) {
            if (m_entityManager->HasComponent<MovementComponent>(id)) {
                auto& rot = m_entityManager->GetComponent<RotationComponent>(id);
                auto& move = m_entityManager->GetComponent<MovementComponent>(id);
                
                Real dir = (rot.Direction == RotationDirection::Clockwise) ? 1.0f : -1.0f;
                move.AngularVelocity = rot.Speed * dir;
                if (std::abs(rot.Speed) > 1e-6f) {
                    WakeBody(id);
                }
            }
        }

        // 3. Apply OscillationComponent (Frequency in true Hz: omega = 2 * pi * f)
        for (auto id : oscEntities) {
            if (m_entityManager->HasComponent<TransformComponent>(id)) {
                auto& osc = m_entityManager->GetComponent<OscillationComponent>(id);
                auto& trans = m_entityManager->GetComponent<TransformComponent>(id);
                
                osc.TimeAccumulator += dt; 
                Real omega = TWO_PI * osc.Frequency;
                Real phase = osc.TimeAccumulator * omega;
                
                Real offset = std::sin(phase) * osc.Amplitude;
                trans.Position = osc.CenterPosition + osc.Axis * offset;
                
                // Update velocity so physics interactions work correctly
                if (m_entityManager->HasComponent<MovementComponent>(id)) {
                    auto& move = m_entityManager->GetComponent<MovementComponent>(id);
                    Real velMag = omega * std::cos(phase) * osc.Amplitude;
                    move.Velocity = osc.Axis * velMag;
                }
            }
        }

        // 4. Apply ProjectileComponent (MaxSpeed + Face Velocity)
        for (auto id : projEntities) {
            if (m_entityManager->HasComponent<MovementComponent>(id) &&
                m_entityManager->HasComponent<TransformComponent>(id)) {
                
                auto& proj = m_entityManager->GetComponent<ProjectileComponent>(id);
                auto& move = m_entityManager->GetComponent<MovementComponent>(id);
                auto& trans = m_entityManager->GetComponent<TransformComponent>(id);

                Real speedSqr = move.Velocity.MagnitudeSqr();
                if (proj.MaxSpeed > 0.0f && speedSqr > proj.MaxSpeed * proj.MaxSpeed) {
                    move.Velocity = move.Velocity * (proj.MaxSpeed / std::sqrt(speedSqr));
                    speedSqr = proj.MaxSpeed * proj.MaxSpeed;
                }
                
                if (proj.FaceVelocity && speedSqr > 0.001f) {
                    trans.Rotation = std::atan2(move.Velocity.y, move.Velocity.x);
                }
            }
        }

        // 5. Apply Force Fields to all Dynamic Bodies
        if (!fields.empty()) {
            const auto& rbEntities = m_entityManager->GetEntitiesWithComponent<RigidBodyComponent>();
            for (auto id : rbEntities) {
                if (!m_entityManager->HasComponent<MovementComponent>(id) ||
                    !m_entityManager->HasComponent<TransformComponent>(id)) continue;

                auto& rb = m_entityManager->GetComponent<RigidBodyComponent>(id);
                if (rb.IsStatic) continue;

                auto& move = m_entityManager->GetComponent<MovementComponent>(id);
                auto& trans = m_entityManager->GetComponent<TransformComponent>(id);

                for (size_t f = 0; f < fields.size(); ++f) {
                    const auto& field = fields[f];
                    
                    Vec2 dir = fieldPositions[f] - trans.Position;
                    Real distSqr = dir.MagnitudeSqr();
                    Real r = field.Radius;
                    
                    if (distSqr < r * r && distSqr > 0.0001f) {
                        Real dist = std::sqrt(distSqr);
                        Vec2 normal = dir / dist; // Points TO field center
                        
                        Real falloff = 1.0f - (dist / r);
                        Real forceMag = field.Strength * rb.Mass * falloff;
                        if (std::abs(forceMag) > 1e-4f && rb.IsSleeping) {
                            rb.IsSleeping = false;
                            rb.SleepTimer = 0.0f;
                        }
                        
                        switch (field.Type) {
                            case ForceFieldType::Inward:
                                move.Force += normal * forceMag;
                                break;
                            case ForceFieldType::Outward:
                                move.Force -= normal * forceMag;
                                break;
                            case ForceFieldType::Clockwise: {
                                Vec2 tangent = {-normal.y, normal.x}; 
                                move.Force += tangent * forceMag;
                                break;
                            }
                            case ForceFieldType::AntiClockwise: {
                                Vec2 tangent = {normal.y, -normal.x};
                                move.Force += tangent * forceMag;
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    void PhysicsSystem::PopulateSpatialHash() {
        m_spatialHash.Clear();
        m_broadphaseAABBs.Clear();

        auto* colArray = m_entityManager->GetComponentArrayFast<ColliderComponent>();
        auto* transArray = m_entityManager->GetComponentArrayFast<TransformComponent>();
        auto* moveArray = m_entityManager->GetComponentArrayFast<MovementComponent>();
        if (!colArray || !transArray) return;

        const auto& colliderEntities = colArray->GetDenseEntities();
        if (colliderEntities.empty()) return;

        const size_t maxId = m_entityManager->GetMaxEntityID();
        if (m_entityAABBs.Size() < maxId) {
            m_entityAABBs.Resize(maxId);
        }

        const Real sweepDt = 1.0f / 60.0f;
        for (EntityID id : colliderEntities) {
            if (!transArray->HasData(id)) continue;

            const auto& col = colArray->GetData(id);
            const auto& trans = transArray->GetData(id);
            Vec2 worldCenter = trans.Position + col.CenterOffset;

            AABB aabb;
            switch (col.Type) {
                case ColliderType::Circle: {
                    Real r = col.Data.Radius;
                    aabb.min = worldCenter - Vec2(r, r);
                    aabb.max = worldCenter + Vec2(r, r);
                    break;
                }
                case ColliderType::Box: {
                    Vec2 half = col.Data.BoxHalfExtents;
                    if (std::abs(trans.Rotation) < 1e-4f) {
                        aabb.min = worldCenter - half;
                        aabb.max = worldCenter + half;
                    } else {
                        Real cosA = std::abs(std::cos(trans.Rotation));
                        Real sinA = std::abs(std::sin(trans.Rotation));
                        Real ex = half.x * cosA + half.y * sinA;
                        Real ey = half.x * sinA + half.y * cosA;
                        aabb.min = worldCenter - Vec2(ex, ey);
                        aabb.max = worldCenter + Vec2(ex, ey);
                    }
                    break;
                }
                case ColliderType::Polygon: {
                    if (col.Vertices.empty()) {
                        aabb.min = worldCenter;
                        aabb.max = worldCenter;
                    } else {
                        Real cosR = std::cos(trans.Rotation);
                        Real sinR = std::sin(trans.Rotation);
                        auto xform = [&](const Vec2& v) -> Vec2 {
                            return { worldCenter.x + v.x * cosR - v.y * sinR,
                                     worldCenter.y + v.x * sinR + v.y * cosR };
                        };
                        Vec2 first = xform(col.Vertices[0]);
                        aabb.min = first;
                        aabb.max = first;
                        for (size_t i = 1; i < col.Vertices.size(); ++i) {
                            Vec2 worldV = xform(col.Vertices[i]);
                            aabb.min.x = std::min(aabb.min.x, worldV.x);
                            aabb.min.y = std::min(aabb.min.y, worldV.y);
                            aabb.max.x = std::max(aabb.max.x, worldV.x);
                            aabb.max.y = std::max(aabb.max.y, worldV.y);
                        }
                    }
                    break;
                }
                case ColliderType::Chain: {
                    if (col.Vertices.empty()) {
                        aabb.min = trans.Position;
                        aabb.max = trans.Position;
                    } else {
                        aabb.min = col.Vertices[0];
                        aabb.max = col.Vertices[0];
                        for (size_t i = 1; i < col.Vertices.size(); ++i) {
                            aabb.min.x = std::min(aabb.min.x, col.Vertices[i].x);
                            aabb.min.y = std::min(aabb.min.y, col.Vertices[i].y);
                            aabb.max.x = std::max(aabb.max.x, col.Vertices[i].x);
                            aabb.max.y = std::max(aabb.max.y, col.Vertices[i].y);
                        }
                    }
                    break;
                }
            }

            // Expand dynamic AABBs along velocity for swept CCD & sub-step motion
            if (moveArray && moveArray->HasData(id)) {
                const Vec2& v = moveArray->GetData(id).Velocity;
                Real dx = v.x * sweepDt;
                Real dy = v.y * sweepDt;
                if (dx < 0.0f) aabb.min.x += dx; else aabb.max.x += dx;
                if (dy < 0.0f) aabb.min.y += dy; else aabb.max.y += dy;
            }
            aabb.min.x -= 1.0f; aabb.min.y -= 1.0f;
            aabb.max.x += 1.0f; aabb.max.y += 1.0f;

            m_entityAABBs[id] = aabb;
            m_broadphaseAABBs.PushBack({id, aabb});
            m_spatialHash.Insert(id, aabb.min, aabb.max);
        }
        m_spatialHash.Build();
    }

    void PhysicsSystem::UpdateBroadphase(Real dt) {
        (void)dt;
        m_candidatePairs.Clear();
        m_nonCollidingPairs.Clear();
        PopulateSpatialHash();
        if (m_broadphaseAABBs.IsEmpty()) return;

        // Gather active revolute & prismatic joint pairs (collideConnected = false by default)
        auto addNonColliding = [&](auto* arr) {
            if (!arr) return;
            for (EntityID jid : arr->GetDenseEntities()) {
                const auto& j = arr->GetData(jid);
                if (!j.IsActive) continue;
                EntityID a = j.EntityA < j.EntityB ? j.EntityA : j.EntityB;
                EntityID b = j.EntityA < j.EntityB ? j.EntityB : j.EntityA;
                m_nonCollidingPairs.PushBack({a, b});
            }
        };
        addNonColliding(m_entityManager->GetComponentArrayFast<RevoluteJointComponent>());
        addNonColliding(m_entityManager->GetComponentArrayFast<PrismaticJointComponent>());
        const bool hasNonColliding = !m_nonCollidingPairs.IsEmpty();

        auto* rbArray = m_entityManager->GetComponentArrayFast<RigidBodyComponent>();
        const size_t maxId = m_entityManager->GetMaxEntityID();
        if (m_queryStamps.Size() < maxId) {
            m_queryStamps.Resize(maxId);
        }

        // Query candidate pairs via Compact CSR FlatSpatialHash with exact AABB pre-filtering
        for (size_t i = 0; i < m_broadphaseAABBs.Size(); ++i) {
            const auto& ea = m_broadphaseAABBs[i];
            EntityID idA = ea.id;
            bool isAStatic = rbArray && rbArray->HasData(idA) && rbArray->GetData(idA).IsStatic;
            uint32_t token = ++m_queryToken;
            if (token == 0) {
                std::memset(m_queryStamps.Data(), 0, m_queryStamps.Size() * sizeof(uint32_t));
                token = ++m_queryToken;
            }

            m_spatialHash.Query(ea.aabb.min, ea.aabb.max, [&](uint32_t userData) {
                EntityID idB = userData;
                if (idA < idB && m_queryStamps[idB] != token) {
                    m_queryStamps[idB] = token;
                    if (ea.aabb.Overlaps(m_entityAABBs[idB])) {
                        bool isBStatic = rbArray && rbArray->HasData(idB) && rbArray->GetData(idB).IsStatic;
                        if (!isAStatic || !isBStatic) {
                            if (hasNonColliding) {
                                bool skip = false;
                                for (size_t k = 0; k < m_nonCollidingPairs.Size(); ++k) {
                                    if (m_nonCollidingPairs[k].first == idA && m_nonCollidingPairs[k].second == idB) {
                                        skip = true;
                                        break;
                                    }
                                }
                                if (skip) return true;
                            }
                            m_candidatePairs.PushBack({idA, idB});
                        }
                    }
                }
                return true;
            });
        }
    }

    /// Partition candidate collision pairs and distance joints into conflict-free
    /// graph color batches (O(E) bitmask greedy coloring) so every batch can execute
    /// in parallel across Velox::JobSystem with zero data races and deterministic order.
    void PhysicsSystem::BuildConstraintBatches() {
        auto* rbArray = m_entityManager->GetComponentArrayFast<RigidBodyComponent>();
        const size_t maxIdCap = std::max<size_t>(m_entityManager->GetMaxEntityID(), 1);
        if (m_entityColorMask.Size() < maxIdCap) {
            m_entityColorMask.Resize(maxIdCap);
        }

        // --- 1. Color Candidate Collision Pairs ---
        const size_t numPairs = m_candidatePairs.Size();
        m_numActiveColors = 0;
        m_colorOffsets.fill(0);

        if (numPairs > 0) {
            std::memset(m_entityColorMask.Data(), 0, maxIdCap * sizeof(uint64_t));
            m_pairColors.Resize(numPairs);
            m_coloredPairs.Resize(numPairs);

            std::array<uint32_t, MAX_GRAPH_COLORS + 1> counts{};
            for (size_t i = 0; i < numPairs; ++i) {
                EntityID a = m_candidatePairs[i].first;
                EntityID b = m_candidatePairs[i].second;
                bool aStatic = !rbArray || !rbArray->HasData(a) || rbArray->GetData(a).IsStatic;
                bool bStatic = !rbArray || !rbArray->HasData(b) || rbArray->GetData(b).IsStatic;

                uint64_t mask = (aStatic ? 0ULL : m_entityColorMask[a]) |
                                (bStatic ? 0ULL : m_entityColorMask[b]);
                uint64_t freeMask = ~mask;
                uint32_t color = MAX_GRAPH_COLORS; // overflow serial bucket
                if (freeMask != 0ULL) {
                    color = static_cast<uint32_t>(std::countr_zero(freeMask));
                    uint64_t bit = 1ULL << color;
                    if (!aStatic) m_entityColorMask[a] |= bit;
                    if (!bStatic) m_entityColorMask[b] |= bit;
                    if (color + 1 > m_numActiveColors) m_numActiveColors = color + 1;
                }
                m_pairColors[i] = color;
                counts[color]++;
            }

            uint32_t running = 0;
            for (uint32_t c = 0; c <= MAX_GRAPH_COLORS; ++c) {
                m_colorOffsets[c] = running;
                running += counts[c];
            }
            m_colorOffsets[MAX_GRAPH_COLORS + 1] = running;

            std::array<uint32_t, MAX_GRAPH_COLORS + 1> cursor{};
            for (uint32_t c = 0; c <= MAX_GRAPH_COLORS; ++c) cursor[c] = m_colorOffsets[c];
            for (size_t i = 0; i < numPairs; ++i) {
                uint32_t c = m_pairColors[i];
                m_coloredPairs[cursor[c]++] = m_candidatePairs[i];
            }
        }

        // --- 2. Color Active Distance Joints ---
        m_numJointColors = 0;
        m_jointColorOffsets.fill(0);
        auto* jointArray = m_entityManager->GetComponentArrayFast<JointComponent>();
        if (jointArray && !jointArray->GetDenseEntities().empty()) {
            const auto& jointIds = jointArray->GetDenseEntities();
            const size_t numJoints = jointIds.size();
            std::memset(m_entityColorMask.Data(), 0, maxIdCap * sizeof(uint64_t));
            m_jointColors.Resize(numJoints);
            m_coloredJoints.Resize(numJoints);

            std::array<uint32_t, MAX_GRAPH_COLORS + 1> jCounts{};
            for (size_t i = 0; i < numJoints; ++i) {
                EntityID jid = jointIds[i];
                const auto& j = jointArray->GetData(jid);
                if (!j.IsActive) {
                    m_jointColors[i] = MAX_GRAPH_COLORS + 1; // skipped
                    continue;
                }
                EntityID a = j.EntityA;
                EntityID b = j.EntityB;
                bool aStatic = !rbArray || !rbArray->HasData(a) || rbArray->GetData(a).IsStatic;
                bool bStatic = !rbArray || !rbArray->HasData(b) || rbArray->GetData(b).IsStatic;

                uint64_t mask = (aStatic || a >= maxIdCap ? 0ULL : m_entityColorMask[a]) |
                                (bStatic || b >= maxIdCap ? 0ULL : m_entityColorMask[b]);
                uint64_t freeMask = ~mask;
                uint32_t color = MAX_GRAPH_COLORS;
                if (freeMask != 0ULL) {
                    color = static_cast<uint32_t>(std::countr_zero(freeMask));
                    uint64_t bit = 1ULL << color;
                    if (!aStatic && a < maxIdCap) m_entityColorMask[a] |= bit;
                    if (!bStatic && b < maxIdCap) m_entityColorMask[b] |= bit;
                    if (color + 1 > m_numJointColors) m_numJointColors = color + 1;
                }
                m_jointColors[i] = color;
                jCounts[color]++;
            }

            uint32_t running = 0;
            for (uint32_t c = 0; c <= MAX_GRAPH_COLORS; ++c) {
                m_jointColorOffsets[c] = running;
                running += jCounts[c];
            }
            m_jointColorOffsets[MAX_GRAPH_COLORS + 1] = running;

            std::array<uint32_t, MAX_GRAPH_COLORS + 1> jCursor{};
            for (uint32_t c = 0; c <= MAX_GRAPH_COLORS; ++c) jCursor[c] = m_jointColorOffsets[c];
            for (size_t i = 0; i < numJoints; ++i) {
                uint32_t c = m_jointColors[i];
                if (c <= MAX_GRAPH_COLORS) {
                    m_coloredJoints[jCursor[c]++] = jointIds[i];
                }
            }
        }
    }

    /// XPBD prediction step: applies damping and gravity, then integrates velocity
    /// and position forward by `dt` for every non-static dynamic body (8-wide AVX2 SoA batching).
    void PhysicsSystem::Integrate(Real dt) {
        const auto& entities = m_entityManager->GetEntitiesWithComponent<RigidBodyComponent>();
        const uint32_t n = static_cast<uint32_t>(entities.size());
        if (n == 0) return;

        auto* rbArray = m_entityManager->GetComponentArrayFast<RigidBodyComponent>();
        auto* transArray = m_entityManager->GetComponentArrayFast<TransformComponent>();
        auto* moveArray = m_entityManager->GetComponentArrayFast<MovementComponent>();
        if (!rbArray || !transArray || !moveArray) return;

        const Real gx = m_gravity.x;
        const Real gy = m_gravity.y;

        JobSystem::Get().ParallelFor(n, 512u, [&](uint32_t start, uint32_t end, uint32_t) {
#if defined(VELOX_USE_AVX2)
            const __m256 vDt = _mm256_set1_ps(dt);
            const __m256 vGx = _mm256_set1_ps(gx);
            const __m256 vGy = _mm256_set1_ps(gy);
#endif

            alignas(32) float px[8], py[8], vx[8], vy[8], fx[8], fy[8], invM[8], mass[8];
            EntityID batchIds[8];
            int lane = 0;

            auto flushBatch = [&]() {
                if (lane == 0) return;
#if defined(VELOX_USE_AVX2)
                if (lane == 8) {
                    __m256 mPx = _mm256_load_ps(px);
                    __m256 mPy = _mm256_load_ps(py);
                    __m256 mVx = _mm256_load_ps(vx);
                    __m256 mVy = _mm256_load_ps(vy);
                    __m256 mFx = _mm256_add_ps(_mm256_load_ps(fx), _mm256_mul_ps(vGx, _mm256_load_ps(mass)));
                    __m256 mFy = _mm256_add_ps(_mm256_load_ps(fy), _mm256_mul_ps(vGy, _mm256_load_ps(mass)));
                    __m256 mInvM = _mm256_load_ps(invM);

                    mVx = _mm256_add_ps(mVx, _mm256_mul_ps(_mm256_mul_ps(mFx, mInvM), vDt));
                    mVy = _mm256_add_ps(mVy, _mm256_mul_ps(_mm256_mul_ps(mFy, mInvM), vDt));
                    mPx = _mm256_add_ps(mPx, _mm256_mul_ps(mVx, vDt));
                    mPy = _mm256_add_ps(mPy, _mm256_mul_ps(mVy, vDt));

                    _mm256_store_ps(px, mPx);
                    _mm256_store_ps(py, mPy);
                    _mm256_store_ps(vx, mVx);
                    _mm256_store_ps(vy, mVy);
                } else {
                    for (int k = 0; k < lane; ++k) {
                        float ax = (fx[k] + gx * mass[k]) * invM[k];
                        float ay = (fy[k] + gy * mass[k]) * invM[k];
                        vx[k] += ax * dt;
                        vy[k] += ay * dt;
                        px[k] += vx[k] * dt;
                        py[k] += vy[k] * dt;
                    }
                }
#else
                for (int k = 0; k < lane; ++k) {
                    float ax = (fx[k] + gx * mass[k]) * invM[k];
                    float ay = (fy[k] + gy * mass[k]) * invM[k];
                    vx[k] += ax * dt;
                    vy[k] += ay * dt;
                    px[k] += vx[k] * dt;
                    py[k] += vy[k] * dt;
                }
#endif
                for (int k = 0; k < lane; ++k) {
                    EntityID bid = batchIds[k];
                    auto& tr = transArray->GetData(bid);
                    auto& mv = moveArray->GetData(bid);
                    tr.Position.x = px[k];
                    tr.Position.y = py[k];
                    mv.Velocity.x = vx[k];
                    mv.Velocity.y = vy[k];
                }
                lane = 0;
            };

            for (uint32_t i = start; i < end; ++i) {
                EntityID id = entities[i];
                if (!transArray->HasData(id) || !moveArray->HasData(id)) continue;

                auto& rb = rbArray->GetData(id);
                auto& move = moveArray->GetData(id);
                // Fused per-substep pre-integration velocity snapshot for restitution
                move.PrevVelocity = move.Velocity;
                move.PrevAngularVelocity = move.AngularVelocity;

                if (rb.IsStatic || rb.IsSleeping) continue;

                auto& transform = transArray->GetData(id);

                move.PrevPosition = transform.Position;
                move.PrevRotation = transform.Rotation;

                if (rb.FixedRotation) {
                    move.AngularVelocity = 0.0f;
                } else {
                    Real angularAccel = move.Torque * rb.InverseInertia;
                    move.AngularVelocity += angularAccel * dt;
                    transform.Rotation += move.AngularVelocity * dt;
                }

                batchIds[lane] = id;
                px[lane] = transform.Position.x;
                py[lane] = transform.Position.y;
                vx[lane] = move.Velocity.x;
                vy[lane] = move.Velocity.y;
                fx[lane] = move.Force.x;
                fy[lane] = move.Force.y;
                invM[lane] = rb.InverseMass;
                mass[lane] = rb.Mass;

                move.Force = Vec2(0.0f, 0.0f);
                move.Torque = 0.0f;

                if (++lane == 8) flushBatch();
            }
            flushBatch();
        });
    }

    // Forward declaration of zero-allocation polygon vertex helper
    static void GetPolygonWorldVertices(const TransformComponent& trans, const ColliderComponent& col, FixedArray<Vec2, 64>& outVertices);

    // Exact Sutherland-Hodgman 2-point contact manifold clipping for convex polygons/boxes.
    // `normal` points from B toward A (ContactInfo contract).
    static uint8_t ClipPolygonManifold(const Vec2* vertsA, size_t countA,
                                       const Vec2* vertsB, size_t countB,
                                       const Vec2& normalBtoA,
                                       std::array<Vec2, 2>& outContacts) {
        if (countA < 2 || countB < 2) return 0;

        auto findBestFace = [](const Vec2* verts, size_t count, const Vec2& dir, Vec2& v1, Vec2& v2) {
            Real bestDot = -1e30f;
            size_t bestIdx = 0;
            for (size_t i = 0; i < count; ++i) {
                Real d = verts[i].Dot(dir);
                if (d > bestDot) {
                    bestDot = d;
                    bestIdx = i;
                }
            }
            size_t prevIdx = (bestIdx + count - 1) % count;
            size_t nextIdx = (bestIdx + 1) % count;
            Vec2 v = verts[bestIdx];
            Vec2 vPrev = verts[prevIdx];
            Vec2 vNext = verts[nextIdx];
            Vec2 l = (v - vNext).Normalized();
            Vec2 r = (v - vPrev).Normalized();
            if (r.Dot(dir) <= l.Dot(dir)) {
                v1 = vPrev;
                v2 = v;
            } else {
                v1 = v;
                v2 = vNext;
            }
        };

        auto clipSegment = [](const Vec2& a, const Vec2& b, const Vec2& clipNormal, Real offset, Vec2 out[2]) -> int {
            int numOut = 0;
            Real d1 = clipNormal.Dot(a) - offset;
            Real d2 = clipNormal.Dot(b) - offset;
            if (d1 >= 0.0f) out[numOut++] = a;
            if (d2 >= 0.0f) out[numOut++] = b;
            if (d1 * d2 < 0.0f) {
                Real alpha = d1 / (d1 - d2);
                out[numOut++] = a + (b - a) * alpha;
            }
            return numOut;
        };

        // Face on B most aligned with +normal (B -> A), face on A most aligned with -normal (A -> B)
        Vec2 b1, b2, a1, a2;
        findBestFace(vertsB, countB, normalBtoA, b1, b2);
        findBestFace(vertsA, countA, normalBtoA * -1.0f, a1, a2);

        Vec2 eB = (b2 - b1).Normalized();
        Vec2 eA = (a2 - a1).Normalized();

        // Reference edge is the one more perpendicular to the collision normal
        Vec2 refV1, refV2, incV1, incV2;
        Vec2 refOutNormal;
        if (std::abs(eB.Dot(normalBtoA)) <= std::abs(eA.Dot(normalBtoA))) {
            refV1 = b1; refV2 = b2;
            incV1 = a1; incV2 = a2;
            refOutNormal = normalBtoA;
        } else {
            refV1 = a1; refV2 = a2;
            incV1 = b1; incV2 = b2;
            refOutNormal = normalBtoA * -1.0f;
        }

        Vec2 refDir = (refV2 - refV1).Normalized();
        Vec2 clipped1[2];
        int n1 = clipSegment(incV1, incV2, refDir, refDir.Dot(refV1), clipped1);
        if (n1 < 2) return 0;

        Vec2 clipped2[2];
        int n2 = clipSegment(clipped1[0], clipped1[1], refDir * -1.0f, -refDir.Dot(refV2), clipped2);
        if (n2 < 2) return 0;

        Real refMax = refOutNormal.Dot(refV1);
        uint8_t count = 0;
        for (int i = 0; i < n2; ++i) {
            if (refOutNormal.Dot(clipped2[i]) <= refMax + 0.05f && count < 2) {
                outContacts[count++] = clipped2[i];
            }
        }
        return count;
    }

    /// Broadphase (spatial hash) + parallel graph-colored narrowphase collision detection
    /// and positional correction, followed by graph-colored distance-joint solving.
    /// Populates m_contacts and m_contactColorOffsets for parallel ResolveVelocities().
    void PhysicsSystem::SolveConstraints(Real dt) {
        auto* colArray = m_entityManager->GetComponentArrayFast<ColliderComponent>();
        auto* transArray = m_entityManager->GetComponentArrayFast<TransformComponent>();
        auto* rbArray = m_entityManager->GetComponentArrayFast<RigidBodyComponent>();
        auto* moveArray = m_entityManager->GetComponentArrayFast<MovementComponent>();
        auto* matArray = m_entityManager->GetComponentArrayFast<PhysicalMaterialComponent>();
        if (!colArray || !transArray || !rbArray) return;

        // Helper: returns true if both bodies are static or sleeping (keep resting contact alive without waking/disturbing)
        auto wakeOrSkipInactive = [](RigidBodyComponent& a, RigidBodyComponent& b) -> bool {
            bool aInactive = a.IsStatic || a.IsSleeping;
            bool bInactive = b.IsStatic || b.IsSleeping;
            if (aInactive && bInactive) return true;
            if (!a.IsStatic && a.IsSleeping) { a.IsSleeping = false; a.SleepTimer = 0.0f; }
            if (!b.IsStatic && b.IsSleeping) { b.IsSleeping = false; b.SleepTimer = 0.0f; }
            return false;
        };

        // Narrowphase entry point: resolves one candidate pair by dispatching to the
        // shape-specific solver below based on each entity's ColliderType.
        // Writes detected contacts into `outContacts` (thread-local chunk buffer or m_contacts).
        auto ResolveCollision = [&](EntityID idA, EntityID idB, PodVector<ContactInfo>& outContacts) {
            auto& colA = colArray->GetData(idA);
            auto& colB = colArray->GetData(idB);

            // Skip collisions if both entities belong to the same collision group (e.g., same soft body)
            if (colA.GroupId != -1 && colA.GroupId == colB.GroupId) return;

            auto& transA = transArray->GetData(idA);
            auto& rbA = rbArray->GetData(idA);
            
            auto& transB = transArray->GetData(idB);
            auto& rbB = rbArray->GetData(idB);

            // Circle vs Circle: distance-based overlap test with proportional positional correction.
            auto ResolveCircleCircle = [&]() {
                Vec2 posA = transA.Position + colA.CenterOffset;
                Vec2 posB = transB.Position + colB.CenterOffset;
                Vec2 n = posA - posB;
                Real radiusSum = colA.Data.Radius + colB.Data.Radius;
                Real distSqr = n.MagnitudeSqr();

                if (distSqr >= radiusSum * radiusSum) {
                    // Continuous Collision Detection (Swept TOI) only for fast moving circles
                    Vec2 vA = (moveArray && moveArray->HasData(idA)) ? moveArray->GetData(idA).Velocity : Vec2(0, 0);
                    Vec2 vB = (moveArray && moveArray->HasData(idB)) ? moveArray->GetData(idB).Velocity : Vec2(0, 0);
                    Real relSpeedSqr = (vA - vB).MagnitudeSqr();

                    if (relSpeedSqr * (dt * dt) > radiusSum * radiusSum * 0.25f) {
                        TOIResult toi = SweptCircleCircle(posA - vA * dt, vA, colA.Data.Radius,
                                                          posB - vB * dt, vB, colB.Data.Radius, dt);
                        if (toi.hit && toi.toi >= 0.0f && toi.toi <= dt) {
                            Vec2 hitPosA = (posA - vA * dt) + vA * toi.toi;
                            Vec2 hitPosB = (posB - vB * dt) + vB * toi.toi;
                            Vec2 sweptN = hitPosA - hitPosB;
                            Real sDist = sweptN.Magnitude();
                            if (sDist > 1e-5f) sweptN = sweptN * (1.0f / sDist);
                            else sweptN = Vec2(0, -1);

                            if (colA.IsSensor || colB.IsSensor) {
                                outContacts.PushBack({idA, idB, sweptN, 0.5f, {hitPosB + sweptN * colB.Data.Radius}, 0.0f});
                                return;
                            }

                            if (!rbA.IsStatic && rbA.IsSleeping) { rbA.IsSleeping = false; rbA.SleepTimer = 0.0f; }
                            if (!rbB.IsStatic && rbB.IsSleeping) { rbB.IsSleeping = false; rbB.SleepTimer = 0.0f; }

                            Real w1 = rbA.InverseMass;
                            Real w2 = rbB.InverseMass;
                            Real invSum = w1 + w2;
                            Real lambda = (invSum > 0.0f) ? (0.5f / invSum) : 0.0f;
                            if (!rbA.IsStatic) transA.Position = (hitPosA - colA.CenterOffset) + sweptN * (lambda * w1);
                            if (!rbB.IsStatic) transB.Position = (hitPosB - colB.CenterOffset) - sweptN * (lambda * w2);
                            outContacts.PushBack({idA, idB, sweptN, 0.5f, {hitPosB + sweptN * colB.Data.Radius}, lambda});
                            return;
                        }
                    }
                    return;
                }

                if (distSqr > 1e-8f) {
                    Real dist = std::sqrt(distSqr);
                    n = n * (1.0f / dist);
                    Real rawPen = radiusSum - dist;
                    static constexpr PhysicalMaterialComponent kDefaultMaterial{};
                    const auto& matA = (matArray && matArray->HasData(idA)) ? matArray->GetData(idA) : kDefaultMaterial;
                    const auto& matB = (matArray && matArray->HasData(idB)) ? matArray->GetData(idB) : kDefaultMaterial;
                    Real e = std::min(matA.Restitution, matB.Restitution);
                    // For pure elastic collisions, use full penetration; otherwise apply contact slop and relaxation
                    Real penetration = (e >= 0.95f) ? rawPen : std::max(0.0f, rawPen - 0.1f) * 0.8f;

                    if (colA.IsSensor || colB.IsSensor) {
                        outContacts.PushBack({idA, idB, n, rawPen, {posB + n * colB.Data.Radius}, 0.0f});
                        return;
                    }

                    // Only wake sleeping body when hit by an awake dynamic body
                    if (wakeOrSkipInactive(rbA, rbB)) {
                        outContacts.PushBack({idA, idB, n, rawPen, {posB + n * colB.Data.Radius}, 0.0f});
                        return;
                    }
                    
                    Real w1 = rbA.InverseMass;
                    Real w2 = rbB.InverseMass;
                    if (w1 + w2 == 0.0f) return;

                    Real lambda = penetration / (w1 + w2);
                    Vec2 dx = n * lambda;
                    
                    if (!rbA.IsStatic) transA.Position += dx * w1;
                    if (!rbB.IsStatic) transB.Position -= dx * w2;

                    Real contactLambda = (rawPen > 0.0f) ? (rawPen / (w1 + w2)) : lambda;
                    outContacts.PushBack({idA, idB, n, rawPen, {posB + n * colB.Data.Radius}, contactLambda});
                }
            };

            // Circle vs Box: clamps the circle center into the box's local space to find
            // the closest surface point, then treats it as a circle-vs-point test.
            auto ResolveCircleBox = [&](EntityID circleID, EntityID boxID) {
                auto& cCol = colArray->GetData(circleID);
                auto& cTrans = transArray->GetData(circleID);
                auto& cRb = rbArray->GetData(circleID);

                auto& bCol = colArray->GetData(boxID);
                auto& bTrans = transArray->GetData(boxID);
                auto& bRb = rbArray->GetData(boxID);

                Vec2 circlePos = cTrans.Position + cCol.CenterOffset;
                Vec2 boxPos = bTrans.Position + bCol.CenterOffset;
                Vec2 boxHalf = bCol.Data.BoxHalfExtents;

                // Swept CCD for high-speed bullets / circles vs static or dynamic boxes
                Vec2 cV = (moveArray && moveArray->HasData(circleID)) ? moveArray->GetData(circleID).Velocity : Vec2(0, 0);
                Vec2 bV = (moveArray && moveArray->HasData(boxID)) ? moveArray->GetData(boxID).Velocity : Vec2(0, 0);
                Real relSpeedSqr = (cV - bV).MagnitudeSqr();
                Real minHalf = std::min(boxHalf.x, boxHalf.y);

                if (relSpeedSqr * (dt * dt) > minHalf * minHalf * 0.25f) {
                    Vec2 sweptNorm;
                    TOIResult toi = SweptCircleBox(circlePos - cV * dt, cV, cCol.Data.Radius,
                                                   boxPos - bV * dt, bV, boxHalf, bTrans.Rotation,
                                                   dt, sweptNorm);
                    if (toi.hit && toi.toi >= 0.0f && toi.toi <= dt) {
                        Vec2 hitPosC = (circlePos - cV * dt) + cV * toi.toi;
                        Vec2 hitPosB = (boxPos - bV * dt) + bV * toi.toi;

                        if (cCol.IsSensor || bCol.IsSensor) {
                            outContacts.PushBack({circleID, boxID, sweptNorm, 0.5f, {hitPosC - sweptNorm * cCol.Data.Radius}, 0.0f});
                            return;
                        }

                        if (!cRb.IsStatic && cRb.IsSleeping) { cRb.IsSleeping = false; cRb.SleepTimer = 0.0f; }
                        if (!bRb.IsStatic && bRb.IsSleeping) { bRb.IsSleeping = false; bRb.SleepTimer = 0.0f; }

                        Real w1 = cRb.InverseMass;
                        Real w2 = bRb.InverseMass;
                        Real invSum = w1 + w2;
                        Real lambda = (invSum > 0.0f) ? (0.5f / invSum) : 0.0f;
                        if (!cRb.IsStatic) cTrans.Position = (hitPosC - cCol.CenterOffset) + sweptNorm * (lambda * w1);
                        if (!bRb.IsStatic) bTrans.Position = (hitPosB - bCol.CenterOffset) - sweptNorm * (lambda * w2);

                        outContacts.PushBack({circleID, boxID, sweptNorm, 0.5f, {hitPosC - sweptNorm * cCol.Data.Radius}, lambda});
                        return;
                    }
                }

                // Transform Circle to Box Local Space
                Vec2 relPos = circlePos - boxPos;
                Vec2 localPos = relPos.Rotate(-bTrans.Rotation);

                // Clamp in Local Space (AABB check)
                Vec2 clampedLocal = localPos;
                clampedLocal.x = std::max(-boxHalf.x, std::min(clampedLocal.x, boxHalf.x));
                clampedLocal.y = std::max(-boxHalf.y, std::min(clampedLocal.y, boxHalf.y));
                
                // Transform closest point back to World Space
                Vec2 closestWorld = boxPos + clampedLocal.Rotate(bTrans.Rotation);

                Vec2 n = circlePos - closestWorld;
                Real distSqr = n.MagnitudeSqr();
                Real radius = cCol.Data.Radius;

                if (distSqr < radius * radius) {
                    Real dist = std::sqrt(distSqr);
                    Real rawPen = 0.0f;
                    if (dist > 1e-4f) {
                        n = n * (1.0f / dist); 
                        rawPen = radius - dist;
                    } else {
                        Real dx = boxHalf.x - std::abs(localPos.x);
                        Real dy = boxHalf.y - std::abs(localPos.y);
                        if (dx < dy) {
                            Vec2 localN = (localPos.x < 0) ? Vec2(-1, 0) : Vec2(1, 0);
                            n = localN.Rotate(bTrans.Rotation);
                            rawPen = dx + radius;
                        } else {
                            Vec2 localN = (localPos.y < 0) ? Vec2(0, -1) : Vec2(0, 1);
                            n = localN.Rotate(bTrans.Rotation);
                            rawPen = dy + radius;
                        }
                    }
                    Real penetration = std::max(0.0f, rawPen - 0.1f) * 0.8f;

                    if (cCol.IsSensor || bCol.IsSensor) {
                        outContacts.PushBack({circleID, boxID, n, rawPen, {closestWorld}, 0.0f});
                        return;
                    }

                    // Only wake sleeping body when hit by an awake dynamic body
                    if (wakeOrSkipInactive(cRb, bRb)) {
                        outContacts.PushBack({circleID, boxID, n, rawPen, {closestWorld}, 0.0f});
                        return;
                    }

                    Real w1 = cRb.InverseMass;
                    Real w2 = bRb.InverseMass;
                    if (w1 + w2 == 0.0f) return;

                    Real lambda = penetration / (w1 + w2);
                    Vec2 correction = n * lambda;
                    
                    if (!cRb.IsStatic) cTrans.Position += correction * w1;
                    if (!bRb.IsStatic) bTrans.Position -= correction * w2;

                    Real contactLambda = (rawPen > 0.0f) ? (rawPen / (w1 + w2)) : lambda;
                    outContacts.PushBack({circleID, boxID, n, rawPen, {closestWorld}, contactLambda});
                }
            };

            // Box vs Box: SAT over each box's two face normals, with exact
            // Sutherland-Hodgman edge clipping for contact manifolds.
            // Contact normal strictly points from B toward A (ContactInfo contract).
            auto ResolveBoxBox = [&]() {
                Vec2 posA = transA.Position + colA.CenterOffset;
                Vec2 posB = transB.Position + colB.CenterOffset;
                Vec2 halfA = colA.Data.BoxHalfExtents;
                Vec2 halfB = colB.Data.BoxHalfExtents;
                
                Real rotA = transA.Rotation;
                Real rotB = transB.Rotation;

                // Direct AABB Fast-Path for unrotated boxes (eliminates 4 trig calls and 4-axis SAT loops)
                if (std::abs(rotA) < 1e-4f && std::abs(rotB) < 1e-4f) {
                    Vec2 delta = posA - posB; // B -> A
                    Real ox = (halfA.x + halfB.x) - std::abs(delta.x);
                    if (ox <= 0.0f) return;
                    Real oy = (halfA.y + halfB.y) - std::abs(delta.y);
                    if (oy <= 0.0f) return;

                    Vec2 n; // Points from B toward A
                    Real penetration;

                    if (ox < oy) {
                        penetration = ox;
                        n = delta.x < 0.0f ? Vec2(-1.0f, 0.0f) : Vec2(1.0f, 0.0f);
                    } else {
                        penetration = oy;
                        n = delta.y < 0.0f ? Vec2(0.0f, -1.0f) : Vec2(0.0f, 1.0f);
                    }

                    std::array<Vec2, 2> contactPoints{};
                    uint8_t count = 0;

                    if (ox < oy) {
                        Real minAY = posA.y - halfA.y, maxAY = posA.y + halfA.y;
                        Real minBY = posB.y - halfB.y, maxBY = posB.y + halfB.y;
                        Real minY = std::max(minAY, minBY);
                        Real maxY = std::min(maxAY, maxBY);
                        Real contactX = delta.x < 0.0f ? (posA.x + halfA.x) : (posA.x - halfA.x);
                        contactPoints[0] = Vec2(contactX, minY);
                        contactPoints[1] = Vec2(contactX, maxY);
                        count = (minY == maxY) ? 1 : 2;
                    } else {
                        Real minAX = posA.x - halfA.x, maxAX = posA.x + halfA.x;
                        Real minBX = posB.x - halfB.x, maxBX = posB.x + halfB.x;
                        Real minX = std::max(minAX, minBX);
                        Real maxX = std::min(maxAX, maxBX);
                        Real contactY = delta.y < 0.0f ? (posA.y + halfA.y) : (posA.y - halfA.y);
                        contactPoints[0] = Vec2(minX, contactY);
                        contactPoints[1] = Vec2(maxX, contactY);
                        count = (minX == maxX) ? 1 : 2;
                    }

                    if (colA.IsSensor || colB.IsSensor) {
                        outContacts.PushBack(ContactInfo(idA, idB, n, penetration, contactPoints, count, 0.0f));
                        return;
                    }

                    // Only wake sleeping body when hit by an awake dynamic body
                    if (wakeOrSkipInactive(rbA, rbB)) {
                        outContacts.PushBack(ContactInfo(idA, idB, n, penetration, contactPoints, count, 0.0f));
                        return;
                    }

                    Real w1 = rbA.InverseMass;
                    Real w2 = rbB.InverseMass;
                    if (w1 + w2 == 0.0f) return;

                    Real rawPen = penetration;
                    Real effPen = std::max(0.0f, rawPen - 0.05f) * 0.9f;
                    Real lambda = effPen / (w1 + w2);

                    Vec2 correction = n * lambda;
                    if (!rbA.IsStatic) transA.Position += correction * w1;
                    if (!rbB.IsStatic) transB.Position -= correction * w2;

                    // Stabilization: when unrotated boxes are stacked on a flat horizontal surface,
                    // damp micro-rotational drift to prevent artificial toppling
                    if (std::abs(n.y) > 0.9f) {
                        if (!rbA.IsStatic && std::abs(transA.Rotation) < 0.02f) transA.Rotation *= 0.9f;
                        if (!rbB.IsStatic && std::abs(transB.Rotation) < 0.02f) transB.Rotation *= 0.9f;
                    }

                    Real contactLambda = (rawPen > 0.0f) ? (rawPen / (w1 + w2)) : lambda;
                    outContacts.PushBack(ContactInfo(idA, idB, n, rawPen, contactPoints, count, contactLambda));
                    return;
                }

                // Rotated Box SAT
                Vec2 axes[4];
                axes[0] = Vec2(std::cos(rotA), std::sin(rotA));
                axes[1] = Vec2(-std::sin(rotA), std::cos(rotA));
                axes[2] = Vec2(std::cos(rotB), std::sin(rotB));
                axes[3] = Vec2(-std::sin(rotB), std::cos(rotB));

                Real minOverlap = 100000.0f;
                Vec2 mtvAxis;

                bool collision = true;
                for (int i = 0; i < 4; ++i) {
                    Vec2 axis = axes[i];
                    Real rA = halfA.x * std::abs(axis.Dot(axes[0])) + halfA.y * std::abs(axis.Dot(axes[1]));
                    Real rB = halfB.x * std::abs(axis.Dot(axes[2])) + halfB.y * std::abs(axis.Dot(axes[3]));
                    Real dist = std::abs((posA - posB).Dot(axis));
                    Real overlap = (rA + rB) - dist;

                    if (overlap <= 0) {
                        collision = false;
                        break;
                    }

                    if (overlap < minOverlap) {
                        minOverlap = overlap;
                        mtvAxis = axis;
                        if ((posA - posB).Dot(axis) < 0) mtvAxis = mtvAxis * -1.0f; // Points B -> A
                    }
                }

                if (collision) {
                    Vec2 n = mtvAxis; // Points B -> A
                    Real rawPen = minOverlap;
                    Real penetration = std::max(0.0f, rawPen - 0.1f) * 0.8f;

                    Vec2 cornersA[4] = {
                        posA + axes[0] * halfA.x + axes[1] * halfA.y,
                        posA - axes[0] * halfA.x + axes[1] * halfA.y,
                        posA - axes[0] * halfA.x - axes[1] * halfA.y,
                        posA + axes[0] * halfA.x - axes[1] * halfA.y
                    };
                    Vec2 cornersB[4] = {
                        posB + axes[2] * halfB.x + axes[3] * halfB.y,
                        posB - axes[2] * halfB.x + axes[3] * halfB.y,
                        posB - axes[2] * halfB.x - axes[3] * halfB.y,
                        posB + axes[2] * halfB.x - axes[3] * halfB.y
                    };

                    std::array<Vec2, 2> contactPoints{};
                    uint8_t count = ClipPolygonManifold(cornersA, 4, cornersB, 4, n, contactPoints);
                    if (count == 0) {
                        // Deeply embedded vertex fallback: pick deepest vertex of A in B
                        Real minProj = 1e30f;
                        Vec2 deepest = cornersA[0];
                        for (int k = 0; k < 4; ++k) {
                            Real p = cornersA[k].Dot(n);
                            if (p < minProj) { minProj = p; deepest = cornersA[k]; }
                        }
                        contactPoints[0] = deepest;
                        count = 1;
                    }

                    if (colA.IsSensor || colB.IsSensor) {
                        outContacts.PushBack(ContactInfo(idA, idB, n, rawPen, contactPoints, count, 0.0f));
                        return;
                    }

                    // Only wake sleeping body when hit by an awake dynamic body
                    if (wakeOrSkipInactive(rbA, rbB)) {
                        outContacts.PushBack(ContactInfo(idA, idB, n, rawPen, contactPoints, count, 0.0f));
                        return;
                    }

                    Real w1 = rbA.InverseMass;
                    Real w2 = rbB.InverseMass;
                    if (w1 + w2 == 0.0f) return;

                    Real invIA = rbA.FixedRotation ? 0.0f : rbA.InverseInertia;
                    Real invIB = rbB.FixedRotation ? 0.0f : rbB.InverseInertia;

                    // Apply XPBD positional + angular correction at contact reference point
                    // so tilted boxes receive restoring/tipping torque instead of balancing on a corner.
                    Vec2 contactRef = contactPoints[0];
                    if (count == 2) {
                        contactRef = (contactPoints[0] + contactPoints[1]) * 0.5f;
                    }
                    Vec2 rA = contactRef - transA.Position;
                    Vec2 rB = contactRef - transB.Position;
                    Real rAxn = rA.x * n.y - rA.y * n.x;
                    Real rBxn = rB.x * n.y - rB.y * n.x;
                    Real wTotal = w1 + w2 + invIA * rAxn * rAxn + invIB * rBxn * rBxn;
                    if (wTotal <= 1e-8f) return;

                    Real lambda = penetration / wTotal;
                    Vec2 correction = n * lambda;
                    
                    if (!rbA.IsStatic) {
                        transA.Position += correction * w1;
                        if (!rbA.FixedRotation) transA.Rotation += invIA * rAxn * lambda;
                    }
                    if (!rbB.IsStatic) {
                        transB.Position -= correction * w2;
                        if (!rbB.FixedRotation) transB.Rotation -= invIB * rBxn * lambda;
                    }

                    Real contactLambda = (rawPen > 0.0f) ? (rawPen / wTotal) : lambda;
                    outContacts.PushBack(ContactInfo(idA, idB, n, rawPen, contactPoints, count, contactLambda));
                }
            };

            // Half-space / support-point solver: polygon vs single chain segment.
            // A segment has no volume, so SAT is unreliable - instead we test the signed
            // distance of every polygon vertex from the segment's half-plane.
            auto SATPolygonVsSegment = [&](EntityID polyID, EntityID chainID, Vec2 segA, Vec2 segB) {
                auto& pCol = colArray->GetData(polyID);
                auto& cCol = colArray->GetData(chainID);
                auto& pTrans = transArray->GetData(polyID);
                auto& pRb = rbArray->GetData(polyID);

                if (pRb.IsStatic) return;

                FixedArray<Vec2, 64> polyVerts;
                GetPolygonWorldVertices(pTrans, pCol, polyVerts);
                if (polyVerts.IsEmpty()) return;

                // --- Step 1: Compute the outward segment normal ---
                // Screen-space: Y increases DOWNWARD.
                // For a chain floor going left->right, "above" = negative Y.
                // Right-hand perpendicular of direction = (dir.y, -dir.x) = points upward.
                Vec2 segEdge = segB - segA;
                Real segLen = segEdge.Magnitude();
                if (segLen < 0.0001f) return;
                Vec2 segDir = segEdge / segLen;
                Vec2 n = Vec2(segDir.y, -segDir.x); // outward normal, pointing "up" in screen space

                // --- Step 2: Find the support vertex (deepest penetrating vertex) ---
                Real deepestSep = 0.0f;
                Vec2 deepestVert = polyVerts[0];
                bool anyPenetrating = false;

                for (size_t i = 0; i < polyVerts.Size(); ++i) {
                    const auto& v = polyVerts[i];
                    Real sep = n.Dot(v - segA);
                    if (sep < deepestSep) {
                        deepestSep = sep;
                        deepestVert = v;
                        anyPenetrating = true;
                    }
                }

                if (!anyPenetrating) return;

                // --- Step 3: Check the contact point is within the segment's extent ---
                Vec2 relVert = deepestVert - segA;
                Real t = relVert.Dot(segDir);
                if (t < -5.0f || t > segLen + 5.0f) return;

                // --- Step 4: Resolve ---
                Real penetration = -deepestSep;
                Vec2 contactPt = segA + segDir * std::max(0.0f, std::min(t, segLen));

                if (pCol.IsSensor || cCol.IsSensor) {
                    outContacts.PushBack({polyID, chainID, n, penetration, {contactPt}, 0.0f});
                    return;
                }

                if (pRb.IsSleeping) {
                    outContacts.PushBack({polyID, chainID, n, penetration, {contactPt}, 0.0f});
                    return;
                }

                // Positional correction: push body out along normal (velocity is derived by XPBD)
                pTrans.Position += n * penetration;
                Real lambda = (pRb.InverseMass > 0.0f) ? (penetration / pRb.InverseMass) : 0.0f;
                outContacts.PushBack({polyID, chainID, n, penetration, {contactPt}, lambda});
            };

            // SAT solver helper for Convex Polygons (zero-heap stack buffers + exact clipping)
            auto ResolvePolygonPolygon = [&](EntityID idA, EntityID idB, bool isAChain = false, bool isBChain = false) {
                auto& colA_ref = colArray->GetData(idA);
                auto& colB_ref = colArray->GetData(idB);
                auto& transA_ref = transArray->GetData(idA);
                auto& transB_ref = transArray->GetData(idB);
                auto& rbA_ref = rbArray->GetData(idA);
                auto& rbB_ref = rbArray->GetData(idB);

                FixedArray<Vec2, 64> vertsA, vertsB;
                GetPolygonWorldVertices(transA_ref, colA_ref, vertsA);
                GetPolygonWorldVertices(transB_ref, colB_ref, vertsB);

                if (vertsA.IsEmpty() || vertsB.IsEmpty()) return;

                Real minOverlap = 100000.0f;
                Vec2 mtvAxis;

                // Build axis normals for SAT on stack
                FixedArray<Vec2, 128> axes;
                if (!isAChain) {
                    for (size_t i = 0; i < vertsA.Size() && !axes.IsFull(); ++i) {
                        Vec2 edge = vertsA[(i + 1) % vertsA.Size()] - vertsA[i];
                        Real len = edge.Magnitude();
                        if (len > 1e-6f) axes.PushBack(Vec2(-edge.y / len, edge.x / len));
                    }
                } else {
                    for (size_t i = 0; i + 1 < vertsA.Size() && !axes.IsFull(); ++i) {
                        Vec2 edge = vertsA[i + 1] - vertsA[i];
                        Real len = edge.Magnitude();
                        if (len > 1e-6f) axes.PushBack(Vec2(-edge.y / len, edge.x / len));
                    }
                }
                if (!isBChain) {
                    for (size_t i = 0; i < vertsB.Size() && !axes.IsFull(); ++i) {
                        Vec2 edge = vertsB[(i + 1) % vertsB.Size()] - vertsB[i];
                        Real len = edge.Magnitude();
                        if (len > 1e-6f) axes.PushBack(Vec2(-edge.y / len, edge.x / len));
                    }
                } else {
                    for (size_t i = 0; i + 1 < vertsB.Size() && !axes.IsFull(); ++i) {
                        Vec2 edge = vertsB[i + 1] - vertsB[i];
                        Real len = edge.Magnitude();
                        if (len > 1e-6f) axes.PushBack(Vec2(-edge.y / len, edge.x / len));
                    }
                }

                for (size_t ai = 0; ai < axes.Size(); ++ai) {
                    const auto& axis = axes[ai];
                    // Project vertsA
                    Real minA = axis.Dot(vertsA[0]);
                    Real maxA = minA;
                    for (size_t i = 1; i < vertsA.Size(); ++i) {
                        Real p = axis.Dot(vertsA[i]);
                        if (p < minA) minA = p;
                        if (p > maxA) maxA = p;
                    }

                    // Project vertsB
                    Real minB = axis.Dot(vertsB[0]);
                    Real maxB = minB;
                    for (size_t i = 1; i < vertsB.Size(); ++i) {
                        Real p = axis.Dot(vertsB[i]);
                        if (p < minB) minB = p;
                        if (p > maxB) maxB = p;
                    }

                    Real overlap = std::min(maxA, maxB) - std::max(minA, minB);
                    if (overlap <= 0.0f) return; // Separating axis found

                    if (overlap < minOverlap) {
                        minOverlap = overlap;
                        mtvAxis = axis;
                    }
                }

                Vec2 centerA = transA_ref.Position + colA_ref.CenterOffset;
                Vec2 centerB = transB_ref.Position + colB_ref.CenterOffset;
                if (mtvAxis.Dot(centerA - centerB) < 0.0f) {
                    mtvAxis = mtvAxis * -1.0f;
                }

                Vec2 n = mtvAxis; // Points B -> A
                Real penetration = minOverlap;

                std::array<Vec2, 2> contactPoints{};
                uint8_t count = ClipPolygonManifold(vertsA.Data(), vertsA.Size(), vertsB.Data(), vertsB.Size(), n, contactPoints);
                if (count == 0) {
                    Real minProj = 1e30f;
                    Vec2 deepest = vertsA[0];
                    for (size_t k = 0; k < vertsA.Size(); ++k) {
                        Real p = vertsA[k].Dot(n);
                        if (p < minProj) { minProj = p; deepest = vertsA[k]; }
                    }
                    contactPoints[0] = deepest;
                    count = 1;
                }

                if (colA_ref.IsSensor || colB_ref.IsSensor) {
                    outContacts.PushBack(ContactInfo(idA, idB, n, penetration, contactPoints, count, 0.0f));
                    return;
                }

                // Only wake sleeping body when hit by an awake dynamic body
                if (wakeOrSkipInactive(rbA_ref, rbB_ref)) {
                    outContacts.PushBack(ContactInfo(idA, idB, n, penetration, contactPoints, count, 0.0f));
                    return;
                }

                Real w1 = rbA_ref.InverseMass;
                Real w2 = rbB_ref.InverseMass;
                if (w1 + w2 == 0.0f) return;

                Real invIA = rbA_ref.FixedRotation ? 0.0f : rbA_ref.InverseInertia;
                Real invIB = rbB_ref.FixedRotation ? 0.0f : rbB_ref.InverseInertia;

                // Apply XPBD positional + angular correction using the contact point(s).
                // For a 2-point flat manifold this keeps the box level while still applying
                // restoring torque when tilted on a corner.
                Vec2 contactRef = contactPoints[0];
                if (count == 2) {
                    contactRef = (contactPoints[0] + contactPoints[1]) * 0.5f;
                }
                Vec2 rA = contactRef - transA_ref.Position;
                Vec2 rB = contactRef - transB_ref.Position;
                Real rAxn = rA.x * n.y - rA.y * n.x;
                Real rBxn = rB.x * n.y - rB.y * n.x;
                Real wTotal = w1 + w2 + invIA * rAxn * rAxn + invIB * rBxn * rBxn;
                if (wTotal <= 1e-8f) return;

                Real lambda = penetration / wTotal;
                Vec2 correction = n * lambda;
                if (!rbA_ref.IsStatic) {
                    transA_ref.Position += correction * w1;
                    if (!rbA_ref.FixedRotation) transA_ref.Rotation += invIA * rAxn * lambda;
                }
                if (!rbB_ref.IsStatic) {
                    transB_ref.Position -= correction * w2;
                    if (!rbB_ref.FixedRotation) transB_ref.Rotation -= invIB * rBxn * lambda;
                }

                outContacts.PushBack(ContactInfo(idA, idB, n, penetration, contactPoints, count, lambda));
            };

            // Circle vs Polygon/Chain. Chains are world-space open segments;
            // closed polygons use SAT with an extra axis toward the circle's closest vertex.
            auto ResolveCirclePolygon = [&](EntityID circleID, EntityID polyID, bool isChain = false) {
                auto& cCol = colArray->GetData(circleID);
                auto& cTrans = transArray->GetData(circleID);
                auto& cRb = rbArray->GetData(circleID);

                auto& pCol = colArray->GetData(polyID);
                auto& pTrans = transArray->GetData(polyID);
                auto& pRb = rbArray->GetData(polyID);

                Vec2 circleCenter = cTrans.Position + cCol.CenterOffset;
                Real radius = cCol.Data.Radius;

                auto ResolveCircleSegment = [&](Vec2 segA, Vec2 segB) {
                    Vec2 edge = segB - segA;
                    Real edgeLength = edge.Magnitude();
                    if (edgeLength < 0.0001f) return;
                    Vec2 edgeDir = edge / edgeLength;

                    // Project circle center onto segment line
                    Vec2 rel = circleCenter - segA;
                    Real t = rel.Dot(edgeDir);
                    t = std::max(0.0f, std::min(t, edgeLength));

                    Vec2 closestPoint = segA + edgeDir * t;
                    Vec2 toCircle = circleCenter - closestPoint;
                    Real distSqr = toCircle.MagnitudeSqr();

                    if (distSqr < radius * radius && distSqr > 0.000001f) {
                        Real dist = std::sqrt(distSqr);
                        Vec2 n = toCircle / dist;
                        Real penetration = radius - dist;

                        if (cCol.IsSensor || pCol.IsSensor) {
                            outContacts.PushBack({circleID, polyID, n, penetration, {closestPoint}, 0.0f});
                            return;
                        }

                        // Only wake sleeping body when hit by an awake dynamic body
                        if (wakeOrSkipInactive(cRb, pRb)) {
                            outContacts.PushBack({circleID, polyID, n, penetration, {closestPoint}, 0.0f});
                            return;
                        }

                        Real w1 = cRb.InverseMass;
                        Real w2 = pRb.InverseMass;
                        if (w1 + w2 == 0.0f) return;

                        Real lambda = penetration / (w1 + w2);
                        Vec2 correction = n * lambda;
                        if (!cRb.IsStatic) cTrans.Position += correction * w1;
                        if (!pRb.IsStatic) pTrans.Position -= correction * w2;

                        outContacts.PushBack({circleID, polyID, n, penetration, {closestPoint}, lambda});
                    }
                };

                if (isChain) {
                    // Chain vertices are strictly world-space
                    for (size_t i = 0; i + 1 < pCol.Vertices.size(); ++i) {
                        ResolveCircleSegment(pCol.Vertices[i], pCol.Vertices[i + 1]);
                    }
                } else {
                    FixedArray<Vec2, 64> verts;
                    GetPolygonWorldVertices(pTrans, pCol, verts);
                    if (verts.IsEmpty()) return;

                    Real minOverlap = 100000.0f;
                    Vec2 mtvAxis;

                    // SAT Axes: Polygon edge normals + normal from circle center to closest vertex
                    FixedArray<Vec2, 65> axes;
                    for (size_t i = 0; i < verts.Size() && axes.Size() < 64; ++i) {
                        Vec2 edge = verts[(i + 1) % verts.Size()] - verts[i];
                        Real len = edge.Magnitude();
                        if (len > 1e-6f) axes.PushBack(Vec2(-edge.y / len, edge.x / len));
                    }

                    // Normal to closest vertex (guarded against zero-length vector)
                    Real minV = 1e30f;
                    Vec2 closestVert = verts[0];
                    for (size_t i = 0; i < verts.Size(); ++i) {
                        Real dist = (verts[i] - circleCenter).MagnitudeSqr();
                        if (dist < minV) {
                            minV = dist;
                            closestVert = verts[i];
                        }
                    }
                    if (minV > 1e-8f) {
                        axes.PushBack((circleCenter - closestVert) * (1.0f / std::sqrt(minV)));
                    }

                    for (size_t ai = 0; ai < axes.Size(); ++ai) {
                        const auto& axis = axes[ai];
                        Real cCenter = axis.Dot(circleCenter);
                        Real minC = cCenter - radius;
                        Real maxC = cCenter + radius;

                        Real minP = axis.Dot(verts[0]);
                        Real maxP = minP;
                        for (size_t i = 1; i < verts.Size(); ++i) {
                            Real p = axis.Dot(verts[i]);
                            if (p < minP) minP = p;
                            if (p > maxP) maxP = p;
                        }

                        Real overlap = std::min(maxC, maxP) - std::max(minC, minP);
                        if (overlap <= 0.0f) return;

                        if (overlap < minOverlap) {
                            minOverlap = overlap;
                            mtvAxis = axis;
                        }
                    }

                    Vec2 polyCenter = pTrans.Position + pCol.CenterOffset;
                    if (mtvAxis.Dot(circleCenter - polyCenter) < 0.0f) {
                        mtvAxis = mtvAxis * -1.0f;
                    }

                    Vec2 n = mtvAxis;
                    Real penetration = minOverlap;

                    if (cCol.IsSensor || pCol.IsSensor) {
                        outContacts.PushBack({circleID, polyID, n, penetration, {circleCenter - n * radius}, 0.0f});
                        return;
                    }

                    // Only wake sleeping body when hit by an awake dynamic body
                    if (wakeOrSkipInactive(cRb, pRb)) {
                        outContacts.PushBack({circleID, polyID, n, penetration, {circleCenter - n * radius}, 0.0f});
                        return;
                    }

                    Real w1 = cRb.InverseMass;
                    Real w2 = pRb.InverseMass;
                    if (w1 + w2 == 0.0f) return;

                    Real lambda = penetration / (w1 + w2);
                    Vec2 correction = n * lambda;
                    if (!cRb.IsStatic) cTrans.Position += correction * w1;
                    if (!pRb.IsStatic) pTrans.Position -= correction * w2;

                    outContacts.PushBack({circleID, polyID, n, penetration, {circleCenter - n * radius}, lambda});
                }
            };

            switch (colA.Type) {
                case ColliderType::Circle:
                    switch (colB.Type) {
                        case ColliderType::Circle:
                            ResolveCircleCircle();
                            break;
                        case ColliderType::Box:
                            ResolveCircleBox(idA, idB);
                            break;
                        case ColliderType::Polygon:
                            ResolveCirclePolygon(idA, idB, false);
                            break;
                        case ColliderType::Chain:
                            ResolveCirclePolygon(idA, idB, true);
                            break;
                    }
                    break;
                case ColliderType::Box:
                    switch (colB.Type) {
                        case ColliderType::Circle:
                            ResolveCircleBox(idB, idA);
                            break;
                        case ColliderType::Box:
                            ResolveBoxBox();
                            break;
                        case ColliderType::Polygon:
                            ResolvePolygonPolygon(idA, idB, false, false);
                            break;
                        case ColliderType::Chain:
                            // Box vs Chain: test each chain segment separately
                            {
                                auto& chainCol = m_entityManager->GetComponent<ColliderComponent>(idB);
                                for (size_t si = 0; si + 1 < chainCol.Vertices.size(); ++si) {
                                    SATPolygonVsSegment(idA, idB, chainCol.Vertices[si], chainCol.Vertices[si+1]);
                                }
                            }
                            break;
                    }
                    break;
                case ColliderType::Polygon:
                    switch (colB.Type) {
                        case ColliderType::Circle:
                            ResolveCirclePolygon(idB, idA, false);
                            break;
                        case ColliderType::Box:
                            ResolvePolygonPolygon(idB, idA, false, false);
                            break;
                        case ColliderType::Polygon:
                            ResolvePolygonPolygon(idA, idB, false, false);
                            break;
                        case ColliderType::Chain:
                            // Polygon vs Chain: test each chain segment separately
                            {
                                auto& chainCol = m_entityManager->GetComponent<ColliderComponent>(idB);
                                for (size_t si = 0; si + 1 < chainCol.Vertices.size(); ++si) {
                                    // Vertices are already in world space (chain transform at origin)
                                    SATPolygonVsSegment(idA, idB, chainCol.Vertices[si], chainCol.Vertices[si+1]);
                                }
                            }
                            break;
                    }
                    break;
                case ColliderType::Chain:
                    switch (colB.Type) {
                        case ColliderType::Circle:
                            ResolveCirclePolygon(idB, idA, true);
                            break;
                        case ColliderType::Box:
                            // Chain vs Box: test each chain segment separately
                            {
                                auto& chainCol = m_entityManager->GetComponent<ColliderComponent>(idA);
                                for (size_t si = 0; si + 1 < chainCol.Vertices.size(); ++si) {
                                    SATPolygonVsSegment(idB, idA, chainCol.Vertices[si], chainCol.Vertices[si+1]);
                                }
                            }
                            break;
                        case ColliderType::Polygon:
                            // Chain vs Polygon: test each chain segment separately
                            {
                                auto& chainCol = m_entityManager->GetComponent<ColliderComponent>(idA);
                                for (size_t si = 0; si + 1 < chainCol.Vertices.size(); ++si) {
                                    SATPolygonVsSegment(idB, idA, chainCol.Vertices[si], chainCol.Vertices[si+1]);
                                }
                            }
                            break;
                        case ColliderType::Chain:
                            ResolvePolygonPolygon(idA, idB, true, true);
                            break;
                    }
                    break;
            }
        };

        // Resolve overlaps using conflict-free graph color batches via Velox::JobSystem
        // Every color batch has disjoint dynamic entities -> zero data races, deterministic merge.
        m_contactColorOffsets.fill(static_cast<uint32_t>(m_contacts.Size()));
        constexpr uint32_t PAIR_GRAIN = 128u;
        const bool canParallel = JobSystem::Get().GetThreadCount() > 1;

        for (uint32_t c = 0; c < m_numActiveColors; ++c) {
            const uint32_t begin = m_colorOffsets[c];
            const uint32_t end = m_colorOffsets[c + 1];
            const uint32_t count = end - begin;
            m_contactColorOffsets[c] = static_cast<uint32_t>(m_contacts.Size());

            if (count == 0) continue;

            if (canParallel && count >= PAIR_GRAIN * 2u) {
                const uint32_t numChunks = JobSystem::ComputeChunkCount(count, PAIR_GRAIN);
                if (m_chunkContacts.size() < numChunks) {
                    m_chunkContacts.resize(numChunks);
                }
                for (uint32_t k = 0; k < numChunks; ++k) {
                    m_chunkContacts[k].Clear();
                }

                JobSystem::Get().ParallelFor(count, PAIR_GRAIN, [&](uint32_t s, uint32_t e, uint32_t chunkIdx) {
                    auto& localBuf = m_chunkContacts[chunkIdx];
                    for (uint32_t idx = s; idx < e; ++idx) {
                        const auto& pair = m_coloredPairs[begin + idx];
                        ResolveCollision(pair.first, pair.second, localBuf);
                    }
                });

                // Deterministic merge in ascending chunk order (1-thread == N-thread bit-exact)
                for (uint32_t k = 0; k < numChunks; ++k) {
                    const auto& localBuf = m_chunkContacts[k];
                    for (size_t ci = 0; ci < localBuf.Size(); ++ci) {
                        m_contacts.PushBack(localBuf[ci]);
                    }
                }
            } else {
                for (uint32_t idx = begin; idx < end; ++idx) {
                    const auto& pair = m_coloredPairs[idx];
                    ResolveCollision(pair.first, pair.second, m_contacts);
                }
            }
        }

        // Overflow serial bucket (hub bodies with >64 simultaneous pairs)
        m_contactColorOffsets[m_numActiveColors] = static_cast<uint32_t>(m_contacts.Size());
        const uint32_t overflowBegin = m_colorOffsets[MAX_GRAPH_COLORS];
        const uint32_t overflowEnd = m_colorOffsets[MAX_GRAPH_COLORS + 1];
        for (uint32_t idx = overflowBegin; idx < overflowEnd; ++idx) {
            const auto& pair = m_coloredPairs[idx];
            ResolveCollision(pair.first, pair.second, m_contacts);
        }
        m_contactColorOffsets[m_numActiveColors + 1] = static_cast<uint32_t>(m_contacts.Size());

        // --- Solve Distance/Joint Constraints (Graph-Colored Parallel Batches) ---
        auto* jointArray = m_entityManager->GetComponentArrayFast<JointComponent>();
        if (!jointArray || jointArray->GetDenseEntities().empty()) return;

        auto solveOneJoint = [&](EntityID id) {
            auto& joint = jointArray->GetData(id);
            if (!joint.IsActive) return;

            EntityID idA = joint.EntityA;
            EntityID idB = joint.EntityB;

            if (!transArray->HasData(idA) || !transArray->HasData(idB) ||
                !rbArray->HasData(idA) || !rbArray->HasData(idB)) return;

            auto& transA = transArray->GetData(idA);
            auto& transB = transArray->GetData(idB);
            auto& rbA = rbArray->GetData(idA);
            auto& rbB = rbArray->GetData(idB);

            // Anchors in world space (skip trig calls when local anchor is at body center)
            const bool hasAnchorA = (joint.LocalAnchorA.x != 0.0f || joint.LocalAnchorA.y != 0.0f);
            const bool hasAnchorB = (joint.LocalAnchorB.x != 0.0f || joint.LocalAnchorB.y != 0.0f);
            Vec2 rA = hasAnchorA ? joint.LocalAnchorA.Rotate(transA.Rotation) : Vec2(0.0f, 0.0f);
            Vec2 rB = hasAnchorB ? joint.LocalAnchorB.Rotate(transB.Rotation) : Vec2(0.0f, 0.0f);

            Vec2 pA = transA.Position + rA;
            Vec2 pB = transB.Position + rB;

            Vec2 dir = pA - pB;
            Real distSqr = dir.MagnitudeSqr();
            if (distSqr < 1e-8f) return;
            Real dist = std::sqrt(distSqr);

            Vec2 n = dir * (1.0f / dist);
            Real C = dist - joint.TargetDistance;

            Real w1 = rbA.InverseMass;
            Real w2 = rbB.InverseMass;
            Real invIA = rbA.FixedRotation ? 0.0f : rbA.InverseInertia;
            Real invIB = rbB.FixedRotation ? 0.0f : rbB.InverseInertia;

            Real rAxn = hasAnchorA ? (rA.x * n.y - rA.y * n.x) : 0.0f;
            Real rBxn = hasAnchorB ? (rB.x * n.y - rB.y * n.x) : 0.0f;
            Real denominator = w1 + w2 + invIA * rAxn * rAxn + invIB * rBxn * rBxn + (joint.Compliance / (dt * dt));
            if (denominator < 0.0001f) return;

            Real lambda = -C / denominator;

            if (!rbA.IsStatic) {
                transA.Position += n * (lambda * w1);
                if (hasAnchorA && !rbA.FixedRotation) transA.Rotation += lambda * invIA * rAxn;
            }
            if (!rbB.IsStatic) {
                transB.Position -= n * (lambda * w2);
                if (hasAnchorB && !rbB.FixedRotation) transB.Rotation -= lambda * invIB * rBxn;
            }

            // --- Joint Motor Solver (Angular Constraint) ---
            if (joint.EnableMotor) {
                Real sumInvI = invIA + invIB;
                if (sumInvI > 0.0001f) {
                    Real w1_ang = (moveArray && moveArray->HasData(idA)) ? moveArray->GetData(idA).AngularVelocity : 0.0f;
                    Real w2_ang = (moveArray && moveArray->HasData(idB)) ? moveArray->GetData(idB).AngularVelocity : 0.0f;
                    Real currentAngVel = w2_ang - w1_ang;
                    Real targetAngVel = joint.MotorSpeed;
                    Real error = targetAngVel - currentAngVel;

                    Real impulse = error / sumInvI;
                    Real maxImp = joint.MaxMotorTorque * dt;
                    if (maxImp > 0.0f) {
                        impulse = std::max(-maxImp, std::min(impulse, maxImp));
                    }

                    if (!rbA.IsStatic && !rbA.FixedRotation) transA.Rotation -= impulse * invIA * dt;
                    if (!rbB.IsStatic && !rbB.FixedRotation) transB.Rotation += impulse * invIB * dt;
                }
            }
        };

        for (uint32_t c = 0; c < m_numJointColors; ++c) {
            const uint32_t begin = m_jointColorOffsets[c];
            const uint32_t end = m_jointColorOffsets[c + 1];
            const uint32_t count = end - begin;
            if (count == 0) continue;
            JobSystem::Get().ParallelFor(count, 256u, [&](uint32_t s, uint32_t e, uint32_t) {
                for (uint32_t idx = s; idx < e; ++idx) {
                    solveOneJoint(m_coloredJoints[begin + idx]);
                }
            });
        }
        const uint32_t jOverBegin = m_jointColorOffsets[MAX_GRAPH_COLORS];
        const uint32_t jOverEnd = m_jointColorOffsets[MAX_GRAPH_COLORS + 1];
        for (uint32_t idx = jOverBegin; idx < jOverEnd; ++idx) {
            solveOneJoint(m_coloredJoints[idx]);
        }
    }

    void PhysicsSystem::SolveRevoluteJoints(Real dt) {
        const auto& entities = m_entityManager->GetEntitiesWithComponent<RevoluteJointComponent>();
        if (entities.empty()) return;
        for (auto id : entities) {
            auto& joint = m_entityManager->GetComponent<RevoluteJointComponent>(id);
            if (!joint.IsActive) continue;

            EntityID idA = joint.EntityA;
            EntityID idB = joint.EntityB;

            if (!m_entityManager->HasComponent<TransformComponent>(idA) ||
                !m_entityManager->HasComponent<TransformComponent>(idB) ||
                !m_entityManager->HasComponent<RigidBodyComponent>(idA) ||
                !m_entityManager->HasComponent<RigidBodyComponent>(idB)) continue;

            auto& transA = m_entityManager->GetComponent<TransformComponent>(idA);
            auto& transB = m_entityManager->GetComponent<TransformComponent>(idB);

            auto& rbA = m_entityManager->GetComponent<RigidBodyComponent>(idA);
            auto& rbB = m_entityManager->GetComponent<RigidBodyComponent>(idB);

            Real invIA = rbA.FixedRotation ? 0.0f : rbA.InverseInertia;
            Real invIB = rbB.FixedRotation ? 0.0f : rbB.InverseInertia;
            Real invDt = (dt > 1e-6f) ? (1.0f / dt) : 0.0f;

            // 1. Angular Motor first (uses current substep derived angular velocity to prevent overspeed)
            if (joint.EnableMotor) {
                Real sumInvI = invIA + invIB;
                if (sumInvI > 0.0001f) {
                    Real w1_ang = 0.0f, w2_ang = 0.0f;
                    if (!rbA.IsStatic && m_entityManager->HasComponent<MovementComponent>(idA)) {
                        Real dA = transA.Rotation - m_entityManager->GetComponent<MovementComponent>(idA).PrevRotation;
                        dA = WrapAngle(dA);
                        w1_ang = dA * invDt;
                    }
                    if (!rbB.IsStatic && m_entityManager->HasComponent<MovementComponent>(idB)) {
                        Real dB = transB.Rotation - m_entityManager->GetComponent<MovementComponent>(idB).PrevRotation;
                        dB = WrapAngle(dB);
                        w2_ang = dB * invDt;
                    }
                    Real currentSpeed = w2_ang - w1_ang;
                    Real speedDelta = joint.MotorSpeed - currentSpeed;

                    Real impulse = speedDelta / sumInvI;
                    if (joint.MaxMotorTorque > 0.0f) {
                        Real maxImp = joint.MaxMotorTorque * dt;
                        impulse = std::max(-maxImp, std::min(impulse, maxImp));
                    }

                    if (!rbB.IsStatic && !rbB.FixedRotation) {
                        transB.Rotation += impulse * invIB * dt;
                    }
                    if (!rbA.IsStatic && !rbA.FixedRotation) {
                        transA.Rotation -= impulse * invIA * dt;
                    }
                }
            }

            // 2. Angular limits
            if (joint.LimitsEnabled) {
                Real diffAngle = transB.Rotation - transA.Rotation;
                diffAngle = WrapAngle(diffAngle);

                Real targetAngle = std::max(joint.LowerAngle, std::min(diffAngle, joint.UpperAngle));
                Real C_angle = diffAngle - targetAngle;

                if (std::abs(C_angle) > 0.001f) {
                    Real denominator = invIA + invIB;
                    if (denominator > 0.0001f) {
                        Real lambda = -C_angle / denominator;
                        if (!rbA.IsStatic && !rbA.FixedRotation) transA.Rotation -= lambda * invIA;
                        if (!rbB.IsStatic && !rbB.FixedRotation) transB.Rotation += lambda * invIB;
                    }
                }
            }

            // 3. Positional anchor constraint last (so motor/limit rotations never leave anchor drift)
            Vec2 rA = joint.LocalAnchorA.Rotate(transA.Rotation);
            Vec2 rB = joint.LocalAnchorB.Rotate(transB.Rotation);

            Vec2 pA = transA.Position + rA;
            Vec2 pB = transB.Position + rB;

            Vec2 C = pA - pB;
            Real dist = C.Magnitude();

            if (dist > 0.0001f) {
                Vec2 n = C * (1.0f / dist);
                Real w1 = rbA.InverseMass;
                Real w2 = rbB.InverseMass;
                Real rAxn = rA.x * n.y - rA.y * n.x;
                Real rBxn = rB.x * n.y - rB.y * n.x;
                Real denom = w1 + w2 + invIA * rAxn * rAxn + invIB * rBxn * rBxn + (joint.Compliance / (dt * dt));
                if (denom > 0.0001f) {
                    Real lambda = -dist / denom;
                    if (!rbA.IsStatic) {
                        transA.Position += n * (lambda * w1);
                        if (!rbA.FixedRotation) transA.Rotation += lambda * invIA * rAxn;
                    }
                    if (!rbB.IsStatic) {
                        transB.Position -= n * (lambda * w2);
                        if (!rbB.FixedRotation) transB.Rotation -= lambda * invIB * rBxn;
                    }
                }
            }
        }
    }

    void PhysicsSystem::SolvePrismaticJoints(Real dt) {
        const auto& entities = m_entityManager->GetEntitiesWithComponent<PrismaticJointComponent>();
        if (entities.empty()) return;
        for (auto id : entities) {
            auto& joint = m_entityManager->GetComponent<PrismaticJointComponent>(id);
            if (!joint.IsActive) continue;

            EntityID idA = joint.EntityA;
            EntityID idB = joint.EntityB;

            if (!m_entityManager->HasComponent<TransformComponent>(idA) ||
                !m_entityManager->HasComponent<TransformComponent>(idB) ||
                !m_entityManager->HasComponent<RigidBodyComponent>(idA) ||
                !m_entityManager->HasComponent<RigidBodyComponent>(idB)) continue;

            auto& transA = m_entityManager->GetComponent<TransformComponent>(idA);
            auto& transB = m_entityManager->GetComponent<TransformComponent>(idB);

            auto& rbA = m_entityManager->GetComponent<RigidBodyComponent>(idA);
            auto& rbB = m_entityManager->GetComponent<RigidBodyComponent>(idB);

            // Anchor points in world space
            Vec2 rA = joint.LocalAnchorA.Rotate(transA.Rotation);
            Vec2 rB = joint.LocalAnchorB.Rotate(transB.Rotation);

            Vec2 pA = transA.Position + rA;
            Vec2 pB = transB.Position + rB;
            Vec2 d = pB - pA;

            // Axis in world space (attached to Body A, normalized)
            Vec2 axisA = joint.LocalAxisA.Rotate(transA.Rotation).Normalized();
            if (axisA.MagnitudeSqr() < 1e-6f) continue;
            Vec2 perpA = {-axisA.y, axisA.x}; // Perpendicular constraint axis

            Real w1 = rbA.InverseMass;
            Real w2 = rbB.InverseMass;
            Real invIA = rbA.FixedRotation ? 0.0f : rbA.InverseInertia;
            Real invIB = rbB.FixedRotation ? 0.0f : rbB.InverseInertia;

            // 1. Position constraint along perpendicular axis (C_perp = perpA . d = 0)
            Real C_perp = perpA.Dot(d);
            Real rAxP = rA.x * perpA.y - rA.y * perpA.x;
            Real rBxP = rB.x * perpA.y - rB.y * perpA.x;
            Real w1_rot = invIA * rAxP * rAxP;
            Real w2_rot = invIB * rBxP * rBxP;

            Real denom_perp = w1 + w2 + w1_rot + w2_rot + (joint.Compliance / (dt * dt));
            if (denom_perp > 0.0001f) {
                Real lambda_perp = -C_perp / denom_perp;
                if (!rbA.IsStatic) {
                    transA.Position -= perpA * (lambda_perp * w1);
                    if (!rbA.FixedRotation) transA.Rotation -= lambda_perp * invIA * rAxP;
                }
                if (!rbB.IsStatic) {
                    transB.Position += perpA * (lambda_perp * w2);
                    if (!rbB.FixedRotation) transB.Rotation += lambda_perp * invIB * rBxP;
                }
            }

            // Refresh anchor positions after lateral correction
            rA = joint.LocalAnchorA.Rotate(transA.Rotation);
            rB = joint.LocalAnchorB.Rotate(transB.Rotation);
            pA = transA.Position + rA;
            pB = transB.Position + rB;
            d = pB - pA;

            // 2. Angle lock constraint
            Real C_angle = transB.Rotation - transA.Rotation;
            Real denom_ang = invIA + invIB;
            if (denom_ang > 0.0001f) {
                Real lambda_ang = -C_angle / denom_ang;
                if (!rbA.IsStatic && !rbA.FixedRotation) transA.Rotation -= lambda_ang * invIA;
                if (!rbB.IsStatic && !rbB.FixedRotation) transB.Rotation += lambda_ang * invIB;
            }

            // 3. Translation limits along sliding axis
            if (joint.LimitsEnabled) {
                Real translation = d.Dot(axisA);
                Real C_limit = 0.0f;
                if (translation < joint.MinTranslation) {
                    C_limit = translation - joint.MinTranslation;
                } else if (translation > joint.MaxTranslation) {
                    C_limit = translation - joint.MaxTranslation;
                }

                if (std::abs(C_limit) > 0.001f) {
                    Real denom_limit = w1 + w2;
                    if (denom_limit > 0.0001f) {
                        Real lambda_limit = -C_limit / denom_limit;
                        if (!rbA.IsStatic) transA.Position -= axisA * (lambda_limit * w1);
                        if (!rbB.IsStatic) transB.Position += axisA * (lambda_limit * w2);
                    }
                }
            }

            // 4. Linear motor along sliding axis (mass-weighted, MaxMotorForce-clamped, does not mutate joint.MotorSpeed)
            if (joint.EnableMotor) {
                Real sumW = w1 + w2;
                if (sumW > 0.0001f) {
                    Real v1 = 0.0f, v2 = 0.0f;
                    if (m_entityManager->HasComponent<MovementComponent>(idA)) {
                        v1 = m_entityManager->GetComponent<MovementComponent>(idA).Velocity.Dot(axisA);
                    }
                    if (m_entityManager->HasComponent<MovementComponent>(idB)) {
                        v2 = m_entityManager->GetComponent<MovementComponent>(idB).Velocity.Dot(axisA);
                    }
                    Real currentSpeed = v2 - v1;
                    Real speedDelta = joint.MotorSpeed - currentSpeed;

                    Real impulse = speedDelta / sumW;
                    if (joint.MaxMotorForce > 0.0f) {
                        Real maxImp = joint.MaxMotorForce * dt;
                        impulse = std::max(-maxImp, std::min(impulse, maxImp));
                    }

                    if (!rbB.IsStatic) transB.Position += axisA * (impulse * w2 * dt);
                    if (!rbA.IsStatic) transA.Position -= axisA * (impulse * w1 * dt);
                }
            }
        }
    }

    void PhysicsSystem::SolveGearJoints(Real dt) {
        const auto& entities = m_entityManager->GetEntitiesWithComponent<GearJointComponent>();
        if (entities.empty()) return;
        for (auto id : entities) {
            auto& joint = m_entityManager->GetComponent<GearJointComponent>(id);
            if (!joint.IsActive) continue;

            EntityID idA = joint.EntityA;
            EntityID idB = joint.EntityB;

            if (!m_entityManager->HasComponent<TransformComponent>(idA) ||
                !m_entityManager->HasComponent<TransformComponent>(idB) ||
                !m_entityManager->HasComponent<RigidBodyComponent>(idA) ||
                !m_entityManager->HasComponent<RigidBodyComponent>(idB)) continue;

            auto& transA = m_entityManager->GetComponent<TransformComponent>(idA);
            auto& transB = m_entityManager->GetComponent<TransformComponent>(idB);

            auto& rbA = m_entityManager->GetComponent<RigidBodyComponent>(idA);
            auto& rbB = m_entityManager->GetComponent<RigidBodyComponent>(idB);

            // C_gear = thetaA + ratio * thetaB
            Real thetaA = transA.Rotation;
            Real thetaB = transB.Rotation;
            Real ratio = joint.GearRatio;

            Real C = thetaA + ratio * thetaB;

            Real w1_rot = rbA.FixedRotation ? 0.0f : rbA.InverseInertia;
            Real w2_rot = rbB.FixedRotation ? 0.0f : rbB.InverseInertia;

            Real denominator = w1_rot + ratio * ratio * w2_rot + (joint.Compliance / (dt * dt));
            if (denominator > 0.0001f) {
                Real lambda = -C / denominator;
                if (!rbA.IsStatic && !rbA.FixedRotation) transA.Rotation += lambda * w1_rot;
                if (!rbB.IsStatic && !rbB.FixedRotation) transB.Rotation += lambda * ratio * w2_rot;
            }
        }
    }

    void PhysicsSystem::SolvePulleyJoints(Real dt) {
        const auto& entities = m_entityManager->GetEntitiesWithComponent<PulleyJointComponent>();
        if (entities.empty()) return;
        for (auto id : entities) {
            auto& joint = m_entityManager->GetComponent<PulleyJointComponent>(id);
            if (!joint.IsActive) continue;

            EntityID idA = joint.EntityA;
            EntityID idB = joint.EntityB;

            if (!m_entityManager->HasComponent<TransformComponent>(idA) ||
                !m_entityManager->HasComponent<TransformComponent>(idB)) continue;

            auto& transA = m_entityManager->GetComponent<TransformComponent>(idA);
            auto& transB = m_entityManager->GetComponent<TransformComponent>(idB);

            auto& rbA = m_entityManager->GetComponent<RigidBodyComponent>(idA);
            auto& rbB = m_entityManager->GetComponent<RigidBodyComponent>(idB);

            Vec2 pA = transA.Position + joint.LocalAnchorA.Rotate(transA.Rotation);
            Vec2 pB = transB.Position + joint.LocalAnchorB.Rotate(transB.Rotation);

            Vec2 dirA = pA - joint.GroundAnchorA;
            Vec2 dirB = pB - joint.GroundAnchorB;

            Real lenA = dirA.Magnitude();
            Real lenB = dirB.Magnitude();

            if (lenA < 0.001f || lenB < 0.001f) continue;

            Vec2 nA = dirA / lenA;
            Vec2 nB = dirB / lenB;

            // C = lenA + ratio * lenB - totalLength
            Real C = lenA + joint.Ratio * lenB - joint.TotalLength;

            Real w1 = rbA.InverseMass;
            Real w2 = rbB.InverseMass;

            Vec2 rA = pA - transA.Position;
            Vec2 rB = pB - transB.Position;

            Real rAxn = rA.x * nA.y - rA.y * nA.x;
            Real rBxn = rB.x * nB.y - rB.y * nB.x;

            Real w1_rot = rbA.InverseInertia * rAxn * rAxn;
            Real w2_rot = rbB.InverseInertia * rBxn * rBxn;

            Real denominator = w1 + w1_rot + joint.Ratio * joint.Ratio * (w2 + w2_rot) + (joint.Compliance / (dt * dt));
            if (denominator > 0.0001f) {
                Real lambda = -C / denominator;
                if (!rbA.IsStatic) {
                    transA.Position += nA * (lambda * w1);
                    if (!rbA.FixedRotation) transA.Rotation += lambda * rbA.InverseInertia * rAxn;
                }
                if (!rbB.IsStatic) {
                    transB.Position += nB * (lambda * joint.Ratio * w2);
                    if (!rbB.FixedRotation) transB.Rotation += lambda * joint.Ratio * rbB.InverseInertia * rBxn;
                }
            }
        }
    }

    /// XPBD velocity derivation: recomputes velocity/angular velocity from the
    /// position delta applied during Integrate + SolveConstraints, so subsequent
    /// impulse resolution acts on the corrected motion rather than the raw prediction.
    void PhysicsSystem::DeriveVelocities(Real dt) {
        const auto& entities = m_entityManager->GetEntitiesWithComponent<RigidBodyComponent>();
        const uint32_t n = static_cast<uint32_t>(entities.size());
        if (n == 0) return;

        auto* rbArray = m_entityManager->GetComponentArrayFast<RigidBodyComponent>();
        auto* transArray = m_entityManager->GetComponentArrayFast<TransformComponent>();
        auto* moveArray = m_entityManager->GetComponentArrayFast<MovementComponent>();
        if (!rbArray || !transArray || !moveArray) return;

        const Real invDt = 1.0f / dt;
        const Real maxVel = 60000.0f; // Anti-NaN safety ceiling without clamping high-speed CCD bullets
        const Real maxAngVel = 50.0f;

        JobSystem::Get().ParallelFor(n, 512u, [&](uint32_t start, uint32_t end, uint32_t) {
#if defined(VELOX_USE_AVX2)
            const __m256 vInvDt = _mm256_set1_ps(invDt);
            const __m256 vDt = _mm256_set1_ps(dt);
            const __m256 vOne = _mm256_set1_ps(1.0f);
            const __m256 vMaxVel = _mm256_set1_ps(maxVel);
            const __m256 vMaxVelSq = _mm256_set1_ps(maxVel * maxVel);
#endif

            alignas(32) float px[8], py[8], ppx[8], ppy[8], damp[8], vx[8], vy[8];
            EntityID batchIds[8];
            int lane = 0;

            auto flushBatch = [&]() {
                if (lane == 0) return;
#if defined(VELOX_USE_AVX2)
                if (lane == 8) {
                    __m256 dvx = _mm256_mul_ps(_mm256_sub_ps(_mm256_load_ps(px), _mm256_load_ps(ppx)), vInvDt);
                    __m256 dvy = _mm256_mul_ps(_mm256_sub_ps(_mm256_load_ps(py), _mm256_load_ps(ppy)), vInvDt);
                    __m256 magSq = _mm256_add_ps(_mm256_mul_ps(dvx, dvx), _mm256_mul_ps(dvy, dvy));
                    __m256 overMask = _mm256_cmp_ps(magSq, vMaxVelSq, _CMP_GT_OQ);
                    if (_mm256_movemask_ps(overMask) != 0) {
                        __m256 scale = _mm256_div_ps(vMaxVel, _mm256_sqrt_ps(magSq));
                        dvx = _mm256_blendv_ps(dvx, _mm256_mul_ps(dvx, scale), overMask);
                        dvy = _mm256_blendv_ps(dvy, _mm256_mul_ps(dvy, scale), overMask);
                    }
                    __m256 dampFactor = _mm256_div_ps(vOne, _mm256_add_ps(vOne, _mm256_mul_ps(_mm256_load_ps(damp), vDt)));
                    _mm256_store_ps(vx, _mm256_mul_ps(dvx, dampFactor));
                    _mm256_store_ps(vy, _mm256_mul_ps(dvy, dampFactor));
                } else {
                    for (int k = 0; k < lane; ++k) {
                        float dvx = (px[k] - ppx[k]) * invDt;
                        float dvy = (py[k] - ppy[k]) * invDt;
                        float magSq = dvx * dvx + dvy * dvy;
                        if (magSq > maxVel * maxVel) {
                            float s = maxVel / std::sqrt(magSq);
                            dvx *= s; dvy *= s;
                        }
                        float df = 1.0f / (1.0f + damp[k] * dt);
                        vx[k] = dvx * df;
                        vy[k] = dvy * df;
                    }
                }
#else
                for (int k = 0; k < lane; ++k) {
                    float dvx = (px[k] - ppx[k]) * invDt;
                    float dvy = (py[k] - ppy[k]) * invDt;
                    float magSq = dvx * dvx + dvy * dvy;
                    if (magSq > maxVel * maxVel) {
                        float s = maxVel / std::sqrt(magSq);
                        dvx *= s; dvy *= s;
                    }
                    float df = 1.0f / (1.0f + damp[k] * dt);
                    vx[k] = dvx * df;
                    vy[k] = dvy * df;
                }
#endif
                for (int k = 0; k < lane; ++k) {
                    auto& mv = moveArray->GetData(batchIds[k]);
                    mv.Velocity.x = vx[k];
                    mv.Velocity.y = vy[k];
                }
                lane = 0;
            };

            for (uint32_t i = start; i < end; ++i) {
                EntityID id = entities[i];
                if (!transArray->HasData(id) || !moveArray->HasData(id)) continue;

                auto& rb = rbArray->GetData(id);
                if (rb.IsStatic || rb.IsSleeping) continue;

                auto& trans = transArray->GetData(id);
                auto& move = moveArray->GetData(id);

                if (rb.FixedRotation) {
                    trans.Rotation = move.PrevRotation;
                    move.AngularVelocity = 0.0f;
                } else {
                    Real dTheta = trans.Rotation - move.PrevRotation;
                    dTheta = WrapAngle(dTheta);
                    Real derivedAngVel = std::max(-maxAngVel, std::min(dTheta * invDt, maxAngVel));
                    move.AngularVelocity = derivedAngVel * (1.0f / (1.0f + move.AngularDamping * dt));
                }

                batchIds[lane] = id;
                px[lane] = trans.Position.x;
                py[lane] = trans.Position.y;
                ppx[lane] = move.PrevPosition.x;
                ppy[lane] = move.PrevPosition.y;
                damp[lane] = move.LinearDamping;

                if (++lane == 8) flushBatch();
            }
            flushBatch();
        });
    }

    /// Impulse-based velocity resolution: applies restitution along each contact
    /// normal (gated on the pre-step approach velocity) and Coulomb friction along
    /// the tangent, per contact point in m_contacts (parallelized by conflict-free color).
    void PhysicsSystem::ResolveVelocities(Real dt) {
        if (m_contacts.IsEmpty()) return;

        auto* colArray = m_entityManager->GetComponentArrayFast<ColliderComponent>();
        auto* rbArray = m_entityManager->GetComponentArrayFast<RigidBodyComponent>();
        auto* transArray = m_entityManager->GetComponentArrayFast<TransformComponent>();
        auto* moveArray = m_entityManager->GetComponentArrayFast<MovementComponent>();
        auto* matArray = m_entityManager->GetComponentArrayFast<PhysicalMaterialComponent>();
        if (!rbArray || !transArray) return;

        auto resolveOneContact = [&](size_t ci) {
            const auto& contact = m_contacts[ci];
            EntityID idA = contact.idA;
            EntityID idB = contact.idB;

            if (colArray) {
                if (colArray->HasData(idA) && colArray->GetData(idA).IsSensor) return;
                if (colArray->HasData(idB) && colArray->GetData(idB).IsSensor) return;
            }

            auto& rbA = rbArray->GetData(idA);
            auto& transA = transArray->GetData(idA);
            auto& rbB = rbArray->GetData(idB);
            auto& transB = transArray->GetData(idB);

            if ((rbA.IsStatic || rbA.IsSleeping) && (rbB.IsStatic || rbB.IsSleeping)) return;

            bool hasMoveA = moveArray && moveArray->HasData(idA);
            bool hasMoveB = moveArray && moveArray->HasData(idB);
            if (!hasMoveA && !hasMoveB) return;

            MovementComponent* moveA = hasMoveA ? &moveArray->GetData(idA) : nullptr;
            MovementComponent* moveB = hasMoveB ? &moveArray->GetData(idB) : nullptr;

            Real w1 = rbA.InverseMass;
            Real w2 = rbB.InverseMass;
            Real invIA = rbA.FixedRotation ? 0.0f : rbA.InverseInertia;
            Real invIB = rbB.FixedRotation ? 0.0f : rbB.InverseInertia;

            static constexpr PhysicalMaterialComponent kDefaultMaterial{};
            const auto& matA = (matArray && matArray->HasData(idA)) ? matArray->GetData(idA) : kDefaultMaterial;
            const auto& matB = (matArray && matArray->HasData(idB)) ? matArray->GetData(idB) : kDefaultMaterial;
            Real e = std::min(matA.Restitution, matB.Restitution);
            Real staticFriction = std::sqrt(matA.StaticFriction * matB.StaticFriction);
            Real dynamicFriction = std::sqrt(matA.DynamicFriction * matB.DynamicFriction);

            Real numPts = (Real)contact.contactCount;
            if (numPts == 0) return;

            // Exact XPBD normal impulse derived from positional Lagrange multiplier: J_n = lambda / dt
            Real xpbdNormalImpulse = (dt > 1e-6f) ? (std::abs(contact.normalLambda) / (dt * numPts)) : 0.0f;

            for (uint8_t pi = 0; pi < contact.contactCount; ++pi) {
                const auto& pt = contact.contactPoints[pi];
                Vec2 rA = pt - transA.Position;
                Vec2 rB = pt - transB.Position;

                Vec2 linVelA = moveA ? moveA->Velocity : Vec2::Zero();
                Real angVelA = moveA ? moveA->AngularVelocity : 0.0f;
                Vec2 linVelB = moveB ? moveB->Velocity : Vec2::Zero();
                Real angVelB = moveB ? moveB->AngularVelocity : 0.0f;

                Vec2 prevLinA = moveA ? moveA->PrevVelocity : Vec2::Zero();
                Real prevAngA = moveA ? moveA->PrevAngularVelocity : 0.0f;
                Vec2 prevLinB = moveB ? moveB->PrevVelocity : Vec2::Zero();
                Real prevAngB = moveB ? moveB->PrevAngularVelocity : 0.0f;

                Real rAxn = rA.x * contact.normal.y - rA.y * contact.normal.x;
                Real rBxn = rB.x * contact.normal.y - rB.y * contact.normal.x;
                Real denomNormal = w1 + w2 + invIA * rAxn * rAxn + invIB * rBxn * rBxn;

                // Pre-step incoming approach velocity (before positional XPBD correction)
                Vec2 vA_in = prevLinA + Vec2(-prevAngA * rA.y, prevAngA * rA.x);
                Vec2 vB_in = prevLinB + Vec2(-prevAngB * rB.y, prevAngB * rB.x);
                Real vn_in = (vA_in - vB_in).Dot(contact.normal);

                // Current derived separating velocity
                Vec2 vA_cur = linVelA + Vec2(-angVelA * rA.y, angVelA * rA.x);
                Vec2 vB_cur = linVelB + Vec2(-angVelB * rB.y, angVelB * rB.x);
                Real vn_cur = (vA_cur - vB_cur).Dot(contact.normal);

                // Resting contact threshold: only zero out restitution for low-speed impacts when e < 0.95
                Real effectiveRestitution = (e >= 0.95f) ? e : ((vn_in > -25.0f) ? 0.0f : e);
                Real restitutionThreshold = (e >= 0.95f) ? -0.1f : -25.0f;
                Real jn = 0.0f;

                if (vn_in < restitutionThreshold && effectiveRestitution > 0.0f) {
                    Real targetVn = -effectiveRestitution * vn_in;
                    Real deltaVn = targetVn - vn_cur;
                    if (deltaVn > 0.0f && denomNormal > 0.0001f) {
                        jn = deltaVn / (denomNormal * numPts);
                        Vec2 normalImpulse = contact.normal * jn;
                        if (!rbA.IsStatic && moveA) {
                            moveA->Velocity += normalImpulse * w1;
                            if (!rbA.FixedRotation) moveA->AngularVelocity += invIA * (rA.x * normalImpulse.y - rA.y * normalImpulse.x);
                        }
                        if (!rbB.IsStatic && moveB) {
                            moveB->Velocity -= normalImpulse * w2;
                            if (!rbB.FixedRotation) moveB->AngularVelocity -= invIB * (rB.x * normalImpulse.y - rB.y * normalImpulse.x);
                        }
                    }
                }

                linVelA = moveA ? moveA->Velocity : Vec2::Zero();
                angVelA = moveA ? moveA->AngularVelocity : 0.0f;
                linVelB = moveB ? moveB->Velocity : Vec2::Zero();
                angVelB = moveB ? moveB->AngularVelocity : 0.0f;

                Vec2 vA = linVelA + Vec2(-angVelA * rA.y, angVelA * rA.x);
                Vec2 vB = linVelB + Vec2(-angVelB * rB.y, angVelB * rB.x);
                Vec2 relVel = vA - vB;

                Vec2 tangent = relVel - contact.normal * relVel.Dot(contact.normal);
                Real tangentLen = tangent.Magnitude();
                if (tangentLen > 0.0001f) {
                    tangent = tangent / tangentLen;
                    Real vt = relVel.Dot(tangent);

                    Real rAxt = rA.x * tangent.y - rA.y * tangent.x;
                    Real rBxt = rB.x * tangent.y - rB.y * tangent.x;
                    Real denomTangent = w1 + w2 + invIA * rAxt * rAxt + invIB * rBxt * rBxt;

                    if (denomTangent > 0.0001f) {
                        Real jt = -vt / (denomTangent * numPts);
                        Real normalImpulseMag = std::max(jn, xpbdNormalImpulse);
                        Real maxFriction = staticFriction * normalImpulseMag;
                        if (std::abs(jt) > maxFriction) {
                            jt = (jt > 0.0f ? 1.0f : -1.0f) * dynamicFriction * normalImpulseMag;
                        }

                        Vec2 frictionImpulse = tangent * jt;
                        if (!rbA.IsStatic && moveA) {
                            moveA->Velocity += frictionImpulse * w1;
                            if (!rbA.FixedRotation) {
                                moveA->AngularVelocity += invIA * (rA.x * frictionImpulse.y - rA.y * frictionImpulse.x);
                            }
                        }
                        if (!rbB.IsStatic && moveB) {
                            moveB->Velocity -= frictionImpulse * w2;
                            if (!rbB.FixedRotation) {
                                moveB->AngularVelocity -= invIB * (rB.x * frictionImpulse.y - rB.y * frictionImpulse.x);
                            }
                        }
                    }
                }
            }
        };

        // 1. Pre-colored soft-body contacts (if any) run serially
        const uint32_t preEnd = (m_numActiveColors > 0) ? m_contactColorOffsets[0] : m_contactColorOffsets[0];
        for (uint32_t ci = 0; ci < preEnd; ++ci) {
            resolveOneContact(ci);
        }

        // 2. Conflict-free graph-colored contacts run in parallel via Velox::JobSystem
        for (uint32_t c = 0; c < m_numActiveColors; ++c) {
            const uint32_t begin = m_contactColorOffsets[c];
            const uint32_t end = m_contactColorOffsets[c + 1];
            const uint32_t count = end - begin;
            if (count == 0) continue;
            JobSystem::Get().ParallelFor(count, 128u, [&](uint32_t s, uint32_t e, uint32_t) {
                for (uint32_t idx = s; idx < e; ++idx) {
                    resolveOneContact(begin + idx);
                }
            });
        }

        // 3. Overflow serial bucket
        const uint32_t overBegin = m_contactColorOffsets[m_numActiveColors];
        const uint32_t overEnd = static_cast<uint32_t>(m_contacts.Size());
        for (uint32_t ci = overBegin; ci < overEnd; ++ci) {
            resolveOneContact(ci);
        }
    }

    /// Transforms a Box or Polygon collider's local-space vertices into world space
    /// (honoring CenterOffset), or copies world-space Chain vertices directly. Zero heap allocation.
    static void GetPolygonWorldVertices(const TransformComponent& trans, const ColliderComponent& col, FixedArray<Vec2, 64>& outVertices) {
        outVertices.Clear();
        if (col.Type == ColliderType::Chain) {
            for (const auto& worldPt : col.Vertices) {
                if (outVertices.IsFull()) break;
                outVertices.PushBack(worldPt);
            }
            return;
        }

        Vec2 center = trans.Position + col.CenterOffset;
        Real rot = trans.Rotation;
        Real cosRot = std::cos(rot);
        Real sinRot = std::sin(rot);
        
        if (col.Type == ColliderType::Polygon) {
            for (const auto& localPt : col.Vertices) {
                if (outVertices.IsFull()) break;
                Real rx = localPt.x * cosRot - localPt.y * sinRot;
                Real ry = localPt.x * sinRot + localPt.y * cosRot;
                outVertices.PushBack({center.x + rx, center.y + ry});
            }
        } else if (col.Type == ColliderType::Box) {
            Vec2 half = col.Data.BoxHalfExtents;
            Vec2 localCorners[4] = {
                {half.x, half.y}, {-half.x, half.y}, {-half.x, -half.y}, {half.x, -half.y}
            };
            for (const auto& localPt : localCorners) {
                Real rx = localPt.x * cosRot - localPt.y * sinRot;
                Real ry = localPt.x * sinRot + localPt.y * cosRot;
                outVertices.PushBack({center.x + rx, center.y + ry});
            }
        }
    }

    /// Ray vs line-segment intersection. Returns true and fills `t` (ray parameter) and
    /// `hitNormal` (facing against the ray) if the ray crosses the segment.
    static bool RaySegmentIntersect(const Vec2& rayStart, const Vec2& rayDir, const Vec2& segStart, const Vec2& segEnd, Real& t, Vec2& hitNormal) {
        Vec2 v1 = rayStart - segStart;
        Vec2 v2 = segEnd - segStart;
        Vec2 v3 = {-rayDir.y, rayDir.x};

        Real dot = v2.Dot(v3);
        if (std::abs(dot) < 0.000001f) return false;

        Real t1 = (v2.x * v1.y - v2.y * v1.x) / dot;
        Real t2 = v1.Dot(v3) / dot;

        if (t1 >= 0.0f && t2 >= 0.0f && t2 <= 1.0f) {
            t = t1;
            Vec2 edge = segEnd - segStart;
            hitNormal = Vec2(-edge.y, edge.x).Normalized();
            if (hitNormal.Dot(rayDir) > 0.0f) {
                hitNormal = hitNormal * -1.0f;
            }
            return true;
        }
        return false;
    }

    /// Ray vs circle intersection via the quadratic formula. Returns true and fills
    /// `t` (ray parameter) and `hitNormal` if the ray enters the circle at t >= 0.
    static bool RayCircleIntersect(const Vec2& rayStart, const Vec2& rayDir, const Vec2& center, Real radius, Real& t, Vec2& hitNormal) {
        Vec2 f = rayStart - center;
        Real a = rayDir.Dot(rayDir);
        Real b = 2.0f * f.Dot(rayDir);
        Real c = f.Dot(f) - radius * radius;

        Real discriminant = b * b - 4 * a * c;
        if (discriminant >= 0) {
            discriminant = std::sqrt(discriminant);
            Real t1 = (-b - discriminant) / (2.0f * a);
            Real t2 = (-b + discriminant) / (2.0f * a);

            if (t1 >= 0) {
                t = t1;
                Vec2 hitPt = rayStart + rayDir * t;
                hitNormal = (hitPt - center).Normalized();
                return true;
            }
            if (t2 >= 0) {
                t = t2;
                Vec2 hitPt = rayStart + rayDir * t;
                hitNormal = (hitPt - center).Normalized();
                return true;
            }
        }
        return false;
    }

    /// Casts a ray against colliders (Circle, Box, Polygon, Chain) accelerated by
    /// Compact CSR FlatSpatialHash 2D Amanatides-Woo DDA grid traversal (no brute-force O(N) scan).
    bool PhysicsSystem::Raycast(const Vec2& start, const Vec2& direction, Real maxDistance, Vec2& hitPoint, Vec2& hitNormal, Real& fraction, EntityID& hitEntity) {
        if (!IsFiniteFloat(maxDistance) || maxDistance <= 0.0f) return false;
        Real dirLen = direction.Magnitude();
        if (dirLen < 1e-6f) return false;
        Vec2 rayDir = direction * (1.0f / dirLen);

        auto* colArray = m_entityManager->GetComponentArrayFast<ColliderComponent>();
        auto* transArray = m_entityManager->GetComponentArrayFast<TransformComponent>();
        if (!colArray || !transArray || colArray->GetDenseEntities().empty()) return false;

        // Ensure spatial hash is populated if Raycast is called before Step() or after entity additions
        if (!m_spatialHash.IsBuilt() || m_broadphaseAABBs.Size() != colArray->GetDenseEntities().size()) {
            PopulateSpatialHash();
        }

        const size_t maxId = m_entityManager->GetMaxEntityID();
        if (m_queryStamps.Size() < maxId) {
            m_queryStamps.Resize(maxId);
        }
        uint32_t token = ++m_queryToken;
        if (token == 0) {
            std::memset(m_queryStamps.Data(), 0, m_queryStamps.Size() * sizeof(uint32_t));
            token = ++m_queryToken;
        }

        Real minT = maxDistance;
        bool hitFound = false;
        EntityID bestEntity = INVALID_ENTITY;
        Vec2 bestNormal = {0.0f, 0.0f};
        FixedArray<Vec2, 64> worldVerts;

        m_spatialHash.Raycast(start, rayDir, maxDistance, [&](uint32_t userData, Real currentMax) -> Real {
            EntityID id = userData;
            if (id >= m_queryStamps.Size() || m_queryStamps[id] == token) return currentMax;
            m_queryStamps[id] = token;

            if (!colArray->HasData(id) || !transArray->HasData(id)) return currentMax;
            const auto& col = colArray->GetData(id);
            const auto& trans = transArray->GetData(id);

            if (col.Type == ColliderType::Circle) {
                Real t = 0.0f;
                Vec2 norm;
                if (RayCircleIntersect(start, rayDir, trans.Position + col.CenterOffset, col.Data.Radius, t, norm)) {
                    if (t < minT) {
                        minT = t;
                        bestEntity = id;
                        bestNormal = norm;
                        hitFound = true;
                    }
                }
            } else if (col.Type == ColliderType::Box || col.Type == ColliderType::Polygon) {
                GetPolygonWorldVertices(trans, col, worldVerts);
                if (worldVerts.Size() >= 3) {
                    for (size_t i = 0; i < worldVerts.Size(); ++i) {
                        Vec2 p1 = worldVerts[i];
                        Vec2 p2 = worldVerts[(i + 1) % worldVerts.Size()];
                        Real t = 0.0f;
                        Vec2 norm;
                        if (RaySegmentIntersect(start, rayDir, p1, p2, t, norm)) {
                            if (t < minT) {
                                minT = t;
                                bestEntity = id;
                                bestNormal = norm;
                                hitFound = true;
                            }
                        }
                    }
                }
            } else if (col.Type == ColliderType::Chain) {
                if (col.Vertices.size() >= 2) {
                    for (size_t i = 0; i + 1 < col.Vertices.size(); ++i) {
                        Vec2 p1 = col.Vertices[i];
                        Vec2 p2 = col.Vertices[i + 1];
                        Real t = 0.0f;
                        Vec2 norm;
                        if (RaySegmentIntersect(start, rayDir, p1, p2, t, norm)) {
                            if (t < minT) {
                                minT = t;
                                bestEntity = id;
                                bestNormal = norm;
                                hitFound = true;
                            }
                        }
                    }
                }
            }
            return minT;
        });

        if (hitFound) {
            fraction = minT / maxDistance;
            hitPoint = start + rayDir * minT;
            hitNormal = bestNormal;
            hitEntity = bestEntity;
            return true;
        }
        return false;
    }

    void PhysicsSystem::SolveSoftBodies(Real dt) {
        const auto& entities = m_entityManager->GetEntitiesWithComponent<SoftBodyComponent>();
        if (entities.empty()) return;
        for (auto id : entities) {
            auto& softBody = m_entityManager->GetComponent<SoftBodyComponent>(id);
            if (softBody.Nodes.empty()) continue;

            // Wake up nodes if any is awake
            bool anyAwake = false;
            for (auto node : softBody.Nodes) {
                if (m_entityManager->HasComponent<RigidBodyComponent>(node)) {
                    if (!m_entityManager->GetComponent<RigidBodyComponent>(node).IsSleeping) {
                        anyAwake = true;
                        break;
                    }
                }
            }
            if (anyAwake) {
                for (auto node : softBody.Nodes) {
                    if (m_entityManager->HasComponent<RigidBodyComponent>(node)) {
                        auto& rb = m_entityManager->GetComponent<RigidBodyComponent>(node);
                        rb.IsSleeping = false;
                        rb.SleepTimer = 0.0f;
                    }
                }
            }

            if (softBody.Type == SoftBodyType::Blob) {
                SolveSoftBodyArea(id, softBody, dt);
            } else if (softBody.Type == SoftBodyType::ShapeMatched) {
                SolveSoftBodyShapeMatch(id, softBody, dt);
            }

            // Project soft body nodes against static obstacles after volume/shape restoration
            ProjectSoftBodyAgainstStaticObstacles(id, softBody);
        }

        // Edge-segment continuous envelope collision to prevent rigid bodies penetrating cushion interior
        SolveSoftBodyEdgeCollisions(dt);
    }

    void PhysicsSystem::ProjectSoftBodyAgainstStaticObstacles(EntityID id, SoftBodyComponent& softBody) {
        (void)id;
        auto* rbArray = m_entityManager->GetComponentArrayFast<RigidBodyComponent>();
        auto* colArray = m_entityManager->GetComponentArrayFast<ColliderComponent>();
        auto* transArray = m_entityManager->GetComponentArrayFast<TransformComponent>();
        if (!rbArray || !colArray || !transArray) return;

        const auto& colliderEntities = colArray->GetDenseEntities();
        FixedArray<Vec2, 64> polyVerts;

        for (EntityID nodeId : softBody.Nodes) {
            if (!transArray->HasData(nodeId) || !colArray->HasData(nodeId)) continue;
            auto& nodeTrans = transArray->GetData(nodeId);
            auto& nodeCol = colArray->GetData(nodeId);
            if (nodeCol.IsSensor) continue;
            Real nodeR = nodeCol.Data.Radius;

            for (EntityID obsId : colliderEntities) {
                if (!rbArray->HasData(obsId) || !rbArray->GetData(obsId).IsStatic) continue;
                if (!transArray->HasData(obsId)) continue;

                const auto& obsCol = colArray->GetData(obsId);
                if (obsCol.IsSensor) continue;
                const auto& obsTrans = transArray->GetData(obsId);
                Vec2 nodePos = nodeTrans.Position + nodeCol.CenterOffset;

                if (obsCol.Type == ColliderType::Box) {
                    Vec2 boxHalf = obsCol.Data.BoxHalfExtents;
                    Vec2 boxCenter = obsTrans.Position + obsCol.CenterOffset;
                    Vec2 relPos = nodePos - boxCenter;
                    Vec2 localPos = relPos.Rotate(-obsTrans.Rotation);

                    Vec2 clampedLocal = localPos;
                    clampedLocal.x = std::max(-boxHalf.x, std::min(clampedLocal.x, boxHalf.x));
                    clampedLocal.y = std::max(-boxHalf.y, std::min(clampedLocal.y, boxHalf.y));

                    Vec2 closestWorld = boxCenter + clampedLocal.Rotate(obsTrans.Rotation);
                    Vec2 n = nodePos - closestWorld;
                    Real distSqr = n.MagnitudeSqr();

                    if (distSqr < nodeR * nodeR && distSqr > 1e-8f) {
                        Real dist = std::sqrt(distSqr);
                        n = n * (1.0f / dist);
                        nodeTrans.Position += n * (nodeR - dist);
                    } else if (distSqr <= 1e-8f) {
                        Real dx = boxHalf.x - std::abs(localPos.x);
                        Real dy = boxHalf.y - std::abs(localPos.y);
                        Vec2 outLocal = localPos;
                        if (dx < dy) {
                            outLocal.x = (localPos.x >= 0.0f) ? (boxHalf.x + nodeR + 0.1f) : (-boxHalf.x - nodeR - 0.1f);
                        } else {
                            outLocal.y = (localPos.y >= 0.0f) ? (boxHalf.y + nodeR + 0.1f) : (-boxHalf.y - nodeR - 0.1f);
                        }
                        nodeTrans.Position = (boxCenter + outLocal.Rotate(obsTrans.Rotation)) - nodeCol.CenterOffset;
                    }
                } else if (obsCol.Type == ColliderType::Circle) {
                    Vec2 obsCenter = obsTrans.Position + obsCol.CenterOffset;
                    Vec2 diff = nodePos - obsCenter;
                    Real rSum = nodeR + obsCol.Data.Radius;
                    Real distSqr = diff.MagnitudeSqr();
                    if (distSqr < rSum * rSum && distSqr > 1e-8f) {
                        Real dist = std::sqrt(distSqr);
                        nodeTrans.Position += (diff * (1.0f / dist)) * (rSum - dist);
                    }
                } else if (obsCol.Type == ColliderType::Chain) {
                    for (size_t si = 0; si + 1 < obsCol.Vertices.size(); ++si) {
                        Vec2 segA = obsCol.Vertices[si];
                        Vec2 segB = obsCol.Vertices[si + 1];
                        Vec2 edge = segB - segA;
                        Real len = edge.Magnitude();
                        if (len < 1e-4f) continue;
                        Vec2 dir = edge * (1.0f / len);
                        Real t = std::max(0.0f, std::min(len, (nodePos - segA).Dot(dir)));
                        Vec2 closest = segA + dir * t;
                        Vec2 diff = nodePos - closest;
                        Real distSqr = diff.MagnitudeSqr();
                        if (distSqr < nodeR * nodeR && distSqr > 1e-8f) {
                            Real dist = std::sqrt(distSqr);
                            nodeTrans.Position += (diff * (1.0f / dist)) * (nodeR - dist);
                            nodePos = nodeTrans.Position + nodeCol.CenterOffset;
                        }
                    }
                } else if (obsCol.Type == ColliderType::Polygon) {
                    GetPolygonWorldVertices(obsTrans, obsCol, polyVerts);
                    if (polyVerts.Size() < 3) continue;
                    Real minOverlap = 1e30f;
                    Vec2 bestAxis = {0.0f, -1.0f};
                    bool separated = false;
                    for (size_t pi = 0; pi < polyVerts.Size(); ++pi) {
                        Vec2 edge = polyVerts[(pi + 1) % polyVerts.Size()] - polyVerts[pi];
                        Real len = edge.Magnitude();
                        if (len < 1e-6f) continue;
                        Vec2 axis(-edge.y / len, edge.x / len);
                        Real cProj = axis.Dot(nodePos);
                        Real minP = axis.Dot(polyVerts[0]), maxP = minP;
                        for (size_t k = 1; k < polyVerts.Size(); ++k) {
                            Real p = axis.Dot(polyVerts[k]);
                            if (p < minP) minP = p;
                            if (p > maxP) maxP = p;
                        }
                        Real overlap = std::min(cProj + nodeR, maxP) - std::max(cProj - nodeR, minP);
                        if (overlap <= 0.0f) { separated = true; break; }
                        if (overlap < minOverlap) { minOverlap = overlap; bestAxis = axis; }
                    }
                    if (!separated) {
                        Vec2 obsCenter = obsTrans.Position + obsCol.CenterOffset;
                        if (bestAxis.Dot(nodePos - obsCenter) < 0.0f) bestAxis = bestAxis * -1.0f;
                        nodeTrans.Position += bestAxis * minOverlap;
                    }
                }
            }
        }
    }

    void PhysicsSystem::SolveSoftBodyEdgeCollisions(Real dt) {
        (void)dt;
        const auto& sbEntities = m_entityManager->GetEntitiesWithComponent<SoftBodyComponent>();
        if (sbEntities.empty()) return;

        auto* rbArray = m_entityManager->GetComponentArrayFast<RigidBodyComponent>();
        auto* colArray = m_entityManager->GetComponentArrayFast<ColliderComponent>();
        auto* transArray = m_entityManager->GetComponentArrayFast<TransformComponent>();
        if (!rbArray || !colArray || !transArray) return;

        const auto& colliderEntities = colArray->GetDenseEntities();

        for (EntityID sbId : sbEntities) {
            auto& sb = m_entityManager->GetComponent<SoftBodyComponent>(sbId);
            size_t n = sb.Nodes.size();
            if (n < 3) continue;

            for (size_t i = 0; i < n; ++i) {
                size_t next = (i + 1) % n;
                EntityID id1 = sb.Nodes[i];
                EntityID id2 = sb.Nodes[next];
                if (!transArray->HasData(id1) || !transArray->HasData(id2)) continue;
                if (!colArray->HasData(id1) || !rbArray->HasData(id1) || !rbArray->HasData(id2)) continue;

                auto& t1 = transArray->GetData(id1);
                auto& t2 = transArray->GetData(id2);
                const auto& rb1 = rbArray->GetData(id1);
                const auto& rb2 = rbArray->GetData(id2);
                int sbGroupId = colArray->GetData(id1).GroupId;

                Vec2 p1 = t1.Position;
                Vec2 p2 = t2.Position;
                Vec2 edge = p2 - p1;
                Real edgeLenSqr = edge.MagnitudeSqr();
                if (edgeLenSqr < 1e-6f) continue;
                Real edgeLen = std::sqrt(edgeLenSqr);
                Vec2 edgeDir = edge * (1.0f / edgeLen);

                for (EntityID rigidId : colliderEntities) {
                    if (!rbArray->HasData(rigidId) || !transArray->HasData(rigidId)) continue;
                    auto& rb = rbArray->GetData(rigidId);
                    if (rb.IsStatic) continue;

                    auto& col = colArray->GetData(rigidId);
                    if (col.IsSensor) continue;
                    if (col.GroupId != -1 && col.GroupId == sbGroupId) continue;

                    auto& trans = transArray->GetData(rigidId);
                    Vec2 center = trans.Position + col.CenterOffset;

                    // Project center onto edge segment
                    Vec2 toCenter = center - p1;
                    Real projT = std::max(0.0f, std::min(edgeLen, toCenter.Dot(edgeDir)));
                    Vec2 closestPoint = p1 + edgeDir * projT;
                    Vec2 diff = center - closestPoint;
                    Real distSqr = diff.MagnitudeSqr();

                    // Compute exact support radius along contact normal direction for boxes/polygons
                    Real r = col.Data.Radius;
                    if (col.Type == ColliderType::Box && distSqr > 1e-8f) {
                        Vec2 dirLocal = (diff * (1.0f / std::sqrt(distSqr))).Rotate(-trans.Rotation);
                        r = std::abs(dirLocal.x) * col.Data.BoxHalfExtents.x
                          + std::abs(dirLocal.y) * col.Data.BoxHalfExtents.y;
                    }

                    if (distSqr < r * r && distSqr > 1e-8f) {
                        Real dist = std::sqrt(distSqr);
                        Vec2 edgeNorm = diff * (1.0f / dist);
                        Real pen = r - dist;

                        if (rb.IsSleeping) { rb.IsSleeping = false; rb.SleepTimer = 0.0f; }

                        Real wRigid = rb.InverseMass;
                        Real wNode = 0.5f * (rb1.InverseMass + rb2.InverseMass);
                        Real totalW = wRigid + wNode;
                        if (totalW > 0.0f) {
                            Real lambda = pen / totalW;
                            trans.Position += edgeNorm * (lambda * wRigid);
                            if (!rb1.IsStatic) t1.Position -= edgeNorm * (lambda * 0.5f * rb1.InverseMass);
                            if (!rb2.IsStatic) t2.Position -= edgeNorm * (lambda * 0.5f * rb2.InverseMass);
                            m_contacts.PushBack({rigidId, id1, edgeNorm, pen, {closestPoint}, lambda});
                        }
                    }
                }
            }
        }
    }

    void PhysicsSystem::SolveSoftBodyArea(EntityID id, SoftBodyComponent& softBody, Real dt) {
        (void)id;
        size_t n = softBody.Nodes.size();
        if (n < 3) return;

        // 1. Fetch current positions and inverse masses into reusable scratch buffers
        m_sbScratchPos.Resize(n);
        m_sbScratchScalar.Resize(n);
        for (size_t i = 0; i < n; ++i) {
            EntityID node = softBody.Nodes[i];
            if (!m_entityManager->HasComponent<TransformComponent>(node)) return;
            m_sbScratchPos[i] = m_entityManager->GetComponent<TransformComponent>(node).Position;
            m_sbScratchScalar[i] = m_entityManager->HasComponent<RigidBodyComponent>(node) ?
                                   m_entityManager->GetComponent<RigidBodyComponent>(node).InverseMass : 0.0f;
        }

        // 2. Compute current signed area (Shoelace formula).
        Real currentArea = 0.0f;
        for (size_t i = 0; i < n; ++i) {
            size_t next = (i + 1) % n;
            currentArea += m_sbScratchPos[i].x * m_sbScratchPos[next].y
                         - m_sbScratchPos[next].x * m_sbScratchPos[i].y;
        }
        currentArea *= 0.5f;

        // 3. Compute constraint error
        Real C = currentArea - softBody.TargetArea;
        Real maxC = std::abs(softBody.TargetArea) * 0.20f;
        if (C >  maxC) C =  maxC;
        if (C < -maxC) C = -maxC;

        if (std::abs(C) < 0.5f) return;

        // 5. Compute gradients into reusable scratch buffer
        m_sbScratchGrads.Resize(n);
        Real denominator = 0.0f;
        for (size_t i = 0; i < n; ++i) {
            size_t prev = (i + n - 1) % n;
            size_t next = (i + 1) % n;
            m_sbScratchGrads[i] = Vec2(
                0.5f * (m_sbScratchPos[next].y - m_sbScratchPos[prev].y),
                0.5f * (m_sbScratchPos[prev].x - m_sbScratchPos[next].x)
            );
            denominator += m_sbScratchScalar[i] * m_sbScratchGrads[i].MagnitudeSqr();
        }

        denominator += softBody.AreaCompliance / (dt * dt);
        if (denominator < 0.0001f) return;

        Real deltaLambda = -C / denominator;

        // 6. Apply position corrections
        const Real maxCorrectionVel = 300.0f;
        const Real maxCorrection = maxCorrectionVel * dt;
        for (size_t i = 0; i < n; ++i) {
            if (m_sbScratchScalar[i] > 0.0f) {
                Vec2 corr = m_sbScratchGrads[i] * (deltaLambda * m_sbScratchScalar[i]);
                Real mag = corr.Magnitude();
                if (mag > maxCorrection) corr = corr * (maxCorrection / mag);
                auto& trans = m_entityManager->GetComponent<TransformComponent>(softBody.Nodes[i]);
                trans.Position += corr;
            }
        }
    }

    void PhysicsSystem::SolveSoftBodyShapeMatch(EntityID id, SoftBodyComponent& softBody, Real dt) {
        (void)id;
        (void)dt;
        size_t n = softBody.Nodes.size();
        if (n == 0 || softBody.RestPositions.size() != n) return;

        // 1. Fetch current positions and masses into reusable scratch buffers
        m_sbScratchPos.Resize(n);
        m_sbScratchScalar.Resize(n);
        Real totalMass = 0.0f;
        Vec2 x_cm = {0.0f, 0.0f};

        for (size_t i = 0; i < n; ++i) {
            EntityID node = softBody.Nodes[i];
            if (!m_entityManager->HasComponent<TransformComponent>(node)) return;
            m_sbScratchPos[i] = m_entityManager->GetComponent<TransformComponent>(node).Position;
            Real mass = 1.0f;
            if (m_entityManager->HasComponent<RigidBodyComponent>(node)) {
                Real invM = m_entityManager->GetComponent<RigidBodyComponent>(node).InverseMass;
                mass = invM > 0.0f ? 1.0f / invM : 1000.0f;
            }
            m_sbScratchScalar[i] = mass;
            totalMass += mass;
            x_cm += m_sbScratchPos[i] * mass;
        }
        if (totalMass < 0.0001f) return;
        x_cm = x_cm / totalMass;

        // 2. Build covariance matrix A = \sum m_i * (x_i - x_cm) * (x_0_i)^T
        Real Axx = 0, Axy = 0, Ayx = 0, Ayy = 0;
        for (size_t i = 0; i < n; ++i) {
            Vec2 q = m_sbScratchPos[i] - x_cm;
            Vec2 p = softBody.RestPositions[i];
            Axx += m_sbScratchScalar[i] * q.x * p.x;
            Axy += m_sbScratchScalar[i] * q.x * p.y;
            Ayx += m_sbScratchScalar[i] * q.y * p.x;
            Ayy += m_sbScratchScalar[i] * q.y * p.y;
        }

        // 3. 2D Polar Decomposition: theta = atan2(Ayx - Axy, Axx + Ayy)
        Real theta = std::atan2(Ayx - Axy, Axx + Ayy);
        Real cosT = std::cos(theta);
        Real sinT = std::sin(theta);

        // 4. Pull dynamic nodes toward shape-matched target positions (skip static pinned nodes)
        for (size_t i = 0; i < n; ++i) {
            EntityID node = softBody.Nodes[i];
            if (m_entityManager->HasComponent<RigidBodyComponent>(node)) {
                const auto& rb = m_entityManager->GetComponent<RigidBodyComponent>(node);
                if (rb.IsStatic || rb.InverseMass <= 0.0f) continue;
            }
            Vec2 p = softBody.RestPositions[i];
            Vec2 rotatedRest = {
                p.x * cosT - p.y * sinT,
                p.x * sinT + p.y * cosT
            };
            Vec2 targetPos = rotatedRest + x_cm;

            auto& trans = m_entityManager->GetComponent<TransformComponent>(node);
            trans.Position += (targetPos - trans.Position) * softBody.Stiffness;
        }
    }

    void PhysicsSystem::WakeBody(EntityID id) {
        if (m_entityManager && m_entityManager->HasComponent<RigidBodyComponent>(id)) {
            auto& rb = m_entityManager->GetComponent<RigidBodyComponent>(id);
            if (!rb.IsStatic) {
                rb.IsSleeping = false;
                rb.SleepTimer = 0.0f;
            }
        }
    }

    void PhysicsSystem::WakeTouching(EntityID id) {
        WakeBody(id);
        for (size_t i = 0; i < m_persistentContacts.Size(); ++i) {
            EntityID a = m_persistentContacts[i].IdA();
            EntityID b = m_persistentContacts[i].IdB();
            if (a == id) {
                WakeBody(b);
            } else if (b == id) {
                WakeBody(a);
            }
        }
    }
}

