#include "PhysicsSystem3D.h"
#include <cmath>
#include <algorithm>

#include "JointSolver3D.h"

namespace Velox {

    static inline Vec3 ClampAngularDelta(const Vec3& dTheta, Real maxDelta = 0.25f) {
        Real mag = dTheta.Magnitude();
        if (mag > maxDelta && mag > 1e-6f) {
            return dTheta * (maxDelta / mag);
        }
        return dTheta;
    }

    void PhysicsSystem3D::WakeSlot(BodySolveSlot& s) {
        if (s.rb && !s.rb->IsStatic && s.rb->IsSleeping) {
            s.rb->IsSleeping = false;
            s.rb->SleepTimer = 0.0f;
            s.isSleeping = false;
            if (s.mov && s.trans) {
                s.mov->PrevPosition = s.trans->Position;
                s.mov->PrevOrientation = s.trans->Orientation;
                s.mov->PredictedPosition = s.trans->Position;
                s.mov->PredictedOrientation = s.trans->Orientation;
                s.mov->PrevVelocity = s.mov->Velocity;
                s.mov->PrevAngularVelocity = s.mov->AngularVelocity;
            }
        }
    }

    void PhysicsSystem3D::Step(EntityManager& em, Real dt) {
        if (dt <= 0.0f) return;

        Real dtSub = dt / static_cast<Real>(SubSteps);

        // Reset XPBD accumulated lambdas once per frame
        const auto& jointEntities = em.GetEntitiesWithComponent<Joint3DComponent>();
        for (EntityID jId : jointEntities) {
            auto& joint = em.GetComponent<Joint3DComponent>(jId);
            joint.LambdaPos = 0.0f;
            joint.LambdaRot = 0.0f;
        }
        const auto& pressureEntities = em.GetEntitiesWithComponent<PressureVolume3DComponent>();
        for (EntityID pId : pressureEntities) {
            auto& pv = em.GetComponent<PressureVolume3DComponent>(pId);
            pv.Lambda = 0.0f;
        }

        // 0. Build zero-ECS-lookup frame-local body cache & awake slot list once per frame
        BuildFrameCache(em);

        // 1. Update broadphase BVH once per frame (velocity-swept fat AABBs, skip static & sleeping)
        UpdateBroadphase(dt);

        // 2. Gather candidate broadphase pairs once per frame (awake dynamic initiators only)
        GatherBroadphasePairs();

        const bool hasWork = !m_awakeSlots.empty() || !jointEntities.empty() || !pressureEntities.empty();
        if (hasWork) {
            for (int sub = 0; sub < SubSteps; ++sub) {
                // 3. Velocity integration & position prediction (awake bodies only)
                IntegrateVelocities(dtSub);

                // 4. Narrowphase collision detection: full pass on sub==0, fast-pair refresh on sub>0
                DetectCollisions(dt, sub == 0);

                // 5. XPBD position, joint, pressure & friction constraint resolution
                SolvePositionsXPBD(em, dtSub, sub);

                // 6. Velocity derivation, exact restitution & dynamic friction
                UpdateVelocitiesAndRestitution(dtSub, sub);
            }
        } else {
            m_manifolds.clear();
        }

        // Clear accumulated frame forces/torques after all substeps have integrated them
        for (BodySolveSlot& s : m_bodyCache) {
            if (s.mov && !s.isStatic) {
                s.mov->Force = Vec3::Zero();
                s.mov->Torque = Vec3::Zero();
            }
        }

        // 7. Update sleeping states (awake bodies only)
        if (EnableSleeping) {
            UpdateSleeping(dt);
        }
    }

    void PhysicsSystem3D::BuildFrameCache(EntityManager& em) {
        const auto& entities = em.GetEntitiesWithComponent<Transform3DComponent>();

        m_bodyCache.clear();
        m_awakeSlots.clear();
        if (m_bodyCache.capacity() < entities.size()) {
            m_bodyCache.reserve(entities.size());
        }
        if (m_awakeSlots.capacity() < entities.size()) {
            m_awakeSlots.reserve(entities.size());
        }

        for (EntityID e : entities) {
            Collider3DComponent* col = em.HasComponent<Collider3DComponent>(e) ? &em.GetComponent<Collider3DComponent>(e) : nullptr;
            RigidBody3DComponent* rb = em.HasComponent<RigidBody3DComponent>(e) ? &em.GetComponent<RigidBody3DComponent>(e) : nullptr;
            if (!col && !rb) continue;

            Transform3DComponent* trans = &em.GetComponent<Transform3DComponent>(e);
            Movement3DComponent* mov = em.HasComponent<Movement3DComponent>(e) ? &em.GetComponent<Movement3DComponent>(e) : nullptr;
            const PhysicalMaterial3DComponent* mat = em.HasComponent<PhysicalMaterial3DComponent>(e) ? &em.GetComponent<PhysicalMaterial3DComponent>(e) : nullptr;

            bool isStatic = !rb || rb->IsStatic;
            if (isStatic) {
                if (mov) {
                    mov->Velocity = Vec3::Zero();
                    mov->AngularVelocity = Vec3::Zero();
                }
            } else if (rb->IsSleeping && mov) {
                // Wake body if external force or torque is applied
                if (mov->Force.MagnitudeSquared() > 1e-6f || mov->Torque.MagnitudeSquared() > 1e-6f) {
                    rb->IsSleeping = false;
                    rb->SleepTimer = 0.0f;
                }
            }

            bool isSleeping = rb && !isStatic && rb->IsSleeping;
            bool fixedRot = !rb || rb->FixedRotation;
            bool isSphere = col && (col->Type == Collider3DType::Sphere);
            bool isIso = false;
            if (rb && !isStatic && !fixedRot && isSphere) {
                const Mat3& li = rb->LocalInertiaInv;
                if (std::abs(li.m[0][0] - li.m[1][1]) < 1e-6f && std::abs(li.m[0][0] - li.m[2][2]) < 1e-6f &&
                    std::abs(li.m[0][1]) < 1e-6f && std::abs(li.m[0][2]) < 1e-6f && std::abs(li.m[1][2]) < 1e-6f) {
                    isIso = true;
                    rb->WorldInertiaInv = li;
                }
            }

            uint32_t slotIdx = static_cast<uint32_t>(m_bodyCache.size());
            BodySolveSlot slot;
            slot.entity = e;
            slot.trans = trans;
            slot.mov = mov;
            slot.rb = rb;
            slot.col = col;
            slot.mat = mat;
            slot.invMass = isStatic ? 0.0f : rb->InverseMass;
            slot.isStatic = isStatic;
            slot.isSleeping = isSleeping;
            slot.fixedRotation = fixedRot;
            slot.isSphere = isSphere;
            slot.isIsotropicInertia = isIso;
            m_bodyCache.push_back(slot);

            if (e >= m_entityToSlot.size()) {
                size_t newSize = std::max<size_t>(e + 64, m_entityToSlot.size() * 2);
                m_entityToSlot.resize(newSize, 0xFFFFFFFFu);
            }
            m_entityToSlot[e] = slotIdx;

            if (!isStatic && !isSleeping && mov) {
                m_awakeSlots.push_back(slotIdx);
            }
        }
    }

    void PhysicsSystem3D::IntegrateVelocities(Real dtSub) {
        const size_t awakeCount = m_awakeSlots.size();
        for (size_t i = 0; i < awakeCount; ++i) {
            BodySolveSlot& s = m_bodyCache[m_awakeSlots[i]];
            Transform3DComponent& trans = *s.trans;
            Movement3DComponent& mov = *s.mov;
            RigidBody3DComponent& rb = *s.rb;

            // Snapshot previous sub-step state for XPBD
            mov.PrevPosition = trans.Position;
            mov.PrevOrientation = trans.Orientation;

            // Integrate linear forces and gravity
            Vec3 accel = Gravity * rb.GravityScale + mov.Force * s.invMass;
            mov.Velocity += accel * dtSub;

            // Integrate torque and update world inertia tensor (skip for isotropic spheres & zero torque)
            if (!s.fixedRotation) {
                const bool hasTorque = (mov.Torque.MagnitudeSquared() > 0.0f);
                if (!s.isIsotropicInertia && hasTorque) {
                    rb.WorldInertiaInv = Mat3::TransformInertiaInv(rb.LocalInertiaInv, trans.Orientation.ToRotationMatrix());
                }
                if (hasTorque) {
                    mov.AngularVelocity += (rb.WorldInertiaInv * mov.Torque) * dtSub;
                }
            } else {
                mov.AngularVelocity = Vec3::Zero();
            }

            // Linear and angular damping
            mov.Velocity = mov.Velocity * (1.0f / (1.0f + mov.LinearDamping * dtSub));
            if (mov.AngularVelocity.MagnitudeSquared() > 0.0f) {
                mov.AngularVelocity = mov.AngularVelocity * (1.0f / (1.0f + mov.AngularDamping * dtSub));
            }

            // Snapshot pre-solve velocities (after external forces/gravity, before contact projection)
            mov.PrevVelocity = mov.Velocity;
            mov.PrevAngularVelocity = mov.AngularVelocity;

            // Position & Orientation prediction
            trans.Position += mov.Velocity * dtSub;
            if (!s.fixedRotation) {
                if (mov.AngularVelocity.MagnitudeSquared() > 0.0f) {
                    trans.Orientation.IntegrateAngularVelocity(mov.AngularVelocity, dtSub);
                    if (!s.isIsotropicInertia) {
                        rb.WorldInertiaInv = Mat3::TransformInertiaInv(rb.LocalInertiaInv, trans.Orientation.ToRotationMatrix());
                    }
                }
            }

            // Record unconstrained predicted pose so free-flight velocity derivation has zero cancellation error
            mov.PredictedPosition = trans.Position;
            mov.PredictedOrientation = trans.Orientation;
        }
    }

    void PhysicsSystem3D::UpdateBroadphase(Real dtFrame) {
        m_broadphaseStamp++;
        if (m_broadphaseStamp == 0) {
            std::fill(m_entityStamp.begin(), m_entityStamp.end(), 0u);
            m_broadphaseStamp = 1;
        }

        m_activeEntities.clear();
        if (m_activeEntities.capacity() < m_bodyCache.size()) {
            m_activeEntities.reserve(m_bodyCache.size());
        }

        const Real halfDtSq = 0.5f * dtFrame * dtFrame;

        for (BodySolveSlot& s : m_bodyCache) {
            if (!s.col) continue;
            EntityID e = s.entity;

            if (e >= m_entityToLeaf.size()) {
                size_t newSize = std::max<size_t>(e + 64, m_entityToLeaf.size() * 2);
                m_entityToLeaf.resize(newSize, DynamicTree3D::NullNode);
                m_entityStamp.resize(newSize, 0u);
            }

            int32_t leaf = m_entityToLeaf[e];
            if (leaf == DynamicTree3D::NullNode) {
                AABB3D worldAABB = s.col->ComputeWorldAABB(*s.trans);
                s.col->CachedAABB = worldAABB;
                m_entityToLeaf[e] = m_tree.InsertLeaf(e, worldAABB);
            } else if (!s.isStatic && !s.isSleeping) {
                AABB3D worldAABB;
                if (s.isSphere && s.col->CenterOffset.MagnitudeSquared() == 0.0f) {
                    Vec3 r(s.col->Data.Radius * s.trans->Scale.x);
                    worldAABB.min = s.trans->Position - r;
                    worldAABB.max = s.trans->Position + r;
                } else {
                    worldAABB = s.col->ComputeWorldAABB(*s.trans);
                }
                Vec3 disp = Vec3::Zero();
                if (s.mov) {
                    disp = s.mov->Velocity * dtFrame + Gravity * (s.rb->GravityScale * halfDtSq);
                }

                AABB3D sweptAABB = worldAABB;
                if (disp.x < 0.0f) sweptAABB.min.x += disp.x; else sweptAABB.max.x += disp.x;
                if (disp.y < 0.0f) sweptAABB.min.y += disp.y; else sweptAABB.max.y += disp.y;
                if (disp.z < 0.0f) sweptAABB.min.z += disp.z; else sweptAABB.max.z += disp.z;
                sweptAABB.Expand(0.01f);

                s.col->CachedAABB = sweptAABB;
                m_tree.MoveLeaf(leaf, sweptAABB, disp);
            }

            m_entityStamp[e] = m_broadphaseStamp;
            m_activeEntities.push_back(e);
        }

        // Remove leaves for destroyed or collider-removed entities
        for (uint32_t prevE : m_prevTrackedEntities) {
            if (prevE < m_entityStamp.size() && m_entityStamp[prevE] != m_broadphaseStamp) {
                if (m_entityToLeaf[prevE] != DynamicTree3D::NullNode) {
                    m_tree.RemoveLeaf(m_entityToLeaf[prevE]);
                    m_entityToLeaf[prevE] = DynamicTree3D::NullNode;
                }
                if (prevE < m_entityToSlot.size()) {
                    m_entityToSlot[prevE] = 0xFFFFFFFFu;
                }
            }
        }
        m_prevTrackedEntities.swap(m_activeEntities);
    }

    void PhysicsSystem3D::GatherBroadphasePairs() {
        m_broadphasePairs.clear();
        const size_t awakeCount = m_awakeSlots.size();
        if (awakeCount == 0) return;

        for (size_t i = 0; i < awakeCount; ++i) {
            uint32_t slotIdxA = m_awakeSlots[i];
            const BodySolveSlot& sA = m_bodyCache[slotIdxA];
            if (!sA.col) continue;

            const uint32_t entityA = sA.entity;
            const int groupA = sA.col->GroupId;

            m_tree.Query(sA.col->CachedAABB, [&](uint32_t entityB) {
                if (entityB == entityA) return true;
                if (entityB >= m_entityToSlot.size()) return true;
                uint32_t slotIdxB = m_entityToSlot[entityB];
                if (slotIdxB == 0xFFFFFFFFu) return true;

                const BodySolveSlot& sB = m_bodyCache[slotIdxB];
                // Both awake dynamic: deduplicate by slot index. Static/sleeping B are never initiators.
                if (!sB.isStatic && !sB.isSleeping && slotIdxA >= slotIdxB) return true;
                if (groupA >= 0 && groupA == sB.col->GroupId) return true;

                m_broadphasePairs.push_back({ slotIdxA, slotIdxB });
                return true;
            });
        }
    }

    void PhysicsSystem3D::DetectCollisions(Real dtFrame, bool fullSweep) {
        auto wakeAndCascade = [&](uint32_t wakeSlotIdx, std::vector<BroadphasePair3D>& targetPairs) {
            BodySolveSlot& ws = m_bodyCache[wakeSlotIdx];
            WakeSlot(ws);
            if (ws.mov) {
                m_awakeSlots.push_back(wakeSlotIdx);
            }
            if (ws.col) {
                const int wGroup = ws.col->GroupId;
                const uint32_t wEntity = ws.entity;
                m_tree.Query(ws.col->CachedAABB, [&](uint32_t neighborEntity) {
                    if (neighborEntity == wEntity || neighborEntity >= m_entityToSlot.size()) return true;
                    uint32_t nSlot = m_entityToSlot[neighborEntity];
                    if (nSlot == 0xFFFFFFFFu) return true;
                    const BodySolveSlot& ns = m_bodyCache[nSlot];
                    // Awake bodies already queried ws; only static/sleeping neighbors are missing
                    if (!ns.isStatic && !ns.isSleeping) return true;
                    if (wGroup >= 0 && wGroup == ns.col->GroupId) return true;
                    targetPairs.push_back({ wakeSlotIdx, nSlot });
                    return true;
                });
            }
        };

        auto testPair = [&](uint32_t slotIdxA, uint32_t slotIdxB, ContactManifold3D& manifold) -> bool {
            BodySolveSlot& sA = m_bodyCache[slotIdxA];
            BodySolveSlot& sB = m_bodyCache[slotIdxB];

            if ((sA.isStatic || sA.isSleeping) && (sB.isStatic || sB.isSleeping)) return false;

            // Fast-path: inline Sphere-Sphere distance rejection & manifold construction
            if (sA.isSphere && sB.isSphere) {
                const Collider3DComponent& colA = *sA.col;
                const Collider3DComponent& colB = *sB.col;
                const Transform3DComponent& transA = *sA.trans;
                const Transform3DComponent& transB = *sB.trans;

                Vec3 cA = (colA.CenterOffset.MagnitudeSquared() > 0.0f)
                    ? (transA.Position + transA.Orientation.Rotate(colA.CenterOffset))
                    : transA.Position;
                Vec3 cB = (colB.CenterOffset.MagnitudeSquared() > 0.0f)
                    ? (transB.Position + transB.Orientation.Rotate(colB.CenterOffset))
                    : transB.Position;

                Real rA = colA.Data.Radius * transA.Scale.x;
                Real rB = colB.Data.Radius * transB.Scale.x;
                Real rSum = rA + rB;

                Vec3 diff = cB - cA;
                Real distSq = diff.MagnitudeSquared();
                if (distSq >= rSum * rSum) return false;

                Real dist = std::sqrt(distSq);
                Vec3 normal = (dist > 1e-6f) ? (diff / dist) : Vec3(0.0f, 1.0f, 0.0f);
                Real depth = rSum - dist;

                manifold.entityA = sA.entity;
                manifold.entityB = sB.entity;
                manifold.slotA = slotIdxA;
                manifold.slotB = slotIdxB;
                manifold.normal = normal;
                manifold.isSensor = colA.IsSensor || colB.IsSensor;

                Real fA = sA.mat ? sA.mat->StaticFriction : 0.5f;
                Real fB = sB.mat ? sB.mat->StaticFriction : 0.5f;
                manifold.friction = std::sqrt(fA * fB);

                Real dfA = sA.mat ? sA.mat->DynamicFriction : 0.3f;
                Real dfB = sB.mat ? sB.mat->DynamicFriction : 0.3f;
                manifold.dynamicFriction = std::sqrt(dfA * dfB);

                Real eA = sA.mat ? sA.mat->Restitution : 0.0f;
                Real eB = sB.mat ? sB.mat->Restitution : 0.0f;
                manifold.restitution = std::max(eA, eB);

                Vec3 worldPt = cA + normal * (rA - depth * 0.5f);
                Vec3 localA = transA.Orientation.Conjugate().Rotate(worldPt - transA.Position);
                Vec3 localB = transB.Orientation.Conjugate().Rotate(worldPt - transB.Position);
                manifold.AddContactPoint(worldPt, localA, localB, depth);
                return manifold.pointCount > 0;
            }

            bool hit = CollisionDispatch3D::Collide(
                sA.entity, *sA.col, *sA.trans, sA.mat,
                sB.entity, *sB.col, *sB.trans, sB.mat,
                manifold
            );
            if (hit && manifold.pointCount > 0) {
                if (manifold.entityA == sA.entity) {
                    manifold.slotA = slotIdxA;
                    manifold.slotB = slotIdxB;
                } else {
                    manifold.slotA = slotIdxB;
                    manifold.slotB = slotIdxA;
                }
                return true;
            }
            return false;
        };

        const Real wakeSpeedThreshSq = SleepVelocityThreshold * SleepVelocityThreshold;
        auto shouldWakeNeighbor = [&](const BodySolveSlot& awakeSlot) -> bool {
            if (!awakeSlot.mov) return false;
            return (awakeSlot.mov->Velocity.MagnitudeSquared() + awakeSlot.mov->AngularVelocity.MagnitudeSquared()) > wakeSpeedThreshSq;
        };

        if (fullSweep) {
            m_manifolds.clear();
            m_fastPairs.clear();
            const Real fastDistThreshSq = (0.04f / std::max(dtFrame, 1e-4f)) * (0.04f / std::max(dtFrame, 1e-4f));

            // Note: m_broadphasePairs.size() may grow during the loop if a sleeping body wakes up
            for (size_t pi = 0; pi < m_broadphasePairs.size(); ++pi) {
                uint32_t slotIdxA = m_broadphasePairs[pi].slotA;
                uint32_t slotIdxB = m_broadphasePairs[pi].slotB;

                BodySolveSlot& sA = m_bodyCache[slotIdxA];
                BodySolveSlot& sB = m_bodyCache[slotIdxB];
                if ((sA.isStatic || sA.isSleeping) && (sB.isStatic || sB.isSleeping)) continue;

                ContactManifold3D manifold;
                if (testPair(slotIdxA, slotIdxB, manifold)) {
                    if (!manifold.isSensor) {
                        if (!sA.isStatic && !sA.isSleeping && sB.isSleeping && shouldWakeNeighbor(sA)) {
                            wakeAndCascade(slotIdxB, m_broadphasePairs);
                        } else if (!sB.isStatic && !sB.isSleeping && sA.isSleeping && shouldWakeNeighbor(sB)) {
                            wakeAndCascade(slotIdxA, m_broadphasePairs);
                        }
                    }
                    m_manifolds.push_back(manifold);
                } else {
                    // Re-test non-overlapping pairs on substeps 1..3 if either:
                    // (a) relative speed is fast enough to close >4cm in a frame, OR
                    // (b) their current tight bounds are within 2cm (catches stacked/cascading contacts).
                    Vec3 vA = (sA.mov && !sA.isStatic) ? sA.mov->Velocity : Vec3::Zero();
                    Vec3 vB = (sB.mov && !sB.isStatic) ? sB.mov->Velocity : Vec3::Zero();
                    bool addFast = (vB - vA).MagnitudeSquared() >= fastDistThreshSq;
                    if (!addFast) {
                        if (sA.isSphere && sB.isSphere) {
                            Real rSum = sA.col->Data.Radius * sA.trans->Scale.x + sB.col->Data.Radius * sB.trans->Scale.x + 0.02f;
                            addFast = (sB.trans->Position - sA.trans->Position).MagnitudeSquared() < rSum * rSum;
                        } else {
                            AABB3D aabbA = sA.col->ComputeWorldAABB(*sA.trans);
                            aabbA.Expand(0.02f);
                            AABB3D aabbB = sB.col->ComputeWorldAABB(*sB.trans);
                            addFast = aabbA.Overlaps(aabbB);
                        }
                    }
                    if (addFast) {
                        m_fastPairs.push_back({ slotIdxA, slotIdxB });
                    }
                }
            }
        } else {
            // Substeps 1..3: reuse active manifolds for slow/resting contacts (resetting normalImpulse),
            // but refresh manifolds involving fast-spinning or fast-moving non-sphere bodies so tumbling
            // boxes never reuse stale face normals.
            const Real fastSpinSq = (0.08f / std::max(dtFrame, 1e-4f)) * (0.08f / std::max(dtFrame, 1e-4f));
            size_t mWrite = 0;
            for (size_t mi = 0; mi < m_manifolds.size(); ++mi) {
                ContactManifold3D& m = m_manifolds[mi];
                const BodySolveSlot& sA = m_bodyCache[m.slotA];
                const BodySolveSlot& sB = m_bodyCache[m.slotB];
                Real wASq = (sA.mov && !sA.isStatic && !sA.isSphere) ? sA.mov->AngularVelocity.MagnitudeSquared() : 0.0f;
                Real wBSq = (sB.mov && !sB.isStatic && !sB.isSphere) ? sB.mov->AngularVelocity.MagnitudeSquared() : 0.0f;
                if (wASq >= fastSpinSq || wBSq >= fastSpinSq) {
                    ContactManifold3D refreshed;
                    if (testPair(m.slotA, m.slotB, refreshed)) {
                        m_manifolds[mWrite++] = refreshed;
                    }
                } else {
                    for (int p = 0; p < m.pointCount; ++p) {
                        m.points[p].normalImpulse = 0.0f;
                    }
                    if (mWrite != mi) m_manifolds[mWrite] = m;
                    mWrite++;
                }
            }
            m_manifolds.resize(mWrite);

            size_t writeIdx = 0;
            for (size_t pi = 0; pi < m_fastPairs.size(); ++pi) {
                uint32_t slotIdxA = m_fastPairs[pi].slotA;
                uint32_t slotIdxB = m_fastPairs[pi].slotB;
                BodySolveSlot& sA = m_bodyCache[slotIdxA];
                BodySolveSlot& sB = m_bodyCache[slotIdxB];

                ContactManifold3D manifold;
                if (testPair(slotIdxA, slotIdxB, manifold)) {
                    if (!manifold.isSensor) {
                        if (!sA.isStatic && !sA.isSleeping && sB.isSleeping && shouldWakeNeighbor(sA)) {
                            wakeAndCascade(slotIdxB, m_fastPairs);
                        } else if (!sB.isStatic && !sB.isSleeping && sA.isSleeping && shouldWakeNeighbor(sB)) {
                            wakeAndCascade(slotIdxA, m_fastPairs);
                        }
                    }
                    m_manifolds.push_back(manifold);
                } else {
                    m_fastPairs[writeIdx++] = m_fastPairs[pi];
                }
            }
            m_fastPairs.resize(writeIdx);
        }
    }

    void PhysicsSystem3D::SolvePressureConstraints(EntityManager& em, Real dtSub) {
        const auto& pressureEntities = em.GetEntitiesWithComponent<PressureVolume3DComponent>();
        if (pressureEntities.empty()) return;

        for (EntityID pId : pressureEntities) {
            auto& pv = em.GetComponent<PressureVolume3DComponent>(pId);
            size_t nCount = pv.Nodes.size();
            if (nCount < 4 || pv.TriIndices.size() < 12) continue;

            m_pressureRelPos.resize(nCount);
            m_pressureGrads.assign(nCount, Vec3::Zero());
            m_pressureInvMasses.resize(nCount);

            // Compute centroid for translation-invariant signed volume
            Vec3 centroid = Vec3::Zero();
            for (size_t i = 0; i < nCount; ++i) {
                EntityID nid = pv.Nodes[i];
                if (!em.HasComponent<Transform3DComponent>(nid)) {
                    m_pressureRelPos[i] = Vec3::Zero();
                    m_pressureInvMasses[i] = 0.0f;
                    continue;
                }
                const auto& t = em.GetComponent<Transform3DComponent>(nid);
                m_pressureRelPos[i] = t.Position;
                centroid += t.Position;
                auto* rb = em.HasComponent<RigidBody3DComponent>(nid) ? &em.GetComponent<RigidBody3DComponent>(nid) : nullptr;
                m_pressureInvMasses[i] = EffectiveInvMass(rb);
            }
            centroid = centroid / static_cast<Real>(nCount);
            for (size_t i = 0; i < nCount; ++i) {
                m_pressureRelPos[i] -= centroid;
            }

            // Compute current signed volume & vertex gradients
            Real currentVol = 0.0f;
            for (size_t t = 0; t + 2 < pv.TriIndices.size(); t += 3) {
                int i0 = pv.TriIndices[t];
                int i1 = pv.TriIndices[t + 1];
                int i2 = pv.TriIndices[t + 2];
                if (i0 < 0 || i1 < 0 || i2 < 0 ||
                    i0 >= (int)nCount || i1 >= (int)nCount || i2 >= (int)nCount) continue;

                const Vec3& p0 = m_pressureRelPos[i0];
                const Vec3& p1 = m_pressureRelPos[i1];
                const Vec3& p2 = m_pressureRelPos[i2];

                currentVol += p0.Cross(p1).Dot(p2) * (1.0f / 6.0f);
                m_pressureGrads[i0] += p1.Cross(p2) * (1.0f / 6.0f);
                m_pressureGrads[i1] += p2.Cross(p0) * (1.0f / 6.0f);
                m_pressureGrads[i2] += p0.Cross(p1) * (1.0f / 6.0f);
            }

            Real targetVol = pv.RestVolume * pv.PressureRatio;
            Real C = currentVol - targetVol;

            Real denom = 0.0f;
            for (size_t i = 0; i < nCount; ++i) {
                denom += m_pressureInvMasses[i] * m_pressureGrads[i].MagnitudeSquared();
            }

            Real alpha = pv.Compliance / (dtSub * dtSub);
            if (denom + alpha > 1e-7f) {
                Real deltaLambda = -(C + alpha * pv.Lambda) / (denom + alpha);
                pv.Lambda += deltaLambda;

                for (size_t i = 0; i < nCount; ++i) {
                    if (m_pressureInvMasses[i] > 0.0f) {
                        auto& t = em.GetComponent<Transform3DComponent>(pv.Nodes[i]);
                        t.Position += m_pressureGrads[i] * (m_pressureInvMasses[i] * deltaLambda);
                    }
                }
            }
        }
    }

    void PhysicsSystem3D::SolvePositionsXPBD(EntityManager& em, Real dtSub, int subStepIndex) {
        // 1. Solve XPBD Joint Constraints
        const auto& jointEntities = em.GetEntitiesWithComponent<Joint3DComponent>();
        for (EntityID jId : jointEntities) {
            auto& joint = em.GetComponent<Joint3DComponent>(jId);
            JointSolver3D::SolveJoint(em, joint, dtSub);
        }

        // 2. Solve Soft Body Pressure / Volume Constraints
        SolvePressureConstraints(em, dtSub);

        // 3. Solve Contact Constraints (Symmetric Gauss-Seidel sweep; ends forward/bottom-up on final substep)
        const int numManifolds = static_cast<int>(m_manifolds.size());
        const bool reverseSweep = (subStepIndex & 1) == 0;

        for (int mi = 0; mi < numManifolds; ++mi) {
            auto& manifold = m_manifolds[reverseSweep ? (numManifolds - 1 - mi) : mi];
            if (manifold.isSensor) continue;

            const BodySolveSlot& sA = m_bodyCache[manifold.slotA];
            const BodySolveSlot& sB = m_bodyCache[manifold.slotB];

            Transform3DComponent* transA = sA.trans;
            Transform3DComponent* transB = sB.trans;
            RigidBody3DComponent* rbA = sA.rb;
            RigidBody3DComponent* rbB = sB.rb;
            Movement3DComponent* movA = sA.mov;
            Movement3DComponent* movB = sB.mov;

            Real invMassA = sA.isSleeping ? 0.0f : sA.invMass;
            Real invMassB = sB.isSleeping ? 0.0f : sB.invMass;
            if (invMassA == 0.0f && invMassB == 0.0f) continue;

            const Vec3& normal = manifold.normal;

            // Ultra-fast dedicated path for 1-point contacts (all Sphere-Sphere, Sphere-Box, Sphere-Plane)
            if (manifold.pointCount == 1) {
                ContactPoint3D& cp = manifold.points[0];
                Vec3 rA = transA->Orientation.Rotate(cp.localPointA);
                Vec3 rB = transB->Orientation.Rotate(cp.localPointB);
                Vec3 pA = transA->Position + rA;
                Vec3 pB = transB->Position + rB;
                Real C = (pB - pA).Dot(normal);
                if (C < 0.0f) {
                    Real depth = -C;
                    bool rotA = !sA.isStatic && !sA.isSleeping && !sA.fixedRotation && !sA.isSphere;
                    bool rotB = !sB.isStatic && !sB.isSleeping && !sB.fixedRotation && !sB.isSphere;
                    Vec3 rnA = rotA ? rA.Cross(normal) : Vec3::Zero();
                    Vec3 rnB = rotB ? rB.Cross(normal) : Vec3::Zero();
                    Real w = invMassA + invMassB;
                    if (rotA) w += (rbA->WorldInertiaInv * rnA).Dot(rnA);
                    if (rotB) w += (rbB->WorldInertiaInv * rnB).Dot(rnB);
                    if (w > 1e-6f) {
                        Real deltaLambdaN = depth / w;
                        cp.normalImpulse += deltaLambdaN;
                        Vec3 P = normal * deltaLambdaN;
                        if (invMassA > 0.0f) {
                            transA->Position -= P * invMassA;
                            if (rotA) {
                                Vec3 dThetaA = ClampAngularDelta(-(rbA->WorldInertiaInv * rA.Cross(P)));
                                transA->Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                                if (!sA.isIsotropicInertia) {
                                    rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, transA->Orientation.ToRotationMatrix());
                                }
                            }
                        }
                        if (invMassB > 0.0f) {
                            transB->Position += P * invMassB;
                            if (rotB) {
                                Vec3 dThetaB = ClampAngularDelta(rbB->WorldInertiaInv * rB.Cross(P));
                                transB->Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
                                if (!sB.isIsotropicInertia) {
                                    rbB->WorldInertiaInv = Mat3::TransformInertiaInv(rbB->LocalInertiaInv, transB->Orientation.ToRotationMatrix());
                                }
                            }
                        }
                    }
                }

                // 1-point XPBD static friction
                if (manifold.friction > 0.0f && cp.normalImpulse > 0.0f) {
                    Vec3 rA2 = transA->Orientation.Rotate(cp.localPointA);
                    Vec3 rB2 = transB->Orientation.Rotate(cp.localPointB);
                    Vec3 pA2 = transA->Position + rA2;
                    Vec3 pB2 = transB->Position + rB2;
                    Vec3 prevPA = (movA && invMassA > 0.0f) ? (movA->PrevPosition + movA->PrevOrientation.Rotate(cp.localPointA)) : pA2;
                    Vec3 prevPB = (movB && invMassB > 0.0f) ? (movB->PrevPosition + movB->PrevOrientation.Rotate(cp.localPointB)) : pB2;
                    Vec3 relDisp = (pB2 - prevPB) - (pA2 - prevPA);
                    Vec3 tanDisp = relDisp - normal * relDisp.Dot(normal);
                    Real tanLen = tanDisp.Magnitude();
                    if (tanLen > 1e-5f) {
                        Vec3 tangent = tanDisp / tanLen;
                        bool rotA = !sA.isStatic && !sA.isSleeping && !sA.fixedRotation;
                        bool rotB = !sB.isStatic && !sB.isSleeping && !sB.fixedRotation;
                        Vec3 rtA = rotA ? rA2.Cross(tangent) : Vec3::Zero();
                        Vec3 rtB = rotB ? rB2.Cross(tangent) : Vec3::Zero();
                        Real wt = invMassA + invMassB;
                        if (rotA) wt += (rbA->WorldInertiaInv * rtA).Dot(rtA);
                        if (rotB) wt += (rbB->WorldInertiaInv * rtB).Dot(rtB);
                        if (wt > 1e-6f) {
                            Real deltaLambdaT = tanLen / wt;
                            if (deltaLambdaT < manifold.friction * cp.normalImpulse) {
                                Vec3 Pt = tangent * deltaLambdaT;
                                if (invMassA > 0.0f) {
                                    transA->Position += Pt * invMassA;
                                    if (rotA) {
                                        Vec3 dThetaA = ClampAngularDelta(rbA->WorldInertiaInv * rA2.Cross(Pt));
                                        transA->Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                                        if (!sA.isIsotropicInertia) {
                                            rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, transA->Orientation.ToRotationMatrix());
                                        }
                                    }
                                }
                                if (invMassB > 0.0f) {
                                    transB->Position -= Pt * invMassB;
                                    if (rotB) {
                                        Vec3 dThetaB = ClampAngularDelta(-(rbB->WorldInertiaInv * rB2.Cross(Pt)));
                                        transB->Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
                                        if (!sB.isIsotropicInertia) {
                                            rbB->WorldInertiaInv = Mat3::TransformInertiaInv(rbB->LocalInertiaInv, transB->Orientation.ToRotationMatrix());
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                continue;
            }

            Mat3 invIA = (!sA.isStatic && !sA.isSleeping && !sA.fixedRotation) ? rbA->WorldInertiaInv : Mat3();
            Mat3 invIB = (!sB.isStatic && !sB.isSleeping && !sB.fixedRotation) ? rbB->WorldInertiaInv : Mat3();

            // Simultaneous (Jacobi-relaxed) multi-point contact solve over the manifold
            {
                Vec3 sumP = Vec3::Zero();
                Vec3 sumTauA = Vec3::Zero();
                Vec3 sumTauB = Vec3::Zero();
                int activePts = 0;

                Real depths[4] = {};
                Real weights[4] = {};
                Vec3 rAs[4];
                Vec3 rBs[4];

                for (int p = 0; p < manifold.pointCount; ++p) {
                    const ContactPoint3D& cp = manifold.points[p];
                    rAs[p] = transA->Orientation.Rotate(cp.localPointA);
                    rBs[p] = transB->Orientation.Rotate(cp.localPointB);
                    Vec3 pA = transA->Position + rAs[p];
                    Vec3 pB = transB->Position + rBs[p];

                    // normal points A -> B, so penetration occurs when (pB - pA).Dot(normal) < 0
                    Real C = (pB - pA).Dot(normal);
                    if (C >= 0.0f) continue;

                    Vec3 rnA = rAs[p].Cross(normal);
                    Vec3 rnB = rBs[p].Cross(normal);
                    Real w = invMassA + (invIA * rnA).Dot(rnA) + invMassB + (invIB * rnB).Dot(rnB);
                    if (w > 1e-6f) {
                        depths[p] = -C;
                        weights[p] = w;
                        activePts++;
                    }
                }

                if (activePts > 0) {
                    Vec3 rnAs[4], rnBs[4];
                    for (int p = 0; p < manifold.pointCount; ++p) {
                        if (depths[p] <= 0.0f) continue;
                        rnAs[p] = rAs[p].Cross(normal);
                        rnBs[p] = rBs[p].Cross(normal);
                        Real deltaLambdaN = depths[p] / weights[p];
                        Vec3 P = normal * deltaLambdaN;
                        sumP += P;
                        sumTauA += rAs[p].Cross(P);
                        sumTauB += rBs[p].Cross(P);
                    }

                    // Exact linear + angular spectral normalization (only needed for multi-point manifolds)
                    Real scale = 1.0f;
                    if (activePts > 1) {
                        Vec3 dThetaAEst = (!sA.fixedRotation) ? (invIA * sumTauA) : Vec3::Zero();
                        Vec3 dThetaBEst = (!sB.fixedRotation) ? (invIB * sumTauB) : Vec3::Zero();
                        Real linSep = (invMassA + invMassB) * sumP.Dot(normal);
                        Real maxRatio = 1.0f;
                        for (int p = 0; p < manifold.pointCount; ++p) {
                            if (depths[p] <= 0.0f) continue;
                            Real angSep = dThetaAEst.Dot(rnAs[p]) + dThetaBEst.Dot(rnBs[p]);
                            Real actualSep = linSep + angSep;
                            if (actualSep > depths[p]) {
                                maxRatio = std::max(maxRatio, actualSep / depths[p]);
                            }
                        }
                        scale = 1.0f / maxRatio;
                        sumP *= scale;
                        sumTauA *= scale;
                        sumTauB *= scale;
                    }
                    for (int p = 0; p < manifold.pointCount; ++p) {
                        if (depths[p] > 0.0f) {
                            manifold.points[p].normalImpulse += (depths[p] / weights[p]) * scale;
                        }
                    }

                    if (invMassA > 0.0f) {
                        transA->Position -= sumP * invMassA;
                        if (!sA.fixedRotation) {
                            Vec3 dThetaA = ClampAngularDelta(-(invIA * sumTauA));
                            transA->Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                            if (!sA.isIsotropicInertia) {
                                rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, transA->Orientation.ToRotationMatrix());
                                invIA = rbA->WorldInertiaInv;
                            }
                        }
                    }

                    if (invMassB > 0.0f) {
                        transB->Position += sumP * invMassB;
                        if (!sB.fixedRotation) {
                            Vec3 dThetaB = ClampAngularDelta(invIB * sumTauB);
                            transB->Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
                            if (!sB.isIsotropicInertia) {
                                rbB->WorldInertiaInv = Mat3::TransformInertiaInv(rbB->LocalInertiaInv, transB->Orientation.ToRotationMatrix());
                                invIB = rbB->WorldInertiaInv;
                            }
                        }
                    }
                }
            }

            // Simultaneous displacement-based XPBD static friction across active manifold points
            if (manifold.friction > 0.0f) {
                int activeNCount = 0;
                for (int p = 0; p < manifold.pointCount; ++p) {
                    if (manifold.points[p].normalImpulse > 0.0f) activeNCount++;
                }

                if (activeNCount > 0) {
                    Real invActiveN = 1.0f / static_cast<Real>(activeNCount);
                    Vec3 sumPt = Vec3::Zero();
                    Vec3 sumTauA = Vec3::Zero();
                    Vec3 sumTauB = Vec3::Zero();
                    int activeFric = 0;

                    for (int p = 0; p < manifold.pointCount; ++p) {
                        const ContactPoint3D& cp = manifold.points[p];
                        if (cp.normalImpulse <= 0.0f) continue;

                        Vec3 rA = transA->Orientation.Rotate(cp.localPointA);
                        Vec3 rB = transB->Orientation.Rotate(cp.localPointB);
                        Vec3 pA = transA->Position + rA;
                        Vec3 pB = transB->Position + rB;

                        Vec3 prevPA = (movA && invMassA > 0.0f)
                            ? (movA->PrevPosition + movA->PrevOrientation.Rotate(cp.localPointA))
                            : pA;
                        Vec3 prevPB = (movB && invMassB > 0.0f)
                            ? (movB->PrevPosition + movB->PrevOrientation.Rotate(cp.localPointB))
                            : pB;

                        Vec3 relDisp = (pB - prevPB) - (pA - prevPA);
                        Vec3 tanDisp = relDisp - normal * relDisp.Dot(normal);
                        Real tanLen = tanDisp.Magnitude();

                        if (tanLen > 1e-5f) {
                            Vec3 tangent = tanDisp / tanLen;
                            Vec3 rtA = rA.Cross(tangent);
                            Vec3 rtB = rB.Cross(tangent);
                            Real wt = invMassA + (invIA * rtA).Dot(rtA) + invMassB + (invIB * rtB).Dot(rtB);

                            if (wt > 1e-6f) {
                                Real deltaLambdaT = (tanLen / wt) * invActiveN;
                                Real maxFriction = manifold.friction * cp.normalImpulse;
                                if (deltaLambdaT < maxFriction) {
                                    Vec3 Pt = tangent * deltaLambdaT;
                                    sumPt += Pt;
                                    sumTauA += rA.Cross(Pt);
                                    sumTauB += rB.Cross(Pt);
                                    activeFric++;
                                }
                            }
                        }
                    }

                    if (activeFric > 0) {
                        if (invMassA > 0.0f) {
                            transA->Position += sumPt * invMassA;
                            if (!sA.fixedRotation) {
                                Vec3 dThetaA = ClampAngularDelta(invIA * sumTauA);
                                transA->Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                                if (!sA.isIsotropicInertia) {
                                    rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, transA->Orientation.ToRotationMatrix());
                                    invIA = rbA->WorldInertiaInv;
                                }
                            }
                        }
                        if (invMassB > 0.0f) {
                            transB->Position -= sumPt * invMassB;
                            if (!sB.fixedRotation) {
                                Vec3 dThetaB = ClampAngularDelta(-(invIB * sumTauB));
                                transB->Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
                                if (!sB.isIsotropicInertia) {
                                    rbB->WorldInertiaInv = Mat3::TransformInertiaInv(rbB->LocalInertiaInv, transB->Orientation.ToRotationMatrix());
                                    invIB = rbB->WorldInertiaInv;
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    void PhysicsSystem3D::UpdateVelocitiesAndRestitution(Real dtSub, int subStepIndex) {
        Real invDt = 1.0f / dtSub;

        // 1. Derive velocities from XPBD positional/orientational displacements (awake bodies only)
        const size_t awakeCount = m_awakeSlots.size();
        for (size_t i = 0; i < awakeCount; ++i) {
            const BodySolveSlot& s = m_bodyCache[m_awakeSlots[i]];
            Transform3DComponent& trans = *s.trans;
            Movement3DComponent& mov = *s.mov;

            // Cancellation-free XPBD velocity derivation:
            // v = v_pred + (x - x_pred) / dtSub
            Vec3 posCorr = trans.Position - mov.PredictedPosition;
            if (posCorr.MagnitudeSquared() > 0.0f) {
                mov.Velocity = mov.PrevVelocity + posCorr * invDt;
            } else {
                mov.Velocity = mov.PrevVelocity;
            }

            if (!s.fixedRotation) {
                if (trans.Orientation.x != mov.PredictedOrientation.x ||
                    trans.Orientation.y != mov.PredictedOrientation.y ||
                    trans.Orientation.z != mov.PredictedOrientation.z ||
                    trans.Orientation.w != mov.PredictedOrientation.w) {
                    Quat dq = trans.Orientation * mov.PrevOrientation.Conjugate();
                    if (dq.w < 0.0f) dq = Quat(-dq.w, -dq.x, -dq.y, -dq.z);
                    mov.AngularVelocity = Vec3(dq.x, dq.y, dq.z) * (2.0f * invDt);
                } else {
                    mov.AngularVelocity = mov.PrevAngularVelocity;
                }
            } else {
                mov.AngularVelocity = Vec3::Zero();
            }
        }

        // 2. Exact XPBD Velocity Solve: Restitution + Dynamic Coulomb Friction (zero ECS lookups)
        const int numManifolds = static_cast<int>(m_manifolds.size());
        const bool reverseSweep = (subStepIndex & 1) == 0;
        for (int mi = 0; mi < numManifolds; ++mi) {
            const auto& manifold = m_manifolds[reverseSweep ? (numManifolds - 1 - mi) : mi];
            if (manifold.isSensor) continue;

            const BodySolveSlot& sA = m_bodyCache[manifold.slotA];
            const BodySolveSlot& sB = m_bodyCache[manifold.slotB];

            Transform3DComponent* transA = sA.trans;
            Transform3DComponent* transB = sB.trans;
            Movement3DComponent* movA = sA.mov;
            Movement3DComponent* movB = sB.mov;
            RigidBody3DComponent* rbA = sA.rb;
            RigidBody3DComponent* rbB = sB.rb;

            Real invMassA = sA.isSleeping ? 0.0f : sA.invMass;
            Real invMassB = sB.isSleeping ? 0.0f : sB.invMass;
            if (invMassA == 0.0f && invMassB == 0.0f) continue;

            Mat3 invIA = (!sA.isStatic && !sA.isSleeping && !sA.fixedRotation) ? rbA->WorldInertiaInv : Mat3();
            Mat3 invIB = (!sB.isStatic && !sB.isSleeping && !sB.fixedRotation) ? rbB->WorldInertiaInv : Mat3();
            const Vec3& normal = manifold.normal;

            // Precompute rotated lever arms ONCE for both restitution and dynamic friction
            Vec3 rAs[4], rBs[4];
            for (int p = 0; p < manifold.pointCount; ++p) {
                if (manifold.points[p].normalImpulse > 0.0f) {
                    rAs[p] = transA->Orientation.Rotate(manifold.points[p].localPointA);
                    rBs[p] = transB->Orientation.Rotate(manifold.points[p].localPointB);
                }
            }

            // Simultaneous (Jacobi-relaxed) multi-point velocity solve for normal restitution
            {
                Vec3 vA = (movA && invMassA > 0.0f) ? movA->Velocity : Vec3::Zero();
                Vec3 wA = (movA && invMassA > 0.0f) ? movA->AngularVelocity : Vec3::Zero();
                Vec3 vB = (movB && invMassB > 0.0f) ? movB->Velocity : Vec3::Zero();
                Vec3 wB = (movB && invMassB > 0.0f) ? movB->AngularVelocity : Vec3::Zero();

                Vec3 vPrevA = (movA && invMassA > 0.0f) ? movA->PrevVelocity : Vec3::Zero();
                Vec3 wPrevA = (movA && invMassA > 0.0f) ? movA->PrevAngularVelocity : Vec3::Zero();
                Vec3 vPrevB = (movB && invMassB > 0.0f) ? movB->PrevVelocity : Vec3::Zero();
                Vec3 wPrevB = (movB && invMassB > 0.0f) ? movB->PrevAngularVelocity : Vec3::Zero();

                Vec3 sumJ = Vec3::Zero();
                Vec3 sumTauA = Vec3::Zero();
                Vec3 sumTauB = Vec3::Zero();
                int activeN = 0;

                Real jNs[4] = {};
                Real targetDvNs[4] = {};
                Vec3 rnAs[4], rnBs[4];

                for (int p = 0; p < manifold.pointCount; ++p) {
                    const ContactPoint3D& cp = manifold.points[p];
                    if (cp.normalImpulse <= 0.0f) continue;

                    Vec3 vRel = (vB + wB.Cross(rBs[p])) - (vA + wA.Cross(rAs[p]));
                    Real vn = vRel.Dot(normal);

                    Vec3 vRelPrev = (vPrevB + wPrevB.Cross(rBs[p])) - (vPrevA + wPrevA.Cross(rAs[p]));
                    Real vnPrev = vRelPrev.Dot(normal);

                    Real e = (vnPrev < -1.0f) ? manifold.restitution : 0.0f;
                    Real vnTarget = (vnPrev < 0.0f) ? (-e * vnPrev) : 0.0f;

                    if (vn < vnTarget) {
                        rnAs[p] = rAs[p].Cross(normal);
                        rnBs[p] = rBs[p].Cross(normal);
                        Real wN = invMassA + (invIA * rnAs[p]).Dot(rnAs[p]) + invMassB + (invIB * rnBs[p]).Dot(rnBs[p]);
                        if (wN > 1e-6f) {
                            targetDvNs[p] = vnTarget - vn;
                            jNs[p] = targetDvNs[p] / wN;
                            activeN++;
                        }
                    }
                }

                if (activeN > 0) {
                    for (int p = 0; p < manifold.pointCount; ++p) {
                        if (jNs[p] <= 0.0f) continue;
                        Vec3 J = normal * jNs[p];
                        sumJ += J;
                        sumTauA += rAs[p].Cross(J);
                        sumTauB += rBs[p].Cross(J);
                    }
                    if (activeN > 1) {
                        Vec3 dwAEst = (!sA.fixedRotation) ? (invIA * sumTauA) : Vec3::Zero();
                        Vec3 dwBEst = (!sB.fixedRotation) ? (invIB * sumTauB) : Vec3::Zero();
                        Real linDv = (invMassA + invMassB) * sumJ.Dot(normal);
                        Real maxRatio = 1.0f;
                        for (int p = 0; p < manifold.pointCount; ++p) {
                            if (jNs[p] <= 0.0f) continue;
                            Real actualDv = linDv + dwAEst.Dot(rnAs[p]) + dwBEst.Dot(rnBs[p]);
                            if (actualDv > targetDvNs[p]) {
                                maxRatio = std::max(maxRatio, actualDv / targetDvNs[p]);
                            }
                        }
                        Real scale = 1.0f / maxRatio;
                        sumJ *= scale;
                        sumTauA *= scale;
                        sumTauB *= scale;
                    }

                    if (movA && invMassA > 0.0f) {
                        movA->Velocity -= sumJ * invMassA;
                        if (!sA.fixedRotation) {
                            movA->AngularVelocity -= invIA * sumTauA;
                        }
                    }
                    if (movB && invMassB > 0.0f) {
                        movB->Velocity += sumJ * invMassB;
                        if (!sB.fixedRotation) {
                            movB->AngularVelocity += invIB * sumTauB;
                        }
                    }
                }
            }

            // Simultaneous velocity-level dynamic Coulomb friction
            if (manifold.dynamicFriction > 0.0f) {
                Vec3 vA = (movA && invMassA > 0.0f) ? movA->Velocity : Vec3::Zero();
                Vec3 wA = (movA && invMassA > 0.0f) ? movA->AngularVelocity : Vec3::Zero();
                Vec3 vB = (movB && invMassB > 0.0f) ? movB->Velocity : Vec3::Zero();
                Vec3 wB = (movB && invMassB > 0.0f) ? movB->AngularVelocity : Vec3::Zero();

                if ((vA.MagnitudeSquared() + wA.MagnitudeSquared() + vB.MagnitudeSquared() + wB.MagnitudeSquared()) > 1e-10f) {
                    Vec3 sumJt = Vec3::Zero();
                    Vec3 sumTauA = Vec3::Zero();
                    Vec3 sumTauB = Vec3::Zero();
                    Real sumInvWT = 0.0f;
                    int activeT = 0;

                    for (int p = 0; p < manifold.pointCount; ++p) {
                        const ContactPoint3D& cp = manifold.points[p];
                        if (cp.normalImpulse <= 0.0f) continue;

                        const Vec3& rA = rAs[p];
                        const Vec3& rB = rBs[p];

                        Vec3 vRel = (vB + wB.Cross(rB)) - (vA + wA.Cross(rA));
                        Vec3 vTan = vRel - normal * vRel.Dot(normal);
                        Real vTanMag = vTan.Magnitude();

                        if (vTanMag > 1e-5f) {
                            Vec3 tDir = vTan / vTanMag;
                            Vec3 rtA = rA.Cross(tDir);
                            Vec3 rtB = rB.Cross(tDir);
                            Real wT = invMassA + (invIA * rtA).Dot(rtA) + invMassB + (invIB * rtB).Dot(rtB);

                            if (wT > 1e-6f) {
                                Real fn = cp.normalImpulse * invDt;
                                Real maxJt = manifold.dynamicFriction * fn;
                                Real jT = std::min(vTanMag / wT, maxJt);
                                Vec3 Jt = tDir * jT;
                                sumJt += Jt;
                                sumTauA += rA.Cross(Jt);
                                sumTauB += rB.Cross(Jt);
                                sumInvWT += 1.0f / wT;
                                activeT++;
                            }
                        }
                    }

                    if (activeT > 0) {
                        Real maxLinearFactorT = (invMassA + invMassB) * sumInvWT;
                        Real relaxT = (maxLinearFactorT > 1.0f) ? (1.0f / maxLinearFactorT) : 1.0f;
                        sumJt *= relaxT;
                        sumTauA *= relaxT;
                        sumTauB *= relaxT;

                        if (movA && invMassA > 0.0f) {
                            movA->Velocity += sumJt * invMassA;
                            if (!sA.fixedRotation) {
                                movA->AngularVelocity += invIA * sumTauA;
                            }
                        }
                        if (movB && invMassB > 0.0f) {
                            movB->Velocity -= sumJt * invMassB;
                            if (!sB.fixedRotation) {
                                movB->AngularVelocity -= invIB * sumTauB;
                            }
                        }
                    }
                }
            }
        }
    }

    void PhysicsSystem3D::UpdateSleeping(Real dt) {
        const Real threshSq = SleepVelocityThreshold * SleepVelocityThreshold;
        const size_t awakeCount = m_awakeSlots.size();

        for (size_t i = 0; i < awakeCount; ++i) {
            const BodySolveSlot& s = m_bodyCache[m_awakeSlots[i]];
            RigidBody3DComponent& rb = *s.rb;
            if (!rb.AllowSleep) continue;

            Movement3DComponent& mov = *s.mov;
            Real speedSq = mov.Velocity.MagnitudeSquared() + mov.AngularVelocity.MagnitudeSquared();

            if (speedSq < threshSq) {
                rb.SleepTimer += dt;
                if (rb.SleepTimer >= SleepTimeThreshold) {
                    rb.IsSleeping = true;
                    mov.Velocity = Vec3::Zero();
                    mov.AngularVelocity = Vec3::Zero();
                }
            } else {
                rb.SleepTimer = 0.0f;
            }
        }
    }

    bool PhysicsSystem3D::Raycast(EntityManager& em, const Vec3& origin, const Vec3& dir, Real maxDist, RaycastHit3D& outHit) {
        outHit.hit = false;
        outHit.distance = maxDist;

        Vec3 ndir = dir.Normalized();

        m_tree.Raycast(origin, ndir, maxDist, [&](uint32_t entity, Real hitT) {
            (void)hitT;
            if (!em.HasComponent<Collider3DComponent>(entity) || !em.HasComponent<Transform3DComponent>(entity)) {
                return outHit.distance;
            }

            const auto& trans = em.GetComponent<Transform3DComponent>(entity);
            const auto& col = em.GetComponent<Collider3DComponent>(entity);

            if (col.Type == Collider3DType::Sphere) {
                Vec3 center = trans.Position + trans.Orientation.Rotate(col.CenterOffset);
                Real radius = col.Data.Radius * trans.Scale.x;
                Vec3 oc = origin - center;
                Real b = oc.Dot(ndir);
                Real c = oc.Dot(oc) - radius * radius;
                Real disc = b * b - c;
                if (disc >= 0.0f) {
                    Real t = -b - std::sqrt(disc);
                    if (t >= 0.0f && t < outHit.distance) {
                        outHit.hit = true;
                        outHit.entity = entity;
                        outHit.distance = t;
                        outHit.point = origin + ndir * t;
                        outHit.normal = (outHit.point - center).Normalized();
                        return t;
                    }
                }
            } else if (col.Type == Collider3DType::Box) {
                // Exact Oriented Bounding Box (OBB) slab raycast in box local space
                Vec3 boxCenter = trans.Position + trans.Orientation.Rotate(col.CenterOffset);
                Quat boxRot = trans.Orientation * col.OrientationOffset;
                Vec3 h = col.Data.BoxHalfExtents * trans.Scale;

                Vec3 localOrigin = boxRot.Unrotate(origin - boxCenter);
                Vec3 localDir = boxRot.Unrotate(ndir);

                Real tmin = 0.0f;
                Real tmax = outHit.distance;
                int hitAxis = -1;
                Real hitSign = 1.0f;

                bool ok = true;
                for (int i = 0; i < 3; ++i) {
                    if (std::abs(localDir[i]) < 1e-7f) {
                        if (localOrigin[i] < -h[i] || localOrigin[i] > h[i]) {
                            ok = false;
                            break;
                        }
                    } else {
                        Real invD = 1.0f / localDir[i];
                        Real t1 = (-h[i] - localOrigin[i]) * invD;
                        Real t2 = ( h[i] - localOrigin[i]) * invD;
                        Real s1 = -1.0f;
                        if (t1 > t2) {
                            std::swap(t1, t2);
                            s1 = 1.0f;
                        }
                        if (t1 > tmin) {
                            tmin = t1;
                            hitAxis = i;
                            hitSign = s1;
                        }
                        tmax = std::min(tmax, t2);
                        if (tmin > tmax) {
                            ok = false;
                            break;
                        }
                    }
                }

                if (ok && tmin >= 0.0f && tmin < outHit.distance) {
                    Vec3 localNormal = Vec3::Zero();
                    if (hitAxis >= 0) {
                        localNormal[hitAxis] = hitSign;
                    } else {
                        // Ray started inside box: push out along closest face
                        Vec3 localHit = localOrigin + localDir * tmin;
                        Real dx = std::abs(h.x - std::abs(localHit.x));
                        Real dy = std::abs(h.y - std::abs(localHit.y));
                        Real dz = std::abs(h.z - std::abs(localHit.z));
                        if (dx <= dy && dx <= dz) localNormal.x = (localHit.x >= 0.0f) ? 1.0f : -1.0f;
                        else if (dy <= dz) localNormal.y = (localHit.y >= 0.0f) ? 1.0f : -1.0f;
                        else localNormal.z = (localHit.z >= 0.0f) ? 1.0f : -1.0f;
                    }
                    outHit.hit = true;
                    outHit.entity = entity;
                    outHit.distance = tmin;
                    outHit.point = origin + ndir * tmin;
                    outHit.normal = boxRot.Rotate(localNormal).Normalized();
                    return tmin;
                }
            } else if (col.Type == Collider3DType::Plane) {
                Quat planeRot = trans.Orientation * col.OrientationOffset;
                Vec3 planeNormal = planeRot.Rotate(col.Data.PlaneNormal).Normalized();
                Vec3 planePos = trans.Position + planeRot.Rotate(col.CenterOffset);
                Real planeDist = planeNormal.Dot(planePos) + col.Data.PlaneDistance;
                Real denom = planeNormal.Dot(ndir);
                if (std::abs(denom) > 1e-6f) {
                    Real t = (planeDist - planeNormal.Dot(origin)) / denom;
                    if (t >= 0.0f && t < outHit.distance) {
                        outHit.hit = true;
                        outHit.entity = entity;
                        outHit.distance = t;
                        outHit.point = origin + ndir * t;
                        outHit.normal = (denom < 0.0f) ? planeNormal : -planeNormal;
                        return t;
                    }
                }
            } else if (col.Type == Collider3DType::Capsule) {
                // Analytical ray vs capsule (infinite cylinder + 2 hemispherical end caps)
                Vec3 capCenter = trans.Position + trans.Orientation.Rotate(col.CenterOffset);
                Quat capRot = trans.Orientation * col.OrientationOffset;
                Real r = col.Data.Radius * trans.Scale.x;
                Real halfH = col.Data.HalfHeight * trans.Scale.y;

                Vec3 lo = capRot.Unrotate(origin - capCenter);
                Vec3 ld = capRot.Unrotate(ndir);

                Real bestT = outHit.distance;
                Vec3 bestLocalN = Vec3(0, 1, 0);
                bool hitCap = false;

                // Cylinder side: x^2 + z^2 = r^2, |y| <= halfH
                Real a = ld.x * ld.x + ld.z * ld.z;
                Real b = 2.0f * (lo.x * ld.x + lo.z * ld.z);
                Real c = lo.x * lo.x + lo.z * lo.z - r * r;
                Real disc = b * b - 4.0f * a * c;
                if (a > 1e-7f && disc >= 0.0f) {
                    Real t = (-b - std::sqrt(disc)) / (2.0f * a);
                    if (t >= 0.0f && t < bestT) {
                        Vec3 p = lo + ld * t;
                        if (p.y >= -halfH && p.y <= halfH) {
                            bestT = t;
                            bestLocalN = Vec3(p.x, 0.0f, p.z).Normalized();
                            hitCap = true;
                        }
                    }
                }
                // Two spherical end caps at y = +halfH and y = -halfH
                for (int end = 0; end < 2; ++end) {
                    Vec3 sc(0.0f, end == 0 ? halfH : -halfH, 0.0f);
                    Vec3 oc = lo - sc;
                    Real bs = oc.Dot(ld);
                    Real cs = oc.Dot(oc) - r * r;
                    Real ds = bs * bs - cs;
                    if (ds >= 0.0f) {
                        Real t = -bs - std::sqrt(ds);
                        if (t >= 0.0f && t < bestT) {
                            bestT = t;
                            bestLocalN = ((lo + ld * t) - sc).Normalized();
                            hitCap = true;
                        }
                    }
                }

                if (hitCap) {
                    outHit.hit = true;
                    outHit.entity = entity;
                    outHit.distance = bestT;
                    outHit.point = origin + ndir * bestT;
                    outHit.normal = capRot.Rotate(bestLocalN).Normalized();
                    return bestT;
                }
            }
            return outHit.distance;
        });

        return outHit.hit;
    }

}
