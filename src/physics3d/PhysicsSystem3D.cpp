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

    static inline void WakeBody(RigidBody3DComponent* rb) {
        if (rb && !rb->IsStatic && rb->IsSleeping) {
            rb->IsSleeping = false;
            rb->SleepTimer = 0.0f;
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

        for (int sub = 0; sub < SubSteps; ++sub) {
            // 1. Velocity integration & position prediction
            IntegrateVelocities(em, dtSub);

            // 2. Incremental broadphase BVH update (fat-AABB cached)
            UpdateBroadphase(em, dtSub);

            // 3. Collision detection & sleep wake-up propagation
            DetectCollisions(em);

            // 4. XPBD position, joint, pressure & friction constraint resolution
            SolvePositionsXPBD(em, dtSub);

            // 5. Velocity derivation, exact restitution & dynamic friction
            UpdateVelocitiesAndRestitution(em, dtSub);
        }

        // Clear accumulated frame forces/torques after all substeps have integrated them
        const auto& movEntities = em.GetEntitiesWithComponent<Movement3DComponent>();
        for (EntityID e : movEntities) {
            auto& mov = em.GetComponent<Movement3DComponent>(e);
            mov.Force = Vec3::Zero();
            mov.Torque = Vec3::Zero();
        }

        // 6. Update sleeping states
        if (EnableSleeping) {
            UpdateSleeping(em, dt);
        }
    }

    void PhysicsSystem3D::IntegrateVelocities(EntityManager& em, Real dtSub) {
        const auto& entities = em.GetEntitiesWithComponent<Transform3DComponent>();

        for (EntityID e : entities) {
            if (!em.HasComponent<Movement3DComponent>(e) || !em.HasComponent<RigidBody3DComponent>(e)) continue;

            auto& trans = em.GetComponent<Transform3DComponent>(e);
            auto& mov = em.GetComponent<Movement3DComponent>(e);
            auto& rb = em.GetComponent<RigidBody3DComponent>(e);

            if (rb.IsStatic) {
                mov.Velocity = Vec3::Zero();
                mov.AngularVelocity = Vec3::Zero();
                continue;
            }

            // Wake body if external force or torque is applied
            if (rb.IsSleeping && (mov.Force.MagnitudeSquared() > 1e-6f || mov.Torque.MagnitudeSquared() > 1e-6f)) {
                rb.IsSleeping = false;
                rb.SleepTimer = 0.0f;
            }

            if (rb.IsSleeping) continue;

            // Snapshot previous sub-step state for XPBD
            mov.PrevPosition = trans.Position;
            mov.PrevOrientation = trans.Orientation;

            Real invMass = EffectiveInvMass(&rb);

            // Integrate linear forces and gravity
            Vec3 accel = Gravity * rb.GravityScale + mov.Force * invMass;
            mov.Velocity += accel * dtSub;

            // Integrate torque and update world inertia tensor
            rb.WorldInertiaInv = Mat3::TransformInertiaInv(rb.LocalInertiaInv, trans.Orientation.ToRotationMatrix());
            if (!rb.FixedRotation) {
                mov.AngularVelocity += (rb.WorldInertiaInv * mov.Torque) * dtSub;
            } else {
                mov.AngularVelocity = Vec3::Zero();
            }

            // Linear and angular damping
            mov.Velocity = mov.Velocity * (1.0f / (1.0f + mov.LinearDamping * dtSub));
            mov.AngularVelocity = mov.AngularVelocity * (1.0f / (1.0f + mov.AngularDamping * dtSub));

            // Snapshot pre-solve velocities (after external forces/gravity, before contact projection)
            mov.PrevVelocity = mov.Velocity;
            mov.PrevAngularVelocity = mov.AngularVelocity;

            // Position & Orientation prediction
            trans.Position += mov.Velocity * dtSub;
            if (!rb.FixedRotation) {
                trans.Orientation.IntegrateAngularVelocity(mov.AngularVelocity, dtSub);
                rb.WorldInertiaInv = Mat3::TransformInertiaInv(rb.LocalInertiaInv, trans.Orientation.ToRotationMatrix());
            }
        }
    }

    void PhysicsSystem3D::UpdateBroadphase(EntityManager& em, Real dtHint) {
        const auto& entities = em.GetEntitiesWithComponent<Collider3DComponent>();

        m_broadphaseStamp++;
        if (m_broadphaseStamp == 0) {
            std::fill(m_entityStamp.begin(), m_entityStamp.end(), 0u);
            m_broadphaseStamp = 1;
        }

        m_activeEntities.clear();
        m_activeEntities.reserve(entities.size());

        for (EntityID e : entities) {
            if (!em.HasComponent<Transform3DComponent>(e)) continue;
            const auto& trans = em.GetComponent<Transform3DComponent>(e);
            auto& col = em.GetComponent<Collider3DComponent>(e);

            AABB3D worldAABB = col.ComputeWorldAABB(trans);
            col.CachedAABB = worldAABB;

            if (e >= m_entityToLeaf.size()) {
                size_t newSize = std::max<size_t>(e + 64, m_entityToLeaf.size() * 2);
                m_entityToLeaf.resize(newSize, DynamicTree3D::NullNode);
                m_entityStamp.resize(newSize, 0u);
            }

            if (m_entityToLeaf[e] == DynamicTree3D::NullNode) {
                m_entityToLeaf[e] = m_tree.InsertLeaf(e, worldAABB);
            } else {
                Vec3 disp = Vec3::Zero();
                if (em.HasComponent<Movement3DComponent>(e)) {
                    disp = em.GetComponent<Movement3DComponent>(e).Velocity * dtHint;
                }
                m_tree.MoveLeaf(m_entityToLeaf[e], worldAABB, disp);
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
            }
        }
        m_prevTrackedEntities = m_activeEntities;
    }

    void PhysicsSystem3D::DetectCollisions(EntityManager& em) {
        m_manifolds.clear();

        // Query broadphase BVH tree for pairwise overlaps
        for (size_t i = 0; i < m_activeEntities.size(); ++i) {
            uint32_t entityA = m_activeEntities[i];
            const auto& transA = em.GetComponent<Transform3DComponent>(entityA);
            const auto& colA = em.GetComponent<Collider3DComponent>(entityA);
            const auto* matA = em.HasComponent<PhysicalMaterial3DComponent>(entityA) ? &em.GetComponent<PhysicalMaterial3DComponent>(entityA) : nullptr;
            auto* rbA = em.HasComponent<RigidBody3DComponent>(entityA) ? &em.GetComponent<RigidBody3DComponent>(entityA) : nullptr;
            bool isStaticA = !rbA || rbA->IsStatic;
            bool isSleepA = rbA && rbA->IsSleeping;

            m_tree.Query(colA.CachedAABB, [&](uint32_t entityB) {
                if (entityA >= entityB) return true; // Avoid duplicates and self-collision

                auto* rbB = em.HasComponent<RigidBody3DComponent>(entityB) ? &em.GetComponent<RigidBody3DComponent>(entityB) : nullptr;
                bool isStaticB = !rbB || rbB->IsStatic;
                if (isStaticA && isStaticB) return true; // Skip static-static collisions

                bool isSleepB = rbB && rbB->IsSleeping;
                if ((isStaticA || isSleepA) && (isStaticB || isSleepB)) return true; // Skip sleeping/static pairs

                const auto& transB = em.GetComponent<Transform3DComponent>(entityB);
                const auto& colB = em.GetComponent<Collider3DComponent>(entityB);
                const auto* matB = em.HasComponent<PhysicalMaterial3DComponent>(entityB) ? &em.GetComponent<PhysicalMaterial3DComponent>(entityB) : nullptr;

                ContactManifold3D manifold;
                if (CollisionDispatch3D::Collide(entityA, colA, transA, matA, entityB, colB, transB, matB, manifold)) {
                    if (manifold.pointCount > 0) {
                        // Wake sleeping body when hit by an awake dynamic body
                        if (!manifold.isSensor) {
                            if (!isStaticA && !isSleepA && isSleepB) WakeBody(rbB);
                            if (!isStaticB && !isSleepB && isSleepA) WakeBody(rbA);
                        }
                        m_manifolds.push_back(manifold);
                    }
                }
                return true;
            });
        }
    }

    void PhysicsSystem3D::SolvePressureConstraints(EntityManager& em, Real dtSub) {
        const auto& pressureEntities = em.GetEntitiesWithComponent<PressureVolume3DComponent>();
        if (pressureEntities.empty()) return;

        std::vector<Vec3> relPos;
        std::vector<Vec3> grads;
        std::vector<Real> invMasses;

        for (EntityID pId : pressureEntities) {
            auto& pv = em.GetComponent<PressureVolume3DComponent>(pId);
            size_t nCount = pv.Nodes.size();
            if (nCount < 4 || pv.TriIndices.size() < 12) continue;

            relPos.resize(nCount);
            grads.assign(nCount, Vec3::Zero());
            invMasses.resize(nCount);

            // Compute centroid for translation-invariant signed volume
            Vec3 centroid = Vec3::Zero();
            for (size_t i = 0; i < nCount; ++i) {
                EntityID nid = pv.Nodes[i];
                if (!em.HasComponent<Transform3DComponent>(nid)) {
                    relPos[i] = Vec3::Zero();
                    invMasses[i] = 0.0f;
                    continue;
                }
                const auto& t = em.GetComponent<Transform3DComponent>(nid);
                relPos[i] = t.Position;
                centroid += t.Position;
                auto* rb = em.HasComponent<RigidBody3DComponent>(nid) ? &em.GetComponent<RigidBody3DComponent>(nid) : nullptr;
                invMasses[i] = EffectiveInvMass(rb);
            }
            centroid = centroid / static_cast<Real>(nCount);
            for (size_t i = 0; i < nCount; ++i) {
                relPos[i] -= centroid;
            }

            // Compute current signed volume & vertex gradients
            Real currentVol = 0.0f;
            for (size_t t = 0; t + 2 < pv.TriIndices.size(); t += 3) {
                int i0 = pv.TriIndices[t];
                int i1 = pv.TriIndices[t + 1];
                int i2 = pv.TriIndices[t + 2];
                if (i0 < 0 || i1 < 0 || i2 < 0 ||
                    i0 >= (int)nCount || i1 >= (int)nCount || i2 >= (int)nCount) continue;

                const Vec3& p0 = relPos[i0];
                const Vec3& p1 = relPos[i1];
                const Vec3& p2 = relPos[i2];

                currentVol += p0.Cross(p1).Dot(p2) * (1.0f / 6.0f);
                grads[i0] += p1.Cross(p2) * (1.0f / 6.0f);
                grads[i1] += p2.Cross(p0) * (1.0f / 6.0f);
                grads[i2] += p0.Cross(p1) * (1.0f / 6.0f);
            }

            Real targetVol = pv.RestVolume * pv.PressureRatio;
            Real C = currentVol - targetVol;

            Real denom = 0.0f;
            for (size_t i = 0; i < nCount; ++i) {
                denom += invMasses[i] * grads[i].MagnitudeSquared();
            }

            Real alpha = pv.Compliance / (dtSub * dtSub);
            if (denom + alpha > 1e-7f) {
                Real deltaLambda = -(C + alpha * pv.Lambda) / (denom + alpha);
                pv.Lambda += deltaLambda;

                for (size_t i = 0; i < nCount; ++i) {
                    if (invMasses[i] > 0.0f) {
                        auto& t = em.GetComponent<Transform3DComponent>(pv.Nodes[i]);
                        t.Position += grads[i] * (invMasses[i] * deltaLambda);
                    }
                }
            }
        }
    }

    void PhysicsSystem3D::SolvePositionsXPBD(EntityManager& em, Real dtSub) {
        // 1. Solve XPBD Joint Constraints
        const auto& jointEntities = em.GetEntitiesWithComponent<Joint3DComponent>();
        for (EntityID jId : jointEntities) {
            auto& joint = em.GetComponent<Joint3DComponent>(jId);
            JointSolver3D::SolveJoint(em, joint, dtSub);
        }

        // 2. Solve Soft Body Pressure / Volume Constraints
        SolvePressureConstraints(em, dtSub);

        // 3. Solve Contact Constraints (live signed separation C_n)
        for (auto& manifold : m_manifolds) {
            if (manifold.isSensor) continue;

            uint32_t eA = manifold.entityA;
            uint32_t eB = manifold.entityB;

            auto* transA = em.HasComponent<Transform3DComponent>(eA) ? &em.GetComponent<Transform3DComponent>(eA) : nullptr;
            auto* transB = em.HasComponent<Transform3DComponent>(eB) ? &em.GetComponent<Transform3DComponent>(eB) : nullptr;
            auto* rbA = em.HasComponent<RigidBody3DComponent>(eA) ? &em.GetComponent<RigidBody3DComponent>(eA) : nullptr;
            auto* rbB = em.HasComponent<RigidBody3DComponent>(eB) ? &em.GetComponent<RigidBody3DComponent>(eB) : nullptr;
            auto* movA = em.HasComponent<Movement3DComponent>(eA) ? &em.GetComponent<Movement3DComponent>(eA) : nullptr;
            auto* movB = em.HasComponent<Movement3DComponent>(eB) ? &em.GetComponent<Movement3DComponent>(eB) : nullptr;

            if (!transA || !transB) continue;

            Real invMassA = EffectiveInvMass(rbA);
            Real invMassB = EffectiveInvMass(rbB);
            if (invMassA == 0.0f && invMassB == 0.0f) continue;

            Mat3 invIA = EffectiveInvInertia(rbA);
            Mat3 invIB = EffectiveInvInertia(rbB);

            Vec3 normal = manifold.normal;

            for (int p = 0; p < manifold.pointCount; ++p) {
                ContactPoint3D& cp = manifold.points[p];

                // Live world-space contact anchor positions
                Vec3 rA = transA->Orientation.Rotate(cp.localPointA);
                Vec3 rB = transB->Orientation.Rotate(cp.localPointB);
                Vec3 pA = transA->Position + rA;
                Vec3 pB = transB->Position + rB;

                // normal points A -> B, so penetration occurs when (pB - pA).Dot(normal) < 0
                Real C = (pB - pA).Dot(normal);
                if (C >= 0.0f) continue; // Already separated by an earlier contact point

                Real depth = -C;

                // Normal positional correction
                Vec3 rnA = rA.Cross(normal);
                Vec3 rnB = rB.Cross(normal);

                Real wA = invMassA + (invIA * rnA).Dot(rnA);
                Real wB = invMassB + (invIB * rnB).Dot(rnB);
                Real w = wA + wB;

                if (w > 1e-6f) {
                    Real deltaLambdaN = depth / w;
                    cp.normalImpulse += deltaLambdaN;

                    Vec3 P = normal * deltaLambdaN;

                    if (invMassA > 0.0f) {
                        transA->Position -= P * invMassA;
                        if (rbA && !rbA->FixedRotation) {
                            Vec3 dThetaA = ClampAngularDelta(-(invIA * (rA.Cross(P))));
                            transA->Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                            rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, transA->Orientation.ToRotationMatrix());
                            invIA = rbA->WorldInertiaInv;
                        }
                    }

                    if (invMassB > 0.0f) {
                        transB->Position += P * invMassB;
                        if (rbB && !rbB->FixedRotation) {
                            Vec3 dThetaB = ClampAngularDelta(invIB * (rB.Cross(P)));
                            transB->Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
                            rbB->WorldInertiaInv = Mat3::TransformInertiaInv(rbB->LocalInertiaInv, transB->Orientation.ToRotationMatrix());
                            invIB = rbB->WorldInertiaInv;
                        }
                    }
                }

                // Displacement-based XPBD static friction correction
                if (manifold.friction > 0.0f && cp.normalImpulse > 0.0f) {
                    rA = transA->Orientation.Rotate(cp.localPointA);
                    rB = transB->Orientation.Rotate(cp.localPointB);
                    pA = transA->Position + rA;
                    pB = transB->Position + rB;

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

                        Real wtA = invMassA + (invIA * rtA).Dot(rtA);
                        Real wtB = invMassB + (invIB * rtB).Dot(rtB);
                        Real wt = wtA + wtB;

                        if (wt > 1e-6f) {
                            Real deltaLambdaT = tanLen / wt;
                            Real maxFriction = manifold.friction * cp.normalImpulse;
                            if (deltaLambdaT > maxFriction) {
                                deltaLambdaT = maxFriction;
                            }

                            Vec3 Pt = tangent * deltaLambdaT;

                            if (invMassA > 0.0f) {
                                transA->Position += Pt * invMassA;
                                if (rbA && !rbA->FixedRotation) {
                                    Vec3 dThetaA = ClampAngularDelta(invIA * (rA.Cross(Pt)));
                                    transA->Orientation.IntegrateAngularVelocity(dThetaA, 1.0f);
                                    rbA->WorldInertiaInv = Mat3::TransformInertiaInv(rbA->LocalInertiaInv, transA->Orientation.ToRotationMatrix());
                                    invIA = rbA->WorldInertiaInv;
                                }
                            }
                            if (invMassB > 0.0f) {
                                transB->Position -= Pt * invMassB;
                                if (rbB && !rbB->FixedRotation) {
                                    Vec3 dThetaB = ClampAngularDelta(-(invIB * (rB.Cross(Pt))));
                                    transB->Orientation.IntegrateAngularVelocity(dThetaB, 1.0f);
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

    void PhysicsSystem3D::UpdateVelocitiesAndRestitution(EntityManager& em, Real dtSub) {
        Real invDt = 1.0f / dtSub;
        const auto& entities = em.GetEntitiesWithComponent<Transform3DComponent>();

        // 1. Derive velocities from XPBD positional/orientational displacements
        for (EntityID e : entities) {
            if (!em.HasComponent<Movement3DComponent>(e) || !em.HasComponent<RigidBody3DComponent>(e)) continue;

            auto& trans = em.GetComponent<Transform3DComponent>(e);
            auto& mov = em.GetComponent<Movement3DComponent>(e);
            const auto& rb = em.GetComponent<RigidBody3DComponent>(e);

            if (rb.IsStatic || rb.IsSleeping) continue;

            mov.Velocity = (trans.Position - mov.PrevPosition) * invDt;

            if (!rb.FixedRotation) {
                Quat dq = trans.Orientation * mov.PrevOrientation.Conjugate();
                if (dq.w < 0.0f) dq = Quat(-dq.w, -dq.x, -dq.y, -dq.z);
                mov.AngularVelocity = Vec3(dq.x, dq.y, dq.z) * (2.0f * invDt);
            } else {
                mov.AngularVelocity = Vec3::Zero();
            }
        }

        // 2. Exact XPBD Velocity Solve: Restitution (no double counting) + Dynamic Coulomb Friction
        for (const auto& manifold : m_manifolds) {
            if (manifold.isSensor) continue;

            uint32_t eA = manifold.entityA;
            uint32_t eB = manifold.entityB;

            auto* transA = em.HasComponent<Transform3DComponent>(eA) ? &em.GetComponent<Transform3DComponent>(eA) : nullptr;
            auto* transB = em.HasComponent<Transform3DComponent>(eB) ? &em.GetComponent<Transform3DComponent>(eB) : nullptr;
            auto* movA = em.HasComponent<Movement3DComponent>(eA) ? &em.GetComponent<Movement3DComponent>(eA) : nullptr;
            auto* movB = em.HasComponent<Movement3DComponent>(eB) ? &em.GetComponent<Movement3DComponent>(eB) : nullptr;
            auto* rbA = em.HasComponent<RigidBody3DComponent>(eA) ? &em.GetComponent<RigidBody3DComponent>(eA) : nullptr;
            auto* rbB = em.HasComponent<RigidBody3DComponent>(eB) ? &em.GetComponent<RigidBody3DComponent>(eB) : nullptr;

            if (!transA || !transB) continue;

            Real invMassA = EffectiveInvMass(rbA);
            Real invMassB = EffectiveInvMass(rbB);
            if (invMassA == 0.0f && invMassB == 0.0f) continue;

            Mat3 invIA = EffectiveInvInertia(rbA);
            Mat3 invIB = EffectiveInvInertia(rbB);
            const Vec3& normal = manifold.normal;

            for (int p = 0; p < manifold.pointCount; ++p) {
                const ContactPoint3D& cp = manifold.points[p];
                if (cp.normalImpulse <= 0.0f) continue;

                Vec3 rA = transA->Orientation.Rotate(cp.localPointA);
                Vec3 rB = transB->Orientation.Rotate(cp.localPointB);

                Vec3 vA = (movA && invMassA > 0.0f) ? movA->Velocity : Vec3::Zero();
                Vec3 wA = (movA && invMassA > 0.0f) ? movA->AngularVelocity : Vec3::Zero();
                Vec3 vB = (movB && invMassB > 0.0f) ? movB->Velocity : Vec3::Zero();
                Vec3 wB = (movB && invMassB > 0.0f) ? movB->AngularVelocity : Vec3::Zero();

                Vec3 vPrevA = (movA && invMassA > 0.0f) ? movA->PrevVelocity : Vec3::Zero();
                Vec3 wPrevA = (movA && invMassA > 0.0f) ? movA->PrevAngularVelocity : Vec3::Zero();
                Vec3 vPrevB = (movB && invMassB > 0.0f) ? movB->PrevVelocity : Vec3::Zero();
                Vec3 wPrevB = (movB && invMassB > 0.0f) ? movB->PrevAngularVelocity : Vec3::Zero();

                Vec3 vRel = (vB + wB.Cross(rB)) - (vA + wA.Cross(rA));
                Real vn = vRel.Dot(normal);

                Vec3 vRelPrev = (vPrevB + wPrevB.Cross(rB)) - (vPrevA + wPrevA.Cross(rA));
                Real vnPrev = vRelPrev.Dot(normal);

                // Target normal velocity: bounce if approaching faster than threshold, else 0
                Real e = (vnPrev < -1.0f) ? manifold.restitution : 0.0f;
                Real vnTarget = (vnPrev < 0.0f) ? (-e * vnPrev) : 0.0f;

                if (vn < vnTarget) {
                    Vec3 rnA = rA.Cross(normal);
                    Vec3 rnB = rB.Cross(normal);
                    Real wN = invMassA + (invIA * rnA).Dot(rnA) + invMassB + (invIB * rnB).Dot(rnB);

                    if (wN > 1e-6f) {
                        Real jN = (vnTarget - vn) / wN;
                        Vec3 J = normal * jN;

                        if (movA && invMassA > 0.0f) {
                            movA->Velocity -= J * invMassA;
                            if (rbA && !rbA->FixedRotation) {
                                movA->AngularVelocity -= invIA * rA.Cross(J);
                            }
                        }
                        if (movB && invMassB > 0.0f) {
                            movB->Velocity += J * invMassB;
                            if (rbB && !rbB->FixedRotation) {
                                movB->AngularVelocity += invIB * rB.Cross(J);
                            }
                        }
                    }
                }

                // Velocity-level dynamic Coulomb friction
                if (manifold.dynamicFriction > 0.0f) {
                    vA = (movA && invMassA > 0.0f) ? movA->Velocity : Vec3::Zero();
                    wA = (movA && invMassA > 0.0f) ? movA->AngularVelocity : Vec3::Zero();
                    vB = (movB && invMassB > 0.0f) ? movB->Velocity : Vec3::Zero();
                    wB = (movB && invMassB > 0.0f) ? movB->AngularVelocity : Vec3::Zero();

                    vRel = (vB + wB.Cross(rB)) - (vA + wA.Cross(rA));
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

                            if (movA && invMassA > 0.0f) {
                                movA->Velocity += Jt * invMassA;
                                if (rbA && !rbA->FixedRotation) {
                                    movA->AngularVelocity += invIA * rA.Cross(Jt);
                                }
                            }
                            if (movB && invMassB > 0.0f) {
                                movB->Velocity -= Jt * invMassB;
                                if (rbB && !rbB->FixedRotation) {
                                    movB->AngularVelocity -= invIB * rB.Cross(Jt);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    void PhysicsSystem3D::UpdateSleeping(EntityManager& em, Real dt) {
        const auto& entities = em.GetEntitiesWithComponent<RigidBody3DComponent>();

        for (EntityID e : entities) {
            if (!em.HasComponent<Movement3DComponent>(e)) continue;
            auto& mov = em.GetComponent<Movement3DComponent>(e);
            auto& rb = em.GetComponent<RigidBody3DComponent>(e);

            if (rb.IsStatic || !rb.AllowSleep) continue;

            Real speedSq = mov.Velocity.MagnitudeSquared() + mov.AngularVelocity.MagnitudeSquared();
            Real threshSq = SleepVelocityThreshold * SleepVelocityThreshold;

            if (speedSq < threshSq) {
                rb.SleepTimer += dt;
                if (rb.SleepTimer >= SleepTimeThreshold) {
                    rb.IsSleeping = true;
                    mov.Velocity = Vec3::Zero();
                    mov.AngularVelocity = Vec3::Zero();
                }
            } else {
                rb.SleepTimer = 0.0f;
                rb.IsSleeping = false;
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
