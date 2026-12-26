#pragma once

/**
 * @file Components3D.h
 * @brief Plain-data 3D ECS component structs for Velox 3D physics.
 */

#include "../math/Vec3.h"
#include "../math/Quat.h"
#include "../math/Mat3.h"
#include "../math/AABB3D.h"
#include <vector>

namespace Velox {

    // -------------------------------------------------------------------------
    // Core 3D Physics Components
    // -------------------------------------------------------------------------

    /// 3D World-space location, orientation quaternion, and scale of an entity.
    struct Transform3DComponent {
        Vec3 Position = Vec3::Zero();
        Quat Orientation = Quat::Identity();
        Vec3 Scale = Vec3(1.0f, 1.0f, 1.0f);
    };

    /**
     * @brief Dynamic 3D motion state for physics integration.
     *
     * Stores linear and angular velocities, accumulated forces/torques, and
     * XPBD solver states (PrevPosition, PrevOrientation) for accurate sub-step integration.
     */
    struct Movement3DComponent {
        Vec3 Velocity = Vec3::Zero();
        Vec3 AngularVelocity = Vec3::Zero();
        Vec3 Force = Vec3::Zero();
        Vec3 Torque = Vec3::Zero();

        Real LinearDamping  = 0.05f; ///< Linear velocity decay (air resistance)
        Real AngularDamping = 0.05f; ///< Angular velocity decay

        // XPBD solver state — updated every sub-step
        Vec3 PrevPosition = Vec3::Zero();
        Quat PrevOrientation = Quat::Identity();

        // Snapshot of pre-integration velocities for restitution gating
        Vec3 PrevVelocity = Vec3::Zero();
        Vec3 PrevAngularVelocity = Vec3::Zero();

        // Snapshot of unconstrained predicted pose for cancellation-free velocity derivation
        Vec3 PredictedPosition = Vec3::Zero();
        Quat PredictedOrientation = Quat::Identity();
    };

    /**
     * @brief 3D Mass and inertia tensor properties of a rigid body.
     */
    struct RigidBody3DComponent {
        Real Mass = 1.0f;
        Real InverseMass = 1.0f;

        Mat3 LocalInertia = Mat3::Identity();
        Mat3 LocalInertiaInv = Mat3::Identity();
        Mat3 WorldInertiaInv = Mat3::Identity(); ///< Dynamically computed: R * LocalInertiaInv * R^T

        bool IsStatic = false;
        bool FixedRotation = false; ///< When true, world angular velocity is locked to zero

        Real GravityScale = 1.0f;

        // --- Sleep State ---
        bool IsSleeping = false;
        Real SleepTimer = 0.0f;   ///< Consecutive seconds below sleep threshold
        bool AllowSleep = true;   ///< Opt-out per body

        /// Helper to configure mass and calculate default box/sphere inertia
        void SetMass(Real mass, const Mat3& localInertia) {
            Mass = mass;
            if (mass > 0.0f && !IsStatic) {
                InverseMass = 1.0f / mass;
                LocalInertia = localInertia;
                LocalInertiaInv = localInertia.Inverse();
                WorldInertiaInv = LocalInertiaInv;
            } else {
                Mass = 0.0f;
                InverseMass = 0.0f;
                LocalInertia = Mat3();
                LocalInertiaInv = Mat3();
                WorldInertiaInv = Mat3();
                IsStatic = true;
            }
        }
    };

    /// Safe inverse mass helper: strictly 0 when null or static
    inline Real EffectiveInvMass(const RigidBody3DComponent* rb) {
        return (rb && !rb->IsStatic) ? rb->InverseMass : 0.0f;
    }

    /// Safe world inverse inertia helper: strictly zero matrix when null, static, or fixed-rotation
    inline Mat3 EffectiveInvInertia(const RigidBody3DComponent* rb) {
        return (rb && !rb->IsStatic && !rb->FixedRotation) ? rb->WorldInertiaInv : Mat3();
    }

    /// Surface physical material properties in 3D.
    struct PhysicalMaterial3DComponent {
        Real StaticFriction   = 0.5f;
        Real DynamicFriction  = 0.3f;
        Real Restitution      = 0.3f; ///< 0 = inelastic, 1 = perfectly elastic
        Real RollingFriction  = 0.01f;
    };

    // -------------------------------------------------------------------------
    // 3D Collider Components
    // -------------------------------------------------------------------------

    enum class Collider3DType {
        Sphere,
        Box,
        Capsule,
        Cylinder,
        Plane,
        ConvexMesh
    };

    /**
     * @brief 3D Collision shape description.
     */
    struct Collider3DComponent {
        Collider3DType Type = Collider3DType::Box;
        Vec3 CenterOffset = Vec3::Zero();
        Quat OrientationOffset = Quat::Identity();
        bool IsSensor = false;
        int GroupId = -1; ///< -1 = collide with all. If >= 0, entities sharing GroupId do not collide.

        struct {
            Vec3 BoxHalfExtents = Vec3(0.5f, 0.5f, 0.5f);
            Real Radius = 0.5f;
            Real HalfHeight = 0.5f; // Along Y axis for Capsule / Cylinder
            Vec3 PlaneNormal = Vec3(0, 1, 0);
            Real PlaneDistance = 0.0f;
        } Data;

        /// Vertex buffer for ConvexMesh shapes
        std::vector<Vec3> Vertices;

        /// Cached broadphase Fat-AABB
        AABB3D CachedAABB;

        /// Compute local-space tight AABB around this collider shape
        AABB3D ComputeLocalAABB() const {
            switch (Type) {
                case Collider3DType::Sphere:
                    return AABB3D::FromCenterExtents(CenterOffset, Vec3(Data.Radius));
                case Collider3DType::Box:
                    return AABB3D::FromCenterExtents(CenterOffset, Data.BoxHalfExtents);
                case Collider3DType::Capsule:
                    return AABB3D::FromCenterExtents(
                        CenterOffset,
                        Vec3(Data.Radius, Data.HalfHeight + Data.Radius, Data.Radius)
                    );
                case Collider3DType::Cylinder:
                    return AABB3D::FromCenterExtents(
                        CenterOffset,
                        Vec3(Data.Radius, Data.HalfHeight, Data.Radius)
                    );
                case Collider3DType::Plane:
                    return AABB3D(Vec3(-10000.0f), Vec3(10000.0f));
                case Collider3DType::ConvexMesh: {
                    AABB3D aabb;
                    for (const auto& v : Vertices) {
                        aabb.Encapsulate(CenterOffset + OrientationOffset.Rotate(v));
                    }
                    return aabb;
                }
                default:
                    return AABB3D::FromCenterExtents(CenterOffset, Vec3(0.5f));
            }
        }

        /// Compute world-space AABB given transform
        AABB3D ComputeWorldAABB(const Transform3DComponent& transform) const {
            if (Type == Collider3DType::Plane) {
                return AABB3D(Vec3(-10000.0f), Vec3(10000.0f));
            }
            if (Type == Collider3DType::Sphere) {
                Vec3 worldCenter = (CenterOffset.MagnitudeSquared() > 0.0f)
                    ? (transform.Position + transform.Orientation.Rotate(CenterOffset))
                    : transform.Position;
                return AABB3D::FromCenterExtents(worldCenter, Vec3(Data.Radius * transform.Scale.x));
            }
            if (Type == Collider3DType::Box) {
                Vec3 h(
                    Data.BoxHalfExtents.x * transform.Scale.x,
                    Data.BoxHalfExtents.y * transform.Scale.y,
                    Data.BoxHalfExtents.z * transform.Scale.z
                );
                Quat q = (OrientationOffset.w == 1.0f && OrientationOffset.x == 0.0f &&
                          OrientationOffset.y == 0.0f && OrientationOffset.z == 0.0f)
                    ? transform.Orientation
                    : (transform.Orientation * OrientationOffset);
                Vec3 worldCenter = (CenterOffset.MagnitudeSquared() > 0.0f)
                    ? (transform.Position + transform.Orientation.Rotate(CenterOffset * transform.Scale))
                    : transform.Position;
                Mat3 R = q.ToRotationMatrix();
                Vec3 worldH(
                    std::abs(R.m[0][0]) * h.x + std::abs(R.m[0][1]) * h.y + std::abs(R.m[0][2]) * h.z,
                    std::abs(R.m[1][0]) * h.x + std::abs(R.m[1][1]) * h.y + std::abs(R.m[1][2]) * h.z,
                    std::abs(R.m[2][0]) * h.x + std::abs(R.m[2][1]) * h.y + std::abs(R.m[2][2]) * h.z
                );
                return AABB3D(worldCenter - worldH, worldCenter + worldH);
            }
            AABB3D localAABB = ComputeLocalAABB();
            Vec3 scaledCenter = localAABB.Center() * transform.Scale;
            Vec3 scaledHalfExtents = localAABB.HalfExtents() * transform.Scale;
            AABB3D scaledLocal = AABB3D::FromCenterExtents(scaledCenter, scaledHalfExtents);
            return scaledLocal.Transformed(transform.Position, transform.Orientation * OrientationOffset);
        }
    };

    // -------------------------------------------------------------------------
    // 3D Soft Body Pneumatic Pressure / Signed-Volume Constraint
    // -------------------------------------------------------------------------

    struct PressureVolume3DComponent {
        std::vector<uint32_t> Nodes;
        std::vector<int> TriIndices;
        Real RestVolume = 1.0f;
        Real PressureRatio = 1.05f;
        Real Compliance = 0.0001f;
        Real Lambda = 0.0f;
    };

    // -------------------------------------------------------------------------
    // 3D Gameplay & Field Dynamics
    // -------------------------------------------------------------------------

    enum class ForceField3DType {
        Inward,       ///< Gravitational well / attractor
        Outward,      ///< Repulsor / blast wave
        Vortex        ///< Rotational vortex around an axis
    };

    struct ForceField3DComponent {
        ForceField3DType Type = ForceField3DType::Inward;
        Vec3 Axis = Vec3(0, 1, 0); ///< For vortex fields
        Real Strength = 100.0f;
        Real Radius = 10.0f;
    };

}
