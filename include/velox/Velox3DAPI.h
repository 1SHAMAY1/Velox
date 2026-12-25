#pragma once

/**
 * @file Velox3DAPI.h
 * @brief Flat C ABI for embedding the Velox 3D physics engine from C, C++, C#, Rust, Python, etc.
 */

#include "Types.h"

#ifdef __cplusplus
extern "C" {
#endif

    /// Opaque handle to a 3D simulated world.
    typedef struct VeloxWorld3D VeloxWorld3D;

    // --- World Management ---

    /// Creates a new 3D simulation world with default gravity (0, -9.81, 0).
    VELOX_API VeloxWorld3D* Velox3D_CreateWorld();

    /// Destroys a 3D world and frees all its entities/components.
    VELOX_API void Velox3D_DestroyWorld(VeloxWorld3D* world);

    /// Advances the 3D simulation by `dt` seconds (sub-stepped with XPBD).
    VELOX_API void Velox3D_Step(VeloxWorld3D* world, float dt);

    /// Configures global gravity acceleration vector.
    VELOX_API void Velox3D_SetGravity(VeloxWorld3D* world, float gx, float gy, float gz);

    /// Sets the number of XPBD sub-steps per frame (default: 4 or 8).
    VELOX_API void Velox3D_SetSubSteps(VeloxWorld3D* world, int subSteps);

    // --- Entity Lifecycle ---

    VELOX_API Velox::EntityID Velox3D_CreateEntity(VeloxWorld3D* world);
    VELOX_API void Velox3D_DestroyEntity(VeloxWorld3D* world, Velox::EntityID entity);

    // --- Transforms & Motion ---

    VELOX_API void Velox3D_AddTransform(VeloxWorld3D* world, Velox::EntityID entity, float x, float y, float z, float qw, float qx, float qy, float qz);
    VELOX_API void Velox3D_GetTransform(VeloxWorld3D* world, Velox::EntityID entity, float* x, float* y, float* z, float* qw, float* qx, float* qy, float* qz);
    VELOX_API void Velox3D_SetPosition(VeloxWorld3D* world, Velox::EntityID entity, float x, float y, float z);
    VELOX_API void Velox3D_SetOrientation(VeloxWorld3D* world, Velox::EntityID entity, float qw, float qx, float qy, float qz);

    VELOX_API void Velox3D_AddMovement(VeloxWorld3D* world, Velox::EntityID entity);
    VELOX_API void Velox3D_SetVelocity(VeloxWorld3D* world, Velox::EntityID entity, float vx, float vy, float vz);
    VELOX_API void Velox3D_GetVelocity(VeloxWorld3D* world, Velox::EntityID entity, float* vx, float* vy, float* vz);
    VELOX_API void Velox3D_SetAngularVelocity(VeloxWorld3D* world, Velox::EntityID entity, float wx, float wy, float wz);
    VELOX_API void Velox3D_GetAngularVelocity(VeloxWorld3D* world, Velox::EntityID entity, float* wx, float* wy, float* wz);
    VELOX_API void Velox3D_ApplyForce(VeloxWorld3D* world, Velox::EntityID entity, float fx, float fy, float fz);
    VELOX_API void Velox3D_ApplyTorque(VeloxWorld3D* world, Velox::EntityID entity, float tx, float ty, float tz);
    VELOX_API void Velox3D_SetDamping(VeloxWorld3D* world, Velox::EntityID entity, float linearDamping, float angularDamping);

    // --- Rigid Body & Colliders ---

    VELOX_API void Velox3D_AddRigidBody(VeloxWorld3D* world, Velox::EntityID entity, float mass, bool isStatic);
    VELOX_API void Velox3D_AddPhysicalMaterial(VeloxWorld3D* world, Velox::EntityID entity, float staticFriction, float dynamicFriction, float restitution);

    VELOX_API void Velox3D_AddSphereCollider(VeloxWorld3D* world, Velox::EntityID entity, float radius);
    VELOX_API void Velox3D_AddBoxCollider(VeloxWorld3D* world, Velox::EntityID entity, float halfX, float halfY, float halfZ);
    VELOX_API void Velox3D_AddCapsuleCollider(VeloxWorld3D* world, Velox::EntityID entity, float radius, float halfHeight);
    VELOX_API void Velox3D_AddPlaneCollider(VeloxWorld3D* world, Velox::EntityID entity, float nx, float ny, float nz, float distance);
    VELOX_API void Velox3D_SetCollisionGroup(VeloxWorld3D* world, Velox::EntityID entity, int groupId);

    // --- Joints & Constraints ---

    VELOX_API Velox::EntityID Velox3D_AddDistanceJoint(VeloxWorld3D* world, Velox::EntityID bodyA, Velox::EntityID bodyB, float targetDist, float compliance);
    VELOX_API Velox::EntityID Velox3D_AddBallSocketJoint(VeloxWorld3D* world, Velox::EntityID bodyA, Velox::EntityID bodyB, float anchorAx, float anchorAy, float anchorAz, float anchorBx, float anchorBy, float anchorBz);
    VELOX_API Velox::EntityID Velox3D_AddHingeJoint(VeloxWorld3D* world, Velox::EntityID bodyA, Velox::EntityID bodyB, float anchorAx, float anchorAy, float anchorAz, float anchorBx, float anchorBy, float anchorBz, float axisAx, float axisAy, float axisAz, float axisBx, float axisBy, float axisBz);
    VELOX_API Velox::EntityID Velox3D_AddPressureConstraint(VeloxWorld3D* world, const Velox::EntityID* nodes, int nodeCount, const int* triIndices, int indexCount, float pressureRatio, float compliance);

    // --- Raycasting ---

    VELOX_API bool Velox3D_Raycast(VeloxWorld3D* world, float ox, float oy, float oz, float dx, float dy, float dz, float maxDist, Velox::EntityID* outHitEntity, float* outHitX, float* outHitY, float* outHitZ, float* outNormX, float* outNormY, float* outNormZ, float* outDist);

#ifdef __cplusplus
}
#endif
