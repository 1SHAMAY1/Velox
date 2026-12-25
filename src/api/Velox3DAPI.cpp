#include <velox/Velox3DAPI.h>
#include "../core/VelcoxECS.h"
#include "../physics3d/PhysicsSystem3D.h"
#include "../physics3d/Joints3D.h"
#include <memory>

struct VeloxWorld3D {
    Velox::EntityManager entityManager;
    Velox::PhysicsSystem3D physicsSystem;
};

extern "C" {

    VELOX_API VeloxWorld3D* Velox3D_CreateWorld() {
        return new VeloxWorld3D();
    }

    VELOX_API void Velox3D_DestroyWorld(VeloxWorld3D* world) {
        if (world) {
            delete world;
        }
    }

    VELOX_API void Velox3D_Step(VeloxWorld3D* world, float dt) {
        if (world) {
            world->physicsSystem.Step(world->entityManager, dt);
        }
    }

    VELOX_API void Velox3D_SetGravity(VeloxWorld3D* world, float gx, float gy, float gz) {
        if (world) {
            world->physicsSystem.Gravity = Velox::Vec3(gx, gy, gz);
        }
    }

    VELOX_API void Velox3D_SetSubSteps(VeloxWorld3D* world, int subSteps) {
        if (world && subSteps > 0) {
            world->physicsSystem.SubSteps = subSteps;
        }
    }

    VELOX_API Velox::EntityID Velox3D_CreateEntity(VeloxWorld3D* world) {
        if (!world) return Velox::INVALID_ENTITY;
        return world->entityManager.CreateEntity();
    }

    VELOX_API void Velox3D_DestroyEntity(VeloxWorld3D* world, Velox::EntityID entity) {
        if (world) {
            world->entityManager.DestroyEntity(entity);
        }
    }

    VELOX_API void Velox3D_AddTransform(VeloxWorld3D* world, Velox::EntityID entity, float x, float y, float z, float qw, float qx, float qy, float qz) {
        if (!world) return;
        auto& t = world->entityManager.AddComponent<Velox::Transform3DComponent>(entity);
        t.Position = Velox::Vec3(x, y, z);
        t.Orientation = Velox::Quat(qw, qx, qy, qz).Normalized();
    }

    VELOX_API void Velox3D_GetTransform(VeloxWorld3D* world, Velox::EntityID entity, float* x, float* y, float* z, float* qw, float* qx, float* qy, float* qz) {
        if (!world || !world->entityManager.HasComponent<Velox::Transform3DComponent>(entity)) return;
        const auto& t = world->entityManager.GetComponent<Velox::Transform3DComponent>(entity);
        if (x) *x = t.Position.x;
        if (y) *y = t.Position.y;
        if (z) *z = t.Position.z;
        if (qw) *qw = t.Orientation.w;
        if (qx) *qx = t.Orientation.x;
        if (qy) *qy = t.Orientation.y;
        if (qz) *qz = t.Orientation.z;
    }

    VELOX_API void Velox3D_SetPosition(VeloxWorld3D* world, Velox::EntityID entity, float x, float y, float z) {
        if (!world || !world->entityManager.HasComponent<Velox::Transform3DComponent>(entity)) return;
        auto& t = world->entityManager.GetComponent<Velox::Transform3DComponent>(entity);
        t.Position = Velox::Vec3(x, y, z);
    }

    VELOX_API void Velox3D_SetOrientation(VeloxWorld3D* world, Velox::EntityID entity, float qw, float qx, float qy, float qz) {
        if (!world || !world->entityManager.HasComponent<Velox::Transform3DComponent>(entity)) return;
        auto& t = world->entityManager.GetComponent<Velox::Transform3DComponent>(entity);
        t.Orientation = Velox::Quat(qw, qx, qy, qz).Normalized();
    }

    VELOX_API void Velox3D_AddMovement(VeloxWorld3D* world, Velox::EntityID entity) {
        if (!world) return;
        world->entityManager.AddComponent<Velox::Movement3DComponent>(entity);
    }

    VELOX_API void Velox3D_SetVelocity(VeloxWorld3D* world, Velox::EntityID entity, float vx, float vy, float vz) {
        if (!world || !world->entityManager.HasComponent<Velox::Movement3DComponent>(entity)) return;
        auto& mov = world->entityManager.GetComponent<Velox::Movement3DComponent>(entity);
        mov.Velocity = Velox::Vec3(vx, vy, vz);
    }

    VELOX_API void Velox3D_GetVelocity(VeloxWorld3D* world, Velox::EntityID entity, float* vx, float* vy, float* vz) {
        if (!world || !world->entityManager.HasComponent<Velox::Movement3DComponent>(entity)) return;
        const auto& mov = world->entityManager.GetComponent<Velox::Movement3DComponent>(entity);
        if (vx) *vx = mov.Velocity.x;
        if (vy) *vy = mov.Velocity.y;
        if (vz) *vz = mov.Velocity.z;
    }

    VELOX_API void Velox3D_SetAngularVelocity(VeloxWorld3D* world, Velox::EntityID entity, float wx, float wy, float wz) {
        if (!world || !world->entityManager.HasComponent<Velox::Movement3DComponent>(entity)) return;
        auto& mov = world->entityManager.GetComponent<Velox::Movement3DComponent>(entity);
        mov.AngularVelocity = Velox::Vec3(wx, wy, wz);
    }

    VELOX_API void Velox3D_GetAngularVelocity(VeloxWorld3D* world, Velox::EntityID entity, float* wx, float* wy, float* wz) {
        if (!world || !world->entityManager.HasComponent<Velox::Movement3DComponent>(entity)) return;
        const auto& mov = world->entityManager.GetComponent<Velox::Movement3DComponent>(entity);
        if (wx) *wx = mov.AngularVelocity.x;
        if (wy) *wy = mov.AngularVelocity.y;
        if (wz) *wz = mov.AngularVelocity.z;
    }

    VELOX_API void Velox3D_ApplyForce(VeloxWorld3D* world, Velox::EntityID entity, float fx, float fy, float fz) {
        if (!world || !world->entityManager.HasComponent<Velox::Movement3DComponent>(entity)) return;
        auto& mov = world->entityManager.GetComponent<Velox::Movement3DComponent>(entity);
        mov.Force += Velox::Vec3(fx, fy, fz);
    }

    VELOX_API void Velox3D_ApplyTorque(VeloxWorld3D* world, Velox::EntityID entity, float tx, float ty, float tz) {
        if (!world || !world->entityManager.HasComponent<Velox::Movement3DComponent>(entity)) return;
        auto& mov = world->entityManager.GetComponent<Velox::Movement3DComponent>(entity);
        mov.Torque += Velox::Vec3(tx, ty, tz);
    }

    VELOX_API void Velox3D_SetDamping(VeloxWorld3D* world, Velox::EntityID entity, float linearDamping, float angularDamping) {
        if (!world || !world->entityManager.HasComponent<Velox::Movement3DComponent>(entity)) return;
        auto& mov = world->entityManager.GetComponent<Velox::Movement3DComponent>(entity);
        mov.LinearDamping = linearDamping;
        mov.AngularDamping = angularDamping;
    }

    VELOX_API void Velox3D_AddRigidBody(VeloxWorld3D* world, Velox::EntityID entity, float mass, bool isStatic) {
        if (!world) return;
        auto& rb = world->entityManager.AddComponent<Velox::RigidBody3DComponent>(entity);
        if (isStatic || mass <= 0.0f) {
            rb.IsStatic = true;
            rb.Mass = 0.0f;
            rb.InverseMass = 0.0f;
            rb.LocalInertia = Velox::Mat3();
            rb.LocalInertiaInv = Velox::Mat3();
            rb.WorldInertiaInv = Velox::Mat3();
        } else {
            rb.IsStatic = false;
            rb.SetMass(mass, Velox::Mat3::BoxInertia(mass, Velox::Vec3(0.5f, 0.5f, 0.5f)));
            if (!world->entityManager.HasComponent<Velox::Movement3DComponent>(entity)) {
                world->entityManager.AddComponent<Velox::Movement3DComponent>(entity);
            }
        }
    }

    VELOX_API void Velox3D_AddPhysicalMaterial(VeloxWorld3D* world, Velox::EntityID entity, float staticFriction, float dynamicFriction, float restitution) {
        if (!world) return;
        auto& mat = world->entityManager.AddComponent<Velox::PhysicalMaterial3DComponent>(entity);
        mat.StaticFriction = staticFriction;
        mat.DynamicFriction = dynamicFriction;
        mat.Restitution = restitution;
    }

    VELOX_API void Velox3D_AddSphereCollider(VeloxWorld3D* world, Velox::EntityID entity, float radius) {
        if (!world) return;
        auto& col = world->entityManager.AddComponent<Velox::Collider3DComponent>(entity);
        col.Type = Velox::Collider3DType::Sphere;
        col.Data.Radius = radius;
        if (world->entityManager.HasComponent<Velox::RigidBody3DComponent>(entity)) {
            auto& rb = world->entityManager.GetComponent<Velox::RigidBody3DComponent>(entity);
            if (!rb.IsStatic && rb.Mass > 0.0f) {
                rb.SetMass(rb.Mass, Velox::Mat3::SphereInertia(rb.Mass, radius));
            }
        }
    }

    VELOX_API void Velox3D_AddBoxCollider(VeloxWorld3D* world, Velox::EntityID entity, float halfX, float halfY, float halfZ) {
        if (!world) return;
        auto& col = world->entityManager.AddComponent<Velox::Collider3DComponent>(entity);
        col.Type = Velox::Collider3DType::Box;
        col.Data.BoxHalfExtents = Velox::Vec3(halfX, halfY, halfZ);
        if (world->entityManager.HasComponent<Velox::RigidBody3DComponent>(entity)) {
            auto& rb = world->entityManager.GetComponent<Velox::RigidBody3DComponent>(entity);
            if (!rb.IsStatic && rb.Mass > 0.0f) {
                rb.SetMass(rb.Mass, Velox::Mat3::BoxInertia(rb.Mass, Velox::Vec3(halfX, halfY, halfZ)));
            }
        }
    }

    VELOX_API void Velox3D_AddCapsuleCollider(VeloxWorld3D* world, Velox::EntityID entity, float radius, float halfHeight) {
        if (!world) return;
        auto& col = world->entityManager.AddComponent<Velox::Collider3DComponent>(entity);
        col.Type = Velox::Collider3DType::Capsule;
        col.Data.Radius = radius;
        col.Data.HalfHeight = halfHeight;
        if (world->entityManager.HasComponent<Velox::RigidBody3DComponent>(entity)) {
            auto& rb = world->entityManager.GetComponent<Velox::RigidBody3DComponent>(entity);
            if (!rb.IsStatic && rb.Mass > 0.0f) {
                rb.SetMass(rb.Mass, Velox::Mat3::CapsuleInertia(rb.Mass, radius, halfHeight));
            }
        }
    }

    VELOX_API void Velox3D_AddPlaneCollider(VeloxWorld3D* world, Velox::EntityID entity, float nx, float ny, float nz, float distance) {
        if (!world) return;
        auto& col = world->entityManager.AddComponent<Velox::Collider3DComponent>(entity);
        col.Type = Velox::Collider3DType::Plane;
        col.Data.PlaneNormal = Velox::Vec3(nx, ny, nz).Normalized();
        col.Data.PlaneDistance = distance;
    }

    VELOX_API void Velox3D_SetCollisionGroup(VeloxWorld3D* world, Velox::EntityID entity, int groupId) {
        if (!world || !world->entityManager.HasComponent<Velox::Collider3DComponent>(entity)) return;
        auto& col = world->entityManager.GetComponent<Velox::Collider3DComponent>(entity);
        col.GroupId = groupId;
    }

    VELOX_API Velox::EntityID Velox3D_AddDistanceJoint(VeloxWorld3D* world, Velox::EntityID bodyA, Velox::EntityID bodyB, float targetDist, float compliance) {
        if (!world) return Velox::INVALID_ENTITY;
        Velox::EntityID jId = world->entityManager.CreateEntity();
        auto& joint = world->entityManager.AddComponent<Velox::Joint3DComponent>(jId);
        joint.Type = Velox::Joint3DType::Distance;
        joint.BodyA = bodyA;
        joint.BodyB = bodyB;
        joint.TargetDistance = targetDist;
        joint.Compliance = compliance;
        return jId;
    }

    VELOX_API Velox::EntityID Velox3D_AddBallSocketJoint(VeloxWorld3D* world, Velox::EntityID bodyA, Velox::EntityID bodyB, float anchorAx, float anchorAy, float anchorAz, float anchorBx, float anchorBy, float anchorBz) {
        if (!world) return Velox::INVALID_ENTITY;
        Velox::EntityID jId = world->entityManager.CreateEntity();
        auto& joint = world->entityManager.AddComponent<Velox::Joint3DComponent>(jId);
        joint.Type = Velox::Joint3DType::BallAndSocket;
        joint.BodyA = bodyA;
        joint.BodyB = bodyB;
        joint.LocalAnchorA = Velox::Vec3(anchorAx, anchorAy, anchorAz);
        joint.LocalAnchorB = Velox::Vec3(anchorBx, anchorBy, anchorBz);
        return jId;
    }

    VELOX_API Velox::EntityID Velox3D_AddHingeJoint(VeloxWorld3D* world, Velox::EntityID bodyA, Velox::EntityID bodyB, float anchorAx, float anchorAy, float anchorAz, float anchorBx, float anchorBy, float anchorBz, float axisAx, float axisAy, float axisAz, float axisBx, float axisBy, float axisBz) {
        if (!world) return Velox::INVALID_ENTITY;
        Velox::EntityID jId = world->entityManager.CreateEntity();
        auto& joint = world->entityManager.AddComponent<Velox::Joint3DComponent>(jId);
        joint.Type = Velox::Joint3DType::Hinge;
        joint.BodyA = bodyA;
        joint.BodyB = bodyB;
        joint.LocalAnchorA = Velox::Vec3(anchorAx, anchorAy, anchorAz);
        joint.LocalAnchorB = Velox::Vec3(anchorBx, anchorBy, anchorBz);
        joint.LocalAxisA = Velox::Vec3(axisAx, axisAy, axisAz).Normalized();
        joint.LocalAxisB = Velox::Vec3(axisBx, axisBy, axisBz).Normalized();
        return jId;
    }

    VELOX_API Velox::EntityID Velox3D_AddPressureConstraint(VeloxWorld3D* world, const Velox::EntityID* nodes, int nodeCount, const int* triIndices, int indexCount, float pressureRatio, float compliance) {
        if (!world || !nodes || nodeCount < 4 || !triIndices || indexCount < 12) return Velox::INVALID_ENTITY;
        Velox::EntityID pId = world->entityManager.CreateEntity();
        auto& pv = world->entityManager.AddComponent<Velox::PressureVolume3DComponent>(pId);
        pv.Nodes.assign(nodes, nodes + nodeCount);
        pv.TriIndices.assign(triIndices, triIndices + indexCount);
        pv.PressureRatio = pressureRatio;
        pv.Compliance = compliance;
        pv.Lambda = 0.0f;

        // Compute initial signed volume relative to centroid
        Velox::Vec3 centroid = Velox::Vec3::Zero();
        std::vector<Velox::Vec3> pts(nodeCount, Velox::Vec3::Zero());
        for (int i = 0; i < nodeCount; ++i) {
            if (world->entityManager.HasComponent<Velox::Transform3DComponent>(nodes[i])) {
                pts[i] = world->entityManager.GetComponent<Velox::Transform3DComponent>(nodes[i]).Position;
                centroid += pts[i];
            }
        }
        centroid = centroid / static_cast<Velox::Real>(nodeCount);
        for (int i = 0; i < nodeCount; ++i) pts[i] -= centroid;

        Velox::Real vol = 0.0f;
        for (int t = 0; t + 2 < indexCount; t += 3) {
            int i0 = pv.TriIndices[t];
            int i1 = pv.TriIndices[t + 1];
            int i2 = pv.TriIndices[t + 2];
            if (i0 >= 0 && i1 >= 0 && i2 >= 0 && i0 < nodeCount && i1 < nodeCount && i2 < nodeCount) {
                vol += pts[i0].Cross(pts[i1]).Dot(pts[i2]) * (1.0f / 6.0f);
            }
        }
        // Flip triangle winding if inward-facing so RestVolume is strictly positive
        if (vol < 0.0f) {
            vol = -vol;
            for (int t = 0; t + 2 < indexCount; t += 3) {
                std::swap(pv.TriIndices[t + 1], pv.TriIndices[t + 2]);
            }
        }
        pv.RestVolume = (vol > 1e-4f) ? vol : 1.0f;
        return pId;
    }

    VELOX_API bool Velox3D_Raycast(VeloxWorld3D* world, float ox, float oy, float oz, float dx, float dy, float dz, float maxDist, Velox::EntityID* outHitEntity, float* outHitX, float* outHitY, float* outHitZ, float* outNormX, float* outNormY, float* outNormZ, float* outDist) {
        if (!world) return false;
        Velox::RaycastHit3D hit;
        bool hasHit = world->physicsSystem.Raycast(world->entityManager, Velox::Vec3(ox, oy, oz), Velox::Vec3(dx, dy, dz), maxDist, hit);
        if (hasHit) {
            if (outHitEntity) *outHitEntity = hit.entity;
            if (outHitX) *outHitX = hit.point.x;
            if (outHitY) *outHitY = hit.point.y;
            if (outHitZ) *outHitZ = hit.point.z;
            if (outNormX) *outNormX = hit.normal.x;
            if (outNormY) *outNormY = hit.normal.y;
            if (outNormZ) *outNormZ = hit.normal.z;
            if (outDist) *outDist = hit.distance;
        }
        return hasHit;
    }

}
