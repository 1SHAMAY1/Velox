/**
 * @file test_accuracy_vs_3d_engines.cpp
 * @brief 10-Second (600 frames @ 60 Hz) Live Side-by-Side Physical Accuracy & Stability Comparison:
 *        Velox 3D (XPBD) vs Jolt Physics v5.2 vs Bullet Physics 3.25 vs Exact Analytical Mechanics.
 */

#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>

#include <btBulletDynamicsCommon.h>
#include <box3d/box3d.h>
#include <velox/Velox3DAPI.h>
#include "TestCheck.h"

#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>

static constexpr float DT = 1.0f / 60.0f;
static constexpr int FRAMES_10S = 600;
static constexpr float PI = 3.14159265f;

namespace JL {
    static constexpr JPH::ObjectLayer NON_MOVING = 0;
    static constexpr JPH::ObjectLayer MOVING = 1;
    static constexpr JPH::ObjectLayer NUM_LAYERS = 2;
}
namespace JBPL {
    static constexpr JPH::BroadPhaseLayer NON_MOVING(0);
    static constexpr JPH::BroadPhaseLayer MOVING(1);
    static constexpr JPH::uint NUM_LAYERS(2);
}

class AccObjPairFilter final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
        return a == JL::NON_MOVING ? (b == JL::MOVING) : true;
    }
};
class AccBPLayerIface final : public JPH::BroadPhaseLayerInterface {
public:
    AccBPLayerIface() { m[JL::NON_MOVING] = JBPL::NON_MOVING; m[JL::MOVING] = JBPL::MOVING; }
    JPH::uint GetNumBroadPhaseLayers() const override { return JBPL::NUM_LAYERS; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer l) const override { return m[l]; }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer l) const override { return l == JBPL::NON_MOVING ? "S" : "D"; }
#endif
private:
    JPH::BroadPhaseLayer m[JL::NUM_LAYERS];
};
class AccObjVsBPFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer a, JPH::BroadPhaseLayer b) const override {
        return a == JL::NON_MOVING ? (b == JBPL::MOVING) : true;
    }
};

struct JoltWorld {
    JPH::TempAllocatorImpl tempAlloc{4 * 1024 * 1024};
    JPH::JobSystemSingleThreaded jobSys{JPH::cMaxPhysicsJobs};
    AccBPLayerIface bpIface;
    AccObjVsBPFilter objVsBP;
    AccObjPairFilter objPair;
    JPH::PhysicsSystem phys;

    JoltWorld() {
        phys.Init(1024, 0, 1024, 2048, bpIface, objVsBP, objPair);
        phys.SetGravity(JPH::Vec3(0, -9.81f, 0));
    }
    void Step() { phys.Update(DT, 1, &tempAlloc, &jobSys); }
};

struct BulletWorld {
    btDefaultCollisionConfiguration* cfg = new btDefaultCollisionConfiguration();
    btCollisionDispatcher* disp = new btCollisionDispatcher(cfg);
    btDbvtBroadphase* bp = new btDbvtBroadphase();
    btSequentialImpulseConstraintSolver* solver = new btSequentialImpulseConstraintSolver();
    btDiscreteDynamicsWorld* world = new btDiscreteDynamicsWorld(disp, bp, solver, cfg);
    std::vector<btRigidBody*> bodies;
    std::vector<btDefaultMotionState*> states;
    std::vector<btCollisionShape*> shapes;
    std::vector<btTypedConstraint*> constraints;

    BulletWorld() { world->setGravity(btVector3(0, -9.81f, 0)); }
    ~BulletWorld() {
        for (auto* c : constraints) { world->removeConstraint(c); delete c; }
        for (size_t i = 0; i < bodies.size(); ++i) { world->removeRigidBody(bodies[i]); delete bodies[i]; delete states[i]; }
        for (auto* s : shapes) delete s;
        delete world; delete solver; delete bp; delete disp; delete cfg;
    }
    btRigidBody* AddBody(btCollisionShape* shape, float mass, const btTransform& tr, float fric = 0.5f, float rest = 0.0f) {
        btVector3 inertia(0, 0, 0);
        if (mass > 0.0f) shape->calculateLocalInertia(mass, inertia);
        auto* ms = new btDefaultMotionState(tr);
        btRigidBody::btRigidBodyConstructionInfo ci(mass, ms, shape, inertia);
        ci.m_friction = fric; ci.m_restitution = rest;
        ci.m_linearDamping = 0.0f; ci.m_angularDamping = 0.0f;
        auto* b = new btRigidBody(ci);
        world->addRigidBody(b);
        bodies.push_back(b); states.push_back(ms);
        return b;
    }
    void Step() { world->stepSimulation(DT, 1, DT); }
};

// ----------------------------------------------------------------------------
// 1. Free-Fall (10s, g = -9.81 m/s^2, damping = 0)
// ----------------------------------------------------------------------------
static void CompareFreeFall10s() {
    float exactY = 500.0f - 0.5f * 9.81f * 100.0f;
    float exactV = -98.1f;

    // Velox 3D
    float vY = 0, vVy = 0;
    {
        auto* w = Velox3D_CreateWorld();
        Velox3D_SetGravity(w, 0, -9.81f, 0);
        auto e = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, e, 0, 500.0f, 0, 1, 0, 0, 0);
        Velox3D_AddMovement(w, e);
        Velox3D_AddRigidBody(w, e, 1.0f, false);
        Velox3D_SetDamping(w, e, 0, 0);
        Velox3D_AddSphereCollider(w, e, 0.5f);
        for (int f = 0; f < FRAMES_10S; ++f) Velox3D_Step(w, DT);
        float x, z, qw, qx, qy, qz, vx, vz;
        Velox3D_GetTransform(w, e, &x, &vY, &z, &qw, &qx, &qy, &qz);
        Velox3D_GetVelocity(w, e, &vx, &vVy, &vz);
        Velox3D_DestroyWorld(w);
    }

    // Jolt Physics
    float jY = 0, jVy = 0;
    {
        JoltWorld jw;
        auto sph = JPH::SphereShapeSettings(0.5f).Create().Get();
        JPH::BodyCreationSettings cfg(sph, JPH::RVec3(0, 500.0f, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, JL::MOVING);
        cfg.mLinearDamping = 0.0f; cfg.mAngularDamping = 0.0f;
        JPH::BodyID id = jw.phys.GetBodyInterface().CreateAndAddBody(cfg, JPH::EActivation::Activate);
        for (int f = 0; f < FRAMES_10S; ++f) jw.Step();
        jY = (float)jw.phys.GetBodyInterface().GetPosition(id).GetY();
        jVy = jw.phys.GetBodyInterface().GetLinearVelocity(id).GetY();
    }

    // Bullet 3
    float bY = 0, bVy = 0;
    {
        BulletWorld bw;
        auto* sph = new btSphereShape(0.5f); bw.shapes.push_back(sph);
        btTransform tr; tr.setIdentity(); tr.setOrigin(btVector3(0, 500.0f, 0));
        auto* b = bw.AddBody(sph, 1.0f, tr, 0.0f, 0.0f);
        for (int f = 0; f < FRAMES_10S; ++f) bw.Step();
        bY = (float)b->getCenterOfMassPosition().y();
        bVy = (float)b->getLinearVelocity().y();
    }

    // Box3D
    float xY = 0, xVy = 0;
    {
        b3WorldDef wd = b3DefaultWorldDef(); wd.gravity = {0, -9.81f, 0};
        b3WorldId w = b3CreateWorld(&wd);
        b3BodyDef bd = b3DefaultBodyDef(); bd.type = b3_dynamicBody; bd.position = {0, 500.0f, 0};
        bd.linearDamping = 0.0f; bd.angularDamping = 0.0f;
        b3BodyId b = b3CreateBody(w, &bd);
        b3ShapeDef sd = b3DefaultShapeDef(); b3Sphere sph = {{0, 0, 0}, 0.5f};
        b3CreateSphereShape(b, &sd, &sph);
        for (int f = 0; f < FRAMES_10S; ++f) b3World_Step(w, DT, 4);
        xY = (float)b3Body_GetPosition(b).y;
        xVy = b3Body_GetLinearVelocity(b).y;
        b3DestroyWorld(w);
    }

    std::printf("[1] Free-Fall (10s, exact y=%.2f vy=%.2f)\n", exactY, exactV);
    std::printf("    Velox 3D : y=%6.2f (err=%5.3f m) | vy=%7.3f (err=%5.4f m/s)\n", vY, std::abs(vY - exactY), vVy, std::abs(vVy - exactV));
    std::printf("    Box3D    : y=%6.2f (err=%5.3f m) | vy=%7.3f (err=%5.4f m/s)\n", xY, std::abs(xY - exactY), xVy, std::abs(xVy - exactV));
    std::printf("    Jolt 5.2 : y=%6.2f (err=%5.3f m) | vy=%7.3f (err=%5.4f m/s)\n", jY, std::abs(jY - exactY), jVy, std::abs(jVy - exactV));
    std::printf("    Bullet 3 : y=%6.2f (err=%5.3f m) | vy=%7.3f (err=%5.4f m/s)\n", bY, std::abs(bY - exactY), bVy, std::abs(bVy - exactV));

    VELOX_CHECK_MSG(std::abs(vVy - exactV) < 0.05f, "Velox 3D free-fall velocity drift");
}

// ----------------------------------------------------------------------------
// 2. Restitution (10s, h0 = 5.0 m, e = 0.8 -> exact 1st bounce = 3.200 m)
// ----------------------------------------------------------------------------
static void CompareRestitution10s() {
    float exactH = 0.8f * 0.8f * 5.0f;

    auto runVelox = []() {
        auto* w = Velox3D_CreateWorld();
        Velox3D_SetGravity(w, 0, -9.81f, 0);
        auto fl = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, fl, 0, -0.5f, 0, 1, 0, 0, 0);
        Velox3D_AddRigidBody(w, fl, 0, true);
        Velox3D_AddBoxCollider(w, fl, 10, 0.5f, 10);
        Velox3D_AddPhysicalMaterial(w, fl, 0, 0, 0.8f);
        auto b = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, b, 0, 5.5f, 0, 1, 0, 0, 0);
        Velox3D_AddMovement(w, b);
        Velox3D_AddRigidBody(w, b, 1.0f, false);
        Velox3D_SetDamping(w, b, 0, 0);
        Velox3D_AddSphereCollider(w, b, 0.5f);
        Velox3D_AddPhysicalMaterial(w, b, 0, 0, 0.8f);
        float prevVy = 0, peak = 0;
        for (int f = 0; f < FRAMES_10S; ++f) {
            Velox3D_Step(w, DT);
            float x, y, z, qw, qx, qy, qz, vx, vy, vz;
            Velox3D_GetTransform(w, b, &x, &y, &z, &qw, &qx, &qy, &qz);
            Velox3D_GetVelocity(w, b, &vx, &vy, &vz);
            if (prevVy > 0 && vy <= 0 && peak == 0) peak = y - 0.5f;
            prevVy = vy;
        }
        Velox3D_DestroyWorld(w);
        return peak;
    };

    auto runJolt = []() {
        JoltWorld jw;
        auto& bi = jw.phys.GetBodyInterface();
        JPH::BodyCreationSettings fl(JPH::BoxShapeSettings(JPH::Vec3(10, 0.5f, 10)).Create().Get(), JPH::RVec3(0, -0.5f, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Static, JL::NON_MOVING);
        fl.mRestitution = 0.8f; fl.mFriction = 0.0f;
        bi.CreateAndAddBody(fl, JPH::EActivation::DontActivate);
        JPH::BodyCreationSettings b(JPH::SphereShapeSettings(0.5f).Create().Get(), JPH::RVec3(0, 5.5f, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, JL::MOVING);
        b.mRestitution = 0.8f; b.mFriction = 0.0f; b.mLinearDamping = 0.0f;
        auto id = bi.CreateAndAddBody(b, JPH::EActivation::Activate);
        float prevVy = 0, peak = 0;
        for (int f = 0; f < FRAMES_10S; ++f) {
            jw.Step();
            float y = (float)bi.GetPosition(id).GetY();
            float vy = bi.GetLinearVelocity(id).GetY();
            if (prevVy > 0 && vy <= 0 && peak == 0) peak = y - 0.5f;
            prevVy = vy;
        }
        return peak;
    };

    auto runBullet = []() {
        BulletWorld bw;
        auto* flS = new btBoxShape(btVector3(10, 0.5f, 10)); bw.shapes.push_back(flS);
        auto* bS = new btSphereShape(0.5f); bw.shapes.push_back(bS);
        btTransform tFl; tFl.setIdentity(); tFl.setOrigin(btVector3(0, -0.5f, 0));
        bw.AddBody(flS, 0.0f, tFl, 0.0f, 0.8f);
        btTransform tB; tB.setIdentity(); tB.setOrigin(btVector3(0, 5.5f, 0));
        auto* b = bw.AddBody(bS, 1.0f, tB, 0.0f, 0.8f);
        float prevVy = 0, peak = 0;
        for (int f = 0; f < FRAMES_10S; ++f) {
            bw.Step();
            float y = (float)b->getCenterOfMassPosition().y();
            float vy = (float)b->getLinearVelocity().y();
            if (prevVy > 0 && vy <= 0 && peak == 0) peak = y - 0.5f;
            prevVy = vy;
        }
        return peak;
    };

    auto runBox3D = []() {
        b3WorldDef wd = b3DefaultWorldDef(); wd.gravity = {0, -9.81f, 0};
        b3WorldId w = b3CreateWorld(&wd);
        b3BodyDef fd = b3DefaultBodyDef(); fd.position = {0, -0.5f, 0};
        b3BodyId fl = b3CreateBody(w, &fd);
        b3ShapeDef fsd = b3DefaultShapeDef(); fsd.baseMaterial.friction = 0.0f; fsd.baseMaterial.restitution = 0.8f;
        b3BoxHull fh = b3MakeBoxHull(10.0f, 0.5f, 10.0f);
        b3CreateHullShape(fl, &fsd, &fh.base);
        b3BodyDef bd = b3DefaultBodyDef(); bd.type = b3_dynamicBody; bd.position = {0, 5.5f, 0}; bd.linearDamping = 0.0f;
        b3BodyId b = b3CreateBody(w, &bd);
        b3ShapeDef bsd = b3DefaultShapeDef(); bsd.baseMaterial.friction = 0.0f; bsd.baseMaterial.restitution = 0.8f;
        b3Sphere sph = {{0, 0, 0}, 0.5f};
        b3CreateSphereShape(b, &bsd, &sph);
        float prevVy = 0, peak = 0;
        for (int f = 0; f < FRAMES_10S; ++f) {
            b3World_Step(w, DT, 4);
            float y = (float)b3Body_GetPosition(b).y;
            float vy = b3Body_GetLinearVelocity(b).y;
            if (prevVy > 0 && vy <= 0 && peak == 0) peak = y - 0.5f;
            prevVy = vy;
        }
        b3DestroyWorld(w);
        return peak;
    };

    float vP = runVelox(), xP = runBox3D(), jP = runJolt(), bP = runBullet();
    std::printf("[2] Restitution e=0.8 (10s, exact 1stBounce=%.3f m)\n", exactH);
    std::printf("    Velox 3D : %.3f m (err=%.3f m)\n", vP, std::abs(vP - exactH));
    std::printf("    Box3D    : %.3f m (err=%.3f m)\n", xP, std::abs(xP - exactH));
    std::printf("    Jolt 5.2 : %.3f m (err=%.3f m)\n", jP, std::abs(jP - exactH));
    std::printf("    Bullet 3 : %.3f m (err=%.3f m)\n", bP, std::abs(bP - exactH));

    VELOX_CHECK_MSG(std::abs(vP - exactH) < 0.10f, "Velox 3D restitution accuracy");
}

// ----------------------------------------------------------------------------
// 3. 30-deg Ramp Coulomb Friction (Static mu=0.80 & Dynamic mu=0.20, 10s)
// ----------------------------------------------------------------------------
static void CompareRamp10s(float mu) {
    float angle = 30.0f * PI / 180.0f;
    float halfA = -angle * 0.5f;
    float nx = std::sin(angle), ny = std::cos(angle);
    float exactV = (mu >= std::tan(angle)) ? 0.0f : 9.81f * (std::sin(angle) - mu * std::cos(angle)) * 10.0f;

    float vSpd = 0, jSpd = 0, bSpd = 0;
    {
        auto* w = Velox3D_CreateWorld();
        Velox3D_SetGravity(w, 0, -9.81f, 0);
        auto r = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, r, 0, 0, 0, std::cos(halfA), 0, 0, std::sin(halfA));
        Velox3D_AddRigidBody(w, r, 0, true);
        Velox3D_AddBoxCollider(w, r, 200.0f, 0.5f, 5.0f);
        Velox3D_AddPhysicalMaterial(w, r, mu, mu, 0.0f);
        auto b = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, b, nx, ny, 0, std::cos(halfA), 0, 0, std::sin(halfA));
        Velox3D_AddMovement(w, b);
        Velox3D_AddRigidBody(w, b, 1.0f, false);
        Velox3D_SetDamping(w, b, 0, 0);
        Velox3D_AddBoxCollider(w, b, 0.5f, 0.5f, 0.5f);
        Velox3D_AddPhysicalMaterial(w, b, mu, mu, 0.0f);
        for (int f = 0; f < FRAMES_10S; ++f) Velox3D_Step(w, DT);
        float vx, vy, vz; Velox3D_GetVelocity(w, b, &vx, &vy, &vz);
        vSpd = std::sqrt(vx * vx + vy * vy + vz * vz);
        Velox3D_DestroyWorld(w);
    }
    {
        JoltWorld jw;
        auto& bi = jw.phys.GetBodyInterface();
        JPH::Quat q = JPH::Quat::sRotation(JPH::Vec3(0, 0, 1), -angle);
        JPH::BodyCreationSettings r(JPH::BoxShapeSettings(JPH::Vec3(200, 0.5f, 5)).Create().Get(), JPH::RVec3(0, 0, 0), q, JPH::EMotionType::Static, JL::NON_MOVING);
        r.mFriction = mu; r.mRestitution = 0.0f;
        bi.CreateAndAddBody(r, JPH::EActivation::DontActivate);
        JPH::BodyCreationSettings b(JPH::BoxShapeSettings(JPH::Vec3(0.5f, 0.5f, 0.5f)).Create().Get(), JPH::RVec3(nx, ny, 0), q, JPH::EMotionType::Dynamic, JL::MOVING);
        b.mFriction = mu; b.mRestitution = 0.0f; b.mLinearDamping = 0.0f;
        auto id = bi.CreateAndAddBody(b, JPH::EActivation::Activate);
        for (int f = 0; f < FRAMES_10S; ++f) jw.Step();
        jSpd = bi.GetLinearVelocity(id).Length();
    }
    {
        BulletWorld bw;
        auto* rS = new btBoxShape(btVector3(200, 0.5f, 5)); bw.shapes.push_back(rS);
        auto* bS = new btBoxShape(btVector3(0.5f, 0.5f, 0.5f)); bw.shapes.push_back(bS);
        btQuaternion q(btVector3(0, 0, 1), -angle);
        btTransform tR(q, btVector3(0, 0, 0));
        bw.AddBody(rS, 0.0f, tR, mu, 0.0f);
        btTransform tB(q, btVector3(nx, ny, 0));
        auto* b = bw.AddBody(bS, 1.0f, tB, mu, 0.0f);
        for (int f = 0; f < FRAMES_10S; ++f) bw.Step();
        bSpd = (float)b->getLinearVelocity().length();
    }

    float xSpd = 0;
    {
        b3WorldDef wd = b3DefaultWorldDef(); wd.gravity = {0, -9.81f, 0};
        b3WorldId w = b3CreateWorld(&wd);
        b3Quat q = b3MakeQuatFromAxisAngle({0, 0, 1}, -angle);
        b3BodyDef rd = b3DefaultBodyDef(); rd.position = {0, 0, 0}; rd.rotation = q;
        b3BodyId r = b3CreateBody(w, &rd);
        b3ShapeDef rsd = b3DefaultShapeDef(); rsd.baseMaterial.friction = mu; rsd.baseMaterial.restitution = 0.0f;
        b3BoxHull rh = b3MakeBoxHull(200.0f, 0.5f, 5.0f);
        b3CreateHullShape(r, &rsd, &rh.base);
        b3BodyDef bd = b3DefaultBodyDef(); bd.type = b3_dynamicBody; bd.position = {nx, ny, 0}; bd.rotation = q; bd.linearDamping = 0.0f;
        b3BodyId b = b3CreateBody(w, &bd);
        b3ShapeDef bsd = b3DefaultShapeDef(); bsd.baseMaterial.friction = mu; bsd.baseMaterial.restitution = 0.0f;
        b3BoxHull bh = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3CreateHullShape(b, &bsd, &bh.base);
        for (int f = 0; f < FRAMES_10S; ++f) b3World_Step(w, DT, 4);
        b3Vec3 v = b3Body_GetLinearVelocity(b);
        xSpd = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
        b3DestroyWorld(w);
    }

    std::printf("[3] 30-deg Ramp mu=%.2f (10s, exact speed=%.3f m/s)\n", mu, exactV);
    std::printf("    Velox 3D : %6.3f m/s\n", vSpd);
    std::printf("    Box3D    : %6.3f m/s\n", xSpd);
    std::printf("    Jolt 5.2 : %6.3f m/s\n", jSpd);
    std::printf("    Bullet 3 : %6.3f m/s\n", bSpd);

    if (exactV == 0.0f) {
        VELOX_CHECK_MSG(vSpd < 0.05f, "Velox 3D static ramp friction failed");
    } else {
        VELOX_CHECK_MSG(std::abs(vSpd - exactV) / exactV < 0.03f, "Velox 3D dynamic ramp friction out of 3% tolerance");
    }
}

// ----------------------------------------------------------------------------
// 4. 10-Box Vertical Stack Stability (1x1x1 cubes, 10s @ 60 Hz)
// ----------------------------------------------------------------------------
static void CompareStack10s() {
    float exactTopY = 9.500f;

    float vTop = 0, vDrift = 0;
    {
        auto* w = Velox3D_CreateWorld();
        Velox3D_SetGravity(w, 0, -9.81f, 0);
        auto fl = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, fl, 0, -0.5f, 0, 1, 0, 0, 0);
        Velox3D_AddRigidBody(w, fl, 0, true);
        Velox3D_AddBoxCollider(w, fl, 20, 0.5f, 20);
        Velox3D_AddPhysicalMaterial(w, fl, 0.6f, 0.5f, 0.0f);
        std::vector<Velox::EntityID> boxes;
        for (int i = 0; i < 10; ++i) {
            auto b = Velox3D_CreateEntity(w);
            Velox3D_AddTransform(w, b, 0, 0.5f + i * 1.001f, 0, 1, 0, 0, 0);
            Velox3D_AddMovement(w, b);
            Velox3D_AddRigidBody(w, b, 1.0f, false);
            Velox3D_AddBoxCollider(w, b, 0.5f, 0.5f, 0.5f);
            Velox3D_AddPhysicalMaterial(w, b, 0.6f, 0.5f, 0.0f);
            boxes.push_back(b);
        }
        for (int f = 0; f < FRAMES_10S; ++f) Velox3D_Step(w, DT);
        for (auto b : boxes) {
            float x, y, z, qw, qx, qy, qz;
            Velox3D_GetTransform(w, b, &x, &y, &z, &qw, &qx, &qy, &qz);
            vTop = std::max(vTop, y);
            vDrift = std::max(vDrift, std::sqrt(x * x + z * z));
        }
        Velox3D_DestroyWorld(w);
    }

    float jTop = 0, jDrift = 0;
    {
        JoltWorld jw;
        auto& bi = jw.phys.GetBodyInterface();
        JPH::BodyCreationSettings fl(JPH::BoxShapeSettings(JPH::Vec3(20, 0.5f, 20)).Create().Get(), JPH::RVec3(0, -0.5f, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Static, JL::NON_MOVING);
        fl.mFriction = 0.6f; fl.mRestitution = 0.0f;
        bi.CreateAndAddBody(fl, JPH::EActivation::DontActivate);
        auto boxShape = JPH::BoxShapeSettings(JPH::Vec3(0.5f, 0.5f, 0.5f)).Create().Get();
        std::vector<JPH::BodyID> ids;
        for (int i = 0; i < 10; ++i) {
            JPH::BodyCreationSettings b(boxShape, JPH::RVec3(0, 0.5f + i * 1.001f, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, JL::MOVING);
            b.mFriction = 0.6f; b.mRestitution = 0.0f;
            ids.push_back(bi.CreateAndAddBody(b, JPH::EActivation::Activate));
        }
        for (int f = 0; f < FRAMES_10S; ++f) jw.Step();
        for (auto id : ids) {
            auto p = bi.GetPosition(id);
            jTop = std::max(jTop, (float)p.GetY());
            jDrift = std::max(jDrift, std::sqrt((float)(p.GetX() * p.GetX() + p.GetZ() * p.GetZ())));
        }
    }

    float bTop = 0, bDrift = 0;
    {
        BulletWorld bw;
        auto* flS = new btBoxShape(btVector3(20, 0.5f, 20)); bw.shapes.push_back(flS);
        auto* bS = new btBoxShape(btVector3(0.5f, 0.5f, 0.5f)); bw.shapes.push_back(bS);
        btTransform tFl; tFl.setIdentity(); tFl.setOrigin(btVector3(0, -0.5f, 0));
        bw.AddBody(flS, 0.0f, tFl, 0.6f, 0.0f);
        std::vector<btRigidBody*> boxes;
        for (int i = 0; i < 10; ++i) {
            btTransform tB; tB.setIdentity(); tB.setOrigin(btVector3(0, 0.5f + i * 1.001f, 0));
            boxes.push_back(bw.AddBody(bS, 1.0f, tB, 0.6f, 0.0f));
        }
        for (int f = 0; f < FRAMES_10S; ++f) bw.Step();
        for (auto* b : boxes) {
            auto p = b->getCenterOfMassPosition();
            bTop = std::max(bTop, (float)p.y());
            bDrift = std::max(bDrift, std::sqrt((float)(p.x() * p.x() + p.z() * p.z())));
        }
    }

    float xTop = 0, xDrift = 0;
    {
        b3WorldDef wd = b3DefaultWorldDef(); wd.gravity = {0, -9.81f, 0};
        b3WorldId w = b3CreateWorld(&wd);
        b3BodyDef fd = b3DefaultBodyDef(); fd.position = {0, -0.5f, 0};
        b3BodyId fl = b3CreateBody(w, &fd);
        b3ShapeDef fsd = b3DefaultShapeDef(); fsd.baseMaterial.friction = 0.6f; fsd.baseMaterial.restitution = 0.0f;
        b3BoxHull fh = b3MakeBoxHull(20.0f, 0.5f, 20.0f);
        b3CreateHullShape(fl, &fsd, &fh.base);
        b3BoxHull bh = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3ShapeDef bsd = b3DefaultShapeDef(); bsd.density = 1.0f; bsd.baseMaterial.friction = 0.6f; bsd.baseMaterial.restitution = 0.0f;
        std::vector<b3BodyId> ids;
        for (int i = 0; i < 10; ++i) {
            b3BodyDef bd = b3DefaultBodyDef(); bd.type = b3_dynamicBody; bd.position = {0, 0.5f + i * 1.001f, 0};
            b3BodyId b = b3CreateBody(w, &bd);
            b3CreateHullShape(b, &bsd, &bh.base);
            ids.push_back(b);
        }
        for (int f = 0; f < FRAMES_10S; ++f) b3World_Step(w, DT, 4);
        for (auto id : ids) {
            b3Pos p = b3Body_GetPosition(id);
            xTop = std::max(xTop, (float)p.y);
            xDrift = std::max(xDrift, std::sqrt((float)(p.x * p.x + p.z * p.z)));
        }
        b3DestroyWorld(w);
    }

    std::printf("[4] 10-Box Vertical Stack (10s, exact topY=%.3f m, drift=0.000 m)\n", exactTopY);
    std::printf("    Velox 3D : topY=%5.3f m (err=%.3f m) | maxDriftXZ=%.4f m\n", vTop, std::abs(vTop - exactTopY), vDrift);
    std::printf("    Box3D    : topY=%5.3f m (err=%.3f m) | maxDriftXZ=%.4f m\n", xTop, std::abs(xTop - exactTopY), xDrift);
    std::printf("    Jolt 5.2 : topY=%5.3f m (err=%.3f m) | maxDriftXZ=%.4f m\n", jTop, std::abs(jTop - exactTopY), jDrift);
    std::printf("    Bullet 3 : topY=%5.3f m (err=%.3f m) | maxDriftXZ=%.4f m\n", bTop, std::abs(bTop - exactTopY), bDrift);

    VELOX_CHECK_MSG(std::abs(vTop - exactTopY) < 0.05f && vDrift < 0.05f, "Velox 3D 10-box vertical stack stability failed");
}

int main() {
    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();

    std::printf("==========================================================================\n");
    std::printf("  10-SECOND 3D ACCURACY AUDIT: VELOX 3D vs BOX3D vs JOLT 5.2 vs BULLET 3  \n");
    std::printf("==========================================================================\n");

    CompareFreeFall10s();
    CompareRestitution10s();
    CompareRamp10s(0.80f);
    CompareRamp10s(0.20f);
    CompareStack10s();

    std::printf("==========================================================================\n");
    std::printf("ALL VELOX 3D ACCURACY CHECKS PASSED!\n");

    JPH::UnregisterTypes();
    delete JPH::Factory::sInstance;
    JPH::Factory::sInstance = nullptr;
    return 0;
}
