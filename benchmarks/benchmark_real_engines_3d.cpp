/**
 * @file benchmark_real_engines_3d.cpp
 * @brief Live Native 3D Physics Benchmark: Velox 3D (XPBD) vs Jolt Physics v5.2 vs Bullet Physics 3.25.
 *
 * All three engines execute the exact same 3D scenes natively on the same CPU (single-threaded for
 * apples-to-apples solver comparison), measuring real wall-clock step time, uncapped FPS, and
 * real process memory delta (Working Set KB).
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

#include <iostream>
#include <vector>
#include <string>
#include <chrono>
#include <iomanip>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <algorithm>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
static size_t GetProcessMemoryKB() {
    PROCESS_MEMORY_COUNTERS_EX pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&pmc, sizeof(pmc))) {
        return pmc.PrivateUsage / 1024;
    }
    return 0;
}
#else
static size_t GetProcessMemoryKB() { return 0; }
#endif

// ============================================================================
// Jolt Physics Minimal Layer Boilerplate
// ============================================================================
namespace JoltLayers {
    static constexpr JPH::ObjectLayer NON_MOVING = 0;
    static constexpr JPH::ObjectLayer MOVING = 1;
    static constexpr JPH::ObjectLayer NUM_LAYERS = 2;
}
namespace JoltBPLayers {
    static constexpr JPH::BroadPhaseLayer NON_MOVING(0);
    static constexpr JPH::BroadPhaseLayer MOVING(1);
    static constexpr JPH::uint NUM_LAYERS(2);
}

class BenchObjectLayerPairFilter final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inA, JPH::ObjectLayer inB) const override {
        if (inA == JoltLayers::NON_MOVING) return inB == JoltLayers::MOVING;
        return true;
    }
};

class BenchBPLayerInterface final : public JPH::BroadPhaseLayerInterface {
public:
    BenchBPLayerInterface() {
        mMap[JoltLayers::NON_MOVING] = JoltBPLayers::NON_MOVING;
        mMap[JoltLayers::MOVING] = JoltBPLayers::MOVING;
    }
    JPH::uint GetNumBroadPhaseLayers() const override { return JoltBPLayers::NUM_LAYERS; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override { return mMap[inLayer]; }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override {
        return (inLayer == JoltBPLayers::NON_MOVING) ? "NON_MOVING" : "MOVING";
    }
#endif
private:
    JPH::BroadPhaseLayer mMap[JoltLayers::NUM_LAYERS];
};

class BenchObjectVsBPFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inA, JPH::BroadPhaseLayer inB) const override {
        if (inA == JoltLayers::NON_MOVING) return inB == JoltBPLayers::MOVING;
        return true;
    }
};

struct BenchRow {
    std::string engine;
    std::string arch;
    double avgMs;
    double fps;
    double memDeltaKB;
};

static void PrintTable(const std::string& title, const std::vector<BenchRow>& rows) {
    std::cout << "\n=================================================================================================\n";
    std::cout << " " << title << "\n";
    std::cout << "=================================================================================================\n";
    std::cout << "| " << std::left << std::setw(22) << "Engine (Live Native)"
              << " | " << std::setw(32) << "Solver Architecture"
              << " | " << std::right << std::setw(10) << "Step (ms)"
              << " | " << std::setw(10) << "FPS"
              << " | " << std::setw(11) << "Mem (KB)" << " |\n";
    std::cout << "| :---                   | :---                             | :---:      | :---:      | :---:       |\n";
    for (const auto& r : rows) {
        std::cout << "| " << std::left << std::setw(22) << r.engine
                  << " | " << std::setw(32) << r.arch
                  << " | " << std::right << std::fixed << std::setprecision(2) << std::setw(7) << r.avgMs << " ms"
                  << " | " << std::setprecision(1) << std::setw(6) << r.fps << " FPS"
                  << " | " << std::setprecision(0) << std::setw(8) << r.memDeltaKB << " KB |\n";
    }
    std::cout << std::flush;
}

// ============================================================================
// SCENARIO 1: 1,000-Cube 3D Stacking Grid (10x10x10)
// ============================================================================
static BenchRow BenchVelox_Cubes(int count, int frames) {
    size_t m0 = GetProcessMemoryKB();
    auto* w = Velox3D_CreateWorld();
    Velox3D_SetGravity(w, 0, -9.81f, 0);
    Velox3D_SetSubSteps(w, 4);

    auto floor = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, floor, 0, -2.0f, 0, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, floor, 0.0f, true);
    Velox3D_AddBoxCollider(w, floor, 100.0f, 2.0f, 100.0f);

    int side = 10, height = count / (side * side);
    for (int y = 0; y < height; ++y)
        for (int z = 0; z < side; ++z)
            for (int x = 0; x < side; ++x) {
                auto b = Velox3D_CreateEntity(w);
                Velox3D_AddTransform(w, b, (x - side / 2) * 1.2f, 0.5f + y * 1.1f, (z - side / 2) * 1.2f, 1, 0, 0, 0);
                Velox3D_AddMovement(w, b);
                Velox3D_AddRigidBody(w, b, 1.0f, false);
                Velox3D_AddBoxCollider(w, b, 0.5f, 0.5f, 0.5f);
                Velox3D_AddPhysicalMaterial(w, b, 0.5f, 0.3f, 0.0f);
            }

    for (int i = 0; i < 10; ++i) Velox3D_Step(w, 1.0f / 60.0f);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) Velox3D_Step(w, 1.0f / 60.0f);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    Velox3D_DestroyWorld(w);
    return {"Velox 3D", "Sub-stepped XPBD (4 substeps)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static BenchRow BenchJolt_Cubes(int count, int frames) {
    size_t m0 = GetProcessMemoryKB();
    JPH::TempAllocatorMalloc tempAlloc;
    JPH::JobSystemSingleThreaded jobSys(JPH::cMaxPhysicsJobs);
    BenchBPLayerInterface bpIface;
    BenchObjectVsBPFilter objVsBP;
    BenchObjectLayerPairFilter objPair;

    JPH::PhysicsSystem phys;
    phys.Init(4096, 0, 16384, 16384, bpIface, objVsBP, objPair);
    phys.SetGravity(JPH::Vec3(0, -9.81f, 0));
    auto& bi = phys.GetBodyInterface();

    JPH::ShapeRefC floorShape = JPH::BoxShapeSettings(JPH::Vec3(100.0f, 2.0f, 100.0f)).Create().Get();
    JPH::BodyCreationSettings floorCfg(floorShape, JPH::RVec3(0, -2.0f, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Static, JoltLayers::NON_MOVING);
    bi.CreateAndAddBody(floorCfg, JPH::EActivation::DontActivate);

    JPH::ShapeRefC boxShape = JPH::BoxShapeSettings(JPH::Vec3(0.5f, 0.5f, 0.5f)).Create().Get();
    int side = 10, height = count / (side * side);
    for (int y = 0; y < height; ++y)
        for (int z = 0; z < side; ++z)
            for (int x = 0; x < side; ++x) {
                JPH::BodyCreationSettings bCfg(boxShape, JPH::RVec3((x - side / 2) * 1.2f, 0.5f + y * 1.1f, (z - side / 2) * 1.2f), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, JoltLayers::MOVING);
                bCfg.mFriction = 0.5f;
                bCfg.mRestitution = 0.0f;
                bi.CreateAndAddBody(bCfg, JPH::EActivation::Activate);
            }
    phys.OptimizeBroadPhase();

    for (int i = 0; i < 10; ++i) phys.Update(1.0f / 60.0f, 1, &tempAlloc, &jobSys);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) phys.Update(1.0f / 60.0f, 1, &tempAlloc, &jobSys);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    return {"Jolt Physics v5.2", "Sequential Impulse (1-thread)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static BenchRow BenchBullet_Cubes(int count, int frames) {
    size_t m0 = GetProcessMemoryKB();
    auto* cfg = new btDefaultCollisionConfiguration();
    auto* disp = new btCollisionDispatcher(cfg);
    auto* bp = new btDbvtBroadphase();
    auto* solver = new btSequentialImpulseConstraintSolver();
    auto* world = new btDiscreteDynamicsWorld(disp, bp, solver, cfg);
    world->setGravity(btVector3(0, -9.81f, 0));

    auto* floorShape = new btBoxShape(btVector3(100, 2, 100));
    btTransform ft; ft.setIdentity(); ft.setOrigin(btVector3(0, -2, 0));
    auto* floorMS = new btDefaultMotionState(ft);
    auto* floorBody = new btRigidBody(btRigidBody::btRigidBodyConstructionInfo(0.0f, floorMS, floorShape));
    world->addRigidBody(floorBody);

    auto* boxShape = new btBoxShape(btVector3(0.5f, 0.5f, 0.5f));
    btVector3 inertia(0, 0, 0);
    boxShape->calculateLocalInertia(1.0f, inertia);

    std::vector<btRigidBody*> bodies;
    std::vector<btDefaultMotionState*> states;
    int side = 10, height = count / (side * side);
    for (int y = 0; y < height; ++y)
        for (int z = 0; z < side; ++z)
            for (int x = 0; x < side; ++x) {
                btTransform tr; tr.setIdentity();
                tr.setOrigin(btVector3((x - side / 2) * 1.2f, 0.5f + y * 1.1f, (z - side / 2) * 1.2f));
                auto* ms = new btDefaultMotionState(tr);
                btRigidBody::btRigidBodyConstructionInfo ci(1.0f, ms, boxShape, inertia);
                ci.m_friction = 0.5f; ci.m_restitution = 0.0f;
                auto* body = new btRigidBody(ci);
                world->addRigidBody(body);
                bodies.push_back(body);
                states.push_back(ms);
            }

    for (int i = 0; i < 10; ++i) world->stepSimulation(1.0f / 60.0f, 1, 1.0f / 60.0f);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) world->stepSimulation(1.0f / 60.0f, 1, 1.0f / 60.0f);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    for (size_t i = 0; i < bodies.size(); ++i) { world->removeRigidBody(bodies[i]); delete bodies[i]; delete states[i]; }
    world->removeRigidBody(floorBody); delete floorBody; delete floorMS;
    delete boxShape; delete floorShape;
    delete world; delete solver; delete bp; delete disp; delete cfg;
    return {"Bullet Physics 3.25", "Dbvt + Sequential Impulse PGS", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static BenchRow BenchBox3D_Cubes(int count, int frames) {
    size_t m0 = GetProcessMemoryKB();
    b3WorldDef wdef = b3DefaultWorldDef();
    wdef.gravity = {0.0f, -9.81f, 0.0f};
    b3WorldId w = b3CreateWorld(&wdef);

    b3BodyDef fdef = b3DefaultBodyDef();
    fdef.position = {0.0f, -2.0f, 0.0f};
    b3BodyId fl = b3CreateBody(w, &fdef);
    b3ShapeDef fsdef = b3DefaultShapeDef();
    b3BoxHull fhull = b3MakeBoxHull(100.0f, 2.0f, 100.0f);
    b3CreateHullShape(fl, &fsdef, &fhull.base);

    b3BoxHull bhull = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
    b3ShapeDef bsdef = b3DefaultShapeDef();
    bsdef.density = 1.0f;
    bsdef.baseMaterial.friction = 0.5f;
    bsdef.baseMaterial.restitution = 0.0f;

    int side = 10, height = count / (side * side);
    for (int y = 0; y < height; ++y)
        for (int z = 0; z < side; ++z)
            for (int x = 0; x < side; ++x) {
                b3BodyDef bdef = b3DefaultBodyDef();
                bdef.type = b3_dynamicBody;
                bdef.position = {(x - side / 2) * 1.2f, 0.5f + y * 1.1f, (z - side / 2) * 1.2f};
                b3BodyId b = b3CreateBody(w, &bdef);
                b3CreateHullShape(b, &bsdef, &bhull.base);
            }

    for (int i = 0; i < 10; ++i) b3World_Step(w, 1.0f / 60.0f, 4);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) b3World_Step(w, 1.0f / 60.0f, 4);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    b3DestroyWorld(w);
    return {"Box3D (Erin Catto)", "Soft Step C17 (4 substeps)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

// ============================================================================
// SCENARIO 2: 2,000-Sphere 3D Dynamic Swarm
// ============================================================================
static BenchRow BenchVelox_Spheres(int count, int frames) {
    size_t m0 = GetProcessMemoryKB();
    auto* w = Velox3D_CreateWorld();
    Velox3D_SetGravity(w, 0, -9.81f, 0);
    Velox3D_SetSubSteps(w, 4);

    auto floor = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, floor, 0, -2.0f, 0, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, floor, 0.0f, true);
    Velox3D_AddBoxCollider(w, floor, 200.0f, 2.0f, 200.0f);

    int side = (int)std::cbrt((double)count) + 1;
    int spawned = 0;
    for (int y = 0; y < side && spawned < count; ++y)
        for (int z = 0; z < side && spawned < count; ++z)
            for (int x = 0; x < side && spawned < count; ++x) {
                auto s = Velox3D_CreateEntity(w);
                Velox3D_AddTransform(w, s, (x - side / 2) * 1.5f, 1.5f + y * 1.5f, (z - side / 2) * 1.5f, 1, 0, 0, 0);
                Velox3D_AddMovement(w, s);
                Velox3D_AddRigidBody(w, s, 1.0f, false);
                Velox3D_AddSphereCollider(w, s, 0.5f);
                Velox3D_AddPhysicalMaterial(w, s, 0.3f, 0.2f, 0.5f);
                spawned++;
            }

    for (int i = 0; i < 10; ++i) Velox3D_Step(w, 1.0f / 60.0f);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) Velox3D_Step(w, 1.0f / 60.0f);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    Velox3D_DestroyWorld(w);
    return {"Velox 3D", "Dynamic BVH + XPBD (4 substeps)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static BenchRow BenchJolt_Spheres(int count, int frames) {
    size_t m0 = GetProcessMemoryKB();
    JPH::TempAllocatorMalloc tempAlloc;
    JPH::JobSystemSingleThreaded jobSys(JPH::cMaxPhysicsJobs);
    BenchBPLayerInterface bpIface;
    BenchObjectVsBPFilter objVsBP;
    BenchObjectLayerPairFilter objPair;

    JPH::PhysicsSystem phys;
    phys.Init(4096, 0, 16384, 16384, bpIface, objVsBP, objPair);
    phys.SetGravity(JPH::Vec3(0, -9.81f, 0));
    auto& bi = phys.GetBodyInterface();

    JPH::ShapeRefC floorShape = JPH::BoxShapeSettings(JPH::Vec3(200.0f, 2.0f, 200.0f)).Create().Get();
    bi.CreateAndAddBody(JPH::BodyCreationSettings(floorShape, JPH::RVec3(0, -2.0f, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Static, JoltLayers::NON_MOVING), JPH::EActivation::DontActivate);

    JPH::ShapeRefC sphShape = JPH::SphereShapeSettings(0.5f).Create().Get();
    int side = (int)std::cbrt((double)count) + 1;
    int spawned = 0;
    for (int y = 0; y < side && spawned < count; ++y)
        for (int z = 0; z < side && spawned < count; ++z)
            for (int x = 0; x < side && spawned < count; ++x) {
                JPH::BodyCreationSettings sCfg(sphShape, JPH::RVec3((x - side / 2) * 1.5f, 1.5f + y * 1.5f, (z - side / 2) * 1.5f), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, JoltLayers::MOVING);
                sCfg.mFriction = 0.3f; sCfg.mRestitution = 0.5f;
                bi.CreateAndAddBody(sCfg, JPH::EActivation::Activate);
                spawned++;
            }
    phys.OptimizeBroadPhase();

    for (int i = 0; i < 10; ++i) phys.Update(1.0f / 60.0f, 1, &tempAlloc, &jobSys);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) phys.Update(1.0f / 60.0f, 1, &tempAlloc, &jobSys);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    return {"Jolt Physics v5.2", "QuadTree BVH (1-thread)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static BenchRow BenchBullet_Spheres(int count, int frames) {
    size_t m0 = GetProcessMemoryKB();
    auto* cfg = new btDefaultCollisionConfiguration();
    auto* disp = new btCollisionDispatcher(cfg);
    auto* bp = new btDbvtBroadphase();
    auto* solver = new btSequentialImpulseConstraintSolver();
    auto* world = new btDiscreteDynamicsWorld(disp, bp, solver, cfg);
    world->setGravity(btVector3(0, -9.81f, 0));

    auto* floorShape = new btBoxShape(btVector3(200, 2, 200));
    btTransform ft; ft.setIdentity(); ft.setOrigin(btVector3(0, -2, 0));
    auto* floorMS = new btDefaultMotionState(ft);
    auto* floorBody = new btRigidBody(btRigidBody::btRigidBodyConstructionInfo(0.0f, floorMS, floorShape));
    world->addRigidBody(floorBody);

    auto* sphShape = new btSphereShape(0.5f);
    btVector3 inertia(0, 0, 0);
    sphShape->calculateLocalInertia(1.0f, inertia);

    std::vector<btRigidBody*> bodies;
    std::vector<btDefaultMotionState*> states;
    int side = (int)std::cbrt((double)count) + 1;
    int spawned = 0;
    for (int y = 0; y < side && spawned < count; ++y)
        for (int z = 0; z < side && spawned < count; ++z)
            for (int x = 0; x < side && spawned < count; ++x) {
                btTransform tr; tr.setIdentity();
                tr.setOrigin(btVector3((x - side / 2) * 1.5f, 1.5f + y * 1.5f, (z - side / 2) * 1.5f));
                auto* ms = new btDefaultMotionState(tr);
                btRigidBody::btRigidBodyConstructionInfo ci(1.0f, ms, sphShape, inertia);
                ci.m_friction = 0.3f; ci.m_restitution = 0.5f;
                auto* body = new btRigidBody(ci);
                world->addRigidBody(body);
                bodies.push_back(body);
                states.push_back(ms);
                spawned++;
            }

    for (int i = 0; i < 10; ++i) world->stepSimulation(1.0f / 60.0f, 1, 1.0f / 60.0f);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) world->stepSimulation(1.0f / 60.0f, 1, 1.0f / 60.0f);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    for (size_t i = 0; i < bodies.size(); ++i) { world->removeRigidBody(bodies[i]); delete bodies[i]; delete states[i]; }
    world->removeRigidBody(floorBody); delete floorBody; delete floorMS;
    delete sphShape; delete floorShape;
    delete world; delete solver; delete bp; delete disp; delete cfg;
    return {"Bullet Physics 3.25", "Dbvt + Sequential Impulse PGS", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static BenchRow BenchBox3D_Spheres(int count, int frames) {
    size_t m0 = GetProcessMemoryKB();
    b3WorldDef wdef = b3DefaultWorldDef();
    wdef.gravity = {0.0f, -9.81f, 0.0f};
    b3WorldId w = b3CreateWorld(&wdef);

    b3BodyDef fdef = b3DefaultBodyDef();
    fdef.position = {0.0f, -2.0f, 0.0f};
    b3BodyId fl = b3CreateBody(w, &fdef);
    b3ShapeDef fsdef = b3DefaultShapeDef();
    b3BoxHull fhull = b3MakeBoxHull(200.0f, 2.0f, 200.0f);
    b3CreateHullShape(fl, &fsdef, &fhull.base);

    b3Sphere sph = {{0.0f, 0.0f, 0.0f}, 0.5f};
    b3ShapeDef ssdef = b3DefaultShapeDef();
    ssdef.density = 1.0f;
    ssdef.baseMaterial.friction = 0.3f;
    ssdef.baseMaterial.restitution = 0.5f;

    int side = (int)std::cbrt((double)count) + 1;
    int spawned = 0;
    for (int y = 0; y < side && spawned < count; ++y)
        for (int z = 0; z < side && spawned < count; ++z)
            for (int x = 0; x < side && spawned < count; ++x) {
                b3BodyDef bdef = b3DefaultBodyDef();
                bdef.type = b3_dynamicBody;
                bdef.position = {(x - side / 2) * 1.5f, 1.5f + y * 1.5f, (z - side / 2) * 1.5f};
                b3BodyId b = b3CreateBody(w, &bdef);
                b3CreateSphereShape(b, &ssdef, &sph);
                spawned++;
            }

    for (int i = 0; i < 10; ++i) b3World_Step(w, 1.0f / 60.0f, 4);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) b3World_Step(w, 1.0f / 60.0f, 4);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    b3DestroyWorld(w);
    return {"Box3D (Erin Catto)", "Dynamic BVH + Soft Step (4sub)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

// ============================================================================
// SCENARIO 3: 500-Body 3D Joint Constraint Chain
// ============================================================================
static BenchRow BenchVelox_Chain(int links, int frames) {
    size_t m0 = GetProcessMemoryKB();
    auto* w = Velox3D_CreateWorld();
    Velox3D_SetGravity(w, 0, -9.81f, 0);
    Velox3D_SetSubSteps(w, 4);

    auto prev = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, prev, 0, 600.0f, 0, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, prev, 0.0f, true);

    for (int i = 1; i <= links; ++i) {
        auto curr = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, curr, (float)i * 1.0f, 600.0f, 0, 1, 0, 0, 0);
        Velox3D_AddMovement(w, curr);
        Velox3D_AddRigidBody(w, curr, 1.0f, false);
        Velox3D_AddDistanceJoint(w, prev, curr, 1.0f, 0.0f);
        prev = curr;
    }

    for (int i = 0; i < 10; ++i) Velox3D_Step(w, 1.0f / 60.0f);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) Velox3D_Step(w, 1.0f / 60.0f);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    Velox3D_DestroyWorld(w);
    return {"Velox 3D", "XPBD Distance Constraints (4sub)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static BenchRow BenchJolt_Chain(int links, int frames) {
    size_t m0 = GetProcessMemoryKB();
    JPH::TempAllocatorMalloc tempAlloc;
    JPH::JobSystemSingleThreaded jobSys(JPH::cMaxPhysicsJobs);
    BenchBPLayerInterface bpIface;
    BenchObjectVsBPFilter objVsBP;
    BenchObjectLayerPairFilter objPair;

    JPH::PhysicsSystem phys;
    phys.Init(1024, 0, 1024, 2048, bpIface, objVsBP, objPair);
    phys.SetGravity(JPH::Vec3(0, -9.81f, 0));
    auto& bi = phys.GetBodyInterface();

    JPH::ShapeRefC sphShape = JPH::SphereShapeSettings(0.2f).Create().Get();
    JPH::Body* prevBody = bi.CreateBody(JPH::BodyCreationSettings(sphShape, JPH::RVec3(0, 600.0f, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Static, JoltLayers::NON_MOVING));
    bi.AddBody(prevBody->GetID(), JPH::EActivation::DontActivate);

    for (int i = 1; i <= links; ++i) {
        JPH::Body* currBody = bi.CreateBody(JPH::BodyCreationSettings(sphShape, JPH::RVec3((float)i * 1.0f, 600.0f, 0), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, JoltLayers::MOVING));
        bi.AddBody(currBody->GetID(), JPH::EActivation::Activate);
        JPH::DistanceConstraintSettings dc;
        dc.mPoint1 = JPH::RVec3((float)(i - 1), 600.0f, 0);
        dc.mPoint2 = JPH::RVec3((float)i, 600.0f, 0);
        dc.mMinDistance = 1.0f;
        dc.mMaxDistance = 1.0f;
        phys.AddConstraint(dc.Create(*prevBody, *currBody));
        prevBody = currBody;
    }
    phys.OptimizeBroadPhase();

    for (int i = 0; i < 10; ++i) phys.Update(1.0f / 60.0f, 1, &tempAlloc, &jobSys);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) phys.Update(1.0f / 60.0f, 1, &tempAlloc, &jobSys);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    return {"Jolt Physics v5.2", "Distance Constraints (1-thread)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static BenchRow BenchBullet_Chain(int links, int frames) {
    size_t m0 = GetProcessMemoryKB();
    auto* cfg = new btDefaultCollisionConfiguration();
    auto* disp = new btCollisionDispatcher(cfg);
    auto* bp = new btDbvtBroadphase();
    auto* solver = new btSequentialImpulseConstraintSolver();
    auto* world = new btDiscreteDynamicsWorld(disp, bp, solver, cfg);
    world->setGravity(btVector3(0, -9.81f, 0));

    auto* sphShape = new btSphereShape(0.2f);
    btVector3 inertia(0, 0, 0);
    sphShape->calculateLocalInertia(1.0f, inertia);

    std::vector<btRigidBody*> bodies;
    std::vector<btDefaultMotionState*> states;
    std::vector<btTypedConstraint*> constraints;

    btTransform tr0; tr0.setIdentity(); tr0.setOrigin(btVector3(0, 600.0f, 0));
    auto* ms0 = new btDefaultMotionState(tr0);
    auto* prevBody = new btRigidBody(btRigidBody::btRigidBodyConstructionInfo(0.0f, ms0, sphShape));
    world->addRigidBody(prevBody);
    bodies.push_back(prevBody); states.push_back(ms0);

    for (int i = 1; i <= links; ++i) {
        btTransform tr; tr.setIdentity(); tr.setOrigin(btVector3((float)i, 600.0f, 0));
        auto* ms = new btDefaultMotionState(tr);
        auto* currBody = new btRigidBody(btRigidBody::btRigidBodyConstructionInfo(1.0f, ms, sphShape, inertia));
        world->addRigidBody(currBody);
        auto* p2p = new btPoint2PointConstraint(*prevBody, *currBody, btVector3(0.5f, 0, 0), btVector3(-0.5f, 0, 0));
        world->addConstraint(p2p, true);
        bodies.push_back(currBody); states.push_back(ms); constraints.push_back(p2p);
        prevBody = currBody;
    }

    for (int i = 0; i < 10; ++i) world->stepSimulation(1.0f / 60.0f, 1, 1.0f / 60.0f);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) world->stepSimulation(1.0f / 60.0f, 1, 1.0f / 60.0f);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    for (auto* c : constraints) { world->removeConstraint(c); delete c; }
    for (size_t i = 0; i < bodies.size(); ++i) { world->removeRigidBody(bodies[i]); delete bodies[i]; delete states[i]; }
    delete sphShape; delete world; delete solver; delete bp; delete disp; delete cfg;
    return {"Bullet Physics 3.25", "P2P PGS Constraints (1-thread)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static BenchRow BenchBox3D_Chain(int links, int frames) {
    size_t m0 = GetProcessMemoryKB();
    b3WorldDef wdef = b3DefaultWorldDef();
    wdef.gravity = {0.0f, -9.81f, 0.0f};
    b3WorldId w = b3CreateWorld(&wdef);

    b3Sphere sph = {{0.0f, 0.0f, 0.0f}, 0.2f};
    b3ShapeDef ssdef = b3DefaultShapeDef();
    ssdef.density = 1.0f;

    b3BodyDef adef = b3DefaultBodyDef();
    adef.position = {0.0f, 600.0f, 0.0f};
    b3BodyId prev = b3CreateBody(w, &adef);
    b3CreateSphereShape(prev, &ssdef, &sph);

    for (int i = 1; i <= links; ++i) {
        b3BodyDef bdef = b3DefaultBodyDef();
        bdef.type = b3_dynamicBody;
        bdef.position = {(float)i, 600.0f, 0.0f};
        b3BodyId curr = b3CreateBody(w, &bdef);
        b3CreateSphereShape(curr, &ssdef, &sph);

        b3DistanceJointDef jd = b3DefaultDistanceJointDef();
        jd.base.bodyIdA = prev;
        jd.base.bodyIdB = curr;
        jd.length = 1.0f;
        b3CreateDistanceJoint(w, &jd);
        prev = curr;
    }

    for (int i = 0; i < 10; ++i) b3World_Step(w, 1.0f / 60.0f, 4);
    size_t m1 = GetProcessMemoryKB();

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) b3World_Step(w, 1.0f / 60.0f, 4);
    auto t1 = std::chrono::high_resolution_clock::now();

    double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / frames;
    b3DestroyWorld(w);
    return {"Box3D (Erin Catto)", "Distance Constraints (4 substeps)", avgMs, 1000.0 / avgMs, m1 > m0 ? (double)(m1 - m0) : 0.0};
}

static void JoltTraceImpl(const char* fmt, ...) {
    va_list list; va_start(list, fmt);
    std::vfprintf(stderr, fmt, list);
    std::fprintf(stderr, "\n");
    std::fflush(stderr);
    va_end(list);
}

int main() {
    JPH::RegisterDefaultAllocator();
    JPH::Trace = JoltTraceImpl;
#ifdef JPH_ENABLE_ASSERTS
    JPH::AssertFailed = [](const char* expr, const char* msg, const char* file, JPH::uint line) -> bool {
        std::fprintf(stderr, "[JOLT ASSERT] %s:%u: (%s) %s\n", file, line, expr, msg ? msg : "");
        std::fflush(stderr);
        return true;
    };
#endif
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();

    std::cout << "=================================================================================================\n";
    std::cout << "  LIVE NATIVE 3D PHYSICS BENCHMARK: VELOX 3D vs BOX3D vs JOLT PHYSICS v5.2 vs BULLET 3.25        \n";
    std::cout << "  (All 4 engines run live on the same CPU, single-threaded, 100 measured frames @ 60 Hz)         \n";
    std::cout << "=================================================================================================\n" << std::flush;

    auto runScenario = [](const std::string& title,
                          std::vector<std::pair<const char*, BenchRow(*)()>> runners) {
        std::vector<BenchRow> rows;
        for (auto& kv : runners) {
            std::cout << "  [Running] " << title << " -> " << kv.first << "..." << std::flush;
            BenchRow r = kv.second();
            std::cout << " done (" << std::fixed << std::setprecision(2) << r.avgMs << " ms)\n" << std::flush;
            rows.push_back(r);
        }
        PrintTable(title, rows);
    };

    runScenario("Scenario 1: 1,000-Cube 3D Stacking Grid (10x10x10)", {
        {"Velox 3D", [](){ return BenchVelox_Cubes(1000, 100); }},
        {"Box3D", [](){ return BenchBox3D_Cubes(1000, 100); }},
        {"Jolt 5.2", [](){ return BenchJolt_Cubes(1000, 100); }},
        {"Bullet 3.25", [](){ return BenchBullet_Cubes(1000, 100); }}
    });

    runScenario("Scenario 2: 2,000-Sphere 3D Dynamic Swarm", {
        {"Velox 3D", [](){ return BenchVelox_Spheres(2000, 100); }},
        {"Box3D", [](){ return BenchBox3D_Spheres(2000, 100); }},
        {"Jolt 5.2", [](){ return BenchJolt_Spheres(2000, 100); }},
        {"Bullet 3.25", [](){ return BenchBullet_Spheres(2000, 100); }}
    });

    runScenario("Scenario 3: 500-Body 3D Joint Constraint Chain", {
        {"Velox 3D", [](){ return BenchVelox_Chain(500, 100); }},
        {"Box3D", [](){ return BenchBox3D_Chain(500, 100); }},
        {"Jolt 5.2", [](){ return BenchJolt_Chain(500, 100); }},
        {"Bullet 3.25", [](){ return BenchBullet_Chain(500, 100); }}
    });

    std::cout << "\nLive 3D multi-engine benchmark completed.\n";

    JPH::UnregisterTypes();
    delete JPH::Factory::sInstance;
    JPH::Factory::sInstance = nullptr;
    return 0;
}
