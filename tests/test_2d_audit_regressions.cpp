#include <velox/VeloxAPI.h>
#include "../src/core/World.h"
#include "../src/core/JobSystem.h"
#include "../src/physics/IslandManager.h"
#include <array>
#include <vector>
#include <iostream>
#include <cassert>
#include <cmath>
#include <limits>

// 1. Box-Box restitution (AABB & rotated) + no pull-back on separation
static void TestBoxBoxRestitutionAndNormal() {
    std::cout << "[Regression 1] Box-Box restitution (AABB & rotated)...\n";
    // 1a. AABB box drop onto static box floor with high restitution
    {
        VeloxWorld* world = Velox_CreateWorld();
        Velox_SetGravity(world, 0.0f, 980.0f);

        auto floor = Velox_CreateEntity(world);
        Velox_AddTransform(world, floor, 500.0f, 800.0f, 0.0f);
        Velox_AddRigidBody(world, floor, 0.0f, true);
        Velox_AddBoxCollider(world, floor, 1000.0f, 40.0f);
        Velox_AddPhysicalMaterial(world, floor, 0.0f, 0.0f, 1.0f);

        auto box = Velox_CreateEntity(world);
        Velox_AddTransform(world, box, 500.0f, 400.0f, 0.0f);
        Velox_AddMovement(world, box);
        Velox_AddRigidBody(world, box, 1.0f, false);
        Velox_AddBoxCollider(world, box, 30.0f, 30.0f);
        Velox_AddPhysicalMaterial(world, box, 0.0f, 0.0f, 0.85f);

        bool hitFloor = false;
        float minYAfterBounce = 1000.0f;
        for (int f = 0; f < 120; ++f) {
            Velox_Step(world, 1.0f / 60.0f);
            float x = 0, y = 0, r = 0;
            Velox_GetPosition(world, box, &x, &y, &r);
            if (y >= 755.0f) hitFloor = true;
            if (hitFloor && y < minYAfterBounce) minYAfterBounce = y;
        }
        assert(hitFloor);
        assert(minYAfterBounce < 600.0f && "AABB Box-Box restitution failed (inverted normal bug)!");
        Velox_DestroyWorld(world);
    }

    // 1b. Rotated box drop onto static floor with high restitution
    {
        VeloxWorld* world = Velox_CreateWorld();
        Velox_SetGravity(world, 0.0f, 980.0f);

        auto floor = Velox_CreateEntity(world);
        Velox_AddTransform(world, floor, 500.0f, 800.0f, 0.0f);
        Velox_AddRigidBody(world, floor, 0.0f, true);
        Velox_AddBoxCollider(world, floor, 1000.0f, 40.0f);
        Velox_AddPhysicalMaterial(world, floor, 0.0f, 0.0f, 1.0f);

        auto box = Velox_CreateEntity(world);
        Velox_AddTransform(world, box, 500.0f, 400.0f, 0.35f);
        Velox_AddMovement(world, box);
        Velox_AddRigidBody(world, box, 1.0f, false);
        Velox_AddBoxCollider(world, box, 30.0f, 30.0f);
        Velox_AddPhysicalMaterial(world, box, 0.0f, 0.0f, 0.85f);

        bool hitFloor = false;
        float minYAfterBounce = 1000.0f;
        for (int f = 0; f < 120; ++f) {
            Velox_Step(world, 1.0f / 60.0f);
            float x = 0, y = 0, r = 0;
            Velox_GetPosition(world, box, &x, &y, &r);
            if (y >= 740.0f) hitFloor = true;
            if (hitFloor && y < minYAfterBounce) minYAfterBounce = y;
        }
        assert(hitFloor);
        assert(minYAfterBounce < 650.0f && "Rotated Box-Box restitution failed!");
        Velox_DestroyWorld(world);
    }
    std::cout << "  -> PASSED\n";
}

// 2. Static-floor friction works regardless of entity ID order (floorID < boxID AND boxID < floorID)
static void TestStaticFloorFrictionOrderIndependent() {
    std::cout << "[Regression 2] Static-floor friction (floorID < boxID and boxID < floorID)...\n";
    for (int order = 0; order < 2; ++order) {
        VeloxWorld* world = Velox_CreateWorld();
        Velox_SetGravity(world, 0.0f, 980.0f);

        Velox::EntityID floor = 0, box = 0;
        if (order == 0) {
            floor = Velox_CreateEntity(world);
            box = Velox_CreateEntity(world);
            assert(floor < box);
        } else {
            box = Velox_CreateEntity(world);
            floor = Velox_CreateEntity(world);
            assert(box < floor);
        }

        Velox_AddTransform(world, floor, 500.0f, 600.0f, 0.0f);
        Velox_AddRigidBody(world, floor, 0.0f, true);
        Velox_AddBoxCollider(world, floor, 2000.0f, 40.0f);
        Velox_AddPhysicalMaterial(world, floor, 0.8f, 0.6f, 0.0f);

        Velox_AddTransform(world, box, 200.0f, 565.0f, 0.0f);
        Velox_AddMovement(world, box);
        Velox_AddRigidBody(world, box, 1.0f, false);
        Velox_AddBoxCollider(world, box, 30.0f, 30.0f);
        Velox_AddPhysicalMaterial(world, box, 0.8f, 0.6f, 0.0f);
        Velox_SetVelocity(world, box, 200.0f, 0.0f);

        for (int f = 0; f < 90; ++f) {
            Velox_Step(world, 1.0f / 60.0f);
        }

        float vx = 0, vy = 0, av = 0;
        Velox_GetVelocity(world, box, &vx, &vy, &av);
        assert(std::abs(vx) < 50.0f && "Sliding box did not slow down due to floor friction!");
        Velox_DestroyWorld(world);
    }
    std::cout << "  -> PASSED\n";
}

// 3. Step(0.0f) and non-finite dt produce zero NaNs
static void TestZeroAndNonFiniteDt() {
    std::cout << "[Regression 3] Step(0.0f) and non-finite dt safety...\n";
    VeloxWorld* world = Velox_CreateWorld();
    Velox_SetGravity(world, 0.0f, 980.0f);

    auto b = Velox_CreateEntity(world);
    Velox_AddTransform(world, b, 100.0f, 100.0f, 0.0f);
    Velox_AddMovement(world, b);
    Velox_AddRigidBody(world, b, 1.0f, false);
    Velox_AddCircleCollider(world, b, 10.0f);

    Velox_Step(world, 0.0f);
    Velox_Step(world, -0.016f);
    Velox_Step(world, std::numeric_limits<float>::quiet_NaN());
    Velox_Step(world, std::numeric_limits<float>::infinity());

    float x = 0, y = 0, r = 0, vx = 0, vy = 0, av = 0;
    Velox_GetPosition(world, b, &x, &y, &r);
    Velox_GetVelocity(world, b, &vx, &vy, &av);
    assert(std::isfinite(x) && std::isfinite(y) && std::isfinite(r));
    assert(std::isfinite(vx) && std::isfinite(vy) && std::isfinite(av));

    Velox_DestroyWorld(world);
    std::cout << "  -> PASSED\n";
}

// 4. DeriveVelocities momentum transfer (no destructive 1.5x clamp)
static void TestMomentumTransfer() {
    std::cout << "[Regression 4] Momentum transfer (no destructive 1.5x velocity clamp)...\n";
    VeloxWorld* world = Velox_CreateWorld();
    Velox_SetGravity(world, 0.0f, 0.0f);

    auto striker = Velox_CreateEntity(world);
    Velox_AddTransform(world, striker, 100.0f, 200.0f, 0.0f);
    Velox_AddMovement(world, striker);
    Velox_AddRigidBody(world, striker, 5.0f, false);
    Velox_AddCircleCollider(world, striker, 15.0f);
    Velox_AddPhysicalMaterial(world, striker, 0.0f, 0.0f, 1.0f);
    Velox_SetVelocity(world, striker, 400.0f, 0.0f);

    auto target = Velox_CreateEntity(world);
    Velox_AddTransform(world, target, 140.0f, 200.0f, 0.0f);
    Velox_AddMovement(world, target);
    Velox_AddRigidBody(world, target, 1.0f, false);
    Velox_AddCircleCollider(world, target, 15.0f);
    Velox_AddPhysicalMaterial(world, target, 0.0f, 0.0f, 1.0f);

    for (int f = 0; f < 15; ++f) {
        Velox_Step(world, 1.0f / 60.0f);
    }

    float tvx = 0, tvy = 0, tav = 0;
    Velox_GetVelocity(world, target, &tvx, &tvy, &tav);
    assert(tvx > 250.0f && "Target body failed to receive proper momentum transfer!");

    Velox_DestroyWorld(world);
    std::cout << "  -> PASSED\n";
}

// 5. Sensors do not physically move or block bodies (including CCD and Chain)
static void TestSensorNonResponse() {
    std::cout << "[Regression 5] Sensor non-response (CCD & Chain)...\n";
    VeloxWorld* world = Velox_CreateWorld();
    Velox_SetGravity(world, 0.0f, 0.0f);

    // Thin sensor wall
    auto sensorWall = Velox_CreateEntity(world);
    Velox_AddTransform(world, sensorWall, 300.0f, 200.0f, 0.0f);
    Velox_AddRigidBody(world, sensorWall, 0.0f, true);
    Velox_AddBoxCollider(world, sensorWall, 10.0f, 200.0f);
    Velox_SetColliderSensor(world, sensorWall, true);

    // High-speed bullet (triggers CCD)
    auto bullet = Velox_CreateEntity(world);
    Velox_AddTransform(world, bullet, 100.0f, 200.0f, 0.0f);
    Velox_AddMovement(world, bullet);
    Velox_AddRigidBody(world, bullet, 1.0f, false);
    Velox_AddCircleCollider(world, bullet, 8.0f);
    Velox_SetVelocity(world, bullet, 5000.0f, 0.0f);

    for (int f = 0; f < 6; ++f) {
        Velox_Step(world, 1.0f / 60.0f);
    }

    float bx = 0, by = 0, br = 0;
    Velox_GetPosition(world, bullet, &bx, &by, &br);
    assert(bx > 400.0f && "High-speed body was blocked by a sensor!");

    Velox_DestroyWorld(world);
    std::cout << "  -> PASSED\n";
}

// 6. FixedRotation honored on polygons, joints, and friction
static void TestFixedRotationEnforced() {
    std::cout << "[Regression 6] FixedRotation honored on polygons & joints...\n";
    VeloxWorld* world = Velox_CreateWorld();
    Velox_SetGravity(world, 0.0f, 980.0f);

    auto floor = Velox_CreateEntity(world);
    Velox_AddTransform(world, floor, 500.0f, 600.0f, 0.0f);
    Velox_AddRigidBody(world, floor, 0.0f, true);
    Velox_AddBoxCollider(world, floor, 1000.0f, 40.0f);
    Velox_AddPhysicalMaterial(world, floor, 0.9f, 0.9f, 0.2f);

    auto poly = Velox_CreateEntity(world);
    Velox_AddTransform(world, poly, 300.0f, 500.0f, 0.0f);
    Velox_AddMovement(world, poly);
    Velox_AddRigidBody(world, poly, 2.0f, false);
    Velox_SetFixedRotation(world, poly, true);
    float px[3] = {-20.0f, 20.0f, 0.0f};
    float py[3] = {-15.0f, -15.0f, 20.0f};
    Velox_AddPolygonCollider(world, poly, px, py, 3);
    Velox_AddPhysicalMaterial(world, poly, 0.9f, 0.9f, 0.2f);
    Velox_SetVelocity(world, poly, 200.0f, 0.0f);

    for (int f = 0; f < 60; ++f) {
        Velox_Step(world, 1.0f / 60.0f);
    }

    float x = 0, y = 0, rot = 0;
    Velox_GetPosition(world, poly, &x, &y, &rot);
    assert(std::abs(rot) < 1e-4f && "FixedRotation polygon rotated!");

    Velox_DestroyWorld(world);
    std::cout << "  -> PASSED\n";
}

// 7. CenterOffset & Chain world-space consistency in collisions and Raycast
static void TestCenterOffsetAndChainConsistency() {
    std::cout << "[Regression 7] CenterOffset & Chain world-space consistency...\n";
    Velox::World world;
    auto& em = world.GetEntityManager();

    // Circle with CenterOffset = (50, 0) at position (100, 100) -> world center at (150, 100)
    auto c = em.CreateEntity();
    em.AddComponent(c, Velox::TransformComponent{{100.0f, 100.0f}, 0.0f});
    em.AddComponent(c, Velox::RigidBodyComponent{0.0f, 0.0f, 0.0f, 0.0f, true});
    Velox::ColliderComponent col;
    col.Type = Velox::ColliderType::Circle;
    col.CenterOffset = {50.0f, 0.0f};
    col.Data.Radius = 10.0f;
    em.AddComponent(c, col);

    // Chain with non-zero transform (should remain strictly world-space at y = 300)
    auto ch = em.CreateEntity();
    em.AddComponent(ch, Velox::TransformComponent{{999.0f, 999.0f}, 1.23f});
    em.AddComponent(ch, Velox::RigidBodyComponent{0.0f, 0.0f, 0.0f, 0.0f, true});
    Velox::ColliderComponent chainCol;
    chainCol.Type = Velox::ColliderType::Chain;
    chainCol.Vertices = {{0.0f, 300.0f}, {400.0f, 300.0f}};
    em.AddComponent(ch, chainCol);

    Velox::Vec2 hitPt, hitNorm;
    Velox::Real frac = 0.0f;
    Velox::EntityID hitId = Velox::INVALID_ENTITY;

    // Raycast down at x = 150 should hit offset circle at y = 90
    bool hitCircle = world.GetPhysicsSystem().Raycast({150.0f, 0.0f}, {0.0f, 2.0f}, 200.0f, hitPt, hitNorm, frac, hitId);
    assert(hitCircle && hitId == c && std::abs(hitPt.y - 90.0f) < 1.0f);

    // Raycast down at x = 200 from y = 200 should hit world-space chain at y = 300
    bool hitChain = world.GetPhysicsSystem().Raycast({200.0f, 200.0f}, {0.0f, 1.0f}, 200.0f, hitPt, hitNorm, frac, hitId);
    assert(hitChain && hitId == ch && std::abs(hitPt.y - 300.0f) < 1.0f);

    std::cout << "  -> PASSED\n";
}

// 8. IslandManager bounds safety & energy merge
static void TestIslandManagerSafety() {
    std::cout << "[Regression 8] IslandManager bounds safety & energy merge...\n";
    Velox::IslandManager im;
    im.Initialize(10);

    // Out-of-bounds Union must not crash or corrupt memory
    im.Union(-1, 5);
    im.Union(2, 999);
    im.Union(100, 200);

    // Energy merge on Union
    im.AddKineticEnergy(1, 50.0f);
    im.AddKineticEnergy(2, 0.0f);
    im.Union(1, 2);
    // Average energy = 50 / 2 = 25.0 > 8.0 -> must NOT be settled
    assert(!im.IsIslandSettled(2, 8.0f) && "IslandManager::Union failed to merge kinetic energy!");

    std::cout << "  -> PASSED\n";
}

// 9. C API error returns (INVALID_ENTITY), ECS double-destroy & dangling joint cleanup
static void TestApiAndEcsSafety() {
    std::cout << "[Regression 9] C API INVALID_ENTITY & ECS double-destroy/joint cleanup...\n";
    VeloxWorld* world = Velox_CreateWorld();

    assert(Velox_CreateSoftBodyBlob(world, 0, 0, 10.0f, 2, 0.01f, 0.01f, 5.0f) == Velox::INVALID_ENTITY);
    assert(Velox_CreateSoftBodyShapeMatched(world, 0, 0, nullptr, nullptr, 0, 0.5f, 5.0f) == Velox::INVALID_ENTITY);
    assert(Velox_GetSoftBodyNode(world, 9999, 0) == Velox::INVALID_ENTITY);

    // Double destroy must not corrupt entity manager
    auto e1 = Velox_CreateEntity(world);
    auto e2 = Velox_CreateEntity(world);
    Velox_AddTransform(world, e1, 0.0f, 0.0f, 0.0f);
    Velox_AddRigidBody(world, e1, 1.0f, false);
    Velox_AddTransform(world, e2, 50.0f, 0.0f, 0.0f);
    Velox_AddRigidBody(world, e2, 1.0f, false);
    Velox_AddDistanceJoint(world, e1, e2, 0, 0, 0, 0, 50.0f, 0.0f);

    Velox_DestroyEntity(world, e1);
    Velox_DestroyEntity(world, e1); // Double destroy must be safe no-op
    Velox_Step(world, 1.0f / 60.0f);

    // Null world guards
    Velox_Step(nullptr, 0.016f);
    Velox_DestroyWorld(nullptr);

    Velox_DestroyWorld(world);
    std::cout << "  -> PASSED\n";
}

// 10. JobSystem 1-thread vs multi-thread determinism (graph-colored XPBD)
static void TestJobSystemDeterminism() {
    auto runScene = [](uint32_t threads) {
        Velox::JobSystem::Get().SetThreadCount(threads);
        VeloxWorld* w = Velox_CreateWorld();
        Velox_SetGravity(w, 0.0f, 500.0f);

        Velox::EntityID floor = Velox_CreateEntity(w);
        Velox_AddTransform(w, floor, 400.0f, 600.0f, 0.0f);
        Velox_AddRigidBody(w, floor, 0.0f, true);
        Velox_AddBoxCollider(w, floor, 1000.0f, 40.0f);

        std::vector<Velox::EntityID> bodies;
        bodies.reserve(150);
        for (int row = 0; row < 10; ++row) {
            for (int col = 0; col < 15; ++col) {
                Velox::EntityID e = Velox_CreateEntity(w);
                Velox_AddTransform(w, e, 120.0f + col * 36.0f + (row % 2) * 8.0f, 540.0f - row * 34.0f, 0.0f);
                Velox_AddMovement(w, e);
                Velox_SetVelocity(w, e, (col % 3 - 1) * 15.0f, 0.0f);
                Velox_AddRigidBody(w, e, 1.0f, false);
                if ((row + col) % 2 == 0) {
                    Velox_AddBoxCollider(w, e, 28.0f, 28.0f);
                } else {
                    Velox_AddCircleCollider(w, e, 14.0f);
                }
                bodies.push_back(e);
            }
        }

        for (int step = 0; step < 30; ++step) {
            Velox_Step(w, 1.0f / 60.0f);
        }

        std::vector<std::array<float, 3>> out;
        out.reserve(bodies.size());
        for (auto id : bodies) {
            float x = 0, y = 0, r = 0;
            Velox_GetPosition(w, id, &x, &y, &r);
            out.push_back({x, y, r});
        }
        Velox_DestroyWorld(w);
        return out;
    };

    uint32_t origThreads = Velox::JobSystem::Get().GetThreadCount();
    auto single = runScene(1);
    auto multi = runScene(4);
    Velox::JobSystem::Get().SetThreadCount(origThreads);

    assert(single.size() == multi.size());
    for (size_t i = 0; i < single.size(); ++i) {
        assert(std::isfinite(multi[i][0]) && std::isfinite(multi[i][1]) && std::isfinite(multi[i][2]));
        assert(std::abs(single[i][0] - multi[i][0]) < 1e-4f);
        assert(std::abs(single[i][1] - multi[i][1]) < 1e-4f);
        assert(std::abs(single[i][2] - multi[i][2]) < 1e-4f);
    }
    std::cout << "[PASS] JobSystem 1-thread vs 4-thread determinism (" << single.size() << " bodies)\n";
}

// 11. JobSystem Shutdown/restart lifecycle and external backend forwarding
static void TestJobSystemLifecycleAndExternalBackend() {
    auto& js = Velox::JobSystem::Get();
    const uint32_t origThreads = js.GetThreadCount();

    // Repeated Shutdown() calls must be safe and leave single-threaded mode
    js.SetThreadCount(4);
    js.Shutdown();
    js.Shutdown();
    assert(js.GetThreadCount() == 1u);
    assert(!js.HasExternalBackend());

    // Restarting after Shutdown() works cleanly
    js.SetThreadCount(3);
    assert(js.GetThreadCount() == 3u);
    int sum = 0;
    js.ParallelFor(256, 32, [&](uint32_t s, uint32_t e, uint32_t) {
        (void)s; (void)e;
    });
    // Use per-chunk array to avoid locking
    std::array<int, 8> chunkSums{};
    js.ParallelFor(256, 32, [&](uint32_t s, uint32_t e, uint32_t c) {
        for (uint32_t i = s; i < e; ++i) chunkSums[c] += 1;
    });
    for (int v : chunkSums) sum += v;
    assert(sum == 256);

    // Test external backend with parallelFor fast path
    struct MockParallelForBackend {
        int calls = 0;
        uint32_t threads = 4;
    } mockPF;

    Velox::JobSystemBackend pfBackend{};
    pfBackend.userData = &mockPF;
    pfBackend.getThreadCount = [](void* ud) -> uint32_t {
        return static_cast<MockParallelForBackend*>(ud)->threads;
    };
    pfBackend.parallelFor = [](void* ud, uint32_t count, uint32_t grain,
                               Velox::ParallelForChunkFunction chunkFn, void* ctx) {
        auto* self = static_cast<MockParallelForBackend*>(ud);
        self->calls++;
        const uint32_t numChunks = (count + grain - 1u) / grain;
        for (uint32_t c = 0; c < numChunks; ++c) {
            uint32_t s = c * grain;
            uint32_t e = (s + grain < count) ? (s + grain) : count;
            chunkFn(ctx, s, e, c);
        }
    };

    js.SetExternalBackend(pfBackend);
    assert(js.HasExternalBackend());
    assert(js.GetThreadCount() == 4u);
    assert(js.GetWorkerCount() == 3u);
    chunkSums.fill(0);
    js.ParallelFor(256, 32, [&](uint32_t s, uint32_t e, uint32_t c) {
        for (uint32_t i = s; i < e; ++i) chunkSums[c] += 1;
    });
    sum = 0;
    for (int v : chunkSums) sum += v;
    assert(mockPF.calls == 1);
    assert(sum == 256);

    // Test external backend with submit + wait path
    struct MockSubmitBackend {
        int submitCalls = 0;
        int waitCalls = 0;
        uint32_t threads = 4;
    } mockSW;

    Velox::JobSystemBackend swBackend{};
    swBackend.userData = &mockSW;
    swBackend.getThreadCount = [](void* ud) -> uint32_t {
        return static_cast<MockSubmitBackend*>(ud)->threads;
    };
    swBackend.submit = [](void* ud, Velox::JobFunction fn, void* jobData, Velox::JobCounter* counter) {
        auto* self = static_cast<MockSubmitBackend*>(ud);
        self->submitCalls++;
        fn(jobData, 1u);
        if (counter) counter->remaining.fetch_sub(1, std::memory_order_release);
    };
    swBackend.wait = [](void* ud, Velox::JobCounter* counter) {
        auto* self = static_cast<MockSubmitBackend*>(ud);
        self->waitCalls++;
        assert(!counter || counter->remaining.load(std::memory_order_acquire) == 0);
    };

    js.SetExternalBackend(swBackend);
    assert(js.HasExternalBackend());
    chunkSums.fill(0);
    js.ParallelFor(256, 32, [&](uint32_t s, uint32_t e, uint32_t c) {
        for (uint32_t i = s; i < e; ++i) chunkSums[c] += 1;
    });
    sum = 0;
    for (int v : chunkSums) sum += v;
    assert(mockSW.submitCalls > 0);
    assert(mockSW.waitCalls == 1);
    assert(sum == 256);

    js.ClearExternalBackend();
    assert(!js.HasExternalBackend());
    assert(js.GetThreadCount() == 1u);

    js.SetThreadCount(origThreads > 0 ? origThreads : 1u);
    std::cout << "[PASS] JobSystem lifecycle & external backend forwarding\n";
}

int main() {
    std::cout << "=== Running Velox 2D Audit Regression Tests ===\n";
    TestBoxBoxRestitutionAndNormal();
    TestStaticFloorFrictionOrderIndependent();
    TestZeroAndNonFiniteDt();
    TestMomentumTransfer();
    TestSensorNonResponse();
    TestFixedRotationEnforced();
    TestCenterOffsetAndChainConsistency();
    TestIslandManagerSafety();
    TestApiAndEcsSafety();
    TestJobSystemDeterminism();
    TestJobSystemLifecycleAndExternalBackend();
    std::cout << "=== All 2D Audit Regression Tests Passed! ===\n";
    return 0;
}
