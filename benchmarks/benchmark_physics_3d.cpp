/**
 * @file benchmark_physics_3d.cpp
 * @brief High-Throughput 3D Physics Scaling Benchmark Suite for Velox 3D.
 */

#include <velox/Velox3DAPI.h>
#include <iostream>
#include <vector>
#include <chrono>
#include <iomanip>

#if defined(_WIN32)
#include <windows.h>
#include <psapi.h>
static size_t GetProcessMemoryKB() {
    PROCESS_MEMORY_COUNTERS_EX pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&pmc, sizeof(pmc))) {
        return pmc.WorkingSetSize / 1024;
    }
    return 0;
}
#else
static size_t GetProcessMemoryKB() { return 0; }
#endif

void Run3DStackingBenchmark(int count = 1000, int frames = 120) {
    std::cout << "\n----------------------------------------------------------------\n";
    std::cout << " [1] 3D CUBE PYRAMID STACKING BENCHMARK (" << count << " Bodies, " << frames << " Frames)\n";
    std::cout << "----------------------------------------------------------------\n";

    size_t mem0 = GetProcessMemoryKB();
    VeloxWorld3D* world = Velox3D_CreateWorld();
    Velox3D_SetGravity(world, 0.0f, -9.81f, 0.0f);
    Velox3D_SetSubSteps(world, 4);

    // Floor
    Velox::EntityID floor = Velox3D_CreateEntity(world);
    Velox3D_AddTransform(world, floor, 0, -2.0f, 0, 1, 0, 0, 0);
    Velox3D_AddRigidBody(world, floor, 0.0f, true);
    Velox3D_AddBoxCollider(world, floor, 100.0f, 2.0f, 100.0f);

    // 3D Grid / Pyramid of cubes
    int side = 10;
    int height = count / (side * side);
    if (height < 1) height = 1;

    for (int y = 0; y < height; ++y) {
        for (int z = 0; z < side; ++z) {
            for (int x = 0; x < side; ++x) {
                Velox::EntityID b = Velox3D_CreateEntity(world);
                float posX = (x - side / 2) * 1.2f;
                float posY = 0.5f + y * 1.1f;
                float posZ = (z - side / 2) * 1.2f;
                Velox3D_AddTransform(world, b, posX, posY, posZ, 1, 0, 0, 0);
                Velox3D_AddMovement(world, b);
                Velox3D_AddRigidBody(world, b, 1.0f, false);
                Velox3D_AddBoxCollider(world, b, 0.5f, 0.5f, 0.5f);
                Velox3D_AddPhysicalMaterial(world, b, 0.5f, 0.3f, 0.0f);
            }
        }
    }

    size_t mem1 = GetProcessMemoryKB();

    // Warm-up
    for (int w = 0; w < 10; ++w) Velox3D_Step(world, 1.0f / 60.0f);

    auto start = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) {
        Velox3D_Step(world, 1.0f / 60.0f);
    }
    auto end = std::chrono::high_resolution_clock::now();

    double totalMs = std::chrono::duration<double, std::milli>(end - start).count();
    double avgMs = totalMs / frames;
    double fps = 1000.0 / avgMs;
    double opsPerSec = (double)count * 4.0 * fps; // 4 sub-steps per body
    size_t memDelta = (mem1 > mem0) ? (mem1 - mem0) : 0;

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "  Avg Step Time:        " << avgMs << " ms\n";
    std::cout << "  Uncapped 3D Sim FPS:  " << fps << " FPS\n";
    std::cout << "  Solver Throughput:    " << static_cast<uint64_t>(opsPerSec) << " Ops/sec\n";
    std::cout << "  Working Set Memory:   " << memDelta << " KB (" << (memDelta * 1024.0 / count) << " bytes/body)\n";

    Velox3D_DestroyWorld(world);
}

void Run3DSpheresBenchmark(int count = 2000, int frames = 120) {
    std::cout << "\n----------------------------------------------------------------\n";
    std::cout << " [2] 3D DYNAMIC SPHERES COLLISION BENCHMARK (" << count << " Spheres, " << frames << " Frames)\n";
    std::cout << "----------------------------------------------------------------\n";

    VeloxWorld3D* world = Velox3D_CreateWorld();
    Velox3D_SetGravity(world, 0.0f, -9.81f, 0.0f);
    Velox3D_SetSubSteps(world, 4);

    // Bounding Room Box
    Velox::EntityID floor = Velox3D_CreateEntity(world);
    Velox3D_AddTransform(world, floor, 0, -2.0f, 0, 1, 0, 0, 0);
    Velox3D_AddRigidBody(world, floor, 0.0f, true);
    Velox3D_AddBoxCollider(world, floor, 50.0f, 2.0f, 50.0f);

    for (int i = 0; i < count; ++i) {
        Velox::EntityID s = Velox3D_CreateEntity(world);
        float x = (i % 20 - 10) * 1.5f;
        float y = 5.0f + (i / 400) * 1.5f;
        float z = ((i / 20) % 20 - 10) * 1.5f;
        Velox3D_AddTransform(world, s, x, y, z, 1, 0, 0, 0);
        Velox3D_AddMovement(world, s);
        Velox3D_AddRigidBody(world, s, 1.0f, false);
        Velox3D_AddSphereCollider(world, s, 0.5f);
        Velox3D_AddPhysicalMaterial(world, s, 0.2f, 0.1f, 0.8f);
    }

    // Warm-up
    for (int w = 0; w < 10; ++w) Velox3D_Step(world, 1.0f / 60.0f);

    auto start = std::chrono::high_resolution_clock::now();
    for (int f = 0; f < frames; ++f) {
        Velox3D_Step(world, 1.0f / 60.0f);
    }
    auto end = std::chrono::high_resolution_clock::now();

    double totalMs = std::chrono::duration<double, std::milli>(end - start).count();
    double avgMs = totalMs / frames;
    double fps = 1000.0 / avgMs;
    double opsPerSec = (double)count * 4.0 * fps;

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "  Avg Step Time:        " << avgMs << " ms\n";
    std::cout << "  Uncapped 3D Sim FPS:  " << fps << " FPS\n";
    std::cout << "  Solver Throughput:    " << static_cast<uint64_t>(opsPerSec) << " Ops/sec\n";

    Velox3D_DestroyWorld(world);
}

int main() {
    std::cout << "================================================================\n";
    std::cout << "        VELOX 3D HIGH-PERFORMANCE PHYSICS BENCHMARK SUITE       \n";
    std::cout << "================================================================\n";

    Run3DStackingBenchmark(1000, 120);
    Run3DSpheresBenchmark(2000, 120);

    std::cout << "\n✅ 3D BENCHMARK SUITE EXECUTED SUCCESSFULLY!\n";
    return 0;
}
