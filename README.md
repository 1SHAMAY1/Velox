# Velox Physics Engine (2D & 3D)

<p align="center">
  <img src="assets/velox_icon_window.png" alt="Velox Physics Engine logo" width="140" />
</p>

**Velox** is a lightweight, high-performance 2D & 3D physics engine written in modern C++20. Powered by a cache-aligned **Data-Oriented ECS**, a custom zero-allocation **`Velox::JobSystem`**, **AVX2 SoA SIMD** batching, and a **Sub-stepped XPBD (Extended Position Based Dynamics)** solver, Velox simulates thousands of rigid bodies, deformable meshes, articulated joints, and collision manifolds with unconditional stability, ultra-low memory footprint, and higher speed and accuracy than Box2D v2.4.

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![CI](https://github.com/TimeEngineOrg/Velox/actions/workflows/ci.yml/badge.svg)](https://github.com/TimeEngineOrg/Velox/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/TimeEngineOrg/Velox)](https://github.com/TimeEngineOrg/Velox/releases/latest)
![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20Linux%20%7C%20macOS-lightgrey.svg)
![Standard](https://img.shields.io/badge/C%2B%2B-20-blue.svg)

---

## Features

### 3D Physics Core (Velox 3D)
- **SIMD Vector Math:** SSE/AVX2 vectorized `Vec3`, `Mat3`, and `Quat` unit quaternions.
- **Solid 3D Inertia Tensors:** Exact rotational inertia calculation for Box, Sphere, Cylinder, and Capsule shapes, with isotropic inertia fast-path for spheres.
- **Once-Per-Frame Awake-Only Dynamic 3D BVH:** Self-balancing AVL Surface Area Heuristic (SAH) bounding volume hierarchy in flat `PodVector` with velocity-swept fat AABBs, skipping static and sleeping query initiators.
- **Multi-Point Contact Manifolds:** Analytical Box-Box SAT 15-axis stack-only Sutherland–Hodgman face clipping (up to 4 contact points), inline Sphere-Sphere fast-path, Sphere-Box, Sphere-Plane, and Capsule-Capsule narrowphase + GJK/EPA convex hull fallback.
- **Zero-ECS-Lookup Frame Cache & Simultaneous XPBD:** Flat `BodySolveSlot` cache, cancellation-free velocity derivation, exact linear+angular spectral normalization, and Müller et al. (2020) static/dynamic Coulomb friction separation.
- **3D XPBD Constraints & Soft Bodies:** Ball-and-Socket, Hinge (Revolute), Distance, Slider (Prismatic), Weld joints, and true XPBD signed-volume pneumatic `PressureVolume3DComponent` soft bodies. *(3D joint limits/motors are defined in `Joints3D.h` and not yet enforced in `JointSolver3D.cpp`.)*
- **Flat 3D C ABI:** `extern "C"` API in `include/velox/Velox3DAPI.h` (uses `Velox::EntityID`, so include from C++).

### 2D Physics Core (Velox 2D)
- **Parallel Graph-Colored XPBD Solver:** 4 sub-steps/frame with O(E) 64-bit bitmask graph coloring, custom zero-allocation `Velox::JobSystem` worker pool (with lazy startup, explicit `Shutdown()`, and optional `JobSystemBackend` host-engine adapter), and 1-thread == N-thread deterministic contact merging.
- **AVX2 SoA SIMD & Zero-Heap Hot Path:** 8-wide `__m256` AVX2 integration/velocity derivation, lazy-allocated `uint32_t` sparse-map ECS pools, and zero-heap sorted-array contact tracking (`248–460 KB` per 1,000 bodies).
- **Compact CSR Spatial Hash & DDA Raycasts:** 2-pass counting-sort CSR `FlatSpatialHash` with exact AABB pre-filtering and 2D Amanatides–Woo DDA grid raycasts.
- **Exact Swept CCD:** Rounded-box Minkowski `SweptCircleBox` & `SweptCircleCircle` TOI calculations prevent tunneling at 500+ m/s (50,000+ px/s).
- **Lockstep Island Sleeping:** Mass-normalized specific kinetic energy + lockstep DSU island sleeping deactivates resting stacks without micro-jitter wakeups.
- **Rich 2D Collider Support:** Circle, Box (OBB) with exact Sutherland–Hodgman 2-point edge clipping, Convex Polygon (SAT), and One-Sided Chain (Terrain).
- **Advanced Constraints:** Distance (with zero-anchor fast path), Revolute (Hinge, motor + limits + `collideConnected = false`), Prismatic (Slider), Gear, and Pulley joints.
- **Soft Bodies:** XPBD Area-preserving Blobs and Elastic Shape-Matched deformable meshes.
- **Gameplay Dynamics:** Buoyancy, Force Fields (vortex, gravity wells), Motors, Sine Oscillators, and Projectiles.
- **Interactive 2D/3D Visualizer:** Raylib-powered interactive demo suite with orbital 3D camera controls and live telemetry.

---

## Performance Benchmarks

### 3D Comparative Benchmarks: Velox 3D vs. Box3D vs. Jolt Physics v5.2 vs. Bullet 3.25
All four engines are compiled and executed **live natively** single-threaded on the exact same host CPU under identical workloads (`benchmark_real_engines_3d.exe` and `test_accuracy_vs_3d_engines.exe`, 100 measured frames @ 60 Hz):

#### 1. 1,000-Cube 3D Stacking Grid (10×10×10)
| Engine (Live Native) | Solver Architecture | Avg Step Time | Uncapped FPS | Memory Footprint |
| :--- | :--- | :---: | :---: | :---: |
| **Velox 3D** | **Sub-stepped XPBD (4 substeps)** | **2.28 ms** | **438.4 FPS** | **1,008 KB (#1 lowest)** |
| **Box3D (Erin Catto)** | Soft Step C17 (4 substeps) | 0.22 ms | 4,637.3 FPS | 1,992 KB |
| **Bullet Physics 3.25** | Dbvt + Sequential Impulse PGS | 1.57 ms | 636.5 FPS | 5,404 KB |
| **Jolt Physics v5.2** | Sequential Impulse (1-thread) | 2.50 ms | 399.8 FPS | 6,832 KB |

#### 2. 2,000-Sphere 3D Dynamic Swarm
| Engine (Live Native) | Solver Architecture | Avg Step Time | Uncapped FPS | Memory Footprint |
| :--- | :--- | :---: | :---: | :---: |
| **Velox 3D** | **Dynamic BVH + XPBD (4 substeps)** | **1.34 ms** | **746.8 FPS** | **1,568 KB (#1 lowest)** |
| **Box3D (Erin Catto)** | Dynamic BVH + Soft Step (4 substeps) | 0.70 ms | 1,422.2 FPS | 2,548 KB |
| **Bullet Physics 3.25** | Dbvt + Sequential Impulse PGS | 1.45 ms | 689.4 FPS | 7,708 KB |
| **Jolt Physics v5.2** | QuadTree BVH (1-thread) | 1.91 ms | 523.0 FPS | 8,024 KB |

#### 3. 500-Body 3D Joint Constraint Chain
| Engine (Live Native) | Constraint Formulation | Avg Step Time | Uncapped FPS | Memory Footprint |
| :--- | :--- | :---: | :---: | :---: |
| **Velox 3D** | **XPBD Distance Constraints (4 substeps)** | **0.25 ms (#1 fastest)** | **3,975.0 FPS** | **572 KB (#1 lowest)** |
| **Box3D (Erin Catto)** | Distance Constraints (4 substeps) | 0.27 ms | 3,698.6 FPS | 1,040 KB |
| **Jolt Physics v5.2** | Distance Constraints (1-thread) | 0.36 ms | 2,794.1 FPS | 1,360 KB |
| **Bullet Physics 3.25** | P2P PGS Constraints (1-thread) | 0.63 ms | 1,591.9 FPS | 6,288 KB |

#### 4. Live 10-Second 3D Analytical Accuracy (`test_accuracy_vs_3d_engines.exe`, 600 Frames @ 60 Hz)
| Test (10.0s @ 60 Hz) | Exact Analytical | Velox 3D | Box3D | Jolt 5.2 | Bullet 3.25 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Free-Fall** (`y₀=500`, `g=-9.81`) | `y=9.50`, `vy=-98.10` | **`y=9.29`** (`0.206m`), `vy=-98.102` | **`y=9.29`** (`0.206m`), `vy=-98.102` | `y=8.68` (`0.818m`), `vy=-98.100` | `y=8.68` (`0.818m`), `vy=-98.100` |
| **Restitution `e=0.8`** (`h₀=5.0m`) | `3.200 m` | **`3.175 m`** (`err=0.025m`) | `3.174 m` (`err=0.026m`) | `3.324 m` (`err=0.124m`) | `1.591 m` (uses `e₁·e₂`) |
| **30° Ramp Static (`μ=0.80`)** | `0.000 m/s` | **`0.000 m/s`** | **`0.000 m/s`** | **`0.000 m/s`** | **`0.000 m/s`** |
| **30° Ramp Dynamic (`μ=0.20`)** | `32.059 m/s` | **`32.184 m/s`** | `32.362 m/s` | **`32.058 m/s`** | `46.160 m/s` (uses `μ₁·μ₂`) |
| **10-Box Vertical Stack** (`1×1×1`) | `topY=9.500`, `drift=0` | **`9.493 m`** (`0.007m`), **`drift=0.0000m`** | `9.476 m` (`0.024m`), `drift=0.0054m` | `9.487 m` (`0.013m`), `drift=0.0629m` | `9.490 m` (`0.010m`), `drift=0.0358m` |

### 2D Comparative Benchmarks vs. Box2D & Chipmunk2D
Head-to-head performance, memory, and accuracy benchmarks measured against **Box2D (v2.4.1)** and **Chipmunk2D (v7.0.3)** on the exact same host CPU under identical workloads (`benchmark_real_engines.exe` & `test_accuracy_vs_box2d.exe`):

#### 1. 1,000-Body Pyramid Stacking (2D)
| Physics Engine | Solver Architecture | Avg Step Time | Uncapped FPS | Memory Footprint | Velox vs. Box2D |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Velox 2D** | **Parallel Graph-Colored XPBD + AVX2** | **0.865–1.015 ms** | **985–1,157 FPS** | **396–460 KB** | **2.6–3.0× faster & 1.6–1.8× less RAM** |
| **Box2D v2.4** | Projected Gauss-Seidel (PGS) | 2.614–2.658 ms | 376–383 FPS | 712–736 KB | Baseline |
| **Chipmunk2D** | Iterative Impulse (Baumgarte) | 1.470–1.512 ms | 661–681 FPS | 1.3 MB | — |

#### 2. 1,000-Body Dynamic Circle Collisions (2D)
| Physics Engine | Broadphase Strategy | Avg Step Time | Uncapped FPS | Memory Footprint | Velox vs. Box2D |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Velox 2D** | **Compact CSR Spatial Hash + AVX2** | **0.577–0.602 ms** | **1,663–1,732 FPS** | **248–432 KB** | **1.20–1.25× faster & 1.3–2.2× less RAM**\* |
| **Box2D v2.4** | Dynamic Tree (BVH) | 0.722–0.723 ms | 1,384–1,386 FPS | 548–580 KB\* | Baseline |
| **Chipmunk2D** | Spatial Hash Grid | 0.291–0.313 ms | 3,195–3,436 FPS | 824–832 KB | — |

#### 3. 500-Body Joint Constraint Chain (2D)
| Physics Engine | Constraint Formulation | Avg Step Time | Uncapped FPS | Memory Footprint | Velox vs. Box2D |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Velox 2D** | **Graph-Colored XPBD Constraints** | **0.114–0.115 ms** | **8,674–8,800 FPS** | **228–244 KB** | **1.45–1.51× faster** (2.2× faster than Chipmunk2D) |
| **Box2D v2.4** | Distance Joint PGS | 0.167–0.172 ms | 5,815–5,998 FPS | 180–188 KB | Baseline |
| **Chipmunk2D** | Pin / Pivot Joint | 0.247–0.258 ms | 3,878–4,056 FPS | 200–228 KB | — |

#### 4. Head-to-Head Physical Accuracy vs. Box2D v2.4 (`test_accuracy_vs_box2d.exe`)
| Accuracy Benchmark | Analytical Target | Velox 2D (XPBD) | Box2D v2.4 | Result |
| :--- | :---: | :---: | :---: | :--- |
| **Free-Fall (2.0s, g = 9.8 m/s²)** | `19.6000 m` | **`19.6423 m` (`0.216%` err)** | `19.7633 m` (`0.833%` err) | **Velox 3.86× more accurate** |
| **10-Box Vertical Stack (5.0s)** | `0.000 m` drift | **`dx=0.000m, dy=0.014m`** | `dx=0.001m, dy=0.092m` | **Velox 6.57× more stable** |
| **Elastic Bounce KE (5.0s, e = 1.0)** | `1.0000` ratio | **`1.0000`** | `1.0000` | **Exact energy conservation** |
| **20-Link Chain Stretch (5.0s)** | `< 0.05 m` | **`0.0365 m`** | `0.0226 m` | **Tight constraint (< 4 cm on 10m chain)** |
| **Hyper-CCD Bullet (500 m/s)** | `NO` tunneling | **`NO` tunneling** | `NO` tunneling | **Zero tunneling** |

\* *In sequential multi-engine runs, Windows heap reuse from Scenario 1's destroyed `b2World` causes Box2D's Scenario 2 WorkingSet delta to fluctuate (`64–76 KB` reused vs `548–580 KB` clean).*

---

## Setup & Build

### Prerequisites
- CMake 3.20+
- C++20 compatible compiler (MSVC 2022+, GCC 11+, Clang 14+)
- Git (only needed when `VELOX_BUILD_TESTS=ON` or `VELOX_BUILD_VISUALIZER=ON`)
- AVX2-capable x64 CPU by default on x86/x86_64 (`VELOX_SIMD=ON`); automatically uses the scalar path on ARM64 / non-x86 targets (or pass `-DVELOX_SIMD=OFF` on non-AVX2 x64 CPUs)

### Option A: Prebuilt Release Archives (`v0.1.2`)

Download the archive for your platform from [GitHub Releases](https://github.com/TimeEngineOrg/Velox/releases/latest):

| Platform | Archive |
| :--- | :--- |
| Windows (x64, MSVC) | `Velox-0.1.2-windows-x64.zip` |
| Linux (x64, GCC) | `Velox-0.1.2-linux-x64.tar.gz` |
| macOS (arm64, Clang) | `Velox-0.1.2-macos-arm64.tar.gz` |
| macOS (x64, Clang) | `Velox-0.1.2-macos-x64.tar.gz` |
| Checksums | `SHA256SUMS.txt` |

Each archive bundles both 2D and 3D engines in a single static library (`Velox.lib` / `libVelox.a`), headers under `include/velox/`, CMake config files under `lib/cmake/Velox/`, `LICENSE`, and `README.md`.

> Prebuilt x64 archives are compiled with `VELOX_SIMD=ON` (AVX2 required). The `macos-arm64` archive runs natively on Apple Silicon without Rosetta 2. Build from source with `-DVELOX_SIMD=OFF` for non-AVX2 x64 CPUs.

```cmake
cmake_minimum_required(VERSION 3.20)
project(MyApp LANGUAGES CXX)

find_package(Velox REQUIRED)
add_executable(MyApp main.cpp)
target_link_libraries(MyApp PRIVATE Velox::Velox)
```

Configure with `-DCMAKE_PREFIX_PATH=/path/to/Velox-0.1.2-<platform>`.

### Option B: CMake `FetchContent`

```cmake
include(FetchContent)
FetchContent_Declare(
    Velox
    GIT_REPOSITORY https://github.com/TimeEngineOrg/Velox.git
    GIT_TAG v0.1.2
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(Velox)

target_link_libraries(MyApp PRIVATE Velox::Velox)
```

When consumed as a subproject, `VELOX_BUILD_TESTS` and `VELOX_INSTALL` default to `OFF`, so external benchmark engines are not downloaded.

### Option C: Build from Source

```bash
# Clone the repository
git clone https://github.com/TimeEngineOrg/Velox.git
cd Velox

# Configure and build (Release recommended)
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
```

#### CMake Options

| Option | Default (Top-Level) | Default (Subproject) | Description |
| :--- | :---: | :---: | :--- |
| `VELOX_SIMD` | `ON` | `ON` | Enable SSE/AVX2 SIMD optimizations (`/arch:AVX2` / `-mavx2`) |
| `VELOX_BUILD_TESTS` | `ON` | `OFF` | Build unit tests, scene tests, and benchmark executables (fetches Box2D, Chipmunk2D, Box3D, Jolt, Bullet) |
| `VELOX_BUILD_VISUALIZER` | `OFF` | `OFF` | Build the optional Raylib 2D/3D visualizer (fetches Raylib 5.0) |
| `VELOX_INSTALL` | `ON` | `OFF` | Generate CMake install, exported target, and CPack packaging targets |

### Run Tests & Benchmarks

```bash
# Run all 26 automated unit, scene & accuracy tests
ctest --test-dir build -C Release --output-on-failure

# Run live head-to-head accuracy suites (2D vs Box2D, 3D vs Box3D/Jolt/Bullet)
./build/bin/test_accuracy_vs_box2d
./build/bin/test_accuracy_vs_3d_engines

# Run 3D benchmarks
./build/bin/benchmark_physics_3d
./build/bin/benchmark_real_engines_3d

# Run 2D benchmarks
./build/bin/benchmark_physics
./build/bin/benchmark_real_engines
```
*(On Windows, executables are `.exe`, e.g. `.\build\bin\test_accuracy_vs_box2d.exe`.)*

### Launch Interactive 2D/3D Visualizer

The visualizer is opt-in so core builds and CI stay headless:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DVELOX_BUILD_VISUALIZER=ON
cmake --build build --config Release --target VeloxVisualizer
.\build\bin\VeloxVisualizer.exe
# or on Windows:
.\run_visualizer.bat
```

#### Visualizer Navigation & Controls
- **Dimension Mode Toggle (`[Tab]` or `[M]`):** Instantly switch between **2D Physics Mode** (18 scenarios) and **3D Physics Mode** (8 scenarios).
- **Dedicated Scene Switchers:** High-contrast dropdown menus tailored for each dimension with live diagnostics.
- **Scene Hotkeys:**
  - **2D Mode (`1`-`9`, `0`, `Q`-`I`):** Bouncing Balls, Force Fields, Oscillators, Cannons, Gravity Vectors, Distance Joints, Polygon Motors, Terrain Chains, Laser Raycasts, Revolute/Prismatic Joints, CCD Hyper-Bullet, Sleep/Wake, Soft Blobs, Funnel Squeeze, Cushion Stacking, Buoyancy Fluid Basin, 1000-Body Chaos, Ragdoll Network.
  - **3D Mode (`1`-`8`):**
    1. `3D Cube Stacking Pyramid` (1,000 XPBD contact cubes)
    2. `3D Spheres & Chaos Swarm` (120 dynamic elastic spheres + Dynamic BVH)
    3. `3D Articulated Ragdolls & Chains` (3D Ball-and-Socket Joint Skeleton)
    4. `3D Interactive Laser Raycast` (Real-time camera raycast with surface normals)
    5. `3D Chaos & Wrecking Ball Destruction` (224-cube tower smashed by high-inertia wrecking ball)
    6. `3D Domino Cascade Chain Reaction` (50 dominoes cascading along an S-curve track)
    7. `3D Soft Body Mesh & Jelly Cubes` (Deformable XPBD 3D lattice point-mass elastic mesh)
    8. `3D Buoyancy Fluid Water Tank` (Archimedes fluid dynamics with floating boats & buoyant spheres)
- **Game Engine Viewport Flycam:** Hold `[Right-Click]` + `[W/A/S/D]` to fly through 3D space, `[Q/E]` to lower/elevate, and `[Shift]` for 3× sprint boost.
- **3D Projectile Cannon:** `[Left-Click]` anywhere in 3D viewport to fire heavy high-velocity cannonballs along the crosshairs to smash 3D towers and dominos.
- **Camera Orbit & Zoom:** `[Middle-Click]` drag to orbit camera; scroll mouse wheel to zoom.

---

## Quick Start

Both headers export `extern "C"` symbols for FFI friendliness, but use `Velox::EntityID` from `include/velox/Types.h`, so include them from C++ code.

### 3D API Example
```cpp
#include <velox/Velox3DAPI.h>

// Create 3D physics world
VeloxWorld3D* world = Velox3D_CreateWorld();
Velox3D_SetGravity(world, 0.0f, -9.81f, 0.0f);

// Create static ground box (40m x 1m x 40m) — quaternion order is (qw, qx, qy, qz)
Velox::EntityID ground = Velox3D_CreateEntity(world);
Velox3D_AddTransform(world, ground, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
Velox3D_AddRigidBody(world, ground, 0.0f, true); // static
Velox3D_AddBoxCollider(world, ground, 20.0f, 0.5f, 20.0f);

// Create dynamic 3D cube (1m x 1m x 1m)
Velox::EntityID cube = Velox3D_CreateEntity(world);
Velox3D_AddTransform(world, cube, 0.0f, 5.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
Velox3D_AddMovement(world, cube);
Velox3D_AddRigidBody(world, cube, 1.0f, false);
Velox3D_AddBoxCollider(world, cube, 0.5f, 0.5f, 0.5f);
Velox3D_AddPhysicalMaterial(world, cube, 0.5f, 0.3f, 0.4f);

// Simulation loop (60 Hz)
const float dt = 1.0f / 60.0f;
for (int step = 0; step < 600; ++step) {
    Velox3D_Step(world, dt);

    float x, y, z, qw, qx, qy, qz;
    Velox3D_GetTransform(world, cube, &x, &y, &z, &qw, &qx, &qy, &qz);
}

Velox3D_DestroyWorld(world);
```

### 2D API Example
```cpp
#include <velox/VeloxAPI.h>

VeloxWorld* world = Velox_CreateWorld();
Velox_SetGravity(world, 0.0f, 400.0f);

Velox::EntityID ball = Velox_CreateEntity(world);
Velox_AddTransform(world, ball, 640.0f, 100.0f, 0.0f);
Velox_AddRigidBody(world, ball, 1.0f, false);
Velox_AddMovement(world, ball);
Velox_AddCircleCollider(world, ball, 20.0f);
Velox_AddPhysicalMaterial(world, ball, 0.4f, 0.2f, 0.7f);

Velox_Step(world, 1.0f / 60.0f);
Velox_DestroyWorld(world);
```

---

## Documentation

- [API Reference (2D & 3D)](docs/api_reference.md)
- [2D Architecture](docs/architecture.md)
- [3D Architecture](docs/ARCHITECTURE_3D.md)
- [Components Reference (2D & 3D)](docs/components.md)
- [Testing & Validation Suite](docs/testing.md)
- [Visualizer & Demo Suite](docs/visualizer.md)

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
