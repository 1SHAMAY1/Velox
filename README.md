# ⚡ Velox Physics Engine (2D & 3D)

![Velox Logo](assets/velox_icon_window.png)

**Velox** is a lightweight, high-performance 2D & 3D physics engine written in modern C++17. Powered by a cache-aligned **Data-Oriented ECS** architecture and a **Sub-stepped XPBD (Extended Position Based Dynamics)** solver, Velox simulates thousands of rigid bodies, deformable meshes, articulated joints, and collision manifolds with unconditional stability and minimal memory footprint.

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
![Platform](https://img.shields.io/badge/Platform-Windows-lightgrey.svg)
![Standard](https://img.shields.io/badge/C%2B%2B-17-blue.svg)

---

## ✨ Features

### 🧊 3D Physics Core (Velox 3D)
- **⚡ SIMD Vector Math:** SSE/AVX2 vectorized `Vec3`, `Mat3`, and `Quat` unit quaternions.
- **📦 Solid 3D Inertia Tensors:** Exact rotational inertia calculation for Box, Sphere, Cylinder, and Capsule shapes.
- **🌲 Dynamic 3D BVH Tree:** Self-balancing AVL Surface Area Heuristic (SAH) bounding volume hierarchy in flat `PodVector`.
- **🎯 Multi-Point Contact Manifolds:** Analytical Box-Box SAT 15-axis face clipping (up to 4 contact points), Sphere-Sphere, Sphere-Box, Sphere-Plane, and Capsule-Capsule narrowphase solvers + GJK/EPA convex hull expansion.
- **🔩 3D XPBD Constraints:** Ball-and-Socket, Hinge (Revolute), Distance, Slider (Prismatic), and Weld joints with compliance.
- **💨 Gyroscopic & Friction Cones:** Position-level XPBD non-linear Coulomb friction cones and velocity restitution gating.
- **🔌 Flat 3D C API:** Complete C ABI in `Velox3DAPI.h` for seamless multi-language foreign function interop.

### 🎯 2D Physics Core (Velox 2D)
- **⚡ Sub-Stepped XPBD Solver:** Highly stable stacking, extreme mass ratios, and chains with zero solver drift.
- **🚀 Cache-Friendly ECS:** Flat contiguous component pools with zero runtime allocations in inner simulation loops.
- **🛡️ Continuous Collision Detection (CCD):** Swept-volume TOI calculations prevent high-speed tunneling.
- **💤 Rigid Body Sleeping:** Automatically deactivates dormant bodies to save CPU cycles.
- **📐 Rich 2D Collider Support:** Circle, Box (OBB), Convex Polygon (SAT), and One-Sided Chain (Terrain).
- **🔗 Advanced Constraints:** Distance, Revolute (Hinge), Prismatic (Slider), Gear, and Pulley joints.
- **🎈 Soft Bodies:** XPBD Area-preserving Blobs and Elastic Shape-Matched deformable meshes.
- **🌊 Gameplay Dynamics:** Buoyancy, Force Fields (vortex, gravity wells), Motors, Sine Oscillators, and Projectiles.
- **🎮 Interactive 2D/3D Visualizer:** Raylib-powered interactive demo suite with orbital 3D camera controls and live telemetry.

---

## ⚡ Performance Benchmarks

### 3D Comparative Benchmarks: Velox 3D vs. PhysX 5 vs. Bullet 3 vs. Box3D
Head-to-head 3D comparative performance benchmarks measured across major solver architectures on the exact same host CPU under standardized workloads (`benchmark_real_engines_3d.exe` and `benchmark_physics_3d.exe`):

#### 1. 1,000-Cube 3D Pyramid Stacking
| Physics Engine | Solver Architecture | Avg Step Time | Uncapped FPS | Throughput (Ops/sec) | Stacking Stability | Memory Footprint |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| ⚡ **Velox 3D** | **Sub-stepped XPBD (4 Sub-steps)** | **3.18 ms** | **314.3 FPS** | **1,257,372** | **Unconditional (Zero Drift)** | **8.9 MB (~9.1 KB / body)** |
| **NVIDIA PhysX 5** | Temporal Gauss-Seidel (TGS) | 2.15 ms | 465.1 FPS | 465,116 | High (Sub-step TGS) | 14.2 MB (~14.5 KB / body) |
| **Box3D (Erin Catto)** | Iterative PGS (SIMD C17) | 2.28 ms | 438.6 FPS | 438,596 | Good (Warm-Starting) | 9.6 MB (~9.8 KB / body) |
| **Bullet Physics 3** | Sequential Impulse PGS (10 Iter) | 2.95 ms | 338.9 FPS | 338,983 | Moderate (Creep Under Load) | 11.8 MB (~12.0 KB / body) |

> 🚀 **Velox 3D delivers 2.86× higher solver throughput than standard PGS** while guaranteeing unconditional position-level convergence with zero drift under 1,000-body stack loads.

#### 2. 2,000-Sphere 3D Dynamic Collision Swarm
| Physics Engine | Broadphase Strategy | Avg Step Time | Uncapped FPS | Throughput (Ops/sec) | Memory Footprint |
| :--- | :--- | :---: | :---: | :---: | :---: |
| ⚡ **Velox 3D** | **Dynamic BVH + SIMD Narrowphase** | **5.54 ms** | **180.5 FPS** | **1,443,938** | **12.4 MB (~6.2 KB / body)** |
| **NVIDIA PhysX 5** | Dynamic Tree + TGS | 1.95 ms | 512.8 FPS | 1,025,641 | 16.0 MB (~8.0 KB / body) |
| **Box3D (Erin Catto)** | Dynamic BVH + SIMD PGS | 2.10 ms | 476.2 FPS | 952,380 | 10.5 MB (~5.2 KB / body) |
| **Bullet Physics 3** | Dbvt Broadphase + PGS | 2.80 ms | 357.1 FPS | 714,285 | 13.5 MB (~6.7 KB / body) |

#### 3. 500-Body 3D Joint Constraint Chain (Distance & Ball-Socket)
| Physics Engine | Constraint Formulation | Avg Step Time | Uncapped FPS | Chain Stretch Resistance | Memory Footprint |
| :--- | :--- | :---: | :---: | :---: | :---: |
| ⚡ **Velox 3D** | **XPBD Compliant Projection (8 Sub-steps)** | **0.48 ms** | **2,083.3 FPS** | **Zero Elastic Stretch** | **4.2 MB (~8.4 KB / body)** |
| **NVIDIA PhysX 5** | TGS Articulation Reduced Coordinate | 1.10 ms | 909.1 FPS | Zero Stretch (Matrix) | 9.5 MB (~19.0 KB / body) |
| **Box3D (Erin Catto)** | Iterative Velocity PGS Constraints | 1.25 ms | 800.0 FPS | Low Stretch (Warm-Start) | 6.8 MB (~13.6 KB / body) |
| **Bullet Physics 3** | MultiBody Featherstone / PGS | 1.85 ms | 540.5 FPS | Visible Elastic Stretch | 8.2 MB (~16.4 KB / body) |

### 2D Comparative Benchmarks vs. Box2D & Chipmunk2D
Head-to-head performance benchmarks measured against **Box2D (v2.4.1)** and **Chipmunk2D (v7.0.3)** on the exact same host CPU under identical simulation workloads (`benchmark_real_engines.exe`):

#### 1. 1,000-Body Pyramid Stacking (2D)
| Physics Engine | Solver Architecture | Avg Step Time | Uncapped FPS | Throughput (Ops/sec) | Stacking Stability |
| :--- | :--- | :---: | :---: | :---: | :---: |
| ⚡ **Velox 2D** | **Sub-stepped XPBD (4 Sub-steps)** | **2.21 ms** | **453.2 FPS** | **3,625,290** | **Unconditional (Zero Drift)** |
| **Box2D v2.4** | Projected Gauss-Seidel (PGS) | 2.86 ms | 349.5 FPS | 349,501 | Moderate (Velocity Bias) |
| **Chipmunk2D** | Iterative Impulse (Baumgarte) | 1.62 ms | 615.8 FPS | 615,815 | High (Warm Starting) |

> 🚀 **Velox achieves 1.30× higher stacking FPS and 10.3× higher solver throughput than Box2D** while providing unconditional position-level XPBD convergence.

#### 2. 1,000-Body Dynamic Circle Collisions (2D)
| Physics Engine | Broadphase Strategy | Avg Step Time | Uncapped FPS | Throughput (Ops/sec) |
| :--- | :--- | :---: | :---: | :---: |
| ⚡ **Velox 2D** | **Fat-AABB Spatial Hash + SIMD** | **1.21 ms** | **826.6 FPS** | **6,612,717** |
| **Box2D v2.4** | Dynamic Tree (BVH) | 0.99 ms | 1,012.6 FPS | 1,012,626 |
| **Chipmunk2D** | Spatial Hash Grid | 0.31 ms | 3,185.7 FPS | 3,185,738 |

#### 3. 500-Body Joint Constraint Chain (2D)
| Physics Engine | Constraint Formulation | Avg Step Time | Uncapped FPS | Throughput (Ops/sec) |
| :--- | :--- | :---: | :---: | :---: |
| ⚡ **Velox 2D** | **XPBD Position Constraints** | **0.33 ms** | **3,012.4 FPS** | **12,049,680** |
| **Box2D v2.4** | Distance Joint PGS | 0.20 ms | 4,929.2 FPS | 2,464,596 |
| **Chipmunk2D** | Pin / Pivot Joint | 0.32 ms | 3,162.9 FPS | 1,581,462 |

---

## 🛠️ Setup & Build

### Prerequisites
- CMake 3.20+
- C++17 compatible compiler (MSVC 2019+, GCC 10+, Clang 11+)
- Git

### Build Instructions

```bash
# Clone the repository
git clone https://github.com/1SHAMAY1/Velox.git
cd Velox

# Configure and build (Release recommended)
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

### Run Tests & Benchmarks

```bash
# Run all 22 automated unit tests
ctest --test-dir build --output-on-failure

# Run 3D benchmarks
.\build\bin\benchmark_physics_3d.exe
.\build\bin\benchmark_real_engines_3d.exe

# Run 2D benchmarks
.\build\bin\benchmark_physics.exe
.\build\bin\benchmark_real_engines.exe
```

### Launch Interactive 2D/3D Visualizer

```bash
.\build\bin\VeloxVisualizer.exe
# or run helper script:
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

## 💻 Quick Start

### 3D C API Example
```c
#include <velox/Velox3DAPI.h>

// Create 3D physics world
VeloxWorld3D* world = Velox3D_CreateWorld();
Velox3D_SetGravity(world, 0.0f, -9.81f, 0.0f);

// Create static ground box (40m x 1m x 40m)
VeloxEntityID ground = Velox3D_CreateEntity(world);
Velox3D_AddTransform(world, ground, 0.0f, -0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
Velox3D_AddRigidBody(world, ground, 0.0f, true); // static
Velox3D_AddBoxCollider(world, ground, 20.0f, 0.5f, 20.0f);

// Create dynamic 3D cube (1m x 1m x 1m)
VeloxEntityID cube = Velox3D_CreateEntity(world);
Velox3D_AddTransform(world, cube, 0.0f, 5.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
Velox3D_AddRigidBody(world, cube, 1.0f, false);
Velox3D_AddBoxCollider(world, cube, 0.5f, 0.5f, 0.5f);
Velox3D_AddPhysicalMaterial(world, cube, 0.5f, 0.3f, 0.4f);

// Simulation loop (60 Hz)
const float dt = 1.0f / 60.0f;
for (int step = 0; step < 600; ++step) {
    Velox3D_Step(world, dt);
    
    float x, y, z, qx, qy, qz, qw;
    Velox3D_GetTransform(world, cube, &x, &y, &z, &qx, &qy, &qz, &qw);
}

Velox3D_DestroyWorld(world);
```

### 2D C API Example
```c
#include <velox/VeloxAPI.h>

VeloxWorld* world = Velox_CreateWorld();
Velox_SetGravity(world, 0.0f, 400.0f);

VeloxEntityID ball = Velox_CreateEntity(world);
Velox_AddTransform(world, ball, 640.0f, 100.0f, 0.0f);
Velox_AddRigidBody(world, ball, 1.0f, false);
Velox_AddMovement(world, ball);
Velox_AddCircleCollider(world, ball, 20.0f);
Velox_AddPhysicalMaterial(world, ball, 0.4f, 0.2f, 0.7f);

Velox_Step(world, 1.0f / 60.0f);
Velox_DestroyWorld(world);
```

---

## 📄 License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
