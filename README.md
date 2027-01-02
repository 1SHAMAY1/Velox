<p align="center">
  <img src="assets/velox_icon_window.png" alt="Velox Physics Engine logo" width="120" height="120" />
</p>

<h1 align="center">Velox</h1>

<p align="center">
  <strong>Lightweight, high-performance 2D &amp; 3D XPBD physics engine in C++20 with SIMD, data-oriented ECS, and cross-platform CMake packaging.</strong>
</p>

<p align="center">
  <a href="https://github.com/TimeEngineOrg/Velox/actions/workflows/ci.yml"><img src="https://github.com/TimeEngineOrg/Velox/actions/workflows/ci.yml/badge.svg" alt="CI" /></a>
  <a href="https://github.com/TimeEngineOrg/Velox/releases/latest"><img src="https://img.shields.io/github/v/release/TimeEngineOrg/Velox" alt="Release" /></a>
  <img src="https://img.shields.io/badge/C%2B%2B-20-blue.svg" alt="C++20" />
  <img src="https://img.shields.io/badge/Platform-Windows%20%7C%20Linux%20%7C%20macOS-lightgrey.svg" alt="Windows | Linux | macOS" />
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-green.svg" alt="License: MIT" /></a>
</p>

---

## Overview

**Velox** bundles both a **2D** (`VeloxAPI.h`) and **3D** (`Velox3DAPI.h`) sub-stepped XPBD (Extended Position Based Dynamics) physics engine into a single static library (`Velox::Velox`) with a flat `extern "C"` ABI (compile including files as C++ due to `Velox::EntityID`).

| Dimension | Highlights |
| :--- | :--- |
| **3D (`Velox3DAPI.h`)** | Awake-only AVL SAH Dynamic 3D BVH, SSE `Vec3` math, analytical 15-axis SAT box-box clipping (up to 4 contact points), Sphere/Box/Capsule/Plane + GJK/EPA fallback, exact solid inertia tensors, Distance/Ball-and-Socket/Hinge/Slider/Weld joints (`Slider`/`Weld` in `Joints3D.h`; limits/motors not yet enforced in `JointSolver3D.cpp`), signed-volume `PressureVolume3DComponent` soft bodies, and 3D raycasting. |
| **2D (`VeloxAPI.h`)** | Parallel graph-colored XPBD with zero-allocation `Velox::JobSystem` (optional host `JobSystemBackend` adapter) and deterministic 1T == NT contact merging, 8-wide AVX2 SoA SIMD, compact CSR `FlatSpatialHash` + DDA raycasts, exact swept CCD, lockstep DSU island sleeping, Circle/Box/Polygon/Chain colliders, Distance/Revolute/Prismatic/Gear/Pulley joints, blob & shape-matched soft bodies, sensors, and callbacks. |

---

## Benchmark Highlights

Measured natively against Box3D, Jolt Physics v5.2, Bullet 3.25, Box2D v2.4.1, and Chipmunk2D v7.0.3. See [docs/benchmarks.md](docs/benchmarks.md) for full tables and accuracy results.

| Workload | Velox Avg Step | Uncapped FPS | Memory |
| :--- | :---: | :---: | :---: |
| **3D** — 1,000-cube stacking grid (10x10x10) | `2.28 ms` | `438.4 FPS` | `1,008 KB` (#1 lowest) |
| **3D** — 2,000-sphere dynamic swarm | `1.34 ms` | `746.8 FPS` | `1,568 KB` (#1 lowest) |
| **3D** — 500-body joint constraint chain | `0.25 ms` (#1 fastest) | `3,975.0 FPS` | `572 KB` (#1 lowest) |
| **2D** — 1,000-body pyramid stacking | `0.865–1.015 ms` | `985–1,157 FPS` | `396–460 KB` |
| **2D** — 1,000-body dynamic circles | `0.577–0.602 ms` | `1,663–1,732 FPS` | `248–432 KB` |
| **2D** — 500-body joint constraint chain | `0.114–0.115 ms` | `8,674–8,800 FPS` | `228–244 KB` |

---

## Quick Start

### Install (`FetchContent` or Prebuilt `v0.1.2`)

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

Prebuilt static archives (`windows-x64`, `linux-x64`, `macos-arm64`, `macos-x64`, plus `SHA256SUMS.txt`) are available on [GitHub Releases](https://github.com/TimeEngineOrg/Velox/releases/latest) — unpack and configure with `find_package(Velox REQUIRED)` and `-DCMAKE_PREFIX_PATH=/path/to/Velox-0.1.2-<platform>`. x64 archives require AVX2; `macos-arm64` runs natively without Rosetta 2.

### Build from Source & Run Tests

Requires CMake 3.20+ and a C++20 compiler (MSVC 2022+, GCC 11+, Clang 14+).

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
```

| CMake Option | Default (Top-Level / Subproject) | Description |
| :--- | :---: | :--- |
| `VELOX_SIMD` | `ON` / `ON` | Enable x86 SSE/AVX2 SIMD (auto-disabled on ARM64 / non-x86) |
| `VELOX_BUILD_TESTS` | `ON` / `OFF` | Build 26 CTest suites and benchmark binaries |
| `VELOX_BUILD_VISUALIZER` | `OFF` / `OFF` | Build the optional Raylib 5.0 2D/3D visualizer |
| `VELOX_INSTALL` | `ON` / `OFF` | Generate install, exported target, and CPack targets |

Build the optional visualizer with `-DVELOX_BUILD_VISUALIZER=ON --target VeloxVisualizer` (or `.\scripts\run_visualizer.bat` on Windows). See [docs/visualizer.md](docs/visualizer.md) for all 18 2D + 8 3D scenes and controls.

### Minimal Example (C++)

```cpp
#include <velox/Velox3DAPI.h>

VeloxWorld3D* world = Velox3D_CreateWorld();
Velox3D_SetGravity(world, 0.0f, -9.81f, 0.0f);

Velox::EntityID cube = Velox3D_CreateEntity(world);
Velox3D_AddTransform(world, cube, 0.0f, 5.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f); // (qw, qx, qy, qz)
Velox3D_AddMovement(world, cube);
Velox3D_AddRigidBody(world, cube, 1.0f, false);
Velox3D_AddBoxCollider(world, cube, 0.5f, 0.5f, 0.5f);

Velox3D_Step(world, 1.0f / 60.0f);
Velox3D_DestroyWorld(world);
```

For 2D, include `<velox/VeloxAPI.h>` and use `Velox_CreateWorld()`, `Velox_CreateEntity()`, `Velox_AddTransform()`, `Velox_AddRigidBody()`, `Velox_AddMovement()`, `Velox_AddCircleCollider()`, `Velox_Step()`, and `Velox_DestroyWorld()`. See [docs/api_reference.md](docs/api_reference.md) for all 46 2D and 31 3D functions.

---

## Documentation

| Topic | Link |
| :--- | :--- |
| API Reference (2D & 3D) | [docs/api_reference.md](docs/api_reference.md) |
| 2D Architecture | [docs/architecture.md](docs/architecture.md) |
| 3D Architecture | [docs/ARCHITECTURE_3D.md](docs/ARCHITECTURE_3D.md) |
| Components Reference (2D & 3D) | [docs/components.md](docs/components.md) |
| Benchmarks & Accuracy | [docs/benchmarks.md](docs/benchmarks.md) |
| Testing & Validation Suite | [docs/testing.md](docs/testing.md) |
| Visualizer & Demo Suite | [docs/visualizer.md](docs/visualizer.md) |
| Contributing / Code of Conduct / Security | [.github/CONTRIBUTING.md](.github/CONTRIBUTING.md) · [.github/CODE_OF_CONDUCT.md](.github/CODE_OF_CONDUCT.md) · [.github/SECURITY.md](.github/SECURITY.md) |
| Releases & Changelog | [Releases](https://github.com/TimeEngineOrg/Velox/releases) · [CHANGELOG.md](CHANGELOG.md) |

---

## License

Licensed under the [MIT License](LICENSE).
