# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Contributor and open-source governance files (`.github/CONTRIBUTING.md`, `.github/CODE_OF_CONDUCT.md`, `.github/SECURITY.md`, `CHANGELOG.md`, GitHub issue/PR templates, `.gitattributes`, `.editorconfig`, `.clang-format`).

## [0.1.2] - 2027-01-01

### Fixed
- Hardened `Velox::JobSystem` lifecycle and added external backend adapter (`src/core/JobSystem.{h,cpp}`) with regression tests in `tests/test_2d_audit_regressions.cpp`.

### Changed
- Bumped project version to `0.1.2` and updated `README.md` and `docs/architecture.md`.

## [0.1.1] - 2027-01-01

### Added
- Added native `macos-arm64` prebuilt package to `.github/workflows/release.yml`.

### Fixed
- Guarded x86 SSE/AVX2 intrinsics and flags for ARM64 and other non-x86 targets (`src/CMakeLists.txt`, `src/math/Vec3.h`, `src/physics/PhysicsSystem.cpp`).
- Pinned Bullet3 3.25 archive URL and enabled native ARM64 testing on macOS CI.

## [0.1.0] - 2026-12-29

First public release bundling both the 2D (`VeloxAPI.h`) and 3D (`Velox3DAPI.h`) XPBD physics engines in a single static library (`Velox::Velox`).

### Added
- **3D physics core:** Sub-stepped XPBD solver with flat `BodySolveSlot` frame cache, awake-only AVL SAH Dynamic 3D BVH, analytical 15-axis SAT box-box clipping (up to 4 contact points), Sphere/Box/Capsule/Plane narrowphase with GJK/EPA fallback, exact solid inertia tensors, Distance/Ball-and-Socket/Hinge/Slider/Weld joints (`Slider`/`Weld` in `Joints3D.h`), pneumatic `PressureVolume3DComponent` soft bodies, and 3D raycasting.
- **2D physics core:** Parallel graph-colored XPBD solver with `Velox::JobSystem` and AVX2 SoA SIMD, compact CSR `FlatSpatialHash` with DDA raycasts, swept CCD, lockstep DSU island sleeping, Circle/Box/Polygon/Chain colliders, Distance/Revolute/Prismatic/Gear/Pulley joints, blob and shape-matched soft bodies, force fields, sensors, and collision callbacks.
- **Build & packaging:** Unified CMake install/export (`VeloxConfig.cmake`, `VeloxTargets.cmake`, `VeloxConfigVersion.cmake`), `Velox::Velox` alias target, CPack archives (`windows-x64`, `linux-x64`, `macos-x64`), automated `find_package(Velox REQUIRED)` smoke tests, and optional Raylib 5.0 visualizer (`-DVELOX_BUILD_VISUALIZER=ON`).
- **Testing & CI:** 26 automated CTest suites including live comparative accuracy benchmarks against Box2D, Box3D, Jolt Physics, and Bullet Physics, plus 6-target cross-platform CI (Windows MSVC/Clang, Linux GCC/Clang, macOS Clang/Xcode).
- **Documentation:** Updated `README.md` and `docs/` covering 2D/3D API reference, architecture, components, testing, and visualizer.

### Fixed
- Guarded non-finite checks in 2D physics and API under `/fp:fast` / `-ffast-math`.
- Guarded AVX2/SSE compiler flags and headers to x86 targets.
- Added Git low-speed abort settings and raised CI timeout to avoid stalled `FetchContent` clones.
