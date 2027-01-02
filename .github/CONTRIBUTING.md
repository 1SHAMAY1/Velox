# Contributing to Velox

Thank you for your interest in contributing to **Velox**. Bug reports, documentation improvements, tests, benchmarks, and code pull requests are all welcome.

By contributing to this repository, you agree that your contributions will be licensed under the [MIT License](../LICENSE).

---

## Repository Map

| Path | Purpose |
| :--- | :--- |
| `include/velox/` | Public headers (`Types.h`, `VeloxAPI.h`, `Velox3DAPI.h`) |
| `src/core/` | Data-oriented ECS (`VelcoxECS.h` — legacy filename), `Containers.h`, `JobSystem.{h,cpp}`, `World.h` |
| `src/math/` | `Vec2.h`, `Vec3.h`, `Mat3.h`, `Quat.h`, `AABB3D.h` |
| `src/physics/` | 2D XPBD physics (`PhysicsSystem.{h,cpp}`, `FlatSpatialHash.h`, `IslandManager.h`, `CCD.{h,cpp}`, `Components.h`, `PhysicsBehavior.{h,cpp}`) |
| `src/physics3d/` | 3D XPBD physics (`PhysicsSystem3D.{h,cpp}`, `DynamicTree3D.h`, `CollisionDispatch3D.{h,cpp}`, `GJK_EPA.{h,cpp}`, `JointSolver3D.{h,cpp}`, `Joints3D.h`, `Components3D.h`, `ContactManifold3D.h`, `SpatialHash3D.h`) |
| `src/api/` | Implementations of `VeloxAPI.h` and `Velox3DAPI.h` |
| `tests/` | 26 CTest suites using `tests/TestCheck.h` (`VELOX_CHECK`) |
| `benchmarks/` | Standalone and comparative engine benchmarks (Box2D, Chipmunk2D, Box3D, Jolt, Bullet) |
| `visualizer/` | Optional Raylib 5.0 2D/3D visualizer (`-DVELOX_BUILD_VISUALIZER=ON`) |
| `cmake/` | Package config template (`VeloxConfig.cmake.in`) |
| `scripts/` | Helper scripts (`run_visualizer.bat`) |
| `.github/` | Governance files, issue/PR templates, and CI/release workflows |
| `docs/` | Architecture, API, component, testing, and visualizer documentation |

---

## Building and Testing Locally

### Prerequisites
- CMake 3.20+
- C++20 compiler (MSVC 2022+, GCC 11+, or Clang 14+)
- Git (required when `VELOX_BUILD_TESTS=ON` or `VELOX_BUILD_VISUALIZER=ON`)

### Configure, Build, and Test

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure --timeout 60
```

Useful CMake flags:
- `-DVELOX_SIMD=OFF` — disable x86 SSE/AVX2 intrinsics (also automatically disabled on non-x86 targets).
- `-DVELOX_BUILD_TESTS=OFF` — build only the `Velox` static library without fetching external benchmark engines.
- `-DVELOX_BUILD_VISUALIZER=ON` — build the optional Raylib 2D/3D visualizer.
- `-DVELOX_INSTALL=ON` — generate install, exported target (`Velox::Velox`), and CPack targets.

Run a single test suite by name:

```bash
ctest --test-dir build -C Release -R test_api_3d --output-on-failure
```

---

## Adding a Test

1. Create `tests/test_<name>.cpp` and include `"TestCheck.h"`.
2. Use `VELOX_CHECK(...)` so assertions remain active in `Release` builds.
3. Add `test_<name>` to `TEST_FILES` in `CMakeLists.txt`.
4. Run `ctest --test-dir build -C Release -R test_<name> --output-on-failure`.

---

## Coding Guidelines

- **Language & style:** Modern C++20, 4-space indentation, LF line endings (CRLF for `.bat`). Match surrounding code style — see `.editorconfig` and `.clang-format`. Do not reformat unrelated lines in a PR.
- **Hot paths:** Avoid unnecessary heap allocations inside the 2D/3D sub-step solver loops.
- **Determinism:** If touching `src/physics/`, keep 1-thread vs N-thread determinism passing in `test_2d_audit_regressions`.
- **Public API:** Call out any changes to `include/velox/Types.h`, `VeloxAPI.h`, or `Velox3DAPI.h` clearly in your PR description, and keep `docs/api_reference.md` in sync.
- **Non-finite math:** Remember `src/CMakeLists.txt` builds with `/fp:fast` / `-ffast-math`; avoid relying on `std::isfinite` being preserved without checking optimizer behavior.

---

## Pull Request Process

1. Check existing issues before starting major work; comment on the issue or open a new one to align on design.
2. Fork the repository and create a focused branch from `main`.
3. Keep commits small and descriptive (for example, `fix(physics3d): ...`, `feat(api): ...`, `docs: ...`).
4. Run the test suite locally and verify all 6 CI jobs pass on your PR (Windows MSVC/Clang, Linux GCC/Clang, macOS Clang/Xcode).
5. Fill out the PR template checklist completely.

---

## Reporting Issues and Security Vulnerabilities

- **Bugs & feature requests:** Use the repository [Issue Templates](https://github.com/TimeEngineOrg/Velox/issues/new/choose).
- **Security vulnerabilities:** Do **not** open a public issue. Follow [SECURITY.md](SECURITY.md).
- **Conduct:** All participation is governed by [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md).
