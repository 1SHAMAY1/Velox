# 🧪 Testing & Validation Suite

Velox includes **26 automated CTest suites** (using Release-active `VELOX_CHECK` assertions) covering 2D & 3D math, ECS integrity, narrowphase & CCD accuracy, joint & soft-body convergence, 1-thread vs N-thread determinism, 18 headless 2D scenes + 8 headless 3D scenes, and live head-to-head accuracy benchmarks against **Box2D v2.4**, **Box3D**, **Jolt Physics v5.2**, and **Bullet Physics 3.25**.

---

## 🏃 Running Tests & Benchmarks

```bash
# Run all 26 CTest suites
ctest --test-dir build --output-on-failure

# Run live head-to-head accuracy suites (2D vs Box2D, 3D vs Box3D/Jolt/Bullet)
.\build\bin\test_accuracy_vs_box2d.exe
.\build\bin\test_accuracy_vs_3d_engines.exe

# Run live 2D & 3D comparative speed/memory benchmarks
.\build\bin\benchmark_real_engines.exe
.\build\bin\benchmark_real_engines_3d.exe
```

---

## 📋 Test Matrix (26 CTest Suites)

| Category | Suites | Focus |
| :--- | :--- | :--- |
| **Core & Math** | `test_math`, `test_math3d`, `test_ecs` | `Vec2`/`Vec3`/`Mat3`/`Quat`, entity allocation, ID recycling, double-destroy safety, lazy component pools |
| **2D Collisions & CCD** | `test_primitives`, `test_raycasting`, `test_rigidbody_stacking`, `test_rigidbody_restitution`, `test_rigidbody_ccd` | SAT, Sutherland–Hodgman 2-point clipping, DDA raycasts, stacking, elastic restitution, 50,000 px/s swept CCD |
| **2D Constraints & Soft Bodies** | `test_joints_softbody`, `test_softbody_area_volume`, `test_softbody_shape_match`, `test_gameplay`, `test_decentralized_behavior` | Distance/Revolute/Prismatic/Gear/Pulley joints, area-preserving blobs, shape matching, force fields, behaviors |
| **2D Audit, Determinism & Scenes** | `test_2d_audit_regressions`, `test_all_scenes_headless`, `test_chaos_stress`, `test_physics_stress` | Phase 0–4 regression guards, 1T vs 4T bit-exact determinism, all 18 2D scenes (wall containment, KE, raycasts, sleep), 1k-body chaos stress |
| **Head-to-Head vs. Box2D v2.4** | `test_accuracy_vs_box2d` | Free-fall analytical accuracy (`0.216%` vs `0.833%`), 10-box stack drift (`0.014m` vs `0.092m`), elastic KE (`1.0000`), 20-link chain, 500 m/s hyper-CCD |
| **3D Physics Core & Scenes** | `test_primitives3d`, `test_collision3d`, `test_rigidbody_stacking_3d`, `test_rigidbody_restitution_friction_3d`, `test_joints_3d`, `test_api_3d`, `test_all_scenes_3d_headless` | 3D BVH, GJK/EPA & 15-axis SAT manifolds, 3D stacking/friction/restitution, 3D joints, C ABI, all 8 10-second 3D scenes |
| **Head-to-Head 3D (Live 4-Engine)** | `test_accuracy_vs_3d_engines` | Live 10s @ 60 Hz accuracy vs Box3D, Jolt 5.2, and Bullet 3.25: free-fall, `e=0.8` restitution (`3.175m` vs `3.200m`), 30° static/dynamic ramps, 10-box stack (`0.0000m` drift) |
