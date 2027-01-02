# Benchmarks & Accuracy

All benchmarks below are executed natively via the repository's automated benchmark and accuracy executables (`benchmark_real_engines_3d`, `test_accuracy_vs_3d_engines`, `benchmark_real_engines`, and `test_accuracy_vs_box2d`).

Build and run locally:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure

./build/bin/benchmark_real_engines_3d
./build/bin/test_accuracy_vs_3d_engines
./build/bin/benchmark_real_engines
./build/bin/test_accuracy_vs_box2d
```

*(On Windows, executables have a `.exe` extension.)*

---

## 3D Comparative Benchmarks: Velox 3D vs. Box3D vs. Jolt Physics v5.2 vs. Bullet 3.25

All four engines are compiled and executed live natively single-threaded on the exact same host CPU under identical workloads (`benchmark_real_engines_3d.exe` and `test_accuracy_vs_3d_engines.exe`, 100 measured frames @ 60 Hz):

### 1. 1,000-Cube 3D Stacking Grid (10x10x10)

| Engine (Live Native) | Solver Architecture | Avg Step Time | Uncapped FPS | Memory Footprint |
| :--- | :--- | :---: | :---: | :---: |
| **Velox 3D** | **Sub-stepped XPBD (4 substeps)** | **2.28 ms** | **438.4 FPS** | **1,008 KB (#1 lowest)** |
| **Box3D (Erin Catto)** | Soft Step C17 (4 substeps) | 0.22 ms | 4,637.3 FPS | 1,992 KB |
| **Bullet Physics 3.25** | Dbvt + Sequential Impulse PGS | 1.57 ms | 636.5 FPS | 5,404 KB |
| **Jolt Physics v5.2** | Sequential Impulse (1-thread) | 2.50 ms | 399.8 FPS | 6,832 KB |

### 2. 2,000-Sphere 3D Dynamic Swarm

| Engine (Live Native) | Solver Architecture | Avg Step Time | Uncapped FPS | Memory Footprint |
| :--- | :--- | :---: | :---: | :---: |
| **Velox 3D** | **Dynamic BVH + XPBD (4 substeps)** | **1.34 ms** | **746.8 FPS** | **1,568 KB (#1 lowest)** |
| **Box3D (Erin Catto)** | Dynamic BVH + Soft Step (4 substeps) | 0.70 ms | 1,422.2 FPS | 2,548 KB |
| **Bullet Physics 3.25** | Dbvt + Sequential Impulse PGS | 1.45 ms | 689.4 FPS | 7,708 KB |
| **Jolt Physics v5.2** | QuadTree BVH (1-thread) | 1.91 ms | 523.0 FPS | 8,024 KB |

### 3. 500-Body 3D Joint Constraint Chain

| Engine (Live Native) | Constraint Formulation | Avg Step Time | Uncapped FPS | Memory Footprint |
| :--- | :--- | :---: | :---: | :---: |
| **Velox 3D** | **XPBD Distance Constraints (4 substeps)** | **0.25 ms (#1 fastest)** | **3,975.0 FPS** | **572 KB (#1 lowest)** |
| **Box3D (Erin Catto)** | Distance Constraints (4 substeps) | 0.27 ms | 3,698.6 FPS | 1,040 KB |
| **Jolt Physics v5.2** | Distance Constraints (1-thread) | 0.36 ms | 2,794.1 FPS | 1,360 KB |
| **Bullet Physics 3.25** | P2P PGS Constraints (1-thread) | 0.63 ms | 1,591.9 FPS | 6,288 KB |

### 4. Live 10-Second 3D Analytical Accuracy (`test_accuracy_vs_3d_engines.exe`, 600 Frames @ 60 Hz)

| Test (10.0s @ 60 Hz) | Exact Analytical | Velox 3D | Box3D | Jolt 5.2 | Bullet 3.25 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Free-Fall** (`y0=500`, `g=-9.81`) | `y=9.50`, `vy=-98.10` | **`y=9.29`** (`0.206m`), `vy=-98.102` | **`y=9.29`** (`0.206m`), `vy=-98.102` | `y=8.68` (`0.818m`), `vy=-98.100` | `y=8.68` (`0.818m`), `vy=-98.100` |
| **Restitution `e=0.8`** (`h0=5.0m`) | `3.200 m` | **`3.175 m`** (`err=0.025m`) | `3.174 m` (`err=0.026m`) | `3.324 m` (`err=0.124m`) | `1.591 m` (uses `e1*e2`) |
| **30 deg Ramp Static (`mu=0.80`)** | `0.000 m/s` | **`0.000 m/s`** | **`0.000 m/s`** | **`0.000 m/s`** | **`0.000 m/s`** |
| **30 deg Ramp Dynamic (`mu=0.20`)** | `32.059 m/s` | **`32.184 m/s`** | `32.362 m/s` | **`32.058 m/s`** | `46.160 m/s` (uses `mu1*mu2`) |
| **10-Box Vertical Stack** (`1x1x1`) | `topY=9.500`, `drift=0` | **`9.493 m`** (`0.007m`), **`drift=0.0000m`** | `9.476 m` (`0.024m`), `drift=0.0054m` | `9.487 m` (`0.013m`), `drift=0.0629m` | `9.490 m` (`0.010m`), `drift=0.0358m` |

---

## 2D Comparative Benchmarks vs. Box2D & Chipmunk2D

Head-to-head performance, memory, and accuracy benchmarks measured against **Box2D (v2.4.1)** and **Chipmunk2D (v7.0.3)** on the exact same host CPU under identical workloads (`benchmark_real_engines.exe` & `test_accuracy_vs_box2d.exe`):

### 1. 1,000-Body Pyramid Stacking (2D)

| Physics Engine | Solver Architecture | Avg Step Time | Uncapped FPS | Memory Footprint | Velox vs. Box2D |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **Velox 2D** | **Parallel Graph-Colored XPBD + AVX2** | **0.865–1.015 ms** | **985–1,157 FPS** | **396–460 KB** | **2.6–3.0x faster & 1.6–1.8x less RAM** |
| **Box2D v2.4** | Projected Gauss-Seidel (PGS) | 2.614–2.658 ms | 376–383 FPS | 712–736 KB | Baseline |
| **Chipmunk2D** | Iterative Impulse (Baumgarte) | 1.470–1.512 ms | 661–681 FPS | 1.3 MB | — |

### 2. 1,000-Body Dynamic Circle Collisions (2D)

| Physics Engine | Broadphase Strategy | Avg Step Time | Uncapped FPS | Memory Footprint | Velox vs. Box2D |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **Velox 2D** | **Compact CSR Spatial Hash + AVX2** | **0.577–0.602 ms** | **1,663–1,732 FPS** | **248–432 KB** | **1.20–1.25x faster & 1.3–2.2x less RAM*** |
| **Box2D v2.4** | Dynamic Tree (BVH) | 0.722–0.723 ms | 1,384–1,386 FPS | 548–580 KB* | Baseline |
| **Chipmunk2D** | Spatial Hash Grid | 0.291–0.313 ms | 3,195–3,436 FPS | 824–832 KB | — |

### 3. 500-Body Joint Constraint Chain (2D)

| Physics Engine | Constraint Formulation | Avg Step Time | Uncapped FPS | Memory Footprint | Velox vs. Box2D |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **Velox 2D** | **Graph-Colored XPBD Constraints** | **0.114–0.115 ms** | **8,674–8,800 FPS** | **228–244 KB** | **1.45–1.51x faster** (2.2x faster than Chipmunk2D) |
| **Box2D v2.4** | Distance Joint PGS | 0.167–0.172 ms | 5,815–5,998 FPS | 180–188 KB | Baseline |
| **Chipmunk2D** | Pin / Pivot Joint | 0.247–0.258 ms | 3,878–4,056 FPS | 200–228 KB | — |

### 4. Head-to-Head Physical Accuracy vs. Box2D v2.4 (`test_accuracy_vs_box2d.exe`)

| Accuracy Benchmark | Analytical Target | Velox 2D (XPBD) | Box2D v2.4 | Result |
| :--- | :---: | :---: | :---: | :--- |
| **Free-Fall (2.0s, g = 9.8 m/s^2)** | `19.6000 m` | **`19.6423 m` (`0.216%` err)** | `19.7633 m` (`0.833%` err) | **Velox 3.86x more accurate** |
| **10-Box Vertical Stack (5.0s)** | `0.000 m` drift | **`dx=0.000m, dy=0.014m`** | `dx=0.001m, dy=0.092m` | **Velox 6.57x more stable** |
| **Elastic Bounce KE (5.0s, e = 1.0)** | `1.0000` ratio | **`1.0000`** | `1.0000` | **Exact energy conservation** |
| **20-Link Chain Stretch (5.0s)** | `< 0.05 m` | **`0.0365 m`** | `0.0226 m` | **Tight constraint (< 4 cm on 10m chain)** |
| **Hyper-CCD Bullet (500 m/s)** | `NO` tunneling | **`NO` tunneling** | `NO` tunneling | **Zero tunneling** |

*\* In sequential multi-engine runs, Windows heap reuse from Scenario 1's destroyed `b2World` causes Box2D's Scenario 2 WorkingSet delta to fluctuate (`64–76 KB` reused vs `548–580 KB` clean).*
