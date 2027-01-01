# Velox Architecture & Design (2D)

Velox is designed around two primary principles: **Data-Oriented ECS** for maximum cache efficiency, and **Extended Position Based Dynamics (XPBD)** for unconditional numerical stability.

> This document covers the **2D physics engine (`Velox 2D`)**. For the 3D architecture (`DynamicTree3D`, GJK/EPA, 15-axis SAT manifolds, 3D XPBD solver, and `JointSolver3D`), see [ARCHITECTURE_3D.md](ARCHITECTURE_3D.md).

---

## ECS Foundation

Velox cleanly decouples state (components) from simulation logic (systems):

- **`EntityManager` (`src/core/VelcoxECS.h`)**
  - Lazy monotonic `m_nextEntityID` + `PodVector<EntityID> m_freeIds` recycling + lazily-grown `Bitset m_aliveEntities` (zero eager `MAX_ENTITIES` allocation).
  - Compact `uint32_t` sparse-to-dense component maps with lazy component registration on first `AddComponent<T>()`.
  - `OnEntityDestroyed` hook automatically deactivates dangling joints referencing destroyed bodies.
- **`Velox::JobSystem` (`src/core/JobSystem.h`, `src/core/JobSystem.cpp`)**
  - Custom zero-allocation thread pool with pre-allocated lock-free bounded MPMC ring queues, counter-based `Submit`/`Wait`, and `ParallelFor` with caller-thread participation.
  - Supports lazy worker startup, explicit `Shutdown()` for safe DLL/static teardown, and an optional `JobSystemBackend` adapter (`SetExternalBackend` / `ClearExternalBackend`) so host engines can supply their own thread/job system (`parallelFor` fast path or `submit`/`wait` callbacks).
- **`PhysicsSystem` (`src/physics/PhysicsSystem.h`)**
  - Processes flat component arrays with 8-wide `__m256` AVX2 SoA batching and O(E) 64-bit bitmask graph-colored parallel constraint batches (1-thread == N-thread bit-exact determinism).

---

## XPBD Simulation Pipeline

Broadphase and conflict-free graph coloring run **once per frame**, followed by **4 sub-steps per frame** (default):

```
       ┌──────────────────────────┐
       │  Broadphase & Graph      │   Compact CSR FlatSpatialHash + O(E) 64-bit
       │  Coloring (1× / frame)   │   bitmask coloring for contacts & joints
       └────────────┬─────────────┘
                    │
    ┌───────────────▼───────────────┐
    │      4× XPBD Sub-Steps        │
    │  1. Integrate (AVX2 SoA)      │   Fused PrevVelocity snapshot + prediction
    │  2. Solve Constraints         │   Parallel colored narrowphase & joints
    │  3. Derive Velocities (AVX2)  │   v = (x - x_prev) / dt
    │  4. Resolve Velocities        │   XPBD normalLambda restitution & friction
    └───────────────┬───────────────┘
                    │
       ┌────────────▼─────────────┐
       │  Islands, Lockstep Sleep │   Zero-heap sorted-array contact merge diff,
       │  & Event Callbacks       │   DSU islands, mass-normalized specific KE
       └──────────────────────────┘
```

### Pipeline Breakdown

1. **Broadphase & Graph Coloring (Once per Frame):**
   - Builds the 2-pass counting-sort CSR `FlatSpatialHash`, filters candidate pairs with exact AABB overlaps (excluding `collideConnected = false` revolute/prismatic pairs), and partitions pairs and distance joints into conflict-free color batches via O(E) 64-bit bitmask greedy coloring.
2. **Integrate (8-wide AVX2 SoA):**
   - Snapshots pre-step velocities (`PrevVelocity` fused into the same pass), applies gravity/forces, and predicts candidate positions $\tilde{x}$.
3. **Solve Constraints (Parallel Graph-Colored):**
   - Resolves each color batch in parallel across `Velox::JobSystem` into per-chunk contact buffers, merged deterministically in ascending chunk order.
   - Solves distance joints (with a zero-anchor fast path that skips trig calls when `LocalAnchor == (0, 0)`), revolute joints (motor/limits before positional anchor), prismatic, gear, pulley, and soft-body constraints.
4. **Derive Velocities (8-wide AVX2 SoA):**
   - Evaluates true linear and angular velocities from positional deltas over $\Delta t$.
5. **Resolve Velocities (Parallel Graph-Colored):**
   - Applies impulse-based restitution (gated on pre-step approach velocity) and exact Coulomb friction derived from the XPBD positional Lagrange multiplier ($J_n = |\lambda| / (\Delta t \cdot n_{\text{pts}})$).
6. **Islands, Lockstep Sleeping & Events:**
   - Deduplicates flat `PodVector<ContactPairRecord>` arrays once per frame and diffs against persistent contacts via a zero-heap two-pointer merge.
   - Unions dynamic contacts and active joints in `IslandManager` (DSU) and sleeps settled islands in lockstep using mass-normalized specific kinetic energy.

---

## Collision Detection Pipeline

### Broadphase & Raycasting
- **Compact CSR `FlatSpatialHash` (`src/physics/FlatSpatialHash.h`):** Single unified 2-pass counting-sort CSR spatial hash grid (`tableSize = 1024`, `cellSize = 32.0f`) with power-of-two bitmask hashing, zero cell-overflow drops, exact AABB pre-filtering, and 2D Amanatides–Woo DDA grid raycasts.

### Narrowphase Dispatch Matrix

| Shape A \ Shape B | Circle | Box (OBB) | Convex Polygon | Chain (Terrain) |
| :---: | :---: | :---: | :---: | :---: |
| **Circle** | Direct Distance | Closest Point | SAT / Closest Edge | Support Half-Space |
| **Box (OBB)** | Closest Point | SAT (Separating Axis) | SAT | Support Half-Space |
| **Convex Polygon** | SAT / Closest Edge | SAT | SAT | Support Half-Space |
| **Chain (Terrain)** | Support Half-Space | Support Half-Space | Support Half-Space | — |

> **Note on Chain Terrain:** Polyline chains use half-space support tests rather than volumetric SAT to avoid tunneling on zero-thickness edges.

---

## Continuous Collision Detection (CCD)

- Swept-volume TOI (Time of Impact) calculation for fast-moving dynamic colliders.
- Prevents tunneling through thin walls and dynamic barriers under high velocities.

---

## Rigid Body Sleeping & Islands

- Automatically puts settled bodies to sleep after inactivity thresholds.
- Sleeping bodies are bypassed in solver loops, dramatically reducing CPU cycles.
- Automatically awakened on contact impulses, joint pulls, or external forces.
