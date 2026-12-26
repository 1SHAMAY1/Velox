# Velox 3D Architecture & Technical Specification

## 1. Overview
**Velox 3D** extends the high-performance 2D data-oriented XPBD architecture of Velox into full 3-dimensional spatial dynamics. Built from first principles in modern C++20, Velox 3D uses SSE-accelerated math primitives, exact 3D solid rotational inertia tensors, a self-balancing Dynamic AABB Tree broadphase, multi-point SAT face clipping manifolds with GJK/EPA fallback, and a sub-stepped XPBD position-orientation solver with Coulomb friction cones.

---

## 2. Mathematical Foundation & SIMD Layout

### 2.1 SIMD Vector Primitives (`Vec3`, `Mat3`, `Quat`)
- **`Vec3` (`src/math/Vec3.h`)**:
  - Plain 3-float layout (`Real x, y, z;`, no `alignas(16)`).
  - Uses SSE (`__m128`) intrinsics for vector arithmetic when `VELOX_SIMD` is enabled, alongside dot product, cross product, projection, reflection, and component-wise operations.
- **`Mat3` (`src/math/Mat3.h`)**:
  - 3x3 **row-major** matrix representation (`Real m[3][3]`) for rotational transformations and spatial inertia tensors.
  - Includes closed-form analytical solid rotational inertia tensor calculations:
    - **Solid Box** of half-extents $(e_x, e_y, e_z)$ and mass $m$:
      $$I_{xx} = \frac{1}{12} m ( (2e_y)^2 + (2e_z)^2 ), \quad I_{yy} = \frac{1}{12} m ( (2e_x)^2 + (2e_z)^2 ), \quad I_{zz} = \frac{1}{12} m ( (2e_x)^2 + (2e_y)^2 )$$
    - **Solid Sphere** of radius $r$ and mass $m$:
      $$I_{xx} = I_{yy} = I_{zz} = \frac{2}{5} m r^2$$
    - **Solid Capsule & Cylinder** around the vertical Y-axis (plus `HollowSphereInertia`).
  - Dynamic World Inverse Inertia Transform:
    $$I_{\text{world}}^{-1} = R \, I_{\text{body}}^{-1} \, R^T$$
    where $R = \text{Mat3}(q)$ is the rotation matrix derived from the body orientation quaternion $q$.
- **`Quat` (`src/math/Quat.h`)**:
  - Unit quaternion representing spatial 3D orientation in `(w, x, y, z)` order (`Real w, x, y, z;`).
  - Hamilton product:
    $$q_1 \otimes q_2 = (w_1 v_2 + w_2 v_1 + v_1 \times v_2, \; w_1 w_2 - v_1 \cdot v_2)$$
  - First-order XPBD Angular Integration:
    $$q_{t+\Delta t} = \text{Normalize}\left(q_t + \frac{\Delta t}{2} \omega_t \otimes q_t\right)$$
    where $\omega_t = (0, \omega_x, \omega_y, \omega_z)$ is the angular velocity quaternion.

---

## 3. ECS Architecture & Spatial Broadphase

### 3.1 3D ECS Components (`src/physics3d/Components3D.h`)
- `Transform3DComponent`: Position `Vec3`, Orientation `Quat`, Previous Position `Vec3`, Previous Orientation `Quat`.
- `Movement3DComponent`: Linear Velocity `Vec3`, Angular Velocity `Vec3`.
- `RigidBody3DComponent`: Mass $m$, Inverse Mass $w = 1/m$, Local Inverse Inertia $I_{\text{body}}^{-1}$, World Inverse Inertia $I_{\text{world}}^{-1}$, Static / Kinematic flags, Sleeping flags.
- `Collider3DComponent`: Shape type (`Sphere`, `Box`, `Capsule`, `Cylinder`), geometric extents, Fat AABB margin.
- `PhysicalMaterial3DComponent`: Static Friction $\mu_s$, Dynamic Friction $\mu_d$, Restitution $e$.
- `ForceField3DComponent`: Point attraction/repulsion, vortex tangential fields, linear drag.

### 3.2 Dynamic AABB Tree (`src/physics3d/DynamicTree3D.h`)
- Flat `PodVector` node pool (initial capacity `128`, grows on demand) eliminating memory fragmentation.
- Surface Area Heuristic (SAH) metric for optimal tree balancing:
  $$\text{Cost} = \text{SA}(A \cup B) + \text{SA}(A) + \text{SA}(B)$$
- **Once-Per-Frame Awake-Only Broadphase**: Updates velocity-swept fat AABBs (`0.05 m` margin) once per frame, skips static and sleeping bodies as BVH query initiators, and uses `|R|·h` oriented box bounds.

---

## 4. 3D Narrowphase & Multi-Point Contact Manifolds

### 4.1 Contact Manifold Structure (`src/physics3d/ContactManifold3D.h`)
- Holds up to **4 contact points** per colliding pair for stable 3D face-to-face planar stacking.
- Each contact point maintains:
  - World contact point on Body A ($p_A$) and Body B ($p_B$).
  - Separation / penetration depth $d$.
  - Normal vector $n$ pointing from Body A to Body B.
  - Tangential friction accumulator $\Delta \lambda_t$.

### 4.2 Analytical & SAT Narrowphase (`src/physics3d/CollisionDispatch3D.h`)
- **Sphere vs. Sphere**: Direct Euclidean distance and center-to-center normal vector.
- **Sphere vs. Box**: Closest point clamping on the oriented bounding box in local coordinate space.
- **Sphere vs. Capsule**: Segment distance projection to capsule spine.
- **Capsule vs. Capsule**: Shortest 3D line segment distance between spine segments.
- **Box vs. Box 15-Axis SAT**:
  - Tests 3 face normals of Box A, 3 face normals of Box B, and 9 cross products of edge directions $e_{A,i} \times e_{B,j}$.
  - Identifies the minimal penetration axis.
  - Generates full 4-point contact manifolds via Sutherland-Hodgman polygon face clipping against incident face edges.
- **GJK / EPA (`src/physics3d/GJK_EPA.h`)**:
  - Gilbert-Johnson-Keerthi (GJK) algorithm computes Minkowski difference $A \ominus B$ distance.
  - Expanding Polytope Algorithm (EPA) expands the contact simplex to determine exact penetration depth and contact normal for arbitrary convex shapes.

---

## 5. Sub-Stepped XPBD Solver (`src/physics3d/PhysicsSystem3D.h`)

### 5.1 Frame-Local Cache & XPBD Contact Resolution
At the start of each frame, `PhysicsSystem3D` builds a flat `BodySolveSlot` pointer cache + `m_awakeSlots` index list (zero ECS lookups inside the 4-substep loop) and gathers candidate broadphase pairs once.

For each sub-step $\Delta t = \Delta t_{\text{frame}} / N_{\text{substeps}}$ (default `SubSteps = 4`):
1. **Predict State** (awake bodies only, skipping `TransformInertiaInv` for isotropic spheres and non-rotating bodies):
   $$x^* = x + v \, \Delta t, \qquad q^* = \text{Normalize}\left(q + \frac{\Delta t}{2} \omega \otimes q\right)$$
2. **Narrowphase**: Full pass on `sub == 0` (inline Sphere-Sphere fast-path + analytical SAT/GJK); substeps `1..3` reuse active manifolds for slow/resting contacts while refreshing fast-spinning boxes and fast/close pairs (`m_fastPairs`).
3. **Solve Position & Manifold Constraints** (simultaneous multi-point solve with exact linear+angular spectral normalization and symmetric Gauss-Seidel sweep):
   For contact separation constraint $C(x_A, x_B) = (p_B - p_A) \cdot n \ge 0$:
   $$\Delta \lambda_n = \frac{-C(x_A, x_B)}{w_A + w_B + (r_A \times n)^T I_A^{-1} (r_A \times n) + (r_B \times n)^T I_B^{-1} (r_B \times n)}$$
4. **Müller et al. (2020) Static / Dynamic Friction Separation**:
   Position-level static friction is applied only while strictly inside the static cone ($|\Delta \lambda_t| < \mu_s \, \lambda_n$); sliding contacts are governed by velocity-level Coulomb dynamic friction ($\mu_d$).
5. **Cancellation-Free Velocity Derivation & Restitution**:
   $$v = v_{\text{pred}} + \frac{x - x_{\text{pred}}}{\Delta t}, \quad \omega = \text{QuatToAngularVel}(q_{\text{prev}}, q, \Delta t)$$
   Restitution impulse is gated by pre-solve impact velocity to prevent micro-bounce jitter.
6. **Signed-Volume Pneumatic Soft Bodies (`PressureVolume3DComponent`)**:
   Enforces closed-mesh signed volume $V = \frac{1}{6}\sum (p_0 \times p_1)\cdot p_2 = V_0 \cdot \text{PressureRatio}$ via XPBD compliance.

---

## 6. 3D Joint Formulation (`src/physics3d/JointSolver3D.h`)
- **Ball-and-Socket Joint**: Constrains anchor point coincidence $C(x) = (x_A + R_A r_A) - (x_B + R_B r_B) = 0$ (3 DOFs).
- **Hinge Joint**: Ball-and-socket anchor constraint + aligns rotation axes $n_A \times n_B = 0$.
- **Slider (Prismatic) Joint**: Constrains 2 transverse translational DOFs and 3 rotational DOFs, allowing pure linear movement along the slide axis.
- **Distance Joint**: Constrains Euclidean separation $\|p_A - p_B\| = L_0$.
- **Weld Joint**: Full 6-DOF lock between rigid bodies.

> Note: `EnableLimits` and `EnableMotor` fields are declared on `Joint3DComponent` (`src/physics3d/Joints3D.h`), but are not yet enforced in `src/physics3d/JointSolver3D.cpp`.

---

## 7. Flat C ABI Specification (`include/velox/Velox3DAPI.h`)

The header uses `extern "C"` linkage with `Velox::EntityID` (include from C++). Full signature list is also in [docs/api_reference.md](api_reference.md).

```cpp
// World Lifecycle
VeloxWorld3D* Velox3D_CreateWorld();
void Velox3D_DestroyWorld(VeloxWorld3D* world);
void Velox3D_Step(VeloxWorld3D* world, float dt);
void Velox3D_SetGravity(VeloxWorld3D* world, float gx, float gy, float gz);
void Velox3D_SetSubSteps(VeloxWorld3D* world, int subSteps);

// Entity Lifecycle
Velox::EntityID Velox3D_CreateEntity(VeloxWorld3D* world);
void Velox3D_DestroyEntity(VeloxWorld3D* world, Velox::EntityID entity);

// Transforms & Motion
void Velox3D_AddTransform(VeloxWorld3D* world, Velox::EntityID entity, float x, float y, float z, float qw, float qx, float qy, float qz);
void Velox3D_GetTransform(VeloxWorld3D* world, Velox::EntityID entity, float* x, float* y, float* z, float* qw, float* qx, float* qy, float* qz);
void Velox3D_SetPosition(VeloxWorld3D* world, Velox::EntityID entity, float x, float y, float z);
void Velox3D_SetOrientation(VeloxWorld3D* world, Velox::EntityID entity, float qw, float qx, float qy, float qz);
void Velox3D_AddMovement(VeloxWorld3D* world, Velox::EntityID entity);
void Velox3D_SetVelocity(VeloxWorld3D* world, Velox::EntityID entity, float vx, float vy, float vz);
void Velox3D_GetVelocity(VeloxWorld3D* world, Velox::EntityID entity, float* vx, float* vy, float* vz);
void Velox3D_SetAngularVelocity(VeloxWorld3D* world, Velox::EntityID entity, float wx, float wy, float wz);
void Velox3D_GetAngularVelocity(VeloxWorld3D* world, Velox::EntityID entity, float* wx, float* wy, float* wz);
void Velox3D_ApplyForce(VeloxWorld3D* world, Velox::EntityID entity, float fx, float fy, float fz);
void Velox3D_ApplyTorque(VeloxWorld3D* world, Velox::EntityID entity, float tx, float ty, float tz);
void Velox3D_SetDamping(VeloxWorld3D* world, Velox::EntityID entity, float linearDamping, float angularDamping);

// Rigid Body, Materials & Colliders
void Velox3D_AddRigidBody(VeloxWorld3D* world, Velox::EntityID entity, float mass, bool isStatic);
void Velox3D_AddPhysicalMaterial(VeloxWorld3D* world, Velox::EntityID entity, float staticFriction, float dynamicFriction, float restitution);
void Velox3D_AddSphereCollider(VeloxWorld3D* world, Velox::EntityID entity, float radius);
void Velox3D_AddBoxCollider(VeloxWorld3D* world, Velox::EntityID entity, float halfX, float halfY, float halfZ);
void Velox3D_AddCapsuleCollider(VeloxWorld3D* world, Velox::EntityID entity, float radius, float halfHeight);
void Velox3D_AddPlaneCollider(VeloxWorld3D* world, Velox::EntityID entity, float nx, float ny, float nz, float distance);
void Velox3D_SetCollisionGroup(VeloxWorld3D* world, Velox::EntityID entity, int groupId);

// Joints & Soft-Body Constraints
Velox::EntityID Velox3D_AddDistanceJoint(VeloxWorld3D* world, Velox::EntityID bodyA, Velox::EntityID bodyB, float targetDist, float compliance);
Velox::EntityID Velox3D_AddBallSocketJoint(VeloxWorld3D* world, Velox::EntityID bodyA, Velox::EntityID bodyB, float anchorAx, float anchorAy, float anchorAz, float anchorBx, float anchorBy, float anchorBz);
Velox::EntityID Velox3D_AddHingeJoint(VeloxWorld3D* world, Velox::EntityID bodyA, Velox::EntityID bodyB, float anchorAx, float anchorAy, float anchorAz, float anchorBx, float anchorBy, float anchorBz, float axisAx, float axisAy, float axisAz, float axisBx, float axisBy, float axisBz);
Velox::EntityID Velox3D_AddPressureConstraint(VeloxWorld3D* world, const Velox::EntityID* nodes, int nodeCount, const int* triIndices, int indexCount, float pressureRatio, float compliance);

// Raycasting Queries
bool Velox3D_Raycast(VeloxWorld3D* world, float ox, float oy, float oz, float dx, float dy, float dz, float maxDist, Velox::EntityID* outHitEntity, float* outHitX, float* outHitY, float* outHitZ, float* outNormX, float* outNormY, float* outNormZ, float* outDist);
```
