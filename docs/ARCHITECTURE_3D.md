# ⚡ Velox 3D Architecture & Technical Specification

## 1. Overview
**Velox 3D** extends the high-performance 2D data-oriented XPBD architecture of Velox into full 3-dimensional spatial dynamics. Built from first principles in modern C++17, Velox 3D uses SSE/AVX vectorized math primitives, exact 3D solid rotational inertia tensors, a self-balancing Dynamic AABB Tree broadphase, multi-point SAT face clipping manifolds with GJK/EPA fallback, and a sub-stepped XPBD position-orientation solver with gyroscopic torque and Coulomb friction cones.

---

## 2. Mathematical Foundation & SIMD Layout

### 2.1 SIMD Vector Primitives (`Vec3`, `Mat3`, `Quat`)
- **`Vec3` (`src/math/Vec3.h`)**:
  - Aligned to 16-byte boundaries with `__m128` registers when SIMD is enabled.
  - Implements SIMD dot product, cross product, projection, reflection, and component-wise min/max without branching.
- **`Mat3` (`src/math/Mat3.h`)**:
  - 3x3 column-major matrix representation for rotational transformations and spatial inertia tensors.
  - Includes closed-form analytical solid rotational inertia tensor calculations:
    - **Solid Box** of half-extents $(e_x, e_y, e_z)$ and mass $m$:
      $$I_{xx} = \frac{1}{12} m ( (2e_y)^2 + (2e_z)^2 ), \quad I_{yy} = \frac{1}{12} m ( (2e_x)^2 + (2e_z)^2 ), \quad I_{zz} = \frac{1}{12} m ( (2e_x)^2 + (2e_y)^2 )$$
    - **Solid Sphere** of radius $r$ and mass $m$:
      $$I_{xx} = I_{yy} = I_{zz} = \frac{2}{5} m r^2$$
    - **Solid Capsule & Cylinder** around the vertical Y-axis.
  - Dynamic World Inverse Inertia Transform:
    $$I_{\text{world}}^{-1} = R \, I_{\text{body}}^{-1} \, R^T$$
    where $R = \text{Mat3}(q)$ is the rotation matrix derived from the body orientation quaternion $q$.
- **`Quat` (`src/math/Quat.h`)**:
  - Unit quaternion representing spatial 3D orientation: $q = (x, y, z, w)$.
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
- Flat `PodVector` node pool eliminating memory fragmentation.
- Surface Area Heuristic (SAH) metric for optimal tree balancing:
  $$\text{Cost} = \text{SA}(A \cup B) + \text{SA}(A) + \text{SA}(B)$$
- Fat AABB predictive margins to prevent broadphase rebuild thrashing on small displacements.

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

### 5.1 XPBD Contact Resolution
For each sub-step $\Delta t = \Delta t_{\text{frame}} / N_{\text{substeps}}$:
1. **Predict State**:
   $$x^* = x + v \, \Delta t + \frac{1}{2} g \, \Delta t^2$$
   $$q^* = \text{Normalize}\left(q + \frac{\Delta t}{2} \omega \otimes q\right)$$
2. **Solve Position & Manifold Constraints**:
   For contact separation constraint $C(x_A, x_B) = (p_B - p_A) \cdot n \ge 0$:
   $$\Delta \lambda_n = \frac{-C(x_A, x_B) - \tilde{\alpha} \lambda_n}{w_A + w_B + (r_A \times n)^T I_A^{-1} (r_A \times n) + (r_B \times n)^T I_B^{-1} (r_B \times n) + \tilde{\alpha}}$$
   where $\tilde{\alpha} = \frac{\alpha}{\Delta t^2}$ is compliance.
3. **Solve Coulomb Friction Cone**:
   $$\Delta x_t = (p_B - p_A) - ((p_B - p_A) \cdot n) n$$
   $$|\Delta \lambda_t| \le \mu_s \, \lambda_n$$
4. **Update Velocities & Restitution**:
   $$v = \frac{x^* - x_{prev}}{\Delta t}, \quad \omega = \text{QuatToAngularVel}(q_{prev}, q^*, \Delta t)$$
   Restitution impulse gated by velocity threshold to eliminate infinite micro-bouncing.

---

## 6. 3D Joint Formulation (`src/physics3d/JointSolver3D.h`)
- **Ball-and-Socket Joint**: Constrains anchor point coincidence $C(x) = (x_A + R_A r_A) - (x_B + R_B r_B) = 0$ (3 DOFs).
- **Hinge Joint**: Ball-and-socket anchor constraint + aligns rotation axes $n_A \times n_B = 0$ with configurable angular limits.
- **Slider (Prismatic) Joint**: Constrains 2 transverse translational DOFs and 3 rotational DOFs, allowing pure linear movement along the slide axis.
- **Distance Joint**: Constrains Euclidean separation $\|p_A - p_B\| = L_0$.
- **Weld Joint**: Full 6-DOF lock between rigid bodies.

---

## 7. Flat C API Specification (`include/velox/Velox3DAPI.h`)

```c
// World Lifecycle
VeloxWorld3D* Velox3D_CreateWorld();
void Velox3D_DestroyWorld(VeloxWorld3D* world);
void Velox3D_SetGravity(VeloxWorld3D* world, float gx, float gy, float gz);
void Velox3D_Step(VeloxWorld3D* world, float dt);

// Entity Creation & Components
VeloxEntityID Velox3D_CreateEntity(VeloxWorld3D* world);
void Velox3D_DestroyEntity(VeloxWorld3D* world, VeloxEntityID entity);
void Velox3D_AddTransform(VeloxWorld3D* world, VeloxEntityID entity, float x, float y, float z, float qx, float qy, float qz, float qw);
void Velox3D_GetTransform(VeloxWorld3D* world, VeloxEntityID entity, float* x, float* y, float* z, float* qx, float* qy, float* qz, float* qw);
void Velox3D_AddRigidBody(VeloxWorld3D* world, VeloxEntityID entity, float mass, bool isStatic);
void Velox3D_AddBoxCollider(VeloxWorld3D* world, VeloxEntityID entity, float hx, float hy, float hz);
void Velox3D_AddSphereCollider(VeloxWorld3D* world, VeloxEntityID entity, float radius);
void Velox3D_AddCapsuleCollider(VeloxWorld3D* world, VeloxEntityID entity, float radius, float halfHeight);

// Joints & Constraints
void Velox3D_AddBallSocketJoint(VeloxWorld3D* world, VeloxEntityID entityA, VeloxEntityID entityB, float ax, float ay, float az, float bx, float by, float bz);
void Velox3D_AddHingeJoint(VeloxWorld3D* world, VeloxEntityID entityA, VeloxEntityID entityB, float ax, float ay, float az, float bx, float by, float bz, float axisX, float axisY, float axisZ);

// Raycasting Queries
bool Velox3D_Raycast(VeloxWorld3D* world, float ox, float oy, float oz, float dx, float dy, float dz, float maxDist, VeloxEntityID* outEntity, float* outHitX, float* outHitY, float* outHitZ, float* outNormX, float* outNormY, float* outNormZ, float* outDist);
```
