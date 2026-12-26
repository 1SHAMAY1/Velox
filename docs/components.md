# Component Reference (2D & 3D)

Velox uses Plain-Old-Data (POD) component structs with no virtual dispatch or inheritance overhead.

- **2D components:** `src/physics/Components.h`
- **Extensible behavior interface:** `src/physics/PhysicsBehavior.h`
- **3D components:** `src/physics3d/Components3D.h`
- **3D joint component:** `src/physics3d/Joints3D.h`

---

## 2D Core Components (`src/physics/Components.h`)

| Component | Fields | Description |
| :--- | :--- | :--- |
| **`TransformComponent`** | `Position` (`Vec2`)<br>`Rotation` (`Real`, rad)<br>`Scale` (`Vec2`, default `{1, 1}`) | World-space 2D transform and orientation. |
| **`MovementComponent`** | `Velocity`, `AngularVelocity`<br>`Force`, `Torque`<br>`LinearDamping`, `AngularDamping`<br>`PrevPosition`, `PrevRotation`<br>`PrevVelocity`, `PrevAngularVelocity` | Dynamic linear/angular motion state, accumulated forces, and per-substep XPBD / restitution snapshots. |
| **`RigidBodyComponent`** | `Mass`, `InverseMass`<br>`Inertia`, `InverseInertia`<br>`IsStatic`, `FixedRotation`<br>`IsSleeping`, `SleepTimer`, `AllowSleep` | Mass and rotational inertia properties. `InverseMass == 0` / `IsStatic = true` marks an immovable body; `FixedRotation` locks rotation. |
| **`PhysicalMaterialComponent`** | `StaticFriction` (default `0.5f`)<br>`DynamicFriction` (default `0.3f`)<br>`Restitution` (default `0.5f`) | Surface friction and restitution coefficients (`0` = inelastic, `1` = elastic). |
| **`ColliderComponent`** | `Type` (`Circle`, `Box`, `Polygon`, `Chain`)<br>`CenterOffset` (`Vec2`)<br>`IsSensor` (`bool`, default `false`)<br>`GroupId` (`int`, default `-1`)<br>`Data.BoxHalfExtents`, `Data.Radius`<br>`Vertices` (`std::vector<Vec2>`) | Collision shape data. `GroupId >= 0` ignores collisions between entities sharing the same group. `Vertices` stores local-space CCW hull points for `Polygon` or polyline points for `Chain`. |

---

## 2D Constraints & Soft Bodies (`src/physics/Components.h`)

| Component | Fields | Description |
| :--- | :--- | :--- |
| **`JointComponent`** | `EntityA`, `EntityB`<br>`LocalAnchorA`, `LocalAnchorB`<br>`TargetDistance`, `Compliance`, `Damping`, `IsActive`<br>`HasMotor`, `EnableMotor`, `MotorSpeed`, `MaxMotorTorque`, `MotorAngle` | XPBD distance joint (`Compliance = 0` is rigid; `> 0` is spring-like) with optional angular motor. |
| **`RevoluteJointComponent`** | `EntityA`, `EntityB`<br>`LocalAnchorA`, `LocalAnchorB`<br>`Compliance`, `IsActive`<br>`LimitsEnabled`, `LowerAngle`, `UpperAngle`<br>`EnableMotor`, `MotorSpeed`, `MaxMotorTorque` | Hinge joint with optional angular limits (radians) and motor drive. |
| **`PrismaticJointComponent`** | `EntityA`, `EntityB`<br>`LocalAnchorA`, `LocalAnchorB`, `LocalAxisA`<br>`Compliance`, `IsActive`<br>`LimitsEnabled`, `MinTranslation`, `MaxTranslation`<br>`EnableMotor`, `MotorSpeed`, `MaxMotorForce` | Slider joint constraining motion along `LocalAxisA` with optional linear limits and motor drive. |
| **`GearJointComponent`** | `EntityA`, `EntityB`<br>`GearRatio`, `Compliance`, `IsActive` | Couples rotational motion between two entities by `GearRatio`. |
| **`PulleyJointComponent`** | `EntityA`, `EntityB`<br>`GroundAnchorA`, `GroundAnchorB`<br>`LocalAnchorA`, `LocalAnchorB`<br>`Ratio`, `TotalLength`, `Compliance`, `IsActive` | Rope passing through two fixed ground anchors with ratio coupling. |
| **`SoftBodyComponent`** | `Type` (`Blob`, `ShapeMatched`)<br>`Nodes` (`std::vector<EntityID>`)<br>`TargetArea`, `AreaCompliance`<br>`RestPositions` (`std::vector<Vec2>`), `Stiffness` | Deformable body supporting area-preserving blobs and elastic shape-matched meshes. |

---

## 2D Gameplay Components & Behavior Interface

| Type | Source | Fields / Hooks | Description |
| :--- | :--- | :--- | :--- |
| **`ForceFieldComponent`** | `Components.h` | `Type` (`Inward`, `Outward`, `Clockwise`, `AntiClockwise`), `Strength`, `Radius` | Applies radial or vortex forces to dynamic bodies within `Radius`. |
| **`RotationComponent`** | `Components.h` | `Speed`, `Direction` (`Clockwise`, `AntiClockwise`) | Constant angular rotation for motors and spinning platforms. |
| **`OscillationComponent`** | `Components.h` | `Axis`, `Amplitude`, `Frequency`, `TimeAccumulator`, `CenterPosition` | Sinusoidal platform oscillation around `CenterPosition`. |
| **`ProjectileComponent`** | `Components.h` | `FaceVelocity`, `Speed`, `MaxSpeed`, `BounceFactor` | Aligns body rotation with velocity and caps speed. |
| **`IPhysicsBehavior`** | `PhysicsBehavior.h` | `OnPreStep`, `OnApplyForces`, `OnSolveConstraints`, `OnPostStep` | Virtual interface (not a POD component) registered via `PhysicsBehaviorRegistry` / `VELOX_REGISTER_PHYSICS_BEHAVIOR`. |

---

## 3D Core Components (`src/physics3d/Components3D.h`)

| Component | Fields | Description |
| :--- | :--- | :--- |
| **`Transform3DComponent`** | `Position` (`Vec3`)<br>`Orientation` (`Quat`, `(w, x, y, z)`)<br>`Scale` (`Vec3`, default `(1, 1, 1)`) | World-space 3D position, unit quaternion orientation, and scale. |
| **`Movement3DComponent`** | `Velocity`, `AngularVelocity`, `Force`, `Torque`<br>`LinearDamping`, `AngularDamping` (default `0.05f`)<br>`PrevPosition`, `PrevOrientation`<br>`PrevVelocity`, `PrevAngularVelocity`<br>`PredictedPosition`, `PredictedOrientation` | Dynamic 3D motion state and XPBD sub-step snapshots (including cancellation-free velocity derivation pose). |
| **`RigidBody3DComponent`** | `Mass`, `InverseMass`<br>`LocalInertia`, `LocalInertiaInv`, `WorldInertiaInv` (`Mat3`)<br>`IsStatic`, `FixedRotation`, `GravityScale`<br>`IsSleeping`, `SleepTimer`, `AllowSleep` | 3D mass and inertia tensor state with `SetMass(mass, localInertia)` helper. |
| **`PhysicalMaterial3DComponent`** | `StaticFriction` (`0.5f`), `DynamicFriction` (`0.3f`)<br>`Restitution` (`0.3f`), `RollingFriction` (`0.01f`) | 3D surface friction and restitution traits. |
| **`Collider3DComponent`** | `Type` (`Sphere`, `Box`, `Capsule`, `Cylinder`, `Plane`, `ConvexMesh`)<br>`CenterOffset`, `OrientationOffset`, `IsSensor`, `GroupId`<br>`Data.{BoxHalfExtents, Radius, HalfHeight, PlaneNormal, PlaneDistance}`<br>`Vertices` (`std::vector<Vec3>`), `CachedAABB` | 3D collision shape and cached broadphase fat AABB (`Capsule`/`Cylinder` aligned along Y axis). |
| **`PressureVolume3DComponent`** | `Nodes` (`std::vector<uint32_t>`), `TriIndices` (`std::vector<int>`)<br>`RestVolume`, `PressureRatio`, `Compliance`, `Lambda` | Pneumatic signed-volume soft-body constraint for closed triangle meshes. |
| **`ForceField3DComponent`** | `Type` (`Inward`, `Outward`, `Vortex`), `Axis`, `Strength`, `Radius` | 3D radial attractor/repulsor or axial vortex field. |

---

## 3D Joint Component (`src/physics3d/Joints3D.h`)

| Component | Fields | Description |
| :--- | :--- | :--- |
| **`Joint3DComponent`** | `Type` (`BallAndSocket`, `Hinge`, `Slider`, `Distance`, `Weld`)<br>`BodyA`, `BodyB` (`uint32_t`)<br>`LocalAnchorA`, `LocalAnchorB` (`Vec3`)<br>`LocalAxisA`, `LocalAxisB` (`Vec3`)<br>`TargetDistance`, `Compliance`<br>`EnableLimits`, `LowerLimit`, `UpperLimit`<br>`EnableMotor`, `MotorSpeed`, `MaxMotorForce`<br>`LambdaPos`, `LambdaRot` | Unified 3D XPBD constraint component solved by `JointSolver3D`. *(Note: `EnableLimits` and `EnableMotor` fields are declared here but are not yet enforced in `src/physics3d/JointSolver3D.cpp`.)* |
