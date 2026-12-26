# API Reference (2D & 3D)

Velox exposes two flat `extern "C"` API headers under `include/velox/`, linked via the single `Velox::Velox` target:

- **`include/velox/Types.h`** — shared type aliases (`Velox::EntityID`, `Velox::ComponentTypeID`, `Velox::INVALID_ENTITY`, `Velox::Real`) and `VELOX_API` export macro.
- **`include/velox/VeloxAPI.h`** — 2D physics API (`VeloxWorld*`).
- **`include/velox/Velox3DAPI.h`** — 3D physics API (`VeloxWorld3D*`).

> **C++ header note:** Both headers export `extern "C"` symbol linkage, but reference `Velox::EntityID`, so translation units including them must be compiled as C++.

---

## Shared Types (`include/velox/Types.h`)

```cpp
namespace Velox {
    using EntityID        = uint32_t;
    using ComponentTypeID = uint32_t;
    constexpr EntityID INVALID_ENTITY = std::numeric_limits<EntityID>::max();
    using Real            = float;
}
```

---

## 2D API (`include/velox/VeloxAPI.h`)

### World Management

```cpp
typedef struct VeloxWorld VeloxWorld;

VeloxWorld* Velox_CreateWorld();
void        Velox_DestroyWorld(VeloxWorld* world);
void        Velox_Step(VeloxWorld* world, float dt);
void        Velox_SetGravity(VeloxWorld* world, float gx, float gy);
```

### Entity Lifecycle

```cpp
Velox::EntityID Velox_CreateEntity(VeloxWorld* world);
void            Velox_DestroyEntity(VeloxWorld* world, Velox::EntityID entity);
```

### Components

```cpp
void Velox_AddTransform(VeloxWorld* world, Velox::EntityID entity, float x, float y, float rotation);
void Velox_AddRigidBody(VeloxWorld* world, Velox::EntityID entity, float mass, bool isStatic);
void Velox_AddMovement(VeloxWorld* world, Velox::EntityID entity);
void Velox_AddRotation(VeloxWorld* world, Velox::EntityID entity, float speed, int direction, int mode);
void Velox_AddOscillation(VeloxWorld* world, Velox::EntityID entity, float axisX, float axisY, float amplitude, float frequency);
void Velox_AddProjectile(VeloxWorld* world, Velox::EntityID entity, bool faceVelocity, float speed, float maxSpeed, float bounceFactor);
void Velox_AddPhysicalMaterial(VeloxWorld* world, Velox::EntityID entity, float staticFriction, float dynamicFriction, float restitution);
void Velox_AddForceField(VeloxWorld* world, Velox::EntityID entityID, int type, float strength, float radius);
```

### Colliders & Filtering

```cpp
void Velox_AddCircleCollider(VeloxWorld* world, Velox::EntityID entityID, float radius);
void Velox_AddBoxCollider(VeloxWorld* world, Velox::EntityID entityID, float width, float height);
void Velox_AddPolygonCollider(VeloxWorld* world, Velox::EntityID entityID, float* verticesX, float* verticesY, int vertexCount);
void Velox_AddChainCollider(VeloxWorld* world, Velox::EntityID entityID, float* pointsX, float* pointsY, int pointCount);
void Velox_SetColliderSensor(VeloxWorld* world, Velox::EntityID entity, bool isSensor);
void Velox_SetColliderGroupId(VeloxWorld* world, Velox::EntityID entity, int groupId);
```

### Setters

```cpp
void Velox_SetPosition(VeloxWorld* world, Velox::EntityID entity, float x, float y);
void Velox_SetTransform(VeloxWorld* world, Velox::EntityID entity, float x, float y, float rotation);
void Velox_SetVelocity(VeloxWorld* world, Velox::EntityID entity, float x, float y);
void Velox_SetAngularVelocity(VeloxWorld* world, Velox::EntityID entity, float angularVelocity);
void Velox_SetDamping(VeloxWorld* world, Velox::EntityID entity, float linear, float angular);
void Velox_SetFixedRotation(VeloxWorld* world, Velox::EntityID entity, bool fixedRotation);
void Velox_WakeBody(VeloxWorld* world, Velox::EntityID entity);
void Velox_WakeTouching(VeloxWorld* world, Velox::EntityID entity);
```

### Getters

```cpp
void Velox_GetPosition(VeloxWorld* world, Velox::EntityID entity, float* x, float* y, float* rotation);
void Velox_GetVelocity(VeloxWorld* world, Velox::EntityID entity, float* vx, float* vy, float* angularVelocity);
bool Velox_IsSleeping(VeloxWorld* world, Velox::EntityID entity);
bool Velox_IsStatic(VeloxWorld* world, Velox::EntityID entity);
```

### Joints & Motors

```cpp
void Velox_AddDistanceJoint(
    VeloxWorld* world,
    Velox::EntityID entityA, Velox::EntityID entityB,
    float anchorAX, float anchorAY,
    float anchorBX, float anchorBY,
    float targetDistance, float compliance
);

void Velox_AddRevoluteJoint(
    VeloxWorld* world,
    Velox::EntityID entityA, Velox::EntityID entityB,
    float anchorAX, float anchorAY,
    float anchorBX, float anchorBY,
    float compliance,
    bool limitsEnabled, float lowerAngle, float upperAngle,
    bool enableMotor, float motorSpeed, float maxMotorTorque
);

void Velox_AddPrismaticJoint(
    VeloxWorld* world,
    Velox::EntityID entityA, Velox::EntityID entityB,
    float anchorAX, float anchorAY,
    float anchorBX, float anchorBY,
    float axisAX, float axisAY,
    float compliance,
    bool limitsEnabled, float minTranslation, float maxTranslation,
    bool enableMotor, float motorSpeed, float maxMotorForce
);

void Velox_AddGearJoint(
    VeloxWorld* world,
    Velox::EntityID entityA, Velox::EntityID entityB,
    float gearRatio, float compliance
);

void Velox_AddPulleyJoint(
    VeloxWorld* world,
    Velox::EntityID entityA, Velox::EntityID entityB,
    float groundAX, float groundAY,
    float groundBX, float groundBY,
    float anchorAX, float anchorAY,
    float anchorBX, float anchorBY,
    float ratio, float totalLength, float compliance
);

void Velox_SetJointMotor(VeloxWorld* world, Velox::EntityID jointEntity, bool enableMotor, float targetSpeed, float maxTorque);
```

### Raycasting

```cpp
bool Velox_Raycast(
    VeloxWorld* world,
    float startX, float startY,
    float dirX, float dirY,
    float maxDistance,
    float* hitX, float* hitY,
    float* normalX, float* normalY,
    float* fraction,
    Velox::EntityID* hitEntity
);
```

Any output pointer may be `nullptr`. `fraction` is normalized to `[0, 1]` over `maxDistance`.

### Soft Bodies

```cpp
Velox::EntityID Velox_CreateSoftBodyBlob(
    VeloxWorld* world,
    float cx, float cy, float radius,
    int nodeCount, float compliance, float jointCompliance, float nodeRadius
);

Velox::EntityID Velox_CreateSoftBodyShapeMatched(
    VeloxWorld* world,
    float cx, float cy,
    float* verticesX, float* verticesY, int vertexCount,
    float stiffness, float nodeRadius
);

int             Velox_GetSoftBodyNodeCount(VeloxWorld* world, Velox::EntityID softBodyEntity);
Velox::EntityID Velox_GetSoftBodyNode(VeloxWorld* world, Velox::EntityID softBodyEntity, int nodeIndex);
```

### Collision & Sensor Event Callbacks

```cpp
typedef void (*VeloxCollisionCallback)(Velox::EntityID entityA, Velox::EntityID entityB, float normalX, float normalY, void* userData);
typedef void (*VeloxSensorCallback)(Velox::EntityID sensorEntity, Velox::EntityID otherEntity, bool isEntering, void* userData);

void Velox_SetCollisionBeginCallback(VeloxWorld* world, VeloxCollisionCallback callback, void* userData);
void Velox_SetCollisionEndCallback(VeloxWorld* world, VeloxCollisionCallback callback, void* userData);
void Velox_SetSensorCallback(VeloxWorld* world, VeloxSensorCallback callback, void* userData);
```

---

## 3D API (`include/velox/Velox3DAPI.h`)

### World Management

```cpp
typedef struct VeloxWorld3D VeloxWorld3D;

VeloxWorld3D* Velox3D_CreateWorld();
void          Velox3D_DestroyWorld(VeloxWorld3D* world);
void          Velox3D_Step(VeloxWorld3D* world, float dt);
void          Velox3D_SetGravity(VeloxWorld3D* world, float gx, float gy, float gz);
void          Velox3D_SetSubSteps(VeloxWorld3D* world, int subSteps);
```

### Entity Lifecycle

```cpp
Velox::EntityID Velox3D_CreateEntity(VeloxWorld3D* world);
void            Velox3D_DestroyEntity(VeloxWorld3D* world, Velox::EntityID entity);
```

### Transforms & Motion

Quaternion parameter order is `(qw, qx, qy, qz)`.

```cpp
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
```

### Rigid Bodies, Materials & Colliders

```cpp
void Velox3D_AddRigidBody(VeloxWorld3D* world, Velox::EntityID entity, float mass, bool isStatic);
void Velox3D_AddPhysicalMaterial(VeloxWorld3D* world, Velox::EntityID entity, float staticFriction, float dynamicFriction, float restitution);

void Velox3D_AddSphereCollider(VeloxWorld3D* world, Velox::EntityID entity, float radius);
void Velox3D_AddBoxCollider(VeloxWorld3D* world, Velox::EntityID entity, float halfX, float halfY, float halfZ);
void Velox3D_AddCapsuleCollider(VeloxWorld3D* world, Velox::EntityID entity, float radius, float halfHeight);
void Velox3D_AddPlaneCollider(VeloxWorld3D* world, Velox::EntityID entity, float nx, float ny, float nz, float distance);
void Velox3D_SetCollisionGroup(VeloxWorld3D* world, Velox::EntityID entity, int groupId);
```

### Joints & Soft-Body Constraints

```cpp
Velox::EntityID Velox3D_AddDistanceJoint(
    VeloxWorld3D* world,
    Velox::EntityID bodyA, Velox::EntityID bodyB,
    float targetDist, float compliance
);

Velox::EntityID Velox3D_AddBallSocketJoint(
    VeloxWorld3D* world,
    Velox::EntityID bodyA, Velox::EntityID bodyB,
    float anchorAx, float anchorAy, float anchorAz,
    float anchorBx, float anchorBy, float anchorBz
);

Velox::EntityID Velox3D_AddHingeJoint(
    VeloxWorld3D* world,
    Velox::EntityID bodyA, Velox::EntityID bodyB,
    float anchorAx, float anchorAy, float anchorAz,
    float anchorBx, float anchorBy, float anchorBz,
    float axisAx, float axisAy, float axisAz,
    float axisBx, float axisBy, float axisBz
);

Velox::EntityID Velox3D_AddPressureConstraint(
    VeloxWorld3D* world,
    const Velox::EntityID* nodes, int nodeCount,
    const int* triIndices, int indexCount,
    float pressureRatio, float compliance
);
```

### Raycasting

```cpp
bool Velox3D_Raycast(
    VeloxWorld3D* world,
    float ox, float oy, float oz,
    float dx, float dy, float dz,
    float maxDist,
    Velox::EntityID* outHitEntity,
    float* outHitX, float* outHitY, float* outHitZ,
    float* outNormX, float* outNormY, float* outNormZ,
    float* outDist
);
```
