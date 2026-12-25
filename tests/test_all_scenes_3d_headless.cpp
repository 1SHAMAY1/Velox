#include <velox/Velox3DAPI.h>
#include "TestCheck.h"
#include "core/VelcoxECS.h"
#include "physics3d/PhysicsSystem3D.h"
#include "physics3d/Joints3D.h"
#include <iostream>
#include <vector>
#include <string>
#include <cmath>
#include <iomanip>
#include <algorithm>
#include <chrono>

struct VeloxWorld3D {
    Velox::EntityManager entityManager;
    Velox::PhysicsSystem3D physicsSystem;
};

struct EntityMeta {
    Velox::EntityID id;
    std::string tag;
    int type; // 0=sphere, 1=box
    float sx, sy, sz;
    bool isStatic;
};

struct JointMeta {
    Velox::EntityID jointEntity;
    std::string tag;
};

struct SceneContext {
    VeloxWorld3D* world = nullptr;
    std::vector<EntityMeta> entities;
    std::vector<JointMeta> joints;
    std::vector<Velox::EntityID> jellyNodes;
    std::vector<Velox::EntityID> balloonNodes;
    std::vector<int> balloonTris;
    float balloonInitialVol = 0.0f;
    std::vector<Velox::EntityID> clothNodes;
    Velox::EntityID heavyBall = Velox::INVALID_ENTITY;
    std::vector<Velox::EntityID> dominos;
    std::vector<Velox::EntityID> boats;
    std::vector<Velox::EntityID> buoySpheres;
    Velox::EntityID wreckingBall = Velox::INVALID_ENTITY;
    std::vector<Velox::EntityID> towerCubes;
    bool isBuoyancy = false;
};

static bool IsBad(float v) { return std::isnan(v) || std::isinf(v); }

static float Dist3(float ax, float ay, float az, float bx, float by, float bz) {
    float dx = bx - ax, dy = by - ay, dz = bz - az;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

static float ComputeSignedVolume(VeloxWorld3D* w, const std::vector<Velox::EntityID>& nodes, const std::vector<int>& tris) {
    size_t n = nodes.size();
    std::vector<Velox::Vec3> pts(n);
    Velox::Vec3 c = Velox::Vec3::Zero();
    for (size_t i = 0; i < n; ++i) {
        float x, y, z, qw, qx, qy, qz;
        Velox3D_GetTransform(w, nodes[i], &x, &y, &z, &qw, &qx, &qy, &qz);
        pts[i] = Velox::Vec3(x, y, z);
        c += pts[i];
    }
    c = c / (float)n;
    for (size_t i = 0; i < n; ++i) pts[i] -= c;
    float vol = 0.0f;
    for (size_t t = 0; t + 2 < tris.size(); t += 3) {
        vol += pts[tris[t]].Cross(pts[tris[t + 1]]).Dot(pts[tris[t + 2]]) / 6.0f;
    }
    return std::abs(vol);
}

static void Setup1_Pyramid(SceneContext& ctx) {
    auto* w = ctx.world;
    Velox3D_SetGravity(w, 0.0f, -9.81f, 0.0f);
    auto ground = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ground, 0.0f, -0.5f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, ground, 0.0f, true);
    Velox3D_AddBoxCollider(w, ground, 20.0f, 0.5f, 20.0f);
    Velox3D_AddPhysicalMaterial(w, ground, 0.7f, 0.5f, 0.0f);
    ctx.entities.push_back({ground, "ground", 1, 20.0f, 0.5f, 20.0f, true});

    int baseSize = 7;
    float boxSize = 0.5f, spacing = 1.05f;
    for (int y = 0; y < baseSize; ++y) {
        int count = baseSize - y;
        float startX = -((count - 1) * spacing) * 0.5f;
        float startZ = -((count - 1) * spacing) * 0.5f;
        float posY = 0.501f + y * 1.002f;
        for (int x = 0; x < count; ++x) {
            for (int z = 0; z < count; ++z) {
                auto cube = Velox3D_CreateEntity(w);
                Velox3D_AddTransform(w, cube, startX + x * spacing, posY, startZ + z * spacing, 1, 0, 0, 0);
                Velox3D_AddMovement(w, cube);
                Velox3D_AddRigidBody(w, cube, 1.0f, false);
                Velox3D_AddBoxCollider(w, cube, boxSize, boxSize, boxSize);
                Velox3D_AddPhysicalMaterial(w, cube, 0.6f, 0.4f, 0.0f);
                ctx.entities.push_back({cube, "cube", 1, boxSize, boxSize, boxSize, false});
            }
        }
    }
}

static void Setup2_Spheres(SceneContext& ctx) {
    auto* w = ctx.world;
    Velox3D_SetGravity(w, 0.0f, -9.81f, 0.0f);
    auto ground = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ground, 0.0f, -0.5f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, ground, 0.0f, true);
    Velox3D_AddBoxCollider(w, ground, 20.0f, 0.5f, 20.0f);
    Velox3D_AddPhysicalMaterial(w, ground, 0.5f, 0.2f, 0.7f);
    ctx.entities.push_back({ground, "ground", 1, 20.0f, 0.5f, 20.0f, true});

    float wallH = 16.0f, wallThick = 0.5f, wallDist = 12.0f;
    struct Wall3D { float x, z, wx, wz; };
    Wall3D walls[] = {
        { 0.0f,  wallDist, wallDist + wallThick, wallThick },
        { 0.0f, -wallDist, wallDist + wallThick, wallThick },
        {  wallDist, 0.0f, wallThick, wallDist + wallThick },
        { -wallDist, 0.0f, wallThick, wallDist + wallThick }
    };
    for (int i = 0; i < 4; ++i) {
        auto wall = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, wall, walls[i].x, wallH * 0.5f, walls[i].z, 1, 0, 0, 0);
        Velox3D_AddRigidBody(w, wall, 0.0f, true);
        Velox3D_AddBoxCollider(w, wall, walls[i].wx, wallH * 0.5f, walls[i].wz);
        Velox3D_AddPhysicalMaterial(w, wall, 0.5f, 0.2f, 0.8f);
        ctx.entities.push_back({wall, "wall", 1, walls[i].wx, wallH * 0.5f, walls[i].wz, true});
    }

    for (int i = 0; i < 120; ++i) {
        float r = 0.4f + (float)(i % 4) * 0.15f;
        float px = -7.0f + (float)(i % 10) * 1.5f;
        float pz = -7.0f + (float)((i / 10) % 10) * 1.5f;
        float py = 3.0f + (float)(i / 20) * 2.0f;
        auto sphere = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, sphere, px, py, pz, 1, 0, 0, 0);
        Velox3D_AddMovement(w, sphere);
        Velox3D_AddRigidBody(w, sphere, 1.0f, false);
        Velox3D_AddSphereCollider(w, sphere, r);
        Velox3D_AddPhysicalMaterial(w, sphere, 0.3f, 0.1f, 0.85f);
        Velox3D_SetVelocity(w, sphere, (float)((i % 5) - 2) * 3.0f, 0.0f, (float)(((i / 3) % 5) - 2) * 3.0f);
        ctx.entities.push_back({sphere, "sphere", 0, r, 0, 0, false});
    }
}

static void Setup3_Ragdoll(SceneContext& ctx) {
    auto* w = ctx.world;
    Velox3D_SetGravity(w, 0.0f, -9.81f, 0.0f);
    auto ground = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ground, 0.0f, -0.5f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, ground, 0.0f, true);
    Velox3D_AddBoxCollider(w, ground, 20.0f, 0.5f, 20.0f);
    Velox3D_AddPhysicalMaterial(w, ground, 0.6f, 0.4f, 0.1f);
    ctx.entities.push_back({ground, "ground", 1, 20.0f, 0.5f, 20.0f, true});

    auto anchor = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, anchor, -6.0f, 10.0f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, anchor, 0.0f, true);
    Velox3D_AddBoxCollider(w, anchor, 0.4f, 0.4f, 0.4f);
    Velox3D_SetCollisionGroup(w, anchor, 200);
    ctx.entities.push_back({anchor, "anchor", 1, 0.4f, 0.4f, 0.4f, true});

    Velox::EntityID prev = anchor;
    for (int i = 0; i < 6; ++i) {
        auto link = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, link, -6.0f, 10.0f - (float)(i + 1) * 1.2f, 0.0f, 1, 0, 0, 0);
        Velox3D_AddMovement(w, link);
        Velox3D_AddRigidBody(w, link, 0.5f, false);
        Velox3D_AddSphereCollider(w, link, 0.35f);
        Velox3D_SetCollisionGroup(w, link, 200);
        Velox3D_AddPhysicalMaterial(w, link, 0.4f, 0.2f, 0.3f);
        if (i == 5) Velox3D_SetVelocity(w, link, 3.0f, 0.0f, 0.0f);
        ctx.entities.push_back({link, "chain", 0, 0.35f, 0, 0, false});
        ctx.joints.push_back({Velox3D_AddBallSocketJoint(w, prev, link, 0, -0.6f, 0, 0, 0.6f, 0), "chain_j"});
        prev = link;
    }

    float rx = 2.0f, ry = 7.0f, rz = 0.0f;
    const int ragdollGroup = 201;
    auto makePart = [&](float x, float y, float z, float mass, int type, float sx, float sy, float sz, const char* tag) {
        auto e = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, e, x, y, z, 1, 0, 0, 0);
        Velox3D_AddMovement(w, e);
        Velox3D_AddRigidBody(w, e, mass, false);
        if (type == 0) Velox3D_AddSphereCollider(w, e, sx);
        else Velox3D_AddBoxCollider(w, e, sx, sy, sz);
        Velox3D_SetCollisionGroup(w, e, ragdollGroup);
        Velox3D_AddPhysicalMaterial(w, e, 0.5f, 0.3f, 0.1f);
        ctx.entities.push_back({e, tag, type, sx, sy, sz, false});
        return e;
    };
    auto head  = makePart(rx,         ry + 1.00f, rz, 1.0f, 0, 0.35f, 0, 0, "head");
    auto torso = makePart(rx,         ry,         rz, 3.0f, 1, 0.4f, 0.6f, 0.25f, "torso");
    auto larm  = makePart(rx - 0.75f, ry + 0.30f, rz, 0.6f, 1, 0.3f, 0.15f, 0.15f, "larm");
    auto rarm  = makePart(rx + 0.75f, ry + 0.30f, rz, 0.6f, 1, 0.3f, 0.15f, 0.15f, "rarm");
    auto lleg  = makePart(rx - 0.25f, ry - 1.05f, rz, 0.8f, 1, 0.18f, 0.45f, 0.18f, "lleg");
    auto rleg  = makePart(rx + 0.25f, ry - 1.05f, rz, 0.8f, 1, 0.18f, 0.45f, 0.18f, "rleg");

    ctx.joints.push_back({Velox3D_AddBallSocketJoint(w, torso, head,  0.0f,  0.65f, 0.0f,  0.0f, -0.35f, 0.0f), "neck"});
    ctx.joints.push_back({Velox3D_AddBallSocketJoint(w, torso, larm, -0.45f, 0.30f, 0.0f,  0.30f, 0.0f,  0.0f), "lshoulder"});
    ctx.joints.push_back({Velox3D_AddBallSocketJoint(w, torso, rarm,  0.45f, 0.30f, 0.0f, -0.30f, 0.0f,  0.0f), "rshoulder"});
    ctx.joints.push_back({Velox3D_AddBallSocketJoint(w, torso, lleg, -0.25f,-0.60f, 0.0f,  0.0f,  0.45f, 0.0f), "lhip"});
    ctx.joints.push_back({Velox3D_AddBallSocketJoint(w, torso, rleg,  0.25f,-0.60f, 0.0f,  0.0f,  0.45f, 0.0f), "rhip"});

    for (int p = 0; p < 4; ++p) {
        auto peg = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, peg, 2.0f + ((p % 2 == 0) ? -1.0f : 1.0f), 3.5f - p * 1.0f, 0.0f, 1, 0, 0, 0);
        Velox3D_AddRigidBody(w, peg, 0.0f, true);
        Velox3D_AddSphereCollider(w, peg, 0.4f);
        ctx.entities.push_back({peg, "peg", 0, 0.4f, 0, 0, true});
    }
}

static void Setup4_Raycast(SceneContext& ctx) {
    auto* w = ctx.world;
    Velox3D_SetGravity(w, 0.0f, -9.81f, 0.0f);
    auto ground = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ground, 0.0f, -0.5f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, ground, 0.0f, true);
    Velox3D_AddBoxCollider(w, ground, 20.0f, 0.5f, 20.0f);
    ctx.entities.push_back({ground, "ground", 1, 20.0f, 0.5f, 20.0f, true});

    struct TargetDef { float x, y, z, sx, sy, sz; int type; };
    TargetDef targets[] = {
        { -4.0f, 2.0f, -2.0f, 1.0f, 2.0f, 1.0f, 1 },
        {  0.0f, 1.5f,  0.0f, 1.5f, 1.5f, 1.5f, 1 },
        {  4.0f, 2.5f, -1.0f, 1.2f, 1.2f, 1.2f, 0 },
        { -2.0f, 3.5f,  3.0f, 0.9f, 0.9f, 0.9f, 0 },
        {  3.0f, 1.0f,  4.0f, 1.0f, 1.0f, 1.0f, 1 },
        {  0.0f, 4.0f, -4.0f, 1.3f, 1.3f, 1.3f, 0 }
    };
    for (int i = 0; i < 6; ++i) {
        const auto& t = targets[i];
        auto e = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, e, t.x, t.y, t.z, 1, 0, 0, 0);
        Velox3D_AddRigidBody(w, e, 0.0f, true);
        if (t.type == 0) Velox3D_AddSphereCollider(w, e, t.sx);
        else Velox3D_AddBoxCollider(w, e, t.sx, t.sy, t.sz);
        ctx.entities.push_back({e, "target_" + std::to_string(i), t.type, t.sx, t.sy, t.sz, true});
    }
}

static void Setup5_ChaosDestruction(SceneContext& ctx) {
    auto* w = ctx.world;
    Velox3D_SetGravity(w, 0.0f, -9.81f, 0.0f);
    auto ground = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ground, 0.0f, -0.5f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, ground, 0.0f, true);
    Velox3D_AddBoxCollider(w, ground, 25.0f, 0.5f, 25.0f);
    Velox3D_AddPhysicalMaterial(w, ground, 0.6f, 0.4f, 0.1f);
    ctx.entities.push_back({ground, "ground", 1, 25.0f, 0.5f, 25.0f, true});

    int towerLevels = 14, towerSide = 4;
    float cubeHalf = 0.4f, stepDist = 0.84f, startX = 2.0f, startZ = 0.0f;
    for (int y = 0; y < towerLevels; ++y) {
        float py = 0.401f + y * 0.802f;
        for (int x = 0; x < towerSide; ++x) {
            for (int z = 0; z < towerSide; ++z) {
                auto cube = Velox3D_CreateEntity(w);
                Velox3D_AddTransform(w, cube, startX + (x - 1.5f) * stepDist, py, startZ + (z - 1.5f) * stepDist, 1, 0, 0, 0);
                Velox3D_AddMovement(w, cube);
                Velox3D_AddRigidBody(w, cube, 1.0f, false);
                Velox3D_AddBoxCollider(w, cube, cubeHalf, cubeHalf, cubeHalf);
                Velox3D_AddPhysicalMaterial(w, cube, 0.6f, 0.4f, 0.0f);
                ctx.entities.push_back({cube, "tower", 1, cubeHalf, cubeHalf, cubeHalf, false});
                ctx.towerCubes.push_back(cube);
            }
        }
    }

    const int chainGroup = 202;
    auto anchor = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, anchor, -6.0f, 14.0f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, anchor, 0.0f, true);
    Velox3D_AddBoxCollider(w, anchor, 0.5f, 0.5f, 0.5f);
    Velox3D_SetCollisionGroup(w, anchor, chainGroup);
    ctx.entities.push_back({anchor, "anchor", 1, 0.5f, 0.5f, 0.5f, true});

    Velox::EntityID prev = anchor;
    for (int i = 0; i < 5; ++i) {
        auto link = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, link, -6.0f, 14.0f - (float)(i + 1) * 1.5f, 0.0f, 1, 0, 0, 0);
        Velox3D_AddMovement(w, link);
        Velox3D_AddRigidBody(w, link, 3.0f, false);
        Velox3D_AddSphereCollider(w, link, 0.25f);
        Velox3D_SetCollisionGroup(w, link, chainGroup);
        ctx.entities.push_back({link, "wlink", 0, 0.25f, 0, 0, false});
        ctx.joints.push_back({Velox3D_AddBallSocketJoint(w, prev, link, 0, -0.75f, 0, 0, 0.75f, 0), "wj"});
        prev = link;
    }

    auto ball = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ball, -6.0f, 4.2f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddMovement(w, ball);
    Velox3D_AddRigidBody(w, ball, 15.0f, false);
    Velox3D_SetVelocity(w, ball, 12.0f, 0.0f, 0.0f);
    Velox3D_AddSphereCollider(w, ball, 1.2f);
    Velox3D_SetCollisionGroup(w, ball, chainGroup);
    Velox3D_AddPhysicalMaterial(w, ball, 0.4f, 0.2f, 0.2f);
    ctx.entities.push_back({ball, "wreckBall", 0, 1.2f, 0, 0, false});
    ctx.wreckingBall = ball;
    ctx.joints.push_back({Velox3D_AddBallSocketJoint(w, prev, ball, 0, -0.75f, 0, 0, 1.55f, 0), "wj_ball"});
}

static void Setup6_Dominos(SceneContext& ctx) {
    auto* w = ctx.world;
    Velox3D_SetGravity(w, 0.0f, -9.81f, 0.0f);
    auto ground = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ground, 0.0f, -0.5f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, ground, 0.0f, true);
    Velox3D_AddBoxCollider(w, ground, 25.0f, 0.5f, 25.0f);
    Velox3D_AddPhysicalMaterial(w, ground, 0.7f, 0.5f, 0.05f);
    ctx.entities.push_back({ground, "ground", 1, 25.0f, 0.5f, 25.0f, true});

    int count = 40;
    float dominoW = 0.10f, dominoH = 0.55f, dominoD = 0.32f;
    struct V3 { float x, y, z; };
    std::vector<V3> pts(count);
    for (int i = 0; i < count; ++i) {
        float t = (float)i / (float)count * 4.5f;
        pts[i] = { -7.5f + (float)i * 0.42f, dominoH, std::sin(t) * 2.5f };
    }
    for (int i = 0; i < count; ++i) {
        V3 pos = pts[i];
        V3 tan = (i + 1 < count) ? V3{ pts[i + 1].x - pos.x, 0, pts[i + 1].z - pos.z }
                                 : V3{ pos.x - pts[i - 1].x, 0, pos.z - pts[i - 1].z };
        float yaw = std::atan2(tan.z, tan.x);
        float halfYaw = -yaw * 0.5f;
        float qw = std::cos(halfYaw), qy = std::sin(halfYaw);

        // Verify local +X aligns strictly with +tangent!
        float tanLen = std::sqrt(tan.x * tan.x + tan.z * tan.z);
        Velox::Vec3 localX = Velox::Quat(qw, 0.0f, qy, 0.0f).Rotate(Velox::Vec3(1, 0, 0));
        float align = localX.x * (tan.x / tanLen) + localX.z * (tan.z / tanLen);
        VELOX_CHECK_MSG(align > 0.99f, "Domino orientation does not face +tangent");

        auto domino = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, domino, pos.x, pos.y + 0.001f, pos.z, qw, 0.0f, qy, 0.0f);
        Velox3D_AddMovement(w, domino);
        Velox3D_AddRigidBody(w, domino, 0.85f, false);
        Velox3D_AddBoxCollider(w, domino, dominoW, dominoH, dominoD);
        Velox3D_AddPhysicalMaterial(w, domino, 0.6f, 0.4f, 0.02f);
        ctx.entities.push_back({domino, "domino", 1, dominoW, dominoH, dominoD, false});
        ctx.dominos.push_back(domino);
    }

    V3 first = pts[0];
    V3 initTan = { pts[1].x - pts[0].x, 0, pts[1].z - pts[0].z };
    float tanLen = std::sqrt(initTan.x * initTan.x + initTan.z * initTan.z);
    auto ball = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ball, first.x - initTan.x / tanLen * 1.1f, 0.72f, first.z - initTan.z / tanLen * 1.1f, 1, 0, 0, 0);
    Velox3D_AddMovement(w, ball);
    Velox3D_AddRigidBody(w, ball, 4.0f, false);
    Velox3D_SetVelocity(w, ball, (initTan.x / tanLen) * 4.5f, 0.0f, (initTan.z / tanLen) * 4.5f);
    Velox3D_AddSphereCollider(w, ball, 0.38f);
    Velox3D_AddPhysicalMaterial(w, ball, 0.4f, 0.2f, 0.05f);
    ctx.entities.push_back({ball, "triggerBall", 0, 0.38f, 0, 0, false});
}

static void Setup7_SoftBody(SceneContext& ctx) {
    auto* w = ctx.world;
    Velox3D_SetGravity(w, 0.0f, -9.81f, 0.0f);
    auto ground = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ground, 0.0f, -0.5f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, ground, 0.0f, true);
    Velox3D_AddBoxCollider(w, ground, 20.0f, 0.5f, 20.0f);
    Velox3D_AddPhysicalMaterial(w, ground, 0.6f, 0.4f, 0.2f);
    ctx.entities.push_back({ground, "ground", 1, 20.0f, 0.5f, 20.0f, true});

    // Type 1: Jelly Cube
    {
        float cx = -6.0f, cy = 4.5f, cz = 0.0f, s = 0.75f, r = 0.20f;
        struct Node { Velox::EntityID id; float x, y, z; };
        std::vector<Node> nodes;
        float offsets[8][3] = {
            {-s,-s,-s},{s,-s,-s},{s,s,-s},{-s,s,-s},
            {-s,-s,s},{s,-s,s},{s,s,s},{-s,s,s}
        };
        for (int i = 0; i < 8; ++i) {
            float px = cx + offsets[i][0], py = cy + offsets[i][1], pz = cz + offsets[i][2];
            auto n = Velox3D_CreateEntity(w);
            Velox3D_AddTransform(w, n, px, py, pz, 1, 0, 0, 0);
            Velox3D_AddMovement(w, n);
            Velox3D_AddRigidBody(w, n, 0.35f, false);
            Velox3D_AddSphereCollider(w, n, r);
            Velox3D_SetCollisionGroup(w, n, 101);
            Velox3D_AddPhysicalMaterial(w, n, 0.4f, 0.2f, 0.45f);
            Velox3D_SetDamping(w, n, 0.35f, 0.35f);
            ctx.entities.push_back({n, "jelly", 0, r, 0, 0, false});
            nodes.push_back({n, px, py, pz});
            ctx.jellyNodes.push_back(n);
        }
        auto core = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, core, cx, cy, cz, 1, 0, 0, 0);
        Velox3D_AddMovement(w, core);
        Velox3D_AddRigidBody(w, core, 0.5f, false);
        Velox3D_AddSphereCollider(w, core, r);
        Velox3D_SetCollisionGroup(w, core, 101);
        Velox3D_AddPhysicalMaterial(w, core, 0.4f, 0.2f, 0.45f);
        Velox3D_SetDamping(w, core, 0.35f, 0.35f);
        ctx.entities.push_back({core, "jelly_core", 0, r, 0, 0, false});
        nodes.push_back({core, cx, cy, cz});
        ctx.jellyNodes.push_back(core);

        for (size_t a = 0; a < nodes.size(); ++a) {
            for (size_t b = a + 1; b < nodes.size(); ++b) {
                float d = Dist3(nodes[a].x, nodes[a].y, nodes[a].z, nodes[b].x, nodes[b].y, nodes[b].z);
                ctx.joints.push_back({Velox3D_AddDistanceJoint(w, nodes[a].id, nodes[b].id, d, 0.00008f), "jelly_j"});
            }
        }
    }

    // Type 2: Pneumatic Balloon (with true XPBD pressure constraint)
    {
        float cx = 0.0f, cy = 5.0f, cz = 0.0f, R = 1.25f;
        float phi = (1.0f + std::sqrt(5.0f)) * 0.5f;
        float norm = std::sqrt(1.0f + phi * phi);
        float a = R / norm, b = a * phi, r = 0.18f;
        float verts[12][3] = {
            {-a,b,0},{a,b,0},{-a,-b,0},{a,-b,0},
            {0,-a,b},{0,a,b},{0,-a,-b},{0,a,-b},
            {b,0,-a},{b,0,a},{-b,0,-a},{-b,0,a}
        };
        struct Node { Velox::EntityID id; float x, y, z; };
        std::vector<Node> nodes;
        for (int i = 0; i < 12; ++i) {
            float px = cx + verts[i][0], py = cy + verts[i][1], pz = cz + verts[i][2];
            auto n = Velox3D_CreateEntity(w);
            Velox3D_AddTransform(w, n, px, py, pz, 1, 0, 0, 0);
            Velox3D_AddMovement(w, n);
            Velox3D_AddRigidBody(w, n, 0.25f, false);
            Velox3D_AddSphereCollider(w, n, r);
            Velox3D_SetCollisionGroup(w, n, 102);
            Velox3D_AddPhysicalMaterial(w, n, 0.3f, 0.1f, 0.75f);
            Velox3D_SetDamping(w, n, 0.25f, 0.25f);
            ctx.entities.push_back({n, "balloon", 0, r, 0, 0, false});
            nodes.push_back({n, px, py, pz});
            ctx.balloonNodes.push_back(n);
        }
        for (size_t i = 0; i < nodes.size(); ++i) {
            for (size_t j = i + 1; j < nodes.size(); ++j) {
                float d = Dist3(nodes[i].x, nodes[i].y, nodes[i].z, nodes[j].x, nodes[j].y, nodes[j].z);
                if (d < R * 1.25f) {
                    ctx.joints.push_back({Velox3D_AddDistanceJoint(w, nodes[i].id, nodes[j].id, d, 0.00015f), "balloon_j"});
                }
            }
        }
        ctx.balloonTris = {
            0,11,5, 0,5,1, 0,1,7, 0,7,10, 0,10,11,
            1,5,9, 5,11,4, 11,10,2, 10,7,6, 7,1,8,
            3,9,4, 3,4,2, 3,2,6, 3,6,8, 3,8,9,
            4,9,5, 2,4,11, 6,2,10, 8,6,7, 9,8,1
        };
        ctx.balloonInitialVol = ComputeSignedVolume(w, ctx.balloonNodes, ctx.balloonTris);
        Velox3D_AddPressureConstraint(w, ctx.balloonNodes.data(), (int)ctx.balloonNodes.size(), ctx.balloonTris.data(), (int)ctx.balloonTris.size(), 1.08f, 0.00005f);
    }

    // Type 3: Tight 6x6 Cloth Trampoline
    {
        float cx = 6.0f, cy = 3.5f, cz = 0.0f, step = 0.55f, r = 0.16f;
        const int gridN = 6;
        Velox::EntityID grid[6][6];
        for (int gx = 0; gx < gridN; ++gx) {
            for (int gz = 0; gz < gridN; ++gz) {
                float px = cx + (gx - (gridN - 1) * 0.5f) * step;
                float pz = cz + (gz - (gridN - 1) * 0.5f) * step;
                bool isCorner = (gx == 0 || gx == gridN - 1) && (gz == 0 || gz == gridN - 1);
                auto n = Velox3D_CreateEntity(w);
                Velox3D_AddTransform(w, n, px, cy, pz, 1, 0, 0, 0);
                if (!isCorner) Velox3D_AddMovement(w, n);
                Velox3D_AddRigidBody(w, n, isCorner ? 0.0f : 0.25f, isCorner);
                Velox3D_AddSphereCollider(w, n, r);
                Velox3D_SetCollisionGroup(w, n, 103);
                Velox3D_AddPhysicalMaterial(w, n, 0.5f, 0.3f, 0.2f);
                if (!isCorner) Velox3D_SetDamping(w, n, 0.35f, 0.35f);
                ctx.entities.push_back({n, "cloth", 0, r, 0, 0, isCorner});
                grid[gx][gz] = n;
                ctx.clothNodes.push_back(n);
            }
        }
        for (int gx = 0; gx < gridN; ++gx) {
            for (int gz = 0; gz < gridN; ++gz) {
                if (gx + 1 < gridN) ctx.joints.push_back({Velox3D_AddDistanceJoint(w, grid[gx][gz], grid[gx+1][gz], step, 0.00004f), "cloth_h"});
                if (gz + 1 < gridN) ctx.joints.push_back({Velox3D_AddDistanceJoint(w, grid[gx][gz], grid[gx][gz+1], step, 0.00004f), "cloth_v"});
                if (gx + 1 < gridN && gz + 1 < gridN) {
                    float diag = step * 1.41421356f;
                    ctx.joints.push_back({Velox3D_AddDistanceJoint(w, grid[gx][gz], grid[gx+1][gz+1], diag, 0.00005f), "cloth_d"});
                    ctx.joints.push_back({Velox3D_AddDistanceJoint(w, grid[gx+1][gz], grid[gx][gz+1], diag, 0.00005f), "cloth_d"});
                }
                if (gx + 2 < gridN) ctx.joints.push_back({Velox3D_AddDistanceJoint(w, grid[gx][gz], grid[gx+2][gz], step * 2.0f, 0.00015f), "cloth_b"});
                if (gz + 2 < gridN) ctx.joints.push_back({Velox3D_AddDistanceJoint(w, grid[gx][gz], grid[gx][gz+2], step * 2.0f, 0.00015f), "cloth_b"});
            }
        }
        auto hb = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, hb, cx, cy + 2.5f, cz, 1, 0, 0, 0);
        Velox3D_AddMovement(w, hb);
        Velox3D_AddRigidBody(w, hb, 3.5f, false);
        Velox3D_AddSphereCollider(w, hb, 0.55f);
        Velox3D_AddPhysicalMaterial(w, hb, 0.5f, 0.3f, 0.4f);
        Velox3D_SetDamping(w, hb, 0.1f, 0.1f);
        ctx.entities.push_back({hb, "heavyBall", 0, 0.55f, 0, 0, false});
        ctx.heavyBall = hb;
    }
}

static void Setup8_Buoyancy(SceneContext& ctx) {
    ctx.isBuoyancy = true;
    auto* w = ctx.world;
    Velox3D_SetGravity(w, 0.0f, -9.81f, 0.0f);
    auto ground = Velox3D_CreateEntity(w);
    Velox3D_AddTransform(w, ground, 0.0f, -4.5f, 0.0f, 1, 0, 0, 0);
    Velox3D_AddRigidBody(w, ground, 0.0f, true);
    Velox3D_AddBoxCollider(w, ground, 12.0f, 0.5f, 12.0f);
    ctx.entities.push_back({ground, "ground", 1, 12.0f, 0.5f, 12.0f, true});

    float wallH = 6.0f;
    struct TankWall { float x, z, wx, wz; };
    TankWall walls[] = {
        { 0.0f, 12.0f, 12.0f, 0.5f }, { 0.0f, -12.0f, 12.0f, 0.5f },
        { 12.0f, 0.0f, 0.5f, 12.0f }, { -12.0f, 0.0f, 0.5f, 12.0f }
    };
    for (int i = 0; i < 4; ++i) {
        auto wall = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, wall, walls[i].x, -1.5f, walls[i].z, 1, 0, 0, 0);
        Velox3D_AddRigidBody(w, wall, 0.0f, true);
        Velox3D_AddBoxCollider(w, wall, walls[i].wx, wallH * 0.5f, walls[i].wz);
        ctx.entities.push_back({wall, "wall", 1, walls[i].wx, wallH * 0.5f, walls[i].wz, true});
    }
    for (int i = 0; i < 3; ++i) {
        auto boat = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, boat, (i - 1) * 5.0f, 1.0f, (i == 1) ? 2.0f : -2.0f, 1, 0, 0, 0);
        Velox3D_AddMovement(w, boat);
        Velox3D_AddRigidBody(w, boat, 2.5f, false);
        Velox3D_AddBoxCollider(w, boat, 1.8f, 0.35f, 0.9f);
        Velox3D_AddPhysicalMaterial(w, boat, 0.6f, 0.4f, 0.2f);
        ctx.entities.push_back({boat, "boat", 1, 1.8f, 0.35f, 0.9f, false});
        ctx.boats.push_back(boat);
    }
    for (int i = 0; i < 8; ++i) {
        auto s = Velox3D_CreateEntity(w);
        Velox3D_AddTransform(w, s, -4.0f + (i % 4) * 2.5f, 3.0f + (float)i * 0.5f, -3.0f + (i / 4) * 5.0f, 1, 0, 0, 0);
        Velox3D_AddMovement(w, s);
        Velox3D_AddRigidBody(w, s, 1.0f, false);
        Velox3D_AddSphereCollider(w, s, 0.6f);
        Velox3D_AddPhysicalMaterial(w, s, 0.4f, 0.2f, 0.8f);
        ctx.entities.push_back({s, "buoySphere", 0, 0.6f, 0, 0, false});
        ctx.buoySpheres.push_back(s);
    }
}

static float ComputeMaxJointErr(SceneContext& ctx) {
    auto& em = ctx.world->entityManager;
    float maxJE = 0.0f;
    for (const auto& jm : ctx.joints) {
        const auto& j = em.GetComponent<Velox::Joint3DComponent>(jm.jointEntity);
        const auto& tA = em.GetComponent<Velox::Transform3DComponent>(j.BodyA);
        const auto& tB = em.GetComponent<Velox::Transform3DComponent>(j.BodyB);
        Velox::Vec3 pA = tA.Position + tA.Orientation.Rotate(j.LocalAnchorA);
        Velox::Vec3 pB = tB.Position + tB.Orientation.Rotate(j.LocalAnchorB);
        float d = (pB - pA).Magnitude();
        float err = (j.Type == Velox::Joint3DType::Distance) ? std::abs(d - j.TargetDistance) : d;
        maxJE = std::max(maxJE, err);
    }
    return maxJE;
}

int main() {
    std::cout << "======================================================================\n";
    std::cout << "     VELOX 3D PHYSICS ENGINE - HEADLESS ALL-SCENE SUITE (10s@60Hz)    \n";
    std::cout << "======================================================================\n";

    const float dt = 1.0f / 60.0f;
    const int totalFrames = 600;

    struct SceneEntry { const char* name; void (*setup)(SceneContext&); int id; };
    SceneEntry scenes[] = {
        {"1. Pyramid3D",          Setup1_Pyramid,          1},
        {"2. Spheres3D",          Setup2_Spheres,          2},
        {"3. Ragdoll3D",          Setup3_Ragdoll,          3},
        {"4. Raycast3D",          Setup4_Raycast,          4},
        {"5. ChaosDestruction3D", Setup5_ChaosDestruction, 5},
        {"6. Dominos3D",          Setup6_Dominos,          6},
        {"7. SoftBody3D",         Setup7_SoftBody,         7},
        {"8. Buoyancy3D",         Setup8_Buoyancy,         8}
    };

    for (const auto& sc : scenes) {
        auto t0 = std::chrono::high_resolution_clock::now();
        SceneContext ctx;
        ctx.world = Velox3D_CreateWorld();
        sc.setup(ctx);

        // Initial joint error check for ragdoll & chaos scenes
        if (sc.id == 3 || sc.id == 5) {
            float initErr = ComputeMaxJointErr(ctx);
            VELOX_CHECK_MSG(initErr < 1e-3f, "Initial joint anchor misalignment detected");
        }

        float maxSpeed = 0.0f, maxAng = 0.0f, maxPos = 0.0f, minY = 1e9f, maxJErr = 0.0f;

        for (int frame = 1; frame <= totalFrames; ++frame) {
            if (ctx.isBuoyancy) {
                float waterLevelY = 0.0f;
                for (const auto& ve : ctx.entities) {
                    if (ve.isStatic) continue;
                    float x, y, z, qw, qx, qy, qz;
                    Velox3D_GetTransform(ctx.world, ve.id, &x, &y, &z, &qw, &qx, &qy, &qz);
                    float halfH = (ve.type == 0) ? ve.sx : ve.sy;
                    float submerged = (waterLevelY - (y - halfH)) / (2.0f * halfH);
                    if (submerged > 0.0f) {
                        if (submerged > 1.0f) submerged = 1.0f;
                        float mass = (ve.type == 1) ? 2.5f : 1.0f;
                        Velox3D_ApplyForce(ctx.world, ve.id, 0.0f, submerged * mass * 9.81f * 2.0f, 0.0f);
                        float vx, vy, vz, wx, wy, wz;
                        Velox3D_GetVelocity(ctx.world, ve.id, &vx, &vy, &vz);
                        Velox3D_GetAngularVelocity(ctx.world, ve.id, &wx, &wy, &wz);
                        float linDragH = std::max(0.0f, 1.0f - 2.5f * submerged * dt);
                        float linDragV = std::max(0.0f, 1.0f - 3.5f * submerged * dt);
                        float angDrag  = std::max(0.0f, 1.0f - 4.0f * submerged * dt);
                        Velox3D_SetVelocity(ctx.world, ve.id, vx * linDragH, vy * linDragV, vz * linDragH);
                        Velox3D_SetAngularVelocity(ctx.world, ve.id, wx * angDrag, wy * angDrag, wz * angDrag);
                    }
                }
            }

            Velox3D_Step(ctx.world, dt);

            for (const auto& m : ctx.entities) {
                if (m.isStatic) continue;
                float x, y, z, qw, qx, qy, qz, vx, vy, vz, wx, wy, wz;
                Velox3D_GetTransform(ctx.world, m.id, &x, &y, &z, &qw, &qx, &qy, &qz);
                Velox3D_GetVelocity(ctx.world, m.id, &vx, &vy, &vz);
                Velox3D_GetAngularVelocity(ctx.world, m.id, &wx, &wy, &wz);

                VELOX_CHECK(!IsBad(x) && !IsBad(y) && !IsBad(z));
                VELOX_CHECK(!IsBad(qw) && !IsBad(qx) && !IsBad(qy) && !IsBad(qz));
                VELOX_CHECK(!IsBad(vx) && !IsBad(vy) && !IsBad(vz));
                VELOX_CHECK(!IsBad(wx) && !IsBad(wy) && !IsBad(wz));

                float p = std::sqrt(x * x + y * y + z * z);
                float v = std::sqrt(vx * vx + vy * vy + vz * vz);
                float w = std::sqrt(wx * wx + wy * wy + wz * wz);
                maxPos = std::max(maxPos, p);
                maxSpeed = std::max(maxSpeed, v);
                maxAng = std::max(maxAng, w);
                minY = std::min(minY, y);
            }

            if (!ctx.joints.empty()) {
                maxJErr = std::max(maxJErr, ComputeMaxJointErr(ctx));
            }
        }

        auto t1 = std::chrono::high_resolution_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        std::cout << "  [" << sc.id << "/8] " << std::left << std::setw(22) << sc.name
                  << "      | " << std::fixed << std::setprecision(1) << std::setw(6) << ms << " ms"
                  << " | minY=" << std::setprecision(2) << std::setw(5) << (minY > 1e8f ? 0.0f : minY)
                  << " maxPos=" << std::setw(5) << maxPos
                  << " maxV=" << std::setw(5) << maxSpeed
                  << " maxW=" << std::setw(5) << maxAng
                  << " maxJErr=" << std::setprecision(3) << maxJErr << "\n" << std::flush;

        // Scene-specific physical invariants at t = 10.0s
        if (sc.id == 1) { // Pyramid3D
            float finalMaxY = -1e9f, finalMaxR = 0.0f, finalMaxV = 0.0f;
            for (const auto& m : ctx.entities) {
                if (m.isStatic) continue;
                float x, y, z, qw, qx, qy, qz, vx, vy, vz;
                Velox3D_GetTransform(ctx.world, m.id, &x, &y, &z, &qw, &qx, &qy, &qz);
                Velox3D_GetVelocity(ctx.world, m.id, &vx, &vy, &vz);
                finalMaxY = std::max(finalMaxY, y);
                finalMaxR = std::max(finalMaxR, std::sqrt(x * x + z * z));
                finalMaxV = std::max(finalMaxV, std::sqrt(vx * vx + vy * vy + vz * vz));
            }
            VELOX_CHECK_MSG(minY >= -0.05f, "Pyramid cube fell below ground");
            VELOX_CHECK_MSG(finalMaxR < 15.0f, "Pyramid cubes exploded outward");
            VELOX_CHECK_MSG(finalMaxY > 5.0f, "Pyramid collapsed");
            VELOX_CHECK_MSG(maxSpeed < 15.0f, "Pyramid speed spike");
        } else if (sc.id == 2) { // Spheres3D
            float finalMaxR = 0.0f;
            for (const auto& m : ctx.entities) {
                if (m.isStatic) continue;
                float x, y, z, qw, qx, qy, qz;
                Velox3D_GetTransform(ctx.world, m.id, &x, &y, &z, &qw, &qx, &qy, &qz);
                finalMaxR = std::max(finalMaxR, std::max(std::abs(x), std::abs(z)));
            }
            VELOX_CHECK_MSG(minY >= -0.05f, "Sphere fell below ground");
            VELOX_CHECK_MSG(finalMaxR < 12.5f, "Sphere escaped arena walls");
            VELOX_CHECK_MSG(maxSpeed < 30.0f, "Sphere gained energy on bounce");
        } else if (sc.id == 3) { // Ragdoll3D
            VELOX_CHECK_MSG(minY >= -0.05f, "Ragdoll part fell below ground");
            VELOX_CHECK_MSG(maxPos < 25.0f, "Ragdoll exploded");
            VELOX_CHECK_MSG(maxJErr < 0.35f, "Ragdoll joint stretched excessively");
        } else if (sc.id == 4) { // Raycast3D
            // Verify raycast hits all 6 targets cleanly
            struct RayQ { float ox, oy, oz, dx, dy, dz; };
            RayQ queries[] = {
                {-4.0f, 10.0f, -2.0f, 0, -1, 0},
                { 0.0f, 10.0f,  0.0f, 0, -1, 0},
                { 4.0f, 10.0f, -1.0f, 0, -1, 0},
                {-2.0f, 10.0f,  3.0f, 0, -1, 0},
                { 3.0f, 10.0f,  4.0f, 0, -1, 0},
                { 0.0f, 10.0f, -4.0f, 0, -1, 0}
            };
            for (int i = 0; i < 6; ++i) {
                Velox::EntityID hitE = 0;
                float hx, hy, hz, nx, ny, nz, d;
                bool hit = Velox3D_Raycast(ctx.world, queries[i].ox, queries[i].oy, queries[i].oz,
                                           queries[i].dx, queries[i].dy, queries[i].dz,
                                           20.0f, &hitE, &hx, &hy, &hz, &nx, &ny, &nz, &d);
                VELOX_CHECK(hit && hitE == ctx.entities[1 + i].id && ny > 0.9f);
            }
        } else if (sc.id == 5) { // ChaosDestruction3D
            VELOX_CHECK_MSG(minY >= -0.05f, "Chaos tower cube fell below ground");
            VELOX_CHECK_MSG(maxPos < 35.0f, "Chaos scene exploded");
            VELOX_CHECK_MSG(maxSpeed < 40.0f, "Chaos scene speed explosion");
        } else if (sc.id == 6) { // Dominos3D
            int tipped = 0;
            for (auto id : ctx.dominos) {
                float x, y, z, qw, qx, qy, qz;
                Velox3D_GetTransform(ctx.world, id, &x, &y, &z, &qw, &qx, &qy, &qz);
                Velox::Vec3 up = Velox::Quat(qw, qx, qy, qz).Rotate(Velox::Vec3(0, 1, 0));
                float tiltDeg = std::acos(std::clamp(up.y, -1.0f, 1.0f)) * 57.2957795f;
                if (tiltDeg > 25.0f) tipped++;
            }
            std::cout << " [tipped=" << tipped << "/40]";
            VELOX_CHECK_MSG(minY >= -0.05f, "Domino fell below ground");
            VELOX_CHECK_MSG(tipped >= 25, "Domino cascade failed to propagate");
            VELOX_CHECK_MSG(maxPos < 25.0f, "Domino exploded outward");
        } else if (sc.id == 7) { // SoftBody3D
            float hbx, hby, hbz, qw, qx, qy, qz;
            Velox3D_GetTransform(ctx.world, ctx.heavyBall, &hbx, &hby, &hbz, &qw, &qx, &qy, &qz);
            float balloonVol = ComputeSignedVolume(ctx.world, ctx.balloonNodes, ctx.balloonTris);
            float volRatio = balloonVol / std::max(ctx.balloonInitialVol, 1e-4f);
            std::cout << " [ballY=" << std::fixed << std::setprecision(2) << hby << " balVolRatio=" << volRatio << "]";
            VELOX_CHECK_MSG(minY >= -0.05f, "SoftBody node fell below ground");
            VELOX_CHECK_MSG(hby > 1.2f && hby < 8.0f, "Heavy ball escaped or tunneled through 6x6 cloth");
            VELOX_CHECK_MSG(volRatio > 0.75f && volRatio < 1.35f, "Balloon failed volume preservation");
            VELOX_CHECK_MSG(maxSpeed < 25.0f, "SoftBody speed explosion");
        } else if (sc.id == 8) { // Buoyancy3D
            float finalMaxAng = 0.0f;
            for (auto id : ctx.boats) {
                float x, y, z, qw, qx, qy, qz, wx, wy, wz;
                Velox3D_GetTransform(ctx.world, id, &x, &y, &z, &qw, &qx, &qy, &qz);
                Velox3D_GetAngularVelocity(ctx.world, id, &wx, &wy, &wz);
                VELOX_CHECK_MSG(y > -0.8f && y < 1.2f, "Boat did not float near water surface");
                finalMaxAng = std::max(finalMaxAng, std::sqrt(wx * wx + wy * wy + wz * wz));
            }
            for (auto id : ctx.buoySpheres) {
                float x, y, z, qw, qx, qy, qz, wx, wy, wz;
                Velox3D_GetTransform(ctx.world, id, &x, &y, &z, &qw, &qx, &qy, &qz);
                Velox3D_GetAngularVelocity(ctx.world, id, &wx, &wy, &wz);
                VELOX_CHECK_MSG(y > -0.8f && y < 1.2f, "Buoyant sphere did not float near water surface");
                finalMaxAng = std::max(finalMaxAng, std::sqrt(wx * wx + wy * wy + wz * wz));
            }
            VELOX_CHECK_MSG(finalMaxAng < 0.5f, "Buoyant bodies did not damp angular spin");
        }

        Velox3D_DestroyWorld(ctx.world);
    }

    std::cout << "======================================================================\n";
    std::cout << "✅ ALL 8 HEADLESS 3D SCENES (10.0s @ 60Hz) PASSED STRICT CHECKS!\n";
    std::cout << "======================================================================\n";
    return 0;
}
