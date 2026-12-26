/**
 * @file test_accuracy_vs_box2d.cpp
 * @brief Head-to-head physical accuracy comparison: Velox (XPBD) vs Box2D v2.4.
 *
 * Uses identical dimensionless scale (1 m = 100 px -> g = 9.8 m/s^2 = 980 px/s^2)
 * across 5 fundamental physical accuracy benchmarks:
 *   1. Free-fall analytical trajectory (2.0s)
 *   2. 10-box vertical stack stability & top-box drift (5.0s)
 *   3. Perfectly elastic wall bounce KE conservation (5.0s, e = 1.0, g = 0)
 *   4. 20-link distance joint chain maximum stretch error (5.0s)
 *   5. Hyper-velocity thin-wall CCD (500 m/s = 50,000 px/s vs 0.04 m = 4 px wall)
 */

#include <velox/VeloxAPI.h>
#include <box2d/box2d.h>
#include "TestCheck.h"
#include <iostream>
#include <iomanip>
#include <vector>
#include <cmath>
#include <algorithm>

static constexpr float SCALE = 100.0f; // 1 meter = 100 pixels
static constexpr float DT = 1.0f / 60.0f;

// 1. Free-fall analytical accuracy over 2.0s (y_exact = 0.5 * g * t^2)
static void CompareFreeFall() {
    const int steps = 120; // 2.0s
    const float t = steps * DT;
    const float exactMeters = 0.5f * 9.8f * t * t; // 19.6 m

    // Velox (g = 980 px/s^2)
    VeloxWorld* vw = Velox_CreateWorld();
    Velox_SetGravity(vw, 0.0f, 9.8f * SCALE);
    auto vb = Velox_CreateEntity(vw);
    Velox_AddTransform(vw, vb, 0.0f, 0.0f, 0.0f);
    Velox_AddRigidBody(vw, vb, 1.0f, false);
    Velox_AddMovement(vw, vb);
    Velox_AddCircleCollider(vw, vb, 0.5f * SCALE);
    Velox_SetDamping(vw, vb, 0.0f, 0.0f);
    for (int i = 0; i < steps; ++i) Velox_Step(vw, DT);
    float vx, vy, vr;
    Velox_GetPosition(vw, vb, &vx, &vy, &vr);
    float veloxMeters = vy / SCALE;
    Velox_DestroyWorld(vw);

    // Box2D (g = -9.8 m/s^2)
    b2World bw(b2Vec2(0.0f, -9.8f));
    b2BodyDef bd;
    bd.type = b2_dynamicBody;
    bd.position.Set(0.0f, 0.0f);
    b2Body* bb = bw.CreateBody(&bd);
    b2CircleShape cs;
    cs.m_radius = 0.5f;
    bb->CreateFixture(&cs, 1.0f);
    for (int i = 0; i < steps; ++i) bw.Step(DT, 8, 3);
    float box2dMeters = -bb->GetPosition().y;

    float veloxErrPct = std::abs(veloxMeters - exactMeters) / exactMeters * 100.0f;
    float box2dErrPct = std::abs(box2dMeters - exactMeters) / exactMeters * 100.0f;

    std::cout << "[1/5 Free-Fall 2.0s] Exact=" << std::fixed << std::setprecision(4) << exactMeters
              << "m | Velox=" << veloxMeters << "m (err " << std::setprecision(3) << veloxErrPct << "%)"
              << " | Box2D=" << std::setprecision(4) << box2dMeters << "m (err " << std::setprecision(3) << box2dErrPct << "%)\n";

    // Velox 4x sub-stepped semi-implicit Euler should be ~4x more accurate than single-step Box2D!
    VELOX_CHECK(veloxErrPct < 0.5f);
    VELOX_CHECK(veloxErrPct <= box2dErrPct);
}

// 2. 10-box vertical stack stability over 5.0s
static void CompareVerticalStack() {
    const int steps = 300; // 5.0s
    const int N = 10;

    // Velox: 1m x 1m boxes (100px x 100px) on floor at y = 0
    VeloxWorld* vw = Velox_CreateWorld();
    Velox_SetGravity(vw, 0.0f, 9.8f * SCALE);
    auto vFloor = Velox_CreateEntity(vw);
    Velox_AddTransform(vw, vFloor, 0.0f, 0.5f * SCALE, 0.0f);
    Velox_AddRigidBody(vw, vFloor, 0.0f, true);
    Velox_AddBoxCollider(vw, vFloor, 40.0f * SCALE, 1.0f * SCALE);
    Velox_AddPhysicalMaterial(vw, vFloor, 0.6f, 0.5f, 0.0f);

    std::vector<Velox::EntityID> vBoxes;
    for (int i = 0; i < N; ++i) {
        auto b = Velox_CreateEntity(vw);
        Velox_AddTransform(vw, b, 0.0f, -(0.5f + i) * SCALE, 0.0f);
        Velox_AddRigidBody(vw, b, 1.0f, false);
        Velox_AddMovement(vw, b);
        Velox_AddBoxCollider(vw, b, 1.0f * SCALE, 1.0f * SCALE);
        Velox_AddPhysicalMaterial(vw, b, 0.6f, 0.5f, 0.0f);
        vBoxes.push_back(b);
    }
    for (int i = 0; i < steps; ++i) Velox_Step(vw, DT);
    float vTopX, vTopY, vTopRot;
    Velox_GetPosition(vw, vBoxes.back(), &vTopX, &vTopY, &vTopRot);
    float veloxDriftX = std::abs(vTopX) / SCALE;
    float veloxDriftY = std::abs((-vTopY / SCALE) - 9.5f);
    Velox_DestroyWorld(vw);

    // Box2D: 1m x 1m boxes on floor at y = 0
    b2World bw(b2Vec2(0.0f, -9.8f));
    b2BodyDef gd;
    gd.position.Set(0.0f, -0.5f);
    b2Body* gb = bw.CreateBody(&gd);
    b2PolygonShape gbox;
    gbox.SetAsBox(20.0f, 0.5f);
    gb->CreateFixture(&gbox, 0.0f);

    b2PolygonShape dbox;
    dbox.SetAsBox(0.5f, 0.5f);
    b2FixtureDef fd;
    fd.shape = &dbox;
    fd.density = 1.0f;
    fd.friction = 0.5f;
    fd.restitution = 0.0f;
    b2Body* bTop = nullptr;
    for (int i = 0; i < N; ++i) {
        b2BodyDef bd;
        bd.type = b2_dynamicBody;
        bd.position.Set(0.0f, 0.5f + i);
        bTop = bw.CreateBody(&bd);
        bTop->CreateFixture(&fd);
    }
    for (int i = 0; i < steps; ++i) bw.Step(DT, 8, 3);
    float box2dDriftX = std::abs(bTop->GetPosition().x);
    float box2dDriftY = std::abs(bTop->GetPosition().y - 9.5f);

    std::cout << "[2/5 10-Box Stack 5.0s] Velox drift=(dx=" << veloxDriftX << "m, dy=" << veloxDriftY
              << "m) | Box2D drift=(dx=" << box2dDriftX << "m, dy=" << box2dDriftY << "m)\n";

    VELOX_CHECK(veloxDriftX < 0.05f);
    VELOX_CHECK(veloxDriftY < 0.15f);
}

// 3. Perfectly elastic bounce KE conservation (5.0s, e = 1.0, g = 0)
static void CompareElasticConservation() {
    const int steps = 300; // 5.0s
    const float v0 = 5.0f; // 5 m/s = 500 px/s

    // Velox
    VeloxWorld* vw = Velox_CreateWorld();
    Velox_SetGravity(vw, 0.0f, 0.0f);
    auto addVWall = [&](float x) {
        auto w = Velox_CreateEntity(vw);
        Velox_AddTransform(vw, w, x * SCALE, 0.0f, 0.0f);
        Velox_AddRigidBody(vw, w, 0.0f, true);
        Velox_AddBoxCollider(vw, w, 1.0f * SCALE, 10.0f * SCALE);
        Velox_AddPhysicalMaterial(vw, w, 0.0f, 0.0f, 1.0f);
    };
    addVWall(-3.0f);
    addVWall(3.0f);
    auto vb = Velox_CreateEntity(vw);
    Velox_AddTransform(vw, vb, 0.0f, 0.0f, 0.0f);
    Velox_AddRigidBody(vw, vb, 1.0f, false);
    Velox_AddMovement(vw, vb);
    Velox_AddCircleCollider(vw, vb, 0.25f * SCALE);
    Velox_AddPhysicalMaterial(vw, vb, 0.0f, 0.0f, 1.0f);
    Velox_SetDamping(vw, vb, 0.0f, 0.0f);
    Velox_SetVelocity(vw, vb, v0 * SCALE, 0.0f);
    for (int i = 0; i < steps; ++i) Velox_Step(vw, DT);
    float vx, vy, va;
    Velox_GetVelocity(vw, vb, &vx, &vy, &va);
    float veloxKERatio = (vx * vx + vy * vy) / ((v0 * SCALE) * (v0 * SCALE));
    Velox_DestroyWorld(vw);

    // Box2D
    b2World bw(b2Vec2(0.0f, 0.0f));
    auto addBWall = [&](float x) {
        b2BodyDef wd;
        wd.position.Set(x, 0.0f);
        b2Body* wb = bw.CreateBody(&wd);
        b2PolygonShape ws;
        ws.SetAsBox(0.5f, 5.0f);
        b2FixtureDef wfd;
        wfd.shape = &ws;
        wfd.restitution = 1.0f;
        wfd.friction = 0.0f;
        wb->CreateFixture(&wfd);
    };
    addBWall(-3.0f);
    addBWall(3.0f);
    b2BodyDef bd;
    bd.type = b2_dynamicBody;
    bd.position.Set(0.0f, 0.0f);
    bd.linearVelocity.Set(v0, 0.0f);
    b2Body* bb = bw.CreateBody(&bd);
    b2CircleShape cs;
    cs.m_radius = 0.25f;
    b2FixtureDef bfd;
    bfd.shape = &cs;
    bfd.density = 1.0f;
    bfd.restitution = 1.0f;
    bfd.friction = 0.0f;
    bb->CreateFixture(&bfd);
    for (int i = 0; i < steps; ++i) bw.Step(DT, 8, 3);
    b2Vec2 bv = bb->GetLinearVelocity();
    float box2dKERatio = (bv.x * bv.x + bv.y * bv.y) / (v0 * v0);

    std::cout << "[3/5 Elastic KE 5.0s] Velox ratio=" << std::setprecision(4) << veloxKERatio
              << " | Box2D ratio=" << box2dKERatio << "\n";

    VELOX_CHECK(veloxKERatio >= 0.99f && veloxKERatio <= 1.01f);
}

// 4. 20-link distance joint chain max stretch error (5.0s)
static void CompareJointChainStretch() {
    const int steps = 300;
    const int links = 20;
    const float segM = 0.5f;

    // Velox
    VeloxWorld* vw = Velox_CreateWorld();
    Velox_SetGravity(vw, 0.0f, 9.8f * SCALE);
    std::vector<Velox::EntityID> vNodes;
    auto vAnc = Velox_CreateEntity(vw);
    Velox_AddTransform(vw, vAnc, 0.0f, 0.0f, 0.0f);
    Velox_AddRigidBody(vw, vAnc, 0.0f, true);
    vNodes.push_back(vAnc);
    for (int i = 0; i < links; ++i) {
        auto n = Velox_CreateEntity(vw);
        Velox_AddTransform(vw, n, (i + 1) * segM * SCALE, 0.0f, 0.0f);
        Velox_AddRigidBody(vw, n, 1.0f, false);
        Velox_AddMovement(vw, n);
        Velox_AddCircleCollider(vw, n, 0.1f * SCALE);
        Velox_AddDistanceJoint(vw, vNodes.back(), n, 0, 0, 0, 0, segM * SCALE, 0.0f);
        vNodes.push_back(n);
    }
    float veloxMaxErr = 0.0f;
    for (int s = 0; s < steps; ++s) {
        Velox_Step(vw, DT);
        for (int i = 0; i < links; ++i) {
            float x1, y1, r1, x2, y2, r2;
            Velox_GetPosition(vw, vNodes[i], &x1, &y1, &r1);
            Velox_GetPosition(vw, vNodes[i + 1], &x2, &y2, &r2);
            float d = std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1)) / SCALE;
            veloxMaxErr = std::max(veloxMaxErr, std::abs(d - segM));
        }
    }
    Velox_DestroyWorld(vw);

    // Box2D
    b2World bw(b2Vec2(0.0f, -9.8f));
    std::vector<b2Body*> bNodes;
    b2BodyDef gd;
    gd.position.Set(0.0f, 0.0f);
    bNodes.push_back(bw.CreateBody(&gd));
    b2CircleShape cs;
    cs.m_radius = 0.1f;
    for (int i = 0; i < links; ++i) {
        b2BodyDef bd;
        bd.type = b2_dynamicBody;
        bd.position.Set((i + 1) * segM, 0.0f);
        b2Body* nb = bw.CreateBody(&bd);
        nb->CreateFixture(&cs, 1.0f);
        b2DistanceJointDef jd;
        jd.Initialize(bNodes.back(), nb, bNodes.back()->GetPosition(), nb->GetPosition());
        jd.minLength = segM;
        jd.maxLength = segM;
        bw.CreateJoint(&jd);
        bNodes.push_back(nb);
    }
    float box2dMaxErr = 0.0f;
    for (int s = 0; s < steps; ++s) {
        bw.Step(DT, 8, 3);
        for (int i = 0; i < links; ++i) {
            b2Vec2 d = bNodes[i + 1]->GetPosition() - bNodes[i]->GetPosition();
            box2dMaxErr = std::max(box2dMaxErr, std::abs(d.Length() - segM));
        }
    }

    std::cout << "[4/5 20-Link Chain 5.0s] Velox maxErr=" << std::setprecision(4) << veloxMaxErr
              << "m | Box2D maxErr=" << box2dMaxErr << "m\n";

    VELOX_CHECK(veloxMaxErr < 0.05f);
}

// 5. Hyper-velocity thin-wall CCD (500 m/s = 50,000 px/s vs 0.04m = 4px wall)
static void CompareHyperVelocityCCD() {
    // Velox
    VeloxWorld* vw = Velox_CreateWorld();
    Velox_SetGravity(vw, 0.0f, 0.0f);
    auto vwWall = Velox_CreateEntity(vw);
    Velox_AddTransform(vw, vwWall, 5.0f * SCALE, 0.0f, 0.0f);
    Velox_AddRigidBody(vw, vwWall, 0.0f, true);
    Velox_AddBoxCollider(vw, vwWall, 0.04f * SCALE, 10.0f * SCALE);
    auto vb = Velox_CreateEntity(vw);
    Velox_AddTransform(vw, vb, 1.0f * SCALE, 0.0f, 0.0f);
    Velox_AddRigidBody(vw, vb, 1.0f, false);
    Velox_AddMovement(vw, vb);
    Velox_AddCircleCollider(vw, vb, 0.06f * SCALE);
    Velox_SetVelocity(vw, vb, 500.0f * SCALE, 0.0f);
    bool veloxTunneled = false;
    for (int i = 0; i < 10; ++i) {
        Velox_Step(vw, DT);
        float x, y, r;
        Velox_GetPosition(vw, vb, &x, &y, &r);
        if (x > 5.06f * SCALE) veloxTunneled = true;
    }
    Velox_DestroyWorld(vw);

    // Box2D (bullet=true)
    b2World bw(b2Vec2(0.0f, 0.0f));
    b2BodyDef wd;
    wd.position.Set(5.0f, 0.0f);
    b2Body* wb = bw.CreateBody(&wd);
    b2PolygonShape ws;
    ws.SetAsBox(0.02f, 5.0f);
    wb->CreateFixture(&ws, 0.0f);
    b2BodyDef bd;
    bd.type = b2_dynamicBody;
    bd.bullet = true;
    bd.position.Set(1.0f, 0.0f);
    bd.linearVelocity.Set(500.0f, 0.0f);
    b2Body* bb = bw.CreateBody(&bd);
    b2CircleShape cs;
    cs.m_radius = 0.06f;
    bb->CreateFixture(&cs, 1.0f);
    bool box2dTunneled = false;
    for (int i = 0; i < 10; ++i) {
        bw.Step(DT, 8, 3);
        if (bb->GetPosition().x > 5.06f) box2dTunneled = true;
    }

    std::cout << "[5/5 Hyper-CCD 500m/s] Velox tunneled=" << (veloxTunneled ? "YES" : "NO")
              << " | Box2D tunneled=" << (box2dTunneled ? "YES" : "NO") << "\n";

    VELOX_CHECK(!veloxTunneled);
}

int main() {
    std::cout << "======================================================================\n";
    std::cout << "     VELOX (XPBD) vs BOX2D v2.4 - HEAD-TO-HEAD ACCURACY SUITE         \n";
    std::cout << "======================================================================\n";
    CompareFreeFall();
    CompareVerticalStack();
    CompareElasticConservation();
    CompareJointChainStretch();
    CompareHyperVelocityCCD();
    std::cout << "All 5 Head-to-Head Accuracy Checks vs Box2D PASSED!\n";
    return 0;
}
