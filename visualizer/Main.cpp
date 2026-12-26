
#define NOGDI
#define NOUSER
#define NOMINMAX
#include <windows.h>
#include <psapi.h>

// Undefine Windows macros that conflict with Raylib
#undef DrawText
#undef CloseWindow
#undef ShowCursor
#undef Rectangle
#undef PlaySound
#undef LoadImage
#undef DrawTextEx
#undef near
#undef far

#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#include <velox/VeloxAPI.h>
#include <velox/Velox3DAPI.h>
#include <vector>
#include <iostream>
#include <string>
#include <deque>
#include <chrono>

#if defined(_WIN32)
static size_t GetProcessWorkingSet() {
    PROCESS_MEMORY_COUNTERS_EX pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS*)&pmc, sizeof(pmc))) {
        return pmc.WorkingSetSize;
    }
    return 0;
}
#else
static size_t GetProcessWorkingSet() { return 0; }
#endif

struct VisualEntity {
    Velox::EntityID id;
    Color color;
    float radius; // For circles
    float width, height; // For boxes
    int type; // 0 = Circle, 1 = Box, 2 = ForceField (visual only)
    float spawnTime; // Time when entity was spawned
    bool isProjectile = false; // Flag for projectile behavior cleanup
    const char* label; // Label for force fields
};

struct VisualEntity3D {
    Velox::EntityID id;
    Color color;
    Vector3 size; // halfExtents (x, y, z) or radius (x)
    int type; // 0 = Sphere, 1 = Box
};

struct VisualJoint3D {
    Velox::EntityID idA, idB;
    Color color;
};

struct VisualSoftBody3D {
    std::vector<Velox::EntityID> nodes;
    std::vector<int> indices; // Triangles (groups of 3)
    Color color;
    bool isDoubleSided = true;
};

static VeloxWorld3D* g_world3D = nullptr;
static std::vector<VisualEntity3D> g_entities3D;
static std::vector<VisualJoint3D> g_joints3D;
static std::vector<VisualSoftBody3D> g_softBodies3D;
static Camera3D g_camera3D{};

// Global Interactive State
static float g_gravAngle = 1.5708f;
static bool g_raycast3DHit = false;
static Vector3 g_raycast3DStart = {0,0,0};
static Vector3 g_raycast3DHitPt = {0,0,0};
static Vector3 g_raycast3DNormal = {0,0,0};

// --- Scene Management ---
enum class EngineMode {
    Mode2D,
    Mode3D
};

enum class SceneType2D {
    BouncingBalls = 0,
    ForceFieldDemo,
    OscillationDemo,
    ProjectileDemo,
    GravityDemo,
    JointDemo,
    SandboxDemo,
    ChainDemo,
    RaycastDemo,
    RevolutePrismaticDemo,
    CCDShowcase,
    SleepingShowcase,
    SoftBodySandbox,
    SoftBodyFunnel,
    SoftBodyStacking,
    BuoyancyWaterTank,
    ChaosDestruction,
    RagdollNetwork
};

enum class SceneType3D {
    Pyramid3D = 0,
    Spheres3D,
    Ragdoll3D,
    Raycast3D,
    ChaosDestruction3D,
    Dominos3D,
    SoftBody3D,
    Buoyancy3D
};

EngineMode currentMode = EngineMode::Mode2D;
SceneType2D currentScene2D = SceneType2D::BouncingBalls;
SceneType3D currentScene3D = SceneType3D::Pyramid3D;
bool sceneChanged = true;

// UI State
bool isDropdownOpen = false;
int selectedItem2D = 0;
int selectedItem3D = 0;

const char* sceneNames2D[] = {
    "Bouncing Balls",
    "Force Field Demo",
    "Oscillation Demo",
    "Projectile Demo",
    "Gravity Direction Demo",
    "Distance Joint Demo",
    "Convex Polygons & Motors Sandbox",
    "Chain Shapes Showcase",
    "Raycast Queries Showcase",
    "Revolute & Prismatic & Gear & Pulley",
    "CCD vs Tunneling Showcase",
    "Sleeping & Activation Showcase",
    "Soft Body Sandbox Demos",
    "Soft Body Funnel & Squeeze Showcase",
    "Soft Body Stacking & Loads Showcase",
    "Buoyancy & Floating Boats Showcase",
    "1,000-Body Chaos & Destruction Sandbox",
    "Articulated Ragdoll Network Showcase"
};

const char* hotkeys2D[] = {
    "1", "2", "3", "4", "5", "6", "7", "8", "9", "0",
    "Q", "W", "E", "R", "T", "Y", "U", "I"
};

const char* sceneNames3D[] = {
    "3D Cube Stacking Pyramid (1,000 Cubes)",
    "3D Spheres & Chaos Swarm (120 Spheres)",
    "3D Articulated Ragdolls & Chains",
    "3D Interactive Laser Raycast",
    "3D Chaos & Wrecking Ball Destruction",
    "3D Domino Cascade Chain Reaction",
    "3D Soft Body Mesh & Jelly Cubes",
    "3D Buoyancy Fluid Water Tank"
};

const char* hotkeys3D[] = {
    "1", "2", "3", "4", "5", "6", "7", "8"
};

void AddScreenBoundaries(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    float wallThickness = 40.0f;
    struct WallDef { float x, y, w, h; };
    WallDef walls[] = {
        {screenWidth/2.0f, wallThickness/2.0f, (float)screenWidth, wallThickness}, // Top
        {screenWidth/2.0f, screenHeight - wallThickness/2.0f, (float)screenWidth, wallThickness}, // Bottom
        {wallThickness/2.0f, screenHeight/2.0f, wallThickness, (float)screenHeight - 2*wallThickness}, // Left
        {screenWidth - wallThickness/2.0f, screenHeight/2.0f, wallThickness, (float)screenHeight - 2*wallThickness} // Right
    };

    for (const auto& w : walls) {
        auto id = Velox_CreateEntity(world);
        Velox_AddTransform(world, id, w.x, w.y, 0.0f);
        Velox_AddRigidBody(world, id, 0.0f, true); // Static
        Velox_AddMovement(world, id);
        Velox_AddBoxCollider(world, id, w.w, w.h);
        
        VisualEntity ve;
        ve.id = id; ve.color = GRAY; ve.type = 1; ve.width = w.w; ve.height = w.h;
        entities.push_back(ve);
    }
}

void SetupBouncingBalls(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    float wallThickness = 20.0f;
    
    // 1. Walls (Visible Frame)
    struct WallDef { float x, y, w, h; };
    WallDef walls[] = {
        {screenWidth/2.0f, wallThickness/2.0f, (float)screenWidth, wallThickness}, // Top
        {screenWidth/2.0f, screenHeight - wallThickness/2.0f, (float)screenWidth, wallThickness}, // Bottom
        {wallThickness/2.0f, screenHeight/2.0f, wallThickness, (float)screenHeight - 2*wallThickness}, // Left
        {screenWidth - wallThickness/2.0f, screenHeight/2.0f, wallThickness, (float)screenHeight - 2*wallThickness} // Right
    };

    for (const auto& w : walls) {
        auto id = Velox_CreateEntity(world);
        Velox_AddTransform(world, id, w.x, w.y, 0.0f);
        Velox_AddRigidBody(world, id, 0.0f, true); // Static
        Velox_AddMovement(world, id);
        Velox_AddBoxCollider(world, id, w.w, w.h);
        Velox_AddPhysicalMaterial(world, id, 0.0f, 0.0f, 1.0f); // 1.0 Restitution wall
        
        VisualEntity ve;
        ve.id = id; ve.color = WHITE; ve.type = 1; ve.width = w.w; ve.height = w.h;
        entities.push_back(ve);
    }

    // Set Zero Gravity for perpetual pure kinetic bouncing gas in all directions
    Velox_SetGravity(world, 0.0f, 0.0f);

    // 2. Dynamic Balls - Constant speed (100% elastic, 0 damping, 0 friction)
    for (int i = 0; i < 2; ++i) {
        auto id = Velox_CreateEntity(world);
        float startX = (i == 0) ? screenWidth * 0.35f : screenWidth * 0.65f;
        float startY = screenHeight * 0.3f;

        Velox_AddTransform(world, id, startX, startY, 0.0f);
        Velox_AddRigidBody(world, id, 1.0f, false);
        Velox_AddMovement(world, id);
        Velox_AddCircleCollider(world, id, 20.0f);
        // Pure elastic (1.0 Restitution, 0 friction) for permanent constant speed
        Velox_AddPhysicalMaterial(world, id, 0.0f, 0.0f, 1.0f);
        float vx = (i == 0) ? 500.0f : -520.0f;
        float vy = (i == 0) ? 480.0f : -460.0f;
        Velox_SetVelocity(world, id, vx, vy);
        Velox_SetDamping(world, id, 0.0f, 0.0f);

        VisualEntity ve;
        ve.id = id; ve.color = (i == 0) ? MAROON : DARKBLUE; ve.type = 0; ve.radius = 20.0f;
        entities.push_back(ve);
    }

    // 3. Static Obstacles
    struct Obstacle { float x, y, r; };
    Obstacle obstacles[] = {
        {screenWidth * 0.25f, screenHeight * 0.25f, 40.0f},
        {screenWidth * 0.75f, screenHeight * 0.25f, 40.0f},
        {screenWidth * 0.25f, screenHeight * 0.75f, 40.0f},
        {screenWidth * 0.75f, screenHeight * 0.75f, 40.0f},
        {screenWidth * 0.5f, screenHeight * 0.5f, 60.0f}
    };
    for (const auto& obs : obstacles) {
        auto id = Velox_CreateEntity(world);
        Velox_AddTransform(world, id, obs.x, obs.y, 0.0f);
        Velox_AddRigidBody(world, id, 0.0f, true);
        Velox_AddMovement(world, id);
        Velox_AddCircleCollider(world, id, obs.r);
        Velox_AddPhysicalMaterial(world, id, 0.0f, 0.0f, 1.0f); // 1.0 Restitution obstacle
        VisualEntity ve; ve.id = id; ve.color = GRAY; ve.type = 0; ve.radius = obs.r;
        entities.push_back(ve);
    }
}

// Spawner State (not needed for Force Field Demo, but keep for compatibility)
float spawnTimer = 0.0f;
float spawnInterval = 0.1f;
int maxBalls = 150;
float gameTime = 0.0f; // Track elapsed time

void SetupForceFieldDemo(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    float centerX = screenWidth / 2.0f;
    float centerY = screenHeight / 2.0f;
    float offsetX = 250.0f;
    float offsetY = 200.0f;
    
    // Create 4 Force Fields in a 2x2 grid
    struct ForceFieldDef { float x, y; int type; Color color; const char* name; };
    ForceFieldDef fields[] = {
        {centerX - offsetX, centerY - offsetY, 0, Fade(BLUE, 0.3f), "Inward"},      // Top-Left
        {centerX + offsetX, centerY - offsetY, 1, Fade(RED, 0.3f), "Outward"},      // Top-Right
        {centerX - offsetX, centerY + offsetY, 2, Fade(GREEN, 0.3f), "Clockwise"},  // Bottom-Left
        {centerX + offsetX, centerY + offsetY, 3, Fade(YELLOW, 0.3f), "AntiClockwise"} // Bottom-Right
    };

    for (const auto& f : fields) {
        auto id = Velox_CreateEntity(world);
        Velox_AddTransform(world, id, f.x, f.y, 0.0f);
        Velox_AddForceField(world, id, f.type, 5000.0f, 150.0f); // Strength 1500, Radius 150
        
        VisualEntity ve;
        ve.id = id;
        ve.color = f.color;
        ve.type = 2; // ForceField visual
        ve.radius = 150.0f;
        ve.spawnTime = 0.0f; // Force fields don't expire
        ve.label = f.name; // Store the label
        entities.push_back(ve);
    }
    
    // Reset game time
    gameTime = 0.0f;
}

void SetupOscillationDemo(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    // World is already reset by main loop

    // 1. Horizontal Oscillation (Red)
    auto id1 = Velox_CreateEntity(world);
    Velox_AddTransform(world, id1, screenWidth * 0.25f, screenHeight * 0.5f, 0.0f);
    Velox_AddRigidBody(world, id1, 1.0f, true); // Static body, moved by oscillation
    Velox_AddCircleCollider(world, id1, 20.0f);
    Velox_AddOscillation(world, id1, 1.0f, 0.0f, 100.0f, 2.0f); // X-axis, Amp 100, Freq 2
    
    VisualEntity ve1; ve1.id = id1; ve1.color = RED; ve1.type = 0; ve1.radius = 20.0f;
    entities.push_back(ve1);

    // 2. Vertical Oscillation (Green)
    auto id2 = Velox_CreateEntity(world);
    Velox_AddTransform(world, id2, screenWidth * 0.5f, screenHeight * 0.5f, 0.0f);
    Velox_AddRigidBody(world, id2, 1.0f, true);
    Velox_AddCircleCollider(world, id2, 20.0f);
    Velox_AddOscillation(world, id2, 0.0f, 1.0f, 100.0f, 3.0f); // Y-axis, Amp 100, Freq 3
    
    VisualEntity ve2; ve2.id = id2; ve2.color = GREEN; ve2.type = 0; ve2.radius = 20.0f;
    entities.push_back(ve2);

    // 3. Diagonal Oscillation (Blue)
    auto id3 = Velox_CreateEntity(world);
    Velox_AddTransform(world, id3, screenWidth * 0.75f, screenHeight * 0.5f, 0.0f);
    Velox_AddRigidBody(world, id3, 1.0f, true);
    Velox_AddCircleCollider(world, id3, 20.0f);
    Velox_AddOscillation(world, id3, 1.0f, 1.0f, 100.0f, 1.5f); // Diagonal, Amp 100, Freq 1.5
    
    VisualEntity ve3; ve3.id = id3; ve3.color = BLUE; ve3.type = 0; ve3.radius = 20.0f;
    entities.push_back(ve3);
}

void SetupProjectileDemo(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);

    // Native Directional Gravity
    Velox_SetGravity(world, 0.0f, 980.0f);

    // Targets (Stack of responsive boxes on the ground floor - placed cleanly in view)
    float startX = 660.0f;
    float boxSize = 36.0f;
    float startY = screenHeight - 20.0f - (boxSize * 0.5f); // bottom boundary top surface
    
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 3; ++j) {
            auto boxId = Velox_CreateEntity(world);
            Velox_AddTransform(world, boxId, startX + j * (boxSize + 4.0f), startY - i * (boxSize + 4.0f), 0.0f);
            Velox_AddRigidBody(world, boxId, 0.75f, false);
            Velox_AddMovement(world, boxId);
            Velox_AddBoxCollider(world, boxId, boxSize, boxSize);
            // Box Material: Moderate Friction, Light Bounce
            Velox_AddPhysicalMaterial(world, boxId, 0.6f, 0.5f, 0.2f);
            Velox_SetDamping(world, boxId, 0.05f, 0.05f);

            VisualEntity boxVe; boxVe.id = boxId; boxVe.color = ORANGE; boxVe.type = 1; boxVe.width = boxSize; boxVe.height = boxSize;
            entities.push_back(boxVe);
        }
    }
}

// ============================================================
// SCENE: Gravity Direction Demo
// Showcases the new Velox_SetGravity directional gravity API.
// Balls fall in the direction the user controls (WASD / Arrows / Auto-rotate).
// The gravity arrow rotates in real-time.
// ============================================================
void SetupGravityDemo(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    // Walls (closed arena)
    float wallThickness = 20.0f;
    struct WallDef { float x, y, w, h; };
    WallDef walls[] = {
        {screenWidth/2.0f, wallThickness/2.0f,             (float)screenWidth, wallThickness},
        {screenWidth/2.0f, screenHeight - wallThickness/2.0f, (float)screenWidth, wallThickness},
        {wallThickness/2.0f, screenHeight/2.0f,            wallThickness, (float)screenHeight - 2*wallThickness},
        {screenWidth - wallThickness/2.0f, screenHeight/2.0f, wallThickness, (float)screenHeight - 2*wallThickness}
    };
    for (const auto& w : walls) {
        auto id = Velox_CreateEntity(world);
        Velox_AddTransform(world, id, w.x, w.y, 0.0f);
        Velox_AddRigidBody(world, id, 0.0f, true);
        Velox_AddMovement(world, id);
        Velox_AddBoxCollider(world, id, w.w, w.h);
        VisualEntity ve; ve.id = id; ve.color = DARKGRAY; ve.type = 1; ve.width = w.w; ve.height = w.h;
        entities.push_back(ve);
    }

    // Scatter a mix of circles and boxes
    Color palette[] = {
        {255, 80,  80,  255}, {80,  180, 255, 255}, {80,  255, 140, 255},
        {255, 200, 60,  255}, {200, 80,  255, 255}, {255, 130, 30,  255},
        {60,  220, 220, 255}, {255, 80,  180, 255}, {160, 255, 80,  255},
    };
    int numPalette = sizeof(palette) / sizeof(palette[0]);

    for (int i = 0; i < 18; ++i) {
        auto id = Velox_CreateEntity(world);
        float x = 100.0f + (float)(i % 6) * 180.0f;
        float y = 100.0f + (float)(i / 6) * 160.0f;
        Velox_AddTransform(world, id, x, y, 0.0f);
        Velox_AddRigidBody(world, id, 1.0f, false);
        Velox_AddMovement(world, id);
        Velox_SetDamping(world, id, 0.01f, 0.02f);
        Velox_AddPhysicalMaterial(world, id, 0.3f, 0.2f, 0.6f);

        VisualEntity ve; ve.id = id; ve.color = palette[i % numPalette];
        if (i % 3 == 0) {
            Velox_AddBoxCollider(world, id, 36.0f, 36.0f);
            ve.type = 1; ve.width = 36.0f; ve.height = 36.0f;
        } else {
            Velox_AddCircleCollider(world, id, 18.0f);
            ve.type = 0; ve.radius = 18.0f;
        }
        entities.push_back(ve);
    }

    g_gravAngle = 1.5708f;
    Velox_SetGravity(world, 0.0f, 980.0f);
}

// ============================================================
// SCENE: Distance Joint Demo
// Showcases JointComponent XPBD constraints:
//  - A hanging pendulum chain
//  - A swinging double-pendulum
//  - A Newton's cradle style row
// ============================================================

// We keep joint metadata so we can draw them as lines
struct JointVisual {
    Velox::EntityID idA;
    Velox::EntityID idB;
    Color color;
};
std::vector<JointVisual> g_jointVisuals;

struct SoftBodyVisual {
    Velox::EntityID managerId;
    std::vector<Velox::EntityID> nodes;
    Color color;
};
std::vector<SoftBodyVisual> g_softBodyVisuals;

void SetupJointDemo(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_jointVisuals.clear();

    Velox_SetGravity(world, 0.0f, 980.0f);

    // --- 1. Hanging Pendulum Chain (center-left) ---
    {
        // Static anchor point at top
        float anchorX = screenWidth * 0.25f;
        float anchorY = 80.0f;
        auto anchorId = Velox_CreateEntity(world);
        Velox_AddTransform(world, anchorId, anchorX, anchorY, 0.0f);
        Velox_AddRigidBody(world, anchorId, 0.0f, true);
        Velox_AddMovement(world, anchorId);
        Velox_AddCircleCollider(world, anchorId, 8.0f);
        VisualEntity anchorVe; anchorVe.id = anchorId; anchorVe.color = WHITE;
        anchorVe.type = 0; anchorVe.radius = 8.0f;
        entities.push_back(anchorVe);

        Velox::EntityID prevId = anchorId;
        float segLen = 60.0f;
        Color chainColors[] = {
            {255, 100, 100, 255}, {255, 180, 60, 255}, {80, 200, 255, 255},
            {160, 80, 255, 255}, {80, 240, 140, 255}
        };
        for (int i = 0; i < 5; ++i) {
            auto linkId = Velox_CreateEntity(world);
            float lx = anchorX + 20.0f * (float)i; // slight offset for pendulum swing
            float ly = anchorY + segLen * (float)(i + 1);
            Velox_AddTransform(world, linkId, lx, ly, 0.0f);
            Velox_AddRigidBody(world, linkId, 1.0f, false);
            Velox_AddMovement(world, linkId);
            Velox_AddCircleCollider(world, linkId, 12.0f);
            Velox_SetDamping(world, linkId, 0.1f, 0.1f);
            Velox_AddPhysicalMaterial(world, linkId, 0.3f, 0.2f, 0.2f);

            VisualEntity ve; ve.id = linkId; ve.color = chainColors[i];
            ve.type = 0; ve.radius = 12.0f;
            entities.push_back(ve);

            // Correct API call: anchors are (0,0) (centers of bodies), targetDistance, compliance
            Velox_AddDistanceJoint(world, prevId, linkId, 0.0f, 0.0f, 0.0f, 0.0f, segLen, 0.0f);
            g_jointVisuals.push_back({prevId, linkId, Fade(WHITE, 0.5f)});
            prevId = linkId;
        }
    }

    // --- 2. Double Pendulum (center) ---
    {
        float anchorX = screenWidth * 0.5f;
        float anchorY = 80.0f;
        auto anchorId = Velox_CreateEntity(world);
        Velox_AddTransform(world, anchorId, anchorX, anchorY, 0.0f);
        Velox_AddRigidBody(world, anchorId, 0.0f, true);
        Velox_AddMovement(world, anchorId);
        Velox_AddCircleCollider(world, anchorId, 8.0f);
        VisualEntity anchorVe; anchorVe.id = anchorId; anchorVe.color = WHITE;
        anchorVe.type = 0; anchorVe.radius = 8.0f;
        entities.push_back(anchorVe);

        // Bob 1 - offset for chaotic initial condition
        auto bob1Id = Velox_CreateEntity(world);
        Velox_AddTransform(world, bob1Id, anchorX + 90.0f, anchorY + 130.0f, 0.0f);
        Velox_AddRigidBody(world, bob1Id, 2.0f, false);
        Velox_AddMovement(world, bob1Id);
        Velox_AddCircleCollider(world, bob1Id, 18.0f);
        Velox_SetDamping(world, bob1Id, 0.005f, 0.005f);
        Velox_AddPhysicalMaterial(world, bob1Id, 0.1f, 0.05f, 0.1f);
        VisualEntity ve1; ve1.id = bob1Id; ve1.color = {255, 120, 50, 255};
        ve1.type = 0; ve1.radius = 18.0f;
        entities.push_back(ve1);

        // Bob 2
        auto bob2Id = Velox_CreateEntity(world);
        Velox_AddTransform(world, bob2Id, anchorX + 120.0f, anchorY + 270.0f, 0.0f);
        Velox_AddRigidBody(world, bob2Id, 1.5f, false);
        Velox_AddMovement(world, bob2Id);
        Velox_AddCircleCollider(world, bob2Id, 14.0f);
        Velox_SetDamping(world, bob2Id, 0.005f, 0.005f);
        Velox_AddPhysicalMaterial(world, bob2Id, 0.1f, 0.05f, 0.1f);
        VisualEntity ve2; ve2.id = bob2Id; ve2.color = {80, 180, 255, 255};
        ve2.type = 0; ve2.radius = 14.0f;
        entities.push_back(ve2);

        Velox_AddDistanceJoint(world, anchorId, bob1Id, 0.0f, 0.0f, 0.0f, 0.0f, 150.0f, 0.0f);
        Velox_AddDistanceJoint(world, bob1Id,   bob2Id, 0.0f, 0.0f, 0.0f, 0.0f, 150.0f, 0.0f);
        g_jointVisuals.push_back({anchorId, bob1Id, {255, 120, 50, 200}});
        g_jointVisuals.push_back({bob1Id, bob2Id, {80, 180, 255, 200}});
    }

    // --- 3. Newton's Cradle (right side) ---
    {
        float anchorX = screenWidth * 0.78f;
        float anchorY = 80.0f;
        float spacing = 30.0f;
        float armLen  = 200.0f;
        int   numBalls = 5;

        // Top bar (static anchor strip)
        auto barId = Velox_CreateEntity(world);
        float barW = spacing * (numBalls - 1) + 40.0f;
        Velox_AddTransform(world, barId, anchorX, anchorY - 10.0f, 0.0f);
        Velox_AddRigidBody(world, barId, 0.0f, true);
        Velox_AddMovement(world, barId);
        Velox_AddBoxCollider(world, barId, barW, 12.0f);
        VisualEntity barVe; barVe.id = barId; barVe.color = GRAY; barVe.type = 1;
        barVe.width = barW; barVe.height = 12.0f;
        entities.push_back(barVe);

        // Anchor pivot entities (static)
        std::vector<Velox::EntityID> pivots;
        for (int i = 0; i < numBalls; ++i) {
            float px = anchorX - spacing * (numBalls - 1) * 0.5f + spacing * i;
            auto pivId = Velox_CreateEntity(world);
            Velox_AddTransform(world, pivId, px, anchorY, 0.0f);
            Velox_AddRigidBody(world, pivId, 0.0f, true);
            Velox_AddMovement(world, pivId);
            Velox_AddCircleCollider(world, pivId, 3.0f);
            VisualEntity pVe; pVe.id = pivId; pVe.color = WHITE; pVe.type = 0; pVe.radius = 3.0f;
            entities.push_back(pVe);
            pivots.push_back(pivId);
        }

        // Ball entities — leftmost pulled aside
        Color ballColor = {255, 220, 50, 255};
        for (int i = 0; i < numBalls; ++i) {
            float px = anchorX - spacing * (numBalls - 1) * 0.5f + spacing * i;
            float bx = (i == 0) ? px - 120.0f : px;  // pull left ball aside
            float by = anchorY + armLen;
            auto ballId = Velox_CreateEntity(world);
            Velox_AddTransform(world, ballId, bx, by, 0.0f);
            Velox_AddRigidBody(world, ballId, 1.0f, false);
            Velox_AddMovement(world, ballId);
            Velox_AddCircleCollider(world, ballId, 13.0f);
            Velox_SetDamping(world, ballId, 0.005f, 0.005f);
            Velox_AddPhysicalMaterial(world, ballId, 0.05f, 0.01f, 0.95f); // Very elastic
            VisualEntity bVe; bVe.id = ballId; bVe.color = ballColor;
            bVe.type = 0; bVe.radius = 13.0f;
            entities.push_back(bVe);

            Velox_AddDistanceJoint(world, pivots[i], ballId, 0.0f, 0.0f, 0.0f, 0.0f, armLen, 0.0f);
            g_jointVisuals.push_back({pivots[i], ballId, Fade(LIGHTGRAY, 0.7f)});
        }
    }
}

// ============================================================
// SCENE: Advanced Features Sandbox (Polygons, Chains, Motors, Raycasts)
// ============================================================
struct SandboxShapeInfo {
    Velox::EntityID id;
    int type; // 0 = Circle, 1 = Box, 2 = Polygon, 3 = Chain
    Color color;
    std::vector<Vector2> pts; // local verts for drawing
};
std::vector<SandboxShapeInfo> g_sandboxShapes;

// Shared Raycast hit values to draw
bool g_raycastHit = false;
Vector2 g_raycastStart = { 0, 0 };
Vector2 g_raycastEnd = { 0, 0 };
Vector2 g_raycastHitPt = { 0, 0 };
Vector2 g_raycastNormal = { 0, 0 };
float g_raycastFrac = 0.0f;

void SetupSandboxDemo(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_sandboxShapes.clear();
    g_jointVisuals.clear();

    Velox_SetGravity(world, 0.0f, 900.0f);

    // Motorized Joint Carousel (swings a polygon blade around a static point)
    float pivotX = screenWidth * 0.5f;
    float pivotY = screenHeight * 0.35f;

    auto motorAnchorId = Velox_CreateEntity(world);
    Velox_AddTransform(world, motorAnchorId, pivotX, pivotY, 0.0f);
    Velox_AddRigidBody(world, motorAnchorId, 0.0f, true);
    Velox_AddMovement(world, motorAnchorId);
    Velox_AddCircleCollider(world, motorAnchorId, 10.0f);
    g_sandboxShapes.push_back({motorAnchorId, 0, WHITE, {}});

    auto bladeId = Velox_CreateEntity(world);
    Velox_AddTransform(world, bladeId, pivotX + 100.0f, pivotY, 0.0f);
    Velox_AddRigidBody(world, bladeId, 1.5f, false);
    Velox_AddMovement(world, bladeId);
    Velox_SetDamping(world, bladeId, 0.02f, 0.02f);

    // Add a custom triangular polygon collider (3 vertices)
    float pxVertsX[] = { -60.0f, 60.0f, 0.0f };
    float pxVertsY[] = { -20.0f, -20.0f, 30.0f };
    Velox_AddPolygonCollider(world, bladeId, pxVertsX, pxVertsY, 3);
    
    std::vector<Vector2> bladeLocal;
    bladeLocal.push_back({-60.0f, -20.0f});
    bladeLocal.push_back({60.0f, -20.0f});
    bladeLocal.push_back({0.0f, 30.0f});
    g_sandboxShapes.push_back({bladeId, 2, VIOLET, bladeLocal});

    // Create joint
    auto jointId = Velox_CreateEntity(world);
    Velox_AddDistanceJoint(world, motorAnchorId, bladeId, 0.0f, 0.0f, -100.0f, 0.0f, 100.0f, 0.0f);
    g_jointVisuals.push_back({motorAnchorId, bladeId, LIGHTGRAY});

    // Enable motor to spin the blade
    Velox_SetJointMotor(world, jointId, true, 2.5f, 20.0f); // 2.5 rad/s target speed

    // Spawn static ground box so they don't fall forever in this demo
    auto groundBox = Velox_CreateEntity(world);
    Velox_AddTransform(world, groundBox, screenWidth * 0.5f, screenHeight - 40.0f, 0.0f);
    Velox_AddRigidBody(world, groundBox, 0.0f, true);
    Velox_AddMovement(world, groundBox);
    Velox_AddBoxCollider(world, groundBox, screenWidth - 100.0f, 25.0f);
    Velox_AddPhysicalMaterial(world, groundBox, 0.5f, 0.3f, 0.85f); // High bounce ground
    
    std::vector<Vector2> groundLocal = {
        {-(screenWidth - 100.0f)*0.5f, -12.5f},
        {(screenWidth - 100.0f)*0.5f, -12.5f},
        {(screenWidth - 100.0f)*0.5f, 12.5f},
        {-(screenWidth - 100.0f)*0.5f, 12.5f}
    };
    g_sandboxShapes.push_back({groundBox, 2, GRAY, groundLocal});

    // Falling convex polygons (Pentagons/Triangles)
    Color palette[] = { RED, ORANGE, GOLD, GREEN, BLUE, MAGENTA };
    for (int i = 0; i < 4; ++i) {
        auto polyId = Velox_CreateEntity(world);
        Velox_AddTransform(world, polyId, screenWidth * 0.25f + i * 160.0f, 100.0f, 0.5f * i);
        Velox_AddRigidBody(world, polyId, 1.0f, false);
        Velox_AddMovement(world, polyId);
        Velox_SetDamping(world, polyId, 0.005f, 0.005f);
        Velox_AddPhysicalMaterial(world, polyId, 0.3f, 0.2f, 0.85f); // Energetic bouncy restitution

        // Pentagon (5 vertices)
        float pX[5], pY[5];
        std::vector<Vector2> localVerts;
        float r = 25.0f;
        for (int v = 0; v < 5; ++v) {
            float angle = (float)v * (2.0f * PI / 5.0f);
            pX[v] = std::cos(angle) * r;
            pY[v] = std::sin(angle) * r;
            localVerts.push_back({pX[v], pY[v]});
        }
        Velox_AddPolygonCollider(world, polyId, pX, pY, 5);
        g_sandboxShapes.push_back({polyId, 2, palette[i % 6], localVerts});
    }
}

void SetupChainDemo(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_sandboxShapes.clear();
    g_jointVisuals.clear();

    Velox_SetGravity(world, 0.0f, 900.0f);

    // Create static sinusoidal chain floor
    auto chainId = Velox_CreateEntity(world);
    Velox_AddTransform(world, chainId, 0.0f, 0.0f, 0.0f);
    Velox_AddRigidBody(world, chainId, 0.0f, true);
    Velox_AddMovement(world, chainId);

    std::vector<float> cx, cy;
    std::vector<Vector2> chainPts;
    int numPts = 30;
    for (int i = 0; i < numPts; ++i) {
        float x = (screenWidth / (float)(numPts - 1)) * i;
        float y = screenHeight * 0.7f + std::sin(i * 0.5f) * 60.0f;
        cx.push_back(x);
        cy.push_back(y);
        chainPts.push_back({x, y});
    }
    Velox_AddChainCollider(world, chainId, cx.data(), cy.data(), numPts);
    g_sandboxShapes.push_back({chainId, 3, SKYBLUE, chainPts});

    // Dynamic circles and boxes rolling down chain
    Color palette[] = { RED, ORANGE, GOLD, GREEN, BLUE, MAGENTA };
    for (int i = 0; i < 6; ++i) {
        auto ballId = Velox_CreateEntity(world);
        Velox_AddTransform(world, ballId, 120.0f + i * 90.0f, 100.0f, 0.0f);
        Velox_AddRigidBody(world, ballId, 1.0f, false);
        Velox_AddMovement(world, ballId);
        Velox_AddCircleCollider(world, ballId, 14.0f);
        Velox_AddPhysicalMaterial(world, ballId, 0.1f, 0.05f, 0.7f);
        g_sandboxShapes.push_back({ballId, 0, palette[i % 6], {}});
    }

    // Dynamic boxes interacting with wavy chain
    for (int i = 0; i < 4; ++i) {
        auto boxId = Velox_CreateEntity(world);
        Velox_AddTransform(world, boxId, 680.0f + i * 100.0f, 80.0f, 0.4f * i);
        Velox_AddRigidBody(world, boxId, 1.0f, false);
        Velox_AddMovement(world, boxId);
        Velox_AddBoxCollider(world, boxId, 26.0f, 26.0f);
        Velox_AddPhysicalMaterial(world, boxId, 0.3f, 0.2f, 0.5f);
        
        std::vector<Vector2> bLocal = {
            {-13.0f, -13.0f}, {13.0f, -13.0f}, {13.0f, 13.0f}, {-13.0f, 13.0f}
        };
        g_sandboxShapes.push_back({boxId, 2, palette[(i + 3) % 6], bLocal});
    }
}

void SetupRaycastDemo(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_sandboxShapes.clear();
    g_jointVisuals.clear();
    Velox_SetGravity(world, 0.0f, 0.0f); // Zero gravity for static geometric raycast showcase

    // Targets to raycast against: circles and boxes scattered in the scene
    struct TargetDef { float x, y; int type; float r, w, h; Color color; };
    TargetDef targets[] = {
        { screenWidth * 0.35f, screenHeight * 0.35f, 0, 45.0f, 0.0f, 0.0f, GOLD },
        { screenWidth * 0.65f, screenHeight * 0.35f, 1, 0.0f, 70.0f, 70.0f, SKYBLUE },
        { screenWidth * 0.50f, screenHeight * 0.65f, 0, 55.0f, 0.0f, 0.0f, GREEN },
        { screenWidth * 0.75f, screenHeight * 0.65f, 1, 0.0f, 80.0f, 50.0f, ORANGE }
    };

    for (const auto& t : targets) {
        auto id = Velox_CreateEntity(world);
        Velox_AddTransform(world, id, t.x, t.y, 0.0f);
        Velox_AddRigidBody(world, id, 0.0f, true);
        Velox_AddMovement(world, id);
        
        VisualEntity ve;
        ve.id = id;
        ve.color = t.color;
        ve.type = t.type;

        if (t.type == 0) {
            Velox_AddCircleCollider(world, id, t.r);
            ve.radius = t.r;
        } else {
            Velox_AddBoxCollider(world, id, t.w, t.h);
            ve.width = t.w;
            ve.height = t.h;
        }
        entities.push_back(ve);
    }
}

void SetupRevolutePrismaticDemo(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_sandboxShapes.clear();
    g_jointVisuals.clear();

    Velox_SetGravity(world, 0.0f, 980.0f);

    // --- 1. Revolute Joint with Motor & Angular Limits (Top-Left) ---
    {
        float rx = screenWidth * 0.22f;
        float ry = screenHeight * 0.25f;

        auto pin = Velox_CreateEntity(world);
        Velox_AddTransform(world, pin, rx, ry, 0.0f);
        Velox_AddRigidBody(world, pin, 0.0f, true);
        Velox_AddCircleCollider(world, pin, 10.0f);
        VisualEntity pinVe; pinVe.id = pin; pinVe.color = WHITE; pinVe.type = 0; pinVe.radius = 10.0f;
        entities.push_back(pinVe);

        auto arm = Velox_CreateEntity(world);
        Velox_AddTransform(world, arm, rx + 60.0f, ry, 0.0f);
        Velox_AddRigidBody(world, arm, 2.0f, false);
        Velox_AddMovement(world, arm);
        Velox_AddBoxCollider(world, arm, 120.0f, 16.0f);
        VisualEntity armVe; armVe.id = arm; armVe.color = ORANGE; armVe.type = 1; armVe.width = 120.0f; armVe.height = 16.0f;
        entities.push_back(armVe);

        // Revolute Joint: continuous 360 rotation motor (speed=1.5 rad/s, maxTorque=500000.0)
        Velox_AddRevoluteJoint(world, pin, arm, 0.0f, 0.0f, -60.0f, 0.0f, 0.0f, false, 0.0f, 0.0f, true, 1.5f, 500000.0f);
    }

    // --- 2. Prismatic Joint (Slider on track with motor, Top-Right canvas) ---
    {
        float sx = screenWidth * 0.58f;
        float sy = screenHeight * 0.25f;

        auto anchor = Velox_CreateEntity(world);
        Velox_AddTransform(world, anchor, sx, sy, 0.0f);
        Velox_AddRigidBody(world, anchor, 0.0f, true);
        Velox_AddCircleCollider(world, anchor, 8.0f);
        VisualEntity anchVe; anchVe.id = anchor; anchVe.color = WHITE; anchVe.type = 0; anchVe.radius = 8.0f;
        entities.push_back(anchVe);

        auto slider = Velox_CreateEntity(world);
        Velox_AddTransform(world, slider, sx, sy, 0.0f);
        Velox_AddRigidBody(world, slider, 1.5f, false);
        Velox_AddMovement(world, slider);
        Velox_AddBoxCollider(world, slider, 45.0f, 30.0f);
        VisualEntity slidVe; slidVe.id = slider; slidVe.color = SKYBLUE; slidVe.type = 1; slidVe.width = 45.0f; slidVe.height = 30.0f;
        entities.push_back(slidVe);

        // Prismatic along X axis: limits [-120, 120], motor speed=80.0 px/s
        Velox_AddPrismaticJoint(world, anchor, slider, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, true, -120.0f, 120.0f, true, 80.0f, 50.0f);
        g_jointVisuals.push_back({anchor, slider, SKYBLUE});
    }

    // --- 3. Gear Joint coupling two revolute hinges (Bottom-Left canvas) ---
    {
        float g1X = 220.0f;
        float g1Y = 480.0f;
        float g2X = 320.0f;
        float g2Y = 480.0f;

        auto pin1 = Velox_CreateEntity(world);
        Velox_AddTransform(world, pin1, g1X, g1Y, 0.0f);
        Velox_AddRigidBody(world, pin1, 0.0f, true);
        Velox_AddCircleCollider(world, pin1, 10.0f);
        VisualEntity pin1Ve; pin1Ve.id = pin1; pin1Ve.color = WHITE; pin1Ve.type = 0; pin1Ve.radius = 10.0f;
        entities.push_back(pin1Ve);

        auto wheel1 = Velox_CreateEntity(world);
        Velox_AddTransform(world, wheel1, g1X, g1Y, 0.0f);
        Velox_AddRigidBody(world, wheel1, 1.0f, false);
        Velox_AddMovement(world, wheel1);
        Velox_AddCircleCollider(world, wheel1, 45.0f);
        VisualEntity w1Ve; w1Ve.id = wheel1; w1Ve.color = GREEN; w1Ve.type = 0; w1Ve.radius = 45.0f;
        entities.push_back(w1Ve);

        Velox_AddRevoluteJoint(world, pin1, wheel1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, 0.0f, 0.0f, true, 1.2f, 100000.0f);

        auto pin2 = Velox_CreateEntity(world);
        Velox_AddTransform(world, pin2, g2X, g2Y, 0.0f);
        Velox_AddRigidBody(world, pin2, 0.0f, true);
        Velox_AddCircleCollider(world, pin2, 10.0f);
        VisualEntity pin2Ve; pin2Ve.id = pin2; pin2Ve.color = WHITE; pin2Ve.type = 0; pin2Ve.radius = 10.0f;
        entities.push_back(pin2Ve);

        auto wheel2 = Velox_CreateEntity(world);
        Velox_AddTransform(world, wheel2, g2X, g2Y, 0.0f);
        Velox_AddRigidBody(world, wheel2, 1.0f, false);
        Velox_AddMovement(world, wheel2);
        Velox_AddCircleCollider(world, wheel2, 45.0f);
        VisualEntity w2Ve; w2Ve.id = wheel2; w2Ve.color = LIME; w2Ve.type = 0; w2Ve.radius = 45.0f;
        entities.push_back(w2Ve);

        Velox_AddRevoluteJoint(world, pin2, wheel2, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, 0.0f, 0.0f, false, 0.0f, 0.0f);

        // Gear Coupling: B spins in opposite direction (ratio = -1.0)
        Velox_AddGearJoint(world, wheel1, wheel2, -1.0f, 0.0f);
    }

    // --- 4. Pulley Joint (Bottom-Center canvas) ---
    {
        float leftX = 580.0f;
        float rightX = 760.0f;
        float groundY = 420.0f;
        float weightY = 560.0f;

        auto weight1 = Velox_CreateEntity(world);
        Velox_AddTransform(world, weight1, leftX, weightY, 0.0f);
        Velox_AddRigidBody(world, weight1, 2.0f, false);
        Velox_AddMovement(world, weight1);
        Velox_SetFixedRotation(world, weight1, true); // Lock rotation so boxes stay strictly upright
        Velox_AddBoxCollider(world, weight1, 40.0f, 40.0f);
        VisualEntity w1Ve; w1Ve.id = weight1; w1Ve.color = PURPLE; w1Ve.type = 1; w1Ve.width = 40.0f; w1Ve.height = 40.0f;
        entities.push_back(w1Ve);

        auto weight2 = Velox_CreateEntity(world);
        Velox_AddTransform(world, weight2, rightX, weightY, 0.0f);
        Velox_AddRigidBody(world, weight2, 4.0f, false);
        Velox_AddMovement(world, weight2);
        Velox_SetFixedRotation(world, weight2, true); // Lock rotation so boxes stay strictly upright
        Velox_AddBoxCollider(world, weight2, 40.0f, 40.0f);
        VisualEntity w2Ve; w2Ve.id = weight2; w2Ve.color = MAGENTA; w2Ve.type = 1; w2Ve.width = 40.0f; w2Ve.height = 40.0f;
        entities.push_back(w2Ve);

        Velox_AddPulleyJoint(world, weight1, weight2, leftX, groundY, rightX, groundY, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 320.0f, 0.0f);
    }
}

void SetupCCDShowcase(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_sandboxShapes.clear();
    g_jointVisuals.clear();

    Velox_SetGravity(world, 0.0f, 0.0f);

    // Thin wall in the middle
    auto wall = Velox_CreateEntity(world);
    Velox_AddTransform(world, wall, screenWidth * 0.5f, screenHeight * 0.5f, 0.0f);
    Velox_AddRigidBody(world, wall, 0.0f, true);
    Velox_AddMovement(world, wall);
    Velox_AddBoxCollider(world, wall, 15.0f, screenHeight - 200.0f);
    VisualEntity wallVe; wallVe.id = wall; wallVe.color = DARKGRAY; wallVe.type = 1; wallVe.width = 15.0f; wallVe.height = screenHeight - 200.0f;
    entities.push_back(wallVe);

    // High speed bullet (CCD Showcase)
    auto bullet = Velox_CreateEntity(world);
    Velox_AddTransform(world, bullet, 100.0f, screenHeight * 0.5f, 0.0f);
    Velox_AddRigidBody(world, bullet, 1.0f, false);
    Velox_AddMovement(world, bullet);
    Velox_AddCircleCollider(world, bullet, 10.0f);
    Velox_AddPhysicalMaterial(world, bullet, 0.2f, 0.1f, 0.9f);
    Velox_SetVelocity(world, bullet, 35000.0f, 0.0f); // high speed bullet
    
    VisualEntity bulletVe; bulletVe.id = bullet; bulletVe.color = RED; bulletVe.type = 0; bulletVe.radius = 10.0f;
    entities.push_back(bulletVe);
}

void SetupSleepingShowcase(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_sandboxShapes.clear();
    g_jointVisuals.clear();

    Velox_SetGravity(world, 0.0f, 980.0f);

    // Build a stack of boxes
    float boxSize = 35.0f;
    float startX = screenWidth * 0.5f;
    float startY = screenHeight - 20.0f - 20.0f - boxSize/2.0f; // resting directly on bottom boundary floor (startY = 662.5f)

    for (int row = 0; row < 6; ++row) {
        auto box = Velox_CreateEntity(world);
        float bx = startX;
        float by = startY - row * boxSize;
        Velox_AddTransform(world, box, bx, by, 0.0f);
        Velox_AddRigidBody(world, box, 1.0f, false);
        Velox_AddMovement(world, box);
        Velox_AddBoxCollider(world, box, boxSize, boxSize);
        Velox_AddPhysicalMaterial(world, box, 0.9f, 0.8f, 0.0f); // High friction, zero bounce
        Velox_SetDamping(world, box, 0.2f, 0.2f);

        VisualEntity ve; ve.id = box; ve.color = GOLD; ve.type = 1; ve.width = boxSize; ve.height = boxSize;
        entities.push_back(ve);
    }

    // Heavy trigger ball to hit the stack
    auto triggerBall = Velox_CreateEntity(world);
    Velox_AddTransform(world, triggerBall, screenWidth * 0.2f, screenHeight * 0.5f, 0.0f);
    Velox_AddRigidBody(world, triggerBall, 10.0f, false);
    Velox_AddMovement(world, triggerBall);
    Velox_AddCircleCollider(world, triggerBall, 30.0f);
    Velox_SetVelocity(world, triggerBall, 450.0f, -50.0f);
    
    VisualEntity tbVe; tbVe.id = triggerBall; tbVe.color = ORANGE; tbVe.type = 0; tbVe.radius = 30.0f;
    entities.push_back(tbVe);
}

void DrawSoftBodyVisual(VeloxWorld* world, const SoftBodyVisual& sbv) {
    int n = sbv.nodes.size();
    if (n < 3) return;

    std::vector<Vector2> pts(n);
    Vector2 center = {0.0f, 0.0f};

    for (int i = 0; i < n; ++i) {
        float x, y, rot;
        Velox_GetPosition(world, sbv.nodes[i], &x, &y, &rot);
        pts[i] = {x, y};
        center.x += x;
        center.y += y;
    }
    center.x /= n;
    center.y /= n;

    // Draw filled polygon using triangle fan from center
    for (int i = 0; i < n; ++i) {
        int next = (i + 1) % n;
        DrawTriangle(center, pts[i], pts[next], Fade(sbv.color, 0.5f));
    }

    // Draw outline
    for (int i = 0; i < n; ++i) {
        int next = (i + 1) % n;
        DrawLineEx(pts[i], pts[next], 3.0f, sbv.color);
        DrawCircleV(pts[i], 3.5f, WHITE);
    }
}

void SetupSoftBodySandbox(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_softBodyVisuals.clear();
    g_jointVisuals.clear();

    Velox_SetGravity(world, 0.0f, 900.0f);

    // 1. Static obstacles to bounce off
    auto circleObstacle = Velox_CreateEntity(world);
    Velox_AddTransform(world, circleObstacle, screenWidth * 0.3f, screenHeight * 0.65f, 0.0f);
    Velox_AddRigidBody(world, circleObstacle, 0.0f, true);
    Velox_AddMovement(world, circleObstacle);
    Velox_AddCircleCollider(world, circleObstacle, 50.0f);
    entities.push_back({circleObstacle, GRAY, 50.0f, 0.0f, 0.0f, 0, 0.0f, false, nullptr});

    auto boxObstacle = Velox_CreateEntity(world);
    Velox_AddTransform(world, boxObstacle, screenWidth * 0.7f, screenHeight * 0.65f, 0.35f); // Rotated
    Velox_AddRigidBody(world, boxObstacle, 0.0f, true);
    Velox_AddMovement(world, boxObstacle);
    Velox_AddBoxCollider(world, boxObstacle, 160.0f, 40.0f);
    entities.push_back({boxObstacle, GRAY, 0.0f, 160.0f, 40.0f, 1, 0.0f, false, nullptr});

    // 2. Blob soft body (Area preserved)
    auto blob = Velox_CreateSoftBodyBlob(world, screenWidth * 0.3f, screenHeight * 0.25f, 65.0f, 16, 0.04f, 0.05f, 10.0f);
    SoftBodyVisual sbv1;
    sbv1.managerId = blob;
    sbv1.color = SKYBLUE;
    int count = Velox_GetSoftBodyNodeCount(world, blob);
    for (int i = 0; i < count; ++i) {
        sbv1.nodes.push_back(Velox_GetSoftBodyNode(world, blob, i));
    }
    g_softBodyVisuals.push_back(sbv1);

    // 3. Shape matched soft body (Star shape)
    float starVertsX[] = { 0, 20, 65, 30, 45, 0, -45, -30, -65, -20 };
    float starVertsY[] = { -65, -20, -20, 10, 55, 30, 55, 10, -20, -20 };
    int starCount = 10;
    auto star = Velox_CreateSoftBodyShapeMatched(world, screenWidth * 0.7f, screenHeight * 0.25f, starVertsX, starVertsY, starCount, 0.02f, 9.0f);
    SoftBodyVisual sbv2;
    sbv2.managerId = star;
    sbv2.color = LIME;
    int count2 = Velox_GetSoftBodyNodeCount(world, star);
    for (int i = 0; i < count2; ++i) {
        sbv2.nodes.push_back(Velox_GetSoftBodyNode(world, star, i));
    }
    g_softBodyVisuals.push_back(sbv2);
}

void SetupSoftBodyFunnel(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_softBodyVisuals.clear();
    g_jointVisuals.clear();

    Velox_SetGravity(world, 0.0f, 950.0f);

    // Funnel Dimensions
    float wallH = 25.0f;
    float flatW = 380.0f;
    float slopeW = 290.0f;

    // 1. Horizontal Flat Top Left Wall (___) - Shifted out slightly for spacing
    auto leftFlat = Velox_CreateEntity(world);
    Velox_AddTransform(world, leftFlat, screenWidth * 0.5f - 350.0f, screenHeight * 0.22f, 0.0f);
    Velox_AddRigidBody(world, leftFlat, 0.0f, true);
    Velox_AddMovement(world, leftFlat);
    Velox_AddBoxCollider(world, leftFlat, flatW, wallH);
    Velox_AddPhysicalMaterial(world, leftFlat, 0.1f, 0.05f, 0.4f);
    entities.push_back({leftFlat, GRAY, 0.0f, flatW, wallH, 1, 0.0f, false, nullptr});

    // 2. Horizontal Flat Top Right Wall (___) - Shifted out slightly for spacing
    auto rightFlat = Velox_CreateEntity(world);
    Velox_AddTransform(world, rightFlat, screenWidth * 0.5f + 350.0f, screenHeight * 0.22f, 0.0f);
    Velox_AddRigidBody(world, rightFlat, 0.0f, true);
    Velox_AddMovement(world, rightFlat);
    Velox_AddBoxCollider(world, rightFlat, flatW, wallH);
    Velox_AddPhysicalMaterial(world, rightFlat, 0.1f, 0.05f, 0.4f);
    entities.push_back({rightFlat, GRAY, 0.0f, flatW, wallH, 1, 0.0f, false, nullptr});

    // 3. Left Diagonal Slope (\) - Shifted very close to center to restrict exit hole
    auto leftSlope = Velox_CreateEntity(world);
    Velox_AddTransform(world, leftSlope, screenWidth * 0.5f - 145.0f, screenHeight * 0.40f, 0.65f);
    Velox_AddRigidBody(world, leftSlope, 0.0f, true);
    Velox_AddMovement(world, leftSlope);
    Velox_AddBoxCollider(world, leftSlope, slopeW, wallH);
    Velox_AddPhysicalMaterial(world, leftSlope, 0.1f, 0.05f, 0.4f);
    entities.push_back({leftSlope, GRAY, 0.0f, slopeW, wallH, 1, 0.65f, false, nullptr});

    // 4. Right Diagonal Slope (/) - Shifted very close to center to restrict exit hole
    auto rightSlope = Velox_CreateEntity(world);
    Velox_AddTransform(world, rightSlope, screenWidth * 0.5f + 145.0f, screenHeight * 0.40f, -0.65f);
    Velox_AddRigidBody(world, rightSlope, 0.0f, true);
    Velox_AddMovement(world, rightSlope);
    Velox_AddBoxCollider(world, rightSlope, slopeW, wallH);
    Velox_AddPhysicalMaterial(world, rightSlope, 0.1f, 0.05f, 0.4f);
    entities.push_back({rightSlope, GRAY, 0.0f, slopeW, wallH, 1, -0.65f, false, nullptr});

    // Pre-spawning of soft bodies is removed from SetupSoftBodyFunnel
    // They are now spawned dynamically in the update loop 1 second apart.
}

void SetupSoftBodyStacking(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_softBodyVisuals.clear();
    g_jointVisuals.clear();

    Velox_SetGravity(world, 0.0f, 980.0f);

    // Large Blob at bottom serving as soft mattress
    auto mattress = Velox_CreateSoftBodyBlob(world, screenWidth * 0.5f, screenHeight * 0.75f, 90.0f, 20, 0.02f, 0.03f, 12.0f);
    SoftBodyVisual sbv;
    sbv.managerId = mattress;
    sbv.color = MAGENTA;
    int count = Velox_GetSoftBodyNodeCount(world, mattress);
    for (int i = 0; i < count; ++i) {
        sbv.nodes.push_back(Velox_GetSoftBodyNode(world, mattress, i));
    }
    g_softBodyVisuals.push_back(sbv);

    // Rigid heavy dynamic box to fall on the soft body
    auto box = Velox_CreateEntity(world);
    Velox_AddTransform(world, box, screenWidth * 0.48f, screenHeight * 0.35f, 0.0f);
    Velox_AddRigidBody(world, box, 12.0f, false);
    Velox_AddMovement(world, box);
    Velox_AddBoxCollider(world, box, 60.0f, 60.0f);
    Velox_AddPhysicalMaterial(world, box, 0.8f, 0.6f, 0.1f);
    entities.push_back({box, YELLOW, 0.0f, 60.0f, 60.0f, 1, 0.0f, false, nullptr});

    // Rigid heavy ball to fall on the soft body
    auto ball = Velox_CreateEntity(world);
    Velox_AddTransform(world, ball, screenWidth * 0.53f, screenHeight * 0.15f, 0.0f);
    Velox_AddRigidBody(world, ball, 8.0f, false);
    Velox_AddMovement(world, ball);
    Velox_AddCircleCollider(world, ball, 35.0f);
    Velox_AddPhysicalMaterial(world, ball, 0.5f, 0.3f, 0.1f);
    entities.push_back({ball, ORANGE, 35.0f, 0.0f, 0.0f, 0, 0.0f, false, nullptr});
}

void SetupBuoyancyWaterTank(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_softBodyVisuals.clear();
    g_jointVisuals.clear();
    Velox_SetGravity(world, 0.0f, 850.0f);

    // Floating boats & buoyant balls
    for (int i = 0; i < 4; ++i) {
        auto boat = Velox_CreateEntity(world);
        float bx = screenWidth * (0.2f + i * 0.18f);
        float by = screenHeight * 0.45f;
        Velox_AddTransform(world, boat, bx, by, 0.0f);
        Velox_AddRigidBody(world, boat, 2.0f, false);
        Velox_AddMovement(world, boat);
        Velox_AddBoxCollider(world, boat, 60.0f, 20.0f);
        Velox_AddPhysicalMaterial(world, boat, 0.6f, 0.4f, 0.2f);
        entities.push_back({boat, GOLD, 0.0f, 60.0f, 20.0f, 1, 0.0f, false, nullptr});

        auto ball = Velox_CreateEntity(world);
        Velox_AddTransform(world, ball, bx + 20.0f, by - 80.0f, 0.0f);
        Velox_AddRigidBody(world, ball, 1.0f, false);
        Velox_AddMovement(world, ball);
        Velox_AddCircleCollider(world, ball, 14.0f);
        Velox_AddPhysicalMaterial(world, ball, 0.8f, 0.2f, 0.6f);
        entities.push_back({ball, SKYBLUE, 14.0f, 0.0f, 0.0f, 0, 0.0f, false, nullptr});
    }
}

void SetupChaosDestruction(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_softBodyVisuals.clear();
    g_jointVisuals.clear();
    Velox_SetGravity(world, 0.0f, 980.0f);

    // Giant stacked pyramid and lattice (True 1,000 bodies)
    int cols = 40;
    int rows = 25;
    float blockW = 10.0f;
    float blockH = 10.0f;
    float startY = screenHeight - 50.0f;
    float startX = screenWidth * 0.45f;

    Color palette[] = { RED, ORANGE, YELLOW, GREEN, SKYBLUE, PURPLE, PINK };

    for (int r = 0; r < rows; ++r) {
        float rowY = startY - (r * (blockH + 1.5f));
        for (int c = 0; c < cols; ++c) {
            auto b = Velox_CreateEntity(world);
            float bx = startX + (c * (blockW + 1.5f));
            Velox_AddTransform(world, b, bx, rowY, 0.0f);
            Velox_AddRigidBody(world, b, 1.0f, false);
            Velox_AddMovement(world, b);
            Velox_AddBoxCollider(world, b, blockW, blockH);
            Velox_AddPhysicalMaterial(world, b, 0.5f, 0.3f, 0.1f);
            entities.push_back({b, palette[(r + c) % 7], 0.0f, blockW, blockH, 1, 0.0f, false, nullptr});
        }
    }

    // Heavy Wrecking Ball suspended by a flexible multi-link chain from ceiling
    float anchorX = screenWidth * 0.22f;
    float anchorY = 80.0f;
    auto anchor = Velox_CreateEntity(world);
    Velox_AddTransform(world, anchor, anchorX, anchorY, 0.0f);
    Velox_AddRigidBody(world, anchor, 0.0f, true);

    Velox::EntityID prevLink = anchor;
    int numLinks = 4;
    float segLen = 45.0f;

    for (int i = 0; i < numLinks; ++i) {
        auto link = Velox_CreateEntity(world);
        float lx = anchorX + (i + 1) * 35.0f;
        float ly = anchorY + (i + 1) * 20.0f;
        Velox_AddTransform(world, link, lx, ly, 0.0f);
        Velox_AddRigidBody(world, link, 0.5f, false);
        Velox_AddMovement(world, link);
        Velox_AddCircleCollider(world, link, 6.0f);
        Velox_SetDamping(world, link, 0.2f, 0.2f);
        entities.push_back({link, LIGHTGRAY, 6.0f, 0.0f, 0.0f, 0, 0.0f, false, nullptr});

        Velox_AddDistanceJoint(world, prevLink, link, 0.0f, 0.0f, 0.0f, 0.0f, segLen, 0.0f);
        g_jointVisuals.push_back({prevLink, link, WHITE});
        prevLink = link;
    }

    auto wreckingBall = Velox_CreateEntity(world);
    Velox_AddTransform(world, wreckingBall, anchorX + (numLinks + 1) * 35.0f, anchorY + (numLinks + 1) * 20.0f, 0.0f);
    Velox_AddRigidBody(world, wreckingBall, 40.0f, false);
    Velox_AddMovement(world, wreckingBall);
    Velox_SetVelocity(world, wreckingBall, 300.0f, 0.0f);
    Velox_AddCircleCollider(world, wreckingBall, 30.0f);
    Velox_AddPhysicalMaterial(world, wreckingBall, 0.8f, 0.2f, 0.4f);
    entities.push_back({wreckingBall, MAROON, 30.0f, 0.0f, 0.0f, 0, 0.0f, false, nullptr});

    Velox_AddDistanceJoint(world, prevLink, wreckingBall, 0.0f, 0.0f, 0.0f, 0.0f, segLen, 0.0f);
    g_jointVisuals.push_back({prevLink, wreckingBall, WHITE});
}

void SetupRagdollNetwork(VeloxWorld* world, std::vector<VisualEntity>& entities, int screenWidth, int screenHeight) {
    AddScreenBoundaries(world, entities, screenWidth, screenHeight);
    g_softBodyVisuals.clear();
    g_jointVisuals.clear();
    Velox_SetGravity(world, 0.0f, 1800.0f); // Fast, realistic downward gravity

    // Create 3 Ragdolls dropping onto obstacle pegs
    for (int r = 0; r < 3; ++r) {
        float rx = screenWidth * (0.28f + r * 0.22f);
        float ry = screenHeight * 0.15f + r * 30.0f;

        // Head
        auto head = Velox_CreateEntity(world);
        Velox_AddTransform(world, head, rx, ry, 0.0f);
        Velox_AddRigidBody(world, head, 1.0f, false);
        Velox_AddMovement(world, head);
        Velox_SetDamping(world, head, 0.005f, 0.01f);
        Velox_AddCircleCollider(world, head, 10.0f);
        entities.push_back({head, BEIGE, 10.0f, 0.0f, 0.0f, 0, 0.0f, false, nullptr});

        // Torso
        auto torso = Velox_CreateEntity(world);
        Velox_AddTransform(world, torso, rx, ry + 22.0f, 0.0f);
        Velox_AddRigidBody(world, torso, 3.0f, false);
        Velox_AddMovement(world, torso);
        Velox_SetDamping(world, torso, 0.005f, 0.01f);
        Velox_AddBoxCollider(world, torso, 14.0f, 24.0f);
        entities.push_back({torso, BLUE, 0.0f, 14.0f, 24.0f, 1, 0.0f, false, nullptr});

        // Left Arm
        auto larm = Velox_CreateEntity(world);
        Velox_AddTransform(world, larm, rx - 14.0f, ry + 16.0f, 0.0f);
        Velox_AddRigidBody(world, larm, 0.5f, false);
        Velox_AddMovement(world, larm);
        Velox_SetDamping(world, larm, 0.005f, 0.01f);
        Velox_AddBoxCollider(world, larm, 14.0f, 6.0f);
        entities.push_back({larm, SKYBLUE, 0.0f, 14.0f, 6.0f, 1, 0.0f, false, nullptr});

        // Right Arm
        auto rarm = Velox_CreateEntity(world);
        Velox_AddTransform(world, rarm, rx + 14.0f, ry + 16.0f, 0.0f);
        Velox_AddRigidBody(world, rarm, 0.5f, false);
        Velox_AddMovement(world, rarm);
        Velox_SetDamping(world, rarm, 0.005f, 0.01f);
        Velox_AddBoxCollider(world, rarm, 14.0f, 6.0f);
        entities.push_back({rarm, SKYBLUE, 0.0f, 14.0f, 6.0f, 1, 0.0f, false, nullptr});

        // Left Leg
        auto lleg = Velox_CreateEntity(world);
        Velox_AddTransform(world, lleg, rx - 6.0f, ry + 42.0f, 0.0f);
        Velox_AddRigidBody(world, lleg, 0.8f, false);
        Velox_AddMovement(world, lleg);
        Velox_SetDamping(world, lleg, 0.005f, 0.01f);
        Velox_AddBoxCollider(world, lleg, 6.0f, 18.0f);
        entities.push_back({lleg, DARKBLUE, 0.0f, 6.0f, 18.0f, 1, 0.0f, false, nullptr});

        // Right Leg
        auto rleg = Velox_CreateEntity(world);
        Velox_AddTransform(world, rleg, rx + 6.0f, ry + 42.0f, 0.0f);
        Velox_AddRigidBody(world, rleg, 0.8f, false);
        Velox_AddMovement(world, rleg);
        Velox_SetDamping(world, rleg, 0.005f, 0.01f);
        Velox_AddBoxCollider(world, rleg, 6.0f, 18.0f);
        entities.push_back({rleg, DARKBLUE, 0.0f, 6.0f, 18.0f, 1, 0.0f, false, nullptr});

        // Revolute Joints with limits
        Velox_AddRevoluteJoint(world, torso, head, 0.0f, -12.0f, 0.0f, 10.0f, 0.0f, true, -0.5f, 0.5f, false, 0, 0);
        Velox_AddRevoluteJoint(world, torso, larm, -7.0f, -6.0f, 7.0f, 0.0f, 0.0f, true, -1.2f, 1.2f, false, 0, 0);
        Velox_AddRevoluteJoint(world, torso, rarm, 7.0f, -6.0f, -7.0f, 0.0f, 0.0f, true, -1.2f, 1.2f, false, 0, 0);
        Velox_AddRevoluteJoint(world, torso, lleg, -4.0f, 12.0f, 0.0f, -9.0f, 0.0f, true, -1.0f, 1.0f, false, 0, 0);
        Velox_AddRevoluteJoint(world, torso, rleg, 4.0f, 12.0f, 0.0f, -9.0f, 0.0f, true, -1.0f, 1.0f, false, 0, 0);
        
        g_jointVisuals.push_back({torso, head, YELLOW});
        g_jointVisuals.push_back({torso, larm, YELLOW});
        g_jointVisuals.push_back({torso, rarm, YELLOW});
        g_jointVisuals.push_back({torso, lleg, YELLOW});
        g_jointVisuals.push_back({torso, rleg, YELLOW});
    }

    // Pegs on floor for ragdolls to tumble on
    for (int p = 0; p < 5; ++p) {
        auto peg = Velox_CreateEntity(world);
        Velox_AddTransform(world, peg, screenWidth * (0.2f + p * 0.15f), screenHeight * 0.6f + (p % 2) * 40.0f, 0.0f);
        Velox_AddRigidBody(world, peg, 0.0f, true);
        Velox_AddCircleCollider(world, peg, 14.0f);
        entities.push_back({peg, LIGHTGRAY, 14.0f, 0.0f, 0.0f, 0, 0.0f, false, nullptr});
    }
}

static void DrawOrientedBox(Vector3 pos, Vector3 halfExtents, float qw, float qx, float qy, float qz, Color fill, Color wire) {
    float norm = sqrtf(qw * qw + qx * qx + qy * qy + qz * qz);
    if (norm > 1e-6f) { qw /= norm; qx /= norm; qy /= norm; qz /= norm; }
    else { qw = 1.0f; qx = qy = qz = 0.0f; }
    if (qw > 1.0f) qw = 1.0f;
    if (qw < -1.0f) qw = -1.0f;
    float angleRad = 2.0f * acosf(qw);
    float s = sqrtf(fmaxf(0.0f, 1.0f - qw * qw));
    float ax = 1.0f, ay = 0.0f, az = 0.0f;
    if (s > 1e-5f) { ax = qx / s; ay = qy / s; az = qz / s; }

    rlPushMatrix();
    rlTranslatef(pos.x, pos.y, pos.z);
    if (angleRad > 1e-5f) {
        rlRotatef(angleRad * RAD2DEG, ax, ay, az);
    }
    DrawCube(Vector3{0.0f, 0.0f, 0.0f}, halfExtents.x * 2.0f, halfExtents.y * 2.0f, halfExtents.z * 2.0f, fill);
    DrawCubeWires(Vector3{0.0f, 0.0f, 0.0f}, halfExtents.x * 2.0f, halfExtents.y * 2.0f, halfExtents.z * 2.0f, wire);
    rlPopMatrix();
}

void Setup3DPyramidScene(VeloxWorld3D* world3D, std::vector<VisualEntity3D>& entities3D) {
    Velox3D_SetGravity(world3D, 0.0f, -9.81f, 0.0f);

    // Static Ground Box (40 x 1 x 40)
    auto ground = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, ground, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, ground, 0.0f, true);
    Velox3D_AddBoxCollider(world3D, ground, 20.0f, 0.5f, 20.0f);
    Velox3D_AddPhysicalMaterial(world3D, ground, 0.7f, 0.5f, 0.0f);
    entities3D.push_back({ground, DARKGRAY, {20.0f, 0.5f, 20.0f}, 1});

    // 3D Stacking Pyramid (base 7 -> 1)
    int baseSize = 7;
    float boxSize = 0.5f; // half-extent = 0.5 (cube is 1.0m x 1.0m x 1.0m)
    float spacing = 1.05f;

    for (int y = 0; y < baseSize; ++y) {
        int count = baseSize - y;
        float startX = -((count - 1) * spacing) * 0.5f;
        float startZ = -((count - 1) * spacing) * 0.5f;
        float posY = 0.501f + y * 1.002f;

        for (int x = 0; x < count; ++x) {
            for (int z = 0; z < count; ++z) {
                float px = startX + x * spacing;
                float pz = startZ + z * spacing;

                auto cube = Velox3D_CreateEntity(world3D);
                Velox3D_AddTransform(world3D, cube, px, posY, pz, 1.0f, 0.0f, 0.0f, 0.0f);
                Velox3D_AddMovement(world3D, cube);
                Velox3D_AddRigidBody(world3D, cube, 1.0f, false);
                Velox3D_AddBoxCollider(world3D, cube, boxSize, boxSize, boxSize);
                Velox3D_AddPhysicalMaterial(world3D, cube, 0.6f, 0.4f, 0.0f);

                Color c = ColorFromHSV((float)((y * 45 + x * 20 + z * 15) % 360), 0.8f, 0.9f);
                entities3D.push_back({cube, c, {boxSize, boxSize, boxSize}, 1});
            }
        }
    }

    g_camera3D.position = Vector3{ 0.0f, 12.0f, 20.0f };
    g_camera3D.target = Vector3{ 0.0f, 3.5f, 0.0f };
    g_camera3D.up = Vector3{ 0.0f, 1.0f, 0.0f };
    g_camera3D.fovy = 45.0f;
    g_camera3D.projection = CAMERA_PERSPECTIVE;
}

void Setup3DSpheresScene(VeloxWorld3D* world3D, std::vector<VisualEntity3D>& entities3D) {
    Velox3D_SetGravity(world3D, 0.0f, -9.81f, 0.0f);

    // Static Ground Box
    auto ground = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, ground, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, ground, 0.0f, true);
    Velox3D_AddBoxCollider(world3D, ground, 20.0f, 0.5f, 20.0f);
    Velox3D_AddPhysicalMaterial(world3D, ground, 0.5f, 0.2f, 0.7f);
    entities3D.push_back({ground, DARKGRAY, {20.0f, 0.5f, 20.0f}, 1});

    // 4 Surrounding boundary walls
    float wallH = 16.0f;
    float wallThick = 0.5f;
    float wallDist = 12.0f;

    struct Wall3D { float x, z, wx, wz; };
    Wall3D walls[] = {
        { 0.0f,  wallDist, wallDist + wallThick, wallThick },
        { 0.0f, -wallDist, wallDist + wallThick, wallThick },
        {  wallDist, 0.0f, wallThick, wallDist + wallThick },
        { -wallDist, 0.0f, wallThick, wallDist + wallThick }
    };

    for (const auto& w : walls) {
        auto wall = Velox3D_CreateEntity(world3D);
        Velox3D_AddTransform(world3D, wall, w.x, wallH * 0.5f, w.z, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddRigidBody(world3D, wall, 0.0f, true);
        Velox3D_AddBoxCollider(world3D, wall, w.wx, wallH * 0.5f, w.wz);
        Velox3D_AddPhysicalMaterial(world3D, wall, 0.5f, 0.2f, 0.8f);
        entities3D.push_back({wall, Fade(GRAY, 0.5f), {w.wx, wallH * 0.5f, w.wz}, 1});
    }

    // Swarm of 120 Dynamic Bouncing Spheres
    for (int i = 0; i < 120; ++i) {
        float r = 0.4f + (float)(i % 4) * 0.15f;
        float px = -7.0f + (float)(i % 10) * 1.5f;
        float pz = -7.0f + (float)((i / 10) % 10) * 1.5f;
        float py = 3.0f + (float)(i / 20) * 2.0f;

        auto sphere = Velox3D_CreateEntity(world3D);
        Velox3D_AddTransform(world3D, sphere, px, py, pz, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddMovement(world3D, sphere);
        Velox3D_AddRigidBody(world3D, sphere, 1.0f, false);
        Velox3D_AddSphereCollider(world3D, sphere, r);
        Velox3D_AddPhysicalMaterial(world3D, sphere, 0.3f, 0.1f, 0.85f); // bouncy

        float vx = (float)((i % 5) - 2) * 3.0f;
        float vz = (float)(((i / 3) % 5) - 2) * 3.0f;
        Velox3D_SetVelocity(world3D, sphere, vx, 0.0f, vz);

        Color c = ColorFromHSV((float)((i * 28) % 360), 0.9f, 0.95f);
        entities3D.push_back({sphere, c, {r, 0.0f, 0.0f}, 0});
    }

    g_camera3D.position = Vector3{ 0.0f, 18.0f, 24.0f };
    g_camera3D.target = Vector3{ 0.0f, 2.0f, 0.0f };
    g_camera3D.up = Vector3{ 0.0f, 1.0f, 0.0f };
    g_camera3D.fovy = 45.0f;
    g_camera3D.projection = CAMERA_PERSPECTIVE;
}

void Setup3DRagdollScene(VeloxWorld3D* world3D, std::vector<VisualEntity3D>& entities3D, std::vector<VisualJoint3D>& joints3D) {
    Velox3D_SetGravity(world3D, 0.0f, -9.81f, 0.0f);

    // Static Ground Box
    auto ground = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, ground, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, ground, 0.0f, true);
    Velox3D_AddBoxCollider(world3D, ground, 20.0f, 0.5f, 20.0f);
    Velox3D_AddPhysicalMaterial(world3D, ground, 0.6f, 0.4f, 0.1f);
    entities3D.push_back({ground, DARKGRAY, {20.0f, 0.5f, 20.0f}, 1});

    // 1. Hanging 3D Pendulum Chain (zero initial joint anchor error)
    auto anchor = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, anchor, -6.0f, 10.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, anchor, 0.0f, true); // Static
    Velox3D_AddBoxCollider(world3D, anchor, 0.4f, 0.4f, 0.4f);
    Velox3D_SetCollisionGroup(world3D, anchor, 200);
    entities3D.push_back({anchor, RED, {0.4f, 0.4f, 0.4f}, 1});

    Velox::EntityID prevBody = anchor;
    for (int i = 0; i < 6; ++i) {
        auto link = Velox3D_CreateEntity(world3D);
        float py = 10.0f - (float)(i + 1) * 1.2f;
        Velox3D_AddTransform(world3D, link, -6.0f, py, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddMovement(world3D, link);
        Velox3D_AddRigidBody(world3D, link, 0.5f, false);
        Velox3D_AddSphereCollider(world3D, link, 0.35f);
        Velox3D_SetCollisionGroup(world3D, link, 200);
        Velox3D_AddPhysicalMaterial(world3D, link, 0.4f, 0.2f, 0.3f);
        if (i == 5) Velox3D_SetVelocity(world3D, link, 3.0f, 0.0f, 0.0f);
        entities3D.push_back({link, GOLD, {0.35f, 0.0f, 0.0f}, 0});

        Velox3D_AddBallSocketJoint(world3D, prevBody, link, 0.0f, -0.6f, 0.0f, 0.0f, 0.6f, 0.0f);
        joints3D.push_back({prevBody, link, YELLOW});
        prevBody = link;
    }

    // 2. 3D Articulated Ragdoll Humanoid (exact anchor alignment + isolated internal group)
    float rx = 2.0f;
    float ry = 7.0f;
    float rz = 0.0f;
    const int ragdollGroup = 201;

    // Head
    auto head = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, head, rx, ry + 1.00f, rz, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddMovement(world3D, head);
    Velox3D_AddRigidBody(world3D, head, 1.0f, false);
    Velox3D_AddSphereCollider(world3D, head, 0.35f);
    Velox3D_SetCollisionGroup(world3D, head, ragdollGroup);
    Velox3D_AddPhysicalMaterial(world3D, head, 0.5f, 0.3f, 0.1f);
    entities3D.push_back({head, BEIGE, {0.35f, 0.0f, 0.0f}, 0});

    // Torso
    auto torso = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, torso, rx, ry, rz, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddMovement(world3D, torso);
    Velox3D_AddRigidBody(world3D, torso, 3.0f, false);
    Velox3D_AddBoxCollider(world3D, torso, 0.4f, 0.6f, 0.25f);
    Velox3D_SetCollisionGroup(world3D, torso, ragdollGroup);
    Velox3D_AddPhysicalMaterial(world3D, torso, 0.5f, 0.3f, 0.1f);
    entities3D.push_back({torso, BLUE, {0.4f, 0.6f, 0.25f}, 1});

    // Left Arm
    auto larm = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, larm, rx - 0.75f, ry + 0.30f, rz, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddMovement(world3D, larm);
    Velox3D_AddRigidBody(world3D, larm, 0.6f, false);
    Velox3D_AddBoxCollider(world3D, larm, 0.3f, 0.15f, 0.15f);
    Velox3D_SetCollisionGroup(world3D, larm, ragdollGroup);
    Velox3D_AddPhysicalMaterial(world3D, larm, 0.5f, 0.3f, 0.1f);
    entities3D.push_back({larm, SKYBLUE, {0.3f, 0.15f, 0.15f}, 1});

    // Right Arm
    auto rarm = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, rarm, rx + 0.75f, ry + 0.30f, rz, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddMovement(world3D, rarm);
    Velox3D_AddRigidBody(world3D, rarm, 0.6f, false);
    Velox3D_AddBoxCollider(world3D, rarm, 0.3f, 0.15f, 0.15f);
    Velox3D_SetCollisionGroup(world3D, rarm, ragdollGroup);
    Velox3D_AddPhysicalMaterial(world3D, rarm, 0.5f, 0.3f, 0.1f);
    entities3D.push_back({rarm, SKYBLUE, {0.3f, 0.15f, 0.15f}, 1});

    // Left Leg
    auto lleg = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, lleg, rx - 0.25f, ry - 1.05f, rz, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddMovement(world3D, lleg);
    Velox3D_AddRigidBody(world3D, lleg, 0.8f, false);
    Velox3D_AddBoxCollider(world3D, lleg, 0.18f, 0.45f, 0.18f);
    Velox3D_SetCollisionGroup(world3D, lleg, ragdollGroup);
    Velox3D_AddPhysicalMaterial(world3D, lleg, 0.5f, 0.3f, 0.1f);
    entities3D.push_back({lleg, DARKBLUE, {0.18f, 0.45f, 0.18f}, 1});

    // Right Leg
    auto rleg = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, rleg, rx + 0.25f, ry - 1.05f, rz, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddMovement(world3D, rleg);
    Velox3D_AddRigidBody(world3D, rleg, 0.8f, false);
    Velox3D_AddBoxCollider(world3D, rleg, 0.18f, 0.45f, 0.18f);
    Velox3D_SetCollisionGroup(world3D, rleg, ragdollGroup);
    Velox3D_AddPhysicalMaterial(world3D, rleg, 0.5f, 0.3f, 0.1f);
    entities3D.push_back({rleg, DARKBLUE, {0.18f, 0.45f, 0.18f}, 1});

    // Joints linking skeleton
    Velox3D_AddBallSocketJoint(world3D, torso, head, 0.0f, 0.65f, 0.0f, 0.0f, -0.35f, 0.0f);
    Velox3D_AddBallSocketJoint(world3D, torso, larm, -0.45f, 0.3f, 0.0f, 0.3f, 0.0f, 0.0f);
    Velox3D_AddBallSocketJoint(world3D, torso, rarm, 0.45f, 0.3f, 0.0f, -0.3f, 0.0f, 0.0f);
    Velox3D_AddBallSocketJoint(world3D, torso, lleg, -0.25f, -0.6f, 0.0f, 0.0f, 0.45f, 0.0f);
    Velox3D_AddBallSocketJoint(world3D, torso, rleg, 0.25f, -0.6f, 0.0f, 0.0f, 0.45f, 0.0f);

    joints3D.push_back({torso, head, GREEN});
    joints3D.push_back({torso, larm, GREEN});
    joints3D.push_back({torso, rarm, GREEN});
    joints3D.push_back({torso, lleg, GREEN});
    joints3D.push_back({torso, rleg, GREEN});

    // 3. Obstacle pegs for tumbling
    for (int p = 0; p < 4; ++p) {
        auto peg = Velox3D_CreateEntity(world3D);
        Velox3D_AddTransform(world3D, peg, 2.0f + ((p % 2 == 0) ? -1.0f : 1.0f), 3.5f - p * 1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddRigidBody(world3D, peg, 0.0f, true);
        Velox3D_AddSphereCollider(world3D, peg, 0.4f);
        entities3D.push_back({peg, LIGHTGRAY, {0.4f, 0.0f, 0.0f}, 0});
    }

    g_camera3D.position = Vector3{ 0.0f, 8.0f, 16.0f };
    g_camera3D.target = Vector3{ -1.0f, 4.5f, 0.0f };
    g_camera3D.up = Vector3{ 0.0f, 1.0f, 0.0f };
    g_camera3D.fovy = 45.0f;
    g_camera3D.projection = CAMERA_PERSPECTIVE;
}

void Setup3DRaycastScene(VeloxWorld3D* world3D, std::vector<VisualEntity3D>& entities3D) {
    Velox3D_SetGravity(world3D, 0.0f, -9.81f, 0.0f);

    // Static Ground Box
    auto ground = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, ground, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, ground, 0.0f, true);
    Velox3D_AddBoxCollider(world3D, ground, 20.0f, 0.5f, 20.0f);
    Velox3D_AddPhysicalMaterial(world3D, ground, 0.6f, 0.4f, 0.1f);
    entities3D.push_back({ground, DARKGRAY, {20.0f, 0.5f, 20.0f}, 1});

    // Array of scattered 3D test targets (boxes and spheres)
    struct TargetDef { float x, y, z; float sx, sy, sz; int type; Color col; };
    TargetDef targets[] = {
        { -4.0f, 2.0f, -2.0f, 1.0f, 2.0f, 1.0f, 1, MAROON },
        {  0.0f, 1.5f,  0.0f, 1.5f, 1.5f, 1.5f, 1, BLUE },
        {  4.0f, 2.5f, -1.0f, 1.2f, 1.2f, 1.2f, 0, ORANGE },
        { -2.0f, 3.5f,  3.0f, 0.9f, 0.9f, 0.9f, 0, GREEN },
        {  3.0f, 1.0f,  4.0f, 1.0f, 1.0f, 1.0f, 1, PURPLE },
        {  0.0f, 4.0f, -4.0f, 1.3f, 1.3f, 1.3f, 0, YELLOW }
    };

    for (const auto& t : targets) {
        auto e = Velox3D_CreateEntity(world3D);
        Velox3D_AddTransform(world3D, e, t.x, t.y, t.z, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddRigidBody(world3D, e, 0.0f, true);
        if (t.type == 0) {
            Velox3D_AddSphereCollider(world3D, e, t.sx);
        } else {
            Velox3D_AddBoxCollider(world3D, e, t.sx, t.sy, t.sz);
        }
        entities3D.push_back({e, t.col, {t.sx, t.sy, t.sz}, t.type});
    }

    g_camera3D.position = Vector3{ 0.0f, 10.0f, 18.0f };
    g_camera3D.target = Vector3{ 0.0f, 2.0f, 0.0f };
    g_camera3D.up = Vector3{ 0.0f, 1.0f, 0.0f };
    g_camera3D.fovy = 45.0f;
    g_camera3D.projection = CAMERA_PERSPECTIVE;
}

void Setup3DChaosDestructionScene(VeloxWorld3D* world3D, std::vector<VisualEntity3D>& entities3D, std::vector<VisualJoint3D>& joints3D) {
    Velox3D_SetGravity(world3D, 0.0f, -9.81f, 0.0f);

    // Static Ground Box
    auto ground = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, ground, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, ground, 0.0f, true);
    Velox3D_AddBoxCollider(world3D, ground, 25.0f, 0.5f, 25.0f);
    Velox3D_AddPhysicalMaterial(world3D, ground, 0.6f, 0.4f, 0.1f);
    entities3D.push_back({ground, DARKGRAY, {25.0f, 0.5f, 25.0f}, 1});

    // Tall stacked 3D destruction tower (4x4 x 14 levels = 224 dynamic cubes)
    int towerLevels = 14;
    int towerSide = 4;
    float cubeHalf = 0.4f;
    float stepDist = 0.84f;
    float startX = 2.0f;
    float startZ = 0.0f;

    for (int y = 0; y < towerLevels; ++y) {
        float py = 0.401f + y * 0.802f;
        for (int x = 0; x < towerSide; ++x) {
            for (int z = 0; z < towerSide; ++z) {
                float px = startX + (x - towerSide / 2.0f + 0.5f) * stepDist;
                float pz = startZ + (z - towerSide / 2.0f + 0.5f) * stepDist;
                auto cube = Velox3D_CreateEntity(world3D);
                Velox3D_AddTransform(world3D, cube, px, py, pz, 1.0f, 0.0f, 0.0f, 0.0f);
                Velox3D_AddMovement(world3D, cube);
                Velox3D_AddRigidBody(world3D, cube, 1.0f, false);
                Velox3D_AddBoxCollider(world3D, cube, cubeHalf, cubeHalf, cubeHalf);
                Velox3D_AddPhysicalMaterial(world3D, cube, 0.6f, 0.4f, 0.0f);

                Color c = ColorFromHSV((float)((y * 25 + x * 30 + z * 30) % 360), 0.85f, 0.95f);
                entities3D.push_back({cube, c, {cubeHalf, cubeHalf, cubeHalf}, 1});
            }
        }
    }

    // Heavy Suspended Wrecking Ball Pendulum (exact anchor alignment, zero initial overlap)
    const int chainGroup = 202;
    auto anchor = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, anchor, -6.0f, 14.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, anchor, 0.0f, true);
    Velox3D_AddBoxCollider(world3D, anchor, 0.5f, 0.5f, 0.5f);
    Velox3D_SetCollisionGroup(world3D, anchor, chainGroup);
    entities3D.push_back({anchor, RED, {0.5f, 0.5f, 0.5f}, 1});

    Velox::EntityID prev = anchor;
    int links = 5;
    for (int i = 0; i < links; ++i) {
        auto link = Velox3D_CreateEntity(world3D);
        float lx = -6.0f;
        float ly = 14.0f - (float)(i + 1) * 1.5f;
        Velox3D_AddTransform(world3D, link, lx, ly, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddMovement(world3D, link);
        Velox3D_AddRigidBody(world3D, link, 3.0f, false);
        Velox3D_AddSphereCollider(world3D, link, 0.25f);
        Velox3D_SetCollisionGroup(world3D, link, chainGroup);
        entities3D.push_back({link, LIGHTGRAY, {0.25f, 0.0f, 0.0f}, 0});

        Velox3D_AddBallSocketJoint(world3D, prev, link, 0.0f, -0.75f, 0.0f, 0.0f, 0.75f, 0.0f);
        joints3D.push_back({prev, link, WHITE});
        prev = link;
    }

    auto wreckingBall = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, wreckingBall, -6.0f, 4.2f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddMovement(world3D, wreckingBall);
    Velox3D_AddRigidBody(world3D, wreckingBall, 15.0f, false);
    Velox3D_SetVelocity(world3D, wreckingBall, 12.0f, 0.0f, 0.0f); // Swings directly into tower
    Velox3D_AddSphereCollider(world3D, wreckingBall, 1.2f);
    Velox3D_SetCollisionGroup(world3D, wreckingBall, chainGroup);
    Velox3D_AddPhysicalMaterial(world3D, wreckingBall, 0.4f, 0.2f, 0.2f);
    entities3D.push_back({wreckingBall, MAROON, {1.2f, 0.0f, 0.0f}, 0});

    Velox3D_AddBallSocketJoint(world3D, prev, wreckingBall, 0.0f, -0.75f, 0.0f, 0.0f, 1.55f, 0.0f);
    joints3D.push_back({prev, wreckingBall, WHITE});

    g_camera3D.position = Vector3{ 0.0f, 14.0f, 22.0f };
    g_camera3D.target = Vector3{ 2.0f, 5.0f, 0.0f };
    g_camera3D.up = Vector3{ 0.0f, 1.0f, 0.0f };
    g_camera3D.fovy = 45.0f;
    g_camera3D.projection = CAMERA_PERSPECTIVE;
}

void Setup3DDominosScene(VeloxWorld3D* world3D, std::vector<VisualEntity3D>& entities3D) {
    Velox3D_SetGravity(world3D, 0.0f, -9.81f, 0.0f);

    // Static Ground
    auto ground = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, ground, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, ground, 0.0f, true);
    Velox3D_AddBoxCollider(world3D, ground, 25.0f, 0.5f, 25.0f);
    Velox3D_AddPhysicalMaterial(world3D, ground, 0.7f, 0.5f, 0.05f); // High surface friction to prevent base sliding
    entities3D.push_back({ground, DARKGRAY, {25.0f, 0.5f, 25.0f}, 1});

    // Stable Domino Track (40 Dominoes in a smooth S-curve)
    int count = 40;
    float dominoW = 0.10f; // half-width (thickness = 0.20m)
    float dominoH = 0.55f; // half-height (height = 1.10m, aspect ratio ~5.5)
    float dominoD = 0.32f; // half-depth (face width = 0.64m)

    // Pre-calculate track points along S-curve
    std::vector<Vector3> trackPoints(count);
    for (int i = 0; i < count; ++i) {
        float t = (float)i / (float)count * 4.5f;
        float px = -7.5f + (float)i * 0.42f;
        float pz = sinf(t) * 2.5f;
        trackPoints[i] = Vector3{ px, dominoH, pz };
    }

    for (int i = 0; i < count; ++i) {
        Vector3 pos = trackPoints[i];
        
        // Calculate tangent vector along curve for precise facing orientation
        Vector3 tangent;
        if (i + 1 < count) {
            tangent = Vector3Subtract(trackPoints[i + 1], pos);
        } else if (i > 0) {
            tangent = Vector3Subtract(pos, trackPoints[i - 1]);
        } else {
            tangent = Vector3{ 1.0f, 0.0f, 0.0f };
        }
        tangent.y = 0.0f; // Pure horizontal yaw

        // Compute right-handed yaw rotation quaternion around +Y so local +X aligns with +tangent
        float yaw = atan2f(tangent.z, tangent.x);
        float halfYaw = -yaw * 0.5f;
        float qw = cosf(halfYaw);
        float qy = sinf(halfYaw);

        auto domino = Velox3D_CreateEntity(world3D);
        Velox3D_AddTransform(world3D, domino, pos.x, pos.y + 0.001f, pos.z, qw, 0.0f, qy, 0.0f);
        Velox3D_AddMovement(world3D, domino);
        Velox3D_AddRigidBody(world3D, domino, 0.85f, false);
        Velox3D_AddBoxCollider(world3D, domino, dominoW, dominoH, dominoD);
        Velox3D_AddPhysicalMaterial(world3D, domino, 0.6f, 0.4f, 0.02f); // Inelastic domino collision

        Color c = ColorFromHSV((float)(i * 9 % 360), 0.9f, 0.9f);
        entities3D.push_back({domino, c, {dominoW, dominoH, dominoD}, 1});
    }

    // Trigger Ball at Start (placed directly in front of first domino)
    Vector3 firstDominoPos = trackPoints[0];
    Vector3 initTangent = Vector3Subtract(trackPoints[1], trackPoints[0]);
    float tanLen = sqrtf(initTangent.x * initTangent.x + initTangent.z * initTangent.z);
    Vector3 ballOffset = { -initTangent.x / tanLen * 1.1f, 0.0f, -initTangent.z / tanLen * 1.1f };

    auto triggerBall = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, triggerBall, firstDominoPos.x + ballOffset.x, 0.72f, firstDominoPos.z + ballOffset.z, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddMovement(world3D, triggerBall);
    Velox3D_AddRigidBody(world3D, triggerBall, 4.0f, false);
    Velox3D_SetVelocity(world3D, triggerBall, (initTangent.x / tanLen) * 4.5f, 0.0f, (initTangent.z / tanLen) * 4.5f);
    Velox3D_AddSphereCollider(world3D, triggerBall, 0.38f);
    Velox3D_AddPhysicalMaterial(world3D, triggerBall, 0.4f, 0.2f, 0.05f);
    entities3D.push_back({triggerBall, RED, {0.38f, 0.0f, 0.0f}, 0});

    g_camera3D.position = Vector3{ 0.0f, 13.0f, 20.0f };
    g_camera3D.target = Vector3{ 0.0f, 1.0f, 0.0f };
    g_camera3D.up = Vector3{ 0.0f, 1.0f, 0.0f };
    g_camera3D.fovy = 45.0f;
    g_camera3D.projection = CAMERA_PERSPECTIVE;
}

void Setup3DSoftBodyScene(VeloxWorld3D* world3D, std::vector<VisualEntity3D>& entities3D, std::vector<VisualJoint3D>& joints3D) {
    Velox3D_SetGravity(world3D, 0.0f, -9.81f, 0.0f);

    // Static Ground Box
    auto ground = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, ground, 0.0f, -0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, ground, 0.0f, true);
    Velox3D_AddBoxCollider(world3D, ground, 20.0f, 0.5f, 20.0f);
    Velox3D_AddPhysicalMaterial(world3D, ground, 0.6f, 0.4f, 0.2f);
    entities3D.push_back({ground, DARKGRAY, {20.0f, 0.5f, 20.0f}, 1});

    // =========================================================================
    // TYPE 1: 3D Volumetric Jelly Lattice Cube (Left: x = -6.0)
    // 8 Corner Particles + 1 Center Core Particle connected with compliant distance springs
    // Solid 6-face translucent quad surface rendering (12 triangles)
    // =========================================================================
    {
        float cx = -6.0f, cy = 4.5f, cz = 0.0f;
        float s = 0.75f;
        float r = 0.20f;
        int jellyGroup = 101;

        struct NodeInfo { Velox::EntityID id; Vector3 pos; };
        std::vector<NodeInfo> cubeNodes;
        std::vector<Velox::EntityID> nodeIds;

        // 8 Corner nodes (ordered consistently for quad faces)
        // 0: (-,-,-), 1: (+,-,-), 2: (+,+,-), 3: (-,+,-)
        // 4: (-,-,+), 5: (+,-,+), 6: (+,+,+), 7: (-,+,+)
        Vector3 cornerOffsets[8] = {
            {-s, -s, -s}, { s, -s, -s}, { s,  s, -s}, {-s,  s, -s},
            {-s, -s,  s}, { s, -s,  s}, { s,  s,  s}, {-s,  s,  s}
        };

        for (int i = 0; i < 8; ++i) {
            Vector3 p = { cx + cornerOffsets[i].x, cy + cornerOffsets[i].y, cz + cornerOffsets[i].z };
            auto node = Velox3D_CreateEntity(world3D);
            Velox3D_AddTransform(world3D, node, p.x, p.y, p.z, 1.0f, 0.0f, 0.0f, 0.0f);
            Velox3D_AddMovement(world3D, node);
            Velox3D_AddRigidBody(world3D, node, 0.35f, false);
            Velox3D_AddSphereCollider(world3D, node, r);
            Velox3D_SetCollisionGroup(world3D, node, jellyGroup); // Isolate internal particles from colliding with each other
            Velox3D_AddPhysicalMaterial(world3D, node, 0.4f, 0.2f, 0.45f);
            Velox3D_SetDamping(world3D, node, 0.35f, 0.35f);
            entities3D.push_back({node, SKYBLUE, {r, 0.0f, 0.0f}, 0});
            cubeNodes.push_back({node, p});
            nodeIds.push_back(node);
        }

        // 1 Center core node
        Vector3 coreP = { cx, cy, cz };
        auto core = Velox3D_CreateEntity(world3D);
        Velox3D_AddTransform(world3D, core, coreP.x, coreP.y, coreP.z, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddMovement(world3D, core);
        Velox3D_AddRigidBody(world3D, core, 0.5f, false);
        Velox3D_AddSphereCollider(world3D, core, r);
        Velox3D_SetCollisionGroup(world3D, core, jellyGroup);
        Velox3D_AddPhysicalMaterial(world3D, core, 0.4f, 0.2f, 0.45f);
        Velox3D_SetDamping(world3D, core, 0.35f, 0.35f);
        entities3D.push_back({core, GOLD, {r, 0.0f, 0.0f}, 0});
        cubeNodes.push_back({core, coreP});

        // Interconnect all pairs with XPBD compliant viscoelastic distance joints
        for (size_t a = 0; a < cubeNodes.size(); ++a) {
            for (size_t b = a + 1; b < cubeNodes.size(); ++b) {
                float dist = Vector3Distance(cubeNodes[a].pos, cubeNodes[b].pos);
                Velox3D_AddDistanceJoint(world3D, cubeNodes[a].id, cubeNodes[b].id, dist, 0.00008f);
                joints3D.push_back({cubeNodes[a].id, cubeNodes[b].id, Fade(SKYBLUE, 0.4f)});
            }
        }

        // 6 Solid Quad Faces (12 triangles)
        std::vector<int> jellyTriangles = {
            // Front (-Z)
            0, 2, 1,  0, 3, 2,
            // Back (+Z)
            4, 5, 6,  4, 6, 7,
            // Left (-X)
            0, 7, 3,  0, 4, 7,
            // Right (+X)
            1, 2, 6,  1, 6, 5,
            // Top (+Y)
            3, 6, 2,  3, 7, 6,
            // Bottom (-Y)
            0, 1, 5,  0, 5, 4
        };
        g_softBodies3D.push_back({nodeIds, jellyTriangles, Fade(SKYBLUE, 0.45f), true});
    }

    // =========================================================================
    // TYPE 2: 3D Pneumatic Inflatable Balloon (Center: x = 0.0)
    // 12-vertex geodesic icosahedron with 20 solid triangle faces
    // =========================================================================
    {
        float cx = 0.0f, cy = 5.0f, cz = 0.0f;
        float R = 1.25f;
        float phi = (1.0f + sqrtf(5.0f)) * 0.5f; // Golden ratio
        float norm = sqrtf(1.0f + phi * phi);
        float a = (R / norm);
        float b = a * phi;
        int balloonGroup = 102;

        Vector3 icosVerts[12] = {
            {-a,  b,  0}, { a,  b,  0}, {-a, -b,  0}, { a, -b,  0},
            { 0, -a,  b}, { 0,  a,  b}, { 0, -a, -b}, { 0,  a, -b},
            { b,  0, -a}, { b,  0,  a}, {-b,  0, -a}, {-b,  0,  a}
        };

        struct NodeInfo { Velox::EntityID id; Vector3 pos; };
        std::vector<NodeInfo> balloonNodes;
        std::vector<Velox::EntityID> balloonIds;
        float r = 0.18f;

        for (int i = 0; i < 12; ++i) {
            Vector3 p = { cx + icosVerts[i].x, cy + icosVerts[i].y, cz + icosVerts[i].z };
            auto node = Velox3D_CreateEntity(world3D);
            Velox3D_AddTransform(world3D, node, p.x, p.y, p.z, 1.0f, 0.0f, 0.0f, 0.0f);
            Velox3D_AddMovement(world3D, node);
            Velox3D_AddRigidBody(world3D, node, 0.25f, false);
            Velox3D_AddSphereCollider(world3D, node, r);
            Velox3D_SetCollisionGroup(world3D, node, balloonGroup);
            Velox3D_AddPhysicalMaterial(world3D, node, 0.3f, 0.1f, 0.75f); // High elasticity
            Velox3D_SetDamping(world3D, node, 0.25f, 0.25f);
            entities3D.push_back({node, GREEN, {r, 0.0f, 0.0f}, 0});
            balloonNodes.push_back({node, p});
            balloonIds.push_back(node);
        }

        // Connect surface geodesic membrane edges only (volume maintained by true XPBD pressure constraint)
        for (size_t i = 0; i < balloonNodes.size(); ++i) {
            for (size_t j = i + 1; j < balloonNodes.size(); ++j) {
                float dist = Vector3Distance(balloonNodes[i].pos, balloonNodes[j].pos);
                if (dist < R * 1.25f) {
                    Velox3D_AddDistanceJoint(world3D, balloonNodes[i].id, balloonNodes[j].id, dist, 0.00015f);
                    joints3D.push_back({balloonNodes[i].id, balloonNodes[j].id, Fade(GREEN, 0.4f)});
                }
            }
        }

        // 20 Icosahedron Triangle Faces + XPBD Pneumatic Signed-Volume Pressure Constraint
        std::vector<int> icosTriangles = {
            0, 11, 5,   0, 5, 1,    0, 1, 7,    0, 7, 10,   0, 10, 11,
            1, 5, 9,    5, 11, 4,   11, 10, 2,  10, 7, 6,   7, 1, 8,
            3, 9, 4,    3, 4, 2,    3, 2, 6,    3, 6, 8,    3, 8, 9,
            4, 9, 5,    2, 4, 11,   6, 2, 10,   8, 6, 7,    9, 8, 1
        };
        Velox3D_AddPressureConstraint(world3D, balloonIds.data(), (int)balloonIds.size(), icosTriangles.data(), (int)icosTriangles.size(), 1.08f, 0.00005f);
        g_softBodies3D.push_back({balloonIds, icosTriangles, Fade(GREEN, 0.55f), true});
    }

    // =========================================================================
    // TYPE 3: 3D Draping Cloth / Membrane Trampoline (Right: x = 6.0)
    // Tight 6x6 Grid sheet pinned at 4 corners with falling bowling ball
    // Structural + shear + 2-hop bend springs; continuous triangulated fabric surface mesh
    // =========================================================================
    {
        float cx = 6.0f, cy = 3.5f, cz = 0.0f;
        const int gridN = 6;
        float step = 0.55f;
        float r = 0.16f;
        int clothGroup = 103;

        Velox::EntityID clothGrid[6][6];
        std::vector<Velox::EntityID> clothIds;

        for (int gx = 0; gx < gridN; ++gx) {
            for (int gz = 0; gz < gridN; ++gz) {
                float px = cx + (gx - (gridN - 1) * 0.5f) * step;
                float pz = cz + (gz - (gridN - 1) * 0.5f) * step;
                bool isCorner = (gx == 0 || gx == gridN - 1) && (gz == 0 || gz == gridN - 1);

                auto node = Velox3D_CreateEntity(world3D);
                Velox3D_AddTransform(world3D, node, px, cy, pz, 1.0f, 0.0f, 0.0f, 0.0f);
                if (!isCorner) Velox3D_AddMovement(world3D, node);
                Velox3D_AddRigidBody(world3D, node, isCorner ? 0.0f : 0.25f, isCorner);
                Velox3D_AddSphereCollider(world3D, node, r);
                Velox3D_SetCollisionGroup(world3D, node, clothGroup);
                Velox3D_AddPhysicalMaterial(world3D, node, 0.5f, 0.3f, 0.2f);
                if (!isCorner) Velox3D_SetDamping(world3D, node, 0.35f, 0.35f);
                entities3D.push_back({node, isCorner ? RED : ORANGE, {r, 0.0f, 0.0f}, 0});
                clothGrid[gx][gz] = node;
                clothIds.push_back(node);
            }
        }

        // Structural, shear, and 2-hop bend distance joints
        for (int gx = 0; gx < gridN; ++gx) {
            for (int gz = 0; gz < gridN; ++gz) {
                if (gx + 1 < gridN) {
                    Velox3D_AddDistanceJoint(world3D, clothGrid[gx][gz], clothGrid[gx + 1][gz], step, 0.00004f);
                    joints3D.push_back({clothGrid[gx][gz], clothGrid[gx + 1][gz], Fade(ORANGE, 0.6f)});
                }
                if (gz + 1 < gridN) {
                    Velox3D_AddDistanceJoint(world3D, clothGrid[gx][gz], clothGrid[gx][gz + 1], step, 0.00004f);
                    joints3D.push_back({clothGrid[gx][gz], clothGrid[gx][gz + 1], Fade(ORANGE, 0.6f)});
                }
                if (gx + 1 < gridN && gz + 1 < gridN) {
                    float diag = step * 1.41421356f;
                    Velox3D_AddDistanceJoint(world3D, clothGrid[gx][gz], clothGrid[gx + 1][gz + 1], diag, 0.00005f);
                    Velox3D_AddDistanceJoint(world3D, clothGrid[gx + 1][gz], clothGrid[gx][gz + 1], diag, 0.00005f);
                }
                if (gx + 2 < gridN) {
                    Velox3D_AddDistanceJoint(world3D, clothGrid[gx][gz], clothGrid[gx + 2][gz], step * 2.0f, 0.00015f);
                }
                if (gz + 2 < gridN) {
                    Velox3D_AddDistanceJoint(world3D, clothGrid[gx][gz], clothGrid[gx][gz + 2], step * 2.0f, 0.00015f);
                }
            }
        }

        // Triangulate 6x6 Grid (50 triangles)
        std::vector<int> clothTriangles;
        for (int gx = 0; gx < gridN - 1; ++gx) {
            for (int gz = 0; gz < gridN - 1; ++gz) {
                int i0 = gx * gridN + gz;
                int i1 = (gx + 1) * gridN + gz;
                int i2 = (gx + 1) * gridN + (gz + 1);
                int i3 = gx * gridN + (gz + 1);

                clothTriangles.push_back(i0);
                clothTriangles.push_back(i1);
                clothTriangles.push_back(i2);

                clothTriangles.push_back(i0);
                clothTriangles.push_back(i2);
                clothTriangles.push_back(i3);
            }
        }
        g_softBodies3D.push_back({clothIds, clothTriangles, Fade(ORANGE, 0.6f), true});

        // Dropped Heavy Impact Ball onto Trampoline Sheet
        auto heavyBall = Velox3D_CreateEntity(world3D);
        Velox3D_AddTransform(world3D, heavyBall, cx, cy + 2.5f, cz, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddMovement(world3D, heavyBall);
        Velox3D_AddRigidBody(world3D, heavyBall, 3.5f, false);
        Velox3D_AddSphereCollider(world3D, heavyBall, 0.55f);
        Velox3D_AddPhysicalMaterial(world3D, heavyBall, 0.5f, 0.3f, 0.4f);
        Velox3D_SetDamping(world3D, heavyBall, 0.1f, 0.1f);
        entities3D.push_back({heavyBall, MAROON, {0.55f, 0.0f, 0.0f}, 0});
    }

    g_camera3D.position = Vector3{ 0.0f, 10.0f, 16.0f };
    g_camera3D.target = Vector3{ 0.0f, 3.0f, 0.0f };
    g_camera3D.up = Vector3{ 0.0f, 1.0f, 0.0f };
    g_camera3D.fovy = 45.0f;
    g_camera3D.projection = CAMERA_PERSPECTIVE;
}

void Setup3DBuoyancyScene(VeloxWorld3D* world3D, std::vector<VisualEntity3D>& entities3D) {
    Velox3D_SetGravity(world3D, 0.0f, -9.81f, 0.0f);

    // Static Pool Tank Ground & Walls
    auto ground = Velox3D_CreateEntity(world3D);
    Velox3D_AddTransform(world3D, ground, 0.0f, -4.5f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    Velox3D_AddRigidBody(world3D, ground, 0.0f, true);
    Velox3D_AddBoxCollider(world3D, ground, 12.0f, 0.5f, 12.0f);
    entities3D.push_back({ground, DARKGRAY, {12.0f, 0.5f, 12.0f}, 1});

    // 4 Surrounding Tank Walls
    float wallH = 6.0f;
    struct TankWall { float x, z, wx, wz; };
    TankWall walls[] = {
        {  0.0f,  12.0f, 12.0f, 0.5f },
        {  0.0f, -12.0f, 12.0f, 0.5f },
        {  12.0f,  0.0f, 0.5f, 12.0f },
        { -12.0f,  0.0f, 0.5f, 12.0f }
    };
    for (const auto& w : walls) {
        auto wall = Velox3D_CreateEntity(world3D);
        Velox3D_AddTransform(world3D, wall, w.x, -1.5f, w.z, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddRigidBody(world3D, wall, 0.0f, true);
        Velox3D_AddBoxCollider(world3D, wall, w.wx, wallH * 0.5f, w.wz);
        entities3D.push_back({wall, Fade(BLUE, 0.35f), {w.wx, wallH * 0.5f, w.wz}, 1});
    }

    // Floating 3D Boats
    for (int i = 0; i < 3; ++i) {
        auto boat = Velox3D_CreateEntity(world3D);
        float bx = (i - 1) * 5.0f;
        float bz = (i == 1) ? 2.0f : -2.0f;
        Velox3D_AddTransform(world3D, boat, bx, 1.0f, bz, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddMovement(world3D, boat);
        Velox3D_AddRigidBody(world3D, boat, 2.5f, false);
        Velox3D_AddBoxCollider(world3D, boat, 1.8f, 0.35f, 0.9f);
        Velox3D_AddPhysicalMaterial(world3D, boat, 0.6f, 0.4f, 0.2f);
        entities3D.push_back({boat, GOLD, {1.8f, 0.35f, 0.9f}, 1});
    }

    // Buoyant Bobbing Spheres
    for (int i = 0; i < 8; ++i) {
        auto sphere = Velox3D_CreateEntity(world3D);
        float sx = -4.0f + (i % 4) * 2.5f;
        float sz = -3.0f + (i / 4) * 5.0f;
        Velox3D_AddTransform(world3D, sphere, sx, 3.0f + (float)i * 0.5f, sz, 1.0f, 0.0f, 0.0f, 0.0f);
        Velox3D_AddMovement(world3D, sphere);
        Velox3D_AddRigidBody(world3D, sphere, 1.0f, false);
        Velox3D_AddSphereCollider(world3D, sphere, 0.6f);
        Velox3D_AddPhysicalMaterial(world3D, sphere, 0.4f, 0.2f, 0.8f);
        entities3D.push_back({sphere, SKYBLUE, {0.6f, 0.0f, 0.0f}, 0});
    }

    g_camera3D.position = Vector3{ 0.0f, 12.0f, 22.0f };
    g_camera3D.target = Vector3{ 0.0f, 0.0f, 0.0f };
    g_camera3D.up = Vector3{ 0.0f, 1.0f, 0.0f };
    g_camera3D.fovy = 45.0f;
    g_camera3D.projection = CAMERA_PERSPECTIVE;
}

int main() {
    // Initialization
    const int screenWidth = 1280;
    const int screenHeight = 720;

    InitWindow(screenWidth, screenHeight, "Velox Physics Engine");

    // Load Window Icon
    Image icon = LoadImage("assets/velox_icon_window.png");
    SetWindowIcon(icon);
    UnloadImage(icon);

    SetTargetFPS(60);

    // Physics World
    VeloxWorld* world = nullptr;
    std::vector<VisualEntity> entities;

    bool paused = false;
    float frameRotation = 0.0f; 
    double g_stepTimeUs = 0.0;

    // Main game loop
    while (!WindowShouldClose()) {
        bool is3D = (currentMode == EngineMode::Mode3D);

        // --- Scene Switching Logic ---
        if (sceneChanged) {
            if (world) { Velox_DestroyWorld(world); world = nullptr; }
            if (g_world3D) { Velox3D_DestroyWorld(g_world3D); g_world3D = nullptr; }
            entities.clear();
            g_entities3D.clear();
            g_joints3D.clear();
            g_softBodies3D.clear();
            g_sandboxShapes.clear();
            g_jointVisuals.clear();
            g_softBodyVisuals.clear();
            frameRotation = 0.0f;

            if (currentMode == EngineMode::Mode2D) {
                world = Velox_CreateWorld();
                if (currentScene2D == SceneType2D::BouncingBalls) {
                    std::cout << "[SCENE 2D] Loading scene: Bouncing Balls" << std::endl;
                    SetupBouncingBalls(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::ForceFieldDemo) {
                    std::cout << "[SCENE 2D] Loading scene: Force Field Demo" << std::endl;
                    SetupForceFieldDemo(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::OscillationDemo) {
                    std::cout << "[SCENE 2D] Loading scene: Oscillation Demo" << std::endl;
                    SetupOscillationDemo(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::ProjectileDemo) {
                    std::cout << "[SCENE 2D] Loading scene: Projectile Demo" << std::endl;
                    SetupProjectileDemo(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::GravityDemo) {
                    std::cout << "[SCENE 2D] Loading scene: Gravity Demo" << std::endl;
                    SetupGravityDemo(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::JointDemo) {
                    std::cout << "[SCENE 2D] Loading scene: Joint Demo" << std::endl;
                    SetupJointDemo(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::SandboxDemo) {
                    std::cout << "[SCENE 2D] Loading scene: Sandbox Demo" << std::endl;
                    SetupSandboxDemo(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::ChainDemo) {
                    std::cout << "[SCENE 2D] Loading scene: Chain Demo" << std::endl;
                    SetupChainDemo(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::RaycastDemo) {
                    std::cout << "[SCENE 2D] Loading scene: Raycast Demo" << std::endl;
                    SetupRaycastDemo(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::RevolutePrismaticDemo) {
                    std::cout << "[SCENE 2D] Loading scene: Revolute Prismatic Demo" << std::endl;
                    SetupRevolutePrismaticDemo(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::CCDShowcase) {
                    std::cout << "[SCENE 2D] Loading scene: CCD Showcase" << std::endl;
                    SetupCCDShowcase(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::SleepingShowcase) {
                    std::cout << "[SCENE 2D] Loading scene: Sleeping Showcase" << std::endl;
                    SetupSleepingShowcase(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::SoftBodySandbox) {
                    std::cout << "[SCENE 2D] Loading scene: Soft Body Sandbox" << std::endl;
                    SetupSoftBodySandbox(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::SoftBodyFunnel) {
                    std::cout << "[SCENE 2D] Loading scene: Soft Body Funnel & Squeeze" << std::endl;
                    SetupSoftBodyFunnel(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::SoftBodyStacking) {
                    std::cout << "[SCENE 2D] Loading scene: Cushion Stacking Showcase" << std::endl;
                    SetupSoftBodyStacking(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::BuoyancyWaterTank) {
                    std::cout << "[SCENE 2D] Loading scene: Buoyancy Water Tank" << std::endl;
                    SetupBuoyancyWaterTank(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::ChaosDestruction) {
                    std::cout << "[SCENE 2D] Loading scene: 1,000-Body Chaos Destruction" << std::endl;
                    SetupChaosDestruction(world, entities, screenWidth, screenHeight);
                } else if (currentScene2D == SceneType2D::RagdollNetwork) {
                    std::cout << "[SCENE 2D] Loading scene: Articulated Ragdoll Network" << std::endl;
                    SetupRagdollNetwork(world, entities, screenWidth, screenHeight);
                }
            } else {
                g_world3D = Velox3D_CreateWorld();
                if (currentScene3D == SceneType3D::Pyramid3D) {
                    std::cout << "[SCENE 3D] Loading scene: 3D Cube Stacking Pyramid" << std::endl;
                    Setup3DPyramidScene(g_world3D, g_entities3D);
                } else if (currentScene3D == SceneType3D::Spheres3D) {
                    std::cout << "[SCENE 3D] Loading scene: 3D Spheres & Chaos Swarm" << std::endl;
                    Setup3DSpheresScene(g_world3D, g_entities3D);
                } else if (currentScene3D == SceneType3D::Ragdoll3D) {
                    std::cout << "[SCENE 3D] Loading scene: 3D Articulated Ragdolls & Chains" << std::endl;
                    Setup3DRagdollScene(g_world3D, g_entities3D, g_joints3D);
                } else if (currentScene3D == SceneType3D::Raycast3D) {
                    std::cout << "[SCENE 3D] Loading scene: 3D Interactive Laser Raycast" << std::endl;
                    Setup3DRaycastScene(g_world3D, g_entities3D);
                } else if (currentScene3D == SceneType3D::ChaosDestruction3D) {
                    std::cout << "[SCENE 3D] Loading scene: 3D Chaos & Wrecking Ball Destruction" << std::endl;
                    Setup3DChaosDestructionScene(g_world3D, g_entities3D, g_joints3D);
                } else if (currentScene3D == SceneType3D::Dominos3D) {
                    std::cout << "[SCENE 3D] Loading scene: 3D Domino Cascade Chain Reaction" << std::endl;
                    Setup3DDominosScene(g_world3D, g_entities3D);
                } else if (currentScene3D == SceneType3D::SoftBody3D) {
                    std::cout << "[SCENE 3D] Loading scene: 3D Soft Body Mesh & Jelly Cubes" << std::endl;
                    Setup3DSoftBodyScene(g_world3D, g_entities3D, g_joints3D);
                } else if (currentScene3D == SceneType3D::Buoyancy3D) {
                    std::cout << "[SCENE 3D] Loading scene: 3D Buoyancy Fluid Water Tank" << std::endl;
                    Setup3DBuoyancyScene(g_world3D, g_entities3D);
                }
            }
            sceneChanged = false;
        }

        // Global Key Input
        if (IsKeyPressed(KEY_SPACE)) paused = !paused;

        // Mode Switching via Tab or M key
        if (IsKeyPressed(KEY_TAB) || IsKeyPressed(KEY_M)) {
            currentMode = (currentMode == EngineMode::Mode2D) ? EngineMode::Mode3D : EngineMode::Mode2D;
            sceneChanged = true;
            isDropdownOpen = false;
        }

        // Scene Switching Hotkeys
        int keyIndex = -1;
        if (IsKeyPressed(KEY_ONE)) keyIndex = 0;
        else if (IsKeyPressed(KEY_TWO)) keyIndex = 1;
        else if (IsKeyPressed(KEY_THREE)) keyIndex = 2;
        else if (IsKeyPressed(KEY_FOUR)) keyIndex = 3;
        else if (IsKeyPressed(KEY_FIVE)) keyIndex = 4;
        else if (IsKeyPressed(KEY_SIX)) keyIndex = 5;
        else if (IsKeyPressed(KEY_SEVEN)) keyIndex = 6;
        else if (IsKeyPressed(KEY_EIGHT)) keyIndex = 7;
        else if (IsKeyPressed(KEY_NINE)) keyIndex = 8;
        else if (IsKeyPressed(KEY_ZERO)) keyIndex = 9;
        else if (IsKeyPressed(KEY_Q)) keyIndex = 10;
        else if (IsKeyPressed(KEY_W)) keyIndex = 11;
        else if (IsKeyPressed(KEY_E)) keyIndex = 12;
        else if (IsKeyPressed(KEY_R)) keyIndex = 13;
        else if (IsKeyPressed(KEY_T)) keyIndex = 14;
        else if (IsKeyPressed(KEY_Y)) keyIndex = 15;
        else if (IsKeyPressed(KEY_U)) keyIndex = 16;
        else if (IsKeyPressed(KEY_I)) keyIndex = 17;

        if (currentMode == EngineMode::Mode2D) {
            if (keyIndex >= 0 && keyIndex < 18) {
                selectedItem2D = keyIndex;
                currentScene2D = (SceneType2D)keyIndex;
                sceneChanged = true;
                isDropdownOpen = false;
            }
        } else {
            if (keyIndex >= 0 && keyIndex < 8) {
                selectedItem3D = keyIndex;
                currentScene3D = (SceneType3D)keyIndex;
                sceneChanged = true;
                isDropdownOpen = false;
            }
        }

        // 3D Game Engine Viewport Navigation System (Flycam + Orbit)
        if (is3D) {
            // 1. Unreal / Unity style Flycam Navigation (Right Mouse Button)
            if (!isDropdownOpen && IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
                Vector2 delta = GetMouseDelta();
                float lookSens = 0.003f;
                float moveSpeed = (IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT)) ? 25.0f : 10.0f; // Shift sprint boost
                float dtCam = 1.0f / 60.0f;

                // Calculate forward, right, up vectors
                Vector3 fwd = Vector3Normalize(Vector3Subtract(g_camera3D.target, g_camera3D.position));
                Vector3 right = Vector3Normalize(Vector3CrossProduct(fwd, g_camera3D.up));
                Vector3 up = g_camera3D.up;

                // Mouse freelook rotation
                Matrix rotY = MatrixRotate(up, -delta.x * lookSens);
                fwd = Vector3Transform(fwd, rotY);
                right = Vector3Transform(right, rotY);

                Matrix rotX = MatrixRotate(right, -delta.y * lookSens);
                fwd = Vector3Transform(fwd, rotX);

                // Keyboard flycam translation (W/A/S/D/Q/E)
                Vector3 moveDelta = {0,0,0};
                if (IsKeyDown(KEY_W)) moveDelta = Vector3Add(moveDelta, Vector3Scale(fwd, moveSpeed * dtCam));
                if (IsKeyDown(KEY_S)) moveDelta = Vector3Subtract(moveDelta, Vector3Scale(fwd, moveSpeed * dtCam));
                if (IsKeyDown(KEY_D)) moveDelta = Vector3Add(moveDelta, Vector3Scale(right, moveSpeed * dtCam));
                if (IsKeyDown(KEY_A)) moveDelta = Vector3Subtract(moveDelta, Vector3Scale(right, moveSpeed * dtCam));
                if (IsKeyDown(KEY_E)) moveDelta = Vector3Add(moveDelta, Vector3Scale(up, moveSpeed * dtCam)); // Elevate up
                if (IsKeyDown(KEY_Q)) moveDelta = Vector3Subtract(moveDelta, Vector3Scale(up, moveSpeed * dtCam)); // Elevate down

                g_camera3D.position = Vector3Add(g_camera3D.position, moveDelta);
                g_camera3D.target = Vector3Add(g_camera3D.position, Vector3Scale(fwd, 10.0f));
            }
            // 2. Middle mouse button orbit
            else if (!isDropdownOpen && IsMouseButtonDown(MOUSE_BUTTON_MIDDLE)) {
                Vector2 delta = GetMouseDelta();
                float sens = 0.005f;
                float dist = Vector3Distance(g_camera3D.position, g_camera3D.target);
                float angleXZ = atan2f(g_camera3D.position.x - g_camera3D.target.x, g_camera3D.position.z - g_camera3D.target.z);
                float hyp = sqrtf((g_camera3D.position.x - g_camera3D.target.x)*(g_camera3D.position.x - g_camera3D.target.x) + (g_camera3D.position.z - g_camera3D.target.z)*(g_camera3D.position.z - g_camera3D.target.z));
                float angleY = atan2f(g_camera3D.position.y - g_camera3D.target.y, hyp);

                angleXZ -= delta.x * sens;
                angleY += delta.y * sens;
                if (angleY > 1.45f) angleY = 1.45f;
                if (angleY < 0.05f) angleY = 0.05f;

                g_camera3D.position.x = g_camera3D.target.x + dist * cosf(angleY) * sinf(angleXZ);
                g_camera3D.position.y = g_camera3D.target.y + dist * sinf(angleY);
                g_camera3D.position.z = g_camera3D.target.z + dist * cosf(angleY) * cosf(angleXZ);
            }

            // Mouse wheel zoom
            float wheel = GetMouseWheelMove();
            if (!isDropdownOpen && wheel != 0.0f) {
                Vector3 fwd = Vector3Subtract(g_camera3D.target, g_camera3D.position);
                float len = Vector3Length(fwd);
                if (len > 3.0f || wheel < 0.0f) {
                    g_camera3D.position = Vector3Add(g_camera3D.position, Vector3Scale(Vector3Normalize(fwd), wheel * 2.0f));
                }
            }

            // 3. Interactive 3D Projectile Cannon (Left-Click Shooting)
            Vector2 mouse = GetMousePosition();
            if (!isDropdownOpen && !IsMouseButtonDown(MOUSE_BUTTON_RIGHT) && IsMouseButtonPressed(MOUSE_LEFT_BUTTON) && mouse.x < screenWidth - 360 && g_world3D) {
                Ray mouseRay = GetMouseRay(mouse, g_camera3D);
                auto cannonBall = Velox3D_CreateEntity(g_world3D);
                Vector3 spawnPos = Vector3Add(g_camera3D.position, Vector3Scale(mouseRay.direction, 1.5f));
                Velox3D_AddTransform(g_world3D, cannonBall, spawnPos.x, spawnPos.y, spawnPos.z, 1.0f, 0.0f, 0.0f, 0.0f);
                Velox3D_AddMovement(g_world3D, cannonBall);
                Velox3D_AddRigidBody(g_world3D, cannonBall, 25.0f, false); // Heavy momentum
                float shootSpeed = 60.0f; // High velocity
                Velox3D_SetVelocity(g_world3D, cannonBall, mouseRay.direction.x * shootSpeed, mouseRay.direction.y * shootSpeed, mouseRay.direction.z * shootSpeed);
                Velox3D_AddSphereCollider(g_world3D, cannonBall, 0.6f);
                Velox3D_AddPhysicalMaterial(g_world3D, cannonBall, 0.4f, 0.2f, 0.5f);
                g_entities3D.push_back({cannonBall, RED, {0.6f, 0.0f, 0.0f}, 0});
            }

            // Real-time 3D Raycasting (Raycast Scene)
            if (currentScene3D == SceneType3D::Raycast3D && g_world3D) {
                Ray mouseRay = GetMouseRay(GetMousePosition(), g_camera3D);
                g_raycast3DStart = mouseRay.position;
                Velox::EntityID hitEntity = 0;
                float hx, hy, hz, nx, ny, nz, dist;
                g_raycast3DHit = Velox3D_Raycast(g_world3D,
                                                mouseRay.position.x, mouseRay.position.y, mouseRay.position.z,
                                                mouseRay.direction.x, mouseRay.direction.y, mouseRay.direction.z,
                                                100.0f, &hitEntity, &hx, &hy, &hz, &nx, &ny, &nz, &dist);
                if (g_raycast3DHit) {
                    g_raycast3DHitPt = {hx, hy, hz};
                    g_raycast3DNormal = {nx, ny, nz};
                } else {
                    g_raycast3DHitPt = Vector3Add(mouseRay.position, Vector3Scale(mouseRay.direction, 40.0f));
                }
            }
        }

        // --- Interactive Mouse Dragging System (2D Scenes) ---
        static bool isDraggingEntity = false;
        static Velox::EntityID draggedEntityId = 0;
        static bool draggedIsSandbox = false;
        static Vector2 dragLocalOffset = {0.0f, 0.0f};

        // Reset drag when scene switches
        if (sceneChanged) {
            isDraggingEntity = false;
            draggedEntityId = 0;
        }

        // Mouse Dragging for supported scenes (Joints, Revolute/Prismatic, Sandbox, Stacking, Ragdoll)
        bool allowMouseDrag = !is3D && !isDropdownOpen && (currentScene2D == SceneType2D::JointDemo ||
                               currentScene2D == SceneType2D::RevolutePrismaticDemo ||
                               currentScene2D == SceneType2D::SandboxDemo ||
                               currentScene2D == SceneType2D::SleepingShowcase ||
                               currentScene2D == SceneType2D::RagdollNetwork ||
                               currentScene2D == SceneType2D::SoftBodyStacking);

        if (allowMouseDrag && world) {
            Vector2 mouse = GetMousePosition();
            if (IsMouseButtonPressed(MOUSE_LEFT_BUTTON) && mouse.x < screenWidth - 360) {
                // Find nearest dynamic entity under mouse
                float bestDistSq = 45.0f * 45.0f;
                Velox::EntityID hitId = 0;
                bool isSandboxShape = false;
                Vector2 hitPos = {0.0f, 0.0f};

                for (const auto& ve : entities) {
                    if (ve.type == 2) continue; // Skip force fields
                    if (Velox_IsStatic(world, ve.id)) continue; // Never drag immovable static anchors
                    float ex, ey, erot;
                    Velox_GetPosition(world, ve.id, &ex, &ey, &erot);
                    float dSq = (mouse.x - ex)*(mouse.x - ex) + (mouse.y - ey)*(mouse.y - ey);
                    if (dSq < bestDistSq) {
                        bestDistSq = dSq;
                        hitId = ve.id;
                        hitPos = {ex, ey};
                        isSandboxShape = false;
                    }
                }

                for (const auto& sb : g_sandboxShapes) {
                    if (Velox_IsStatic(world, sb.id)) continue; // Never drag immovable static anchors
                    float ex, ey, erot;
                    Velox_GetPosition(world, sb.id, &ex, &ey, &erot);
                    float dSq = (mouse.x - ex)*(mouse.x - ex) + (mouse.y - ey)*(mouse.y - ey);
                    if (dSq < bestDistSq) {
                        bestDistSq = dSq;
                        hitId = sb.id;
                        hitPos = {ex, ey};
                        isSandboxShape = true;
                    }
                }

                if (hitId != 0) {
                    isDraggingEntity = true;
                    draggedEntityId = hitId;
                    draggedIsSandbox = isSandboxShape;
                    dragLocalOffset = {hitPos.x - mouse.x, hitPos.y - mouse.y};
                    Velox_WakeTouching(world, hitId);
                }
            }

            if (isDraggingEntity && IsMouseButtonDown(MOUSE_LEFT_BUTTON)) {
                Vector2 mouse = GetMousePosition();
                float targetX = mouse.x + dragLocalOffset.x;
                float targetY = mouse.y + dragLocalOffset.y;
                float curX, curY, curRot;
                Velox_GetPosition(world, draggedEntityId, &curX, &curY, &curRot);
                Velox_SetPosition(world, draggedEntityId, targetX, targetY);
                // Impart smooth throw velocity
                Velox_SetVelocity(world, draggedEntityId, (targetX - curX) * 35.0f, (targetY - curY) * 35.0f);
                Velox_WakeTouching(world, draggedEntityId);
            }

            if (isDraggingEntity && IsMouseButtonReleased(MOUSE_LEFT_BUTTON)) {
                isDraggingEntity = false;
                draggedEntityId = 0;
            }
        }

        // Mouse Spawning (Force Field Demo)
        if (!is3D && !isDropdownOpen && world && currentScene2D == SceneType2D::ForceFieldDemo && IsMouseButtonPressed(MOUSE_LEFT_BUTTON)) {
            Vector2 mouse = GetMousePosition();
            if (mouse.x < screenWidth - 360) {
                auto id = Velox_CreateEntity(world);
                Velox_AddTransform(world, id, mouse.x, mouse.y, 0.0f);
                Velox_AddRigidBody(world, id, 1.0f, false);
                Velox_AddMovement(world, id);
                Velox_AddCircleCollider(world, id, 15.0f);
                Velox_SetDamping(world, id, 0.05f, 0.1f);
                Velox_AddRotation(world, id, 0.0f, 0, 0);

                VisualEntity ve;
                ve.id = id;
                ve.color = ColorFromHSV((float)GetRandomValue(0, 360), 0.9f, 1.0f);
                ve.type = 0;
                ve.radius = 15.0f;
                ve.spawnTime = gameTime; // Track spawn time
                entities.push_back(ve);
            }
        }

        // Mouse Shooting (Projectile Demo) - High Impulse Heavy Cannonball
        if (!is3D && !isDropdownOpen && world && currentScene2D == SceneType2D::ProjectileDemo && IsMouseButtonPressed(MOUSE_LEFT_BUTTON)) {
            Vector2 mouse = GetMousePosition();
            if (mouse.x < screenWidth - 360) {
                float spawnX = 90.0f;
                float spawnY = (float)screenHeight - 90.0f;
                
                auto id = Velox_CreateEntity(world);
                Velox_AddTransform(world, id, spawnX, spawnY, 0.0f);
                Velox_AddRigidBody(world, id, 6.0f, false); // Heavy mass for destruction
                Velox_AddMovement(world, id);
                Velox_AddCircleCollider(world, id, 16.0f); // High-momentum cannonball
                Velox_AddPhysicalMaterial(world, id, 0.4f, 0.3f, 0.4f);
                Velox_SetDamping(world, id, 0.005f, 0.005f);
                
                // Calculate high-impulse velocity towards mouse cursor
                float dx = mouse.x - spawnX;
                float dy = mouse.y - spawnY;
                float len = sqrt(dx*dx + dy*dy);
                if (len < 1.0f) len = 1.0f;
                float launchSpeed = 1800.0f; // High impulse muzzle velocity
                Velox_SetVelocity(world, id, (dx/len) * launchSpeed, (dy/len) * launchSpeed);

                VisualEntity ve;
                ve.id = id;
                ve.color = RED;
                ve.type = 0; // Cannonball Circle
                ve.radius = 16.0f;
                ve.spawnTime = gameTime;
                ve.isProjectile = true;
                entities.push_back(ve);
            }
        }
        
        // Directional Gravity control (Gravity Demo) — WASD / Arrows rotate gravity direction
        if (!is3D && world && currentScene2D == SceneType2D::GravityDemo) {
            float rotSpeed = 2.5f * (1.0f / 60.0f);
            if (IsKeyDown(KEY_A) || IsKeyDown(KEY_LEFT)) g_gravAngle -= rotSpeed * 2.0f;
            if (IsKeyDown(KEY_D) || IsKeyDown(KEY_RIGHT)) g_gravAngle += rotSpeed * 2.0f;
            if (IsKeyPressed(KEY_W) || IsKeyPressed(KEY_UP)) g_gravAngle = -1.5708f; // straight up
            if (IsKeyPressed(KEY_S) || IsKeyPressed(KEY_DOWN)) g_gravAngle =  1.5708f; // straight down
            float gMag = 1100.0f;
            Velox_SetGravity(world, cosf(g_gravAngle) * gMag, sinf(g_gravAngle) * gMag);
        }

        // Frame Rotation (Only for Bouncing Balls)
        if (!is3D && world && currentScene2D == SceneType2D::BouncingBalls) {
            float rotSpeed = 2.0f * (1.0f/60.0f);
            if (IsKeyDown(KEY_LEFT)) frameRotation -= rotSpeed;
            if (IsKeyDown(KEY_RIGHT)) frameRotation += rotSpeed;

            // Update Wall Transforms for Bouncing Balls
             Vector2 center = {screenWidth/2.0f, screenHeight/2.0f};
             float wallThickness = 20.0f;
             struct WallRel { float x, y, w, h; };
             WallRel relWalls[] = {
                {0, -(screenHeight - wallThickness)/2.0f, (float)screenWidth, wallThickness}, // Top
                {0, (screenHeight - wallThickness)/2.0f, (float)screenWidth, wallThickness}, // Bottom
                {-(screenWidth - wallThickness)/2.0f, 0, wallThickness, (float)screenHeight - 2*wallThickness}, // Left
                {(screenWidth - wallThickness)/2.0f, 0, wallThickness, (float)screenHeight - 2*wallThickness} // Right
            };

            for (int i = 0; i < 4 && i < entities.size(); ++i) {
                VisualEntity& ve = entities[i];
                float rx = relWalls[i].x;
                float ry = relWalls[i].y;
                float c = cos(frameRotation);
                float s = sin(frameRotation);
                float newX = center.x + (rx * c - ry * s);
                float newY = center.y + (rx * s + ry * c);
                Velox_AddTransform(world, ve.id, newX, newY, frameRotation);
            }
        }

        // Physics Step
        float dt = 1.0f / 60.0f;
        if (!paused) {
            gameTime += dt;

            if (is3D) {
                if (g_world3D) {
                    // Apply 3D Archimedes Buoyancy and Linear/Angular Fluid Drag (Buoyancy Scene)
                    if (currentScene3D == SceneType3D::Buoyancy3D) {
                        float waterLevelY = 0.0f;
                        for (auto& ve : g_entities3D) {
                            // Skip static ground and tank walls
                            if (ve.size.x >= 10.0f || ve.size.z >= 10.0f) continue;

                            float x, y, z, qw, qx, qy, qz;
                            Velox3D_GetTransform(g_world3D, ve.id, &x, &y, &z, &qw, &qx, &qy, &qz);
                            float halfH = (ve.type == 0) ? ve.size.x : ve.size.y;
                            float submerged = (waterLevelY - (y - halfH)) / (2.0f * halfH);
                            if (submerged > 0.0f) {
                                if (submerged > 1.0f) submerged = 1.0f;
                                float mass = (ve.type == 1) ? 2.5f : 1.0f;
                                // Archimedes upward force (density ratio 2.0 -> floats ~50% submerged at y=0)
                                Velox3D_ApplyForce(g_world3D, ve.id, 0.0f, submerged * mass * 9.81f * 2.0f, 0.0f);

                                float vx, vy, vz, wx, wy, wz;
                                Velox3D_GetVelocity(g_world3D, ve.id, &vx, &vy, &vz);
                                Velox3D_GetAngularVelocity(g_world3D, ve.id, &wx, &wy, &wz);
                                float linDragH = fmaxf(0.0f, 1.0f - 2.5f * submerged * dt);
                                float linDragV = fmaxf(0.0f, 1.0f - 3.5f * submerged * dt);
                                float angDrag  = fmaxf(0.0f, 1.0f - 4.0f * submerged * dt);
                                Velox3D_SetVelocity(g_world3D, ve.id, vx * linDragH, vy * linDragV, vz * linDragH);
                                Velox3D_SetAngularVelocity(g_world3D, ve.id, wx * angDrag, wy * angDrag, wz * angDrag);
                            }
                        }
                    }

                    auto stepStart = std::chrono::high_resolution_clock::now();
                    Velox3D_Step(g_world3D, dt);
                    auto stepEnd = std::chrono::high_resolution_clock::now();
                    double curStepUs = std::chrono::duration<double, std::micro>(stepEnd - stepStart).count();
                    g_stepTimeUs = g_stepTimeUs * 0.9 + curStepUs * 0.1;
                }
            } else if (world) {
                // --- Entity Cleanup (Force Field Demo) ---
                if (currentScene2D == SceneType2D::ForceFieldDemo) {
                    for (auto it = entities.begin(); it != entities.end(); ) {
                        if (it->type == 0 && (gameTime - it->spawnTime) >= 10.0f) {
                            Velox_DestroyEntity(world, it->id);
                            it = entities.erase(it);
                        } else {
                            ++it;
                        }
                    }
                } else if (currentScene2D == SceneType2D::ProjectileDemo) {
                    for (auto it = entities.begin(); it != entities.end(); ) {
                        if (it->isProjectile && (gameTime - it->spawnTime > 10.0f)) {
                            Velox_DestroyEntity(world, it->id);
                            it = entities.erase(it);
                        } else {
                            ++it;
                        }
                    }
                }
                
                // Perform mouse Raycast in Raycast Demo only
                if (currentScene2D == SceneType2D::RaycastDemo) {
                    Vector2 mouse = GetMousePosition();
                    g_raycastStart = { (float)screenWidth * 0.1f, 80.0f };
                    g_raycastEnd = mouse;
                    
                    float dx = g_raycastEnd.x - g_raycastStart.x;
                    float dy = g_raycastEnd.y - g_raycastStart.y;
                    float dist = std::sqrt(dx*dx + dy*dy);
                    
                    float hx, hy, nx, ny, frac;
                    Velox::EntityID hitId;
                    g_raycastHit = Velox_Raycast(world, g_raycastStart.x, g_raycastStart.y, dx, dy, dist, &hx, &hy, &nx, &ny, &frac, &hitId);
                    if (g_raycastHit) {
                        g_raycastHitPt = {hx, hy};
                        g_raycastNormal = {nx, ny};
                        g_raycastFrac = frac;
                    }
                }

                // --- Dynamic Soft Body Spawner (Funnel Demo) ---
                if (currentScene2D == SceneType2D::SoftBodyFunnel) {
                    static float funnelSpawnTimer = 0.0f;
                    static int nextFunnelSpawnIndex = 0;
                    
                    static SceneType2D lastScene = SceneType2D::BouncingBalls;
                    if (lastScene != currentScene2D) {
                        funnelSpawnTimer = 0.0f;
                        nextFunnelSpawnIndex = 0;
                        lastScene = currentScene2D;
                    }

                    funnelSpawnTimer += dt;
                    
                    if (funnelSpawnTimer >= 1.5f && nextFunnelSpawnIndex < 4) {
                        funnelSpawnTimer = 0.0f;
                        float spawnX = screenWidth * 0.5f;
                        float spawnY = 85.0f;

                        if (nextFunnelSpawnIndex == 0) {
                            auto blob1 = Velox_CreateSoftBodyBlob(world, spawnX, spawnY, 35.0f, 10, 0.04f, 0.05f, 9.0f);
                            SoftBodyVisual sbv1;
                            sbv1.managerId = blob1;
                            sbv1.color = ORANGE;
                            for (int i = 0; i < 10; ++i) sbv1.nodes.push_back(Velox_GetSoftBodyNode(world, blob1, i));
                            g_softBodyVisuals.push_back(sbv1);
                        } else if (nextFunnelSpawnIndex == 1) {
                            float starVertsX[] = { 0, 12, 38, 18, 28, 0, -28, -18, -38, -12 };
                            float starVertsY[] = { -38, -12, -12, 6, 32, 18, 32, 6, -12, -12 };
                            auto star1 = Velox_CreateSoftBodyShapeMatched(world, spawnX, spawnY, starVertsX, starVertsY, 10, 0.02f, 8.0f);
                            SoftBodyVisual sbv2;
                            sbv2.managerId = star1;
                            sbv2.color = PINK;
                            for (int i = 0; i < 10; ++i) sbv2.nodes.push_back(Velox_GetSoftBodyNode(world, star1, i));
                            g_softBodyVisuals.push_back(sbv2);
                        } else if (nextFunnelSpawnIndex == 2) {
                            auto blob2 = Velox_CreateSoftBodyBlob(world, spawnX, spawnY, 32.0f, 10, 0.04f, 0.05f, 9.0f);
                            SoftBodyVisual sbv3;
                            sbv3.managerId = blob2;
                            sbv3.color = GREEN;
                            for (int i = 0; i < 10; ++i) sbv3.nodes.push_back(Velox_GetSoftBodyNode(world, blob2, i));
                            g_softBodyVisuals.push_back(sbv3);
                        } else if (nextFunnelSpawnIndex == 3) {
                            float hexVertsX[] = { 0, 28, 28, 0, -28, -28 };
                            float hexVertsY[] = { -32, -16, 16, 32, 16, -16 };
                            auto star2 = Velox_CreateSoftBodyShapeMatched(world, spawnX, spawnY, hexVertsX, hexVertsY, 6, 0.03f, 8.0f);
                            SoftBodyVisual sbv4;
                            sbv4.managerId = star2;
                            sbv4.color = SKYBLUE;
                            for (int i = 0; i < 6; ++i) sbv4.nodes.push_back(Velox_GetSoftBodyNode(world, star2, i));
                            g_softBodyVisuals.push_back(sbv4);
                        }
                        nextFunnelSpawnIndex++;
                    }
                }

                // --- Buoyancy Water Tank Simulation Logic ---
                if (currentScene2D == SceneType2D::BuoyancyWaterTank) {
                    float waterY = screenHeight * 0.5f;
                    for (auto& ve : entities) {
                        if (ve.type == 0 || (ve.type == 1 && ve.color.r != GRAY.r)) {
                            float x, y, rot;
                            Velox_GetPosition(world, ve.id, &x, &y, &rot);
                            if (y > waterY) {
                                float depth = y - waterY;
                                float buoyancy = -depth * 40.0f;
                                float vx, vy, vrot;
                                Velox_GetVelocity(world, ve.id, &vx, &vy, &vrot);
                                vy += (buoyancy * dt) - (vy * 0.06f);
                                vx *= 0.98f;
                                Velox_SetVelocity(world, ve.id, vx, vy);
                            }
                        }
                    }

                    if (!isDropdownOpen && IsMouseButtonPressed(MOUSE_LEFT_BUTTON)) {
                        Vector2 mouse = GetMousePosition();
                        if (mouse.x > 50 && mouse.x < screenWidth - 360) {
                            auto ball = Velox_CreateEntity(world);
                            Velox_AddTransform(world, ball, mouse.x, mouse.y, 0.0f);
                            Velox_AddRigidBody(world, ball, 1.0f, false);
                            Velox_AddMovement(world, ball);
                            Velox_AddCircleCollider(world, ball, 14.0f);
                            Velox_AddPhysicalMaterial(world, ball, 0.8f, 0.2f, 0.6f);
                            entities.push_back({ball, ORANGE, 14.0f, 0.0f, 0.0f, 0, 0.0f, false, nullptr});
                        }
                    }
                }

                // --- Chaos & Destruction Wrecking Ball Drag ---
                if (currentScene2D == SceneType2D::ChaosDestruction) {
                    if (!isDropdownOpen && IsMouseButtonDown(MOUSE_LEFT_BUTTON)) {
                        Vector2 mouse = GetMousePosition();
                        if (mouse.x > 50 && mouse.x < screenWidth - 360) {
                            for (auto& ve : entities) {
                                if (ve.color.r == MAROON.r && ve.color.g == MAROON.g && ve.color.b == MAROON.b) {
                                    Velox_AddTransform(world, ve.id, mouse.x, mouse.y, 0.0f);
                                    Velox_SetVelocity(world, ve.id, 0.0f, 0.0f);
                                }
                            }
                        }
                    }
                }

                auto stepStart = std::chrono::high_resolution_clock::now();
                Velox_Step(world, dt);
                auto stepEnd = std::chrono::high_resolution_clock::now();
                double curStepUs = std::chrono::duration<double, std::micro>(stepEnd - stepStart).count();
                g_stepTimeUs = g_stepTimeUs * 0.9 + curStepUs * 0.1;
            }
        }

        // Draw
        BeginDrawing();
            ClearBackground(Color{15, 15, 20, 255}); // Dark Mode

            if (is3D && g_world3D) {
                BeginMode3D(g_camera3D);
                    DrawGrid(30, 1.0f);

                    // Draw 3D Entities (with exact quaternion orientation for boxes)
                    for (const auto& ve : g_entities3D) {
                        float x, y, z, qw, qx, qy, qz;
                        Velox3D_GetTransform(g_world3D, ve.id, &x, &y, &z, &qw, &qx, &qy, &qz);
                        if (ve.type == 0) { // Sphere
                            DrawSphere(Vector3{x, y, z}, ve.size.x, ve.color);
                            DrawSphereWires(Vector3{x, y, z}, ve.size.x, 10, 10, Fade(BLACK, 0.25f));
                        } else if (ve.type == 1) { // Oriented Box
                            DrawOrientedBox(Vector3{x, y, z}, ve.size, qw, qx, qy, qz, ve.color, Fade(BLACK, 0.4f));
                        }
                    }

                    // Draw 3D Joints
                    for (const auto& j : g_joints3D) {
                        float ax, ay, az, aqw, aqx, aqy, aqz;
                        float bx, by, bz, bqw, bqx, bqy, bqz;
                        Velox3D_GetTransform(g_world3D, j.idA, &ax, &ay, &az, &aqw, &aqx, &aqy, &aqz);
                        Velox3D_GetTransform(g_world3D, j.idB, &bx, &by, &bz, &bqw, &bqx, &bqy, &bqz);
                        DrawLine3D(Vector3{ax, ay, az}, Vector3{bx, by, bz}, j.color);
                    }

                    // Draw 3D Soft Body Mesh Surfaces
                    for (const auto& sb : g_softBodies3D) {
                        size_t nodeCount = sb.nodes.size();
                        if (nodeCount == 0) continue;
                        std::vector<Vector3> pts(nodeCount);
                        for (size_t i = 0; i < nodeCount; ++i) {
                            float x, y, z, qw, qx, qy, qz;
                            Velox3D_GetTransform(g_world3D, sb.nodes[i], &x, &y, &z, &qw, &qx, &qy, &qz);
                            pts[i] = Vector3{x, y, z};
                        }
                        for (size_t i = 0; i + 2 < sb.indices.size(); i += 3) {
                            int idx0 = sb.indices[i];
                            int idx1 = sb.indices[i + 1];
                            int idx2 = sb.indices[i + 2];
                            if (idx0 < (int)nodeCount && idx1 < (int)nodeCount && idx2 < (int)nodeCount) {
                                Vector3 p0 = pts[idx0];
                                Vector3 p1 = pts[idx1];
                                Vector3 p2 = pts[idx2];
                                DrawTriangle3D(p0, p1, p2, sb.color);
                                if (sb.isDoubleSided) {
                                    DrawTriangle3D(p0, p2, p1, sb.color);
                                }
                            }
                        }
                    }

                    // Draw 3D Water Plane for Buoyancy Scene
                    if (currentScene3D == SceneType3D::Buoyancy3D) {
                        DrawGrid(24, 1.0f);
                        DrawPlane(Vector3{0.0f, 0.0f, 0.0f}, Vector2{24.0f, 24.0f}, Fade(BLUE, 0.35f));
                    }

                    // Draw 3D Laser Raycast
                    if (currentScene3D == SceneType3D::Raycast3D) {
                        DrawLine3D(g_raycast3DStart, g_raycast3DHitPt, RED);
                        if (g_raycast3DHit) {
                            DrawSphere(g_raycast3DHitPt, 0.15f, RED);
                            Vector3 normEnd = Vector3Add(g_raycast3DHitPt, Vector3Scale(g_raycast3DNormal, 1.2f));
                            DrawLine3D(g_raycast3DHitPt, normEnd, GREEN);
                            DrawSphere(normEnd, 0.08f, GREEN);
                        }
                    }
                EndMode3D();

                // 3D Aim Reticle Crosshairs (Center of screen)
                Vector2 centerHUD = { (float)screenWidth / 2.0f, (float)screenHeight / 2.0f };
                DrawCircleLines((int)centerHUD.x, (int)centerHUD.y, 8, Fade(RED, 0.7f));
                DrawLine((int)centerHUD.x - 12, (int)centerHUD.y, (int)centerHUD.x - 3, (int)centerHUD.y, RED);
                DrawLine((int)centerHUD.x + 3, (int)centerHUD.y, (int)centerHUD.x + 12, (int)centerHUD.y, RED);
                DrawLine((int)centerHUD.x, (int)centerHUD.y - 12, (int)centerHUD.x, (int)centerHUD.y - 3, RED);
                DrawLine((int)centerHUD.x, (int)centerHUD.y + 3, (int)centerHUD.x, (int)centerHUD.y + 12, RED);
            } else if (world) {
                // --- Draw Buoyancy Water Tank Overlay ---
                if (currentScene2D == SceneType2D::BuoyancyWaterTank) {
                    DrawRectangle(0, (int)(screenHeight * 0.5f), screenWidth, (int)(screenHeight * 0.5f), Fade(BLUE, 0.25f));
                    DrawLineEx({0, screenHeight * 0.5f}, {(float)screenWidth, screenHeight * 0.5f}, 2.0f, SKYBLUE);
                    DrawText("Water Surface Level (Buoyancy Field)", 40, (int)(screenHeight * 0.5f) - 18, 11, SKYBLUE);
                }

                // --- Draw Distance Joints ---
                if (currentScene2D == SceneType2D::JointDemo || currentScene2D == SceneType2D::ChaosDestruction) {
                    for (const auto& jv : g_jointVisuals) {
                        float ax, ay, ar, bx, by, br;
                        Velox_GetPosition(world, jv.idA, &ax, &ay, &ar);
                        Velox_GetPosition(world, jv.idB, &bx, &by, &br);
                        DrawLineEx({ax, ay}, {bx, by}, 2.5f, jv.color);
                    }
                }

                // --- Draw Ragdoll Articulated Skeleton ---
                if (currentScene2D == SceneType2D::RagdollNetwork) {
                    for (const auto& jv : g_jointVisuals) {
                        float ax, ay, ar, bx, by, br;
                        Velox_GetPosition(world, jv.idA, &ax, &ay, &ar);
                        Velox_GetPosition(world, jv.idB, &bx, &by, &br);
                        DrawLineEx({ax, ay}, {bx, by}, 2.0f, Fade(YELLOW, 0.7f));
                    }
                }

                // --- Custom Joint Renderings for Revolute & Prismatic Showcase ---
                if (currentScene2D == SceneType2D::RevolutePrismaticDemo) {
                    for (const auto& jv : g_jointVisuals) {
                        float ax, ay, ar, bx, by, br;
                        Velox_GetPosition(world, jv.idA, &ax, &ay, &ar);
                        Velox_GetPosition(world, jv.idB, &bx, &by, &br);
                        DrawLineEx({ax, ay}, {bx, by}, 2.0f, jv.color);
                    }

                    // 1. Draw Prismatic Slider Rail
                    float railY = screenHeight * 0.25f;
                    float railMinX = screenWidth * 0.58f - 140.0f;
                    float railMaxX = screenWidth * 0.58f + 140.0f;
                    DrawLineEx({railMinX, railY}, {railMaxX, railY}, 2.0f, Fade(SKYBLUE, 0.4f));
                    DrawCircleV({railMinX, railY}, 4.0f, SKYBLUE);
                    DrawCircleV({railMaxX, railY}, 4.0f, SKYBLUE);
                    DrawText("Slider Axis Guide", (int)railMinX, (int)railY - 15, 10, SKYBLUE);

                    // 2. Draw Pulley Cables
                    float leftX = 580.0f;
                    float rightX = 760.0f;
                    float groundY = 420.0f;

                    float w1x = 0, w1y = 0, w2x = 0, w2y = 0;
                    for (const auto& ve : entities) {
                        if (ve.color.r == PURPLE.r && ve.color.g == PURPLE.g && ve.color.b == PURPLE.b) {
                            float rot;
                            Velox_GetPosition(world, ve.id, &w1x, &w1y, &rot);
                        }
                        if (ve.color.r == MAGENTA.r && ve.color.g == MAGENTA.g && ve.color.b == MAGENTA.b) {
                            float rot;
                            Velox_GetPosition(world, ve.id, &w2x, &w2y, &rot);
                        }
                    }

                    if (w1x != 0 && w2x != 0) {
                        DrawLineEx({w1x, w1y}, {leftX, groundY}, 2.0f, LIGHTGRAY);
                        DrawLineEx({leftX, groundY}, {rightX, groundY}, 2.0f, LIGHTGRAY);
                        DrawLineEx({rightX, groundY}, {w2x, w2y}, 2.0f, LIGHTGRAY);

                        DrawCircleV({leftX, groundY}, 12.0f, DARKGRAY);
                        DrawCircleLines((int)leftX, (int)groundY, 12, WHITE);
                        DrawCircleV({rightX, groundY}, 12.0f, DARKGRAY);
                        DrawCircleLines((int)rightX, (int)groundY, 12, WHITE);
                    }

                    // 3. Draw Labels for clarity
                    DrawText("Revolute Hinge", (int)(screenWidth * 0.22f) - 40, (int)(screenHeight * 0.25f) - 60, 11, ORANGE);
                    DrawText("Prismatic Slider", (int)(screenWidth * 0.58f) - 40, (int)(screenHeight * 0.25f) - 60, 11, SKYBLUE);
                    DrawText("Coupled Gears", 220, 400, 11, GREEN);
                    DrawText("Pulley System", 620, 380, 11, PURPLE);
                }

                // --- Draw Gravity Arrow (Gravity Demo) ---
                if (currentScene2D == SceneType2D::GravityDemo) {
                    float cx = 100.0f, cy = 660.0f;
                    float len = 60.0f;
                    float ex = cx + cosf(g_gravAngle) * len;
                    float ey = cy + sinf(g_gravAngle) * len;
                    DrawLineEx({cx, cy}, {ex, ey}, 3.5f, {255, 220, 60, 220});
                    DrawCircleV({ex, ey}, 7.5f, {255, 220, 60, 255});
                    DrawText("Gravity Vector (Manual [A/D/W/S/Arrows])", (int)cx - 40, (int)cy + 14, 10, {255, 220, 60, 220});
                }

                // --- Draw Sandbox & Chain Shapes (Polygons & Chains) ---
                if (currentScene2D == SceneType2D::SandboxDemo || currentScene2D == SceneType2D::ChainDemo) {
                    for (const auto& sb : g_sandboxShapes) {
                        float x, y, rot;
                        Velox_GetPosition(world, sb.id, &x, &y, &rot);
                        
                        if (sb.type == 0) { // Circle
                            DrawCircleV({x, y}, 10.0f, sb.color);
                        } else if (sb.type == 2) { // Polygon / Box
                            int count = sb.pts.size();
                            if (count >= 3) {
                                std::vector<Vector2> worldVerts(count);
                                float cosRot = std::cos(rot);
                                float sinRot = std::sin(rot);
                                Vector2 polyCenter = {0.0f, 0.0f};

                                for (int i = 0; i < count; ++i) {
                                    Vector2 lp = sb.pts[i];
                                    worldVerts[i] = { x + (lp.x * cosRot - lp.y * sinRot), y + (lp.x * sinRot + lp.y * cosRot) };
                                    polyCenter.x += worldVerts[i].x;
                                    polyCenter.y += worldVerts[i].y;
                                }
                                polyCenter.x /= (float)count;
                                polyCenter.y /= (float)count;

                                for (int i = 0; i < count; ++i) {
                                    DrawTriangle(polyCenter, worldVerts[i], worldVerts[(i + 1) % count], Fade(sb.color, 0.35f));
                                }

                                for (int i = 0; i < count; ++i) {
                                    DrawLineEx(worldVerts[i], worldVerts[(i + 1) % count], 2.5f, sb.color);
                                }
                            }
                        } else if (sb.type == 3) { // Chain
                            int count = sb.pts.size();
                            for (int i = 0; i < count - 1; ++i) {
                                DrawLineEx(sb.pts[i], sb.pts[i+1], 4.0f, sb.color);
                            }
                        }
                    }
                }

                // Draw Raycast overlays
                if (currentScene2D == SceneType2D::RaycastDemo) {
                    DrawLineEx(g_raycastStart, g_raycastEnd, 1.5f, Fade(SKYBLUE, 0.4f));
                    if (g_raycastHit) {
                        DrawLineEx(g_raycastStart, g_raycastHitPt, 2.0f, RED);
                        DrawCircleV(g_raycastHitPt, 6.0f, RED);
                        Vector2 normalEnd = { g_raycastHitPt.x + g_raycastNormal.x * 25.0f, g_raycastHitPt.y + g_raycastNormal.y * 25.0f };
                        DrawLineEx(g_raycastHitPt, normalEnd, 2.0f, GREEN);
                    }
                }

                // Draw Projectile Cannon Aim Guide
                if (currentScene2D == SceneType2D::ProjectileDemo) {
                    Vector2 mouse = GetMousePosition();
                    Vector2 cannonPos = { 90.0f, (float)screenHeight - 90.0f };
                    DrawLineEx(cannonPos, mouse, 2.0f, Fade(RED, 0.6f));
                    DrawCircleV(cannonPos, 18.0f, DARKGRAY);
                    DrawCircleLines((int)cannonPos.x, (int)cannonPos.y, 18, RED);
                    DrawCircleV(mouse, 6.0f, Fade(RED, 0.8f));
                    DrawCircleLines((int)mouse.x, (int)mouse.y, 10, WHITE);
                }

                for (const auto& ve : entities) {
                    float x, y, rot;
                    Velox_GetPosition(world, ve.id, &x, &y, &rot);
                    
                    Color drawColor = ve.color;
                    if (Velox_IsSleeping(world, ve.id)) {
                        drawColor = DARKGRAY;
                    }
                    
                    if (ve.type == 0) { // Circle (Ball)
                        DrawCircleV({x, y}, ve.radius, drawColor);
                        DrawCircleV({x - ve.radius*0.25f, y - ve.radius*0.25f}, ve.radius*0.35f, Fade(WHITE, 0.25f));
                        DrawLineEx({x, y}, {x + cosf(rot)*ve.radius, y + sinf(rot)*ve.radius}, 2.0f, Fade(BLACK, 0.5f));
                    } else if (ve.type == 1) { // Box
                        Rectangle rect = { x, y, ve.width, ve.height };
                        Vector2 origin = { ve.width / 2.0f, ve.height / 2.0f };
                        DrawRectanglePro(rect, origin, rot * RAD2DEG, drawColor);
                    } else if (ve.type == 2) { // Force Field (Visual only)
                        DrawCircleLines((int)x, (int)y, ve.radius, Fade(ve.color, 0.5f));
                        DrawCircle((int)x, (int)y, ve.radius * 0.1f, Fade(ve.color, 0.7f));
                        if (ve.label) {
                            DrawText(ve.label, (int)x - 20, (int)y - 5, 10, WHITE);
                        }
                    }
                }

                // --- Draw Soft Bodies (Render deform meshes) ---
                for (const auto& sbv : g_softBodyVisuals) {
                    int nodeCount = sbv.nodes.size();
                    if (nodeCount == 0) continue;

                    std::vector<Vector2> worldPts(nodeCount);
                    for (int i = 0; i < nodeCount; ++i) {
                        float nx, ny, nr;
                        Velox_GetPosition(world, sbv.nodes[i], &nx, &ny, &nr);
                        worldPts[i] = {nx, ny};
                    }

                    for (int i = 0; i < nodeCount; ++i) {
                        Vector2 p1 = worldPts[i];
                        Vector2 p2 = worldPts[(i + 1) % nodeCount];
                        DrawLineEx(p1, p2, 3.0f, sbv.color);
                        DrawCircleV(p1, 4.0f, WHITE);
                    }

                    Vector2 center = {0, 0};
                    for (const auto& pt : worldPts) {
                        center.x += pt.x;
                        center.y += pt.y;
                    }
                    center.x /= (float)nodeCount;
                    center.y /= (float)nodeCount;

                    for (int i = 0; i < nodeCount; ++i) {
                        Vector2 p1 = worldPts[i];
                        Vector2 p2 = worldPts[(i + 1) % nodeCount];
                        DrawTriangle(center, p1, p2, Fade(sbv.color, 0.25f));
                    }
                }
            }

            // --- Render UI / Diagnostics Box ---
            int widgetX = screenWidth - 350;
            int widgetY = 15;
            int widgetW = 335;
            int widgetH = 215;

            DrawRectangle(widgetX, widgetY, widgetW, widgetH, Fade(BLACK, 0.88f));
            DrawRectangleLines(widgetX, widgetY, widgetW, widgetH, Fade(WHITE, 0.25f));
            
            int entityCount = is3D ? (int)g_entities3D.size() : (int)entities.size();
            DrawText("Velox Physics Engine (XPBD)", widgetX + 10, widgetY + 10, 15, GREEN); 
            DrawText(TextFormat("Step: %.1f us | Sim FPS: %d", g_stepTimeUs, (int)(1000000.0 / (g_stepTimeUs > 1.0 ? g_stepTimeUs : 1.0))), widgetX + 10, widgetY + 30, 10, WHITE);
            DrawText(TextFormat("Entities: %d | Render: %d FPS", entityCount, GetFPS()), widgetX + 10, widgetY + 44, 10, SKYBLUE);
            
            // Dynamic Instructions
            if (!is3D) {
                if (currentScene2D == SceneType2D::BouncingBalls) {
                    DrawText("Sim: Bouncing Balls", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Controls:", widgetX + 10, widgetY + 80, 10, GRAY);
                    DrawText("- Left/Right: Rotate Frame", widgetX + 10, widgetY + 95, 10, GRAY);
                    DrawText("- Space: Pause", widgetX + 10, widgetY + 110, 10, GRAY);
                } else if (currentScene2D == SceneType2D::ForceFieldDemo) {
                    DrawText("Sim: Force Field Demo", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Controls:", widgetX + 10, widgetY + 80, 10, GRAY);
                    DrawText("- Click: Spawn Ball (auto destroys 10s)", widgetX + 10, widgetY + 95, 10, GRAY);
                    DrawText("- Space: Pause", widgetX + 10, widgetY + 110, 10, GRAY);
                    DrawText("Force Fields:", widgetX + 10, widgetY + 128, 10, GRAY);
                    DrawText("Blue: Inward | Red: Outward", widgetX + 10, widgetY + 142, 9, Fade(WHITE, 0.8f));
                    DrawText("Green: Clockwise | Yellow: AntiCW", widgetX + 10, widgetY + 156, 9, Fade(WHITE, 0.8f));
                } else if (currentScene2D == SceneType2D::OscillationDemo) {
                    DrawText("Sim: Oscillation Demo", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Controls: Space (Pause)", widgetX + 10, widgetY + 80, 10, GRAY);
                    DrawText("Red: Horizontal | Green: Vertical | Blue: Diag", widgetX + 10, widgetY + 100, 9, Fade(WHITE, 0.8f));
                } else if (currentScene2D == SceneType2D::ProjectileDemo) {
                    DrawText("Sim: Cannon Projectile Demo", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Controls:", widgetX + 10, widgetY + 80, 10, GRAY);
                    DrawText("- Click: Fire Heavy Cannonball", widgetX + 10, widgetY + 95, 10, GRAY);
                    DrawText("- Space: Pause", widgetX + 10, widgetY + 110, 10, GRAY);
                    DrawText("Aim with mouse red crosshair!", widgetX + 10, widgetY + 130, 10, RED);
                } else if (currentScene2D == SceneType2D::GravityDemo) {
                    DrawText("Sim: Gravity Direction Demo", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Controls:", widgetX + 10, widgetY + 80, 10, GRAY);
                    DrawText("- A/D: Rotate Vector | W/S: Up/Down", widgetX + 10, widgetY + 95, 10, GRAY);
                    DrawText("- Space: Pause", widgetX + 10, widgetY + 110, 10, GRAY);
                } else if (currentScene2D == SceneType2D::JointDemo) {
                    DrawText("Sim: Distance Joint Demo", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features:", widgetX + 10, widgetY + 80, 10, GRAY);
                    DrawText("- Pendulum, Double Pendulum, Newton Cradle", widgetX + 10, widgetY + 95, 10, GRAY);
                    DrawText("- Drag nodes with mouse!", widgetX + 10, widgetY + 110, 10, GREEN);
                } else if (currentScene2D == SceneType2D::SandboxDemo) {
                    DrawText("Sim: Convex Polygons & Motors", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: Triangle, Pentagon SAT, Carousel", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Drag dynamic shapes with mouse", widgetX + 10, widgetY + 100, 9, GREEN);
                } else if (currentScene2D == SceneType2D::ChainDemo) {
                    DrawText("Sim: Chain Shapes Showcase", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: Sinusoidal wavy floor, SAT segments", widgetX + 10, widgetY + 80, 9, GRAY);
                } else if (currentScene2D == SceneType2D::RaycastDemo) {
                    DrawText("Sim: Raycast Queries Showcase", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: Move mouse to cast laser", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Green line: Hit surface normal", widgetX + 10, widgetY + 95, 9, GREEN);
                } else if (currentScene2D == SceneType2D::RevolutePrismaticDemo) {
                    DrawText("Sim: Revolute & Prismatic Joints", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: Motors, Gears & Pulleys", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Drag interactive parts with mouse", widgetX + 10, widgetY + 100, 9, GREEN);
                } else if (currentScene2D == SceneType2D::CCDShowcase) {
                    DrawText("Sim: CCD vs Tunneling", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: 3500px/s bullet vs thin wall", widgetX + 10, widgetY + 80, 9, GRAY);
                } else if (currentScene2D == SceneType2D::SleepingShowcase) {
                    DrawText("Sim: Sleeping & Activation", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Dark Gray: Sleeping | Gold: Active", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Drag to wake up stacks", widgetX + 10, widgetY + 100, 9, GREEN);
                } else if (currentScene2D == SceneType2D::SoftBodySandbox) {
                    DrawText("Sim: Soft Body Sandbox", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Blue: Area Blob | Green: Elastic Star", widgetX + 10, widgetY + 80, 9, GRAY);
                } else if (currentScene2D == SceneType2D::SoftBodyFunnel) {
                    DrawText("Sim: Squeeze & Funnel Demo", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: Soft shapes squeeze through gap", widgetX + 10, widgetY + 80, 9, GRAY);
                } else if (currentScene2D == SceneType2D::SoftBodyStacking) {
                    DrawText("Sim: Cushion Stacking Showcase", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Magenta: Squishy soft mattress", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Drag boxes onto cushion", widgetX + 10, widgetY + 100, 9, GREEN);
                } else if (currentScene2D == SceneType2D::BuoyancyWaterTank) {
                    DrawText("Sim: Buoyancy Water Tank", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Click in water to spawn buoyancy ball", widgetX + 10, widgetY + 80, 9, ORANGE);
                } else if (currentScene2D == SceneType2D::ChaosDestruction) {
                    DrawText("Sim: 1,000-Body Chaos Sandbox", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("- Drag wrecking ball to smash stack!", widgetX + 10, widgetY + 80, 9, RED);
                } else if (currentScene2D == SceneType2D::RagdollNetwork) {
                    DrawText("Sim: Articulated Ragdoll Network", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: Humanoid skeleton ragdolls", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Drag limbs with mouse", widgetX + 10, widgetY + 100, 9, GREEN);
                }
            } else {
                if (currentScene3D == SceneType3D::Pyramid3D) {
                    DrawText("Sim: 3D Cube Pyramid (1,000 Cubes)", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: 3D XPBD 4-pt contact manifolds", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Click: Shoot Cannonball Projectile!", widgetX + 10, widgetY + 95, 9, RED);
                    DrawText("- Flycam: Right-click + WASD/QE (Shift=Boost)", widgetX + 10, widgetY + 110, 9, SKYBLUE);
                    DrawText("- Orbit: Middle-click drag | Wheel: Zoom", widgetX + 10, widgetY + 125, 9, SKYBLUE);
                } else if (currentScene3D == SceneType3D::Spheres3D) {
                    DrawText("Sim: 3D Spheres & Chaos Swarm", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: 120 elastic spheres + Dynamic BVH", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Click: Shoot high-speed sphere", widgetX + 10, widgetY + 95, 9, RED);
                    DrawText("- Flycam: Right-click + WASD/QE", widgetX + 10, widgetY + 110, 9, SKYBLUE);
                } else if (currentScene3D == SceneType3D::Ragdoll3D) {
                    DrawText("Sim: 3D Articulated Ragdolls & Chains", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: 3D Ball-and-Socket Skeleton", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Click: Shoot ragdoll tumbling", widgetX + 10, widgetY + 95, 9, RED);
                    DrawText("- Flycam: Right-click + WASD/QE", widgetX + 10, widgetY + 110, 9, SKYBLUE);
                } else if (currentScene3D == SceneType3D::Raycast3D) {
                    DrawText("Sim: 3D Interactive Laser Raycast", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: Camera mouse laser + 3D normal", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Aim: Hover over shapes | Click: Shoot", widgetX + 10, widgetY + 95, 9, RED);
                    DrawText("- Flycam: Right-click + WASD/QE", widgetX + 10, widgetY + 110, 9, SKYBLUE);
                } else if (currentScene3D == SceneType3D::ChaosDestruction3D) {
                    DrawText("Sim: 3D Chaos & Wrecking Ball Destruction", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: 224-Cube Tower + Pendulum Ball", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Click: Shoot cannonballs at tower!", widgetX + 10, widgetY + 95, 9, RED);
                    DrawText("- Flycam: Right-click + WASD/QE", widgetX + 10, widgetY + 110, 9, SKYBLUE);
                } else if (currentScene3D == SceneType3D::Dominos3D) {
                    DrawText("Sim: 3D Domino Cascade Reaction", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: 50 Dominoes on S-Curve Track", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Click: Shoot cannonballs at dominoes", widgetX + 10, widgetY + 95, 9, RED);
                    DrawText("- Flycam: Right-click + WASD/QE", widgetX + 10, widgetY + 110, 9, SKYBLUE);
                } else if (currentScene3D == SceneType3D::SoftBody3D) {
                    DrawText("Sim: 3D Soft Body Mesh & Jelly Cubes", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: 3D XPBD Elastic Lattice Deform", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Click: Shoot jelly cubes to deform!", widgetX + 10, widgetY + 95, 9, RED);
                    DrawText("- Flycam: Right-click + WASD/QE", widgetX + 10, widgetY + 110, 9, SKYBLUE);
                } else if (currentScene3D == SceneType3D::Buoyancy3D) {
                    DrawText("Sim: 3D Buoyancy Fluid Water Tank", widgetX + 10, widgetY + 62, 10, YELLOW);
                    DrawText("Features: Floating boats & submerged spheres", widgetX + 10, widgetY + 80, 9, GRAY);
                    DrawText("- Click: Drop new buoyant spheres into pool", widgetX + 10, widgetY + 95, 9, ORANGE);
                    DrawText("- Flycam: Right-click + WASD/QE", widgetX + 10, widgetY + 110, 9, SKYBLUE);
                }
            }

            // --- 2D / 3D Mode Toggle Buttons ---
            int toggleY = widgetY + widgetH + 8;
            int toggleW = (widgetW - 6) / 2;
            int toggleH = 26;
            
            Rectangle tab2D = { (float)widgetX, (float)toggleY, (float)toggleW, (float)toggleH };
            Rectangle tab3D = { (float)(widgetX + toggleW + 6), (float)toggleY, (float)toggleW, (float)toggleH };
            
            Vector2 mouse = GetMousePosition();
            bool hoverTab2D = CheckCollisionPointRec(mouse, tab2D);
            bool hoverTab3D = CheckCollisionPointRec(mouse, tab3D);

            DrawRectangleRec(tab2D, (currentMode == EngineMode::Mode2D) ? Fade(GREEN, 0.45f) : (hoverTab2D ? Fade(WHITE, 0.15f) : Fade(BLACK, 0.7f)));
            DrawRectangleLinesEx(tab2D, 1.0f, (currentMode == EngineMode::Mode2D) ? GREEN : Fade(WHITE, 0.3f));
            DrawText("2D Physics (18)", (int)tab2D.x + 24, (int)tab2D.y + 7, 10, (currentMode == EngineMode::Mode2D) ? WHITE : GRAY);

            DrawRectangleRec(tab3D, (currentMode == EngineMode::Mode3D) ? Fade(SKYBLUE, 0.45f) : (hoverTab3D ? Fade(WHITE, 0.15f) : Fade(BLACK, 0.7f)));
            DrawRectangleLinesEx(tab3D, 1.0f, (currentMode == EngineMode::Mode3D) ? SKYBLUE : Fade(WHITE, 0.3f));
            DrawText("3D Physics (8)", (int)tab3D.x + 26, (int)tab3D.y + 7, 10, (currentMode == EngineMode::Mode3D) ? WHITE : GRAY);

            if (hoverTab2D && IsMouseButtonPressed(MOUSE_LEFT_BUTTON) && currentMode != EngineMode::Mode2D) {
                currentMode = EngineMode::Mode2D;
                sceneChanged = true;
                isDropdownOpen = false;
            }
            if (hoverTab3D && IsMouseButtonPressed(MOUSE_LEFT_BUTTON) && currentMode != EngineMode::Mode3D) {
                currentMode = EngineMode::Mode3D;
                sceneChanged = true;
                isDropdownOpen = false;
            }
            
            // --- Dedicated Scene Selector Combo Box ---
            int comboX = widgetX;
            int comboY = toggleY + toggleH + 8;
            int comboW = widgetW;
            int comboH = 30;
            
            Rectangle comboRect = { (float)comboX, (float)comboY, (float)comboW, (float)comboH };
            bool hoverCombo = CheckCollisionPointRec(mouse, comboRect);

            DrawRectangleRec(comboRect, hoverCombo ? Fade(WHITE, 0.25f) : Fade(WHITE, 0.15f));
            DrawRectangleLinesEx(comboRect, 1.0f, (currentMode == EngineMode::Mode2D) ? GREEN : SKYBLUE);
            
            const char* curName = (currentMode == EngineMode::Mode2D) ? sceneNames2D[selectedItem2D] : sceneNames3D[selectedItem3D];
            DrawText(curName, comboX + 10, comboY + 8, 10, WHITE);
            DrawText(isDropdownOpen ? "^" : "v", comboX + comboW - 20, comboY + 8, 10, YELLOW);
            
            if (hoverCombo && IsMouseButtonPressed(MOUSE_LEFT_BUTTON)) {
                isDropdownOpen = !isDropdownOpen;
            }

            // --- Dropdown Menu Rendering ---
            if (isDropdownOpen) {
                int sceneCount = (currentMode == EngineMode::Mode2D) ? (int)(sizeof(sceneNames2D) / sizeof(sceneNames2D[0])) : (int)(sizeof(sceneNames3D) / sizeof(sceneNames3D[0]));
                const char** curNames = (currentMode == EngineMode::Mode2D) ? sceneNames2D : sceneNames3D;
                const char** curHotkeys = (currentMode == EngineMode::Mode2D) ? hotkeys2D : hotkeys3D;
                int selItem = (currentMode == EngineMode::Mode2D) ? selectedItem2D : selectedItem3D;

                int menuW = (currentMode == EngineMode::Mode2D) ? 480 : 335;
                int menuX = screenWidth - menuW - 15;
                int itemH = 25;
                int cols = (currentMode == EngineMode::Mode2D) ? 2 : 1;
                int rows = (sceneCount + cols - 1) / cols;
                int colW = menuW / cols;
                int menuH = rows * itemH + 8;

                Rectangle menuRect = { (float)menuX, (float)(comboY + comboH + 2), (float)menuW, (float)menuH };
                DrawRectangleRec(menuRect, Fade(BLACK, 0.95f));
                DrawRectangleLinesEx(menuRect, 1.0f, (currentMode == EngineMode::Mode2D) ? GREEN : SKYBLUE);

                for (int i = 0; i < sceneCount; ++i) {
                    int col = i / rows;
                    int row = i % rows;
                    int itemX = menuX + col * colW + 3;
                    int itemY = comboY + comboH + 5 + (row * itemH);

                    Rectangle itemRect = { (float)itemX, (float)itemY, (float)(colW - 6), (float)(itemH - 2) };
                    bool hoverItem = CheckCollisionPointRec(mouse, itemRect);

                    if (hoverItem) {
                        DrawRectangleRec(itemRect, Fade(SKYBLUE, 0.35f));
                    }
                    if (selItem == i) {
                        DrawRectangleRec(itemRect, Fade(GREEN, 0.4f));
                    }

                    DrawText(TextFormat("[%s]", curHotkeys[i]), itemX + 6, itemY + 6, 9, YELLOW);
                    DrawText(curNames[i], itemX + 30, itemY + 6, 9, WHITE);

                    if (hoverItem && IsMouseButtonPressed(MOUSE_LEFT_BUTTON)) {
                        if (currentMode == EngineMode::Mode2D) {
                            selectedItem2D = i;
                            currentScene2D = (SceneType2D)i;
                        } else {
                            selectedItem3D = i;
                            currentScene3D = (SceneType3D)i;
                        }
                        sceneChanged = true;
                        isDropdownOpen = false;
                    }
                }

                // Dismiss dropdown on outside click
                if (IsMouseButtonPressed(MOUSE_LEFT_BUTTON) && !hoverCombo && !CheckCollisionPointRec(mouse, menuRect)) {
                    isDropdownOpen = false;
                }
            }

        EndDrawing();
    }

    // De-Initialization
    if (world) Velox_DestroyWorld(world);
    if (g_world3D) Velox3D_DestroyWorld(g_world3D);
    CloseWindow();

    return 0;
}
