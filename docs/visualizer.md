# Velox Visualizer & Demo Suite (2D & 3D)

The visualizer (`VeloxVisualizer.exe`) is powered by **Raylib 5.0** and includes **18 interactive 2D scenes** and **8 interactive 3D scenes** with live telemetry.

It is **opt-in** so core physics builds and CI stay headless without fetching Raylib:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DVELOX_BUILD_VISUALIZER=ON
cmake --build build --config Release --target VeloxVisualizer
```

Pass `-DVELOX_BUILD_VISUALIZER=OFF` (the default) to omit it. On Windows, you can also run `.\scripts\run_visualizer.bat`.

---

## Controls

### Global Controls

| Input | Action |
| :--- | :--- |
| **`Tab` / `M`** (or **2D / 3D** buttons) | Toggle between 2D Physics Mode and 3D Physics Mode |
| **Dropdown Menu** | Select any scene in the active dimension |
| **`Space`** | Pause / Resume simulation |
| **`1`–`9`, `0`, `Q`–`I`** | Switch 2D scenes (indices 0–17) |
| **`1`–`8`** | Switch 3D scenes (indices 0–7) |

### 2D Scene Controls

| Input | Action |
| :--- | :--- |
| **Left-Click & Drag** | Drag and throw dynamic bodies (Distance Joint, Revolute/Prismatic, Polygon Motors, Sleeping, Ragdoll, Soft Body Stacking, Chaos Destruction scenes) |
| **Left-Click** | Spawn a ball in *Force Field Demo*; fire a cannonball in *Projectile Demo*; spawn a buoyancy ball in *Buoyancy & Floating Boats* |
| **`Left` / `Right` Arrows** | Rotate the enclosing frame in *Bouncing Balls* |
| **`A` / `D` or `Left` / `Right`** | Rotate the gravity vector in *Gravity Direction Demo* |
| **`W` / `S` or `Up` / `Down`** | Snap gravity straight up / straight down in *Gravity Direction Demo* *(note: in 2D mode, `W` is also bound as the hotkey for scene `W` — use `Up` arrow to avoid switching scenes)* |

### 3D Scene Controls

| Input | Action |
| :--- | :--- |
| **Right-Click + `W`/`A`/`S`/`D`** | Flycam movement (Unreal/Unity style) |
| **`Q` / `E`** (while holding Right-Click) | Lower / elevate camera |
| **`Shift`** (while holding Right-Click) | 2.5× flycam sprint boost (`10.0` → `25.0` speed) |
| **Middle-Click Drag** | Orbit camera around target |
| **Mouse Wheel** | Zoom camera in / out |
| **Left-Click** | Fire a heavy high-velocity cannonball along the cursor ray (or drop a buoyant sphere in *3D Buoyancy Fluid Water Tank*) |

---

## 2D Scenes (18)

| Hotkey | Scene | Highlights |
| :---: | :--- | :--- |
| `1` | **Bouncing Balls** | Spatial hash collision stress test inside a rotatable frame |
| `2` | **Force Field Demo** | Inward, outward, clockwise, and anti-clockwise radial force fields |
| `3` | **Oscillation Demo** | Horizontal, vertical, and diagonal sine-wave moving platforms |
| `4` | **Projectile Demo** | Heavy cannonball projectiles fired toward the mouse crosshair |
| `5` | **Gravity Direction Demo** | Real-time gravity vector manipulation |
| `6` | **Distance Joint Demo** | Pendulum, double pendulum, and Newton's cradle |
| `7` | **Convex Polygons & Motors Sandbox** | Triangle/pentagon SAT collisions and motorized carousel |
| `8` | **Chain Shapes Showcase** | One-sided sinusoidal polyline terrain |
| `9` | **Raycast Queries Showcase** | Interactive mouse laser raycast with hit normal visualization |
| `0` | **Revolute & Prismatic & Gear & Pulley** | Hinges, sliders, motors, gears, and pulleys |
| `Q` | **CCD vs Tunneling Showcase** | High-speed bullet vs thin static barrier using swept CCD |
| `W` | **Sleeping & Activation Showcase** | Island sleeping deactivation and drag-to-wake stacks |
| `E` | **Soft Body Sandbox Demos** | Area-preserving blob and elastic shape-matched star |
| `R` | **Soft Body Funnel & Squeeze Showcase** | Deformable shapes squeezing through a funnel |
| `T` | **Soft Body Stacking & Loads Showcase** | Rigid boxes stacking onto a deformable soft mattress |
| `Y` | **Buoyancy & Floating Boats Showcase** | Fluid basin buoyancy and floating dynamic bodies |
| `U` | **1,000-Body Chaos & Destruction Sandbox** | Large stacked structure with interactive wrecking ball |
| `I` | **Articulated Ragdoll Network Showcase** | Multi-jointed humanoid ragdolls |

---

## 3D Scenes (8)

| Hotkey | Scene | Highlights |
| :---: | :--- | :--- |
| `1` | **3D Cube Stacking Pyramid (1,000 Cubes)** | 3D XPBD multi-point contact manifolds |
| `2` | **3D Spheres & Chaos Swarm (120 Spheres)** | Elastic spheres with Dynamic 3D BVH broadphase |
| `3` | **3D Articulated Ragdolls & Chains** | 3D ball-and-socket skeleton with obstacle pegs |
| `4` | **3D Interactive Laser Raycast** | Real-time cursor raycast with 3D surface normal |
| `5` | **3D Chaos & Wrecking Ball Destruction** | Cube tower smashed by a pendulum wrecking ball and cannonballs |
| `6` | **3D Domino Cascade Chain Reaction** | Domino cascade along an S-curve track |
| `7` | **3D Soft Body Mesh & Jelly Cubes** | Deformable 3D XPBD elastic lattice and pressure-volume meshes |
| `8` | **3D Buoyancy Fluid Water Tank** | Floating boats and submerged buoyant spheres |

---

## Live HUD Telemetry

The top-right overlay displays real-time simulation metrics alongside scene-specific controls:
- **Step (`us`):** Execution time per physics step in microseconds.
- **Sim FPS:** Uncapped solver throughput estimated from step time.
- **Entities:** Active visual entity count in the current scene.
- **Render FPS:** Raylib display frame rate (capped at 60 FPS).
