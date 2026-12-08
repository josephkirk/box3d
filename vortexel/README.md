<!--
SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
SPDX-License-Identifier: MIT
-->

# Box3D Vortexel

Box3D Vortexel is a modular C17 architecture for volumetric VFX and secondary simulation, integrated into Box3D by Erin Catto. It is inspired by the VORTEXEL layer of the Capcom RE Engine and is a CPU-first reimplementation of the published ideas, with flat, GPU-friendly buffers and fixed-size records.

All Vortexel work is authored by **Nguyen Phi Hung**.

| Module | Role |
|---|---|
| Geometry | Short-range signed distance field (SDF), 25 cm High-Res Occlusion, and dynamic colliders around a focus point |
| Turbulence | Grid wind simulation, analytic wind emitters, indoor volumes, and a fallback wind model |
| Thermal Conductor | Time-based ignition and fire spread over a graph of spherical nodes |
| Tiny Physics | Lightweight debris and leaf particles that collide with Geometry and react to wind |
| Box3D Bridge | Extracts triangles and colliders from a Box3D world and applies wind to dynamic shapes |
| `b3vSystem` | One facade that creates and steps every module |

Design intent: visual plausibility over physical precision, no baking step, one-way module dependencies, and a default memory footprint below 100 MiB. The full specification is in [DESIGN_SPEC.md](DESIGN_SPEC.md), and the architecture guide is in [docs/VORTEXEL_ARCHITECTURE.md](docs/VORTEXEL_ARCHITECTURE.md).

## Upstream Merge Isolation

Every Vortexel file lives under `vortexel/`. The only change outside that directory is this 4-line opt-in block, appended at the end of the root `CMakeLists.txt`:

```cmake
option(BOX3D_VORTEXEL "Build the Vortexel volumetric VFX module" OFF)
if(BOX3D_VORTEXEL)
	add_subdirectory(vortexel)
endif()
```

With `-DBOX3D_VORTEXEL=OFF` (the default), no Vortexel code is configured or built. Because no other upstream file is modified, upstream merges stay free of conflicts apart from the unlikely case of an upstream edit at the very end of the root `CMakeLists.txt`.

## Build and Test

Vortexel requires CMake 3.22 or newer and a C17 compiler. The interactive samples are C++ and join the Box3D samples application.

### CMake Options

| Option | Default | Effect |
|---|---|---|
| `BOX3D_VORTEXEL` | `OFF` | Builds the `box3d_vortexel` library (alias `box3d::vortexel`) |
| `BOX3D_VORTEXEL_TESTS` | `ON` | Builds `vortexel_test`; skipped for shared library builds (`BUILD_SHARED_LIBS`) |
| `BOX3D_VORTEXEL_SAMPLES` | `ON` | Adds the Vortexel samples when the `samples` target exists |
| `BOX3D_DOUBLE_PRECISION` | `OFF` | Box3D large-world mode; the definition propagates to Vortexel through the `box3d` target |
| `BOX3D_COMPILE_WARNING_AS_ERROR` | `OFF` | Treats warnings as errors, including in `box3d_vortexel` and `vortexel_test` |

### Targets

| Target | Contents |
|---|---|
| `box3d_vortexel` | The Vortexel library |
| `vortexel_test` | The Vortexel test executable |
| `samples` | The Box3D samples application, including the five Vortexel samples |
| `test` | The upstream Box3D test executable |

### Commands

```sh
# Configure from the repository root
cmake -S . -B build -DBOX3D_VORTEXEL=ON -DBOX3D_COMPILE_WARNING_AS_ERROR=ON

# Build
cmake --build build --config Release --target box3d_vortexel vortexel_test samples test

# Run the Vortexel tests (multi-configuration generators such as Visual Studio)
build/bin/Release/vortexel_test
```

The location of the executables depends on the CMake generator. For a large-world build, configure a separate directory:

```sh
cmake -S . -B build-double -DBOX3D_VORTEXEL=ON -DBOX3D_DOUBLE_PRECISION=ON -DBOX3D_COMPILE_WARNING_AS_ERROR=ON
cmake --build build-double --config Release --target vortexel_test
```

## Click-to-Go Quickstart

`b3vSystem_CreateForWorld` builds every module with default settings and reads geometry directly from an existing Box3D world. The world must use a length unit of 1 meter.

```c
#include "box3d/box3d.h"
#include "box3d_vortexel/vortexel.h"

b3vSystem* vortexel = b3vSystem_CreateForWorld( worldId, b3Pos_zero ); // returns NULL on failure

b3vDebugDraw draw = b3vDefaultDebugDraw();
draw.drawSegmentFcn = MyDrawSegment; // supplied by the application
draw.drawPointFcn = MyDrawPoint;     // supplied by the application
draw.flags = B3V_DRAW_GEOMETRY_BLOCKS | B3V_DRAW_COLLIDERS;

while ( running )
{
	b3World_Step( worldId, timeStep, 4 );

	b3Pos focus = cameraPosition; // usually the camera or the player
	b3vSystem_Step( vortexel, focus, timeStep );

	draw.cullCenter = focus;
	b3vSystem_Draw( vortexel, &draw );
}

b3vSystem_Destroy( vortexel );
```

Notes:

- Call `b3vSystem_Step` once per frame after `b3World_Step`, from a thread that does not race the world step. Pass the frame time: wind, fire and debris run in fixed steps (`b3vSystemDef::fixedTimeStep`, default 1/60 s, at most `maxSubSteps` = 8 per call), so they behave the same at any frame rate.
- The geometry window builds over many frames. With default budgets a sparse full window takes about 132 frames.
- After any change to static geometry (creating or destroying static shapes or bodies, moving static bodies, or editing mesh, height-field, hull, or compound data in place), call `b3vBridge_NotifyStaticChanged( b3vSystem_GetBridge( vortexel ) )`. This protects a region that is being gathered across frames. To rebuild blocks that were already committed, also call `b3vGeometry_RequestBuild` for the affected bounds.
- Wind does not push rigid bodies unless `b3vSystemDef::applyWindToBodies` is `true`.
- World-space convenience queries: `b3vSystem_SampleWind`, `b3vSystem_SampleDistance`, and `b3vSystem_Raycast`.

### Selecting Modules

Set `b3vSystemDef::moduleFlags` to any combination of `b3v_moduleGeometry`, `b3v_moduleTurbulence`, `b3v_moduleThermal`, and `b3v_modulePhysics` (default `b3v_moduleAll`). A missing dependency degrades cleanly, and the accessor of a disabled module returns `NULL`.

```c
b3vSystemDef def = b3vDefaultSystemDef();
def.worldId = worldId;
def.moduleFlags = b3v_moduleGeometry | b3v_moduleTurbulence;
def.turbulence.globalWind = (b3Vec3){ 5.0f, 0.0f, 0.0f };
def.applyWindToBodies = true;

b3vSystem* vortexel = b3vSystem_Create( &def );
```

Each module can also be used directly through its own header (`b3vGeometry_Create`, `b3vTurbulence_Create`, `b3vThermal_Create`, `b3vPhysics_Create`). Without a world, leave `worldId` null and optionally supply `b3vGeometryDef::triangleProvider`.

## Module and File Map

### Headers (`vortexel/include/box3d_vortexel/`)

| Header | Contents |
|---|---|
| `vortexel.h` | Umbrella header and the `b3vSystem` facade |
| `vortexel_base.h` | Export macros, allocator hooks, task system, hashing, random numbers, math and anchor helpers |
| `vortexel_types.h` | Shared records, module flags, memory limits, emitter and collider records, debug draw adapter, statistics |
| `vortexel_geometry.h` | Geometry module API |
| `vortexel_turbulence.h` | Turbulence module API |
| `vortexel_thermal.h` | Thermal Conductor API |
| `vortexel_physics.h` | Tiny Physics API |
| `vortexel_box3d_bridge.h` | Box3D Bridge API |

### Sources (`vortexel/src/`)

| Source | Contents |
|---|---|
| `vortexel_internal.h`, `vortexel_internal.c` | Allocation tracking, logging, parallel loops, bit sets, sorting, spatial hash, noise, closest-point math |
| `vortexel_geometry.c` | Geometry lifetime, window scrolling, queues, queries, colliders, debug draw |
| `vortexel_geometry_raster.c` | Triangle subdivision, SDF and occlusion rasterization, halo copy |
| `vortexel_turbulence.c` | Wind grid lifetime, masks, solver, sampling, debug draw |
| `vortexel_wind_emitter.c` | Analytic emitter evaluation and emitter registry |
| `vortexel_thermal.c` | Thermal nodes, links, heat sources, state machine, events |
| `vortexel_physics.c` | Particle lifetime, stepping, contacts, resting and wake-up |
| `vortexel_physics_shapes.c` | Particle shape builders and vertex welding |
| `vortexel_box3d_bridge.c` | Triangle extraction, collider gathering, wind application |
| `vortexel_system.c` | `b3vSystem` facade and system memory budget |

### Tests (`vortexel/test/`)

| File | Contents |
|---|---|
| `vortexel_test_main.c` | Test runner and `DefaultMemoryBudgetTest` |
| `vortexel_test_macros.h` | Test macros |
| `vortexel_test_helpers.h`, `vortexel_test_helpers.c` | Shared triangle providers and serial or shuffled task systems |
| `test_vortexel_internal.c` | Internal utility suite (`TestVortexelInternal`) |
| `test_vortexel_geometry.c` | `VortexelGeometryTest` |
| `test_vortexel_turbulence.c` | `VortexelTurbulenceTest` |
| `test_vortexel_thermal.c` | `VortexelThermalTest` |
| `test_vortexel_physics.c` | `VortexelPhysicsTest` |
| `test_vortexel_integration.c` | `VortexelIntegrationTest` (`I1` to `I9`, built against real Box3D worlds) |

### Samples (`vortexel/samples/`)

| File | Contents |
|---|---|
| `sample_vortexel.cpp` | The `Geometry SDF`, `Wind Tunnel`, `Grass Fire and Debris`, and `Vortexel Courtyard` samples |
| `sample_vortexel_sky_vessel.cpp` | The `Sky Vessel` aerodynamic sailing and storm-vortex sandbox |
| `sample_vortexel_storm_sailer.cpp` | The `Storm Sailer` route through a 15 km storm to the World Tree |
| `storm_sailer_sim.cpp`, `storm_sailer_sim.h` | The `Storm Sailer` simulation core, with no drawing and no UI, so a headless test can run it |
| `storm_sailer_air.cpp`, `storm_sailer_air.h` | The `Storm Sailer` local air: real-scale islands and masts, tower wind volumes, and a Vortexel CFD window that moves with the vessel |
| `CMakeLists.txt` | Adds the sample sources to the upstream `samples` target without editing `samples/` |

## Memory Footprint

These are the live allocation sizes of the default definitions. `b3vCompute*Memory` returns exactly the number of bytes that the matching create call allocates (`1 MiB = 1,048,576 B`).

| Component | MiB | Bytes | Limit |
|---|---|---|---|
| Geometry | 38.38 MiB | 40,247,488 B | 65 MiB |
| Turbulence | 10.83 MiB | 11,356,064 B | 15 MiB |
| Thermal | 4.54 MiB | 4,760,000 B | 5 MiB |
| Physics | 1.41 MiB | 1,483,072 B | 10 MiB |
| **Combined core** (four modules) | **55.17 MiB** | **57,846,624 B** | below 100 MiB |
| **Click-to-Go system** (four modules, bridge, system scratch) | **55.31 MiB** | **57,995,808 B** | below 100 MiB |

The Click-to-Go system adds 149,184 B for the facade object, the bridge, and the collider scratch. With `BOX3D_DOUBLE_PRECISION=ON`, some objects are slightly larger: Geometry is 40,247,520 B, Turbulence is 11,356,096 B, the combined core is 57,846,688 B, and the Click-to-Go system is 57,995,936 B.

Where most of the memory goes:

| Module | Dominant allocations |
|---|---|
| Geometry | SDF pool and occlusion pool, 16,777,216 B each (32,768 blocks of 512 B) |
| Turbulence | 64 x 32 x 64 cells with staggered face velocities, scratch faces, and per-cell fields |
| Thermal | 32,768 nodes of 64 B plus up to 12 links per node |
| Physics | 10,000 particles of 64 B plus per-particle solver buffers |

`b3vSystem_Create` checks every module against `b3vMemoryLimits` (the total must stay strictly below 100 MiB) before it allocates anything. `b3vComputeSystemMemory` reports the budget of a definition in advance, and `b3vGetByteCount` reports the bytes currently allocated by Vortexel.

## Wind Over the Whole World

The turbulence grid simulates the air near the focus only. Everywhere else the wind is the atmosphere plus the emitters, blended at the edge of the grid so that no seam shows. One query (`b3vTurbulence_SampleWind`) therefore covers the whole world.

The atmosphere is the global wind (`b3vTurbulenceDef::globalWind`), plus an optional gridded atmosphere: a wind field over the world, such as a storm or the weather of a region. Set it with `b3vTurbulence_SetAtmosphereGrid`. It is sampled trilinearly and used everywhere the module uses atmospheric wind: the injection target of each face, the inflow at the domain boundary, and the fallback outside the grid. `b3vTurbulence_SampleAtmosphere` returns it at a point. The module keeps a pointer to the data, and the data must not change during a step. Refresh it at the rate the field changes (the `Storm Sailer` sample does so once a second, in under 1 ms).

```c
b3vAtmosphereGrid field = { velocities, countX, countY, countZ, originOfCellZero, cellSize };
b3vTurbulence_SetAtmosphereGrid( b3vSystem_GetTurbulence( vortexel ), &field );
```

## Wind and Physics Coherence

`b3vTurbulence_SampleWind` applies fluid-filtered trilinear sampling across non-solid grid corners. Solid surface and collider cells probe open neighboring air (`+Y` on ground floors, then horizontal open neighbors for stationary colliders) while returning zero wind inside `IndoorVolume` regions and leeward shelter, so resting leaves, thermal grass nodes, and low dynamic Box3D crates respond naturally to wind without dead-air floor artifacts. In Tiny Physics, resting light debris wakes up when `windResponse / scale * |relativeWind| > friction * |gravity|` (while heavy rocks remain settled), and airborne `B3V_SHAPE_THIN` leaves receive descent-opposing glide lift and airflow flutter torque.

## Interactive Samples

Build the `samples` target with `BOX3D_VORTEXEL=ON`, run the Box3D samples application, and open the **Vortexel** category. Each sample steps a `b3vSystem` focused on the camera pivot, runs with an 8-worker hybrid spin-then-sleep thread pool (`VortexelTaskPool`), renders shaded 3D geometry, particles, rain streaks, glowing HDR embers, flickering flame tongues tilted along wind vectors, and batched speed-colored wind slices from the public buffer views, draws a 3D cursor tool ring with live probe telemetry, and reports live `b3vSystemStats` alongside an inline `Frametime` sparkline, per-stage table (`Turbulence`, `Physics`, `Thermal`, `Geometry`, `Bridge`, `Cloth/Smoke`, `Render`), and a multi-series `Vortexel Frame Time` `ImPlot` tab in the bottom Metrics drawer (`M`).

### Geometry SDF

A wave height field, static hull buildings, a thin `0.1 m` pavilion roof (`kThinCategory`), a torus mesh, and a continuous rain/spark cascade onto the roof.

| Control | Action |
|---|---|
| Click tool selector | Switch left-click between `Raycast Probe`, `Manual Build Brush`, and `Debris Burst` |
| `Thin-Roof Collider (Hole Prevention)` | Toggle `kThinCategory` collider protection to observe raindrops bouncing on the `0.1 m` roof versus leaking through the `0.5 m` SDF grid |
| `Blocks`, `SDF surface points`, `Colliders`, `Build queue` | Debug draw toggles |
| `Occlusion slice`, `Slice height`, `Draw radius` | Occlusion slice inspection and culling radius |
| `Manual build`, `Build half extent`, `Build Around Cursor`, `Clear` | Switch between automatic and manual building or free all blocks |

### Wind Tunnel

Cliff canyon walls, a hollow house enclosing an `IndoorVolume`, a rotating kinematic paddle that occludes wind, 18 lightweight dynamic Box3D rigid bodies in both open lanes and inside the house, two sample-only Verlet cloth banners (channel flag and indoor banner), and continuous leaf/mote tracers flowing through the tunnel.

| Control | Action |
|---|---|
| Click tool selector | Switch left-click between `Wind Blast`, `Place Fan`, `Place Vortex`, and `Spawn Crate + Leaves` |
| `Wind direction`, `Wind speed` | Global wind sliders |
| `Simulation (off = fallback)` | Switch between the grid fluid solver and the analytic fallback |
| `Cone Fan`, `Cylinder Vortex`, `Box Calm Zone`, `None` | Emitter presets |
| `Wind arrows on slice`, `Pressure (red +, green -)`, `Injection mask`, `Slice height` | Slice visualizations |
| `Emitters`, `Indoor volumes`, `Colliders`, `Draw radius` | Debug draw toggles and culling radius |
| `Cloth banners` | Toggle sample-only Verlet cloth banners driven by `b3vTurbulence_SampleWindBatch` and Geometry colliders |

### Grass Fire and Debris

A hilly height field covered by 19,600 grass nodes at `0.8 m` spacing (pre-ignited at launch), scattered rock hulls, resting autumn leaf drifts, rising glowing HDR fire embers carried downwind, a rising sample-only 3D smoke cloud, pebbles, and a kinematic capsule sword.

| Control | Action |
|---|---|
| Click tool selector | Switch left-click between `Ignite`, `Extinguish (E)`, `Wind Gust Blast`, `Spawn Debris / Leaves`, and `Sweep Sword at Cursor` |
| `E`, `B`, `L`, `S` or matching ImGui buttons | Extinguish around cursor, spawn 500 debris particles, spawn 300 leaves, or sweep the kinematic sword |
| `Thermal Updraft Plumes` | Toggle buoyant thermal wind plumes rising over burning clusters |
| `Regrow grass`, `Clear particles` | Reset thermal nodes or respawn pebbles and starter leaves |
| `Wind speed`, `Wind direction` | Drive downwind fire spread, flame tilt, embers, and leaf scatter |
| `Thermal nodes and flame tilt`, `Thermal links`, `Particles`, `Particle contacts`, `Colliders` | Render toggles plus `Wind arrows on slice` |
| `Smoke fluid` | Toggle sample-only 3D semi-Lagrangian smoke cloud fed by burning thermal nodes and advected by turbulence |

The panel counts thermal events read from `b3vThermal_GetEvents`.

### Vortexel Courtyard

Flagship all-in-one scene created with `b3vSystem_CreateForWorld`, uniting stone windbreak walls, a thin-roofed hut enclosing an `IndoorVolume`, a spreading campfire releasing HDR embers and thermal updrafts, a rising sample-only 3D smoke cloud, a courtyard grass patch, dynamic crates/barrels/planks, leaf drifts, a windmill paddle, sample-only Verlet cloth banners, and rain falling over the thin roof.

| Control | Action |
|---|---|
| Click tool selector | Switch left-click between `Fireball`, `Wind Gust`, `Water Extinguish`, `Drop Crate + Debris`, `Drop Leaves`, and `SDF Raycast` |
| Feature & overlay toggles | Adjust wind speed/direction, toggle `Cloth banners`, `Smoke fluid`, rain, updrafts, simulation, and thin-roof collider, and inspect SDF blocks, flames, particles, wind slices, pressure, Dual-Mask weights, and indoor calm zones |

### Sky Vessel

A storm-vortex flight sandbox uniting a central swirling updraft pillar (`b3v_windCylinder` + vortex global flow), 7 static floating islands (`120 m` to `360 m` radius) with sliding SDF/CFD leeward wind shadows, an articulated 6-sided skiff rigid body with adjustable front/rear ballast Center of Mass (`b3Body_SetMassData`) vs fixed `+0.52 m` aerodynamic neutral point, continuous wing-sail lift (`sin(2 * alpha)`), a telescoping lower-layer shear keel, two-layer wind streaks, CFD wind motes, and 3D aerodynamic force gizmos.

| Control | Action |
|---|---|
| `W` / `S`, `A` / `D` | Pitch elevator (`S` climbs, `W` dives), and roll with rudder yaw toward the same side |
| `E` / `LMB`, `Shift` / `RMB`, `Space` | Deploy wing-sail tension, extend lower shear-keel, or emergency dump |
| `L`, `T`, `G`, `R` | Toggle sail/keel latch, follow/orbit camera, 3D force gizmos, or reset to outer orbit |
| `Ballast and Wind` / `Vortexel and Layers` | Shift front/rear weight (`0..500 kg`), tune outward/swirl wind and wing lift, switch `Vortexel CFD` vs `Analytic Reference`, and inspect CFD slices/SDF blocks |

### Storm Sailer

A sailing vessel crosses a 15 km storm to the World Tree at its centre. The World Tree turns clockwise, 8 inner tornado towers turn counter-clockwise and 16 outer towers turn clockwise. A 2D fluid model on a 128 x 128 staggered grid carries the wind from one tower state to the next. Wild towers shed eddies, and so does the shear where two zones turn against each other (Rayleigh rule). The sea shows where the vessel can climb: open air, skill band, closed air and calm.

The vessel is a box3d rigid body at real scale. A kite sail above and a paravane keel below hang from one point at the centre of mass, and a wing at hull level carries the weight. Each foil force is `0.5 * density * area * coefficient(angle) * speed^2` relative to the air at that foil: the sail lift is perpendicular to the apparent wind, and the keel works in the slower, denser air deep in the mixed layer. A trim tab holds flight level. If the wing lacks lift, the vessel sinks until the angle of the air flow makes up the difference, and past the stall it falls into the Cloud Sea. The view draws the storm at 1:25, so the whole storm fits in the camera range.

The wind runs through Vortexel as a prototype of the wind system in `Designs/Tech/WindSimulation.md`, in three layers:

- World control: the storm model gives the base wind everywhere. Sampled on 132 x 132 cells of 256 m once a second, it is the gridded atmosphere of Vortexel: the injection target inside the window, the inflow at its edges and the wind outside it. One Vortexel query covers the whole 34 km storm.
- Wind volumes: each tornado tower is a Vortexel cylinder emitter with a 10 m/s updraft and a 3 m/s inflow. Its strength follows the speed setting of the tower.
- Local flow: a Vortexel CFD grid of 480 x 192 x 480 m in 8 m cells moves with the vessel. The islands (550 to 700 m across, with hills), the tower masts and the locks are box3d static shapes at real scale in a world of their own, and Vortexel builds a distance field from them. The air rises up the windward cliffs and sinks behind the hills.

The vessel queries the wind at its sail, hull and keel: the storm wind there plus what the local air adds (the Vortexel wind less the storm field). An updraft raises the angle of attack of the wing. A winch shortens the keel line where rock comes within 5 m of the keel. The autopilot queries the same air: its predictions feel the local change and sink with a downdraft, so it steers round the downdraft behind a cliff. Far from all islands, masts and volumes the grid sleeps, and the queries give the storm wind and the volumes alone. While the grid runs, time goes no faster than x4.

`Watch` plays the whole route with an autopilot that tries 12 headings ahead and takes the best: two key fragments, the outer towers off, a middle island, the inner keys, a lock through ring 1, and the Tree. `Fly` gives the same storm to the helm.

| Control | Action |
|---|---|
| `A` / `D` or arrows | Turn the vessel (at `easy`, turn the course for the autopilot) |
| `W`, `S` | Sail tight or loose, keel out or in (`medium`) |
| `Q` / `E`, `Z` / `X` | Sail sheet angle and keel depth (`hard`) |
| `Space` | Cast off, use the inner keys, or go back to the last dock |
| `V` | Chase view or overview |
| Panel | Mode, time scale, control level, the tower button at an outer island, and the map |
| `Local air (Vortexel)` | Turn the local air on or off, and show a top or side slice of the CFD window: vertical wind in colour, the local change as arrows, rock in brown |

## License

MIT. Copyright 2026 Nguyen Phi Hung.
