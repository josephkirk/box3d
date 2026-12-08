<!--
SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
SPDX-License-Identifier: MIT
-->

# Vortexel Architecture

Author: **Nguyen Phi Hung**

This guide describes how the finished Vortexel implementation works. See [../README.md](../README.md) for build instructions and the quickstart, and [../DESIGN_SPEC.md](../DESIGN_SPEC.md) for the exact algorithms, binary layouts, and test definitions.

## Contents

1. [Overview](#overview)
2. [Short-Range Geometry](#short-range-geometry)
3. [Turbulence](#turbulence)
4. [Thermal Conductor](#thermal-conductor)
5. [Tiny Physics](#tiny-physics)
6. [Box3D Bridge and Large Worlds](#box3d-bridge-and-large-worlds)
7. [Threading and Determinism](#threading-and-determinism)
8. [Verification Summary](#verification-summary)

## Overview

Vortexel is a set of CPU-first C17 modules with flat buffers and fixed-size records. World positions cross the public API as `b3Pos`. Stored simulation data is `float` in an anchor-relative frame.

### Per-Frame Data Flow

`b3vSystem_Step` runs the stages below once per frame, after `b3World_Step`. The arrows show the unidirectional order of the frame.

```mermaid
flowchart LR
    W[Box3D World] --> B[Bridge]
    B --> G[Geometry]
    G --> T[Turbulence]
    T --> H[Thermal Conductor]
    H --> P[Tiny Physics]
    P --> F[Bridge Wind Forces]
    F --> D[Box3D Bodies]
```

Wind forces applied to bodies take effect in the next `b3World_Step`, so the only feedback path runs through the world and is delayed by one frame. Wind application is optional (`applyWindToBodies`, default `false`) and is skipped when the time step is not positive.

### Module Dependencies

The frame order is not the same as the set of data dependencies. Each module reads only from modules below it, through `const` pointers.

```mermaid
flowchart TD
    W[Box3D World] -->|triangles and colliders| B[Bridge]
    B -->|b3vTriangleProviderFcn, b3vDynamicCollider| G[Geometry]
    G -->|occlusion, colliders| T[Turbulence]
    G -->|SDF, colliders| P[Tiny Physics]
    T -->|wind| H[Thermal Conductor]
    T -->|wind| P
    T -->|wind sample callback| F[Bridge Wind Forces]
    F -->|b3Shape_ApplyWind| D[Box3D Bodies]
```

### Decoupling Rules

- There is no cyclic runtime coupling between modules. Lower modules never receive a pointer to a higher module.
- The only cross-module pointers are `b3vTurbulenceDef::geometry`, `b3vThermalDef::turbulence`, `b3vPhysicsDef::geometry`, and `b3vPhysicsDef::turbulence`.
- Every module accepts a `NULL` dependency and degrades cleanly (no occlusion, no wind, or no terrain contact).
- Geometry, Turbulence, Thermal, and Physics include only `box3d/base.h` and `box3d/math_functions.h` from Box3D.
- `vortexel_box3d_bridge.c` is the only Vortexel library source that includes `box3d/box3d.h` and `box3d/collision.h` and calls Box3D world, body, and shape functions. The bridge header and the facade carry public handle and filter types such as `b3WorldId` and `b3QueryFilter`; `vortexel_system.c` only forwards them.
- The bridge never depends on another Vortexel module. Data is exchanged through callbacks and plain records.
- Tests and samples use the public Box3D API to build worlds.

### Facade

`b3vSystem` (`vortexel.h`, `vortexel_system.c`) shares one anchor and one task system with every module, wires the bridge as the triangle provider when a world is given and no other provider is set, and enforces `b3vMemoryLimits`. `b3vSystem_Create` returns `NULL` when a definition is invalid or a limit is exceeded. When a world is given, it also requires `geometry.maxGatherWorkPerFrame >= bridge.shapeScratchCapacity + 64`. When both Geometry and Turbulence are enabled, the wind cell size must be an integer multiple of the voxel size.

`b3vSystem_Step` first gathers colliders around the focus (`colliderGatherRadius`, default 48 m) into Geometry, then steps Geometry, then runs Turbulence, Thermal, and Physics in fixed steps of `fixedTimeStep` (default 1/60 s, frame time accumulated, at most `maxSubSteps` = 8 per call with the backlog dropped), and finally applies wind to bodies within `windBodyRadius` (default 32 m) when enabled. Thermal events cover every fixed step of the call.

## Short-Range Geometry

Sources: `vortexel_geometry.c`, `vortexel_geometry_raster.c`. Header: `vortexel_geometry.h`.

### Focus-Centered Toroidal Window

| Property | Default |
|---|---|
| Window | 224 x 112 x 224 m, centered on the focus |
| Voxel size | 0.5 m (448 x 224 x 448 voxels) |
| Block grid | 64 x 32 x 64 = 131,072 slots |
| Block pool | `blockCapacity` = 32,768 |

Blocks are addressed by absolute lattice coordinates mapped to a toroidal slot, so scrolling frees and queues blocks without copying any SDF data. The window scrolls once the focus block drifts `recenterBlocks` (default 2) from the window center.

### SDF Blocks

- Each block stores 8 x 8 x 8 samples: a 7 x 7 x 7 interior plus a 1-sample halo copied from the `+x`, `+y`, and `+z` neighbors.
- A sample is one byte. Codes span `0..255`: code `0` means unset and decodes to `+2h`; codes `1..255` cover the narrow band of `-2h` to `+2h`, with `128` at the surface (`b3vEncodeSdf`, `b3vDecodeSdf`).
- The field is a hollow narrow band. Solid interiors farther than two voxels from every triangle stay unset and read as outside, which is an intentional simplification.
- Only blocks with a surface sample in their own interior are allocated. Queries next to an unallocated block fall back to a per-corner neighbor lookup, so trilinear sampling stays continuous.
- When the pool is full, new regions are dropped and counted in `blockOverflows`.

### High-Res Occlusion

- Each voxel is split into true 2 x 2 x 2 sub-voxels of 25 cm.
- A block stores 16 x 16 x 16 bits in 64 words of 64 bits (512 B): a 14 x 14 x 14 interior plus halo.
- Bits are tested directly against the triangles during rasterization and are not derived from SDF codes. The result is a surface shell, so two surfaces 0.5 m apart keep a clear corridor between them.
- `b3vGeometry_Raycast` walks the 25 cm sub-voxels with a DDA, limited to `B3V_MAX_RAY_STEPS` (4096) steps.

### Subdivision Rasterizer

Triangles are referenced by the 8-byte `b3vPackedTriRef`: a staging index plus a depth and a quadtree path of 4-way midpoint subdivisions, up to `B3V_MAX_SUBDIV_DEPTH` (12) levels, with a default limit of `maxSubdivDepth` = 6. A reference is subdivided while its clipped sample box holds more than `subdivSampleThreshold` (48) samples. Leaves write the closest signed distance with an alignment tie-break at shared edges.

### Resumable Frame-Spread Queue

Regions (one block each) are queued from the focus outward. Each frame is bounded by:

| Budget | Default | Meaning |
|---|---|---|
| `maxRegionsPerFrame` | 1000 | Regions processed |
| `maxTrianglesPerFrame` | 4000 | Triangles staged |
| `maxGatherWorkPerFrame` | 65536 | Resumable provider work units |
| `maxTrianglesPerRegion` | 65536 | Safety cap; excess triangles are dropped and counted |

The provider receives a 56-byte `b3vTriangleCursor` with `workBudget`, `workSpent`, `sourceRevision`, and `done`. A region that exhausts a budget stays active, keeps its cursor and scratch, and is committed only when complete; until then readers see the previous block. A change of `sourceRevision` restarts the region from the beginning. The one-time broadphase, sort, and fingerprint at region start are atomic, exempt from the work budget, and charged as one unit.

A full default window finishes in about 132 frames when triangles are sparse. `autoBuild = false` selects manual mode, where only `b3vGeometry_RequestBuild` and `b3vGeometry_RequestFullBuild` queue regions.

### Dynamic Colliders

Spheres, capsules, and boxes are stored as 80-byte `b3vDynamicCollider` records (capacity 1024) in a spatial hash. They carry linear and angular velocity and flags that control wind occlusion, particle pushing, and thin static geometry.

## Turbulence

Sources: `vortexel_turbulence.c`, `vortexel_wind_emitter.c`. Header: `vortexel_turbulence.h`.

### Grid and Solver

The default grid is 64 x 32 x 64 cells of 1 m. Velocity is stored on cell faces in a staggered MAC layout; pressure and masks live at cell centers, and a cell-centered velocity array is produced for sampling and GPU upload. A step runs:

1. Emitter aging and hash rebuild.
2. Recentering on the focus, copying faces bit-exactly.
3. Masks and solids.
4. Global wind injection and emitter injection.
5. Semi-Lagrangian advection with a midpoint backtrace.
6. Vorticity confinement (`vorticityStrength`, default 0.35) and damping.
7. Boundary conditions.
8. Red-Black Gauss-Seidel pressure projection (`pressureIterations`, default 20), warm-started from the previous frame.

Because divergence, Laplacian, and gradient use the same face stencil, the reported `divergenceResidual` is the divergence of the stored projected faces.

**Enclosed cells.** A non-solid cell whose six neighbors are all solid cannot be solved. Its pressure and velocity are set to zero, and it is excluded from the residual statistics, so no `NaN` or infinity can arise from a division by zero.

### Solids and Moving Colliders

A cell is solid when occluded sub-voxels cover at least `solidThreshold` of its cross-section along some axis, or when a wind-occluding collider contains its center. A single solids pass writes the per-cell `solidVelocity` of moving colliders, once per step; later passes only read it, and solid faces take that velocity as their boundary condition.

### Dual-Mask Global Wind Injection

Global wind is relaxed into open faces at `injectionRate`, weighted per cell by two masks:

| Mask | Source | Effect |
|---|---|---|
| Terrain Complexity | Occlusion occupancy of the surrounding 3 x 3 x 3 Geometry blocks | Suppresses injection near dense geometry such as cliff bases and crevices |
| Pressure | Magnitude of the previous frame pressure, normalized by cell size and wind speed | Suppresses injection in stagnation pockets and suction eddies |

The weight is the product of both masks and `1 - indoorWeight`, and it is zero for solid cells. The effect is automatic sheltering.

### Indoor Volumes

Indoor volumes are oriented boxes with a blend distance (default capacity 256). Indoor cells receive no global wind or atmospheric fallback, while local emitters still act inside them.

### Wind Emitters

Emitters use the 80-byte `b3vWindEmitter` record (default capacity 1024) with generational identifiers and optional lifetimes.

| Aspect | Options |
|---|---|
| Shapes | Sphere, Box, Cylinder, Cone |
| Velocity components | Axial, Radial, Swirl, plus optional value noise |
| Falloff | Constant, Linear, Smooth, Power |
| Flags | Active, calm zone, analytic only, ignore occlusion |

Emitters are injected into the grid unless they are analytic only. Calm zones scale wind down instead of adding velocity.

### Fallback Blend

The analytic fallback is attenuated global wind (`fallbackAttenuation`, 0.85), modulated by indoor volumes, occlusion, and calm zones, plus emitters with an expanded range (`fallbackRangeScale`, 1.15). `b3vTurbulence_SampleWind` blends from fallback to simulation across `blendCells` (4) at the grid edge. When simulation is disabled, the fallback is the full wind field; creating the module with `enableSimulation = false` allocates no grid at all.

## Thermal Conductor

Source: `vortexel_thermal.c`. Header: `vortexel_thermal.h`.

### Nodes and Links

Nodes are 64-byte 3D spheres (`b3vThermalNode`, default capacity 32,768) added in all-or-nothing batches. Two nodes link when their distance is at most `(ri + rj) * linkDistanceScale` (1.25). Each node keeps its nearest neighbors, up to `maxLinksPerNode` (12), ordered by distance and then index. The result is a deterministic compressed sparse row (CSR) adjacency in `linkStart` and `linkTargets`, rebuilt on the next step after nodes are added.

### Exposure State Machine

```mermaid
stateDiagram-v2
    Idle --> Heating: input
    Heating --> Burning: heatAccum reaches igniteTime
    Heating --> Idle: exposure cooled to zero
    Burning --> BurnedOut: burnElapsed reaches burnDuration
    Idle --> Burning: forced ignite
    Heating --> Burning: forced ignite
    Heating --> Idle: forced extinguish
    Burning --> Idle: forced extinguish
    BurnedOut --> Idle: b3vThermal_ResetNode
```

Extinguished nodes restart with negative exposure (`-igniteTime * extinguishWetness`), so they must dry before they ignite again. Nonflammable nodes never leave `Idle`.

### Jacobi Update

Each step first records a `prevState` snapshot and the wind at burning nodes, then updates every node in parallel using only that snapshot for its neighbors. Fire therefore advances at most one link per step, with results independent of worker count and execution order.

### Heat Sources

| Type | Effect |
|---|---|
| `b3v_heatRise` | Adds exposure at the source rate |
| `b3v_heatForcedIgnite` | Ignites every flammable, unburned node in range |
| `b3v_heatForcedExtinguish` | Extinguishes every heating or burning node in range; wins over ignition |

Sources age out by lifetime (default capacity 256). `b3vThermal_Clear` removes all nodes, links, sources, and events. `b3vThermal_ResetNode` returns a single node to `Idle`.

### Wind Coupling and Events

Wind sampled from Turbulence speeds up downwind spread (clamped between `minWindFactor` and `maxWindFactor`), an uphill factor favors links along `upAxis`, and burning nodes receive a `flameTilt` vector from the horizontal wind.

Ignited, burned-out, and extinguished transitions are written to a CPU event buffer (default capacity 4096), read with `b3vThermal_GetEvents`. It holds the events of the latest step in node order; events that do not fit are counted in `droppedCount`.

## Tiny Physics

Sources: `vortexel_physics.c`, `vortexel_physics_shapes.c`. Header: `vortexel_physics.h`.

### Particles and Shapes

Particles are 64-byte records (default capacity 10,000) with unit mass; mass is hidden from the artist and the application. Wind acts as linear drag scaled by the shape `windResponse`.

| Shape | Builder |
|---|---|
| `Tetra` | `b3vMakeTetraShape` |
| `Octahedron` | `b3vMakeOctahedronShape` |
| `TriPrism` | `b3vMakeTriPrismShape` |
| `Box` | `b3vMakeBoxShape` |
| `LeafQuad` (thin) | `b3vMakeLeafQuadShape` |
| `Rock` (seeded jitter) | `b3vMakeRockShape` |
| `Sphere` | `b3vMakeSphereShape` |
| `Capsule` | `b3vMakeCapsuleShape` |
| Custom convex, at most 16 welded vertices | `b3vMakeCustomShape`, using `b3vWeldVertices` |

`b3vWeldVertices` is allocation-free and thread-safe. `b3vMakeCustomShape` returns `false` when fewer than 4 or more than 16 unique points remain after welding.

### Step

Wind is cached once per step. Each substep (default 2) integrates velocity and position, resolves terrain contacts, collider contacts, and particle pairs, and then detects rest. Lifetime and kill-height removal runs serially at the end.

- **Terrain contact.** A circumsphere test against the SDF rejects distant particles early. Near the surface, an 8-corner representative normal (`b3vComputeRepresentativeNormal`) defines one contact plane, and vertex impulses with friction and restitution act on it.
- **Collider contact.** Candidates come from an AABB query around the circumsphere, so contacts do not depend on `colliderQueryMargin`. Colliders have infinite mass; impulses flow only into particles.
- **Pair collision.** Particles collide through their inspheres only, in a Jacobi gather-and-apply pass that is independent of thread partitioning.
- **Resting stability.** A particle that stays below the sleep thresholds while touching for `restDelay` (0.5 s) rests. A settle band damps residual rocking on face contacts, and resting particles ignore sub-threshold pushes so piles stay stable.
- **Wake-Up Overreaction.** A thin shape that is resting or touching and meets relative wind above `wakeWindThreshold` (2.5 m/s) receives exaggerated spin and lift, followed by a cooldown. Moving colliders can also wake resting particles, and `b3vPhysics_ApplyRadialImpulse` wakes particles within a radius.

## Box3D Bridge and Large Worlds

Sources: `vortexel_box3d_bridge.c`, `vortexel_system.c`. Header: `vortexel_box3d_bridge.h`.

### Resumable Triangle Extraction

`b3vBridge_ProvideTriangles` implements the cursor contract. Static shapes of a region are collected and sorted by `b3StoreShapeId` once, then extracted across as many calls as the budgets require.

| Shape type | Resume position |
|---|---|
| Static mesh | Saved BVH traversal stack (`B3V_BRIDGE_BVH_STACK` = 64) and leaf offset; no node is traversed twice, and deeper meshes are skipped and counted in `droppedShapes` |
| Hull | Face index, fan triangle index, and a cached fan edge, so each fan triangle costs O(1) |
| Height field | Row, column, and triangle within the cell |
| Compound | Child index plus the sub-position of a hull or mesh child |

Spheres and capsules, including compound sphere and capsule children, are not tessellated into triangles. When `includeStaticPrimitives` is set, static sphere and capsule shapes become colliders. Static shapes that match `thinCategoryBits` also become colliders instead of triangles.

On resume, the bridge checks the static revision, shape validity, and a region fingerprint. A mismatch restarts the region. The fingerprint cannot detect a new shape in a region already being gathered, or some in-place data edits, so the application must call `b3vBridge_NotifyStaticChanged` after mutating static geometry. `b3vBridge_GetStats` exposes region starts, resumes, restarts, stalls, dropped shapes, and popped BVH nodes.

### Colliders and Wind

`b3vBridge_GatherColliders` converts kinematic and dynamic shapes, thin statics, and static primitives into `b3vDynamicCollider` records. Spheres and capsules keep their type, hulls become oriented boxes, and mesh, height field, and compound shapes become axis-aligned boxes. Moving shapes carry point velocity and angular velocity.

`b3vBridge_ApplyWind` samples wind at each dynamic shape and calls `b3Shape_ApplyWind` with `windDrag`, `windLift`, and `windMaxSpeed`. Bodies are forced, never teleported. Wind that fails `b3IsValidVec3` (NaN or infinity) is skipped. Wind drag, lift, and speed limits are also validated when the bridge is created.

### Double Precision

With `BOX3D_DOUBLE_PRECISION`, positions are `b3Pos` in double precision while stored data stays `float` relative to the anchor. For wind targets and for mesh, height field, and compound colliders, the bridge first subtracts the anchor from the body position in `b3Pos` precision (`b3SubPos`) and only then calls the float `b3Compute*AABB` functions. This avoids rounding of a float world-space box in worlds at coordinates of `1e6` scale. Triangle vertices are transformed in world precision and then converted to anchor space. Integration test `I2` verifies triangle accuracy near `(1e6, 0, 1e6)` in double precision builds.

## Threading and Determinism

- Step functions are called from one thread and fan out only through `b3vTaskSystem` (parallel-for, or enqueue and finish; serial when all are `NULL`; at most `B3V_MAX_WORKERS` = 64 workers).
- Triangle gathering and every bridge call run on the calling thread, so Box3D queries do not race the world step.
- Parallel tasks write only data owned by their item range, and reductions are serial in ascending index order.
- The same inputs and definitions give bitwise-identical buffers for serial and shuffled task systems; determinism tests compare checksums.

## Verification Summary

`vortexel_test` runs seven C test suites and ends with a Vortexel allocation count of zero.

| Suite | Runner entry | Coverage |
|---|---|---|
| Internal | `TestVortexelInternal` | Aligned allocation, spatial hash, bit sets, sorting, geometry math, noise, test providers, and task systems |
| Geometry | `VortexelGeometryTest` | Packed references, SDF codec, rasterization, halos, frame spreading, scrolling, colliders, ray casts, pool saturation, thin features, memory, determinism |
| Turbulence | `VortexelTurbulenceTest` | Emitters, projection, enclosed cells, solid velocity, sheltering, masks, indoor volumes, recentering, fallback, thin geometry, memory, determinism |
| Thermal | `VortexelThermalTest` | Layouts, state machine, forced sources, links, propagation, wind and slope coupling, event overflow, one hop per step, memory, determinism |
| Physics | `VortexelPhysicsTest` | Shapes, welding, representative normal, resting, slopes, restitution, pairs, piles, colliders, wake-up, round shapes, memory, determinism |
| DefaultMemoryBudget | `DefaultMemoryBudgetTest` | Live allocations equal computed budgets and stay below 100 MiB |
| Integration | `VortexelIntegrationTest` | `I1` to `I9`, listed below |

| ID | Integration test |
|---|---|
| `I1` | Bridge triangles from mesh, hull, and height field shapes |
| `I2` | Large-world triangle precision (double precision builds only) |
| `I3` | Collider conversion from bodies, including thin statics |
| `I4` | Click-to-Go system on a terrain world within memory limits |
| `I5` | Full pipeline with fire, debris, and wind: finite and repeatable |
| `I6` | Wind application to a dynamic body |
| `I7` | All 16 module flag combinations |
| `I8` | Memory limit rejection without leaks |
| `I9` | Resumable bridge gathering: slicing, restarts, mutation, and work budgets |

### Verified Results

All seven suites pass in single precision and in double precision (`BOX3D_DOUBLE_PRECISION=ON`), with `I2` running only in the double precision build. This was verified on Windows with the MSVC toolchain of Visual Studio 2026, Release configuration, with `BOX3D_COMPILE_WARNING_AS_ERROR=ON`. GCC and Clang are targets of the design specification but were not part of this verification run. The `samples` and `test` targets also built with warnings as errors in single precision; the interactive samples were not launched, and the upstream `test` executable was not run.

| Live default allocation | Single precision | Double precision |
|---|---|---|
| Geometry | 40,247,488 B | 40,247,488 B |
| Turbulence | 10,553,152 B | 10,553,184 B |
| Thermal | 4,760,000 B | 4,760,000 B |
| Physics | 1,266,656 B | 1,266,656 B |
| Combined core | 56,827,296 B | 56,827,328 B |
| Click-to-Go system | 56,976,480 B | 56,976,576 B |
