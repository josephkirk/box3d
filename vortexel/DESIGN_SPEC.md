# VORTEXEL for Box3D: Design Specification

SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
SPDX-License-Identifier: MIT

| Item | Value |
|---|---|
| Status | Architecture frozen for implementation (v0.1.0) |
| Author / credit | Nguyen Phi Hung (all files and code created under `vortexel/`) |
| Target | Box3D `main` (float and `BOX3D_DOUBLE_PRECISION` builds), C17 library, C++20 sample |
| Library target | `box3d_vortexel` (CMake alias `box3d::vortexel`) |
| Root option | `BOX3D_VORTEXEL` (default `OFF`) |
| Primary sources | `Designs/Tech/Research/Vortexel.md`, `Designs/Tech/Research/vortexel/transcript_en.md` (CAPCOM RE:2026 talk), Box3D public headers |

This document is the single source of truth for the Vortexel implementation. Implementation workers code directly from it. When the text and a code listing disagree, the code listing wins. When something is not specified, workers must ask the coordinator instead of inventing behavior.

---

## Table of Contents

1. [Concept Summary](#1-concept-summary)
2. [Hard Constraints](#2-hard-constraints)
3. [Directory Layout and File Ownership](#3-directory-layout-and-file-ownership)
4. [Build Integration](#4-build-integration)
5. [Coding Standards](#5-coding-standards)
6. [Coordinate Frames, Units and Precision](#6-coordinate-frames-units-and-precision)
7. [Public Header APIs](#7-public-header-apis)
8. [Binary Layouts and Static Asserts](#8-binary-layouts-and-static-asserts)
9. [Geometry Module Algorithms](#9-geometry-module-algorithms)
10. [Turbulence Module Algorithms](#10-turbulence-module-algorithms)
11. [Thermal Conductor Module Algorithms](#11-thermal-conductor-module-algorithms)
12. [Tiny Physics Module Algorithms](#12-tiny-physics-module-algorithms)
13. [Box3D Bridge Algorithms](#13-box3d-bridge-algorithms)
14. [b3vSystem Click-to-Go Facade](#14-b3vsystem-click-to-go-facade)
15. [Memory Budget Proof](#15-memory-budget-proof)
16. [Internal Utilities](#16-internal-utilities)
17. [Threading and Determinism](#17-threading-and-determinism)
18. [Test Plan](#18-test-plan)
19. [Interactive Samples](#19-interactive-samples)
20. [Implementation Work Packages](#20-implementation-work-packages)
21. [Decision Log](#21-decision-log)

---

## 1. Concept Summary

VORTEXEL (Voxel + Vortex) is the CAPCOM RE ENGINE volumetric VFX simulation layer shipped in *Monster Hunter Wilds* and *Onimusha: Way of the Sword*. This project reimplements its published architecture as a CPU-first, GPU-friendly (flat buffers, fixed-size records) C17 add-on for Box3D. It follows four principles taken from the talk:

1. **"Feel the real wind"**: effects interact through shared volumetric data instead of per-effect collision.
2. **Physics for VFX**: visual plausibility over precision. Intentional simplifications (hollow SDF interiors, single representative normal, insphere-only particle contacts) are features, not bugs.
3. **Click-to-Go, zero baking**: one call (`b3vSystem_CreateForWorld`) builds everything from the existing Box3D collision world at runtime. Every advanced parameter has a tuned default.
4. **Strict one-way module dependencies** and **< 100 MiB combined memory**.

Module graph (arrows point from a dependency to its consumer):

```
 Box3D world (public API only)
        |
        v
 [Bridge]  vortexel_box3d_bridge.c  (only code that touches b3World_/b3Body_/b3Shape_/b3Query*)
        |  triangles (b3vTriangleProviderFcn), colliders (b3vDynamicCollider[])
        v
 [Geometry]  short-range SDF (uint8, 8x8x8 blocks) + 1-bit 2x2x2 Hi-Res Occlusion + dynamic colliders
        |                         \
        v                          \
 [Turbulence]  wind field +         \
   analytic emitters                 v
        |  \-------------------> [Tiny Physics]  (reads Geometry + Turbulence)
        v
 [Thermal Conductor]  (reads Turbulence only)

 [b3vSystem] orchestrates: Bridge -> Geometry -> Turbulence -> Thermal -> Physics (-> optional Bridge wind apply)
```

Paraphrased numbers from the sources that this design keeps as defaults:

| Source fact | Default in this design |
|---|---|
| Coverage 224 m x 112 m x 224 m at 0.5 m voxels | `448 x 224 x 448` voxels, `64 x 32 x 64` blocks of `7^3` interior voxels |
| Short-range SDF -2..+2 voxels in 1 byte | `uint8_t` codes, 63.5 codes per voxel, code 0 = unset |
| Uniform single-level grid of 8x8x8 nodes, 7x7x7 interior + copied border | Section 9.2 exact mapping and halo copy pass |
| 1-bit Hi-Res Occlusion, 2x2x2 per voxel (25 cm at 0.5 m voxels) | 512 bytes per block (`uint64_t[64]`, `16^3` sub-voxels: `14^3` interior plus halo) |
| Frame spreading: 1000 regions / 4000 triangles per frame, about 130 frames full build | `131072 / 1000 = 132` frames |
| 4-way triangle subdivision, 8-byte packed refs | `b3vPackedTriRef` (Section 8.1) |
| Emitters in an 80-byte record, Box/Sphere/Cone/Cylinder, uniform-grid lookup, CPU and GPU | `b3vWindEmitter` (Section 8.2) |
| Dual-mask global wind injection (terrain complexity + previous pressure) | Section 10.4 |
| Indoor mask, simulation-disabled fallback with attenuation and range expansion | Sections 10.6 and 10.8 |
| Time-based ignition (for example 2 s exposure then 5 s burn), 3 heat source kinds | Section 11 |
| Debris up to 16 vertices, circumsphere test, 8-corner representative normal, insphere contacts, wake-up overreaction | Section 12 |
| Total memory under 100 MB | 39.8 MiB at defaults (Section 15) |

---

## 2. Hard Constraints

### 2.1 Upstream merge isolation

1. Every Vortexel file (code, headers, tests, docs, samples, CMake) lives under `vortexel/`.
2. The only upstream file ever modified is the root `CMakeLists.txt`, and only by appending exactly this 4-line block at the very end of the file (after the last existing line, nothing else touched):

   ```cmake
   option(BOX3D_VORTEXEL "Build the Vortexel volumetric VFX module" OFF)
   if(BOX3D_VORTEXEL)
   	add_subdirectory(vortexel)
   endif()
   ```

3. Zero edits to `include/box3d/`, `src/`, `test/`, `samples/`, `shared/`, `benchmark/`, `docs/`, `extern/`.
4. The library has two layers with different Box3D access:

   | Layer | Files | Box3D headers allowed | Box3D usage |
   |---|---|---|---|
   | Core simulation | `vortexel_base.h`, `vortexel_types.h`, `vortexel_geometry.h/.c/_raster.c`, `vortexel_turbulence.h/.c`, `vortexel_wind_emitter.c`, `vortexel_thermal.h/.c`, `vortexel_physics.h/.c/_shapes.c`, `vortexel_internal.h/.c` | `box3d/base.h` and `box3d/math_functions.h` only (through `vortexel_base.h`) | math types and helpers (`b3Vec3`, `b3Quat`, `b3Pos`, `b3AABB`, `b3SubPos`, ...), `B3_ASSERT`, `b3GetTicks`. Never `box3d/box3d.h`, `box3d/types.h`, `box3d/collision.h` or `box3d/id.h`, and never a Box3D handle type |
   | Box3D integration | `vortexel_box3d_bridge.h`, `vortexel.h` (the `b3vSystem` facade), `vortexel_box3d_bridge.c`, `vortexel_system.c` | public `include/box3d/` headers | the two headers carry public handle and filter types (`b3WorldId` in `b3vBridgeDef` and `b3vSystemDef`, `b3QueryFilter` in `b3vBridgeDef`) and include `box3d/types.h` for them; `vortexel_system.c` only copies and forwards these values |

5. `vortexel/src/vortexel_box3d_bridge.c` is the only file that inspects `b3WorldId`, `b3BodyId` or `b3ShapeId` contents, includes `box3d/box3d.h` or `box3d/collision.h`, or calls `b3World_*`, `b3Body_*`, `b3Shape_*`, `b3QueryMesh`, `b3QueryHeightField`, `b3QueryCompound`, `b3GetCompoundChild`. `vortexel_system.c` passes `b3WorldId` to `b3vBridge_Create` and tests it with `B3_IS_NULL` (from `box3d/id.h`); it calls no Box3D function. No Vortexel file includes anything from upstream `src/`.
6. Tests (`vortexel/test/`) and the sample (`vortexel/samples/`) may call the Box3D public API to build worlds. They never include upstream `src/` or `test/` headers.

### 2.2 One-way dependency graph (enforced by includes)

| Module | Public header | May include (Vortexel) | May call |
|---|---|---|---|
| Module | Layer | Public header | May include (Vortexel) | Box3D headers | May call |
|---|---|---|---|---|---|
| Base | core | `vortexel_base.h` | none | `base.h`, `math_functions.h` | Box3D base/math only |
| Types | core | `vortexel_types.h` | base | via base | none |
| Geometry | core | `vortexel_geometry.h` | types | via base | base/types utilities |
| Turbulence | core | `vortexel_turbulence.h` | geometry | via base | Geometry read-only queries (`const b3vGeometry*`) |
| Thermal | core | `vortexel_thermal.h` | turbulence | via base | Turbulence read-only wind query (`const b3vTurbulence*`) |
| Physics | core | `vortexel_physics.h` | geometry, turbulence | via base | Geometry and Turbulence read-only queries |
| Bridge | integration | `vortexel_box3d_bridge.h` | types | `types.h` (header); `box3d.h`, `collision.h` (`.c` only) | Box3D public world/body/shape/query API; never any Vortexel module |
| System | integration | `vortexel.h` | all of the above | `types.h` via the bridge header | all Vortexel modules; no Box3D function |

Rules:

- Lower modules never receive a pointer to a higher module. The only cross-module pointers are `const` and point downward (`b3vTurbulenceDef::geometry`, `b3vThermalDef::turbulence`, `b3vPhysicsDef::geometry`, `b3vPhysicsDef::turbulence`).
- Every module accepts a `NULL` dependency and degrades cleanly (no occlusion, no wind, and so on).
- Each public header defines a marker macro (`B3V_GEOMETRY_HEADER`, `B3V_TURBULENCE_HEADER`, `B3V_THERMAL_HEADER`, `B3V_PHYSICS_HEADER`, `B3V_BRIDGE_HEADER`, `B3V_SYSTEM_HEADER`). Tests use these to prove a lower header never pulls a higher one (Section 18.7).

### 2.3 Precision

- The library compiles and passes all tests both with and without `BOX3D_DOUBLE_PRECISION`. `box3d` exports that definition `PUBLIC`, so linking `box3d` propagates it to Vortexel automatically.
- All world positions crossing the public API are `b3Pos`. All stored data is `float` in anchor space (Section 6). Conversions use only `b3SubPos`, `b3OffsetPos`, `b3ToVec3`, `b3ToPos`, `b3RoundDownFloat`, `b3RoundUpFloat`, wrapped by Vortexel helpers in `vortexel_base.h`.
- Code never assumes `b3Pos` and `b3Vec3` are the same type. CI builds both modes (Section 18.6).

---

## 3. Directory Layout and File Ownership

```
vortexel/
  CMakeLists.txt                          library + options + test/sample wiring
  DESIGN_SPEC.md                          this document
  include/box3d_vortexel/
    vortexel_base.h                       export macros, allocator, tasks, hash, PRNG, math helpers
    vortexel_types.h                      shared records, flags, stats, debug draw adapter
    vortexel_geometry.h                   Geometry module API
    vortexel_turbulence.h                 Turbulence module API
    vortexel_thermal.h                    Thermal Conductor module API
    vortexel_physics.h                    Tiny Physics module API
    vortexel_box3d_bridge.h               Box3D bridge API
    vortexel.h                            umbrella + b3vSystem facade
  src/
    vortexel_internal.h                   internal utilities (never installed)
    vortexel_internal.c                   allocator, logging, tasks, bitset, sort, spatial hash, noise, closest point
    vortexel_geometry.c                   Geometry: lifetime, window, queues, queries, colliders, draw
    vortexel_geometry_raster.c            Geometry: subdivision, rasterization, halo pass
    vortexel_turbulence.c                 Turbulence: lifetime, masks, solver, sampling, draw
    vortexel_wind_emitter.c               analytic emitter evaluation + emitter registry
    vortexel_thermal.c                    Thermal Conductor
    vortexel_physics.c                    Tiny Physics: lifetime, step, contacts
    vortexel_physics_shapes.c             shape builders, welding
    vortexel_box3d_bridge.c               Box3D bridge (only Box3D-aware library file)
    vortexel_system.c                     b3vSystem facade + memory budget helpers
  test/
    CMakeLists.txt
    vortexel_test_macros.h
    vortexel_test_main.c
    vortexel_test_helpers.h               shared fixtures (plane provider, serial/shuffled task systems)
    vortexel_test_helpers.c
    test_vortexel_geometry.c
    test_vortexel_turbulence.c
    test_vortexel_thermal.c
    test_vortexel_physics.c
    test_vortexel_integration.c
  samples/
    CMakeLists.txt
    sample_vortexel.cpp                   3 interactive samples registered into the Box3D samples app
```

---

## 4. Build Integration

### 4.1 Root block

See Section 2.1. Appended after the final comment lines of the root `CMakeLists.txt`. Because it is appended last, the `samples` target (if `BOX3D_SAMPLES`) and the global `-ffp-contract=off` option already exist when `vortexel/` is processed.

### 4.2 `vortexel/CMakeLists.txt` (exact content)

```cmake
# SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
# SPDX-License-Identifier: MIT

option(BOX3D_VORTEXEL_TESTS "Build the Vortexel unit tests" ON)
option(BOX3D_VORTEXEL_SAMPLES "Add the Vortexel samples to the Box3D samples app" ON)

set(BOX3D_VORTEXEL_SOURCE_FILES
	src/vortexel_internal.h
	src/vortexel_internal.c
	src/vortexel_geometry.c
	src/vortexel_geometry_raster.c
	src/vortexel_turbulence.c
	src/vortexel_wind_emitter.c
	src/vortexel_thermal.c
	src/vortexel_physics.c
	src/vortexel_physics_shapes.c
	src/vortexel_box3d_bridge.c
	src/vortexel_system.c
)

set(BOX3D_VORTEXEL_INCLUDE_FILES
	include/box3d_vortexel/vortexel_base.h
	include/box3d_vortexel/vortexel_types.h
	include/box3d_vortexel/vortexel_geometry.h
	include/box3d_vortexel/vortexel_turbulence.h
	include/box3d_vortexel/vortexel_thermal.h
	include/box3d_vortexel/vortexel_physics.h
	include/box3d_vortexel/vortexel_box3d_bridge.h
	include/box3d_vortexel/vortexel.h
)

add_library(box3d_vortexel ${BOX3D_VORTEXEL_SOURCE_FILES} ${BOX3D_VORTEXEL_INCLUDE_FILES})
add_library(box3d::vortexel ALIAS box3d_vortexel)

target_include_directories(box3d_vortexel
	PUBLIC
		$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(box3d_vortexel PUBLIC box3d)

set_target_properties(box3d_vortexel PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
	C_VISIBILITY_PRESET hidden
	VISIBILITY_INLINES_HIDDEN YES
)

if(BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(box3d_vortexel PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

if(MSVC)
	if(BUILD_SHARED_LIBS)
		target_compile_definitions(box3d_vortexel INTERFACE BOX3D_VORTEXEL_DLL)
	endif()
	if(CMAKE_C_COMPILER_ID STREQUAL "Clang")
		target_compile_options(box3d_vortexel PRIVATE /W4 -Wmissing-prototypes)
	else()
		target_compile_options(box3d_vortexel PRIVATE /Wall /wd4820 /wd5045 /wd4061 /wd4711 /wd4710)
	endif()
elseif(MINGW OR APPLE OR UNIX)
	target_compile_options(box3d_vortexel PRIVATE -Wall -Wextra -pedantic -Wmissing-prototypes)
endif()

if(UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
	target_link_libraries(box3d_vortexel PUBLIC m)
endif()

source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES ${BOX3D_VORTEXEL_SOURCE_FILES} ${BOX3D_VORTEXEL_INCLUDE_FILES})

if(BOX3D_VORTEXEL_TESTS)
	add_subdirectory(test)
endif()

if(BOX3D_VORTEXEL_SAMPLES AND TARGET samples)
	add_subdirectory(samples)
endif()
```

Notes:
- `C_EXTENSIONS NO`: Vortexel code uses no compiler extensions. Box3D headers use a C11 anonymous union (`b3ChildShape`), which is standard C17.
- Library type follows `BUILD_SHARED_LIBS`, as Box3D does. With a shared build, CMake defines `box3d_vortexel_EXPORTS` while compiling the library.

### 4.3 `vortexel/test/CMakeLists.txt` (exact content)

```cmake
# SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
# SPDX-License-Identifier: MIT

set(BOX3D_VORTEXEL_TEST_FILES
	vortexel_test_macros.h
	vortexel_test_main.c
	vortexel_test_helpers.h
	vortexel_test_helpers.c
	test_vortexel_geometry.c
	test_vortexel_turbulence.c
	test_vortexel_thermal.c
	test_vortexel_physics.c
	test_vortexel_integration.c
)

# Internal utilities are tested directly, which needs the static library (same policy as Box3D tests).
if(BUILD_SHARED_LIBS)
	message(STATUS "Skipping Vortexel unit tests (shared library build)")
	return()
endif()

add_executable(vortexel_test ${BOX3D_VORTEXEL_TEST_FILES})

set_target_properties(vortexel_test PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
)

if(BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(vortexel_test PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

# Tests see the internal header to validate utilities directly.
target_include_directories(vortexel_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(vortexel_test PRIVATE box3d_vortexel box3d)

if(MSVC AND NOT CMAKE_C_COMPILER_ID STREQUAL "Clang")
	target_compile_options(vortexel_test PRIVATE /Wall /wd4820 /wd5045 /wd4061 /wd4711 /wd4710)
elseif(NOT MSVC)
	target_compile_options(vortexel_test PRIVATE -Wall -Wextra -pedantic -Wmissing-prototypes)
endif()

source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" PREFIX "" FILES ${BOX3D_VORTEXEL_TEST_FILES})
```

With `BUILD_SHARED_LIBS` the internal functions are hidden by the visibility preset, so the file returns early and no test executable is built.

### 4.4 `vortexel/samples/CMakeLists.txt` (exact content)

```cmake
# SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
# SPDX-License-Identifier: MIT

# Adds the Vortexel sample to the upstream samples target without editing samples/.
# target_sources and target_link_libraries on a target from another directory are valid
# since CMake 3.13 (policy CMP0079), and the root requires 3.22.
target_sources(samples PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/sample_vortexel.cpp)
target_link_libraries(samples PRIVATE box3d_vortexel)
```

`samples` already adds `samples/` to its include path, so `#include "sample.h"` and `#include "gfx/draw.h"` resolve.

---

## 5. Coding Standards

These rules are mandatory for every file under `vortexel/`.

### 5.1 File header

Every created file (C, C++, headers, CMake, markdown) starts with:

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT
```

CMake files use `#` instead of `//`. All code is credited to Nguyen Phi Hung.

### 5.2 Comments

- Concise and to the point. Explain reasoning only for complex logic or uncertain decisions.
- Never comment obvious code.
- Never use the words "user" or "users" in comments (write "caller", "application", "game" instead).
- Never use contractions in comments (write "does not", "cannot", "it is").
- Doc comments on public API use `///` single lines.

### 5.3 Language and warnings

- C17, strictly conforming. No compiler extensions, no VLAs, no `alloca`, no zero-length arrays, no GNU statement expressions, no `__attribute__` outside guarded macros.
- Must compile warning-free with:
  - MSVC: `/Wall /wd4820 /wd5045 /wd4061 /wd4711 /wd4710`
  - GCC/Clang: `-Wall -Wextra -pedantic -Wmissing-prototypes`
- Practical consequences:
  - Every non-static function has a prototype in a public or internal header (`-Wmissing-prototypes`). File-local functions are `static`.
  - Empty parameter lists are `( void )` (MSVC C4255).
  - Preprocessor tests use `#if defined( X )` (MSVC C4668).
  - Every `switch` on an enum has a `default:` (MSVC C4062).
  - All narrowing conversions are explicit casts (MSVC C4242/C4244/C4267, GCC `-Wconversion` is not required but casts are still written).
  - Unused parameters use `B3V_UNUSED( x )`.
  - Signed/unsigned comparisons are avoided (`int32_t` counts and indices everywhere; `size_t` only at allocation boundaries).
- Integer types: `int32_t` for counts and indices, `uint32_t`/`uint64_t` for bit fields, `uint8_t`/`uint16_t` for packed storage. Never C bitfields in any stored record.
- Floating point: `float` for simulation, `double` only inside `b3Pos` conversions. No `-ffast-math`. The root CMake sets `-ffp-contract=off` for GCC/Clang globally; Vortexel inherits it. Use `floorf`, `sqrtf`, `fabsf` (never `floor` on floats).
- No dynamic allocation outside `*_Create`, `*_Destroy` and explicit resize APIs. Steps never allocate.

### 5.4 Header shape

Every public header follows this skeleton exactly:

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_types.h"

#define B3V_GEOMETRY_HEADER 1

#ifdef __cplusplus
extern "C" {
#endif

/* declarations */

#ifdef __cplusplus
}
#endif
```

Static asserts use `B3V_STATIC_ASSERT( condition, "message" )`, which maps to `_Static_assert` in C17 and `static_assert` in C++20 (defined in `vortexel_base.h`). Layout asserts live in the public header right after the struct, so both the C library and the C++ sample verify them.

### 5.5 Naming

| Kind | Convention | Example |
|---|---|---|
| Public function | `b3v` + module + `_` + verb | `b3vGeometry_SampleSdf` |
| Free public function | `b3v` + verb | `b3vEncodeSdf`, `b3vMakeBoxShape` |
| Type | `b3v` + PascalCase | `b3vWindEmitter` |
| Enum value | `b3v_` + camelCase | `b3v_windCone` |
| Macro | `B3V_` + UPPER_SNAKE | `B3V_SDF_UNSET` |
| Internal function | `b3v` + name, declared in `vortexel_internal.h` | `b3vSpatialHash_Build` |
| Static function | PascalCase or camelCase without prefix, `static` | `static void RasterizeLeaf(...)` |

Formatting follows the root `.clang-format` (tabs, Allman braces, spaces inside parentheses), the same as Box3D.

### 5.6 Def/cookie pattern

Every `*Def` struct ends with `int32_t internalValue`. `b3vDefault*Def()` sets it to `B3V_SECRET_COOKIE` (`1152023`). `*_Create` asserts the cookie, then validates every field (asserts in debug, returns `NULL` in release when invalid).

---

## 6. Coordinate Frames, Units and Precision

- **Units**: meters, seconds, meters per second. Box3D length units per meter is assumed to be 1 (assert `b3GetLengthUnitsPerMeter() == 1.0f` in `b3vBridge_Create`).
- **Up axis**: `+Y` (Box3D default gravity is `(0, -10, 0)`). Modules that need "up" take a `b3Vec3 upAxis` def field defaulting to `(0, 1, 0)`.
- **Anchor space**: every module stores and computes in float coordinates relative to a fixed `b3Pos anchor` given at creation. `local = b3SubPos( world, anchor )`, `world = b3OffsetPos( anchor, local )`. The system uses one anchor for all modules. In double precision mode this keeps float math accurate near the anchor; moving the anchor requires destroying and recreating modules.
- **Voxel lattice**: Geometry grid point `(vx, vy, vz)` (signed 32-bit absolute integers) sits at anchor-space position `( vx * h, vy * h, vz * h )`, with `h = voxelSize`. Grid points are SDF sample locations (voxel corners).
- **Public API boundary**: functions with `_At`, `b3vSystem_*` and all `*Def` positions take `b3Pos`. Module query functions take anchor-space `b3Vec3` (named `localPosition`) for speed. Records (emitter, collider, node, particle) store anchor-space `b3Vec3`.
- **World AABB for Box3D queries**: `b3AABB` is float in both modes. Anchor-space boxes convert to world boxes conservatively with `b3vLocalToWorldAABB` (rounds lower bounds down and upper bounds up through `b3RoundDownFloat` / `b3RoundUpFloat`).

---

## 7. Public Header APIs

All eight headers live in `vortexel/include/box3d_vortexel/`. Applications include `box3d_vortexel/vortexel.h` (or an individual module header). Listings are normative: names, parameter order, types and default values must match exactly. Doc comments shown are the comments to write in the header.

Opaque handles: `b3vGeometry`, `b3vTurbulence`, `b3vThermal`, `b3vPhysics`, `b3vBridge`, `b3vSystem` are incomplete struct types defined only in their `.c` files.

Thread rules for every module: `*_Create`, `*_Destroy`, `*_Step` and every mutating call must not run concurrently with any other call on the same object. `const` query functions may run concurrently with each other (for example from many game threads) between steps.

### 7.1 `vortexel_base.h`

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "box3d/base.h"
#include "box3d/math_functions.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define B3V_BASE_HEADER 1

#define B3V_VERSION_MAJOR 0
#define B3V_VERSION_MINOR 1
#define B3V_VERSION_REVISION 0

// clang-format off
#if !defined( BOX3D_VORTEXEL_EXPORT )
	#if defined( _WIN32 ) && defined( box3d_vortexel_EXPORTS )
		#define BOX3D_VORTEXEL_EXPORT __declspec( dllexport )
	#elif defined( _WIN32 ) && defined( BOX3D_VORTEXEL_DLL )
		#define BOX3D_VORTEXEL_EXPORT __declspec( dllimport )
	#elif defined( box3d_vortexel_EXPORTS )
		#define BOX3D_VORTEXEL_EXPORT __attribute__( ( visibility( "default" ) ) )
	#else
		#define BOX3D_VORTEXEL_EXPORT
	#endif
#endif

/// Public function decoration. Linkage is handled by the extern "C" block in each header.
#define B3V_API BOX3D_VORTEXEL_EXPORT

#if defined( __cplusplus )
	#define B3V_INLINE inline
	#define B3V_LITERAL( T ) T
	#define B3V_STATIC_ASSERT( condition, message ) static_assert( condition, message )
#else
	#define B3V_INLINE static inline
	#define B3V_LITERAL( T ) ( T )
	#define B3V_STATIC_ASSERT( condition, message ) _Static_assert( condition, message )
#endif
// clang-format on

/// Assertion routed through the Box3D assert handler.
#define B3V_ASSERT( condition ) B3_ASSERT( condition )

/// Default alignment of every Vortexel allocation.
#define B3V_ALIGNMENT 32

/// Upper bound on worker indices passed to task callbacks.
#define B3V_MAX_WORKERS 64

#ifdef __cplusplus
extern "C" {
#endif

/// Allocation hook. Must return memory aligned to at least alignment (power of two).
typedef void* b3vAllocFcn( size_t size, int32_t alignment, void* context );

/// Release hook. Receives the size passed to the matching allocation.
typedef void b3vFreeFcn( void* memory, size_t size, void* context );

/// Optional custom allocator. Set before creating any Vortexel object.
typedef struct b3vAllocator
{
	b3vAllocFcn* allocFcn;
	b3vFreeFcn* freeFcn;
	void* context;
} b3vAllocator;

/// Install a custom allocator. NULL restores the built-in aligned allocator.
B3V_API void b3vSetAllocator( const b3vAllocator* allocator );

/// Bytes currently allocated by Vortexel.
B3V_API int64_t b3vGetByteCount( void );

/// Log hook used for validation warnings.
typedef void b3vLogFcn( const char* message );

/// Install a log hook. NULL disables logging.
B3V_API void b3vSetLogFcn( b3vLogFcn* logFcn );

/// Processes items [startIndex, endIndex). workerIndex is in [0, workerCount).
typedef void b3vTaskFcn( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext );

/// Push model: schedule task over itemCount items split in ranges of at least minRange.
/// Returns an opaque handle for b3vFinishTaskFcn, or NULL when the work already ran inline.
typedef void* b3vEnqueueTaskFcn( b3vTaskFcn* task, int32_t itemCount, int32_t minRange, void* taskContext,
								 void* schedulerContext );

/// Blocks until the task returned by b3vEnqueueTaskFcn completes.
typedef void b3vFinishTaskFcn( void* taskHandle, void* schedulerContext );

/// Blocking parallel loop. Returns after every item has been processed.
typedef void b3vParallelForFcn( b3vTaskFcn* task, int32_t itemCount, int32_t minRange, void* taskContext,
								void* schedulerContext );

/// Task system adapter. All NULL means serial execution on the calling thread.
/// Preference order: parallelFor, then enqueueTask + finishTask, then serial.
typedef struct b3vTaskSystem
{
	b3vParallelForFcn* parallelFor;
	b3vEnqueueTaskFcn* enqueueTask;
	b3vFinishTaskFcn* finishTask;
	void* schedulerContext;
	/// Number of distinct workerIndex values, in [1, B3V_MAX_WORKERS].
	int32_t workerCount;
} b3vTaskSystem;

/// Serial task system (all NULL, one worker).
B3V_API b3vTaskSystem b3vDefaultTaskSystem( void );

/// Library version.
B3V_API b3Version b3vGetVersion( void );

/// FNV-1a 32-bit offset basis.
#define B3V_HASH_INIT 0x811C9DC5u

/// FNV-1a over bytes (prime 16777619). Used for determinism checksums.
B3V_API uint32_t b3vHashBytes( uint32_t hash, const void* data, int32_t byteCount );

/// Integer avalanche hash (lowbias32).
B3V_INLINE uint32_t b3vHashU32( uint32_t x )
{
	x ^= x >> 16;
	x *= 0x7FEB352Du;
	x ^= x >> 15;
	x *= 0x846CA68Bu;
	x ^= x >> 16;
	return x;
}

B3V_INLINE uint32_t b3vHashCombine( uint32_t seed, uint32_t value )
{
	return b3vHashU32( seed ^ ( value + 0x9E3779B9u + ( seed << 6 ) + ( seed >> 2 ) ) );
}

B3V_INLINE uint32_t b3vHash3i( int32_t x, int32_t y, int32_t z )
{
	uint32_t h = b3vHashU32( (uint32_t)x );
	h = b3vHashCombine( h, (uint32_t)y );
	return b3vHashCombine( h, (uint32_t)z );
}

/// PCG32 generator. Deterministic across platforms.
typedef struct b3vRandom
{
	uint64_t state;
	uint64_t increment;
} b3vRandom;

B3V_INLINE uint32_t b3vRandomU32( b3vRandom* random )
{
	uint64_t old = random->state;
	random->state = old * 6364136223846793005ull + random->increment;
	uint32_t xorShifted = (uint32_t)( ( ( old >> 18u ) ^ old ) >> 27u );
	uint32_t rotation = (uint32_t)( old >> 59u );
	return ( xorShifted >> rotation ) | ( xorShifted << ( ( 32u - rotation ) & 31u ) );
}

/// Standard PCG32 seeding: stream selects one of 2^63 sequences.
B3V_INLINE b3vRandom b3vMakeRandom( uint64_t seed, uint64_t stream )
{
	b3vRandom random;
	random.state = 0u;
	random.increment = ( stream << 1u ) | 1u;
	(void)b3vRandomU32( &random );
	random.state += seed;
	(void)b3vRandomU32( &random );
	return random;
}

/// Uniform float in [0, 1) with 24 bits of precision.
B3V_INLINE float b3vRandomFloat( b3vRandom* random )
{
	return (float)( b3vRandomU32( random ) >> 8 ) * ( 1.0f / 16777216.0f );
}

B3V_INLINE float b3vRandomRange( b3vRandom* random, float lower, float upper )
{
	return lower + ( upper - lower ) * b3vRandomFloat( random );
}

B3V_INLINE float b3vMinFloat( float a, float b )
{
	return a < b ? a : b;
}

B3V_INLINE float b3vMaxFloat( float a, float b )
{
	return a > b ? a : b;
}

B3V_INLINE float b3vClampFloat( float x, float lower, float upper )
{
	return x < lower ? lower : ( x > upper ? upper : x );
}

B3V_INLINE float b3vSaturate( float x )
{
	return b3vClampFloat( x, 0.0f, 1.0f );
}

B3V_INLINE float b3vLerpFloat( float a, float b, float t )
{
	return a + t * ( b - a );
}

/// Cubic Hermite step. A degenerate range acts as a hard threshold at edge0.
B3V_INLINE float b3vSmoothstep( float edge0, float edge1, float x )
{
	if ( edge1 <= edge0 )
	{
		return x < edge0 ? 0.0f : 1.0f;
	}
	float t = b3vSaturate( ( x - edge0 ) / ( edge1 - edge0 ) );
	return t * t * ( 3.0f - 2.0f * t );
}

B3V_INLINE int32_t b3vMinInt( int32_t a, int32_t b )
{
	return a < b ? a : b;
}

B3V_INLINE int32_t b3vMaxInt( int32_t a, int32_t b )
{
	return a > b ? a : b;
}

B3V_INLINE int32_t b3vClampInt( int32_t x, int32_t lower, int32_t upper )
{
	return x < lower ? lower : ( x > upper ? upper : x );
}

B3V_INLINE int32_t b3vFloorToInt( float x )
{
	return (int32_t)floorf( x );
}

/// Floor division for signed integers. b must be positive.
B3V_INLINE int32_t b3vFloorDiv( int32_t a, int32_t b )
{
	int32_t q = a / b;
	int32_t r = a % b;
	return r < 0 ? q - 1 : q;
}

/// Modulo with a result in [0, b). b must be positive.
B3V_INLINE int32_t b3vFloorMod( int32_t a, int32_t b )
{
	int32_t r = a % b;
	return r < 0 ? r + b : r;
}

/// World position to anchor space (double subtraction, then float).
B3V_INLINE b3Vec3 b3vToLocal( b3Pos anchor, b3Pos position )
{
	return b3SubPos( position, anchor );
}

/// Anchor space to world position.
B3V_INLINE b3Pos b3vToWorld( b3Pos anchor, b3Vec3 localPosition )
{
	return b3OffsetPos( anchor, localPosition );
}

/// Explicit b3Pos to b3Vec3 conversion (lossy in double precision mode).
B3V_INLINE b3Vec3 b3vPosToVec3( b3Pos position )
{
	return b3ToVec3( position );
}

/// Explicit b3Vec3 to b3Pos conversion.
B3V_INLINE b3Pos b3vVec3ToPos( b3Vec3 vector )
{
	return b3ToPos( vector );
}

/// Conservative float world box around an anchor-space box.
B3V_INLINE b3AABB b3vLocalToWorldAABB( b3Pos anchor, b3AABB localBox )
{
	b3AABB box;
	box.lowerBound.x = b3RoundDownFloat( (double)anchor.x + (double)localBox.lowerBound.x );
	box.lowerBound.y = b3RoundDownFloat( (double)anchor.y + (double)localBox.lowerBound.y );
	box.lowerBound.z = b3RoundDownFloat( (double)anchor.z + (double)localBox.lowerBound.z );
	box.upperBound.x = b3RoundUpFloat( (double)anchor.x + (double)localBox.upperBound.x );
	box.upperBound.y = b3RoundUpFloat( (double)anchor.y + (double)localBox.upperBound.y );
	box.upperBound.z = b3RoundUpFloat( (double)anchor.z + (double)localBox.upperBound.z );
	return box;
}

/// Anchor-space box around a float world box (corners converted individually).
B3V_INLINE b3AABB b3vWorldToLocalAABB( b3Pos anchor, b3AABB worldBox )
{
	b3AABB box;
	box.lowerBound = b3SubPos( b3ToPos( worldBox.lowerBound ), anchor );
	box.upperBound = b3SubPos( b3ToPos( worldBox.upperBound ), anchor );
	return box;
}

#ifdef __cplusplus
}
#endif
```

Notes:
- `b3RoundDownFloat` and `b3RoundUpFloat` take `double` in both precision modes (see `math_functions.h`), so the casts above are valid when `b3Pos` is float.
- `b3vFloorDiv` / `b3vFloorMod` assume `b > 0` (asserted in debug inside callers, not in the inline). With C99 truncating division, `r < 0` exactly identifies the case needing correction when `b > 0`.
- Default allocator: `_aligned_malloc` / `_aligned_free` on `_WIN32`, otherwise `aligned_alloc` with the size rounded up to a multiple of the alignment. Allocation happens only during create/destroy on one thread, so the byte counter is a plain `int64_t`.
- `b3Version` comes from `box3d/base.h`.

### 7.2 `vortexel_types.h`

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_base.h"

#define B3V_TYPES_HEADER 1

#ifdef __cplusplus
extern "C" {
#endif

/// Module enable flags for b3vSystemDef::moduleFlags.
typedef enum b3vModuleFlags
{
	b3v_moduleGeometry = 0x00000001,
	b3v_moduleTurbulence = 0x00000002,
	b3v_moduleThermal = 0x00000004,
	b3v_modulePhysics = 0x00000008,
	b3v_moduleAll = 0x0000000F,
} b3vModuleFlags;

#define B3V_MIB ( (int64_t)1048576 )

/// Per-module memory ceilings checked when a system is created.
typedef struct b3vMemoryLimits
{
	int64_t geometryBytes;
	int64_t turbulenceBytes;
	int64_t thermalBytes;
	int64_t physicsBytes;
	/// The total must stay strictly below this value.
	int64_t totalBytes;
} b3vMemoryLimits;

/// 65, 15, 5, 10 and 100 MiB.
B3V_API b3vMemoryLimits b3vDefaultMemoryLimits( void );

/// Exact byte counts allocated by each module (module object included).
typedef struct b3vMemoryBudget
{
	int64_t geometryBytes;
	int64_t turbulenceBytes;
	int64_t thermalBytes;
	int64_t physicsBytes;
	/// Bridge and system scratch.
	int64_t systemBytes;
	int64_t totalBytes;
} b3vMemoryBudget;

/// Source triangle in anchor space. Front face is counter-clockwise: normal = cross(b - a, c - a).
typedef struct b3vTriangle
{
	b3Vec3 a;
	b3Vec3 b;
	b3Vec3 c;
} b3vTriangle;

B3V_STATIC_ASSERT( sizeof( b3vTriangle ) == 36, "b3vTriangle must be 36 bytes" );

/// Resumable position inside the triangle set of one provider query. Zero-initialize to start a set.
typedef struct b3vTriangleCursor
{
	/// Provider-defined resume state. All zero means the start of the set.
	uint64_t state[4];
	/// Provider-defined revision of the source set. 0 before the first call, never 0 afterwards.
	uint64_t sourceRevision;
	/// In: work units the provider may spend on resumable extraction and validation in this call.
	int32_t workBudget;
	/// Out: work units spent in this call, never more than workBudget (excludes atomic one-time region-start broadphase/sort).
	int32_t workSpent;
	/// Out: true once every triangle of the set has been written.
	bool done;
} b3vTriangleCursor;

B3V_STATIC_ASSERT( sizeof( b3vTriangleCursor ) == 56, "b3vTriangleCursor must be 56 bytes" );

/// Writes the next triangles of the deterministic set overlapping localBounds (anchor space), starting
/// where cursor stopped, and returns the number written (0 to capacity). The provider stops when
/// capacity triangles are written, when cursor->workBudget is spent, or at the end of the set (then it
/// sets cursor->done). Each call recomputes the source revision; when it differs from a nonzero
/// cursor->sourceRevision, the provider restarts the set from its beginning and stores the new revision.
/// Resumable extraction and resume validation are bounded by cursor->workBudget; one-time atomic
/// broadphase/sort/start-fingerprint setup (when starting a fresh region with workBudget >= 1) is exempt
/// and charged as 1 flat unit. When the budget cannot cover setup plus forward progress, it writes nothing,
/// sets workSpent to 0 and leaves the cursor unchanged (a stalled call; standalone callers must raise budget).
typedef int32_t b3vTriangleProviderFcn( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles,
										int32_t capacity, void* context );

/// Returns the wind velocity at an anchor-space position.
typedef b3Vec3 b3vWindSampleFcn( b3Vec3 localPosition, void* context );

/// Bit layout of b3vPackedTriRef::subdiv. See DESIGN_SPEC section 8.1.
#define B3V_TRIREF_DEPTH_MASK 0x0000000Fu
#define B3V_TRIREF_PATH_SHIFT 4u
#define B3V_TRIREF_PATH_MASK 0x0FFFFFF0u
#define B3V_TRIREF_FLAGS_SHIFT 28u
#define B3V_TRIREF_FLAGS_MASK 0xF0000000u
#define B3V_MAX_SUBDIV_DEPTH 12

/// Child codes of a 4-way midpoint subdivision.
#define B3V_TRI_CHILD_CORNER_A 0u
#define B3V_TRI_CHILD_CORNER_B 1u
#define B3V_TRI_CHILD_CORNER_C 2u
#define B3V_TRI_CHILD_CENTER 3u

/// Reference to a source triangle or one of its subdivided descendants. 8 bytes, no vertices.
typedef struct b3vPackedTriRef
{
	/// Index into the Geometry triangle staging buffer.
	uint32_t triIndex;
	/// Bits 0-3 depth, bits 4-27 quadtree path (2 bits per level), bits 28-31 reserved (zero).
	uint32_t subdiv;
} b3vPackedTriRef;

B3V_STATIC_ASSERT( sizeof( b3vPackedTriRef ) == 8, "b3vPackedTriRef must be 8 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vPackedTriRef, triIndex ) == 0, "b3vPackedTriRef layout" );
B3V_STATIC_ASSERT( offsetof( b3vPackedTriRef, subdiv ) == 4, "b3vPackedTriRef layout" );

B3V_INLINE b3vPackedTriRef b3vMakeRootTriRef( uint32_t triIndex )
{
	b3vPackedTriRef ref;
	ref.triIndex = triIndex;
	ref.subdiv = 0u;
	return ref;
}

B3V_INLINE uint32_t b3vTriRefDepth( b3vPackedTriRef ref )
{
	return ref.subdiv & B3V_TRIREF_DEPTH_MASK;
}

/// Child code at level in [1, depth].
B3V_INLINE uint32_t b3vTriRefChildCode( b3vPackedTriRef ref, uint32_t level )
{
	return ( ref.subdiv >> ( B3V_TRIREF_PATH_SHIFT + 2u * ( level - 1u ) ) ) & 3u;
}

/// Appends one subdivision level. The parent depth must be below B3V_MAX_SUBDIV_DEPTH.
B3V_INLINE b3vPackedTriRef b3vTriRefChild( b3vPackedTriRef parent, uint32_t childCode )
{
	uint32_t depth = parent.subdiv & B3V_TRIREF_DEPTH_MASK;
	B3V_ASSERT( depth < (uint32_t)B3V_MAX_SUBDIV_DEPTH && childCode < 4u );
	b3vPackedTriRef child;
	child.triIndex = parent.triIndex;
	child.subdiv = ( parent.subdiv & ~B3V_TRIREF_DEPTH_MASK ) | ( childCode << ( B3V_TRIREF_PATH_SHIFT + 2u * depth ) ) |
				   ( depth + 1u );
	return child;
}

/// 64-bit view for GPU upload: low word triIndex, high word subdiv.
B3V_INLINE uint64_t b3vTriRefToU64( b3vPackedTriRef ref )
{
	return (uint64_t)ref.triIndex | ( (uint64_t)ref.subdiv << 32 );
}

B3V_INLINE b3vPackedTriRef b3vTriRefFromU64( uint64_t bits )
{
	b3vPackedTriRef ref;
	ref.triIndex = (uint32_t)( bits & 0xFFFFFFFFull );
	ref.subdiv = (uint32_t)( bits >> 32 );
	return ref;
}

/// Wind emitter primitive shape.
typedef enum b3vWindShape
{
	b3v_windSphere = 0,
	b3v_windBox = 1,
	b3v_windCone = 2,
	b3v_windCylinder = 3,
	b3v_windShapeCount
} b3vWindShape;

/// Emitter strength falloff over normalized distance.
typedef enum b3vFalloffCurve
{
	b3v_falloffConstant = 0,
	b3v_falloffLinear = 1,
	b3v_falloffSmooth = 2,
	b3v_falloffPower = 3,
	b3v_falloffCurveCount
} b3vFalloffCurve;

/// Emitter flags stored in bits 16-23 of b3vWindEmitter::packedBits.
#define B3V_EMITTER_ACTIVE 0x01u
/// Scales atmospheric wind down inside the emitter instead of adding velocity.
#define B3V_EMITTER_CALM_ZONE 0x02u
/// Never injected into the fluid grid; always added analytically at sample time.
#define B3V_EMITTER_ANALYTIC_ONLY 0x04u
/// Skips the Geometry occlusion factor in analytic evaluation.
#define B3V_EMITTER_IGNORE_OCCLUSION 0x08u

#define B3V_EMITTER_SHAPE_SHIFT 0u
#define B3V_EMITTER_FALLOFF_SHIFT 8u
#define B3V_EMITTER_FLAGS_SHIFT 16u
#define B3V_EMITTER_BYTE_MASK 0xFFu

/// GPU-uploadable wind emitter record. 80 bytes. Anchor space.
/// Local frame: rotation maps local axes to anchor space; local +Y is the emitter axis.
typedef struct b3vWindEmitter
{
	/// Sphere/box/cylinder center, or cone apex.
	b3Vec3 position;
	/// Sphere radius, cylinder radius, cone radius at its far end.
	float radius;
	b3Quat rotation;
	/// Box half extents. Cylinder: y is half height. Cone: y is length along +Y.
	b3Vec3 halfExtents;
	/// Speed along local +Y (meters per second).
	float axialSpeed;
	/// Speed away from the center (sphere, box) or the axis (cone, cylinder). Negative pulls inward.
	float radialSpeed;
	/// Tangential speed counter-clockwise about local +Y.
	float swirlSpeed;
	/// Noise amplitude relative to the local speed, in [0, 1].
	float turbulence;
	/// Noise spatial frequency (1 / meters).
	float turbulenceFrequency;
	/// Normalized distance where falloff starts, in [0, 1).
	float innerFraction;
	/// Exponent for b3v_falloffPower.
	float falloffExponent;
	/// Overall multiplier, animated by the game for fades.
	float intensity;
	/// Bits 0-7 shape, 8-15 falloff curve, 16-23 flags, 24-31 reserved (zero).
	uint32_t packedBits;
} b3vWindEmitter;

B3V_STATIC_ASSERT( sizeof( b3vWindEmitter ) == 80, "b3vWindEmitter must be 80 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, position ) == 0, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, radius ) == 12, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, rotation ) == 16, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, halfExtents ) == 32, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, axialSpeed ) == 44, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, radialSpeed ) == 48, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, swirlSpeed ) == 52, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, turbulence ) == 56, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, turbulenceFrequency ) == 60, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, innerFraction ) == 64, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, falloffExponent ) == 68, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, intensity ) == 72, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, packedBits ) == 76, "b3vWindEmitter layout" );

B3V_INLINE uint32_t b3vPackEmitterBits( b3vWindShape shape, b3vFalloffCurve falloff, uint32_t flags )
{
	return ( (uint32_t)shape & B3V_EMITTER_BYTE_MASK ) | ( ( (uint32_t)falloff & B3V_EMITTER_BYTE_MASK ) << 8u ) |
		   ( ( flags & B3V_EMITTER_BYTE_MASK ) << 16u );
}

B3V_INLINE b3vWindShape b3vEmitterShape( const b3vWindEmitter* emitter )
{
	return (b3vWindShape)( ( emitter->packedBits >> B3V_EMITTER_SHAPE_SHIFT ) & B3V_EMITTER_BYTE_MASK );
}

B3V_INLINE b3vFalloffCurve b3vEmitterFalloff( const b3vWindEmitter* emitter )
{
	return (b3vFalloffCurve)( ( emitter->packedBits >> B3V_EMITTER_FALLOFF_SHIFT ) & B3V_EMITTER_BYTE_MASK );
}

B3V_INLINE uint32_t b3vEmitterFlags( const b3vWindEmitter* emitter )
{
	return ( emitter->packedBits >> B3V_EMITTER_FLAGS_SHIFT ) & B3V_EMITTER_BYTE_MASK;
}

/// Procedural collider primitive kinds.
typedef enum b3vColliderType
{
	b3v_colliderSphere = 0,
	b3v_colliderCapsule = 1,
	b3v_colliderBox = 2,
	b3v_colliderTypeCount
} b3vColliderType;

/// Collider acts as a wind occluder in Turbulence.
#define B3V_COLLIDER_OCCLUDES_WIND 0x00000001u
/// Collider pushes Tiny Physics particles.
#define B3V_COLLIDER_PUSHES_PARTICLES 0x00000002u
/// Static thin geometry routed around the SDF (for example roof boards).
#define B3V_COLLIDER_THIN_STATIC 0x00000004u
#define B3V_COLLIDER_DEFAULT_FLAGS ( B3V_COLLIDER_OCCLUDES_WIND | B3V_COLLIDER_PUSHES_PARTICLES )

/// Dynamic or thin collider in anchor space. 80 bytes.
/// Sphere: radius = halfExtents.x. Capsule: radius = halfExtents.x, segment along local Y in
/// [-halfExtents.y, +halfExtents.y]. Box: halfExtents.
typedef struct b3vDynamicCollider
{
	b3Vec3 center;
	/// b3vColliderType.
	uint32_t type;
	b3Quat rotation;
	b3Vec3 halfExtents;
	/// B3V_COLLIDER_* bits.
	uint32_t flags;
	b3Vec3 linearVelocity;
	b3Vec3 angularVelocity;
	/// Opaque application value (the bridge stores b3StoreShapeId).
	uint64_t tag;
} b3vDynamicCollider;

B3V_STATIC_ASSERT( sizeof( b3vDynamicCollider ) == 80, "b3vDynamicCollider must be 80 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, center ) == 0, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, type ) == 12, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, rotation ) == 16, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, halfExtents ) == 32, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, flags ) == 44, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, linearVelocity ) == 48, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, angularVelocity ) == 60, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, tag ) == 72, "b3vDynamicCollider layout" );

/// Debug draw category flags for b3vDebugDraw::flags.
#define B3V_DRAW_GEOMETRY_BLOCKS 0x00000001u
#define B3V_DRAW_SDF_SURFACE 0x00000002u
#define B3V_DRAW_OCCLUSION 0x00000004u
#define B3V_DRAW_COLLIDERS 0x00000008u
#define B3V_DRAW_BUILD_QUEUE 0x00000010u
#define B3V_DRAW_WIND_FIELD 0x00000020u
#define B3V_DRAW_PRESSURE 0x00000040u
#define B3V_DRAW_INJECTION_MASK 0x00000080u
#define B3V_DRAW_EMITTERS 0x00000100u
#define B3V_DRAW_INDOOR_VOLUMES 0x00000200u
#define B3V_DRAW_THERMAL_NODES 0x00000400u
#define B3V_DRAW_THERMAL_LINKS 0x00000800u
#define B3V_DRAW_PARTICLES 0x00001000u
#define B3V_DRAW_PARTICLE_CONTACTS 0x00002000u

/// Debug draw adapter, independent of b3DebugDraw. Colors are 0xRRGGBB.
/// Any function pointer may be NULL, which skips that primitive kind.
typedef struct b3vDebugDraw
{
	void ( *drawSegmentFcn )( b3Pos p1, b3Pos p2, uint32_t color, void* context );
	void ( *drawPointFcn )( b3Pos p, float size, uint32_t color, void* context );
	void ( *drawArrowFcn )( b3Pos from, b3Pos to, uint32_t color, void* context );
	void ( *drawBoxFcn )( b3Pos center, b3Quat rotation, b3Vec3 halfExtents, uint32_t color, void* context );
	void ( *drawSphereFcn )( b3Pos center, float radius, uint32_t color, void* context );
	void ( *drawCapsuleFcn )( b3Pos p1, b3Pos p2, float radius, uint32_t color, void* context );
	void* context;
	/// Only content within cullRadius of cullCenter is drawn.
	b3Pos cullCenter;
	float cullRadius;
	/// B3V_DRAW_* bits.
	uint32_t flags;
	/// Upper bound on primitives emitted per module per draw call.
	int32_t maxPrimitives;
} b3vDebugDraw;

/// NULL callbacks, cullRadius 48 m, no flags, maxPrimitives 20000.
B3V_API b3vDebugDraw b3vDefaultDebugDraw( void );

typedef struct b3vGeometryStats
{
	int32_t allocatedBlocks;
	int32_t blockCapacity;
	int32_t queuedRegions;
	int32_t regionsProcessed;
	int32_t trianglesProcessed;
	int32_t leafTriangles;
	/// Regions that exceeded maxTrianglesPerRegion (cumulative).
	int32_t truncatedRegions;
	/// Region slices gathered as a continuation of an earlier frame (cumulative).
	int32_t continuedSlices;
	/// Active regions restarted because the source revision changed (cumulative).
	int32_t regionRestarts;
	/// Provider work units reported via cursor->workSpent in the last step, at most maxGatherWorkPerFrame.
	int32_t gatherWork;
	/// Touched regions not stored because the block pool was empty (cumulative).
	int32_t blockOverflows;
	int32_t colliderCount;
	int32_t colliderOverflows;
	int64_t samplesEvaluated;
	float stepMilliseconds;
	int64_t byteCount;
} b3vGeometryStats;

typedef struct b3vTurbulenceStats
{
	int32_t cellCount;
	int32_t solidCells;
	int32_t indoorCells;
	int32_t activeEmitters;
	int32_t pressureIterations;
	float maxSpeed;
	/// RMS divergence of the stored MAC faces before and after the pressure solve (Section 10.12).
	float divergenceInitial;
	float divergenceResidual;
	float meanInjectionWeight;
	float stepMilliseconds;
	bool simulationEnabled;
	int64_t byteCount;
} b3vTurbulenceStats;

typedef struct b3vThermalStats
{
	int32_t nodeCount;
	int32_t linkCount;
	int32_t idleCount;
	int32_t heatingCount;
	int32_t burningCount;
	int32_t burnedOutCount;
	int32_t eventCount;
	int32_t droppedEvents;
	float stepMilliseconds;
	int64_t byteCount;
} b3vThermalStats;

typedef struct b3vPhysicsStats
{
	int32_t particleCount;
	int32_t restingCount;
	int32_t terrainContacts;
	int32_t colliderContacts;
	int32_t particleContacts;
	int32_t wakeUps;
	int32_t removedCount;
	float stepMilliseconds;
	int64_t byteCount;
} b3vPhysicsStats;

typedef struct b3vSystemStats
{
	b3vGeometryStats geometry;
	b3vTurbulenceStats turbulence;
	b3vThermalStats thermal;
	b3vPhysicsStats physics;
	b3vMemoryBudget memory;
	float stepMilliseconds;
} b3vSystemStats;

#ifdef __cplusplus
}
#endif
```

`stepMilliseconds` uses `b3GetTicks` / `b3GetMilliseconds` from `box3d/base.h`. Timing values never influence simulation results.

### 7.3 `vortexel_geometry.h`

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_types.h"

#define B3V_GEOMETRY_HEADER 1

/// Interior voxels per block axis.
#define B3V_BLOCK_INTERIOR 7
/// Stored samples per block axis (interior + 1 halo).
#define B3V_BLOCK_SIZE 8
#define B3V_BLOCK_SAMPLE_COUNT 512
#define B3V_BLOCK_INTERIOR_COUNT 343
#define B3V_OCCLUSION_SUBDIV 2
#define B3V_BLOCK_OCCLUSION_INTERIOR 14
#define B3V_BLOCK_OCCLUSION_SIZE 16
#define B3V_BLOCK_OCCLUSION_INTERIOR_COUNT 2744
#define B3V_BLOCK_OCCLUSION_WORDS 64
#define B3V_OCCLUSION_HALO_START 14
/// Short-range SDF half band in voxels.
#define B3V_SDF_BAND_VOXELS 2.0f
/// Code for a sample that no triangle reached. Decodes to +band.
#define B3V_SDF_UNSET 0u
#define B3V_SDF_ZERO_CODE 128
#define B3V_SDF_CODES_PER_VOXEL 63.5f
#define B3V_NULL_BLOCK ( -1 )
#define B3V_MAX_RAY_STEPS 4096

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vGeometry b3vGeometry;

/// Geometry module definition. Defaults reproduce 224 x 112 x 224 m at 0.5 m.
typedef struct b3vGeometryDef
{
	/// Lattice origin: grid point (0,0,0) in absolute voxel coordinates.
	b3Pos anchor;
	/// Voxel edge length. Default 0.5.
	float voxelSize;
	/// Window size in voxels. Each must be a positive multiple of 7. Default 448, 224, 448.
	int32_t voxelCountX;
	int32_t voxelCountY;
	int32_t voxelCountZ;
	/// SDF block pool capacity. Default 32768.
	int32_t blockCapacity;
	/// Source triangle staging capacity per frame. Default 16384.
	int32_t triangleStagingCapacity;
	/// Frame-spreading budgets. Defaults 1000 and 4000.
	int32_t maxRegionsPerFrame;
	int32_t maxTrianglesPerFrame;
	/// Safety limit on the triangles of one region; triangles past it are dropped and counted in
	/// truncatedRegions. Regions below it are never truncated. Default 65536.
	int32_t maxTrianglesPerRegion;
	/// Resumable provider work units (Section 9.6) per frame on gathering (excludes one-time atomic broadphase start). Default 65536.
	int32_t maxGatherWorkPerFrame;
	/// A ref is subdivided while its clipped sample box holds more samples than this. Default 48.
	int32_t subdivSampleThreshold;
	/// Default 6, at most B3V_MAX_SUBDIV_DEPTH.
	int32_t maxSubdivDepth;
	/// Validated but unused since occlusion is tested directly against triangles. Default 0.25.
	float occlusionBias;
	/// The window scrolls once the focus block drifts this many blocks from the window center. Default 2.
	int32_t recenterBlocks;
	/// Dynamic collider capacity. Default 1024.
	int32_t colliderCapacity;
	/// Collider spatial hash. Defaults 4096 buckets, 8192 entries, 256 overflow, 4 m cells.
	int32_t colliderBucketCount;
	int32_t colliderEntryCapacity;
	int32_t colliderOverflowCapacity;
	float colliderCellSize;
	/// Collider boxes are inflated by this margin so point queries find contacts within it. Default 1.0.
	float colliderQueryMargin;
	/// true: regions entering the window are queued automatically. false: manual AABB build only.
	bool autoBuild;
	/// Source of static triangles. May be NULL (no rasterization).
	b3vTriangleProviderFcn* triangleProvider;
	void* triangleProviderContext;
	b3vTaskSystem taskSystem;
	int32_t internalValue;
} b3vGeometryDef;

/// Eight trilinear corner samples around a point. Corner k = cx + 2 * cy + 4 * cz.
typedef struct b3vSdfCell
{
	/// Corner distances in meters.
	float distances[8];
	/// Position inside the cell in [0, 1)^3.
	b3Vec3 fraction;
	/// Anchor-space position of corner 0.
	b3Vec3 cellMin;
	/// false when no corner came from an allocated block; distances are then +band.
	bool allocated;
} b3vSdfCell;

/// Ray hit against the Hi-Res Occlusion grid.
typedef struct b3vRayHit
{
	b3Vec3 point;
	/// Axis-aligned face normal of the entered voxel.
	b3Vec3 normal;
	float fraction;
	int32_t voxelX;
	int32_t voxelY;
	int32_t voxelZ;
	bool hit;
} b3vRayHit;

/// Flat buffers for GPU upload. Pointers stay valid until the next mutating call.
typedef struct b3vGeometryBufferView
{
	/// Slot to pool index (or B3V_NULL_BLOCK). blockCountX * blockCountY * blockCountZ entries.
	const int32_t* blockIndexTable;
	/// Interior occluded sub-voxel count per slot (0-2744).
	const uint16_t* blockOccupancy;
	/// blockCapacity * 512 codes. Sample (lx, ly, lz) at (lz * 8 + ly) * 8 + lx.
	const uint8_t* sdfPool;
	/// blockCapacity * 64 words. Bit index (oz * 16 + oy) * 16 + ox, word index >> 6, bit index & 63.
	const uint64_t* occlusionPool;
	int32_t blockCountX;
	int32_t blockCountY;
	int32_t blockCountZ;
	int32_t blockCapacity;
	/// Absolute block coordinate of the window minimum corner.
	int32_t windowMinBlockX;
	int32_t windowMinBlockY;
	int32_t windowMinBlockZ;
	float voxelSize;
	const b3vDynamicCollider* colliders;
	int32_t colliderCount;
} b3vGeometryBufferView;

B3V_API b3vGeometryDef b3vDefaultGeometryDef( void );

/// Exact bytes b3vGeometry_Create allocates for def.
B3V_API int64_t b3vComputeGeometryMemory( const b3vGeometryDef* def );

/// Returns NULL when def is invalid.
B3V_API b3vGeometry* b3vGeometry_Create( const b3vGeometryDef* def );
B3V_API void b3vGeometry_Destroy( b3vGeometry* geometry );

/// Scrolls the window around focus, then processes queued regions within the frame budgets.
B3V_API void b3vGeometry_Step( b3vGeometry* geometry, b3Pos focus );

/// Queues every region overlapping localBounds (anchor space). Works in both build modes.
B3V_API void b3vGeometry_RequestBuild( b3vGeometry* geometry, b3AABB localBounds );

/// Queues every region in the window.
B3V_API void b3vGeometry_RequestFullBuild( b3vGeometry* geometry );

/// Frees all blocks and clears the queue.
B3V_API void b3vGeometry_Clear( b3vGeometry* geometry );

B3V_API void b3vGeometry_EnableAutoBuild( b3vGeometry* geometry, bool flag );

/// true when no region is queued and no region is partially gathered.
B3V_API bool b3vGeometry_IsBuildComplete( const b3vGeometry* geometry );

/// Replaces the collider set. Colliders beyond capacity are dropped and counted.
B3V_API void b3vGeometry_SetColliders( b3vGeometry* geometry, const b3vDynamicCollider* colliders, int32_t count );

B3V_API const b3vDynamicCollider* b3vGeometry_GetColliders( const b3vGeometry* geometry, int32_t* count );

/// Candidate colliders whose inflated bounds contain localPosition, in ascending index order.
/// Writes up to capacity indices and returns the total candidate count.
B3V_API int32_t b3vGeometry_QueryCollidersAtPoint( const b3vGeometry* geometry, b3Vec3 localPosition, int32_t* indices,
												   int32_t capacity );

B3V_API int32_t b3vGeometry_QueryCollidersInAABB( const b3vGeometry* geometry, b3AABB localBounds, int32_t* indices,
												  int32_t capacity );

/// Trilinear short-range SDF in meters. Corners in unallocated blocks or outside the window read +band
/// meters (Section 9.2 neighbor fallback).
B3V_API float b3vGeometry_SampleSdf( const b3vGeometry* geometry, b3Vec3 localPosition );

/// Loads the 8 corners of the cell containing localPosition. Returns cell->allocated.
B3V_API bool b3vGeometry_SampleSdfCell( const b3vGeometry* geometry, b3Vec3 localPosition, b3vSdfCell* cell );

/// Edge length of one occlusion sub-voxel (voxelSize / 2).
B3V_API float b3vGeometry_GetOcclusionVoxelSize( const b3vGeometry* geometry );

/// Hi-Res Occlusion bit of an absolute sub-voxel. Outside the window or unallocated is false.
B3V_API bool b3vGeometry_IsOccluded( const b3vGeometry* geometry, int32_t voxelX, int32_t voxelY, int32_t voxelZ );

/// Occlusion of the sub-voxel containing localPosition.
B3V_API bool b3vGeometry_IsOccludedAt( const b3vGeometry* geometry, b3Vec3 localPosition );

/// Occluded sub-voxels in the half-open box [v, v + count) of absolute sub-voxels.
B3V_API int32_t b3vGeometry_CountOccludedPoints( const b3vGeometry* geometry, int32_t voxelX, int32_t voxelY,
												 int32_t voxelZ, int32_t countX, int32_t countY, int32_t countZ );

/// Interior occupancy (0-2744) of an absolute block. Outside the window or unallocated is 0.
B3V_API int32_t b3vGeometry_GetBlockOccupancy( const b3vGeometry* geometry, int32_t blockX, int32_t blockY,
											   int32_t blockZ );

/// Occupancy summed over the 3x3x3 blocks around the block containing localPosition, divided by 27 * 2744.
B3V_API float b3vGeometry_GetTerrainComplexity( const b3vGeometry* geometry, b3Vec3 localPosition );

/// DDA ray cast against Hi-Res Occlusion. translation is the full ray; at most B3V_MAX_RAY_STEPS sub-voxels.
B3V_API b3vRayHit b3vGeometry_Raycast( const b3vGeometry* geometry, b3Vec3 localOrigin, b3Vec3 translation );

/// Signed distance from localPosition to a collider surface; normal points outward.
B3V_API float b3vColliderSignedDistance( const b3vDynamicCollider* collider, b3Vec3 localPosition, b3Vec3* normal );

/// Velocity of the collider material point at localPosition (rigid motion).
B3V_API b3Vec3 b3vColliderPointVelocity( const b3vDynamicCollider* collider, b3Vec3 localPosition );

/// Anchor-space bounds of a collider (not inflated).
B3V_API b3AABB b3vColliderBounds( const b3vDynamicCollider* collider );

B3V_API b3vDynamicCollider b3vMakeSphereCollider( b3Vec3 center, float radius );
B3V_API b3vDynamicCollider b3vMakeCapsuleCollider( b3Vec3 center, b3Quat rotation, float radius, float halfHeight );
B3V_API b3vDynamicCollider b3vMakeBoxCollider( b3Vec3 center, b3Quat rotation, b3Vec3 halfExtents );

/// Integer barycentric corners of a ref. corners[i] holds the weights of source vertices (a, b, c)
/// for sub-triangle vertex i; each row sums to *scale = 1 << depth.
B3V_API void b3vDecodeTriRefBarycentric( b3vPackedTriRef ref, int32_t corners[3][3], int32_t* scale );

/// Sub-triangle of ref against its source triangle.
B3V_API b3vTriangle b3vDecodeTriRef( b3vPackedTriRef ref, const b3vTriangle* source );

/// Distance in voxels to a code. NaN maps to unset.
B3V_INLINE uint8_t b3vEncodeSdf( float distanceVoxels )
{
	if ( distanceVoxels != distanceVoxels )
	{
		return (uint8_t)B3V_SDF_UNSET;
	}
	float q = floorf( distanceVoxels * B3V_SDF_CODES_PER_VOXEL + 0.5f );
	q = b3vClampFloat( q, -127.0f, 127.0f );
	return (uint8_t)( B3V_SDF_ZERO_CODE + (int32_t)q );
}

/// Code to distance in voxels. Unset decodes to +band.
B3V_INLINE float b3vDecodeSdf( uint8_t code )
{
	if ( code == B3V_SDF_UNSET )
	{
		return B3V_SDF_BAND_VOXELS;
	}
	return (float)( (int32_t)code - B3V_SDF_ZERO_CODE ) * ( 1.0f / B3V_SDF_CODES_PER_VOXEL );
}

B3V_INLINE int32_t b3vBlockSampleIndex( int32_t lx, int32_t ly, int32_t lz )
{
	return ( lz * B3V_BLOCK_SIZE + ly ) * B3V_BLOCK_SIZE + lx;
}

B3V_INLINE int32_t b3vBlockOcclusionBitIndex( int32_t ox, int32_t oy, int32_t oz )
{
	return ( oz * B3V_BLOCK_OCCLUSION_SIZE + oy ) * B3V_BLOCK_OCCLUSION_SIZE + ox;
}

B3V_INLINE uint32_t b3vBlockOcclusionRow( const uint64_t* words, int32_t oy, int32_t oz )
{
	int32_t bit = b3vBlockOcclusionBitIndex( 0, oy, oz );
	return (uint32_t)( words[bit >> 6] >> ( bit & 63 ) ) & 0xFFFFu;
}

B3V_API b3vGeometryBufferView b3vGeometry_GetBufferView( const b3vGeometry* geometry );
B3V_API b3vGeometryStats b3vGeometry_GetStats( const b3vGeometry* geometry );
B3V_API b3Pos b3vGeometry_GetAnchor( const b3vGeometry* geometry );
B3V_API float b3vGeometry_GetVoxelSize( const b3vGeometry* geometry );
B3V_API void b3vGeometry_Draw( const b3vGeometry* geometry, const b3vDebugDraw* draw );

#ifdef __cplusplus
}
#endif
```

`b3vDefaultGeometryDef` values:

| Field | Default |
|---|---|
| `anchor` | `b3Pos_zero` |
| `voxelSize` | `0.5f` |
| `voxelCountX/Y/Z` | `448, 224, 448` |
| `blockCapacity` | `32768` |
| `triangleStagingCapacity` | `16384` |
| `maxRegionsPerFrame` / `maxTrianglesPerFrame` | `1000` / `4000` |
| `maxTrianglesPerRegion` | `65536` |
| `maxGatherWorkPerFrame` | `65536` |
| `subdivSampleThreshold` / `maxSubdivDepth` | `48` / `6` |
| `occlusionBias` | `0.25f` |
| `recenterBlocks` | `2` |
| `colliderCapacity` | `1024` |
| collider hash | `4096` buckets, `8192` entries, `256` overflow, `4.0f` m cells, `1.0f` m query margin |
| `autoBuild` | `true` |
| `triangleProvider` / context | `NULL` / `NULL` |
| `taskSystem` | `b3vDefaultTaskSystem()` |

Validation in `b3vGeometry_Create` (return `NULL` on failure): `voxelSize > 0`; counts `> 0` and multiples of 7; `blockCapacity` in `[1, blockCountX * blockCountY * blockCountZ]`; `maxRegionsPerFrame >= 1`; `maxTrianglesPerFrame >= 1`; `maxTrianglesPerRegion >= 1`; `maxGatherWorkPerFrame >= 1`; `triangleStagingCapacity >= maxTrianglesPerFrame`; `maxSubdivDepth` in `[0, 12]`; bucket counts are powers of two; `taskSystem.workerCount` in `[1, 64]`.

### 7.4 `vortexel_turbulence.h`

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_geometry.h"

#define B3V_TURBULENCE_HEADER 1

/// Cell flag bits in b3vTurbulenceBufferView::cellFlags.
#define B3V_CELL_SOLID 0x01u
#define B3V_CELL_INDOOR 0x02u
#define B3V_CELL_BOUNDARY 0x04u
#define B3V_CELL_COLLIDER 0x08u

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vTurbulence b3vTurbulence;

/// Generational emitter handle. index1 is slot + 1; zero is null.
typedef struct b3vWindEmitterId
{
	int32_t index1;
	uint16_t generation;
	uint16_t padding;
} b3vWindEmitterId;

static const b3vWindEmitterId b3v_nullEmitterId = { 0, 0, 0 };

/// Emitter creation parameters. World position; converted to anchor space on creation.
typedef struct b3vWindEmitterDef
{
	b3Pos position;
	b3Quat rotation;
	b3vWindShape shape;
	float radius;
	b3Vec3 halfExtents;
	float axialSpeed;
	float radialSpeed;
	float swirlSpeed;
	float turbulence;
	float turbulenceFrequency;
	float innerFraction;
	float falloffExponent;
	float intensity;
	b3vFalloffCurve falloff;
	/// B3V_EMITTER_* bits. B3V_EMITTER_ACTIVE is forced on at creation.
	uint32_t flags;
	/// Seconds until automatic destruction. Zero or negative lives until destroyed.
	float lifetime;
	int32_t internalValue;
} b3vWindEmitterDef;

/// Oriented box that suppresses atmospheric wind (world position).
typedef struct b3vIndoorVolumeDef
{
	b3Pos center;
	b3Quat rotation;
	b3Vec3 halfExtents;
	/// Distance outside the box over which the indoor weight fades from 1 to 0.
	float blendDistance;
} b3vIndoorVolumeDef;

/// Stored indoor volume in anchor space. 48 bytes.
typedef struct b3vIndoorVolume
{
	b3Vec3 center;
	float blendDistance;
	b3Quat rotation;
	b3Vec3 halfExtents;
	uint32_t flags;
} b3vIndoorVolume;

B3V_STATIC_ASSERT( sizeof( b3vIndoorVolume ) == 48, "b3vIndoorVolume must be 48 bytes" );

typedef struct b3vTurbulenceDef
{
	b3Pos anchor;
	/// Read-only occlusion source. May be NULL.
	const b3vGeometry* geometry;
	/// false allocates no grid and runs analytic fallback only.
	bool enableSimulation;
	/// Cell edge. With geometry it must be an integer multiple of the voxel size. Default 1.0.
	float cellSize;
	/// Default 64, 32, 64.
	int32_t cellCountX;
	int32_t cellCountY;
	int32_t cellCountZ;
	/// Grid shifts once focus drifts this many cells from the grid center. Default 4.
	int32_t recenterCells;
	/// Red-black Gauss-Seidel iterations. Default 20.
	int32_t pressureIterations;
	/// Successive over-relaxation factor in [1, 1.9]. Default 1.0.
	float pressureRelaxation;
	/// Vorticity confinement epsilon. Default 0.35.
	float vorticityStrength;
	/// Linear velocity damping (1/s). Default 0.05.
	float velocityDamping;
	/// Larger steps are clamped. Default 1/30.
	float maxTimeStep;
	/// Column coverage at or above which a cell is solid (Section 10.4). Default 0.5.
	float solidThreshold;
	/// Relaxation rate toward global wind (1/s). Default 1.5.
	float injectionRate;
	/// Terrain complexity mask smoothstep edges. Defaults 0.01, 0.06.
	float complexityLow;
	float complexityHigh;
	/// Normalized pressure mask smoothstep edges. Defaults 0.1, 0.5.
	float pressureMaskLow;
	float pressureMaskHigh;
	/// Floor on the wind speed used to normalize pressure. Default 0.5 m/s.
	float minMaskWindSpeed;
	/// Width of the blend band at the domain edge, in cells. Default 4.
	int32_t blendCells;
	/// Fallback multiplier on atmospheric wind. Default 0.85.
	float fallbackAttenuation;
	/// Fallback emitter range expansion. Default 1.15.
	float fallbackRangeScale;
	/// Strength of the complexity mask in fallback evaluation. Default 0.7.
	float fallbackOcclusionStrength;
	/// Emitter relaxation rate inside the grid (1/s). Default 8.
	float emitterCoupling;
	/// Atmospheric wind. Default zero.
	b3Vec3 globalWind;
	/// Default 1024.
	int32_t emitterCapacity;
	/// Emitter hash. Defaults 4096 buckets, 16384 entries, 8 m cells, 64 cells per emitter.
	int32_t emitterBucketCount;
	int32_t emitterEntryCapacity;
	float emitterCellSize;
	int32_t maxCellsPerEmitter;
	/// Default 256.
	int32_t indoorVolumeCapacity;
	/// Indoor hash. Defaults 1024 buckets, 4096 entries, 8 m cells.
	int32_t indoorBucketCount;
	int32_t indoorEntryCapacity;
	float indoorCellSize;
	/// Seed of the emitter noise.
	uint32_t noiseSeed;
	b3vTaskSystem taskSystem;
	int32_t internalValue;
} b3vTurbulenceDef;

/// Flat buffers for GPU upload. Pointers stay valid until the next mutating call.
typedef struct b3vTurbulenceBufferView
{
	/// cellCount entries, index x + cellCountX * (y + cellCountY * z). NULL without simulation.
	/// Cell-centered average of the projected MAC faces.
	const b3Vec3* velocity;
	/// Staggered MAC face velocities (Section 10.1). NULL without simulation.
	/// faceX: (cellCountX + 1) * cellCountY * cellCountZ, index x + (cellCountX + 1) * (y + cellCountY * z).
	/// faceY: cellCountX * (cellCountY + 1) * cellCountZ, index x + cellCountX * (y + (cellCountY + 1) * z).
	/// faceZ: cellCountX * cellCountY * (cellCountZ + 1), index x + cellCountX * (y + cellCountY * z).
	const float* faceX;
	const float* faceY;
	const float* faceZ;
	const float* pressure;
	const float* injectionWeight;
	const uint8_t* cellFlags;
	/// Velocity of the solid covering each cell; zero for fluid and terrain cells.
	const b3Vec3* solidVelocity;
	/// Occluded fraction * 255.
	const uint8_t* occlusion;
	int32_t cellCountX;
	int32_t cellCountY;
	int32_t cellCountZ;
	/// Absolute cell coordinate of cell (0,0,0).
	int32_t originCellX;
	int32_t originCellY;
	int32_t originCellZ;
	float cellSize;
	/// Emitter slots (inactive slots have zero flags).
	const b3vWindEmitter* emitters;
	int32_t emitterSlotCount;
	/// CSR emitter hash: bucket b holds entries [bucketStart[b], bucketStart[b + 1]).
	const int32_t* emitterBucketStart;
	const int32_t* emitterEntries;
	int32_t emitterBucketCount;
	float emitterCellSize;
	/// Emitters too large for the hash; always evaluated.
	const int32_t* emitterOverflow;
	int32_t emitterOverflowCount;
	const b3vIndoorVolume* indoorVolumes;
	int32_t indoorVolumeCount;
	b3Vec3 globalWind;
	float fallbackAttenuation;
	float fallbackRangeScale;
	float time;
	int32_t blendCells;
	bool simulationEnabled;
} b3vTurbulenceBufferView;

B3V_API b3vTurbulenceDef b3vDefaultTurbulenceDef( void );
B3V_API int64_t b3vComputeTurbulenceMemory( const b3vTurbulenceDef* def );
B3V_API b3vTurbulence* b3vTurbulence_Create( const b3vTurbulenceDef* def );
B3V_API void b3vTurbulence_Destroy( b3vTurbulence* turbulence );

/// Recenters, rebuilds masks, injects wind and emitters, advects and projects.
B3V_API void b3vTurbulence_Step( b3vTurbulence* turbulence, b3Pos focus, float timeStep );

B3V_API void b3vTurbulence_SetGlobalWind( b3vTurbulence* turbulence, b3Vec3 wind );
B3V_API b3Vec3 b3vTurbulence_GetGlobalWind( const b3vTurbulence* turbulence );

/// Ignored when the module was created without simulation.
B3V_API void b3vTurbulence_EnableSimulation( b3vTurbulence* turbulence, bool flag );
B3V_API bool b3vTurbulence_IsSimulationEnabled( const b3vTurbulence* turbulence );

B3V_API b3vWindEmitterDef b3vDefaultWindEmitterDef( void );
B3V_API b3vWindEmitterId b3vTurbulence_CreateEmitter( b3vTurbulence* turbulence, const b3vWindEmitterDef* def );
B3V_API void b3vTurbulence_DestroyEmitter( b3vTurbulence* turbulence, b3vWindEmitterId id );
B3V_API bool b3vTurbulence_IsEmitterValid( const b3vTurbulence* turbulence, b3vWindEmitterId id );
B3V_API void b3vTurbulence_SetEmitterTransform( b3vTurbulence* turbulence, b3vWindEmitterId id, b3Pos position,
											   b3Quat rotation );
B3V_API void b3vTurbulence_SetEmitterIntensity( b3vTurbulence* turbulence, b3vWindEmitterId id, float intensity );
B3V_API b3vWindEmitter b3vTurbulence_GetEmitter( const b3vTurbulence* turbulence, b3vWindEmitterId id );

/// Builds an emitter record from a definition (anchor applied).
B3V_API b3vWindEmitter b3vMakeWindEmitter( b3Pos anchor, const b3vWindEmitterDef* def );

/// Analytic velocity of one emitter at an anchor-space point. rangeScale expands the shape.
B3V_API b3Vec3 b3vEvaluateWindEmitter( const b3vWindEmitter* emitter, b3Vec3 localPosition, float time,
									   float rangeScale, uint32_t noiseSeed );

/// Normalized falloff weight in [0, 1] of one emitter at a point (0 outside).
B3V_API float b3vWindEmitterWeight( const b3vWindEmitter* emitter, b3Vec3 localPosition, float rangeScale );

/// Anchor-space bounds of an emitter scaled by rangeScale.
B3V_API b3AABB b3vWindEmitterBounds( const b3vWindEmitter* emitter, float rangeScale );

/// Replaces all indoor volumes. Excess volumes beyond capacity are dropped.
B3V_API void b3vTurbulence_SetIndoorVolumes( b3vTurbulence* turbulence, const b3vIndoorVolumeDef* volumes, int32_t count );

/// 1 inside an indoor volume, fading to 0 across its blend distance.
B3V_API float b3vTurbulence_GetIndoorWeight( const b3vTurbulence* turbulence, b3Vec3 localPosition );

/// Final wind at an anchor-space point: simulation, fallback and analytic emitters blended.
B3V_API b3Vec3 b3vTurbulence_SampleWind( const b3vTurbulence* turbulence, b3Vec3 localPosition );

B3V_API void b3vTurbulence_SampleWindBatch( const b3vTurbulence* turbulence, const b3Vec3* localPositions, b3Vec3* winds,
											int32_t count );

/// Analytic fallback only (no grid contribution).
B3V_API b3Vec3 b3vTurbulence_SampleFallbackWind( const b3vTurbulence* turbulence, b3Vec3 localPosition );

/// Global wind injection weight of the cell containing localPosition (1 outside the grid).
B3V_API float b3vTurbulence_SampleInjectionWeight( const b3vTurbulence* turbulence, b3Vec3 localPosition );

/// Pressure of the cell containing localPosition (0 outside the grid).
B3V_API float b3vTurbulence_SamplePressure( const b3vTurbulence* turbulence, b3Vec3 localPosition );

B3V_API b3vTurbulenceBufferView b3vTurbulence_GetBufferView( const b3vTurbulence* turbulence );
B3V_API b3vTurbulenceStats b3vTurbulence_GetStats( const b3vTurbulence* turbulence );
B3V_API b3Pos b3vTurbulence_GetAnchor( const b3vTurbulence* turbulence );
B3V_API float b3vTurbulence_GetTime( const b3vTurbulence* turbulence );
B3V_API void b3vTurbulence_Draw( const b3vTurbulence* turbulence, const b3vDebugDraw* draw );

#ifdef __cplusplus
}
#endif
```

`b3vDefaultTurbulenceDef` values are the "Default" values in the doc comments above, plus `anchor = b3Pos_zero`, `geometry = NULL`, `enableSimulation = true`, `noiseSeed = 0x5EED1234u`, `taskSystem = b3vDefaultTaskSystem()`.

`b3vDefaultWindEmitterDef` values: `position = b3Pos_zero`, `rotation = b3Quat_identity`, `shape = b3v_windSphere`, `radius = 4`, `halfExtents = (2, 2, 2)`, `axialSpeed = 0`, `radialSpeed = 5`, `swirlSpeed = 0`, `turbulence = 0.2`, `turbulenceFrequency = 0.25`, `innerFraction = 0.25`, `falloffExponent = 2`, `intensity = 1`, `falloff = b3v_falloffSmooth`, `flags = B3V_EMITTER_ACTIVE`, `lifetime = 0`.

Validation: cell counts in `[4, 256]`; `cellSize > 0`; when `geometry != NULL`, `k = cellSize / voxelSize` rounds to an integer `>= 1` within `1e-4`; bucket counts are powers of two; `pressureRelaxation` in `[1, 1.9]`.

### 7.5 `vortexel_thermal.h`

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_turbulence.h"

#define B3V_THERMAL_HEADER 1

/// Node flag bits.
#define B3V_NODE_EXTINGUISHED 0x01u
#define B3V_NODE_FORCED_IGNITE 0x02u
#define B3V_NODE_NONFLAMMABLE 0x04u

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vThermal b3vThermal;

typedef enum b3vThermalState
{
	b3v_thermalIdle = 0,
	b3v_thermalHeating = 1,
	b3v_thermalBurning = 2,
	b3v_thermalBurnedOut = 3
} b3vThermalState;

typedef enum b3vHeatSourceType
{
	/// Adds exposure at rate seconds per second.
	b3v_heatRise = 0,
	/// Ignites every flammable unburned node in range.
	b3v_heatForcedIgnite = 1,
	/// Extinguishes every heating or burning node in range.
	b3v_heatForcedExtinguish = 2
} b3vHeatSourceType;

typedef enum b3vThermalEventType
{
	b3v_thermalEventIgnited = 0,
	b3v_thermalEventBurnedOut = 1,
	b3v_thermalEventExtinguished = 2
} b3vThermalEventType;

/// Spherical ignition node in anchor space. 64 bytes, GPU-uploadable.
typedef struct b3vThermalNode
{
	b3Vec3 position;
	float radius;
	/// Seconds of exposure needed to ignite.
	float igniteTime;
	/// Seconds of burning before burn-out.
	float burnDuration;
	/// Accumulated exposure seconds. Negative after extinguishing (wet).
	float heatAccum;
	float burnElapsed;
	/// Unit direction the fire arrived from (zero when ignited by a source).
	b3Vec3 incomingDir;
	/// burnElapsed / burnDuration in [0, 1].
	float burnProgress;
	/// Wind-driven flame tilt for shaders (zero unless burning).
	b3Vec3 flameTilt;
	/// b3vThermalState.
	uint8_t state;
	/// B3V_NODE_* bits.
	uint8_t flags;
	uint16_t padding;
} b3vThermalNode;

B3V_STATIC_ASSERT( sizeof( b3vThermalNode ) == 64, "b3vThermalNode must be 64 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, igniteTime ) == 16, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, incomingDir ) == 32, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, burnProgress ) == 44, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, flameTilt ) == 48, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, state ) == 60, "b3vThermalNode layout" );

/// CPU event. 24 bytes.
typedef struct b3vThermalEvent
{
	int32_t nodeIndex;
	/// b3vThermalEventType.
	uint8_t type;
	uint8_t padding[3];
	/// Module time when the event happened.
	float time;
	b3Vec3 position;
} b3vThermalEvent;

B3V_STATIC_ASSERT( sizeof( b3vThermalEvent ) == 24, "b3vThermalEvent must be 24 bytes" );

/// Stored heat source in anchor space. 32 bytes.
typedef struct b3vHeatSource
{
	b3Vec3 position;
	float radius;
	float rate;
	/// Remaining seconds. Zero or negative means a single step.
	float remaining;
	/// b3vHeatSourceType.
	uint32_t type;
	uint32_t padding;
} b3vHeatSource;

B3V_STATIC_ASSERT( sizeof( b3vHeatSource ) == 32, "b3vHeatSource must be 32 bytes" );

typedef struct b3vThermalNodeDef
{
	b3Pos position;
	float radius;
	float igniteTime;
	float burnDuration;
	bool flammable;
} b3vThermalNodeDef;

typedef struct b3vHeatSourceDef
{
	b3vHeatSourceType type;
	b3Pos position;
	float radius;
	float rate;
	float lifetime;
} b3vHeatSourceDef;

typedef struct b3vThermalDef
{
	b3Pos anchor;
	/// Read-only wind source. May be NULL.
	const b3vTurbulence* turbulence;
	/// Default 32768.
	int32_t nodeCapacity;
	/// Default 12.
	int32_t maxLinksPerNode;
	/// Nodes link when distance <= (ri + rj) * scale. Default 1.25.
	float linkDistanceScale;
	/// Exposure lost per second without input. Default 0.5.
	float coolingRate;
	/// Exposure per second a burning neighbor delivers. Default 1.0.
	float spreadRate;
	/// Downwind boost per m/s of wind along the link. Default 0.25.
	float windSpreadScale;
	/// Clamp of the wind factor. Defaults 0.25 and 4.0.
	float minWindFactor;
	float maxWindFactor;
	/// Uphill boost multiplied by the link direction's up component. Default 1.0.
	float upSlopeBoost;
	/// Flame tilt per m/s of horizontal wind. Default 0.15.
	float windTiltScale;
	/// Default 1.0.
	float maxFlameTilt;
	/// Extinguished nodes restart at -igniteTime * wetness. Default 1.0.
	float extinguishWetness;
	/// Default (0, 1, 0).
	b3Vec3 upAxis;
	/// Defaults 256 and 4096.
	int32_t heatSourceCapacity;
	int32_t eventCapacity;
	/// Node hash bucket count (power of two). Default 16384.
	int32_t nodeBucketCount;
	b3vTaskSystem taskSystem;
	int32_t internalValue;
} b3vThermalDef;

/// Events produced by the most recent step, in node index order.
typedef struct b3vThermalEvents
{
	const b3vThermalEvent* events;
	int32_t count;
	int32_t droppedCount;
} b3vThermalEvents;

typedef struct b3vThermalBufferView
{
	const b3vThermalNode* nodes;
	int32_t nodeCount;
	/// CSR links: node i heats from linkTargets[linkStart[i] .. linkStart[i + 1]).
	const int32_t* linkStart;
	const int32_t* linkTargets;
	int32_t linkCount;
} b3vThermalBufferView;

B3V_API b3vThermalDef b3vDefaultThermalDef( void );
B3V_API int64_t b3vComputeThermalMemory( const b3vThermalDef* def );
B3V_API b3vThermal* b3vThermal_Create( const b3vThermalDef* def );
B3V_API void b3vThermal_Destroy( b3vThermal* thermal );

/// radius 0.5, igniteTime 2, burnDuration 5, flammable.
B3V_API b3vThermalNodeDef b3vDefaultThermalNodeDef( void );

/// Adds nodes all-or-nothing. Returns the first new index or -1 when capacity is exceeded.
/// Links rebuild automatically at the next step.
B3V_API int32_t b3vThermal_AddNodes( b3vThermal* thermal, const b3vThermalNodeDef* defs, int32_t count );

B3V_API void b3vThermal_Clear( b3vThermal* thermal );
B3V_API void b3vThermal_RebuildLinks( b3vThermal* thermal );

/// Returns false when the source list is full.
B3V_API bool b3vThermal_AddHeatSource( b3vThermal* thermal, const b3vHeatSourceDef* def );

B3V_API void b3vThermal_IgniteNode( b3vThermal* thermal, int32_t nodeIndex );
B3V_API void b3vThermal_ExtinguishNode( b3vThermal* thermal, int32_t nodeIndex );

/// Idle, zero exposure and zero progress (regrowth).
B3V_API void b3vThermal_ResetNode( b3vThermal* thermal, int32_t nodeIndex );

B3V_API void b3vThermal_Step( b3vThermal* thermal, float timeStep );

B3V_API b3vThermalEvents b3vThermal_GetEvents( const b3vThermal* thermal );
B3V_API const b3vThermalNode* b3vThermal_GetNodes( const b3vThermal* thermal, int32_t* count );
B3V_API b3vThermalNode b3vThermal_GetNode( const b3vThermal* thermal, int32_t nodeIndex );

/// Writes up to capacity neighbor indices and returns the link count of the node.
B3V_API int32_t b3vThermal_GetLinks( const b3vThermal* thermal, int32_t nodeIndex, int32_t* neighbors, int32_t capacity );

/// Nodes whose sphere overlaps the query sphere, ascending index. Returns the total count.
B3V_API int32_t b3vThermal_QuerySphere( const b3vThermal* thermal, b3Vec3 localCenter, float radius, int32_t* indices,
										int32_t capacity );

B3V_API b3vThermalBufferView b3vThermal_GetBufferView( const b3vThermal* thermal );
B3V_API b3vThermalStats b3vThermal_GetStats( const b3vThermal* thermal );
B3V_API b3Pos b3vThermal_GetAnchor( const b3vThermal* thermal );
B3V_API void b3vThermal_Draw( const b3vThermal* thermal, const b3vDebugDraw* draw );

#ifdef __cplusplus
}
#endif
```

`b3vDefaultThermalDef` values are the "Default" values in the doc comments, plus `anchor = b3Pos_zero`, `turbulence = NULL`, `taskSystem = b3vDefaultTaskSystem()`.

### 7.6 `vortexel_physics.h`

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_geometry.h"
#include "vortexel_turbulence.h"

#define B3V_PHYSICS_HEADER 1

#define B3V_MAX_PARTICLE_VERTICES 16

/// Shape flag: eligible for wake-up overreaction.
#define B3V_SHAPE_THIN 0x00000001u

/// Particle flag bits.
#define B3V_PARTICLE_RESTING 0x0001u
#define B3V_PARTICLE_TERRAIN_CONTACT 0x0002u
#define B3V_PARTICLE_COLLIDER_CONTACT 0x0004u
#define B3V_PARTICLE_WOKEN 0x0008u
#define B3V_PARTICLE_NO_PARTICLE_COLLISION 0x0010u

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vPhysics b3vPhysics;

typedef enum b3vParticleShapeType
{
	b3v_particleTetra = 0,
	b3v_particleBox = 1,
	b3v_particleOctahedron = 2,
	b3v_particleTriPrism = 3,
	b3v_particleLeafQuad = 4,
	b3v_particleRock = 5,
	b3v_particleCustom = 6,
	b3v_particleSphere = 7,
	b3v_particleCapsule = 8,
	b3v_particleShapeTypeCount
} b3vParticleShapeType;

/// Convex particle shape centered on its vertex centroid. Unit mass. 236 bytes.
typedef struct b3vParticleShape
{
	b3Vec3 vertices[B3V_MAX_PARTICLE_VERTICES];
	int32_t vertexCount;
	/// b3vParticleShapeType.
	uint32_t type;
	float circumRadius;
	float inRadius;
	/// Diagonal inverse inertia in the local frame for unit mass.
	b3Vec3 invInertia;
	float friction;
	float restitution;
	/// Wind drag rate (1/s).
	float windResponse;
	/// B3V_SHAPE_* bits.
	uint32_t flags;
} b3vParticleShape;

B3V_STATIC_ASSERT( sizeof( b3vParticleShape ) == 236, "b3vParticleShape must be 236 bytes" );

/// Particle state in anchor space. 64 bytes, GPU-uploadable.
typedef struct b3vParticle
{
	b3Vec3 position;
	/// Uniform scale applied to the shape.
	float scale;
	b3Quat rotation;
	b3Vec3 linearVelocity;
	/// Seconds spent below the sleep thresholds while touching. Negative is a wake cooldown.
	float restTime;
	b3Vec3 angularVelocity;
	uint16_t shapeIndex;
	/// B3V_PARTICLE_* bits.
	uint16_t flags;
} b3vParticle;

B3V_STATIC_ASSERT( sizeof( b3vParticle ) == 64, "b3vParticle must be 64 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, scale ) == 12, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, rotation ) == 16, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, linearVelocity ) == 32, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, restTime ) == 44, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, angularVelocity ) == 48, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, shapeIndex ) == 60, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, flags ) == 62, "b3vParticle layout" );

typedef struct b3vParticleDef
{
	b3Pos position;
	b3Quat rotation;
	b3Vec3 linearVelocity;
	b3Vec3 angularVelocity;
	float scale;
	/// Seconds until removal. Zero or negative lives until cleared.
	float lifetime;
	int32_t shapeIndex;
	uint32_t tag;
	/// Initial B3V_PARTICLE_NO_PARTICLE_COLLISION only; other bits are ignored.
	uint16_t flags;
	int32_t internalValue;
} b3vParticleDef;

typedef struct b3vPhysicsDef
{
	b3Pos anchor;
	/// Read-only terrain and colliders. May be NULL.
	const b3vGeometry* geometry;
	/// Read-only wind. May be NULL.
	const b3vTurbulence* turbulence;
	/// Default 10000.
	int32_t particleCapacity;
	/// Default 64.
	int32_t shapeCapacity;
	/// Default 2.
	int32_t subStepCount;
	/// Default (0, -10, 0).
	b3Vec3 gravity;
	/// Default (0, 1, 0).
	b3Vec3 upAxis;
	/// Defaults 0.05 and 0.1 (1/s).
	float linearDamping;
	float angularDamping;
	/// Extra angular damping while touching (rolling resistance). Default 2.0.
	float contactAngularDamping;
	/// Below this approach speed restitution is zero. Default 0.5 m/s.
	float restitutionThreshold;
	/// Fraction of penetration removed per substep. Default 0.8.
	float positionCorrection;
	/// Allowed penetration. Default 0.002 m.
	float linearSlop;
	/// Vertex impulse passes per contact. Default 2.
	int32_t contactIterations;
	/// Sleep thresholds. Defaults 0.05 m/s and 0.2 rad/s.
	float sleepLinearSpeed;
	float sleepAngularSpeed;
	/// Seconds below thresholds before resting. Default 0.5.
	float restDelay;
	/// Default true.
	bool enableParticleCollision;
	/// Defaults 0.2 and 0.5.
	float particleRestitution;
	float particlePushFactor;
	/// Wake-up overreaction. Defaults 2.5 m/s, 0.35, 12 rad/s, 0.5 s.
	float wakeWindThreshold;
	float wakeLiftScale;
	float wakeSpin;
	float wakeCooldown;
	/// Velocity change that wakes a resting particle. Default 0.2 m/s.
	float wakeImpulseThreshold;
	/// Particles below this anchor-space height along upAxis are removed. Default -1000.
	float killHeight;
	/// Defaults 50 m/s and 50 rad/s.
	float maxLinearSpeed;
	float maxAngularSpeed;
	/// Particle hash bucket count (power of two). Default 16384.
	int32_t particleBucketCount;
	/// Seed of the wake jitter.
	uint32_t seed;
	b3vTaskSystem taskSystem;
	int32_t internalValue;
} b3vPhysicsDef;

typedef struct b3vPhysicsBufferView
{
	const b3vParticle* particles;
	const uint32_t* tags;
	const float* lifetimes;
	int32_t particleCount;
	const b3vParticleShape* shapes;
	int32_t shapeCount;
} b3vPhysicsBufferView;

B3V_API b3vPhysicsDef b3vDefaultPhysicsDef( void );
B3V_API int64_t b3vComputePhysicsMemory( const b3vPhysicsDef* def );
B3V_API b3vPhysics* b3vPhysics_Create( const b3vPhysicsDef* def );
B3V_API void b3vPhysics_Destroy( b3vPhysics* physics );

/// Regular tetrahedron with the given circumradius.
B3V_API b3vParticleShape b3vMakeTetraShape( float circumRadius );
B3V_API b3vParticleShape b3vMakeBoxShape( b3Vec3 halfExtents );
B3V_API b3vParticleShape b3vMakeOctahedronShape( float radius );
/// Equilateral triangle of circumradius radius in the XZ plane, extruded along Y.
B3V_API b3vParticleShape b3vMakeTriPrismShape( float radius, float halfHeight );
/// Flat quad in the XZ plane. halfThickness only sets the insphere. Flagged thin.
B3V_API b3vParticleShape b3vMakeLeafQuadShape( float halfWidth, float halfLength, float halfThickness );
/// Icosahedron with deterministic radial jitter in [0.75, 1] * radius.
B3V_API b3vParticleShape b3vMakeRockShape( float radius, uint32_t seed );
B3V_API b3vParticleShape b3vMakeSphereShape( float radius );
B3V_API b3vParticleShape b3vMakeCapsuleShape( float radius, float halfHeight );

/// Welds points closer than weldEps (first occurrence wins). Writes up to capacity points and
/// returns the unique count, which may exceed capacity. Allocation-free and thread-safe; returns
/// -1 only when count exceeds 65536 and the unique count exceeds capacity + 256.
B3V_API int32_t b3vWeldVertices( const b3Vec3* points, int32_t count, float weldEps, b3Vec3* welded, int32_t capacity );

/// Custom convex shape from at most 16 unique points after welding. inRadiusOverride <= 0 estimates it.
/// Returns false when fewer than 4 or more than 16 unique points remain.
B3V_API bool b3vMakeCustomShape( const b3Vec3* points, int32_t count, float weldEps, float inRadiusOverride,
								 b3vParticleShape* shape );

/// Returns the shape index or -1 when full.
B3V_API int32_t b3vPhysics_AddShape( b3vPhysics* physics, const b3vParticleShape* shape );

B3V_API b3vParticleDef b3vDefaultParticleDef( void );

/// Spawns up to the remaining capacity. Returns the number spawned.
B3V_API int32_t b3vPhysics_Spawn( b3vPhysics* physics, const b3vParticleDef* defs, int32_t count );

/// Adds outward velocity speed * (1 - d / radius) and wakes particles within radius.
B3V_API void b3vPhysics_ApplyRadialImpulse( b3vPhysics* physics, b3Vec3 localCenter, float radius, float speed );

B3V_API void b3vPhysics_Clear( b3vPhysics* physics );
B3V_API void b3vPhysics_Step( b3vPhysics* physics, float timeStep );

/// 8-corner representative normal. Corner k = cx + 2 * cy + 4 * cz. Returns fallback when degenerate.
B3V_API b3Vec3 b3vComputeRepresentativeNormal( const float cornerDistances[8], b3Vec3 fallback );

B3V_API const b3vParticle* b3vPhysics_GetParticles( const b3vPhysics* physics, int32_t* count );
B3V_API b3vPhysicsBufferView b3vPhysics_GetBufferView( const b3vPhysics* physics );
B3V_API b3vPhysicsStats b3vPhysics_GetStats( const b3vPhysics* physics );
B3V_API b3Pos b3vPhysics_GetAnchor( const b3vPhysics* physics );
B3V_API void b3vPhysics_Draw( const b3vPhysics* physics, const b3vDebugDraw* draw );

#ifdef __cplusplus
}
#endif
```

`b3vDefaultPhysicsDef` values are the "Default" values in the doc comments, plus `anchor = b3Pos_zero`, `geometry = turbulence = NULL`, `seed = 0xC0FFEEu`, `taskSystem = b3vDefaultTaskSystem()`. `b3vDefaultParticleDef`: zero velocities, identity rotation, `scale = 1`, `lifetime = 0`, `shapeIndex = 0`, `tag = 0`, `flags = 0`.

Built-in shape material defaults:

| Builder | vertexCount | friction | restitution | windResponse | flags |
|---|---|---|---|---|---|
| Tetra | 4 | 0.6 | 0.25 | 0.05 | 0 |
| Box | 8 | 0.6 | 0.25 | 0.05 | 0 |
| Octahedron | 6 | 0.6 | 0.25 | 0.05 | 0 |
| TriPrism | 6 | 0.6 | 0.25 | 0.05 | 0 |
| LeafQuad | 4 | 0.8 | 0.05 | 4.0 | `B3V_SHAPE_THIN` |
| Rock | 12 | 0.7 | 0.2 | 0.03 | 0 |
| Custom | <= 16 | 0.6 | 0.25 | 0.05 | 0 |

### 7.7 `vortexel_box3d_bridge.h`

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_types.h"

#include "box3d/types.h"

#define B3V_BRIDGE_HEADER 1

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vBridge b3vBridge;

typedef struct b3vBridgeDef
{
	b3WorldId worldId;
	b3Pos anchor;
	/// Static shapes rasterized into Geometry. Default b3DefaultQueryFilter().
	b3QueryFilter staticFilter;
	/// Static shapes whose category bits intersect this become thin colliders. Default 0.
	uint64_t thinCategoryBits;
	/// Moving shapes converted to colliders. Default b3DefaultQueryFilter().
	b3QueryFilter movingFilter;
	/// Defaults true, true, true.
	bool includeKinematic;
	bool includeDynamic;
	/// Static spheres and capsules become colliders instead of triangles.
	bool includeStaticPrimitives;
	/// Shape id scratch capacity per query. Default 4096.
	int32_t shapeScratchCapacity;
	/// b3Shape_ApplyWind parameters. Defaults 1.0, 0.0, 10.0.
	float windDrag;
	float windLift;
	float windMaxSpeed;
	/// Shapes that receive wind. Default b3DefaultQueryFilter().
	b3QueryFilter windFilter;
	/// Default false.
	bool wakeOnWind;
	int32_t internalValue;
} b3vBridgeDef;

B3V_API b3vBridgeDef b3vDefaultBridgeDef( void );
B3V_API int64_t b3vComputeBridgeMemory( const b3vBridgeDef* def );
B3V_API b3vBridge* b3vBridge_Create( const b3vBridgeDef* def );
B3V_API void b3vBridge_Destroy( b3vBridge* bridge );

/// b3vTriangleProviderFcn implementation. context is the b3vBridge.
B3V_API int32_t b3vBridge_ProvideTriangles( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles,
											int32_t capacity, void* context );

/// Must be called after any mutation of static geometry that the bridge rasterizes: creating or
/// destroying static shapes or bodies, moving static bodies, and editing mesh, height-field, hull or
/// compound data in place. A region being gathered across frames then restarts instead of mixing old
/// and new triangles (Section 13.2).
B3V_API void b3vBridge_NotifyStaticChanged( b3vBridge* bridge );

/// Cumulative triangle-provider counters, for tests and profiling.
typedef struct b3vBridgeStats
{
	/// Broadphase collections (one per region start or restart).
	int32_t regionStarts;
	/// Calls that resumed a cached region.
	int32_t regionResumes;
	/// Resumes rejected by the revision, validity or fingerprint check.
	int32_t regionRestarts;
	/// Calls that wrote nothing because the budget could not cover their setup.
	int32_t stalledCalls;
	/// Shapes skipped: scratch overflow or a mesh deeper than B3V_BRIDGE_BVH_STACK - 1 levels.
	int32_t droppedShapes;
	/// Mesh BVH nodes popped.
	int64_t bvhNodesPopped;
} b3vBridgeStats;

B3V_API b3vBridgeStats b3vBridge_GetStats( const b3vBridge* bridge );

/// Colliders for moving shapes, thin statics and static primitives overlapping localBounds.
/// Writes up to capacity colliders and returns the total found.
B3V_API int32_t b3vBridge_GatherColliders( b3vBridge* bridge, b3AABB localBounds, b3vDynamicCollider* colliders,
										   int32_t capacity );

/// Applies sampled wind to dynamic shapes overlapping localBounds. Returns the shape count affected.
B3V_API int32_t b3vBridge_ApplyWind( b3vBridge* bridge, b3AABB localBounds, b3vWindSampleFcn* sampleFcn,
									 void* sampleContext );

B3V_API b3Pos b3vBridge_GetAnchor( const b3vBridge* bridge );
B3V_API b3WorldId b3vBridge_GetWorld( const b3vBridge* bridge );

#ifdef __cplusplus
}
#endif
```

`vortexel_box3d_bridge.h` is the only Vortexel header that directly includes a Box3D header other than `base.h` / `math_functions.h`; `vortexel.h` sees `box3d/types.h` through it. Both belong to the integration layer (Section 2.1). The four core module headers never include it.

### 7.8 `vortexel.h`

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_base.h"
#include "vortexel_types.h"
#include "vortexel_geometry.h"
#include "vortexel_turbulence.h"
#include "vortexel_thermal.h"
#include "vortexel_physics.h"
#include "vortexel_box3d_bridge.h"

#define B3V_SYSTEM_HEADER 1

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vSystem b3vSystem;

typedef struct b3vSystemDef
{
	/// Shared anchor copied into every module definition.
	b3Pos anchor;
	/// b3vModuleFlags. Default b3v_moduleAll.
	uint32_t moduleFlags;
	/// Null world means no bridge (triangle provider stays as given in geometry).
	b3WorldId worldId;
	b3vBridgeDef bridge;
	b3vGeometryDef geometry;
	b3vTurbulenceDef turbulence;
	b3vThermalDef thermal;
	b3vPhysicsDef physics;
	/// Copied into every module definition.
	b3vTaskSystem taskSystem;
	b3vMemoryLimits limits;
	/// Half extent of the cube around the focus searched for colliders. Default 48 m.
	float colliderGatherRadius;
	/// Default false.
	bool applyWindToBodies;
	/// Half extent of the cube around the focus receiving wind. Default 32 m.
	float windBodyRadius;
	int32_t internalValue;
} b3vSystemDef;

B3V_API b3vSystemDef b3vDefaultSystemDef( void );

/// Exact bytes per module for def, as b3vSystem_Create would allocate.
B3V_API b3vMemoryBudget b3vComputeSystemMemory( const b3vSystemDef* def );

/// Returns NULL when a module definition is invalid or a memory limit is exceeded.
B3V_API b3vSystem* b3vSystem_Create( const b3vSystemDef* def );

/// Click-to-Go: every module with defaults, fed by worldId.
B3V_API b3vSystem* b3vSystem_CreateForWorld( b3WorldId worldId, b3Pos anchor );

B3V_API void b3vSystem_Destroy( b3vSystem* system );

/// Call once per frame after b3World_Step. focus is usually the camera or player.
B3V_API void b3vSystem_Step( b3vSystem* system, b3Pos focus, float timeStep );

B3V_API b3vGeometry* b3vSystem_GetGeometry( b3vSystem* system );
B3V_API b3vTurbulence* b3vSystem_GetTurbulence( b3vSystem* system );
B3V_API b3vThermal* b3vSystem_GetThermal( b3vSystem* system );
B3V_API b3vPhysics* b3vSystem_GetPhysics( b3vSystem* system );
B3V_API b3vBridge* b3vSystem_GetBridge( b3vSystem* system );
B3V_API b3Pos b3vSystem_GetAnchor( const b3vSystem* system );

/// World-space convenience queries. Missing modules return zero wind and +band distance.
B3V_API b3Vec3 b3vSystem_SampleWind( const b3vSystem* system, b3Pos position );
B3V_API float b3vSystem_SampleDistance( const b3vSystem* system, b3Pos position );
B3V_API b3vRayHit b3vSystem_Raycast( const b3vSystem* system, b3Pos origin, b3Vec3 translation );

B3V_API b3vMemoryBudget b3vSystem_GetMemory( const b3vSystem* system );
B3V_API b3vSystemStats b3vSystem_GetStats( const b3vSystem* system );
B3V_API void b3vSystem_Draw( const b3vSystem* system, const b3vDebugDraw* draw );

#ifdef __cplusplus
}
#endif
```

`b3vDefaultSystemDef` fills each nested def from its own `b3vDefault*Def`, `limits = b3vDefaultMemoryLimits()`, `worldId = b3_nullWorldId`, `moduleFlags = b3v_moduleAll`.

---

## 8. Binary Layouts and Static Asserts

All records use fixed-width fields with natural alignment; no C bitfields, no implicit padding except where listed. Layouts are identical in float and double precision builds because stored positions are anchor-space `b3Vec3`.

### 8.1 `b3vPackedTriRef` (8 bytes, align 4)

| Offset | Size | Field | Meaning |
|---|---|---|---|
| 0 | 4 | `uint32_t triIndex` | index into the per-frame triangle staging buffer |
| 4 | 4 | `uint32_t subdiv` | packed subdivision state |

`subdiv` bits (explicit masks, no bitfields):

| Bits | Mask | Content |
|---|---|---|
| 0-3 | `0x0000000F` | depth `d` in `[0, 12]` |
| 4-27 | `0x0FFFFFF0` | path: level `k` (1-based) child code at bits `4 + 2(k-1)` and `5 + 2(k-1)` |
| 28-31 | `0xF0000000` | reserved, always zero |

Child codes: `0` corner A `(A, mAB, mCA)`, `1` corner B `(mAB, B, mBC)`, `2` corner C `(mCA, mBC, C)`, `3` center `(mBC, mCA, mAB)`. All four children keep the parent winding (corner children are scalings by 1/2 about a vertex; the center child is a point reflection through the centroid, a 180 degree in-plane rotation), so the SDF sign stays consistent.

Why no mesh id: the bridge copies triangles for each region into one staging buffer, so a 32-bit staging index identifies the source triangle uniquely. The talk stores the triangle index, subdivision count and local index; this layout stores exactly those three things.

Barycentric decode (`b3vDecodeTriRefBarycentric`), exact integer arithmetic:

```
S = 1 << d
A = (S, 0, 0); B = (0, S, 0); C = (0, 0, S)        // int32 triples
for k = 1 .. d:
    code = (subdiv >> (4 + 2(k-1))) & 3
    mAB = (A + B) / 2; mBC = (B + C) / 2; mCA = (C + A) / 2   // exact: components are multiples of 2^(d-k+1)
    code 0: (A, B, C) = (A, mAB, mCA)
    code 1: (A, B, C) = (mAB, B, mBC)
    code 2: (A, B, C) = (mCA, mBC, C)
    code 3: (A, B, C) = (mBC, mCA, mAB)
corners = {A, B, C}; scale = S
```

Vertex reconstruction (`b3vDecodeTriRef`), fixed evaluation order for determinism: for corner weights `(wa, wb, wc)` with `fa = (float)wa / (float)S` (and `fb`, `fc` likewise), `p.x = ( fa * a.x + fb * b.x ) + fc * c.x`, same for `y` and `z`.

### 8.2 `b3vWindEmitter` (80 bytes, align 4)

| Offset | Size | Field | Type |
|---|---|---|---|
| 0 | 12 | `position` | `b3Vec3` |
| 12 | 4 | `radius` | `float` |
| 16 | 16 | `rotation` | `b3Quat` |
| 32 | 12 | `halfExtents` | `b3Vec3` |
| 44 | 4 | `axialSpeed` | `float` |
| 48 | 4 | `radialSpeed` | `float` |
| 52 | 4 | `swirlSpeed` | `float` |
| 56 | 4 | `turbulence` | `float` |
| 60 | 4 | `turbulenceFrequency` | `float` |
| 64 | 4 | `innerFraction` | `float` |
| 68 | 4 | `falloffExponent` | `float` |
| 72 | 4 | `intensity` | `float` |
| 76 | 4 | `packedBits` | `uint32_t`: bits 0-7 shape, 8-15 falloff, 16-23 flags, 24-31 zero |
| | **80** | | |

GPU mirror (HLSL/GLSL `std430`): `float3 position; float radius; float4 rotation; float3 halfExtents; float axialSpeed; float radialSpeed; float swirlSpeed; float turbulence; float turbulenceFrequency; float innerFraction; float falloffExponent; float intensity; uint packedBits;` matches byte for byte.

### 8.3 Other records

| Record | Size | Align | Offsets |
|---|---|---|---|
| `b3vTriangle` | 36 | 4 | a 0, b 12, c 24 |
| `b3vDynamicCollider` | 80 | 8 | center 0, type 12, rotation 16, halfExtents 32, flags 44, linearVelocity 48, angularVelocity 60, tag 72 |
| `b3vIndoorVolume` | 48 | 4 | center 0, blendDistance 12, rotation 16, halfExtents 32, flags 44 |
| `b3vThermalNode` | 64 | 4 | position 0, radius 12, igniteTime 16, burnDuration 20, heatAccum 24, burnElapsed 28, incomingDir 32, burnProgress 44, flameTilt 48, state 60, flags 61, padding 62 |
| `b3vThermalEvent` | 24 | 4 | nodeIndex 0, type 4, padding 5-7, time 8, position 12 |
| `b3vHeatSource` | 32 | 4 | position 0, radius 12, rate 16, remaining 20, type 24, padding 28 |
| `b3vParticle` | 64 | 4 | position 0, scale 12, rotation 16, linearVelocity 32, restTime 44, angularVelocity 48, shapeIndex 60, flags 62 |
| `b3vParticleShape` | 236 | 4 | vertices 0, vertexCount 192, type 196, circumRadius 200, inRadius 204, invInertia 208, friction 220, restitution 224, windResponse 228, flags 232 |
| Internal `b3vBlockMeta` | 16 | 4 | blockX 0, blockY 4, blockZ 8, occupiedCount 12 (`uint16_t`), flags 14 (`uint16_t`) |
| Internal `b3vFrameRegion` | 16 | 4 | slot 0, triStart 4, triCount 8, flags 12 |
| `b3vTriangleCursor` | 56 | 8 | state 0, sourceRevision 32, workBudget 40, workSpent 44, done 48 |
| Internal `b3vActiveRegion` | 88 | 8 | cursor 0, revision 56, slot 64, blockX 68, blockY 72, blockZ 76, emitted 80, active 84 |
| Internal `b3vBridgeRegion` | 336 | 8 | ticket 0, fingerprint 8, staticRevision 16, shapeCount 24, shapeIdx 28, meshBvhStack 32, meshBvhTop 288, leafNode 292, leafTriOffset 296, compoundChildIdx 300, compoundSubcursor 304, rowOffset 308, columnOffset 312, cellTriangle 316, faceIndex 320, fanTriangle 324, written 328, padding 332 |

Every size and every offset in this table has a `B3V_STATIC_ASSERT` next to its struct definition (internal structs assert in `vortexel_internal.h`).

`b3vParticleShape.type` values: Tetra 0, Box 1, Octahedron 2, TriPrism 3, LeafQuad 4, Rock 5, Custom 6, Sphere 7, Capsule 8. A sphere stores `vertexCount = 0`; a capsule stores its two segment endpoints as `vertexCount = 2`. Both keep the 236-byte layout.

### 8.4 Hi-Res Occlusion pool (512 bytes per block)

| Property | Value |
|---|---|
| sub-voxel size | `subH = h / 2` (0.25 m at `h = 0.5`) |
| sub-voxels per block | `16^3 = 4096` bits in `uint64_t[64]` |
| interior | local `o` in `[0, 13]^3`, 2744 bits |
| halo | local 14 or 15 on any axis, copy of the `+x`, `+y`, `+z` neighbors |
| bit index | `b = (oz * 16 + oy) * 16 + ox`: word `b >> 6`, bit `b & 63` |
| 16-bit x row | `b3vBlockOcclusionRow(words, oy, oz)` |
| cell of absolute sub-voxel `v` | `[v * subH, (v + 1) * subH)`, center `(v + 0.5) * subH` |

---

## 9. Geometry Module Algorithms

### 9.1 Data layout

| Symbol | Default | Definition |
|---|---|---|
| `h` | 0.5 m | `voxelSize` |
| `Nv = (Nx, Ny, Nz)` | 448, 224, 448 | window size in voxels |
| `Nb = Nv / 7` | 64, 32, 64 | window size in blocks |
| `G` | 131072 | `Nb.x * Nb.y * Nb.z` slots |
| `C` | 32768 | `blockCapacity` |
| band | 2 voxels = 1.0 m | short-range SDF half width |

Owned arrays (all allocated in `b3vGeometry_Create`, sizes in Section 15):

- `int32_t blockIndex[G]`: slot to pool index or `B3V_NULL_BLOCK`.
- `uint16_t occupancy[G]`: interior occluded sub-voxel count of the slot's block, `[0, 2744]`.
- `uint8_t sdfPool[C][512]`, `uint64_t occlusionPool[C][64]`, `b3vBlockMeta meta[C]`, `int32_t freeList[C]` (LIFO stack, initially `C-1 .. 0` so pool index 0 pops first).
- `int32_t regionQueue[G]` ring buffer of slots, plus `enqueuedBits` (bitset over slots).
- `haloDirtyBits` (bitset over slots) and `int32_t haloWorklist[G]`.
- `b3vTriangle staging[T]`, `b3vPackedTriRef rootRefs[T]`, `b3vFrameRegion frameRegions[R]`, `float rasterScratch[R][343][2]` (distance and alignment).
- Continuation: `b3vActiveRegion active` (inside the module object) and `float activeRegionScratch[343][2]` (2,744 bytes), the scratch of the one region gathered across frames (Section 9.6).
- Occlusion scratch: `uint64_t regionOcclusion[R][64]` and `uint64_t activeOcclusion[64]`, paired with `rasterScratch` and `activeRegionScratch` and following the same reset, resume and handoff rules.
- Colliders: `b3vDynamicCollider colliders[K]`, `b3AABB colliderBounds[K]`, collider spatial hash.
- Window: `int32_t windowMin[3]` (absolute block coordinate of the window minimum corner).

### 9.2 Exact index mapping

All coordinates are absolute (anchor-relative lattice integers), so the window can scroll without moving data.

```
// continuous voxel coordinate of an anchor-space point p
g = p / h                                   // per component, float
i = (int32_t)floorf(g)                      // grid point at or below p (cell base)
f = g - (float)i                            // in [0, 1)

// block and local coordinates of grid point i (interior addressing)
B = b3vFloorDiv(i, 7)                       // block coordinate
l = i - 7 * B                               // in [0, 6]

// window test
inWindow(B) = windowMin <= B < windowMin + Nb   (per axis)

// toroidal slot
s = b3vFloorMod(B.x, Nb.x) + Nb.x * ( b3vFloorMod(B.y, Nb.y) + Nb.y * b3vFloorMod(B.z, Nb.z) )

// sample index inside a block, lx, ly, lz in [0, 7]
sampleIndex = (lz * 8 + ly) * 8 + lx

// occlusion sub-voxel, subH = h / 2 (Section 8.4)
v  = (int32_t)floorf(p / subH)              // sub-voxel containing p
Bo = b3vFloorDiv(v, 14); o = v - 14 * Bo    // block and local sub-voxel in [0, 13]
bit = (o.z * 16 + o.y) * 16 + o.x           // word bit >> 6, bit bit & 63
```

Block `B` stores grid points `7B + l` for `l` in `[0, 7]^3`. Local `[0, 6]` is the interior owned by `B`; local index 7 on any axis is the halo and equals interior sample `l - 7e` of neighbor `B + e`, where `e = (lx == 7, ly == 7, lz == 7)` (each component 0 or 1). 169 of 512 samples are halo.

**Trilinear lookup stays in one block when `B` is allocated**: corners are `i + c`, `c` in `{0,1}^3`, so local corners are `l + c` in `[0, 7]^3` with `l` in `[0, 6]`. A single block pointer serves all 8 corners:

```
d(p) = sum over c in {0,1}^3 of w_c * decode(sdf[B][sampleIndex(l + c)]) * h
w_c  = (cx ? f.x : 1 - f.x) * (cy ? f.y : 1 - f.y) * (cz ? f.z : 1 - f.z)
```

Evaluation order for determinism: corners in `k = cx + 2cy + 4cz` order, accumulate `d += w_k * d_k` in ascending `k`.

**Neighbor fallback.** Halo-only blocks are never allocated (Section 9.8), so a block with no surface sample in its interior can be unallocated while its `+x`, `+y` or `+z` neighbor holds surface codes that its halo would have carried. `b3vGeometry_SampleSdf` and `b3vGeometry_SampleSdfCell` therefore use this exact rule:

```
if inWindow(B) and blockIndex[slot(B)] != NULL:
    all 8 corners from block B (interior and halo samples), allocated = true
else:
    allocated = false
    for k in 0 .. 7 (ascending), c = corner offset of k:
        g  = i + c                                   // absolute grid point of the corner
        Bg = b3vFloorDiv(g, 7); lg = g - 7 * Bg      // owning block, interior local in [0, 6]
        if inWindow(Bg) and blockIndex[slot(Bg)] != NULL:
            code_k = sdf[Bg][sampleIndex(lg)]; allocated = true
        else:
            code_k = 0 (unset, decodes to +2)
```

Only corners with `l + c == 7` on some axis can land outside `B`, so the fallback path returns `+2h` immediately, with no further lookups, when `l` is in `[0, 5]` on all three axes. In the allocated path, a halo sample whose neighbor is unallocated is 0, which equals what the fallback would read, so both paths give the same value for the same point. A query right across the boundary of an unallocated block and an allocated neighbor interpolates the neighbor's surface codes exactly as if the block were allocated. Weights and the corner order are the same in both paths.

Budget impact: none. No extra blocks are allocated, `blockCapacity` and Section 15.1 are unchanged, and the fallback costs at most 7 extra slot lookups, only on the unallocated path. `b3vGeometry_SampleSdfCell` sets `allocated = true` when at least one corner came from an allocated block. When no corner does, `b3vGeometry_SampleSdf` returns `+2h` (+1.0 m) and `b3vGeometry_SampleSdfCell` returns all corners at `+2h`. Hi-Res Occlusion queries are per sub-voxel and always resolve the owning block, so they need no fallback. A block with an occluded interior sub-voxel always has a sample within the SDF band (at most `1.73 h` away), so occlusion never needs a block that the SDF allocation rule would not create.

### 9.3 Short-range SDF quantization

Distances are stored in voxel units clamped to `[-2, +2]`:

```
encode(d) = NaN            -> 0 (unset)
          = 128 + clamp(floorf(d * 63.5f + 0.5f), -127, +127)       // codes 1..255
decode(0) = +2.0 (unset reads as far outside)
decode(c) = (c - 128) * (1.0f / 63.5f)                             // c in 1..255
```

| Distance (voxels) | Code |
|---|---|
| -2.0 or less | 1 |
| 0.0 | 128 |
| +2.0 or more | 255 |
| no triangle within band | 0 |

Resolution: `1 / 63.5` voxel = 7.9 mm at `h = 0.5`. Round-trip error is at most `0.5 / 63.5` voxel inside the band. Interiors farther than 2 voxels from any triangle stay unset and read as outside; solid shapes are hollow beyond the band by design (Section 21, D3).

Occlusion is not derived from SDF codes. Each interior sub-voxel is tested directly against the triangles during leaf rasterization (Section 9.7): it is occluded when the unsigned distance from its center to a triangle is at most `0.5 * subH * sqrt(3)`, the circumscribed radius of the sub-voxel (0.217 m at `h = 0.5`). The result is a surface shell: two surfaces 0.5 m apart stay separated by clear 25 cm sub-voxels, and deep solid interiors are not occluded. `b3vGeometryDef.occlusionBias` is still validated but no longer changes any output.

### 9.4 Window scrolling (`b3vGeometry_Step`, phase 1)

```
fv = floor(b3vToLocal(anchor, focus) / h)               // focus grid point
fb = b3vFloorDiv(fv, 7)                                 // focus block
desiredMin = fb - Nb / 2                                // integer division per axis
if first step: windowMin = desiredMin; if autoBuild: enqueue every slot (Section 9.5 order)
else if any axis |fb - (windowMin + Nb / 2)| >= recenterBlocks:
    newMin = desiredMin
    for each slot s (ascending):
        if blockIndex[s] != NULL and meta.B not in new window: free block (push freeList), blockIndex[s] = NULL,
            occupancy[s] = 0
    for each absolute block B in new window but not in old window, in the Section 9.5 order:
        if autoBuild: enqueue(slot(B))
        mark haloDirty for slot(B) and its 7 lower neighbors B - e, e in {0,1}^3 \ {0}
    if active.active and active block not in new window: active.active = false   // its cursor and scratch are discarded
    windowMin = newMin
```

A slot enqueued before a scroll and still queued afterwards is processed for whatever block it maps to when popped, which is the correct current block.

### 9.5 Region queue and ordering

A region is one block cell (`7^3` interior grid points). `enqueue(s)` appends `s` to the ring only if its `enqueuedBits` bit is clear, then sets the bit. Bulk enqueue order (first step, full build, scroll) is by Chebyshev distance from the focus block (rings `r = 0, 1, 2, ...`), and within a ring by ascending `(B.y, B.z, B.x)`. `b3vGeometry_RequestBuild(bounds)` enqueues blocks overlapping `bounds` expanded by `2h` in ascending `(B.y, B.z, B.x)`.

### 9.6 Frame-spread gather (phase 2, serial, calling thread only)

The triangle provider calls into Box3D, so the gather is serial on the thread calling `b3vGeometry_Step`. Two budgets bound every frame, with no exception for the first region: at most `maxTrianglesPerFrame` staged triangles and at most `maxGatherWorkPerFrame` resumable provider work units (excluding the one-time atomic broadphase/sort/start-fingerprint exemption documented below). A region is gathered through a resumable `b3vTriangleCursor` (Section 7.2). When a budget runs out before the provider reports `done`, the region becomes the **active region**. Its cursor and `activeRegionScratch` are kept across frames, and it is committed only once `cursor.done == true`.

**Work units.** A provider charges one unit for each of the following:
- the base call setup (1 flat unit; on region start this flat unit also covers the exempt atomic broadphase, sort, and initial fingerprint because upstream `box3d/src/` is untouched);
- each cached source shape validated on resume (so total resume validation setup is `1 + shapeCount`);
- each BVH node popped;
- each height-field cell, hull face or compound child examined;
- each candidate triangle examined, written or not.

The setup cost of a call is `1` unit for a region start and `1 + shapeCount` for a resume (the validation of Section 13.2). **Atomic broadphase limitation:** because upstream `box3d/src/` is untouched, Box3D's public `b3World_OverlapAABB`, initial sort, and initial region fingerprint execute atomically once when a region starts (gated on `workBudget >= 1`; if `workBudget <= 0`, zero broadphase work executes and the call stalls with `workSpent = 0`) and are explicitly exempt from `workBudget` / `maxGatherWorkPerFrame` bounds. Once started, the region's `regionShapes` list is cached in the bridge and every subsequent shape/BVH/heightfield/hull/compound extraction slice is strictly bounded by `workBudget` and `capacity`. A resume call requires `workBudget >= (1 + shapeCount) + 1` so at least 1 unit of forward progress is guaranteed; if `workBudget <= 1 + shapeCount`, it stalls cleanly (`workSpent = 0`) without repeating broadphase. `b3vSystem_Create` requires `geometry.maxGatherWorkPerFrame >= bridge.shapeScratchCapacity + 64`, so a frame's full budget always covers resume validation and leaves at least 63 units of forward progress; standalone callers using `b3vGeometry` directly with an insufficient `maxGatherWorkPerFrame <= 1 + shapeCount` must increase the budget to resume and make forward progress.

**Mutation contract.** Static geometry is expected to stay fixed while a region is being gathered. Code that mutates static geometry must call `b3vBridge_NotifyStaticChanged`: creating or destroying static shapes, moving static bodies, and editing mesh, height-field, hull or compound data in place. Without the call, the bridge still detects destroyed shapes (`b3Shape_IsValid`), moved bodies and replaced data blocks through its fingerprint (Section 13.2). It cannot see a new shape created inside a region that is already being gathered, or an in-place data edit that keeps the identity fields. Custom providers follow the same rule through `sourceRevision`.

```
regions = 0; triangles = 0; staged = 0; work = 0; handoff = -1
left()     = min(maxTrianglesPerFrame - triangles, triangleStagingCapacity - staged)
workLeft() = maxGatherWorkPerFrame - work
query(B)   = [ (7B - 2) * h - eps, (7B + 6 + 2) * h + eps ]        // interior + band, eps = 1e-4 m

Gather(B, cursor, out):                                           // one provider call
    cursor.workBudget = workLeft(); cursor.workSpent = 0
    if provider == NULL: cursor.done = true; return 0
    n = provider(query(B), &cursor, out, left(), ctx)
    B3_ASSERT(0 <= n <= left() and 0 <= cursor.workSpent <= cursor.workBudget)
    work += cursor.workSpent
    return n
stalled(cursor, n) = (n == 0 and cursor.workSpent == 0 and not cursor.done)
ApplyRegionCap(cursor, emitted, n):                                // only after the restart check
    if emitted + n > maxTrianglesPerRegion or (emitted + n == maxTrianglesPerRegion and not cursor.done):
        n = maxTrianglesPerRegion - emitted                         // the slice tail is ignored
        stats.truncatedRegions++; cursor.done = true
    triangles += n; staged += n
    return n

// 1. Resume the active region first.
if active.active and left() > 0 and workLeft() > 0:
    n = Gather(active block, active.cursor, staging + 0)
    if not stalled(active.cursor, n):
        restart = active.cursor.sourceRevision != active.revision   // checked BEFORE emitted or the cap is used
        if restart:
            stats.regionRestarts++; active.emitted = 0; active.revision = active.cursor.sourceRevision
        n = ApplyRegionCap(active.cursor, active.emitted, n)        // cap against the post-restart count
        active.emitted += n
        frameRegions[0] = { active.slot, 0, n,
                            ACTIVE_SCRATCH | (restart ? FIRST_SLICE : 0) | (active.cursor.done ? FINAL_SLICE : 0) }
        rootRefs[t] = b3vMakeRootTriRef(t) for t in 0 .. n-1
        regions = 1; stats.continuedSlices++
        if active.cursor.done: active.active = false                 // committed in phase 4 of this frame

// 2. New regions, only while no region is active (a region that is not done used up a budget).
while not active.active and queue not empty and regions < maxRegionsPerFrame and left() > 0 and workLeft() > 0:
    s = queue.front; B = absolute block of slot s in the current window
    cursor = { 0 }; start = staged
    n = Gather(B, cursor, staging + start)
    if stalled(cursor, n): break                                   // s stays queued
    queue.pop; clear enqueuedBits[s]
    n = ApplyRegionCap(cursor, 0, n)
    frameRegions[regions] = { s, start, n, FIRST_SLICE | (cursor.done ? FINAL_SLICE : 0) }
    rootRefs[start + t] = b3vMakeRootTriRef(start + t) for t in 0 .. n-1
    regions++
    if not cursor.done:                                            // becomes the active region
        handoff = regions - 1
        active = { cursor, revision = cursor.sourceRevision, s, B, emitted = n, active = 1 }
        break
stats.gatherWork = work
```

Rules:

- **Budgets.** `triangles <= maxTrianglesPerFrame` and `work <= maxGatherWorkPerFrame` hold for every frame. The provider never writes past `left()` and never spends past `workBudget`, and the first region of a frame is gathered with the same limits. A region with `T` triangles finishes in `ceil(T / maxTrianglesPerFrame)` frames when work is not the limit.
- **Scratch.** The resumed region is always `frameRegions[0]` and uses `activeRegionScratch` (flag `ACTIVE_SCRATCH`). New regions use `rasterScratch[r]`. Phase 3 initializes a scratch (Section 9.7) only for `FIRST_SLICE` regions, so a resumed slice continues from the values its earlier slices left.
- **Handoff.** A new region that ends the frame not done (`handoff`) rasterizes into `rasterScratch[handoff]`. After the phase 4 commit, phase 4b copies that scratch (2,744 bytes) into `activeRegionScratch`. The copy runs after region 0 has been committed, so the two never conflict, and at most one region is active at any time.
- **Commit.** Phase 4 commits only `FINAL_SLICE` regions. Until then, readers see the block as it was before the region started.
- **Same result as unsliced.** Slices visit the provider's set in one fixed order, and phase 3 applies the Section 9.7 update rule in that order. A region gathered across frames therefore produces codes bit-identical to the same region gathered in one call (G7).
- **Restart on source change.** The provider validates its cached region on every resume (Section 13.2). On a mismatch it restarts the set from the beginning with a new `sourceRevision`, so the triangles of that call are the start of the new set: the slice is flagged `FIRST_SLICE` and the scratch is reset. Geometry compares `cursor.sourceRevision` with `active.revision` first, and only then resets `active.emitted` and applies `maxTrianglesPerRegion`. A restarted slice is therefore never capped against the old set's count, and never marked truncated or done because of it. Same-count edits and reorders are detected through the bridge's static revision and fingerprint, not through counts.
- **Stalls.** A stalled call changes nothing. A new region stays queued and the frame's gather ends.
- **Scrolling** drops the active region when its block leaves the window (Section 9.4). `RequestBuild` may enqueue the active slot again; it is processed again after the active region completes, which is correct.
- **Build completion.** `b3vGeometry_IsBuildComplete` is false while `active.active`, and `stats.queuedRegions` counts the active region.

With defaults, a full window (131072 regions) builds in `ceil(131072 / 1000) = 132` frames when triangles are sparse, matching the "about 130 frames" figure.

### 9.7 Subdivision and rasterization (phase 3, parallel over frame regions)

`b3vRunParallelFor(tasks, RasterizeRegions, regions, 1, ctx)`. Region `r` writes only its scratch: `activeRegionScratch` when flagged `ACTIVE_SCRATCH`, otherwise `rasterScratch[r]` (Section 9.6).

Scratch init, only for `FIRST_SLICE` regions: `dist[j] = FLT_MAX`, `align[j] = 0` for the 343 interior samples `j = (lz * 7 + ly) * 7 + lx`. A continued slice keeps the values left by the previous slice.

Per root ref, depth-first with a fixed local stack (`3 * maxSubdivDepth + 1` entries, at most 37):

```
push root
while stack not empty:
    ref = pop
    tri = b3vDecodeTriRef(ref, &staging[ref.triIndex])
    box = AABB(tri) expanded by 2h
    window = [lo * h, (lo + 6) * h] per axis
    if box does not overlap window: continue                        // cull
    sample range per axis: s0 = max(0, ceil(box.lo / h) - lo), s1 = min(6, floor(box.hi / h) - lo)
    count = product of (s1 - s0 + 1) over axes (0 if any empty)
    if count > subdivSampleThreshold and depth(ref) < maxSubdivDepth and maxExtent(AABB(tri)) > 2h:
        push children in code order 3, 2, 1, 0 (so 0 pops first)
        continue
    RasterizeLeaf(tri, sample range)
    MarkLeafOcclusion(tri)                                          // 14^3 sub-voxels of the region
```

Triangles whose unexpanded axis-aligned extent is already `<= 2h` cannot shrink their `2h`-expanded sample box meaningfully by midpoint subdivision, so they stop cleanly without expanding into max-depth leaves.

`RasterizeLeaf` for every sample `(lx, ly, lz)` in range, `p = (lo + l) * h`:

```
q = ClosestPointOnTriangle(p, tri.a, tri.b, tri.c)               // Ericson, Real-Time Collision Detection 5.1.5
dv = p - q; dist = |dv| / h                                       // voxels
if dist >= 2.0: skip
n = cross(b - a, c - a)
if |n|^2 < 1e-12 * (max edge length)^4: signed = +dist, alignment = 0        // degenerate: unsigned outside
else: sd = dot(dv, n); signed = (sd >= 0 ? dist : -dist)
      alignment = (dist > 1e-6) ? |sd| / (|n| * |dv|) : 1
j = sample index
if |signed| < |dist[j]| - 1e-5 or ( | |signed| - |dist[j]| | <= 1e-5 and alignment > align[j] ):
    dist[j] = signed; align[j] = alignment
```

`MarkLeafOcclusion` clips the sub-voxel range per axis to the triangle bounds expanded by `r = 0.5 * subH * sqrt(3)`, skips bits already set, rejects centers whose plane distance exceeds `r` (`dot(p - a, n)^2 > 1.001 * r^2 * |n|^2`), and sets the bit when `|p - ClosestPointOnTriangle(p)| <= r`. The occlusion scratch is cleared only for `FIRST_SLICE` regions; bits accumulate by OR, so the result does not depend on slicing.

The alignment tie-break prefers the face-like candidate at shared edges and vertices, which fixes the sign flicker of naive closest-triangle signing. Processing order (root refs ascending, DFS order fixed) makes results independent of threading.

### 9.8 Commit (phase 4, serial in frame-region order)

```
for r in 0 .. regions-1:
    if not (flags & FINAL_SLICE): continue                  // active region, more slices to come
    s = slot; scratch as in phase 3; touched = any dist[j] != FLT_MAX
    if not touched:
        if blockIndex[s] != NULL: free it, blockIndex[s] = NULL, occupancy[s] = 0, markHaloDependents(B)
        continue
    if blockIndex[s] == NULL:
        if freeList empty: stats.blockOverflows++; continue
        blockIndex[s] = pop freeList; meta = {B, 0, 0}; fill all 512 codes with 0 and 64 words with 0
    write interior codes: sdf[l] = (dist == FLT_MAX) ? 0 : encode(dist)
    copy the 64 occlusion scratch words (halo bits are zero until phase 5)
    occupancy[s] = meta.occupiedCount = popcount of the 64 words          // interior only, 0..2744
    markHaloDependents(B)   // sets haloDirty on slot(B) and slot(B - e), e in {0,1}^3 \ {0}, when in window
// phase 4b: if handoff >= 0: copy rasterScratch[handoff] into activeRegionScratch (Section 9.6)
```

Halo-only blocks are never allocated: an untouched region is freed even when a neighbor's interior has surface samples next to it. Lookups across that boundary are served by the neighbor fallback of Section 9.2, so the pool holds only blocks with surface samples in their own interior.

**Pool overflow.** When `freeList` is empty, a touched region that has no block yet is skipped and `stats.blockOverflows` grows by one; nothing else changes. The slot keeps `B3V_NULL_BLOCK`, its `enqueuedBits` bit is already clear, and other blocks, the free list and the halo state are untouched. Blocks freed later (scroll, untouched rebuild) return to `freeList`, and a later `RequestBuild` or scroll re-enqueue can then store the region.

What a query sees in an overflowed block `B` is fixed by the Section 9.2 rule, because the block is simply unallocated:
- **Interior cells:** a trilinear cell whose 8 corners all belong to `B` (cell base local `l` in `[0, 5]` on every axis), or whose other corners fall in blocks that are also unallocated, reads unset: `SampleSdf` returns `+2h` and `SampleSdfCell` reports `allocated = false`. The surface triangles that overflowed are lost until the region is rebuilt.
- **Boundary cells:** a cell whose base has local `l == 6` on some axis, so that its corners reach an allocated `+x`, `+y` or `+z` neighbor, still reads that neighbor's real boundary codes through the neighbor fallback. Its corners in `B` read `+2`, and `SampleSdfCell` reports `allocated = true`.

Hi-Res Occlusion bits in `B` are all clear.

### 9.9 Halo copy pass (phase 5, parallel over the halo worklist)

Collect dirty slots with an allocated block into `haloWorklist` in ascending slot order and clear the bits. Each block writes only its own halo and reads neighbor interiors, which are final after phase 4. Occlusion halo bits share `uint64_t` words with interior bits that other blocks read, so the pass runs as 8 consecutive `b3vRunParallelFor` calls, one per parity color `(B.x & 1) | (B.y & 1) << 1 | (B.z & 1) << 2` of the absolute block coordinate. Two blocks of one color are never `+x`, `+y`, `+z` neighbors, so no word is read and written concurrently.

```
for each halo sample l in [0,7]^3 with any component == 7:
    e = (lx == 7, ly == 7, lz == 7)
    N = B + e; ln = l - 7e                                         // ln is interior (0..6)
    sdf[B][l] = (N in window and allocated) ? sdf[N][ln] : 0

for each halo sub-voxel o in [0,15]^3 with any component >= 14:
    e = (ox >= 14, oy >= 14, oz >= 14)
    N = B + e; on = o - 14e                                        // halo 14, 15 map to neighbor 0, 1
    occBit[B][o] = (N in window and allocated) ? occBit[N][on] : 0
```

### 9.10 Colliders

`b3vGeometry_SetColliders` copies up to `colliderCapacity` records, computes `colliderBounds[i] = b3vColliderBounds(c)` inflated by `colliderQueryMargin`, and rebuilds the collider spatial hash (Section 16.5). `b3vGeometry_QueryCollidersAtPoint` visits the point's bucket plus the overflow list, keeps candidates whose inflated bounds contain the point, sorts them ascending (insertion sort, at most a few dozen), and writes up to `capacity`.

`b3vGeometry_QueryCollidersInAABB` collects the unique hash buckets of the query box (at most 64), merges their ascending entry lists and the overflow list without allocating, and keeps colliders whose inflated bounds overlap the box (touching counts). A box that fills all 64 bucket slots while the hash has more buckets scans every stored collider instead. An inverted or NaN box returns 0.

Signed distances (`b3vColliderSignedDistance`), with `q = b3InvRotateVector(rotation, p - center)`:

- Sphere: `d = |q| - r`, `n = q / |q|` (fallback `(0, 1, 0)` when `|q| < 1e-6`).
- Capsule: `qs = (0, clamp(q.y, -hy, hy), 0)`, `d = |q - qs| - r`, `n = normalize(q - qs)` (same fallback, rotated).
- Box (exact): `a = |q| - he`; outside `d = |max(a, 0)|`, inside `d = max(a.x, a.y, a.z)`; normal from the gradient of the outside term, or the axis of the largest `a` inside, signed by `q`.
- The local normal is rotated back with `b3RotateVector(rotation, n)`.

`b3vColliderPointVelocity(c, p) = c.linearVelocity + cross(c.angularVelocity, p - c.center)`.

### 9.11 Hi-Res Occlusion queries and ray cast

All coordinates below are absolute sub-voxel coordinates with edge `subH = b3vGeometry_GetOcclusionVoxelSize() = h / 2`.

- `IsOccluded(v)`: block from `b3vFloorDiv(v, 14)`, local `v - 14B`, bit test; false outside the window or when unallocated.
- `IsOccludedAt(p)`: `v = floor(p / subH)`.
- `CountOccludedPoints(v0, n)`: walks the overlapped blocks and sums popcounts of masked 16-bit rows; unallocated and empty blocks are skipped.
- `GetBlockOccupancy(B)`: interior occluded sub-voxel count in `[0, 2744]`.
- `GetTerrainComplexity(p)`: block `Bc` of `b3vFloorDiv(floor(p / h), 7)`; sum `occupancy` over `Bc + {-1,0,1}^3` (zero outside the window), divided by `27 * 2744`.
- `Raycast`: Amanatides-Woo DDA over sub-voxel cells (cell `v` spans `[v * subH, (v + 1) * subH)`). Start cell is `floor(origin / subH)`. If the start cell is occluded the hit is at fraction 0 with normal `-normalize(translation)`. Each step crosses the face with the smallest `tMax`; on entering an occluded cell, report `fraction = tEnter`, `point = origin + fraction * translation`, `normal = -sign(dir axis) * axis`, and the sub-voxel coordinate. Stop at `fraction > 1` or after `B3V_MAX_RAY_STEPS` steps.

### 9.12 Manual local-build mode

`autoBuild = false`: scrolling still frees blocks that leave the window but enqueues nothing. Only `b3vGeometry_RequestBuild(bounds)` and `b3vGeometry_RequestFullBuild()` enqueue regions. This reproduces the "build only the boss room" mode from the talk. `b3vGeometry_EnableAutoBuild(true)` immediately enqueues every unallocated in-window slot in Section 9.5 order.

---

## 10. Turbulence Module Algorithms

### 10.1 Grid

Cells: `Nc = cellCountX * cellCountY * cellCountZ` (default `64 x 32 x 64 = 131072` cells at 1 m, a 64 x 32 x 64 m box). Cell `(x, y, z)` with absolute cell coordinate `O + (x, y, z)` spans anchor-space `[(O + x) * hc, (O + x + 1) * hc)`; its center is `(O + x + 0.5) * hc`. Cell index `c(x, y, z) = x + Nx * (y + Ny * z)`. With Geometry present, `hc / h` is an integer, so with `k = max(1, lround(hc / subH))` (4 at `hc = 1`, `h = 0.5`) every cell covers exactly the half-open block of occlusion sub-voxels `[(O + x) * k, (O + x) * k + k)` per axis (64 sub-voxels at the defaults).

**Staggered MAC storage.** The simulated velocity lives on cell faces; pressure, divergence and all masks live at cell centers:

| Array | Count | Index | Face position (anchor space) | Lies between cells |
|---|---|---|---|---|
| `uX` | `(Nx + 1) * Ny * Nz` | `fX(x, y, z) = x + (Nx + 1) * (y + Ny * z)`, `x` in `[0, Nx]` | `((O.x + x) hc, (O.y + y + 0.5) hc, (O.z + z + 0.5) hc)` | `(x - 1, y, z)` and `(x, y, z)` |
| `uY` | `Nx * (Ny + 1) * Nz` | `fY(x, y, z) = x + Nx * (y + (Ny + 1) * z)`, `y` in `[0, Ny]` | `((O.x + x + 0.5) hc, (O.y + y) hc, (O.z + z + 0.5) hc)` | `(x, y - 1, z)` and `(x, y, z)` |
| `uZ` | `Nx * Ny * (Nz + 1)` | `fZ(x, y, z) = x + Nx * (y + Ny * z)`, `z` in `[0, Nz]` | `((O.x + x + 0.5) hc, (O.y + y + 0.5) hc, (O.z + z) hc)` | `(x, y, z - 1)` and `(x, y, z)` |

For a face `f` on axis `a`, `lo(f)` and `hi(f)` are its two cells; `lo` is outside the grid for index 0 on axis `a` and `hi` is outside for index `N_a`. Such faces are **domain boundary faces**. A face is a **solid face** when `lo` or `hi` is inside the grid and flagged `B3V_CELL_SOLID`; its prescribed velocity is

```
solidFaceVel(f) = both lo and hi solid: 0.5 * (solidVelocity[lo].a + solidVelocity[hi].a)
                = only one solid cell s: solidVelocity[s].a
```

Every other face is an **open face** (interior fluid-fluid faces and domain boundary faces next to a fluid cell).

`uXs`, `uYs`, `uZs` are same-sized scratch arrays (advection target and recentering buffer). `velocity[Nc]` (`b3Vec3`) is the cell-centered output: after projection each cell stores the average of its two opposing faces per axis (Section 10.12, step 5). It feeds `b3vTurbulence_SampleWind`, the buffer view and GPU upload, so consumers never need to understand the staggered layout.

The MAC layout is chosen over a collocated grid because divergence, Laplacian and gradient are exactly compatible on stored faces, so the projection removes divergence without a checkerboard mode (Section 21, D5).

### 10.2 Step order (`b3vTurbulence_Step`)

```
dt = min(timeStep, maxTimeStep); time += dt
1. Age emitters: remaining -= dt for emitters with lifetime; destroy expired ones (ascending slot order).
2. Rebuild the emitter hash and the indoor hash when dirty (Section 10.7).
3. If simulation is disabled or not allocated: stats only, return.
4. Recenter (Section 10.3).
5. Masks and solids (Section 10.4), parallel over cells.
6. Global wind injection (Section 10.5), parallel over faces (uX, then uY, then uZ).
7. Emitter injection (Section 10.7), serial over emitters in slot order, faces in index order per axis.
8. Advection (Section 10.9), parallel over faces, reads uX/uY/uZ, writes uXs/uYs/uZs, then swap.
9. Vorticity confinement (Section 10.10), three parallel passes (cells, cells, faces).
10. Damping on every face: u *= 1 / (1 + velocityDamping * dt), parallel over faces.
11. Boundary conditions on faces (Section 10.11).
12. Projection on the stored MAC faces (Section 10.12): divergence, solve, gradient subtract,
    residual, cell-centered output.
13. Stats (serial reductions over per-cell arrays in index order).
```

### 10.3 Recentering

```
fc = floor(b3vToLocal(anchor, focus) / hc)           // focus cell
desiredO = fc - Nc / 2 (per axis)
if first step: O = desiredO; every face u = fallbackWind(face position).a; pressure = 0;
    velocity = cell averages of the faces (Section 10.12, step 5)
else if any |fc - (O + N / 2)| >= recenterCells:
    shift = desiredO - O
    for each axis array (uX, uY, uZ) and each face index (x, y, z) of that array:
        old = (x, y, z) + shift                      // same integer shift on every face lattice
        scratch[f] = old inside that face lattice ? u[old] : fallbackWind(face position of f).a
    swap face arrays with their scratch arrays
    pressure: copied the same way over cells (0 for new cells), through divergence as the temporary buffer
    velocity: recomputed from the shifted faces (Section 10.12, step 5)
    O = desiredO
```

Copied faces are bit-exact (Section 18.2, T10).

### 10.4 Solids and dual-mask injection filter

Per cell (parallel), with `c` the cell center:

```
count = geometry ? CountOccludedPoints(cell sub-voxels, k^3) : 0
occlusion[cell] = (uint8)(count / k^3 * 255 + 0.5)
solid = exists axis a: columns_a >= solidThreshold * k^2    // columns_a: of the k^2 sub-voxel columns
                                                            // along a, those with an occluded sub-voxel
solidVelocity[cell] = (0, 0, 0)                          // terrain and fluid cells
for each collider index from QueryCollidersAtPoint(c) with B3V_COLLIDER_OCCLUDES_WIND:
    if b3vColliderSignedDistance(collider, c) <= 0: solid = true; flags |= COLLIDER;
        solidVelocity[cell] = b3vColliderPointVelocity(collider, c)   (first collider in ascending index wins; stop)
indoor = indoorWeight(c) >= 0.5
boundary = cell on the outer layer of the grid

// (1) Terrain Complexity Mask from Geometry block occupancy
C = geometry ? GetTerrainComplexity(c) : 0
maskT = 1 - smoothstep(complexityLow, complexityHigh, C)

// (2) Previous-frame Pressure Delta Mask
pN = |pressure[cell]| / (hc * max(|globalWind|, minMaskWindSpeed))     // pressure still holds last frame's solution
maskP = 1 - smoothstep(pressureMaskLow, pressureMaskHigh, pN)

injectionWeight[cell] = solid ? 0 : maskT * maskP * (1 - indoorWeight(c))
```

**Solid rule.** Occlusion is a thin surface shell, so a volume fraction would miss floors and walls. The cell is solid when a surface covers at least `solidThreshold` of its cross-section along some axis. Flat floors and walls about 0.25 m or thicker (and single triangle planes) mark the boundary cells they cross without marking the open cells next to them; a 0.01 m pole covers too few columns and stays open. A cell with fewer than `solidThreshold * k^2` occluded sub-voxels is rejected without scanning columns.

**`solidVelocity` storage.** `b3Vec3 solidVelocity[N]` (12 bytes per cell, Section 15.2) is written exactly once per step, by this pass, and only at index `cell`. Every cell is written (zero unless a collider covers its center), so no stale value survives a recenter or a collider leaving. All later passes (advection 10.9, vorticity 10.10, boundary conditions 10.11, projection 10.12) only read it, and each of them is a separate `b3vRunParallelFor` call that starts after this pass completes, so the array is race-free. A neighbor `n` is treated as solid exactly when `cellFlags[n] & B3V_CELL_SOLID`, and its velocity is `solidVelocity[n]` (zero for terrain).

The default edges `complexityLow = 0.01` and `complexityHigh = 0.06` are scaled for surface-shell occupancy: one flat surface through the 3x3x3 neighborhood gives roughly 0.05. `maskT` suppresses injection near cliff bases and crevices (dense occupancy). `maskP` uses the magnitude `|pressure|`, never the signed value, so it suppresses injection where the previous solve produced high `|p|`: positive pressure in windward stagnation pockets and negative pressure in leeward suction eddies. Open areas get full injection, so global wind flows as waves while sheltered pockets keep their own eddies (automatic sheltering).

### 10.5 Global wind injection

For every open face `f` on axis `a`: `wf = ` the mean of `injectionWeight` over the cells `lo(f)` and `hi(f)` that lie inside the grid (one cell for domain boundary faces), then `u[f] += saturate(injectionRate * dt * wf) * (globalWind.a - u[f])`. Solid faces are skipped (they are overwritten in Section 10.11). Relaxation, not addition, so speed never exceeds the global wind by injection alone.

### 10.6 Indoor volumes

`b3vTurbulence_SetIndoorVolumes` converts definitions to anchor space and rebuilds the indoor hash. Indoor weight at `p`:

```
for each candidate volume (indoor hash point query, ascending index):
    q = InvRotate(rotation, p - center); a = |q| - halfExtents
    outside = |max(a, 0)|; dBox = outside > 0 ? outside : max(a.x, a.y, a.z)
    w = 1 - smoothstep(0, blendDistance, dBox)        // 1 inside, 0 beyond blend
weight = max over candidates
```

Indoor cells receive no global wind and their boundary cells receive no atmospheric fallback. Local emitters still act inside indoor volumes.

### 10.7 Emitters: registry, hash, analytic evaluation

Registry: slot array of `b3vWindEmitter`, `generation[]`, `remaining[]`, LIFO free list. Create pops a slot (returns null id when full), increments the generation, stores `b3vMakeWindEmitter`. Destroy validates the generation, zeroes `packedBits` (inactive), pushes the slot, marks the hash dirty. Transform or intensity changes mark the hash dirty only when bounds change.

Hash: built from `b3vWindEmitterBounds(e, fallbackRangeScale)` of active slots (the larger range covers both modes), cell size `emitterCellSize`, emitters touching more than `maxCellsPerEmitter` cells go to the overflow list.

Analytic evaluation `b3vEvaluateWindEmitter(e, p, time, rangeScale, seed)`:

```
q = InvRotate(e.rotation, p - e.position)
R = e.radius * rangeScale; H = e.halfExtents * rangeScale
shape normalized distance n (outside if n > 1):
    sphere:   n = |q| / R
    box:      n = max(|q.x| / H.x, |q.y| / H.y, |q.z| / H.z)
    cylinder: n = max(sqrt(q.x^2 + q.z^2) / R, |q.y| / H.y)
    cone:     if q.y < 0 or q.y > H.y: outside; rAllowed = max(R * q.y / H.y, 1e-4)
              n = max(sqrt(q.x^2 + q.z^2) / rAllowed, q.y / H.y)
s = saturate((n - inner) / max(1 - inner, 1e-4))
weight: constant 1; linear 1 - s; smooth 1 - smoothstep(0, 1, s); power (1 - s)^falloffExponent
axis = Rotate(e.rotation, (0,1,0))
radialLocal = (sphere, box) ? q : (q.x, 0, q.z)
radialDir = |radialLocal| > 1e-6 ? Rotate(rotation, radialLocal / |radialLocal|) : 0
tangentDir = |(q.x, 0, q.z)| > 1e-6 ? normalize(cross(axis, Rotate(rotation, (q.x, 0, q.z)))) : 0
v = axialSpeed * axis + radialSpeed * radialDir + swirlSpeed * tangentDir
if turbulence > 0: v *= (1 + turbulence * b3vValueNoise3(p * turbulenceFrequency + time * 0.75 * (1,1,1), seed ^ slotHash))
return intensity * weight * v
```

`slotHash = b3vHashU32((uint32_t)slot)`, so each emitter has its own noise pattern. `b3vWindEmitterWeight` returns `intensity`-free `weight` (0 outside).

Grid injection (non-`ANALYTIC_ONLY`, non-`CALM_ZONE` emitters): for each open face `f` on axis `a` whose position `xf` lies in the emitter bounds (rangeScale 1), visiting uX, then uY, then uZ in index order, with `w = b3vWindEmitterWeight(e, xf, 1)` and `ve = b3vEvaluateWindEmitter(e, xf, time, 1, seed)`: `u[f] += saturate(emitterCoupling * dt * w) * (ve.a - u[f])`. Calm zones instead apply `u[f] *= 1 - saturate(emitterCoupling * dt * w * intensity)`. Emitters inject into indoor cells too.

### 10.8 Fallback (analytic) wind

```
fallbackWind(p):
    atmo = globalWind * fallbackAttenuation * (1 - indoorWeight(p))
    if geometry:
        if IsOccludedAt(p): atmo = 0
        else atmo *= lerp(1, maskT(p), fallbackOcclusionStrength)
    calm = 1
    v = 0
    for each candidate emitter (hash point query + overflow, ascending slot):
        if CALM_ZONE: calm *= 1 - saturate(weight(e, p, fallbackRangeScale) * e.intensity)
        else:
            ve = Evaluate(e, p, time, fallbackRangeScale, seed)
            if geometry and !IGNORE_OCCLUSION and IsOccludedAt(p): ve = 0
            v += ve
    return atmo * calm + v
```

This is the out-of-range wind and the full wind when simulation is disabled. Occlusion and indoor masks remain active, as in the talk's "cutback" mode.

### 10.9 Advection

Semi-Lagrangian with a midpoint backtrace, one parallel pass per face array (each task writes only its own scratch face):

```
SampleMac(q) = ( SampleFaces(uX, q), SampleFaces(uY, q), SampleFaces(uZ, q) )
SampleFaces(u_a, q): trilinear interpolation on the face lattice of axis a (face positions of Section 10.1);
    a query outside that lattice returns fallbackWind(q).a
for each face f on axis a with position xf:
    if f is a solid face: scratch[f] = solidFaceVel(f); continue
    u0 = SampleMac(xf)                                   // own component is exactly u[f]
    xm = xf - 0.5 * dt * u0; um = SampleMac(xm)
    xb = xf - dt * um
    scratch[f] = SampleFaces(u_a, xb)
swap uX/uXs, uY/uYs, uZ/uZs
```

### 10.10 Vorticity confinement

```
Pass A (parallel over cells, writes velocity[c], vorticity[c], vorticityMagnitude[c]):
    velocity[c] = face averages of cell c (temporary; solid cells use solidVelocity[c])
    -- ends; Pass A2 starts after every velocity[c] is written --
Pass A2 (parallel over cells): w = curl(velocity) by central differences (velocity[c + e] - velocity[c - e]) / (2 hc),
    solid neighbors read as solidVelocity[n], outer neighbors as the cell itself;
    vorticity[c] = w; vorticityMagnitude[c] = |w|
Pass B (parallel over non-solid cells, writes only velocity[c] as the force buffer):
    eta = gradient(vorticityMagnitude) by central differences; N = eta / (|eta| + 1e-6)
    velocity[c] = vorticityStrength * hc * cross(N, vorticity[c])       // force per unit mass
    solid cells: velocity[c] = 0
Pass C (parallel over open faces): u[f] += dt * mean of velocity[lo].a and velocity[hi].a over the cells inside the grid
```

Each pass is a separate `b3vRunParallelFor` call. `velocity` serves only as scratch here and is rewritten in Section 10.12, step 5.

### 10.11 Boundary conditions

Parallel over faces, each task writes only its own face:

- Solid faces: `u[f] = solidFaceVel(f)` (Neumann: the normal velocity of the solid; zero for terrain).
- Domain boundary faces whose inside cell is not solid: `u[f] = atmosphericWind(face position).a` (global wind modulated by indoor weight and calm zones, excluding emitters already present in the grid and without `fallbackAttenuation`), so open-air inflow matches interior global wind without seams (`fallbackAttenuation` applies only to `fallbackWind` in Section 10.13). The pressure solve treats the outside as `p = 0` (Dirichlet), so these faces are still corrected by the gradient subtract.

### 10.12 Pressure projection (Red-Black Gauss-Seidel on MAC faces)

The projection works directly on the stored faces. Divergence, Laplacian and gradient use the same one-cell stencil, so the solve's linear residual equals the divergence of the stored projected faces.

```
1. Divergence (parallel over cells, writes divergence[c]):
       non-solid c: div[c] = ( (uX[fX(x+1,y,z)] - uX[fX(x,y,z)]) + (uY[fY(x,y+1,z)] - uY[fY(x,y,z)])
                             + (uZ[fZ(x,y,z+1)] - uZ[fZ(x,y,z)]) ) / hc
       solid c:     div[c] = 0
   divergenceInitial = RMS of div over solvable cells (serial sum, ascending index).
2. Solve, warm-started from last frame's pressure:
   repeat pressureIterations times:
       for color in (red: (x+y+z) even, black: odd):           // parallel inside a color
           for each non-solid cell c of that color:
               sum = 0; count = 0
               for each of the 6 faces of c, with n the cell across it:
                   if n outside grid: count += 1                       (Dirichlet p = 0, adds 0)
                   else if cellFlags[n] & B3V_CELL_SOLID: continue     (solid face: Neumann, excluded)
                   else: sum += p[n]; count += 1
               if count == 0: p[c] = 0; continue                       (enclosed cell)
               pNew = (sum - hc^2 * div[c]) / count
               p[c] = p[c] + relaxation * (pNew - p[c])
3. Gradient subtract (parallel over faces, each task writes only its own face):
       solid face: unchanged (keeps solidFaceVel)
       open face:  pLo = lo inside ? p[lo] : 0;  pHi = hi inside ? p[hi] : 0
                   u[f] -= (pHi - pLo) / hc
4. Residual (parallel over cells, writes divergence[c]): recompute step 1 from the projected uX, uY, uZ;
       divergenceResidual = RMS over solvable cells (serial sum, ascending index).
5. Cell-centered output (parallel over cells, writes velocity[c]):
       solid c:            velocity[c] = solidVelocity[c]
       enclosed c:         velocity[c] = (0, 0, 0)
       other c:            velocity[c] = ( 0.5 * (uX[fX(x,y,z)] + uX[fX(x+1,y,z)]),
                                           0.5 * (uY[fY(x,y,z)] + uY[fY(x,y+1,z)]),
                                           0.5 * (uZ[fZ(x,y,z)] + uZ[fZ(x,y,z+1)]) )
```

A **solvable cell** is a non-solid cell with `count >= 1`. An **enclosed cell** is a non-solid cell with `count == 0`: all 6 neighbors are inside the grid and solid, so all its faces are solid faces.

**Exact compatibility.** For a solvable cell, the gradient subtract changes each open face by `(pHi - pLo) / hc`. Solid faces do not change, and outside neighbors contribute `p = 0`. The new divergence is therefore exactly `div[c] - (sum_c - count_c * p[c]) / hc^2`, the residual of the equation step 2 relaxes. `divergenceResidual` is measured from the stored projected faces themselves (step 4), not from a separate operator, so it decreases as Gauss-Seidel converges. With enough iterations it falls by any requested factor (T6 requires at least 10x).

**Enclosed cells.** The solve never divides by `count`: it sets `p[c] = 0`, step 3 leaves all its faces at `solidFaceVel`, step 5 writes zero velocity, and the cell is excluded from both RMS values and from `stats.maxSpeed`. No `NaN` or infinity can be produced. `count` depends only on `cellFlags`, which are fixed for the step, so it is not cached.

Each color reads only the other color and each face pass writes only its own face, so results are independent of thread partitioning. `stats.divergenceInitial` and `stats.divergenceResidual` are both reported.

### 10.13 Sampling (`b3vTurbulence_SampleWind`)

```
fb = fallbackWind(p)
if simulation off: return fb
dCells = distance from p to the nearest grid face, in cells (negative outside)
simWeight = smoothstep(0, blendCells, dCells)
if simWeight <= 0: return fb
vs = SampleGrid(velocity, p) + sum of ANALYTIC_ONLY emitters at p (fallbackRangeScale 1)
return lerp(fb, vs, simWeight)
SampleGrid: trilinear on the cell-centered output velocity[] (Section 10.12, step 5); positions outside the
    grid return fallbackWind(position)
```

**Fluid-filtered surface and collider sampling.** `SampleGrid` never reads the solver buffers differently; it only chooses which cells to read. The owning cell is `(ix, iy, iz) = clamp(floor(g), 0, cells - 1)`.

- Owning cell fluid: trilinear over the 8 corners, skipping solid corners and renormalizing by the remaining weight (the plain trilinear result, bit for bit, when every corner is fluid; `velocity[owner]` when the remaining weight is at most `1e-6`). A sample just above a solid floor keeps the full fluid speed instead of being averaged with the zero velocity of the floor cell, and the corners never reach past the cell that owns the sample, so a one-cell wall never leaks wind to its lee side.
- Owning cell solid and `INDOOR`: zero.
- Owning cell solid, otherwise: if the cell above is neither solid nor indoor, the fluid-filtered sample at `(g.x, iy + 1.5, g.z)`. Floor surface cells, hill slopes and anything resting on them (leaves, grass nodes, low bodies) read the air just above them. Downward and sideways probes are never used for terrain, so walls, enclosed interiors and deep solids keep reading their stored zero velocity.
- Owning cell is a collider cell (`B3V_CELL_COLLIDER`) with no open cell above: the mean `velocity[]` of the open `-X, +X, -Z, +Z` neighbors in that order; with none open, `solidVelocity` when its length exceeds `1e-3` m/s, else `velocity[owner]`. Open air is preferred over the collider's own velocity so that a body sampling wind at its own center (`b3vBridge_ApplyWind`) sees the surrounding flow rather than its own motion, which would cancel the push.

Batch sampling is the same per point. All sampling is `const` and thread-safe between steps.

---

## 11. Thermal Conductor Module Algorithms

### 11.1 Nodes and links

Nodes live in one array (capacity 32768), are added in batches and never moved. After `AddNodes` the link graph is dirty and rebuilds at the next step:

```
build the node point hash (cell = 2 * maxRadius * linkDistanceScale, points = node positions, stride 64)
for each node i (parallel):
    candidates = all j != i in the 27 neighbor buckets (unique bucket list, Section 16.5) with
                 |pi - pj| <= (ri + rj) * linkDistanceScale
    sort candidates by (distance, index); keep the first maxLinksPerNode
    write into a per-node fixed slot range [i * L, i * L + L) and record the count
compact serially into CSR linkStart / linkTargets (ascending node, then sorted order)
```

Links are directed gather lists ("j can heat i"). Elevation differences are handled naturally because distances are 3D.

### 11.2 State machine (time-based exposure)

| From | Condition | To | Event |
|---|---|---|---|
| Idle | input > 0 | Heating | none |
| Heating | `heatAccum >= igniteTime` | Burning (`burnElapsed = 0`) | Ignited |
| Heating | `heatAccum <= 0` and input == 0 | Idle | none |
| Burning | `burnElapsed >= burnDuration` | BurnedOut | BurnedOut |
| Heating, Burning | forced extinguish | Idle, `heatAccum = -igniteTime * extinguishWetness`, flag EXTINGUISHED | Extinguished |
| Idle, Heating | forced ignite (flammable) | Burning, `incomingDir = 0`, flag FORCED_IGNITE | Ignited |
| BurnedOut | `b3vThermal_ResetNode` | Idle, all accumulators zero | none |

Nonflammable nodes (`B3V_NODE_NONFLAMMABLE`) ignore all input and forced ignition and stay Idle. They still take part in link building, so they block nothing but never burn.

### 11.3 Step (`b3vThermal_Step`)

```
time += dt
1. Rebuild links if dirty.
2. Heat sources (serial, in insertion order): for each node j in QuerySphere(source.position, source.radius):
       overlap if |pj - c| <= r + rj
       heatRise: sourceInput[j] += rate
       forcedIgnite: pending ignite flag; forcedExtinguish: pending extinguish flag (extinguish wins)
   Age sources: remaining -= dt; remove (stable compaction) when remaining <= 0.
3. Snapshot and wind (parallel per node j, writes only prevState[j] and windAtNode[j]):
       prevState[j] = node[j].state
       windAtNode[j] = (prevState[j] == Burning and turbulence) ? SampleWind(pj) : 0
4. Gather and update (parallel per node i, writes only node i and transition[i]):
       reads of other nodes use only prevState[j], windAtNode[j] and the immutable position and radius of j;
       node[j].state, heatAccum and burnElapsed of j != i are never read in this pass
       input = sourceInput[i]; dir = 0
       for each link j of i with prevState[j] == Burning:
           d = normalize(pi - pj)
           windFactor = clamp(1 + windSpreadScale * dot(windAtNode[j], d), minWindFactor, maxWindFactor)
           slopeFactor = 1 + upSlopeBoost * max(0, dot(d, upAxis))
           c = spreadRate * windFactor * slopeFactor
           input += c; dir += c * d
       apply forced flags, then the state machine with:
           Heating/Idle: heatAccum += input * dt if input > 0, else heatAccum = max(0 if not wet, heatAccum - coolingRate * dt)
                         (wet nodes with negative heatAccum recover toward 0 at coolingRate)
           on ignition from links: incomingDir = normalize(dir) (zero if |dir| < 1e-6)
           Burning: burnElapsed += dt; burnProgress = saturate(burnElapsed / burnDuration)
       flameTilt (burning only): wh = w - dot(w, up) * up; tilt = wh * windTiltScale, clamped to length maxFlameTilt
       transition[i] = event type + 1, or 0
   Nodes that ignite this step only heat neighbors from the next step (Jacobi update, order independent).
5. Events (serial, ascending node): append for transition[i] != 0; when full, droppedCount++.
6. Clear sourceInput and pending flags.
```

**Race freedom and one hop per step.** Pass 3 and pass 4 are separate `b3vRunParallelFor` calls, so pass 4 starts only after every `prevState` entry is written. In pass 4 a task writes only node `i` and `transition[i]` and reads neighbor data only from `prevState` and `windAtNode`, which no task writes during that pass, so there is no C data race. A node whose state changes in pass 4 (ignition, burn-out, forced flags) is still seen with its pre-step state by every neighbor, which gives two guarantees:
- fire advances at most one link per step, whatever the worker count or node order;
- results are bit-identical between serial and shuffled task execution (Section 18.3, H13).

The flame-tilt wind reads `windAtNode[i]`, which was sampled for nodes already burning before the step. A node that ignites in pass 4 receives its first tilt in the next step.

`b3vThermal_GetEvents` returns the events of the last step (the array is cleared at step start). CPU systems (monster flee, spawn smoke effects) read it after `b3vThermal_Step`.

---

## 12. Tiny Physics Module Algorithms

### 12.1 Shapes

All builders center vertices on the vertex centroid. For polyhedra `circumRadius = max |v|`.

| Builder | Vertices (before centering) | inRadius |
|---|---|---|
| Tetra(R) | `(1,1,1), (1,-1,-1), (-1,1,-1), (-1,-1,1)` scaled by `R / sqrt(3)` | `R / 3` |
| Box(he) | 8 corners `(+-he.x, +-he.y, +-he.z)` in binary order x fastest | `min(he)` |
| Octahedron(r) | `+-r` on each axis: `+x, -x, +y, -y, +z, -z` | `r / sqrt(3)` |
| TriPrism(r, hh) | angles 90, 210, 330 degrees in XZ, `y = -hh` then `y = +hh` | `min(r / 2, hh)` |
| LeafQuad(hw, hl, ht) | `(+-hw, 0, +-hl)` | `ht` |
| Rock(r, seed) | 12 icosahedron vertices scaled by `r * b3vRandomRange(rng, 0.75, 1)` with `rng = b3vMakeRandom(seed, 7)` | `0.75 * r * 0.7947` (icosahedron insphere ratio) |
| Custom | welded points | override, or `0.75 * min(AABB half extents)` |
| Sphere(R) | none (`vertexCount = 0`); `circumRadius = R` | `R` |
| Capsule(r, hh) | segment endpoints `(0, -hh, 0)`, `(0, +hh, 0)`; `circumRadius = hh + r` | `r` |

Unit-mass inverse inertia from the vertex AABB half extents `e` (solid box approximation): `I = (1/3) * (e.y^2 + e.z^2, e.x^2 + e.z^2, e.x^2 + e.y^2)`, `invInertia = 1 / max(I, 1e-6)` per axis. Leaves use `e.y = max(ht, 0.05 * max(hw, hl))` so the flat axis does not produce huge inverse inertia.

Sphere and capsule use analytic unit-mass inertia instead. Sphere: `invInertia = 5 / (2 R^2)` on all axes. Capsule with `L = 2 hh`, cylinder mass `mc = L / (L + 4r/3)`, hemisphere mass `ms = 1 - mc`:

```
Iyy       = mc * r^2 / 2 + ms * 2 r^2 / 5
Ixx = Izz = mc * (r^2 / 4 + L^2 / 12) + ms * (2 r^2 / 5 + L^2 / 4 + 3 L r / 8)
```

A shape is accepted by `b3vPhysics_AddShape` only when `vertexCount` matches its type: sphere 0, capsule 2, all others 1 to 16. `b3vPhysics_Draw` draws spheres with `drawSphereFcn` and capsules with `drawCapsuleFcn`; without them it falls back to `drawBoxFcn` (bounds padded by the radius) and then `drawPointFcn`.

Welding (`b3vWeldVertices`): iterate points in order; keep a point if no kept point lies within `weldEps` (squared distance `<= weldEps^2`). O(n^2) is fine for small inputs. This handles DCC exports that duplicate positions per normal.

### 12.2 Step overview (`b3vPhysics_Step`)

```
h = dt / subStepCount
wind (parallel, once per step): windCache[i] = turbulence ? SampleWind(xi) : 0
for each substep:
    A. Integrate velocities and wake-up (parallel)
    B. Integrate positions (parallel)
    C. Terrain contacts (parallel)
    D. Collider contacts (parallel)
    E. Particle-particle (gather parallel, apply parallel) if enabled
    F. Rest detection (parallel)
G. Lifetime and kill (serial swap-remove in ascending index, so removals are deterministic)
```

Resting particles skip A-D except the wake-up test and collider contacts with moving colliders, which can wake them.

### 12.3 A. Velocities and wake-up overreaction

```
if not resting:
    v += h * (gravity + shape.windResponse / scale * (wind - v))     // linear drag toward wind
    v *= 1 / (1 + h * linearDamping); w *= 1 / (1 + h * angularDamping)
    clamp |v| <= maxLinearSpeed, |w| <= maxAngularSpeed
restTime cooldown: if restTime < 0: restTime = min(0, restTime + h)
Wake-Up Overreaction (thin shapes only):
    rel = wind - v
    if (resting or touching) and restTime >= 0 and |rel| > wakeWindThreshold:
        strength = min(1, (|rel| - wakeWindThreshold) / wakeWindThreshold + 0.5)
        horizontal = rel - dot(rel, up) * up
        axis = |horizontal| > 1e-6 ? normalize(cross(up, horizontal)) : particle local X in world
        jitter = 0.8 + 0.4 * (b3vHashCombine(b3vHashCombine(seed, (uint32_t)particleIndex), stepCounter) >> 8) / 2^24
        w += axis * wakeSpin * strength * jitter        // flips the leaf over the wind direction
        v += up * wakeLiftScale * |rel| * strength
        clear RESTING, set WOKEN, restTime = -wakeCooldown
```

The grid wind cannot slip under a flat resting leaf at 1 m resolution; this intentional exaggeration replaces that missing physics.

**Strong-wind debris wake-up (non-thin shapes).** A resting non-thin particle with `restTime >= 0` wakes when the wind drag beats static friction:

```
rel = wind - v; drive = shape.windResponse / scale * |rel|; grip = shape.friction * |gravity|
if drive > grip:
    strength = min(1, (drive - grip) / grip + 0.5)
    v += normalize(horizontal(rel)) * 0.1 * |rel| * strength + up * 0.25 * wakeLiftScale * |rel| * strength
    w += cross(up, normalize(horizontal(rel))) * 0.25 * wakeSpin * strength * jitter
    clear RESTING, set WOKEN, restTime = -wakeCooldown
```

Built-in rocks (`windResponse` 0.03, friction 0.7) and boxes (0.05, 0.6) need over 100 m/s and never wake from wind alone; light debris configured with `windResponse` 1.2 to 2.5 and low friction wakes and slides downwind in moderate wind.

**Thin-leaf glide and flutter (airborne thin shapes, no contact this substep).** With `hw = |horizontal(rel)|` and `descent = max(0, -dot(v, up))`:

```
a += up * min(wakeLiftScale * hw * descent, 0.5 * |gravity|)          // glide: slows descent in moving air
alpha = 0.5 * wakeSpin * hw * (j1 * cross(up, dirH) + j2 * dirH)        // j1, j2 in [-1, 1] from the step hash
w += h * alpha
```

Both terms vanish in still air, and the lift is capped below gravity and only opposes descent, so leaves always settle.

### 12.4 B. Positions

`x += h * v`; `q = normalize(q + 0.5 * h * (w, 0) * q)` (quaternion product with pure quaternion `w`, Box3D's `b3IntegrateRotation` math written locally because Vortexel keeps its own copy).

### 12.5 C. Terrain contact (SDF to plane)

```
if !geometry: skip
SampleSdfCell(x, &cell); if !cell.allocated: skip
dCenter = trilinear(cell)                                       // meters
Rc = shape.circumRadius * scale
if dCenter - Rc > 0: no contact                                 // circumsphere early out
n = b3vComputeRepresentativeNormal(cell.distances, upAxis)
contact point c = x - n * dCenter; plane: dot(n, y) - dot(n, c) = 0
for iteration in 1 .. contactIterations:
    for each vertex k (ascending):
        r = Rotate(q, scale * vk); sep = dot(n, r) + dCenter
        if sep >= linearSlop: continue
        u = v + cross(w, r); vn = dot(u, n)
        if vn < 0:
            kN = 1 + dot(n, cross(Iw^-1 * cross(r, n), r))           // invMass = 1, Iw^-1 = R diag(invInertia) R^T
            e = |vn| > restitutionThreshold ? shape.restitution : 0
            lambda = -(1 + e) * vn / kN ; P = lambda * n; apply(P, r)
            // Coulomb friction with the same vertex
            u = v + cross(w, r); ut = u - dot(u, n) * n
            if |ut| > 1e-6:
                t = ut / |ut|; kT = 1 + dot(t, cross(Iw^-1 * cross(r, t), r))
                lambdaT = max(-|ut| / kT, -shape.friction * lambda) ; apply(lambdaT * t, r)
position correction once after iterations:
    minSep = min over vertices of sep; if minSep < -linearSlop: x += n * (-minSep - linearSlop) * positionCorrection
w *= 1 / (1 + h * contactAngularDamping); flags |= TERRAIN_CONTACT
apply(P, r): v += P; w += Iw^-1 * cross(r, P)
```

On near-face static contacts (multiple vertices near the support plane), extra damping of slow angular velocity and small normal rebound velocity allows settling at default `contactIterations = 2` without jitter.

**Contact points by shape.** The vertex loop above runs over contact points `k` with lever arm `r`; the separation, impulse, friction and position correction formulas are the same for every shape (`R = inRadius * scale`):

| Shape | Points | Lever arm `r` |
|---|---|---|
| Sphere | 1 | `-n * R` |
| Capsule | 2 | `Rotate(q, scale * v_k) - n * R` |
| All others | `vertexCount` | `Rotate(q, scale * v_k)` |

Face settling needs at least 1 supporting point for a sphere, 2 for a capsule and 3 otherwise.

**8-Corner Representative Normal** (`b3vComputeRepresentativeNormal`):

```
s_k = (2cx - 1, 2cy - 1, 2cz - 1) for k = cx + 2cy + 4cz     // unit-cube corner directions from the cell center
g = sum over k of d_k * s_k                                    // ascending k
if dot(g, g) < 1e-12: return fallback
return g / |g|
```

For a planar field `d = dot(m, p) + c`, `g = 4 h m`, the exact outward normal, independent of where the particle sits inside the cell. A cell crossed by several surfaces still yields one normal, which is the accepted trade-off from the talk.

### 12.6 D. Dynamic collider contacts

For each candidate from `QueryCollidersInAABB([x - Rc, x + Rc])` with `B3V_COLLIDER_PUSHES_PARTICLES` (ascending index; if there are more than 64 candidates, every collider is tested instead). The particle bounds, not its center, drive the query, so contacts do not depend on `colliderQueryMargin`:

```
dc = b3vColliderSignedDistance(col, x, &n); if dc - Rc > 0: continue
c = x - n * dc
same contact point loop as 12.5 (including sphere and capsule arms) with sep = dot(n, r) + dc and relative velocity
    u_rel = v + cross(w, r) - b3vColliderPointVelocity(col, x + r)
restitution uses shape.restitution; position correction identical
flags |= COLLIDER_CONTACT; if |delta v| > wakeImpulseThreshold: clear RESTING
```

Colliders have infinite mass: impulses transfer one way into the particles (a rising slash launches pebbles; pebbles do not push the sword).

### 12.7 E. Particle-particle (insphere only)

```
build the particle point hash (cell size = 2 * max over shapes of inRadius * max scale, bucket count particleBucketCount)
gather (parallel per i, skip NO_PARTICLE_COLLISION):
    dv = 0; dx = 0
    for each j != i in the 27 neighbor buckets (unique bucket list), ascending j:
        if (i is RESTING) and (j is RESTING): continue               // resting piles do not creep into terrain
        R = ri + rj with ri = inRadius_i * scale_i
        d = xi - xj; dist = |d|; if dist >= R: continue
        n = dist > 1e-6 ? d / dist : (i < j ? up : -up)
        vn = dot(vi - vj, n)
        if vn < 0: dv += -(1 + particleRestitution) * 0.5 * vn * n      // equal unit masses
        dx += 0.5 * (R - dist) * particlePushFactor * n
    deltaV[i] = dv; deltaX[i] = dx
apply (parallel):
    if (i is RESTING) and (|deltaV| <= wakeImpulseThreshold and |deltaX| <= 1e-4): ignore sub-threshold push
    else:
        v += deltaV; x += deltaX
        if (i is RESTING) and (|deltaV| > wakeImpulseThreshold or |deltaX| > 1e-4):
            clear RESTING; restTime = 0
```

Jacobi accumulation writes only particle `i`, so the result is identical for any thread partition. Pairwise momentum is conserved for awake-awake pairs; resting particles absorb sub-threshold pushes as static support until an awake neighbor exceeds the wake threshold.

### 12.8 F. Rest settling

```
touching = TERRAIN_CONTACT or COLLIDER_CONTACT
if touching and |v| < sleepLinearSpeed and |w| < sleepAngularSpeed: restTime += h (when restTime >= 0)
else if restTime > 0: restTime = 0
if restTime >= restDelay: flags |= RESTING; v = 0; w = 0
```

Polyhedra with several vertices on the plane plus friction stop on slopes up to `atan(friction)`; spheres-like rolling is damped by `contactAngularDamping`.

### 12.9 Parallel batching

Steps A-F run through `b3vRunParallelFor` with `minRange = 256`. No step writes data owned by another particle. Removal (G) is serial. With `taskSystem` serial the same code runs inline.

---

## 13. Box3D Bridge Algorithms

`vortexel_box3d_bridge.c` is the only library file that includes `box3d/box3d.h` and `box3d/collision.h`.

### 13.1 Creation

Asserts `b3World_IsValid(worldId)` and `b3GetLengthUnitsPerMeter() == 1.0f`. Allocates the shape id scratch used by collider and wind queries (`shapeScratchCapacity * sizeof(b3ShapeId)`), the region shape list `regionShapes` (`shapeScratchCapacity * sizeof(b3ShapeId)`), and one `b3vBridgeRegion` (336 bytes, below). Sets `staticRevision = 1` and `nextTicket = 1`; `b3vBridge_NotifyStaticChanged` increments `staticRevision`.

### 13.2 `b3vBridge_ProvideTriangles`

The bridge gathers one region at a time across calls. It collects and sorts the region's static shapes **once, when the region starts**, and caches them in `regionShapes`. Every later slice of the same region resumes directly from `regionShapes[shapeIdx]` and from the traversal state saved in the bridge, without re-running `b3World_OverlapAABB` or the sort. Per-slice extraction (BVH nodes, cells, faces, children, triangles) is strictly bounded by `workBudget` and `capacity` (work units, Section 9.6).

Resume state (internal to `vortexel_box3d_bridge.c`, allocated once, keyed to the region by `ticket`):

```c
#define B3V_BRIDGE_BVH_STACK 64

typedef struct b3vBridgeRegion
{
	uint64_t ticket;			// nonzero while a region is cached; equals cursor->state[0]
	uint64_t fingerprint;		// region fingerprint computed at region start
	uint64_t staticRevision;	// bridge->staticRevision at region start
	int32_t shapeCount;			// entries in regionShapes
	int32_t shapeIdx;			// current shape
	int32_t meshBvhStack[B3V_BRIDGE_BVH_STACK];
	int32_t meshBvhTop;			// entries on the stack; -1 before the current mesh starts
	int32_t leafNode;			// leaf being emitted, or -1
	int32_t leafTriOffset;		// next triangle inside leafNode
	int32_t compoundChildIdx;	// current compound child
	int32_t compoundSubcursor;	// 0: child not started, 1: child in progress
	int32_t rowOffset;			// height field, relative to the clipped minimum row
	int32_t columnOffset;
	int32_t cellTriangle;		// 0 or 1
	int32_t faceIndex;			// hull
	int32_t fanTriangle;
	int32_t written;			// triangles written for the region so far
	int32_t padding;
} b3vBridgeRegion;

B3V_STATIC_ASSERT( sizeof( b3vBridgeRegion ) == 336, "b3vBridgeRegion must be 336 bytes" );
```

The cursor carries only the key: `state[0] = ticket` (0 means a fresh cursor), `state[1] = shapeIdx | ((uint64_t)written << 32)` (a diagnostic copy), `state[2] = state[3] = 0`. `ResetSubcursor()` sets `meshBvhTop = -1`, `leafNode = -1` and every other sub-cursor field to 0.

```
b3vBridge_ProvideTriangles(localBounds, cursor, triangles, capacity, bridge):
    W = cursor->workBudget; spent = 0; written = 0; R = bridge->region
    if cursor->state[0] != 0 and cursor->state[0] == R.ticket:
        // Resume: validate the cached region and require at least 1 unit left for forward progress.
        setup = 1 + R.shapeCount
        if W <= setup: stats.stalledCalls++; cursor->workSpent = 0; return 0     // cursor unchanged
        spent = setup
        valid = bridge->staticRevision == R.staticRevision
                and every regionShapes[k] passes b3Shape_IsValid
                and Fingerprint(regionShapes, current body transforms) == R.fingerprint
        if valid:
            stats.regionResumes++
        else:
            stats.regionRestarts++; R.ticket = 0
            StartRegion()                                                      // W - spent >= 1 guaranteed
    else:
        if W <= 0: stats.stalledCalls++; cursor->workSpent = 0; return 0       // zero broadphase work on empty budget
        StartRegion()
    while R.shapeIdx < R.shapeCount:
        id = regionShapes[R.shapeIdx]; xf = b3Body_GetTransform(b3Shape_GetBody(id))
        shapeBox = local AABB in shape space: transform the 8 corners of localBounds with
                   b3InvTransformWorldPoint(xf, b3vToWorld(anchor, corner)) and take min/max
        if EmitShape(id, xf, shapeBox) == STOPPED:
            cursor->state[1] = R.shapeIdx | ((uint64_t)R.written << 32)
            cursor->workSpent = spent; return written
        R.shapeIdx++; ResetSubcursor()
    cursor->done = true; R.ticket = 0                                  // region released
    cursor->workSpent = spent; return written

StartRegion():                                                         // the only broadphase of a region (runs at most once)
    // Atomic broadphase limitation (upstream src/ untouched): b3World_OverlapAABB + sort runs once on region start,
    // charges 1 unit of workSpent (<= W), caches R, and bounds all triangle extraction by workBudget.
    worldBox = b3vLocalToWorldAABB(anchor, localBounds)
    b3World_OverlapAABB(worldId, worldBox, staticFilter, Collect, bridge) into regionShapes
        Collect keeps shapes whose body type is b3_staticBody, not sensors, and whose
        filter.categoryBits & thinCategoryBits == 0; stops storing at shapeScratchCapacity (droppedShapes counts the rest)
    sort regionShapes ascending by b3StoreShapeId; count = number collected
    spent += 1; stats.regionStarts++
    R = { ticket = bridge->nextTicket++, fingerprint = Fingerprint(regionShapes, transforms),
          staticRevision = bridge->staticRevision, shapeCount = count, shapeIdx = 0, written = 0, padding = 0 }; ResetSubcursor()
    cursor->state = { R.ticket, 0, 0, 0 }; cursor->done = false
    cursor->sourceRevision = Mix64(R.ticket, R.fingerprint) | 1        // new value on every start, never 0

Fingerprint: 64-bit FNV-1a (offset basis 14695981039346656037, prime 1099511628211, a static helper in
    vortexel_box3d_bridge.c) over staticRevision, then for each id in regionShapes order:
    b3StoreShapeId(id), b3Shape_GetType(id), the bit patterns of the body transform (b3Pos components
    in their stored precision, quaternion components), and the shape data identity:
    mesh:         data pointer, data->hash, data->byteCount, scale bits
    height field: pointer, hash, byteCount
    hull:         pointer, hash, byteCount
    compound:     pointer, bounds (6 floats), byteCount, nodeCount, capsuleCount, hullCount, meshCount, sphereCount
    sphere, capsule: id and transform only
Mix64(a, b): x = a ^ (b * 0x9E3779B97F4A7C15); x ^= x >> 30; x *= 0xBF58476D1CE4E5B9;
    x ^= x >> 27; x *= 0x94D049BB133111EB; x ^= x >> 31; return x   (splitmix64 finalizer, static helper)

Spend(k): if spent + k > W: return STOPPED (current position kept) else spent += k
Emit(a, b, c, childTransform): if written == capacity: return STOPPED (resume at this triangle)
    world = b3TransformWorldPoint(xf, b3TransformPoint(childTransform, v)) per vertex; local = b3vToLocal(anchor, world)
    triangles[written++] = { la, lb, lc }; R.written++
```

The validation does not need the broadphase: destroyed shapes fail `b3Shape_IsValid` (checked before any other call on the id), moved bodies and replaced data blocks change the fingerprint, and every other mutation is covered by the mutation contract (Section 9.6) through `staticRevision`. Fingerprint values are compared only for equality and never feed simulation data, so pointer bits in them do not affect determinism. A cursor whose `state[0]` no longer matches `R.ticket`, because another region started in between, simply starts its region again; Geometry never interleaves regions this way (Section 9.6).

**Forward progress.** Each successful `Spend` either pops a stack entry or advances a cell, face, child or triangle position, and positions never move backwards within a region. The one exception: when `Emit` stops on `capacity`, the triangle's unit is charged again on the next call, which is at most one unit per slice. A full frame budget leaves at least 63 units after setup (Section 9.6), so every region completes.

Each candidate triangle costs one unit: `Spend(1)` first, then `Emit` when it overlaps the box. Per shape type:

- **Mesh** (`b3_meshShape`, and compound mesh children with the child transform). `mesh = b3Shape_GetMesh(id)`, `data = mesh.data`, `nodes = b3GetMeshNodes(data)`, `verts = b3GetMeshVertices(data)`, `tris = b3GetMeshTriangles(data)`. The query box in mesh space is `shapeBox` divided component-wise by `mesh.scale`, with min and max swapped on negative components. A mesh with `data->treeHeight >= B3V_BRIDGE_BVH_STACK` is skipped and counted in `droppedShapes`; a depth-first stack that pushes two children per internal node never holds more than `treeHeight + 1` entries. The traversal stack is the saved `R.meshBvhStack`, so a resume pops exactly where the previous slice stopped:

  ```
  if R.meshBvhTop == -1: R.meshBvhStack[0] = 0 (root); R.meshBvhTop = 1; R.leafNode = -1
  loop:
      if R.leafNode >= 0:                                       // leaf in progress
          for k from R.leafTriOffset to nodes[R.leafNode].data.asLeaf.triangleCount - 1:
              R.leafTriOffset = k
              t = tris[nodes[R.leafNode].triangleOffset + k]
              Spend(1) or STOP
              scaled vertices verts[t.index1..3] * mesh.scale (swap b and c when scale.x * scale.y * scale.z < 0)
              if the triangle AABB overlaps the mesh box: Emit or STOP
          R.leafNode = -1; R.leafTriOffset = 0
      if R.meshBvhTop == 0: return FINISHED                     // mesh done
      i = R.meshBvhStack[R.meshBvhTop - 1]
      Spend(1) or STOP                                           // stack unchanged on stop
      R.meshBvhTop--; stats.bvhNodesPopped++
      if nodes[i] AABB does not overlap the mesh box: continue
      if nodes[i].data.asLeaf.type == 3: R.leafNode = i; R.leafTriOffset = 0; continue
      push i + nodes[i].data.asNode.childOffset (right), then push i + 1 (left, popped first)
  ```

  No node is ever popped twice in a region and no finished subtree is revisited. The leaf order equals a single uninterrupted traversal (left child first), so slicing does not change the output order.

- **Height field** (`b3_heightShape`): `hf = b3Shape_GetHeightField(id)`. The clipped cell range matches `b3QueryHeightField` (`minRow = floor(box.lower.z / scale.z)`, etc., clipped to `[0, rowCount - 2]` and `[0, columnCount - 2]`). Iteration is row-major (row outer, column inner) from `(minRow + R.rowOffset, minCol + R.columnOffset)`, and each examined cell costs `Spend(1)`. Holes (`b3GetHeightFieldMaterialIndices(hf)[cell] == B3_HEIGHT_FIELD_HOLE`) and cells whose corner box misses the query box emit nothing. Corners are decoded with the public accessor: `height = hf->minHeight + hf->heightScale * b3GetHeightFieldCompressedHeights(hf)[index]` and `corner = hf->scale * (column, height, row)`, using the same corner order and the same winding by `hf->clockwise` as `b3QueryHeightField`. The two triangles of a cell are emitted in order, and `R.cellTriangle` records a stop between them.
- **Hull** (`b3_hullShape`, and compound hull children with the child transform): faces in index order from `R.faceIndex`, fan triangles in order from `R.fanTriangle` using cached `hullFanEdge`, `Spend(1)` per candidate fan triangle (and 1 unit for any degenerate `< 3`-edge face); each fan triangle whose `TriangleBox` overlaps `shapeBox` is emitted (no full-face edge scan).
- **Compound** (`b3_compoundShape`): `compound = b3Shape_GetCompound(id)`. Children `0 .. capsuleCount + hullCount + meshCount + sphereCount - 1` are visited in index order through `b3GetCompoundChild` from `R.compoundChildIdx`:
  - With `R.compoundSubcursor == 0`, examining the child costs `Spend(1)`. Capsule and sphere children are skipped (they become colliders, Section 13.3). Hull and mesh children whose bounds (`hull->aabb`, or `mesh.data->bounds` scaled, transformed by `child.transform`) miss the box are skipped.
  - Any other child sets `R.compoundSubcursor = 1` and runs the hull or mesh rule above with the shared sub-cursor fields (`R.meshBvhStack`, `R.faceIndex`, ...). Its triangles go through `child.transform`.
  - When the child finishes: `R.compoundSubcursor = 0`, `R.compoundChildIdx++` and `ResetSubcursor()` for the sub-cursor fields only.
- **Sphere and capsule** shapes are skipped (they become colliders, Section 13.3); other types are skipped.

`TriangulateHull` reads the hull through its public layout: verify `hull->version == B3_HULL_VERSION`; points `(const b3Vec3*)((const uint8_t*)hull + hull->pointOffset)`, half-edges `(const b3HullHalfEdge*)((const uint8_t*)hull + hull->edgeOffset)`, faces `(const b3HullFace*)((const uint8_t*)hull + hull->faceOffset)`, planes `(const b3Plane*)((const uint8_t*)hull + hull->planeOffset)`. For each face, fan from the origin of `face.edge` along `next`; if the fan triangle normal disagrees with the face plane normal, swap `b` and `c`. Each candidate fan triangle is emitted only when its `TriangleBox` overlaps `shapeBox`.

### 13.3 `b3vBridge_GatherColliders`

```
b3World_OverlapAABB(worldId, worldBox, movingFilter, Collect...) collects:
    kinematic and dynamic shapes (per includeKinematic / includeDynamic)
    static shapes with categoryBits & thinCategoryBits != 0                       -> flag THIN_STATIC
    static spheres and capsules when includeStaticPrimitives
sort ascending by b3StoreShapeId
for each shape: body = b3Shape_GetBody(id); xf = b3Body_GetTransform(body)
    sphere:  center = xf * sphere.center; radius
    capsule: c = midpoint of centers; axis = c2 - c1; halfHeight = |axis| / 2;
             rotation = xf.q * (shortest-arc rotation from +Y to axis); radius
    hull:    box from hull->aabb: center = xf * aabb center, halfExtents = aabb extents, rotation = xf.q
    mesh, height field, compound: box computed in anchor-relative space with `b3ComputeMeshAABB` / `b3ComputeHeightFieldAABB` / `b3ComputeCompoundAABB` using `localTransform = { b3SubPos(xf.p, anchor), xf.q }` (axis-aligned, identity rotation), avoiding float world-AABB rounding in large double-precision worlds
    center converted with b3vToLocal(anchor, world center)
    linearVelocity = b3Body_GetWorldPointVelocity(body, world center); angularVelocity = b3Body_GetAngularVelocity(body)
    static thin and static primitives: zero velocities
    flags = B3V_COLLIDER_DEFAULT_FLAGS | (thin ? B3V_COLLIDER_THIN_STATIC : 0)
    tag = b3StoreShapeId(id)
```

### 13.4 `b3vBridge_ApplyWind`

Collects dynamic shapes in bounds with `windFilter`, sorted by id. For each: compute anchor-relative bounds via `b3Compute*AABB` using `localTransform = { b3SubPos(xf.p, anchor), xf.q }`, sample `wind = sampleFcn(boxCenter, ctx)`, skip non-finite wind (`!b3IsValidVec3(wind)`), and call `b3Shape_ApplyWind(id, wind, windDrag, windLift, windMaxSpeed, wakeOnWind)`, returning the number of shapes applied. Bodies are forced, never teleported.

---

## 14. b3vSystem Click-to-Go Facade

### 14.1 Create

```
b3vSystem_Create(def):
    budget = b3vComputeSystemMemory(def); reject (NULL) if any module exceeds its limit or total >= limits.totalBytes
    reject (NULL) if worldId is non-null and geometry.maxGatherWorkPerFrame < bridge.shapeScratchCapacity + 64
    copy def; set anchor and taskSystem into every module def
    if worldId non-null: bridge.worldId = worldId; bridge.anchor = anchor; bridge = b3vBridge_Create
        if geometry.triangleProvider == NULL: geometry.triangleProvider = b3vBridge_ProvideTriangles, context = bridge
    geometry   = flags & Geometry   ? b3vGeometry_Create   : NULL
    turbulence.geometry = geometry; turbulence = flags & Turbulence ? Create : NULL
    thermal.turbulence  = turbulence; thermal = flags & Thermal ? Create : NULL
    physics.geometry = geometry; physics.turbulence = turbulence; physics = flags & Physics ? Create : NULL
    allocate collider scratch (geometry.colliderCapacity records) only when a bridge and geometry both exist
    any failure: destroy what exists in reverse order, return NULL

b3vSystem_CreateForWorld(worldId, anchor): def = b3vDefaultSystemDef(); def.worldId = worldId;
    def.anchor = anchor; return b3vSystem_Create(&def)
```

### 14.2 Step

```
b3vSystem_Step(system, focus, dt):
    if system == NULL: return
    local focus box F(r) = cube of half extent r around b3vToLocal(anchor, focus)
    1. if bridge != NULL and geometry != NULL:
           n = b3vBridge_GatherColliders(bridge, F(colliderGatherRadius), scratch, cap)
           b3vGeometry_SetColliders(geometry, scratch, min(n, cap))
    2. if geometry != NULL:   b3vGeometry_Step(geometry, focus)
    3. clear thermal events
       h = fixedTimeStep
       if h > 0:
           accumulator += dt                      (dt <= 0 or non-finite adds nothing)
           n = floor((accumulator + 1e-4 h) / h)
           if n > maxSubSteps: droppedTime += accumulator - maxSubSteps h; accumulator = 0; n = maxSubSteps
           else:               accumulator = max(0, accumulator - n h)
           repeat n times: StepModules(h)
       else:
           StepModules(dt)
    4. if dt > 0 and applyWindToBodies and bridge != NULL and turbulence != NULL:
           b3vBridge_ApplyWind(bridge, F(windBodyRadius), SystemSampleWind, turbulence)

StepModules(h):
    if turbulence != NULL: b3vTurbulence_Step(turbulence, focus, h)
    if thermal != NULL:    step thermal by h, appending to the events of this call
    if physics != NULL:    b3vPhysics_Step(physics, h)
```

Order matches the dependency graph, so every module reads data finalized earlier in the same step. Call after `b3World_Step` with the frame time; wind applied in step 4 affects the next Box3D step.

Turbulence, Thermal and Physics advance in fixed steps (`fixedTimeStep`, default 1/60 s; `maxSubSteps`, default 8). Without them a long frame changes results: Thermal advances fire at most one link per step, so a 1 s frame spreads fire at most one link per second; and Turbulence clamps its step to `maxTimeStep` while Thermal and Physics took the whole frame, so a hitch desynchronized wind from fire and debris. Collider gathering, Geometry (whose work is budgeted per frame) and wind on bodies (Box3D steps once per frame) still run once per call. A call shorter than one step runs no module step and reports no thermal events; a call running several steps reports the events of all of them. `fixedTimeStep` should not exceed `turbulence.maxTimeStep`, or Turbulence drops the difference every step. `fixedTimeStep = 0` restores one step of the frame time per call. `b3vSystem_Create` returns `NULL` when `fixedTimeStep` is negative or non-finite, or positive with `maxSubSteps < 1`. `b3vSystemStats` reports `subStepCount`, `accumulatedTime` and `droppedTime`, and the module `stepMilliseconds` sum over the steps of the last call.

Every module pointer may be `NULL` when its `b3vModuleFlags` bit is clear (Section 14.1); each call is guarded individually and a skipped module never skips the others. Disabled-module behavior:

| Disabled | Effect on the remaining modules |
|---|---|
| Geometry | Step 1 is skipped entirely: `b3vBridge_GatherColliders` is not called and no collider scratch exists, because dynamic colliders live in Geometry's collider table and have no other consumer. The bridge still exists (for step 4 and `b3vSystem_GetBridge`), but its triangle provider is never called. Turbulence runs with `geometry == NULL`: no occlusion solids, no collider solids, `maskT = 1`. Physics runs with `geometry == NULL`: no terrain contacts and no collider contacts; gravity, drag, wind, particle-particle contacts and rest settling still run. |
| Turbulence | Thermal and Physics receive `turbulence == NULL` and use zero wind; step 4 is skipped. |
| Thermal | Nothing else changes; no events are produced. |
| Physics | Nothing else changes. |
| No world (`worldId` null) | `bridge == NULL`; steps 1 and 4 are skipped; Geometry uses `def.geometry.triangleProvider` as given (possibly `NULL`, which builds empty blocks only). |

The accessors (`b3vSystem_Get*`) return the possibly `NULL` module pointers unchanged. `b3vSystem_SampleWind` returns zero wind without Turbulence, `b3vSystem_SampleDistance` returns `+2 * voxelSize` without Geometry (`+1.0` m with the default voxel size), and `b3vSystem_Raycast` returns a miss without Geometry.

### 14.3 Draw

`b3vSystem_Draw` returns immediately when `system` or `draw` is `NULL`, then calls each module draw in dependency order with the same adapter, skipping every module whose pointer is `NULL` (same guards as Section 14.2). Draw functions respect `cullCenter`, `cullRadius`, `flags` and `maxPrimitives`. Suggested colors: blocks `0x4080FF`, SDF surface points `0xFFFFFF`, occlusion `0x808080`, colliders `0xFF8000`, wind arrows by speed (`0x40C0FF` to `0xFF4040`), pressure positive `0xFF0000` and negative `0x00FF00` (as in the talk), injection mask gray, emitters `0xFFFF00`, indoor `0x8040FF`, thermal idle `0x408040`, heating `0xFFC000`, burning `0xFF3000`, burned out `0x202020`, particles `0xC0A080`, contacts `0xFF00FF`.

---

## 15. Memory Budget Proof

All byte counts are exact allocation sizes for the default definitions. `b3vCompute*Memory(def)` must return these sums plus `sizeof` of the module object (under 4 KiB each, at most 20 KiB in total). Tests assert that the `b3vGetByteCount()` delta across `*_Create` equals the computed value exactly. `1 MiB = 1048576 bytes`. Spatial hash memory is `(B + 1) * 4 + B * 4 + E * 4 + O * 4` for `B` buckets, `E` entries and `O` overflow slots (Section 16.5).

### 15.1 Geometry (limit 65 MiB)

`G = 64 * 32 * 64 = 131072` slots, `C = 32768` blocks, `T = 16384` staged triangles, `R = 1000` regions, `K = 1024` colliders.

| Array | Formula | Bytes |
|---|---|---|
| blockIndex | `G * 4` | 524,288 |
| occupancy | `G * 2` | 262,144 |
| regionQueue | `G * 4` | 524,288 |
| enqueuedBits | `G / 8` | 16,384 |
| haloDirtyBits | `G / 8` | 16,384 |
| haloWorklist | `G * 4` | 524,288 |
| sdfPool | `C * 512` | 16,777,216 |
| occlusionPool | `C * 512` | 16,777,216 |
| blockMeta | `C * 16` | 524,288 |
| freeList | `C * 4` | 131,072 |
| staging triangles | `T * 36` | 589,824 |
| root refs | `T * 8` | 131,072 |
| frameRegions | `R * 16` | 16,000 |
| rasterScratch | `R * 343 * 2 * 4` | 2,744,000 |
| activeRegionScratch | `343 * 2 * 4` | 2,744 |
| regionOcclusion | `R * 64 * 8` | 512,000 |
| activeOcclusion | `64 * 8` | 512 |
| colliders | `K * 80` | 81,920 |
| colliderBounds | `K * 24` | 24,576 |
| collider hash | `B 4096, E 8192, O 256` | 66,564 |
| **Total** | | **40,246,780 (38.38 MiB)** |

The live default `b3vGetByteCount()` delta, including the 708-byte module object, is 40,247,488 bytes and equals `b3vComputeGeometryMemory`.

**Block pool capacity.** The default `blockCapacity = 32768` covers 25% of the `G = 131072` window slots. This assumes sparse surface-shell occupancy. Only blocks whose own interior holds a sample within 2 voxels of a triangle are allocated; halo-only blocks never are (Section 9.8). Open air, deep solid interiors and blocks that are surface only through a neighbor's halo cost nothing. A 224 m x 224 m heightfield terrain touches roughly one to two block layers per column (`64 * 64 * 2 = 8192` blocks), so the default leaves about 4x margin for buildings, cliffs and overhangs.

The pool dominates at 1044 bytes per block (SDF 512 + occlusion 512 + meta 16 + free list 4). `blockCapacity` is configurable up to `floor((68,157,440 - 6,037,696) / 1044) = 59,501` blocks (45% of all slots) within the 65 MiB Geometry limit; larger values make `b3vSystem_Create` fail its limit check. When the pool saturates, regions are dropped gracefully and counted in `stats.blockOverflows` (Section 9.8, G17).

### 15.2 Turbulence (limit 15 MiB)

`N = 131072` cells; `FX = 65 * 32 * 64 = 133,120`, `FY = 64 * 33 * 64 = 135,168`, `FZ = 64 * 32 * 65 = 133,120` faces (`F = 401,408`).

| Array | Formula | Bytes |
|---|---|---|
| faces uX, uY, uZ | `F * 4` | 1,605,632 |
| face scratch uXs, uYs, uZs | `F * 4` | 1,605,632 |
| velocity (cell-centered output) | `N * 12` | 1,572,864 |
| pressure | `N * 4` | 524,288 |
| divergence | `N * 4` | 524,288 |
| vorticity | `N * 12` | 1,572,864 |
| vorticityMagnitude | `N * 4` | 524,288 |
| injectionWeight | `N * 4` | 524,288 |
| solidVelocity | `N * 12` | 1,572,864 |
| cellFlags | `N` | 131,072 |
| occlusion | `N` | 131,072 |
| staticFlags | `N` | 131,072 |
| staticBaseWeight | `N * 4` | 524,288 |
| coarseFlags (`32 x 16 x 32`) | `N / 8` | 16,384 |
| coarseRhs + coarsePressure (`32 x 16 x 32`) | `(N / 8) * 8` | 131,072 |
| emitters | `1024 * 80` | 81,920 |
| emitter remaining / generation / free list | `1024 * (4 + 2 + 4)` | 10,240 |
| emitter bounds | `1024 * 24` | 24,576 |
| emitter hash | `B 4096, E 16384, O 1024` | 102,404 |
| indoor volumes + bounds | `256 * (48 + 24)` | 18,432 |
| indoor hash | `B 1024, E 4096, O 256` | 25,604 |
| **Total** | | **11,355,144 (10.83 MiB)** |

With `enableSimulation = false` only the last six rows (emitter and indoor arrays) are allocated (263,176 bytes). For general sizes the face rows are `((Nx + 1) Ny Nz + Nx (Ny + 1) Nz + Nx Ny (Nz + 1)) * 4` bytes each, which `b3vComputeTurbulenceMemory` uses.

### 15.3 Thermal Conductor (limit 5 MiB)

`Nn = 32768` nodes, `L = 12` links.

| Array | Formula | Bytes |
|---|---|---|
| nodes | `Nn * 64` | 2,097,152 |
| linkStart | `(Nn + 1) * 4` | 131,076 |
| linkTargets | `Nn * L * 4` | 1,572,864 |
| sourceInput | `Nn * 4` | 131,072 |
| windAtNode | `Nn * 12` | 393,216 |
| prevState | `Nn` | 32,768 |
| transition | `Nn` | 32,768 |
| node hash | `B 16384, E 32768, O 1` | 262,152 |
| heat sources | `256 * 32` | 8,192 |
| events | `4096 * 24` | 98,304 |
| **Total** | | **4,759,564 (4.54 MiB)** |

`prevState` is the per-step snapshot of node states read by the parallel update (Section 11.3), 1 byte per node. The total leaves 483,316 bytes below the 5 MiB limit.

Link building needs no extra arrays: the parallel pass writes node `i`'s sorted neighbors into the fixed slots `linkTargets[i * L .. i * L + L)` and its count into `linkStart[i + 1]`; a serial prefix sum turns counts into starts; a serial ascending compaction then moves each list to `linkStart[i]`, which never exceeds `i * L`, so no unread slot is overwritten.

### 15.4 Tiny Physics (limit 10 MiB)

`P = 10000` particles, 64 shapes.

| Array | Formula | Bytes |
|---|---|---|
| particles | `P * 64` | 640,000 |
| lifetimes | `P * 4` | 40,000 |
| tags | `P * 4` | 40,000 |
| deltaV | `P * 12` | 120,000 |
| deltaX | `P * 12` | 120,000 |
| windCache | `P * 12` | 120,000 |
| proxies (position + signed radius) | `P * 16` | 160,000 |
| particleBucket | `P * 4` | 40,000 |
| bucketHasAwake | `B 16384` | 16,384 |
| particle hash | `B 16384, E P, O 1` | 171,080 |
| shapes | `64 * 236` | 15,104 |
| **Total** | | **1,482,568 (1.41 MiB)** |

At 112 bytes per particle, 10 MiB would hold about 92,000 particles.

### 15.5 System and bridge

| Array | Formula | Bytes |
|---|---|---|
| bridge shape scratch (collider and wind queries) | `4096 * sizeof(b3ShapeId)` = `4096 * 8` | 32,768 |
| bridge region shape list `regionShapes` | `4096 * 8` | 32,768 |
| bridge region resume state `b3vBridgeRegion` (BVH stack of 64 entries included) | `sizeof` | 336 |
| system collider scratch | `1024 * 80` | 81,920 |
| **Total** | | **147,792 (0.14 MiB)** |

`b3vComputeBridgeMemory` returns `2 * shapeScratchCapacity * 8 + 336` plus `sizeof(b3vBridge)`.

The collider scratch exists only when a bridge exists (`worldId` non-null) and Geometry is enabled (Section 14.1); otherwise `b3vComputeSystemMemory` reports 0 for it.

### 15.6 Combined

| Module | Bytes | MiB | Limit |
|---|---|---|---|
| Geometry | 40,246,780 | 38.38 | 65 |
| Turbulence | 11,355,144 | 10.83 | 15 |
| Thermal | 4,759,564 | 4.54 | 5 |
| Physics | 1,482,568 | 1.41 | 10 |
| System + bridge | 147,792 | 0.14 | n/a |
| **Total** | **57,991,848** | **55.31** | **< 100** |

Live default `b3vGetByteCount()` deltas (arrays plus module objects), measured by `DefaultMemoryBudgetTest` in `vortexel_test_main.c`: Geometry 40,247,488; Turbulence 11,356,064; Thermal 4,760,000; Physics 1,483,072; total 57,846,624 bytes (55.17 MiB). With `BOX3D_DOUBLE_PRECISION` Geometry is 40,247,520 and Turbulence is 11,356,096 (total 57,846,688). The byte count returns to 0 after all four are destroyed.

The default configuration uses about 54% of the 100 MiB ceiling. Every limit is checked in `b3vSystem_Create` against `b3vComputeSystemMemory` before any allocation happens.

---

## 16. Internal Utilities

### 16.1 `vortexel/src/vortexel_internal.h`

```c
// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "box3d_vortexel/vortexel_types.h"

#define B3V_SECRET_COOKIE 1152023
#define B3V_UNUSED( x ) ( (void)( x ) )
#define B3V_ARRAY_COUNT( a ) ( (int32_t)( sizeof( a ) / sizeof( ( a )[0] ) ) )

typedef struct b3vBlockMeta
{
	int32_t blockX;
	int32_t blockY;
	int32_t blockZ;
	uint16_t occupiedCount;
	uint16_t flags;
} b3vBlockMeta;

B3V_STATIC_ASSERT( sizeof( b3vBlockMeta ) == 16, "b3vBlockMeta must be 16 bytes" );

typedef struct b3vFrameRegion
{
	int32_t slot;
	int32_t triStart;
	int32_t triCount;
	int32_t flags;
} b3vFrameRegion;

B3V_STATIC_ASSERT( sizeof( b3vFrameRegion ) == 16, "b3vFrameRegion must be 16 bytes" );

/// b3vFrameRegion::flags.
#define B3V_REGION_FIRST_SLICE 0x1
#define B3V_REGION_FINAL_SLICE 0x2
#define B3V_REGION_ACTIVE_SCRATCH 0x4

/// The one region whose triangles are gathered across several frames (Section 9.6).
typedef struct b3vActiveRegion
{
	b3vTriangleCursor cursor;
	/// cursor.sourceRevision after the last accepted slice.
	uint64_t revision;
	int32_t slot;
	int32_t blockX;
	int32_t blockY;
	int32_t blockZ;
	int32_t emitted;
	int32_t active;
} b3vActiveRegion;

B3V_STATIC_ASSERT( sizeof( b3vActiveRegion ) == 88, "b3vActiveRegion must be 88 bytes" );

// Memory. Allocations are B3V_ALIGNMENT aligned and tracked by b3vGetByteCount.
void* b3vAlloc( size_t size );
void* b3vAllocZeroed( size_t size );
void b3vFree( void* memory, size_t size );

// Logging through the installed b3vLogFcn.
void b3vLog( const char* format, ... ) B3_PRINTF_FORMAT( 1, 2 );

// Runs task over [0, itemCount) with the configured task system, or inline when serial.
void b3vRunParallelFor( const b3vTaskSystem* taskSystem, b3vTaskFcn* task, int32_t itemCount, int32_t minRange,
						void* taskContext );

// Bits.
int32_t b3vPopCount64( uint64_t bits );

typedef struct b3vBitSet
{
	uint64_t* bits;
	int32_t wordCount;
} b3vBitSet;

b3vBitSet b3vCreateBitSet( int32_t bitCount );
void b3vDestroyBitSet( b3vBitSet* set );
void b3vClearBitSet( b3vBitSet* set );

B3V_INLINE void b3vSetBit( b3vBitSet* set, int32_t index )
{
	set->bits[index >> 6] |= (uint64_t)1 << ( index & 63 );
}

B3V_INLINE void b3vClearBit( b3vBitSet* set, int32_t index )
{
	set->bits[index >> 6] &= ~( (uint64_t)1 << ( index & 63 ) );
}

B3V_INLINE bool b3vGetBit( const b3vBitSet* set, int32_t index )
{
	return ( set->bits[index >> 6] & ( (uint64_t)1 << ( index & 63 ) ) ) != 0;
}

// Stable counting sort of items by bucket. bucketStart has bucketCount + 1 entries.
void b3vCountingSort( const int32_t* bucketOfItem, int32_t itemCount, int32_t bucketCount, int32_t* bucketStart,
					  int32_t* bucketCursor, int32_t* sortedItems );

// Insertion sort for short index lists (ascending).
void b3vSortIndices( int32_t* values, int32_t count );

// Spatial hash in CSR form (Section 16.5).
typedef struct b3vSpatialHash
{
	float cellSize;
	float inverseCellSize;
	int32_t bucketCount;
	int32_t entryCapacity;
	int32_t entryCount;
	int32_t overflowCapacity;
	int32_t overflowCount;
	int32_t droppedCount;
	int32_t maxCellsPerItem;
	int32_t* bucketStart;
	int32_t* bucketCursor;
	int32_t* entries;
	int32_t* overflow;
} b3vSpatialHash;

int64_t b3vSpatialHash_ComputeMemory( int32_t bucketCount, int32_t entryCapacity, int32_t overflowCapacity );
void b3vSpatialHash_Create( b3vSpatialHash* hash, float cellSize, int32_t bucketCount, int32_t entryCapacity,
							int32_t overflowCapacity, int32_t maxCellsPerItem );
void b3vSpatialHash_Destroy( b3vSpatialHash* hash );

// Items with boxes. active may be NULL (all active).
void b3vSpatialHash_BuildBoxes( b3vSpatialHash* hash, const b3AABB* boxes, const uint8_t* active, int32_t itemCount );

// Point items read from firstPoint with a byte stride (for example node or particle records).
void b3vSpatialHash_BuildPoints( b3vSpatialHash* hash, const void* firstPoint, int32_t strideBytes, int32_t itemCount );

int32_t b3vSpatialHash_BucketOf( const b3vSpatialHash* hash, b3Vec3 point );

// Unique ascending bucket ids covering box. Returns the count (at most capacity).
int32_t b3vSpatialHash_CollectBuckets( const b3vSpatialHash* hash, b3AABB box, int32_t* buckets, int32_t capacity );

typedef bool b3vSpatialHashVisitFcn( int32_t item, void* context );

// Visits entries of the point bucket, then the overflow list. Stops when fcn returns false.
void b3vSpatialHash_QueryPoint( const b3vSpatialHash* hash, b3Vec3 point, b3vSpatialHashVisitFcn* fcn, void* context );

// Geometry helpers.
b3Vec3 b3vClosestPointOnTriangle( b3Vec3 p, b3Vec3 a, b3Vec3 b, b3Vec3 c );
float b3vBoxSignedDistance( b3Vec3 localPoint, b3Vec3 halfExtents, b3Vec3* localNormal );
b3Quat b3vQuatFromTo( b3Vec3 from, b3Vec3 to );
b3Quat b3vIntegrateRotation( b3Quat q, b3Vec3 angularVelocity, float timeStep );

// Value noise in [-1, 1], trilinear with cubic fade over hashed lattice corners.
float b3vValueNoise3( b3Vec3 p, uint32_t seed );

// Checksum over any buffer, used by determinism tests.
uint32_t b3vChecksum( const void* data, int32_t byteCount );
```

### 16.2 `vortexel/src/vortexel_internal.c`

Implements everything above plus the public base functions `b3vSetAllocator`, `b3vGetByteCount`, `b3vSetLogFcn`, `b3vDefaultTaskSystem`, `b3vGetVersion`, `b3vHashBytes`, `b3vDefaultDebugDraw`, `b3vDefaultMemoryLimits`.

Key rules:
- `b3vAlloc` rounds the size up to a multiple of `B3V_ALIGNMENT`, calls the hook, asserts non-NULL, adds the rounded size to the byte counter. `b3vFree` subtracts the same rounded size. Compute-memory functions apply the same rounding (`b3vAlignedSize(n) = (n + 31) & ~31`), so the exact-equality tests hold. Section 15 lists unrounded sizes; rounding adds at most 31 bytes per array (under 1 KiB per module), which changes no conclusion. Tests compare against `b3vCompute*Memory`, not the tables.
- `b3vRunParallelFor`: if `itemCount <= 0` return. If `parallelFor` is set, call it. Else if `enqueueTask` is set, enqueue and finish (finish only when the handle is non-NULL). Else call `task(0, itemCount, 0, ctx)`.
- `b3vPopCount64`: SWAR (`x - ((x >> 1) & 0x5555...)`, then nibble sums, multiply by `0x0101010101010101`, shift 56). No intrinsics.
- `b3vValueNoise3`: lattice value `((b3vHash3i(ix, iy, iz) ^ seed) after b3vHashU32) & 0xFFFFFF) / 8388607.5 - 1`, fade `t * t * (3 - 2t)`, trilinear in corner order `k = cx + 2cy + 4cz`.
- `b3vClosestPointOnTriangle`: Ericson's region-based algorithm (7 Voronoi regions), all float.

### 16.3 Determinism rules

1. Fixed evaluation order for every float reduction: serial, ascending index. No reductions inside parallel tasks except per-item writes.
2. Parallel tasks write only data owned by their item range. Readers in the same pass read only data finalized in a previous pass.
3. Provider and bridge output is sorted by stable keys (`b3StoreShapeId`), independent of tree traversal.
4. No time, address or thread id feeds simulation state. Randomness uses `b3vRandom` / `b3vHash*` seeded from definitions, indices and step counters.
5. `-ffp-contract=off` (inherited) and no fast-math, so float results match across GCC, Clang and MSVC on x64.
6. Same inputs and same definition give bitwise-identical buffers for any `b3vTaskSystem` (serial, any `workerCount`, any chunking).

### 16.4 Threading

Steps are called from one thread. Internally they fan out through `b3vRunParallelFor` only. Geometry gather and bridge calls run on the calling thread (Box3D queries must not race `b3World_Step`). `const` queries are reentrant.

### 16.5 Spatial hash

- Cell of a point: `floor(p * inverseCellSize)` per axis; bucket `b3vHash3i(cx, cy, cz) & (bucketCount - 1)`.
- `BuildBoxes`: pass 1 counts, per active item in ascending order, the unique buckets of its cells (cells enumerated z, y, x; bucket list sorted and deduplicated, at most `maxCellsPerItem`); items covering more cells, or that would exceed `entryCapacity`, go to `overflow` (beyond `overflowCapacity`: `droppedCount++`). Prefix sum to `bucketStart`. Pass 2 fills `entries` through `bucketCursor` in the same order. Entries inside a bucket are therefore ascending.
- `BuildPoints`: one bucket per item, counting sort.
- Point query: one bucket plus overflow, no duplicates.
- Neighbor query: `CollectBuckets` over the 27 neighbor cells, sort and deduplicate the bucket ids, visit each once; callers filter by exact distance (hash collisions only add rejected candidates).

---

## 17. Threading and Determinism Checklist

| Pass | Parallel unit | Writes | Reads |
|---|---|---|---|
| Geometry rasterize | frame region | `rasterScratch[r]` and `regionOcclusion[r]`, or the active-region scratch pair for the resumed region | staging triangles |
| Geometry halo (8 parity-colored passes) | dirty slot of one color | that block's halo | neighbor interiors |
| Turbulence masks and solids | cell | `cellFlags[i]`, `occlusion[i]`, `solidVelocity[i]`, `injectionWeight[i]` | Geometry (const), last frame's `pressure` |
| Turbulence injection, advection, damping, boundary conditions | face | own face (`uX/uY/uZ` or scratch) | face arrays and cell arrays written by earlier passes |
| Turbulence vorticity A, A2, B | cell | `velocity[i]`, `vorticity[i]`, `vorticityMagnitude[i]` | faces, earlier cell passes |
| Turbulence vorticity C | face | own face | `velocity` (force buffer), `cellFlags` |
| Turbulence divergence and residual | cell | `divergence[i]` | `uX`, `uY`, `uZ`, `cellFlags` |
| Turbulence pressure | cells of one color | `pressure` of that color | other color, `divergence`, `cellFlags` |
| Turbulence gradient subtract | face | own face | `pressure`, `cellFlags` |
| Turbulence cell-centered output | cell | `velocity[i]` | `uX`, `uY`, `uZ`, `solidVelocity`, `cellFlags` |
| Thermal links | node | node slot range | hash, positions |
| Thermal snapshot and wind | node | `prevState[i]`, `windAtNode[i]` | node `i`, Turbulence (const) |
| Thermal update | node | node `i`, `transition[i]` | `prevState`, `windAtNode` and immutable positions of neighbors |
| Physics A-F | particle | particle, `deltaV/deltaX[i]` | Geometry, Turbulence, other particles' previous state |

All serial passes iterate in ascending index order.

---

## 18. Test Plan

Test executable `vortexel_test` (Section 4.3). `vortexel_test_main.c` runs `TestVortexelInternal`, `VortexelGeometryTest`, `VortexelTurbulenceTest`, `VortexelThermalTest`, `VortexelPhysicsTest` and `DefaultMemoryBudgetTest` (`VortexelIntegrationTest` joins with the bridge milestone). `vortexel_test_macros.h` copies the Box3D `RUN_TEST`, `RUN_SUBTEST`, `ENSURE`, `ENSURE_SMALL` pattern under `V`-prefixed names (`VRUN_TEST`, `VENSURE`, ...).

`vortexel_test_helpers.{h,c}` provide:
- `TestPlaneProvider`: `b3vTriangleProviderFcn` returning two large triangles for a plane `dot(n, p) = offset` clipped to the query box, plus `TestBoxProvider` (12 triangles of an axis-aligned box, outward winding), `TestWallProvider` and `TestManyTriangleProvider` (a fixed grid of small triangles with a settable count per region, a settable vertex offset and a settable revision, for G7). All implement the cursor contract of Section 7.2: `state[0]` is the next triangle ordinal, a call costs 1 unit of setup plus 1 unit per triangle examined, `sourceRevision` is the provider's revision (restart on mismatch), and calls whose budget is below 1 stall. They also record the largest `capacity`, `workSpent` and written count seen per call.
- `TestSerialTasks()` and `TestShuffledTasks(workerCount)`: a `b3vParallelForFcn` that splits items into chunks of `minRange`, runs them in reverse order and assigns rotating worker indices, so partition dependence shows up as checksum mismatches.
- `TestBuildGeometry(def, steps)`: steps until `b3vGeometry_IsBuildComplete`.

Every suite ends by asserting `b3vGetByteCount() == 0` (no leaks).

### 18.1 `test_vortexel_geometry.c` (`VortexelGeometryTest`)

| ID | Subtest | Checks |
|---|---|---|
| G1 | TriRefLayout | `sizeof == 8`; child/decode round trip for depths 0-12 with random paths from `b3vRandom`; reserved bits stay zero |
| G2 | TriRefDecode | depth-1 children vertices equal exact midpoints; sum of areas of all `4^d` leaves for `d = 3` equals parent area within `1e-5` relative; every leaf normal is parallel to the parent normal (same winding) |
| G3 | SdfCodec | `encode(0) = 128`, `encode(-2) = 1`, `encode(2) = 255`, `encode(10) = 255`, `encode(NaN) = 0`, `decode(0) = 2`; round trip error `<= 0.5 / 63.5` on 1000 values |
| G4 | BlockMapping | `b3vFloorDiv` / `b3vFloorMod` for negatives (`-1 -> -1, 6`; `-7 -> -1, 0`; `-8 -> -2, 6`); random grid points: `7B + l` reproduces `v`, `l` in `[0,6]`; trilinear corners in `[0,7]` |
| G5 | PlaneBuild | plane `y = 10.25` from `TestPlaneProvider`; full build; `SampleSdf` at `y` offsets in `[-0.75, 0.75]` (narrow-band trilinear interior `+/-(band - 0.5h)`) within `0.01` m of the true distance, and exact band-edge trilinear blend at `+/-0.9` m; `+1.0` m far above; only the two 25 cm sub-voxel layers that straddle the plane (40 and 41) are occluded, interior occupancy 392 per block, terrain complexity `9 * 392 / (27 * 2744)`; allocated block count equals the number of blocks the band touches |
| G6 | HaloConsistency | after G5, every allocated block's halo samples equal neighbor interior samples or 0 when the neighbor is unallocated; the `16^3` occlusion halo likewise, and occupancy equals the interior popcount |
| G7 | FrameSpreading | (a) `maxRegionsPerFrame = 100`: after one step `regionsProcessed <= 100`; frames to completion equal `ceil(queued / 100)`. (b) Triangle budget: `TestManyTriangleProvider` with 1000 triangles in one region and `maxTrianglesPerFrame = 300`: every step has `trianglesProcessed <= 300` and every provider call has `capacity <= 300`, including the first region of each frame; the region completes in 4 slices (`continuedSlices` grows by 3) with `truncatedRegions == 0`; the block keeps its previous state until the slice with `done`; the committed codes are bit-identical to a reference build with `maxTrianglesPerFrame = 4000`. (c) Work budget: `maxGatherWorkPerFrame = 120`, `maxTrianglesPerFrame = 4000`: every step has `gatherWork <= 120` and every call has `workSpent <= workBudget`; the build still completes with codes identical to the reference; a frame whose remaining work is 0 issues no call, and a stalled call leaves the region queued. (d) Same-count edit: after the first slice, the provider moves every triangle by `0.25 m` along `+y` and bumps its revision (same triangle count): `regionRestarts == 1`, the restart slice is `FIRST_SLICE`, and the final codes equal a reference build of the moved set, with no codes from the old set. (e) A scroll that moves the active block out of the window drops the region without a crash, leaked block or stale commit. (f) `maxTrianglesPerRegion = 500`: `truncatedRegions == 1` and exactly the first 500 triangles are rasterized. (g) Near-limit same-count restart: `maxTrianglesPerRegion = 500`, `maxTrianglesPerFrame = 499`, a 600-triangle region: the first slice stages 499 (`emitted = 499`, not done); the provider then bumps its revision with the same count; the next slice is detected as a restart before the cap, so it stages up to 499 triangles of the new set (not 1), `truncatedRegions` stays 0 on that slice, the region is not marked done by it, and the region later truncates exactly once at 500 triangles of the new set, with codes equal to a reference build of those 500 |
| G8 | SubdivisionEquivalence | one large diagonal triangle rasterized with `maxSubdivDepth = 0` and `6`: every code differs by at most 1; fewer `samplesEvaluated` with subdivision |
| G9 | ManualBuild | `autoBuild = false`: no blocks after 10 steps; `RequestBuild(box)` builds only blocks overlapping the box (plus band) |
| G10 | Scrolling | move focus 20 m along +X: blocks leaving the window are freed (`allocatedBlocks` drops, free list consistent), new cells build, `SampleSdf` correct in the new window |
| G11 | Colliders | `b3vColliderSignedDistance` for sphere/capsule/box at inside, surface and outside points against closed forms (`1e-5`); normals unit length; `QueryCollidersAtPoint` returns expected ascending indices; overflow counting |
| G12 | Raycast | ray straight down onto the G5 plane hits at the face of the occluded sub-voxel shell (down ray `y = 10.5`, sub-voxel y 41; up ray `y = 10.0`, sub-voxel y 40), normal `(0,1,0)`; ray parallel above misses; ray starting inside hits at fraction 0 |
| G13 | Memory | `b3vComputeGeometryMemory(default) <= 65 MiB` and equals the `b3vGetByteCount` delta of create (40,247,488 bytes) |
| G14 | Determinism | box + plane scene built with `TestSerialTasks` and `TestShuffledTasks(7)`: equal checksums of `sdfPool`, `occlusionPool`, `blockIndexTable`, `blockOccupancy` |
| G16 | BoundaryFallback | `TestPlaneProvider` plane `x = 71.5 * h` (block 10 owns grid `x` 70..76; grid 70 is 1.5 voxels from the plane and grid 69 is 2.5 voxels away, so block 9 has no interior sample within the band): after the build block 9 is unallocated and block 10 is allocated; `SampleSdf` at grid `x = 69.5` returns `1.75 h` and at `x = 69.9` returns `1.55 h` (within `0.01` m), continuous with samples just inside block 10; `SampleSdfCell` there reports `allocated = true` with the `x = 70` corners at `1.5 h` and the `x = 69` corners at `+2h`; points in block 9 with local `x` in `[0, 5]` return `+2h`; a reference run adding a small triangle at `x = 64 h` (forces block 9 to be allocated, more than 2 voxels from grid 69) gives the same values at the boundary points within `1e-6` |
| G17 | PoolSaturation | `blockCapacity = 64` with a plane `y = 10.25` touching more than 64 blocks: the build completes without assert or crash; `allocatedBlocks == 64`; `blockOverflows` equals the number of touched regions minus 64; the free list is empty and holds no duplicate index; `blockIndex` maps exactly 64 slots to distinct pool indices; every allocated block passes the G6 halo check; `b3vGetByteCount` is unchanged by stepping. Overflow reads (Section 9.8): (1) for an overflowed block whose `+x`, `+y` and `+z` neighbors are all unallocated, every interior and boundary point on the plane returns `+2h` and `SampleSdfCell` reports `allocated = false`; (2) for an overflowed block `B` whose `+x` neighbor is allocated (an outer-ring block next to the allocated core), points in cells with local `x` base in `[0, 5]` return `+2h` with `allocated = false`, while points in the boundary cell with local `x` base 6 return the trilinear blend of `+2` (the corners in `B`) and the neighbor's stored boundary codes (the corners in `B + (1,0,0)`), within `1e-6` of that formula, with `allocated = true`. A second `RequestFullBuild` leaves `allocatedBlocks`, the allocated slot set and their codes identical and adds the same overflow count again |
| G15 | HeaderIsolation | the file includes `vortexel_geometry.h` first; `#if defined( B3V_TURBULENCE_HEADER ) || defined( B3V_THERMAL_HEADER ) || defined( B3V_PHYSICS_HEADER ) || defined( B3V_BRIDGE_HEADER )` then `#error` |
| G18 | ThinFeature | two parallel walls 0.5 m apart (`x = 0.125 / 0.625` and `3.375 / 3.875`, across a block boundary): both walls are occluded and the sub-voxel corridor between them stays clear for point, count and ray queries (corridor gaps of 1 and 14 sub-voxels) |
| G19 | ColliderAabbQuery | `colliderQueryMargin = 0`: box overlap finds colliders a point query at the box center misses; ascending, deduplicated, capacity-limited results; huge, inverted and `NULL` queries; 300 random boxes against brute force over 200 colliders; no allocation |

### 18.2 `test_vortexel_turbulence.c` (`VortexelTurbulenceTest`)

| ID | Subtest | Checks |
|---|---|---|
| T1 | EmitterLayout | size 80, all offsets; pack/unpack of shape, falloff, flags |
| T2 | EmitterShapes | sphere radial at half radius points outward with expected magnitude; outside each shape 0; box axial along rotated +Y; cylinder swirl orthogonal to axis and radial; cone zero behind the apex; falloff values at `n = 0`, `inner`, `1` per curve |
| T3 | EmitterHash | 200 random emitters: hashed fallback sum equals brute force sum over all slots within `1e-5` at 1000 points; overflow emitters included |
| T4 | EmitterLifetime | lifetime 0.5 s emitter invalid after 31 steps at 1/60; generation increments; stale id rejected |
| T5 | UniformWindNoGeometry | no geometry, global wind `(5,0,0)`: after 120 steps interior cells within `0.2` m/s of `(5,0,0)`; residual divergence below `0.05` |
| T6 | Projection | 16 x 16 x 16 grid, no geometry, zero global wind, `pressureIterations = 100`, `pressureRelaxation = 1`, faces `uX`, `uY`, `uZ` from `b3vRandom` in `[-1, 1]`, one projection: the test computes the RMS of `div(uX, uY, uZ)` (Section 10.12, step 1 formula) over solvable cells directly from the stored faces in the buffer view before and after; the ratio is `>= 10`, and the after value equals `stats.divergenceResidual` within `1e-6` relative; a second run with a solid wall slab (Geometry wall) across the middle also reaches at least 10x and every solid face equals `solidFaceVel` |
| T16 | EnclosedCell | 8 x 8 x 8 grid with Geometry from `TestBoxProvider` shells arranged so one non-solid cell has 6 solid neighbors; random initial faces: after 10 steps the enclosed cell has `pressure == 0`, cell `velocity == 0` and its 6 faces equal `solidFaceVel` (0 for terrain); no buffer holds `NaN` or infinity; the cell is excluded from `divergenceResidual`; the remaining cells still reach the 10x reduction of T6 |
| T17 | SolidVelocity | a moving collider box (`B3V_COLLIDER_OCCLUDES_WIND`, linear velocity `(3, 0, 0)`, angular `(0, 2, 0)`): every covered cell has `solidVelocity` equal to `b3vColliderPointVelocity` at its center within `1e-6`; after the step every face touching a covered cell equals `solidFaceVel` and the covered cells' `velocity` equals `solidVelocity`; after the collider is removed, `solidVelocity` of those cells is exactly zero at the next step; serial vs shuffled checksums of `solidVelocity` match |
| T7 | WallShelter | Geometry wall across the wind: solid cells zero; mean leeward speed within 4 m behind the wall below 50% of open-area speed |
| T8 | DualMask | windward stagnation cell injection weight below 0.5 of the open-cell weight; complexity mask below 1 next to the wall and 1 in the open |
| T9 | IndoorMask | indoor box: injection 0 inside; fallback wind inside equals emitter contribution only; an emitter inside the box still produces wind |
| T10 | Recentering | `uX`, `uY`, `uZ` values of copied faces are bit-identical at the same world positions after a shift; newly exposed faces equal the fallback wind component |
| T11 | FallbackMode | simulation disabled: open-area sample equals `globalWind * fallbackAttenuation`; occluded point gives 0; blend continuity: samples 1 cm apart across the blend band differ by less than 0.05 m/s |
| T12 | BufferView | dimensions, pointers and emitter CSR consistent with queries |
| T13 | Memory | default `<= 15 MiB`, equals create delta (11,356,064 bytes); disabled simulation allocates only the emitter and indoor arrays |
| T14 | Determinism | serial vs shuffled tasks: checksums of `uX`, `uY`, `uZ`, `velocity` and `pressure` after 60 steps match |
| T15 | HeaderIsolation | no thermal, physics or bridge marker after including `vortexel_turbulence.h` |
| T18 | ThinGeometrySolid | floor plane `y = 0.125`: 256 solid cells, all in layer `y = 0`; thin wall `x = 0.625`: exactly 96 solid cells; 0.01 m pole: none |

### 18.3 `test_vortexel_thermal.c` (`VortexelThermalTest`)

| ID | Subtest | Checks |
|---|---|---|
| H1 | Layouts | node 64, event 24, heat source 32, offsets |
| H2 | StateMachine | one node, heatRise rate 1, `igniteTime 2`, `burnDuration 5`, dt 1/60: Ignited at step 120 (plus or minus 1), BurnedOut 300 steps later; events in that order; `burnProgress` monotonic from 0 to 1 |
| H3 | Cooling | 1 s of heat then none: `heatAccum` falls at `coolingRate`, returns to Idle |
| H4 | ForcedSources | forced ignite gives Burning immediately with zero `incomingDir`; forced extinguish gives Idle with `heatAccum = -igniteTime`; re-ignition needs `2 * igniteTime` of exposure |
| H5 | LinkBuild | 3D lattice spacing 1, radius 0.5: interior nodes have 6 links; a node raised by 0.5 m still links; nodes 2 m apart do not; capped at `maxLinksPerNode` by nearest distance |
| H6 | PropagationChain | line of 10 nodes: fire reaches the last node within the analytic window; `incomingDir` of node k points from k-1 to k |
| H7 | WindCoupling | turbulence in fallback mode with wind `+X 6 m/s`: after 10 s, burned count with `x > 0` exceeds count with `x < 0`; flame tilt of burning nodes parallel to `+X` |
| H8 | Uphill | slope grid: uphill neighbors ignite earlier than downhill ones |
| H9 | EventOverflow | event capacity 4 with 10 simultaneous ignitions: 4 events, `droppedCount == 6` |
| H10 | QuerySphere | returns exact ascending indices |
| H11 | Memory | default `<= 5 MiB`, equals create delta (4,760,000 bytes) |
| H12 | Determinism | serial vs shuffled: node buffer checksums equal after 600 steps |
| H13 | OneHopPerStep | horizontal line of 6 nodes 1 m apart along `+x`, radius 0.5, `igniteTime = 1e-4` s, `burnDuration = 10` s, `spreadRate = 10`, dt 1/60 (one step of input from one burning link ignites a node); forced ignite of the node at `x = 0`: after step `k` (`k = 1 .. 5`) exactly the `k` nodes with the smallest `x` are Burning and the next node is still Idle or Heating. Three runs: `TestSerialTasks`, `TestShuffledTasks(7)`, and the nodes added in reverse order. Comparison is canonical: each run's node records are copied into canonical forward spatial order (ascending position `x`, then `y`, then `z`) through the permutation `canonical[i] = run index of the i-th node in that order`, and node-index fields and event node indices are mapped through the same permutation (events then sorted by step and canonical index). The canonical records are compared field by field (`state`, `heatAccum`, `burnElapsed`, `burnProgress`, `incomingDir`, `flameTilt`, flags) and the FNV-1a checksum is computed over the canonical array, never over the raw insertion-ordered buffer; all three checksums are equal. In this line at most one burning neighbor contributes at each ignition, so the link order, which differs between insertion orders, does not change any float sum |

### 18.4 `test_vortexel_physics.c` (`VortexelPhysicsTest`)

| ID | Subtest | Checks |
|---|---|---|
| P1 | Layouts | particle 64, shape 236, offsets |
| P2 | ShapeBuilders | vertex counts 4, 8, 6, 6, 4, 12; circumradius and inradius exact for built-ins; centroids at origin; rock deterministic per seed |
| P3 | Welding | cube corners duplicated 3x with `1e-5` jitter weld to 8 with `weldEps = 1e-4`; 17 unique points make `b3vMakeCustomShape` return false; 3 points return false |
| P4 | RepresentativeNormal | corners from planar fields with 50 random normals: error below `1e-4`; all-equal corners return the fallback |
| P5 | RestOnGround | box dropped on the G5 plane rests within 3 s (RESTING set), bottom height within 0.03 m of the plane, zero velocity |
| P6 | SlopeSettling | 20 degree plane, friction 0.6: box displacement over the final second below 0.01 m |
| P7 | Restitution | rebound height below the drop height and above zero for restitution 0.5; no bounce under the threshold speed |
| P8 | ParticlePair | two octahedra head-on: separate after contact; total linear momentum change below `1e-4` |
| P9 | PileStability | 200 mixed particles dropped in a pit: after 5 s max speed below 0.5 m/s and no particle deeper than 0.1 m below the surface |
| P10 | DynamicCollider | moving box collider sweeps resting pebbles: they gain velocity along the sweep and wake up |
| P11 | WakeUp | resting leaf with fallback wind 0 stays resting; with 6 m/s wind gains angular speed above 5 rad/s and loses RESTING; a resting rock under the same wind stays resting |
| P12 | Lifetime | particles with lifetime 1 s are removed after 61 steps; removal keeps remaining particles intact |
| P13 | Memory | 10,000 particles `<= 10 MiB`, equals create delta (1,483,072 bytes) |
| P14 | Determinism | serial vs shuffled: particle buffer checksum equal after 300 steps |
| P15 | RoundShapeBuilder | sphere and capsule type, vertices, radii, material and analytic inverse inertia; `AddShape` rejects wrong vertex counts |
| P16 | RoundShapeDrop | sphere and tilted capsule dropped on the Geometry plane bounce, then rest at height `inRadius` with the capsule axis horizontal |
| P17 | RoundShapeRolling | sliding sphere and capsule spin up until the contact point velocity is near zero, then come to rest |
| P18 | RoundShapeCollider | both rest on a static box collider and are woken and pushed by a moving box |
| P19 | RoundShapePair | sphere and capsule collide head-on through their inspheres and separate |
| P20 | RoundShapeDraw | `drawSphereFcn` and `drawCapsuleFcn` receive scaled radii and endpoints; box fallback when they are `NULL` |
| P21 | ZeroMarginCollider | `colliderQueryMargin = 0`: a sphere and a capsule of radius 0.5 centered 0.25 m outside a moving box receive its impulse |

### 18.5 `test_vortexel_integration.c` (`VortexelIntegrationTest`)

Uses the Box3D public API to build worlds.

| ID | Subtest | Checks |
|---|---|---|
| I1 | BridgeTriangles | static `b3CreateBoxMesh` body, static hull box and a `b3CreateGrid` height field: triangle counts and positions match the shapes; normals point outward / up; anchor offset applied (anchor `(100, 0, -50)`) |
| I2 | BridgeLargeWorld | double precision builds only (`#if defined( BOX3D_DOUBLE_PRECISION )`): world near `(1e6, 0, 1e6)` with the anchor at the same point; triangles within `1e-3` m of expected local coordinates |
| I3 | BridgeColliders | dynamic sphere, capsule and box bodies give colliders with correct centers, radii, rotations and point velocities; a static box with the thin category becomes `THIN_STATIC` and is absent from triangles |
| I4 | ClickToGo | `b3vSystem_CreateForWorld` on a terrain world: build completes within 200 steps; `b3vSystem_SampleDistance` near 0 on the ground; global wind yields nonzero samples; `b3vSystem_GetMemory().totalBytes < 100 MiB` and each module within its limit |
| I5 | FullPipeline | fire, debris and wind for 300 frames: no NaN or infinity in any buffer view; two identical systems produce identical checksums |
| I6 | ApplyWind | light dynamic box in 8 m/s wind with `applyWindToBodies`: velocity grows along the wind after 60 frames |
| I7 | ModuleFlags | every one of the 16 `moduleFlags` combinations with a world containing a dynamic sphere: create, 30 `b3vSystem_Step` calls and one `b3vSystem_Draw` complete without crash, and disabled modules' accessors return `NULL`; turbulence disabled: physics and thermal run without wind and `SampleWind` is zero; geometry disabled: no collider scratch is allocated (create byte delta equals `b3vComputeSystemMemory`), turbulence has no solid cells, physics particles fall through the ground with zero terrain and collider contacts, and `SampleDistance` returns `+2 * voxelSize`; `b3vSystem_Step( NULL, ... )` and `b3vSystem_Draw( NULL, ... )` return without effect |
| I8 | MemoryLimits | a definition exceeding a limit makes `b3vSystem_Create` return NULL with no allocation left behind |
| I9 | BridgeResume | static mesh (`b3CreateBoxMesh` subdivided to about 2000 triangles), height field (`b3CreateGrid` 40 x 40), hull box and a compound with a mesh child and a hull child, all overlapping one query box. (a) Gathering with `capacity = 37` per call, and separately with a small `workBudget = setup + 9` per call, concatenates to exactly the single-call output (same triangles, same order, no duplicates or gaps) and ends with `done`. (b) Broadphase once: `regionStarts` grows by exactly 1 for the whole multi-slice region, and `regionResumes` equals the slice count minus 1. (c) Multi-slice BVH resume: with the small work budget, `bvhNodesPopped` summed over all slices equals the count of a single uninterrupted traversal exactly (zero re-traversal), `meshBvhTop` never exceeds `treeHeight + 1`, and every call that is not stalled advances the written count or the saved position. (d) Changing one body transform between slices (same shape set and count) restarts the region: `regionRestarts` grows by 1, `regionStarts` by 1, `sourceRevision` changes, and the next output starts from the first triangle. (e) Same-size compound mutation: between slices, the test mirrors the hull points of the compound's hull child in place through the data pointer it created (same pointer, byteCount, bounds and child counts, so the fingerprint is unchanged) and calls `b3vBridge_NotifyStaticChanged`: the next call restarts, and the completed output equals a fresh single-call gather of the mutated compound. (f) Destroying a shape of the region between slices restarts the region through `b3Shape_IsValid` without touching the destroyed id. (g) Calling with `workBudget == 0` performs zero broadphase work (`regionStarts` unchanged, `workSpent == 0`, `stalledCalls++`, cursor unchanged); calling a fresh region with `workBudget == 1` executes broadphase once (`regionStarts` += 1, `workSpent == 1`, `R` cached, 0 triangles emitted); on resume, `workBudget == 1 + shapeCount` stalls cleanly without livelock (`workSpent == 0`, `stalledCalls++`, cursor unchanged, zero additional `regionStarts`), and `workBudget == 1 + shapeCount + 1` makes at least 1 unit of forward progress |

### 18.6 Precision builds

CI configures twice: default, and `-DBOX3D_DOUBLE_PRECISION=ON`, both with `-DBOX3D_VORTEXEL=ON -DBOX3D_COMPILE_WARNING_AS_ERROR=ON`, on MSVC and on GCC or Clang. All suites pass in all four combinations.

### 18.7 Dependency hygiene

G15 and T15 above, plus a review check: `grep -n "box3d/box3d.h\|box3d/collision.h\|b3World_\|b3Body_\|b3Shape_\|b3Query" vortexel/src` matches only `vortexel_box3d_bridge.c`.

---

## 19. Interactive Samples

`vortexel/samples/sample_vortexel.cpp` (C++20) defines three `Sample` subclasses registered with `RegisterSample( "Vortexel", "<name>", Create )`. All use `b3vSystem` with the Box3D sample world, call `b3vSystem_Step` after `Sample::Step()`, and draw through a `b3vDebugDraw` adapter mapped onto `gfx/draw.h` (`DrawLine`, `DrawPoint`, `DrawArrow`, `DrawCubeEx` or `DrawAabb` for boxes, `DrawWireSphere`, `DrawWireCapsule`; `0xRRGGBB` converted to `Vec4`). The focus is the camera pivot. The anchor is the world origin. `DrawControls` uses ImGui for settings and shows `b3vSystemStats`.

| Sample | Scene | Interaction and display |
|---|---|---|
| **Geometry SDF** | wave height field, static hull buildings, a thin roof box in the thin category, a mesh torus | toggles: blocks, SDF surface points (codes 120-136), occlusion slice at an adjustable height, colliders, build queue; manual-build mode with a "build around cursor" button; click raycast shows the hit point and normal; stats: allocated blocks, queue, regions and triangles per frame |
| **Wind Tunnel** | cliff walls and a canyon, a hollow house with an indoor volume, a kinematic rotating paddle (moving occluder) | global wind direction and speed sliders; click spawns a sphere blast emitter (1 s lifetime); presets for cone fan, cylinder vortex and box calm zone; toggle simulation (fallback mode); draw wind arrows on a slice, pressure (red positive, green negative), injection mask; light dynamic boxes pushed by `b3vBridge_ApplyWind` |
| **Grass Fire and Debris** | hilly height field covered by a node grid (spacing 0.8 m, about 20,000 nodes), rocks scattered | click ignites (forced ignite source); key `E` extinguishes around the cursor; wind slider shows downwind spread and flame tilt arrows; key `B` (with ImGui buttons for every key action, since the upstream sample host intercepts `R` as sample restart) spawns 500 debris particles (tetra, box, rock, prism); key `L` spawns 300 leaves showing wake-up overreaction; a kinematic capsule "sword" sweeps on key `S` and launches pebbles; event counter from `b3vThermal_GetEvents` |

---

## 20. Implementation Work Packages

Packages run in this order; each lists the files it owns. Every package also writes its tests and keeps both precision builds warning-free.

| WP | Scope | Files | Depends on |
|---|---|---|---|
| WP1 | Build skeleton, base, types, internal utilities, test harness | `CMakeLists.txt`, `test/CMakeLists.txt`, `vortexel_base.h`, `vortexel_types.h`, `vortexel_internal.{h,c}`, `vortexel_test_*` | none |
| WP2 | Geometry | `vortexel_geometry.h`, `vortexel_geometry.c`, `vortexel_geometry_raster.c`, `test_vortexel_geometry.c` | WP1 |
| WP3 | Turbulence | `vortexel_turbulence.h`, `vortexel_turbulence.c`, `vortexel_wind_emitter.c`, `test_vortexel_turbulence.c` | WP2 |
| WP4 | Thermal Conductor | `vortexel_thermal.h`, `vortexel_thermal.c`, `test_vortexel_thermal.c` | WP3 |
| WP5 | Tiny Physics | `vortexel_physics.h`, `vortexel_physics.c`, `vortexel_physics_shapes.c`, `test_vortexel_physics.c` | WP2, WP3 |
| WP6 | Bridge and system | `vortexel_box3d_bridge.{h,c}`, `vortexel.h`, `vortexel_system.c`, `test_vortexel_integration.c` | WP2-WP5 |
| WP7 | Samples and root hook | `samples/CMakeLists.txt`, `sample_vortexel.cpp`, the 4-line root block | WP6 |

WP4 and WP5 can run in parallel after WP3. Acceptance for every package: all its tests pass in both precision modes, `b3vGetByteCount() == 0` after its suite, and `git status` shows changes only under `vortexel/` (plus the root block in WP7).

---

## 21. Decision Log

| ID | Decision | Reason |
|---|---|---|
| D1 | CPU-first C17 with flat GPU-ready buffers | Box3D is a CPU library; buffer views keep a later compute-shader port straightforward |
| D2 | Toroidal block table with absolute coordinates | scrolling frees and enqueues blocks without copying any SDF data |
| D3 | Simplified SDF (band only, hollow interiors, unset reads as outside) | the talk accepts hollow interiors for VFX; it removes the cost of inside/outside classification |
| D4 | Halo samples copied from neighbors, not recomputed; halo-only blocks never allocated | 33% less rasterization per region; the halo pass is cheap and keeps trilinear lookups inside one allocated block; an unallocated block falls back to per-corner neighbor lookup (Section 9.2), so no pool slots go to halo-only blocks |
| D5 | Staggered MAC face velocities with a cell-centered output array | divergence, Laplacian and gradient are exactly compatible on the stored faces, so the reported residual is the true divergence and no checkerboard mode exists; the cell-centered `velocity` array keeps sampling, the buffer view and GPU upload simple |
| D6 | Staging-index tri refs (no mesh id) | the bridge copies triangles per region; a 32-bit index plus depth and path matches the talk's 8-byte record |
| D7 | Emitters carry axial, radial and swirl speeds | one evaluation path covers wind fans, blasts and vortices for all four shapes |
| D8 | Static spheres and capsules become colliders, not triangles | avoids tessellation and keeps thin-geometry handling in one place |
| D9 | Unit-mass particles, hidden mass | the talk masks mass for artists; equal masses make insphere contacts symmetric and deterministic |
| D10 | Jacobi particle contacts and Jacobi thermal updates | partition-independent determinism at the cost of slightly slower convergence |
| D11 | Bridge never depends on Vortexel modules | Box3D coupling stays in one file; wind and collider exchange use callbacks and plain records |
| D12 | Spec file lives in `vortexel/DESIGN_SPEC.md` inside the repository | every Vortexel artifact stays under `vortexel/`, so upstream merges never conflict |
| D13 | Resumable `b3vTriangleCursor` with work units and a source revision; one active region at a time | `maxTrianglesPerFrame` and `maxGatherWorkPerFrame` bound resumable per-slice extraction and resume validation for every frame, including the first region (the one-time atomic `b3World_OverlapAABB`, initial sort, and initial fingerprint on region start are exempt and charged as 1 flat unit because upstream `box3d/src/` is untouched); large regions continue across frames without truncation or re-scanning, and same-count edits restart cleanly; only `maxTrianglesPerRegion` truncates; one 2,744-byte scratch suffices |
| D14 | Thermal `prevState` snapshot (1 byte per node) | removes the read-while-write race of the parallel update and fixes propagation at one link per step |
| D15 | Per-cell `solidVelocity` array (12 bytes per cell) | moving-collider velocity is written once per step by the solids pass and only read afterwards, race-free; recomputing it in each pass would repeat the collider queries 5 times |
