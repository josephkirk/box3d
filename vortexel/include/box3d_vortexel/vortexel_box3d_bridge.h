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
