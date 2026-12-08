// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "box3d_vortexel/vortexel_geometry.h"

// Shared fixtures for the Vortexel tests. Every triangle provider follows the cursor contract of
// b3vTriangleProviderFcn:
//   - cursor->state[0] is the ordinal of the next triangle of the set.
//   - A call costs 1 unit of setup plus 1 unit per triangle examined.
//   - A call needs a budget of at least 2 units to make forward progress (1 when the set is empty or
//     finished); with less it stalls: it writes nothing, sets workSpent to 0 and keeps the cursor.
//   - sourceRevision is the revision stored in the context (never 0). A nonzero cursor revision that
//     differs restarts the set from its first triangle.

/// Largest values seen per call, plus call counters.
typedef struct TestProviderStats
{
	int32_t callCount;
	/// Calls that wrote nothing because the budget (or capacity) was too small.
	int32_t stalledCalls;
	/// Calls that restarted the set because the revision changed.
	int32_t restartCount;
	int32_t maxCapacity;
	int32_t maxWorkSpent;
	int32_t maxWritten;
} TestProviderStats;

/// Clears every counter.
void TestResetProviderStats( TestProviderStats* stats );

/// Plane dot( normal, p ) = offset.
typedef struct TestPlaneContext
{
	/// Unit length.
	b3Vec3 normal;
	float offset;
	/// Starts at 1. Bump it to simulate an edit of the source set.
	uint64_t revision;
	TestProviderStats stats;
} TestPlaneContext;

/// Normalizes normal.
TestPlaneContext TestMakePlaneContext( b3Vec3 normal, float offset );

/// Two large front-facing triangles covering the plane inside the query box. Nothing when the plane
/// misses the box. The front normal equals the context normal.
int32_t TestPlaneProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
						   void* context );

/// Axis-aligned box.
typedef struct TestBoxContext
{
	b3AABB box;
	uint64_t revision;
	TestProviderStats stats;
} TestBoxContext;

TestBoxContext TestMakeBoxContext( b3AABB box );

/// The 12 triangles of the box with outward winding. Nothing when the box misses the query box.
int32_t TestBoxProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
						 void* context );

/// One-sided rectangular wall. The rectangle spans halfWidth along cross( up, normal ) and halfHeight
/// along up for a horizontal normal.
typedef struct TestWallContext
{
	b3Vec3 center;
	/// Unit length front direction.
	b3Vec3 normal;
	float halfWidth;
	float halfHeight;
	uint64_t revision;
	TestProviderStats stats;
} TestWallContext;

/// Normalizes normal.
TestWallContext TestMakeWallContext( b3Vec3 center, b3Vec3 normal, float halfWidth, float halfHeight );

/// Two front-facing triangles of the wall rectangle. Nothing when the wall misses the query box.
int32_t TestWallProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
						  void* context );

/// A fixed square grid of small upward-facing triangles in the horizontal plane through the center of
/// the query box. Every query returns the same triangleCount triangles for the same box.
typedef struct TestManyTriangleContext
{
	/// Triangles per query box. Settable between calls.
	int32_t triangleCount;
	/// Added to every vertex. Settable between calls.
	b3Vec3 offset;
	uint64_t revision;
	TestProviderStats stats;
} TestManyTriangleContext;

TestManyTriangleContext TestMakeManyTriangleContext( int32_t triangleCount );

int32_t TestManyTriangleProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
								  void* context );

/// Serial task system.
b3vTaskSystem TestSerialTasks( void );

/// Task system whose parallel loop splits items into chunks of minRange, runs the chunks in reverse
/// order and assigns rotating worker indices, so any dependence on partitioning changes checksums.
b3vTaskSystem TestShuffledTasks( int32_t workerCount );

// The geometry helpers need the Geometry module, which an internal-only stage does not build.
#ifndef B3V_STAGE_INTERNAL_ONLY

/// Steps geometry at focus until b3vGeometry_IsBuildComplete. Returns the number of steps taken, or -1
/// when the build is still incomplete after maxSteps.
int32_t TestStepGeometryUntilComplete( b3vGeometry* geometry, b3Pos focus, int32_t maxSteps );

/// Creates geometry from def and steps it at def->anchor until the build completes. Returns NULL when
/// creation fails or the build is incomplete after maxSteps. The caller destroys the result.
b3vGeometry* TestBuildGeometry( const b3vGeometryDef* def, int32_t maxSteps );

#endif
