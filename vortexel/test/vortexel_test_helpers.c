// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "vortexel_test_helpers.h"

#include "vortexel_internal.h"

#include <stdint.h>
#include <stdio.h>

typedef b3vTriangle TriangleFcn( const void* shape, b3AABB bounds, int32_t ordinal );

void TestResetProviderStats( TestProviderStats* stats )
{
	stats->callCount = 0;
	stats->stalledCalls = 0;
	stats->restartCount = 0;
	stats->maxCapacity = 0;
	stats->maxWorkSpent = 0;
	stats->maxWritten = 0;
}

// Shared cursor logic. total is the triangle count of the set for bounds; fcn builds one triangle.
static int32_t ProvideTriangles( TestProviderStats* stats, uint64_t revision, int32_t total, TriangleFcn* fcn,
								 const void* shape, b3AABB bounds, b3vTriangleCursor* cursor, b3vTriangle* triangles,
								 int32_t capacity )
{
	stats->callCount += 1;
	stats->maxCapacity = b3vMaxInt( stats->maxCapacity, capacity );

	if ( revision == 0u )
	{
		revision = 1u;
	}

	bool fresh = cursor->sourceRevision == 0u;
	bool restart = fresh == false && cursor->sourceRevision != revision;
	int32_t start = ( fresh || restart ) ? 0 : (int32_t)cursor->state[0];
	int32_t remaining = total - start;
	int32_t budget = cursor->workBudget;

	bool stalled = remaining > 0 ? ( budget < 2 || capacity < 1 ) : ( budget < 1 );
	if ( stalled )
	{
		cursor->workSpent = 0;
		stats->stalledCalls += 1;
		return 0;
	}

	if ( restart )
	{
		stats->restartCount += 1;
	}

	int32_t written = 0;
	if ( remaining > 0 )
	{
		written = b3vMinInt( capacity, b3vMinInt( remaining, budget - 1 ) );
		for ( int32_t i = 0; i < written; ++i )
		{
			triangles[i] = fcn( shape, bounds, start + i );
		}
	}

	for ( int32_t i = 0; i < 4; ++i )
	{
		cursor->state[i] = 0u;
	}
	cursor->state[0] = (uint64_t)( start + written );
	cursor->sourceRevision = revision;
	cursor->workSpent = 1 + written;
	cursor->done = start + written >= total;

	stats->maxWorkSpent = b3vMaxInt( stats->maxWorkSpent, cursor->workSpent );
	stats->maxWritten = b3vMaxInt( stats->maxWritten, written );
	return written;
}

static b3Vec3 MakeVec3( float x, float y, float z )
{
	b3Vec3 v = { x, y, z };
	return v;
}

static bool BoundsOverlap( b3AABB a, b3AABB b )
{
	return a.lowerBound.x <= b.upperBound.x && b.lowerBound.x <= a.upperBound.x && a.lowerBound.y <= b.upperBound.y &&
		   b.lowerBound.y <= a.upperBound.y && a.lowerBound.z <= b.upperBound.z && b.lowerBound.z <= a.upperBound.z;
}

static b3Vec3 BoundsCenter( b3AABB box )
{
	b3Vec3 center = { 0.5f * ( box.lowerBound.x + box.upperBound.x ), 0.5f * ( box.lowerBound.y + box.upperBound.y ),
					  0.5f * ( box.lowerBound.z + box.upperBound.z ) };
	return center;
}

static b3Vec3 BoundsHalfExtents( b3AABB box )
{
	b3Vec3 extents = { 0.5f * ( box.upperBound.x - box.lowerBound.x ), 0.5f * ( box.upperBound.y - box.lowerBound.y ),
					   0.5f * ( box.upperBound.z - box.lowerBound.z ) };
	return extents;
}

// Tangent basis with cross( t1, t2 ) = n.
static void PlaneBasis( b3Vec3 n, b3Vec3* t1, b3Vec3* t2 )
{
	b3Vec3 helper = fabsf( n.y ) < 0.9f ? b3Vec3_axisY : b3Vec3_axisX;
	*t1 = b3Normalize( b3Cross( helper, n ) );
	*t2 = b3Cross( n, *t1 );
}

// Quad corners ( -, - ), ( +, - ), ( +, + ), ( -, + ) in the ( t1, t2 ) frame, split into two triangles that
// keep the winding of cross( t1, t2 ).
static b3vTriangle QuadTriangle( b3Vec3 center, b3Vec3 t1, b3Vec3 t2, float e1, float e2, int32_t ordinal )
{
	b3Vec3 a1 = b3MulSV( e1, t1 );
	b3Vec3 a2 = b3MulSV( e2, t2 );
	b3Vec3 p0 = b3Sub( b3Sub( center, a1 ), a2 );
	b3Vec3 p1 = b3Sub( b3Add( center, a1 ), a2 );
	b3Vec3 p2 = b3Add( b3Add( center, a1 ), a2 );
	b3Vec3 p3 = b3Add( b3Sub( center, a1 ), a2 );

	b3vTriangle triangle;
	triangle.a = p0;
	if ( ordinal == 0 )
	{
		triangle.b = p1;
		triangle.c = p2;
	}
	else
	{
		triangle.b = p2;
		triangle.c = p3;
	}
	return triangle;
}

// Plane

TestPlaneContext TestMakePlaneContext( b3Vec3 normal, float offset )
{
	TestPlaneContext context;
	context.normal = b3Normalize( normal );
	context.offset = offset;
	context.revision = 1u;
	TestResetProviderStats( &context.stats );
	return context;
}

static bool PlaneOverlaps( const TestPlaneContext* plane, b3AABB bounds )
{
	b3Vec3 h = BoundsHalfExtents( bounds );
	float radius = h.x * fabsf( plane->normal.x ) + h.y * fabsf( plane->normal.y ) + h.z * fabsf( plane->normal.z );
	float distance = b3Dot( plane->normal, BoundsCenter( bounds ) ) - plane->offset;
	return fabsf( distance ) <= radius;
}

static b3vTriangle PlaneTriangle( const void* shape, b3AABB bounds, int32_t ordinal )
{
	const TestPlaneContext* plane = (const TestPlaneContext*)shape;

	b3Vec3 center = BoundsCenter( bounds );
	float distance = b3Dot( plane->normal, center ) - plane->offset;
	center = b3MulSub( center, distance, plane->normal );

	// The quad radius covers the in-plane projection of the whole query box.
	float radius = 1.01f * b3Length( BoundsHalfExtents( bounds ) ) + 0.001f;

	b3Vec3 t1, t2;
	PlaneBasis( plane->normal, &t1, &t2 );
	return QuadTriangle( center, t1, t2, radius, radius, ordinal );
}

int32_t TestPlaneProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
						   void* context )
{
	TestPlaneContext* plane = (TestPlaneContext*)context;
	int32_t total = PlaneOverlaps( plane, localBounds ) ? 2 : 0;
	return ProvideTriangles( &plane->stats, plane->revision, total, PlaneTriangle, plane, localBounds, cursor,
							 triangles, capacity );
}

// Box

TestBoxContext TestMakeBoxContext( b3AABB box )
{
	TestBoxContext context;
	context.box = box;
	context.revision = 1u;
	TestResetProviderStats( &context.stats );
	return context;
}

// Corner codes per face, bit 0 = x, bit 1 = y, bit 2 = z (set selects the upper bound). Each face is
// listed counter-clockwise seen from outside: +X, -X, +Y, -Y, +Z, -Z.
static const uint8_t s_boxFaceCorners[6][4] = {
	{ 1, 3, 7, 5 }, { 0, 4, 6, 2 }, { 2, 6, 7, 3 }, { 0, 1, 5, 4 }, { 4, 5, 7, 6 }, { 0, 2, 3, 1 },
};

static b3Vec3 BoxCorner( b3AABB box, uint8_t code )
{
	b3Vec3 p = { ( code & 1u ) ? box.upperBound.x : box.lowerBound.x,
				 ( code & 2u ) ? box.upperBound.y : box.lowerBound.y,
				 ( code & 4u ) ? box.upperBound.z : box.lowerBound.z };
	return p;
}

static b3vTriangle BoxTriangle( const void* shape, b3AABB bounds, int32_t ordinal )
{
	B3V_UNUSED( bounds );
	const TestBoxContext* boxContext = (const TestBoxContext*)shape;
	const uint8_t* face = s_boxFaceCorners[ordinal >> 1];

	b3vTriangle triangle;
	triangle.a = BoxCorner( boxContext->box, face[0] );
	if ( ( ordinal & 1 ) == 0 )
	{
		triangle.b = BoxCorner( boxContext->box, face[1] );
		triangle.c = BoxCorner( boxContext->box, face[2] );
	}
	else
	{
		triangle.b = BoxCorner( boxContext->box, face[2] );
		triangle.c = BoxCorner( boxContext->box, face[3] );
	}
	return triangle;
}

int32_t TestBoxProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
						 void* context )
{
	TestBoxContext* boxContext = (TestBoxContext*)context;
	int32_t total = BoundsOverlap( boxContext->box, localBounds ) ? 12 : 0;
	return ProvideTriangles( &boxContext->stats, boxContext->revision, total, BoxTriangle, boxContext, localBounds,
							 cursor, triangles, capacity );
}

// Wall

TestWallContext TestMakeWallContext( b3Vec3 center, b3Vec3 normal, float halfWidth, float halfHeight )
{
	TestWallContext context;
	context.center = center;
	context.normal = b3Normalize( normal );
	context.halfWidth = halfWidth;
	context.halfHeight = halfHeight;
	context.revision = 1u;
	TestResetProviderStats( &context.stats );
	return context;
}

static b3AABB WallBounds( const TestWallContext* wall )
{
	b3Vec3 t1, t2;
	PlaneBasis( wall->normal, &t1, &t2 );

	b3Vec3 e = { wall->halfWidth * fabsf( t1.x ) + wall->halfHeight * fabsf( t2.x ),
				 wall->halfWidth * fabsf( t1.y ) + wall->halfHeight * fabsf( t2.y ),
				 wall->halfWidth * fabsf( t1.z ) + wall->halfHeight * fabsf( t2.z ) };

	b3AABB box = { b3Sub( wall->center, e ), b3Add( wall->center, e ) };
	return box;
}

static b3vTriangle WallTriangle( const void* shape, b3AABB bounds, int32_t ordinal )
{
	B3V_UNUSED( bounds );
	const TestWallContext* wall = (const TestWallContext*)shape;

	b3Vec3 t1, t2;
	PlaneBasis( wall->normal, &t1, &t2 );
	return QuadTriangle( wall->center, t1, t2, wall->halfWidth, wall->halfHeight, ordinal );
}

int32_t TestWallProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
						  void* context )
{
	TestWallContext* wall = (TestWallContext*)context;
	int32_t total = BoundsOverlap( WallBounds( wall ), localBounds ) ? 2 : 0;
	return ProvideTriangles( &wall->stats, wall->revision, total, WallTriangle, wall, localBounds, cursor, triangles,
							 capacity );
}

// Many triangles

TestManyTriangleContext TestMakeManyTriangleContext( int32_t triangleCount )
{
	TestManyTriangleContext context;
	context.triangleCount = triangleCount;
	context.offset = b3Vec3_zero;
	context.revision = 1u;
	TestResetProviderStats( &context.stats );
	return context;
}

static b3vTriangle ManyTriangle( const void* shape, b3AABB bounds, int32_t ordinal )
{
	const TestManyTriangleContext* many = (const TestManyTriangleContext*)shape;

	int32_t columns = (int32_t)ceilf( sqrtf( (float)many->triangleCount ) );
	while ( columns * columns < many->triangleCount )
	{
		columns += 1;
	}
	while ( columns > 1 && ( columns - 1 ) * ( columns - 1 ) >= many->triangleCount )
	{
		columns -= 1;
	}

	float cellX = ( bounds.upperBound.x - bounds.lowerBound.x ) / (float)columns;
	float cellZ = ( bounds.upperBound.z - bounds.lowerBound.z ) / (float)columns;
	float column = (float)( ordinal % columns );
	float row = (float)( ordinal / columns );

	// Each triangle spans the middle 80 percent of its cell.
	float x0 = bounds.lowerBound.x + ( column + 0.1f ) * cellX;
	float x1 = bounds.lowerBound.x + ( column + 0.9f ) * cellX;
	float z0 = bounds.lowerBound.z + ( row + 0.1f ) * cellZ;
	float z1 = bounds.lowerBound.z + ( row + 0.9f ) * cellZ;
	float y = 0.5f * ( bounds.lowerBound.y + bounds.upperBound.y );

	b3vTriangle triangle;
	triangle.a = b3Add( MakeVec3( x0, y, z0 ), many->offset );
	triangle.b = b3Add( MakeVec3( x0, y, z1 ), many->offset );
	triangle.c = b3Add( MakeVec3( x1, y, z0 ), many->offset );
	return triangle;
}

int32_t TestManyTriangleProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles,
								  int32_t capacity, void* context )
{
	TestManyTriangleContext* many = (TestManyTriangleContext*)context;
	int32_t total = b3vMaxInt( many->triangleCount, 0 );
	return ProvideTriangles( &many->stats, many->revision, total, ManyTriangle, many, localBounds, cursor, triangles,
							 capacity );
}

// Tasks

b3vTaskSystem TestSerialTasks( void )
{
	return b3vDefaultTaskSystem();
}

static void ShuffledParallelFor( b3vTaskFcn* task, int32_t itemCount, int32_t minRange, void* taskContext,
								 void* schedulerContext )
{
	int32_t workerCount = (int32_t)(intptr_t)schedulerContext;
	int32_t chunk = b3vMaxInt( minRange, 1 );
	int32_t chunkCount = ( itemCount + chunk - 1 ) / chunk;

	for ( int32_t c = chunkCount - 1; c >= 0; --c )
	{
		int32_t start = c * chunk;
		int32_t end = b3vMinInt( start + chunk, itemCount );
		task( start, end, c % workerCount, taskContext );
	}
}

b3vTaskSystem TestShuffledTasks( int32_t workerCount )
{
	B3V_ASSERT( 1 <= workerCount && workerCount <= B3V_MAX_WORKERS );

	b3vTaskSystem taskSystem = b3vDefaultTaskSystem();
	taskSystem.parallelFor = ShuffledParallelFor;
	taskSystem.schedulerContext = (void*)(intptr_t)workerCount;
	taskSystem.workerCount = workerCount;
	return taskSystem;
}

// Geometry

#ifndef B3V_STAGE_INTERNAL_ONLY

int32_t TestStepGeometryUntilComplete( b3vGeometry* geometry, b3Pos focus, int32_t maxSteps )
{
	for ( int32_t step = 1; step <= maxSteps; ++step )
	{
		b3vGeometry_Step( geometry, focus );
		if ( b3vGeometry_IsBuildComplete( geometry ) )
		{
			return step;
		}
	}

	return -1;
}

b3vGeometry* TestBuildGeometry( const b3vGeometryDef* def, int32_t maxSteps )
{
	b3vGeometry* geometry = b3vGeometry_Create( def );
	if ( geometry == NULL )
	{
		return NULL;
	}

	if ( TestStepGeometryUntilComplete( geometry, def->anchor, maxSteps ) < 0 )
	{
		fprintf( stderr, "TestBuildGeometry failed: build incomplete after %d steps\n", maxSteps );
		b3vGeometry_Destroy( geometry );
		return NULL;
	}

	return geometry;
}

#endif
