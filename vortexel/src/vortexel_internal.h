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
// Size b3vAlloc accounts for a request of size bytes: rounded up to a multiple of B3V_ALIGNMENT.
// Compute-memory functions sum this value per array so they match the byte counter exactly.
int64_t b3vAlignedSize( int64_t size );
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
