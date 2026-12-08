// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "vortexel_internal.h"
#include "vortexel_test_helpers.h"
#include "vortexel_test_macros.h"

#include <stdlib.h>
#include <string.h>

int TestVortexelInternal( void );

// Allocators

typedef struct TrackingAllocator
{
	int32_t callCount;
	// Zero-based index of the allocation call that fails. Negative never fails.
	int32_t failIndex;
	bool failAll;
	int32_t liveCount;
	// Releases whose size differs from the size of the matching allocation.
	int32_t sizeMismatches;
} TrackingAllocator;

typedef struct AllocationHeader
{
	void* base;
	size_t size;
} AllocationHeader;

static void* TrackingAlloc( size_t size, int32_t alignment, void* context )
{
	TrackingAllocator* tracker = (TrackingAllocator*)context;
	int32_t index = tracker->callCount;
	tracker->callCount += 1;
	if ( tracker->failAll || index == tracker->failIndex )
	{
		return NULL;
	}

	size_t padding = (size_t)alignment + sizeof( AllocationHeader );
	if ( size > SIZE_MAX - padding )
	{
		return NULL;
	}

	void* base = malloc( size + padding );
	if ( base == NULL )
	{
		return NULL;
	}

	uintptr_t mask = (uintptr_t)alignment - 1u;
	uintptr_t address = ( (uintptr_t)base + sizeof( AllocationHeader ) + mask ) & ~mask;
	AllocationHeader* header = (AllocationHeader*)address - 1;
	header->base = base;
	header->size = size;
	tracker->liveCount += 1;
	return (void*)address;
}

static void TrackingFree( void* memory, size_t size, void* context )
{
	TrackingAllocator* tracker = (TrackingAllocator*)context;
	AllocationHeader* header = (AllocationHeader*)memory - 1;
	if ( header->size != size )
	{
		tracker->sizeMismatches += 1;
	}
	tracker->liveCount -= 1;
	free( header->base );
}

static TrackingAllocator MakeTracker( int32_t failIndex )
{
	TrackingAllocator tracker = { 0, 0, false, 0, 0 };
	tracker.failIndex = failIndex;
	return tracker;
}

static void InstallTracker( TrackingAllocator* tracker )
{
	b3vAllocator allocator = { TrackingAlloc, TrackingFree, tracker };
	b3vSetAllocator( &allocator );
}

// Hands out one address for any size. Only valid for requests whose memory is never touched.
static uint8_t s_fakeBlock[B3V_ALIGNMENT];

static void* FakeAlloc( size_t size, int32_t alignment, void* context )
{
	B3V_UNUSED( size );
	B3V_UNUSED( alignment );
	B3V_UNUSED( context );
	return s_fakeBlock;
}

static void FakeFree( void* memory, size_t size, void* context )
{
	B3V_UNUSED( memory );
	B3V_UNUSED( size );
	B3V_UNUSED( context );
}

static float FloatFromBits( uint32_t bits )
{
	float value;
	memcpy( &value, &bits, sizeof( value ) );
	return value;
}

// Memory

static int AlignedSizeTest( void )
{
	VENSURE( b3vAlignedSize( 0 ) == 0 );
	VENSURE( b3vAlignedSize( 1 ) == 32 );
	VENSURE( b3vAlignedSize( 31 ) == 32 );
	VENSURE( b3vAlignedSize( 32 ) == 32 );
	VENSURE( b3vAlignedSize( 33 ) == 64 );
	VENSURE( b3vAlignedSize( 1000 ) == 1024 );
	VENSURE( b3vAlignedSize( -1 ) == -1 );
	VENSURE( b3vAlignedSize( -32 ) == -1 );
	VENSURE( b3vAlignedSize( INT64_MIN ) == -1 );
	VENSURE( b3vAlignedSize( B3V_MAX_ALLOC_BYTES ) == B3V_MAX_ALLOC_BYTES );
	VENSURE( b3vAlignedSize( B3V_MAX_ALLOC_BYTES - 1 ) == B3V_MAX_ALLOC_BYTES );
	VENSURE( b3vAlignedSize( B3V_MAX_ALLOC_BYTES + 1 ) == -1 );
	VENSURE( b3vAlignedSize( INT64_MAX ) == -1 );
	return 0;
}

static int AllocationTest( void )
{
	VENSURE( b3vGetByteCount() == 0 );
	VENSURE( b3vAlloc( 0u ) == NULL );
	VENSURE( b3vAllocZeroed( 0u ) == NULL );
	VENSURE( b3vAlloc( SIZE_MAX ) == NULL );
	VENSURE( b3vAllocZeroed( SIZE_MAX ) == NULL );
	VENSURE( b3vAlloc( (size_t)B3V_MAX_ALLOC_BYTES + 1u ) == NULL );
	VENSURE( b3vGetByteCount() == 0 );

	void* memory = b3vAlloc( 33u );
	VENSURE( memory != NULL );
	VENSURE( ( (uintptr_t)memory & ( B3V_ALIGNMENT - 1 ) ) == 0u );
	VENSURE( b3vGetByteCount() == 64 );
	b3vFree( memory, 33u );
	VENSURE( b3vGetByteCount() == 0 );

	uint8_t* zeroed = (uint8_t*)b3vAllocZeroed( 100u );
	VENSURE( zeroed != NULL );
	VENSURE( b3vGetByteCount() == 128 );
	for ( int32_t i = 0; i < 128; ++i )
	{
		VENSURE( zeroed[i] == 0u );
	}
	b3vFree( zeroed, 100u );
	b3vFree( NULL, 100u );
	VENSURE( b3vGetByteCount() == 0 );

	// A failing allocator is reported through NULL in every build type.
	TrackingAllocator failing = MakeTracker( -1 );
	failing.failAll = true;
	InstallTracker( &failing );
	VENSURE( b3vAlloc( 64u ) == NULL );
	VENSURE( b3vAllocZeroed( 64u ) == NULL );
	VENSURE( b3vAlloc( (size_t)B3V_MAX_ALLOC_BYTES ) == NULL );
	VENSURE( failing.callCount == 3 );
	VENSURE( b3vGetByteCount() == 0 );
	b3vSetAllocator( NULL );

	// The byte counter refuses requests that would overflow it.
	b3vAllocator fake = { FakeAlloc, FakeFree, NULL };
	b3vSetAllocator( &fake );
	size_t huge = (size_t)B3V_MAX_ALLOC_BYTES;
	void* first = b3vAlloc( huge );
	void* second = b3vAlloc( huge );
	VENSURE( first != NULL && second != NULL );
	VENSURE( b3vAlloc( huge ) == NULL );
	VENSURE( b3vGetByteCount() == 2 * B3V_MAX_ALLOC_BYTES );
	b3vFree( second, huge );
	b3vFree( first, huge );
	VENSURE( b3vGetByteCount() == 0 );
	b3vSetAllocator( NULL );
	return 0;
}

// Spatial hash

typedef struct VisitRecord
{
	int32_t count;
	int32_t items[32];
} VisitRecord;

static bool RecordVisit( int32_t item, void* context )
{
	VisitRecord* record = (VisitRecord*)context;
	if ( record->count < B3V_ARRAY_COUNT( record->items ) )
	{
		record->items[record->count] = item;
	}
	record->count += 1;
	return true;
}

static bool StopAtFirstVisit( int32_t item, void* context )
{
	RecordVisit( item, context );
	return false;
}

static VisitRecord QueryAt( const b3vSpatialHash* hash, b3Vec3 point )
{
	VisitRecord record = { 0, { 0 } };
	b3vSpatialHash_QueryPoint( hash, point, RecordVisit, &record );
	return record;
}

static int32_t CountItem( const VisitRecord* record, int32_t item )
{
	int32_t count = 0;
	for ( int32_t i = 0; i < record->count && i < B3V_ARRAY_COUNT( record->items ); ++i )
	{
		count += record->items[i] == item ? 1 : 0;
	}
	return count;
}

static bool IsZeroHash( const b3vSpatialHash* hash )
{
	return hash->bucketStart == NULL && hash->bucketCursor == NULL && hash->entries == NULL && hash->overflow == NULL &&
		   hash->scratchBuckets == NULL && hash->bucketCount == 0 && hash->entryCapacity == 0 &&
		   hash->overflowCapacity == 0 && hash->maxCellsPerItem == 0 && hash->entryCount == 0 &&
		   hash->overflowCount == 0 && hash->droppedCount == 0 && hash->cellSize == 0.0f &&
		   hash->inverseCellSize == 0.0f;
}

static int SpatialHashBuildTest( void )
{
	// Default collider hash of Section 15: no scratch buffer and four rounded arrays.
	VENSURE( b3vSpatialHash_ComputeMemory( 4096, 8192, 256, 64 ) == 16416 + 16384 + 32768 + 1024 );

	b3vSpatialHash hash;
	VENSURE( b3vSpatialHash_Create( &hash, 4.0f, 64, 100, 8, 64 ) );
	VENSURE( hash.scratchBuckets == NULL );
	VENSURE( b3vGetByteCount() == b3vSpatialHash_ComputeMemory( 64, 100, 8, 64 ) );

	b3AABB boxes[3] = {
		{ { 0.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 1.0f } },
		{ { 0.0f, 0.0f, 0.0f }, { 5.0f, 1.0f, 1.0f } },
		{ { -100.0f, -100.0f, -100.0f }, { 100.0f, 100.0f, 100.0f } },
	};
	uint8_t active[3] = { 1, 1, 1 };
	b3vSpatialHash_BuildBoxes( &hash, boxes, active, 3 );
	VENSURE( hash.overflowCount == 1 && hash.overflow[0] == 2 );
	VENSURE( hash.entryCount == 3 && hash.droppedCount == 0 );

	b3Vec3 point = { 0.5f, 0.5f, 0.5f };
	VisitRecord record = QueryAt( &hash, point );
	VENSURE( record.count == 3 && record.items[0] == 0 && record.items[1] == 1 && record.items[2] == 2 );

	VisitRecord stopped = { 0, { 0 } };
	b3vSpatialHash_QueryPoint( &hash, point, StopAtFirstVisit, &stopped );
	VENSURE( stopped.count == 1 );

	active[0] = 0;
	b3vSpatialHash_BuildBoxes( &hash, boxes, active, 3 );
	record = QueryAt( &hash, point );
	VENSURE( record.count == 2 && record.items[0] == 1 && record.items[1] == 2 );

	b3AABB query = { { -1.0f, -1.0f, -1.0f }, { 5.0f, 5.0f, 5.0f } };
	int32_t buckets[64];
	int32_t bucketCount = b3vSpatialHash_CollectBuckets( &hash, query, buckets, 64 );
	VENSURE( bucketCount > 0 && bucketCount <= 27 );
	for ( int32_t i = 1; i < bucketCount; ++i )
	{
		VENSURE( buckets[i - 1] < buckets[i] );
	}
	VENSURE( b3vSpatialHash_CollectBuckets( &hash, query, buckets, 2 ) == 2 );
	VENSURE( b3vSpatialHash_CollectBuckets( &hash, query, buckets, 0 ) == 0 );
	VENSURE( b3vSpatialHash_CollectBuckets( &hash, query, NULL, 64 ) == 0 );
	b3vSpatialHash_Destroy( &hash );
	VENSURE( b3vGetByteCount() == 0 );

	b3Vec3 points[5] = {
		{ 1.0f, 1.0f, 1.0f }, { 2.0f, 2.0f, 2.0f },	   { 40.0f, 0.0f, 0.0f },
		{ 1.5f, 1.0f, 1.0f }, { -3.0f, -3.0f, -3.0f },
	};
	VENSURE( b3vSpatialHash_Create( &hash, 4.0f, 16, 5, 1, 8 ) );
	b3vSpatialHash_BuildPoints( &hash, points, (int32_t)sizeof( b3Vec3 ), 5 );
	VENSURE( hash.entryCount == 5 && hash.overflowCount == 0 );
	record = QueryAt( &hash, points[0] );
	VENSURE( CountItem( &record, 0 ) == 1 && CountItem( &record, 1 ) == 1 && CountItem( &record, 3 ) == 1 );
	int32_t bucket = b3vSpatialHash_BucketOf( &hash, points[2] );
	VENSURE( 0 <= bucket && bucket < 16 );
	b3vSpatialHash_Destroy( &hash );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int FailEveryAllocation( int32_t entryCapacity, int32_t overflowCapacity, int32_t maxCellsPerItem,
								int32_t arrayCount )
{
	for ( int32_t failIndex = 0; failIndex < arrayCount; ++failIndex )
	{
		TrackingAllocator tracker = MakeTracker( failIndex );
		InstallTracker( &tracker );

		b3vSpatialHash hash;
		memset( &hash, 0xCD, sizeof( hash ) );
		VENSURE( b3vSpatialHash_Create( &hash, 1.0f, 64, entryCapacity, overflowCapacity, maxCellsPerItem ) == false );
		VENSURE( tracker.callCount == failIndex + 1 );
		VENSURE( tracker.liveCount == 0 && tracker.sizeMismatches == 0 );
		VENSURE( b3vGetByteCount() == 0 );
		VENSURE( IsZeroHash( &hash ) );
		b3vSpatialHash_Destroy( &hash );
		b3vSetAllocator( NULL );
	}

	TrackingAllocator tracker = MakeTracker( -1 );
	InstallTracker( &tracker );
	b3vSpatialHash hash;
	VENSURE( b3vSpatialHash_Create( &hash, 1.0f, 64, entryCapacity, overflowCapacity, maxCellsPerItem ) );
	VENSURE( tracker.callCount == arrayCount && tracker.liveCount == arrayCount );
	VENSURE( b3vGetByteCount() ==
			 b3vSpatialHash_ComputeMemory( 64, entryCapacity, overflowCapacity, maxCellsPerItem ) );
	b3vSpatialHash_Destroy( &hash );
	VENSURE( tracker.liveCount == 0 && tracker.sizeMismatches == 0 );
	VENSURE( b3vGetByteCount() == 0 );
	b3vSetAllocator( NULL );
	return 0;
}

static int SpatialHashAllocationFailureTest( void )
{
	VENSURE( FailEveryAllocation( 100, 8, 64, 4 ) == 0 );
	VENSURE( FailEveryAllocation( 100, 8, 512, 5 ) == 0 );
	VENSURE( FailEveryAllocation( 0, 0, 64, 2 ) == 0 );
	VENSURE( FailEveryAllocation( 0, 0, 512, 3 ) == 0 );

	// A scratch buffer too large to obtain is reported like any other failed array.
	TrackingAllocator tracker = MakeTracker( 4 );
	InstallTracker( &tracker );
	b3vSpatialHash hash;
	VENSURE( b3vSpatialHash_Create( &hash, 1.0f, 64, 100, 8, INT32_MAX ) == false );
	VENSURE( tracker.callCount == 5 && tracker.liveCount == 0 );
	VENSURE( b3vGetByteCount() == 0 );
	b3vSetAllocator( NULL );
	return 0;
}

static int SpatialHashInvalidArgumentTest( void )
{
	TrackingAllocator tracker = MakeTracker( -1 );
	InstallTracker( &tracker );

	float badSizes[5] = { 0.0f, -1.0f, FloatFromBits( 0x7FC00000u ), FloatFromBits( 0x7F800000u ),
						  FloatFromBits( 1u ) };
	b3vSpatialHash hash;
	VENSURE( b3vSpatialHash_Create( NULL, 1.0f, 64, 10, 1, 8 ) == false );
	for ( int32_t i = 0; i < B3V_ARRAY_COUNT( badSizes ); ++i )
	{
		memset( &hash, 0xCD, sizeof( hash ) );
		VENSURE( b3vSpatialHash_Create( &hash, badSizes[i], 64, 10, 1, 8 ) == false );
		VENSURE( IsZeroHash( &hash ) );
	}

	// Bucket count, entry capacity, overflow capacity, cells per item.
	int32_t badArguments[8][4] = {
		{ 0, 10, 1, 8 },  { -8, 10, 1, 8 },	 { 3, 10, 1, 8 },  { INT32_MIN, 10, 1, 8 },
		{ 64, -1, 1, 8 }, { 64, 10, -1, 8 }, { 64, 10, 1, 0 }, { 64, 10, 1, -1 },
	};
	for ( int32_t i = 0; i < 8; ++i )
	{
		const int32_t* a = badArguments[i];
		memset( &hash, 0xCD, sizeof( hash ) );
		VENSURE( b3vSpatialHash_Create( &hash, 1.0f, a[0], a[1], a[2], a[3] ) == false );
		VENSURE( IsZeroHash( &hash ) );
		VENSURE( b3vSpatialHash_ComputeMemory( a[0], a[1], a[2], a[3] ) == -1 );
	}

	VENSURE( tracker.callCount == 0 );
	VENSURE( b3vGetByteCount() == 0 );
	b3vSetAllocator( NULL );

	// The largest arguments are summed in 64 bits without wrapping.
	int64_t largest = b3vSpatialHash_ComputeMemory( 1 << 30, INT32_MAX, INT32_MAX, INT32_MAX );
	VENSURE( largest > 6 * (int64_t)INT32_MAX * 2 );
	return 0;
}

static int SpatialHashDestroyedTest( void )
{
	b3vSpatialHash hash;
	VENSURE( b3vSpatialHash_Create( &hash, 1.0f, 8, 8, 2, 8 ) );
	b3vSpatialHash_Destroy( &hash );
	b3vSpatialHash_Destroy( &hash );
	b3vSpatialHash_Destroy( NULL );
	VENSURE( IsZeroHash( &hash ) );

	b3AABB box = { { 0.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 1.0f } };
	b3Vec3 point = { 0.5f, 0.5f, 0.5f };
	int32_t buckets[4];
	b3vSpatialHash* targets[2] = { &hash, NULL };
	for ( int32_t i = 0; i < 2; ++i )
	{
		b3vSpatialHash_BuildBoxes( targets[i], &box, NULL, 1 );
		b3vSpatialHash_BuildPoints( targets[i], &point, (int32_t)sizeof( point ), 1 );
		VENSURE( b3vSpatialHash_BucketOf( targets[i], point ) == -1 );
		VENSURE( b3vSpatialHash_CollectBuckets( targets[i], box, buckets, 4 ) == 0 );
		VisitRecord record = QueryAt( targets[i], point );
		VENSURE( record.count == 0 );
	}

	VENSURE( IsZeroHash( &hash ) );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int SpatialHashLargeItemTest( void )
{
	int64_t base = b3vSpatialHash_ComputeMemory( 1024, 2048, 4, 64 );
	VENSURE( base == 4128 + 4096 + 8192 + 32 );
	VENSURE( b3vSpatialHash_ComputeMemory( 1024, 2048, 4, B3V_HASH_STACK_CELLS ) == base );
	VENSURE( b3vSpatialHash_ComputeMemory( 1024, 2048, 4, B3V_HASH_STACK_CELLS + 1 ) == base + 1056 );
	VENSURE( b3vSpatialHash_ComputeMemory( 1024, 2048, 4, 512 ) == base + 2048 );

	TrackingAllocator tracker = MakeTracker( -1 );
	InstallTracker( &tracker );

	b3vSpatialHash hash;
	VENSURE( b3vSpatialHash_Create( &hash, 1.0f, 1024, 2048, 4, 512 ) );
	VENSURE( hash.maxCellsPerItem == 512 && hash.scratchBuckets != NULL );
	VENSURE( b3vGetByteCount() == base + 2048 );

	// 300, 513 and 512 cells along x.
	b3AABB boxes[3] = {
		{ { 0.5f, 0.5f, 0.5f }, { 299.5f, 0.5f, 0.5f } },
		{ { 0.5f, 0.5f, 0.5f }, { 512.5f, 0.5f, 0.5f } },
		{ { 0.5f, 0.5f, 0.5f }, { 511.5f, 0.5f, 0.5f } },
	};

	int32_t allocationCalls = tracker.callCount;
	for ( int32_t build = 0; build < 2; ++build )
	{
		b3vSpatialHash_BuildBoxes( &hash, boxes, NULL, 3 );
		VENSURE( hash.overflowCount == 1 && hash.overflow[0] == 1 );
		VENSURE( hash.droppedCount == 0 );
		VENSURE( hash.entryCount > B3V_HASH_STACK_CELLS && hash.entryCount <= 300 + 512 );

		for ( int32_t x = 0; x < 300; ++x )
		{
			b3Vec3 point = { (float)x + 0.5f, 0.5f, 0.5f };
			VisitRecord record = QueryAt( &hash, point );
			VENSURE( CountItem( &record, 0 ) == 1 && CountItem( &record, 1 ) == 1 && CountItem( &record, 2 ) == 1 );
		}
	}

	// Builds never allocate.
	VENSURE( tracker.callCount == allocationCalls );
	b3vSpatialHash_Destroy( &hash );
	VENSURE( tracker.liveCount == 0 && tracker.sizeMismatches == 0 );
	VENSURE( b3vGetByteCount() == 0 );
	b3vSetAllocator( NULL );

	VENSURE( b3vSpatialHash_Create( &hash, 1.0f, 1024, 2048, 4, B3V_HASH_STACK_CELLS ) );
	VENSURE( hash.scratchBuckets == NULL );
	b3vSpatialHash_BuildBoxes( &hash, boxes, NULL, 1 );
	VENSURE( hash.overflowCount == 1 && hash.entryCount == 0 );
	b3vSpatialHash_Destroy( &hash );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int SpatialHashSaturationTest( void )
{
	b3AABB boxes[5];
	b3Vec3 points[8];
	for ( int32_t i = 0; i < 5; ++i )
	{
		float x = 10.0f * (float)i + 0.25f;
		boxes[i].lowerBound = (b3Vec3){ x, 0.25f, 0.25f };
		boxes[i].upperBound = (b3Vec3){ x + 0.5f, 0.75f, 0.75f };
	}
	for ( int32_t i = 0; i < 8; ++i )
	{
		points[i] = (b3Vec3){ 10.0f * (float)i, 0.0f, 0.0f };
	}

	b3vSpatialHash hash;
	VENSURE( b3vSpatialHash_Create( &hash, 1.0f, 8, 3, 1, 8 ) );
	for ( int32_t build = 0; build < 2; ++build )
	{
		b3vSpatialHash_BuildBoxes( &hash, boxes, NULL, 5 );
		VENSURE( hash.entryCount == 3 && hash.overflowCount == 1 && hash.overflow[0] == 3 );
		VENSURE( hash.droppedCount == 1 );
	}
	b3vSpatialHash_Destroy( &hash );

	VENSURE( b3vSpatialHash_Create( &hash, 1.0f, 8, 4, 2, 8 ) );
	b3vSpatialHash_BuildPoints( &hash, points, (int32_t)sizeof( b3Vec3 ), 8 );
	VENSURE( hash.entryCount == 4 && hash.overflowCount == 2 );
	VENSURE( hash.overflow[0] == 4 && hash.overflow[1] == 5 && hash.droppedCount == 2 );
	b3vSpatialHash_Destroy( &hash );

	VENSURE( b3vSpatialHash_Create( &hash, 1.0f, 8, 0, 0, 8 ) );
	VENSURE( hash.entries == NULL && hash.overflow == NULL );
	b3vSpatialHash_BuildBoxes( &hash, boxes, NULL, 5 );
	VENSURE( hash.entryCount == 0 && hash.overflowCount == 0 && hash.droppedCount == 5 );
	VisitRecord record = QueryAt( &hash, boxes[0].lowerBound );
	VENSURE( record.count == 0 );
	b3vSpatialHash_BuildPoints( &hash, points, (int32_t)sizeof( b3Vec3 ), 8 );
	VENSURE( hash.droppedCount == 8 );
	b3vSpatialHash_Destroy( &hash );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// Bits and sorting

static int BitSetTest( void )
{
	b3vBitSet set = b3vCreateBitSet( 131072 );
	VENSURE( set.bits != NULL && set.wordCount == 2048 );
	VENSURE( b3vGetByteCount() == 16384 );
	b3vSetBit( &set, 5 );
	b3vSetBit( &set, 131071 );
	VENSURE( b3vGetBit( &set, 5 ) && b3vGetBit( &set, 131071 ) && b3vGetBit( &set, 6 ) == false );
	b3vClearBit( &set, 5 );
	VENSURE( b3vGetBit( &set, 5 ) == false );
	b3vClearBitSet( &set );
	VENSURE( b3vGetBit( &set, 131071 ) == false );
	b3vDestroyBitSet( &set );
	b3vDestroyBitSet( &set );
	VENSURE( set.bits == NULL && set.wordCount == 0 );
	VENSURE( b3vGetByteCount() == 0 );

	set = b3vCreateBitSet( 65 );
	VENSURE( set.wordCount == 2 );
	b3vDestroyBitSet( &set );

	int32_t badCounts[3] = { 0, -5, INT32_MIN };
	for ( int32_t i = 0; i < 3; ++i )
	{
		b3vBitSet empty = b3vCreateBitSet( badCounts[i] );
		VENSURE( empty.bits == NULL && empty.wordCount == 0 );
		b3vClearBitSet( &empty );
		b3vDestroyBitSet( &empty );
	}
	b3vClearBitSet( NULL );
	b3vDestroyBitSet( NULL );
	VENSURE( b3vGetByteCount() == 0 );

	TrackingAllocator failing = MakeTracker( -1 );
	failing.failAll = true;
	InstallTracker( &failing );
	b3vBitSet failed = b3vCreateBitSet( 100 );
	VENSURE( failed.bits == NULL && failed.wordCount == 0 );
	failed = b3vCreateBitSet( INT32_MAX );
	VENSURE( failed.bits == NULL && failed.wordCount == 0 );
	VENSURE( failing.callCount == 2 );
	VENSURE( b3vGetByteCount() == 0 );
	b3vSetAllocator( NULL );
	return 0;
}

static int SortingTest( void )
{
	int32_t bucketOfItem[6] = { 2, 0, 2, 1, 0, 2 };
	int32_t bucketStart[4];
	int32_t bucketCursor[3];
	int32_t sorted[6];
	b3vCountingSort( bucketOfItem, 6, 3, bucketStart, bucketCursor, sorted );
	int32_t expected[6] = { 1, 4, 3, 0, 2, 5 };
	VENSURE( memcmp( sorted, expected, sizeof( sorted ) ) == 0 );
	VENSURE( bucketStart[0] == 0 && bucketStart[1] == 2 && bucketStart[2] == 3 && bucketStart[3] == 6 );

	b3vCountingSort( bucketOfItem, 0, 3, bucketStart, bucketCursor, sorted );
	VENSURE( bucketStart[0] == 0 && bucketStart[3] == 0 );

	int32_t values[5] = { 4, 1, 3, 1, -2 };
	b3vSortIndices( values, 5 );
	VENSURE( values[0] == -2 && values[1] == 1 && values[2] == 1 && values[3] == 3 && values[4] == 4 );
	b3vSortIndices( values, 0 );
	b3vSortIndices( values, 1 );
	VENSURE( values[0] == -2 );
	return 0;
}

// Math helpers

static int CheckClosestPoint( b3Vec3 p, float x, float y )
{
	b3Vec3 a = { 0.0f, 0.0f, 0.0f };
	b3Vec3 b = { 1.0f, 0.0f, 0.0f };
	b3Vec3 c = { 0.0f, 1.0f, 0.0f };
	b3Vec3 r = b3vClosestPointOnTriangle( p, a, b, c );
	VENSURE_SMALL( r.x - x, 1e-6f );
	VENSURE_SMALL( r.y - y, 1e-6f );
	VENSURE_SMALL( r.z, 1e-6f );
	return 0;
}

static int ClosestPointTest( void )
{
	// Face, the three vertex regions and the three edge regions.
	VENSURE( CheckClosestPoint( (b3Vec3){ 0.25f, 0.25f, 1.0f }, 0.25f, 0.25f ) == 0 );
	VENSURE( CheckClosestPoint( (b3Vec3){ -1.0f, -1.0f, 0.0f }, 0.0f, 0.0f ) == 0 );
	VENSURE( CheckClosestPoint( (b3Vec3){ 3.0f, -1.0f, 0.0f }, 1.0f, 0.0f ) == 0 );
	VENSURE( CheckClosestPoint( (b3Vec3){ -1.0f, 3.0f, 0.0f }, 0.0f, 1.0f ) == 0 );
	VENSURE( CheckClosestPoint( (b3Vec3){ 0.5f, -1.0f, 0.0f }, 0.5f, 0.0f ) == 0 );
	VENSURE( CheckClosestPoint( (b3Vec3){ -1.0f, 0.5f, 0.0f }, 0.0f, 0.5f ) == 0 );
	VENSURE( CheckClosestPoint( (b3Vec3){ 2.0f, 2.0f, 0.0f }, 0.5f, 0.5f ) == 0 );

	b3Vec3 a = { 0.0f, 0.0f, 0.0f };
	b3Vec3 r = b3vClosestPointOnTriangle( (b3Vec3){ 1.0f, 1.0f, 1.0f }, a, a, a );
	VENSURE( r.x == 0.0f && r.y == 0.0f && r.z == 0.0f );
	return 0;
}

static int BoxDistanceTest( void )
{
	b3Vec3 half = { 1.0f, 2.0f, 3.0f };
	b3Vec3 normal;
	float distance = b3vBoxSignedDistance( (b3Vec3){ 3.0f, 0.0f, 0.0f }, half, &normal );
	VENSURE_SMALL( distance - 2.0f, 1e-6f );
	VENSURE( normal.x == 1.0f && normal.y == 0.0f && normal.z == 0.0f );

	distance = b3vBoxSignedDistance( (b3Vec3){ 2.0f, 4.0f, 0.0f }, half, &normal );
	VENSURE_SMALL( distance - sqrtf( 5.0f ), 1e-6f );
	VENSURE_SMALL( b3Length( normal ) - 1.0f, 1e-6f );

	distance = b3vBoxSignedDistance( (b3Vec3){ 0.5f, 0.0f, 0.0f }, half, &normal );
	VENSURE_SMALL( distance + 0.5f, 1e-6f );
	VENSURE( normal.x == 1.0f );

	distance = b3vBoxSignedDistance( (b3Vec3){ 0.0f, -1.9f, 0.0f }, half, &normal );
	VENSURE_SMALL( distance + 0.1f, 1e-5f );
	VENSURE( normal.y == -1.0f );

	distance = b3vBoxSignedDistance( (b3Vec3){ 0.0f, 0.0f, 0.0f }, half, NULL );
	VENSURE_SMALL( distance + 1.0f, 1e-6f );
	return 0;
}

static int CheckRotation( b3Vec3 from, b3Vec3 to )
{
	b3Quat q = b3vQuatFromTo( from, to );
	b3Vec3 rotated = b3RotateVector( q, b3Normalize( from ) );
	b3Vec3 target = b3Normalize( to );
	VENSURE_SMALL( rotated.x - target.x, 1e-5f );
	VENSURE_SMALL( rotated.y - target.y, 1e-5f );
	VENSURE_SMALL( rotated.z - target.z, 1e-5f );
	return 0;
}

static int RotationTest( void )
{
	b3Vec3 x = { 1.0f, 0.0f, 0.0f };
	b3Vec3 y = { 0.0f, 1.0f, 0.0f };
	VENSURE( CheckRotation( x, y ) == 0 );
	VENSURE( CheckRotation( x, x ) == 0 );
	VENSURE( CheckRotation( x, (b3Vec3){ -1.0f, 0.0f, 0.0f } ) == 0 );
	VENSURE( CheckRotation( y, (b3Vec3){ 0.0f, -1.0f, 0.0f } ) == 0 );
	VENSURE( CheckRotation( (b3Vec3){ 3.0f, 1.0f, -2.0f }, (b3Vec3){ -1.0f, 5.0f, 0.5f } ) == 0 );

	b3Quat degenerate = b3vQuatFromTo( b3Vec3_zero, y );
	VENSURE( degenerate.s == 1.0f );

	b3Quat q = b3Quat_identity;
	b3Vec3 spin = { 0.0f, 0.0f, 1.0f };
	for ( int32_t i = 0; i < 100; ++i )
	{
		q = b3vIntegrateRotation( q, spin, 0.01f );
	}
	b3Vec3 rotated = b3RotateVector( q, x );
	VENSURE_SMALL( rotated.x - cosf( 1.0f ), 1e-3f );
	VENSURE_SMALL( rotated.y - sinf( 1.0f ), 1e-3f );
	VENSURE_SMALL( b3DotQuat( q, q ) - 1.0f, 1e-5f );
	return 0;
}

static int NoiseAndChecksumTest( void )
{
	float lowest = 2.0f;
	float highest = -2.0f;
	for ( int32_t i = 0; i < 20000; ++i )
	{
		b3Vec3 p = { 0.0371f * (float)i, 0.113f * (float)( i % 97 ), -0.07f * (float)i };
		float value = b3vValueNoise3( p, 7u );
		lowest = b3vMinFloat( lowest, value );
		highest = b3vMaxFloat( highest, value );
	}
	VENSURE( lowest >= -1.0f && highest <= 1.0f );
	VENSURE( highest - lowest > 1.0f );

	b3Vec3 p = { 1.2f, 0.7f, 0.1f };
	b3Vec3 near = { 1.2001f, 0.7f, 0.1f };
	VENSURE( b3vValueNoise3( p, 3u ) == b3vValueNoise3( p, 3u ) );
	VENSURE( b3vValueNoise3( p, 3u ) != b3vValueNoise3( p, 4u ) );
	VENSURE_SMALL( b3vValueNoise3( p, 3u ) - b3vValueNoise3( near, 3u ), 0.01f );

	// Out of range input stays bounded.
	b3Vec3 extreme = { FloatFromBits( 0x7FC00000u ), 1.0e30f, -1.0e30f };
	b3vValueNoise3( extreme, 3u );

	// Reference FNV-1a values.
	VENSURE( b3vChecksum( "a", 1 ) == 0xE40C292Cu );
	VENSURE( b3vChecksum( "foobar", 6 ) == 0xBF9CF968u );
	VENSURE( b3vChecksum( "", 0 ) == B3V_HASH_INIT );
	return 0;
}

// Test fixtures

static b3Vec3 TriangleNormal( b3vTriangle triangle )
{
	return b3Normalize( b3Cross( b3Sub( triangle.b, triangle.a ), b3Sub( triangle.c, triangle.a ) ) );
}

static b3vTriangleCursor MakeCursor( int32_t workBudget )
{
	b3vTriangleCursor cursor;
	memset( &cursor, 0, sizeof( cursor ) );
	cursor.workBudget = workBudget;
	return cursor;
}

static int PlaneProviderTest( void )
{
	b3AABB box = { { -2.0f, -2.0f, -2.0f }, { 2.0f, 2.0f, 2.0f } };
	b3vTriangle triangles[4];

	TestPlaneContext plane = TestMakePlaneContext( (b3Vec3){ 0.0f, 2.0f, 0.0f }, 0.5f );
	b3vTriangleCursor cursor = MakeCursor( 100 );
	int32_t count = TestPlaneProvider( box, &cursor, triangles, 4, &plane );
	VENSURE( count == 2 && cursor.done && cursor.workSpent == 3 && cursor.sourceRevision == 1u );
	for ( int32_t i = 0; i < count; ++i )
	{
		VENSURE_SMALL( TriangleNormal( triangles[i] ).y - 1.0f, 1e-5f );
		VENSURE_SMALL( triangles[i].a.y - 0.5f, 1e-5f );
	}
	VENSURE( fabsf( triangles[0].a.x ) > 2.0f );

	plane = TestMakePlaneContext( (b3Vec3){ 1.0f, 1.0f, 0.0f }, 0.0f );
	cursor = MakeCursor( 100 );
	count = TestPlaneProvider( box, &cursor, triangles, 4, &plane );
	VENSURE( count == 2 );
	VENSURE_SMALL( TriangleNormal( triangles[0] ).x - 0.70710678f, 1e-5f );
	VENSURE_SMALL( TriangleNormal( triangles[1] ).y - 0.70710678f, 1e-5f );

	plane = TestMakePlaneContext( (b3Vec3){ 0.0f, 1.0f, 0.0f }, 50.0f );
	cursor = MakeCursor( 100 );
	count = TestPlaneProvider( box, &cursor, triangles, 4, &plane );
	VENSURE( count == 0 && cursor.done && cursor.workSpent == 1 );
	return 0;
}

static int BoxProviderTest( void )
{
	b3AABB solid = { { 0.0f, 0.0f, 0.0f }, { 1.0f, 2.0f, 3.0f } };
	b3AABB all = { { -9.0f, -9.0f, -9.0f }, { 9.0f, 9.0f, 9.0f } };
	TestBoxContext box = TestMakeBoxContext( solid );
	b3vTriangle triangles[16];

	b3vTriangleCursor cursor = MakeCursor( 100 );
	int32_t count = TestBoxProvider( all, &cursor, triangles, 16, &box );
	VENSURE( count == 12 && cursor.done );

	b3Vec3 center = { 0.5f, 1.0f, 1.5f };
	float area = 0.0f;
	for ( int32_t i = 0; i < count; ++i )
	{
		b3vTriangle t = triangles[i];
		b3Vec3 centroid = b3MulSV( 1.0f / 3.0f, b3Add( b3Add( t.a, t.b ), t.c ) );
		VENSURE( b3Dot( TriangleNormal( t ), b3Sub( centroid, center ) ) > 0.0f );
		area += 0.5f * b3Length( b3Cross( b3Sub( t.b, t.a ), b3Sub( t.c, t.a ) ) );
	}
	VENSURE_SMALL( area - 22.0f, 1e-4f );

	// Capacity slices.
	TestResetProviderStats( &box.stats );
	cursor = MakeCursor( 100 );
	int32_t total = 0;
	int32_t calls = 0;
	while ( cursor.done == false && calls < 100 )
	{
		cursor.workBudget = 100;
		total += TestBoxProvider( all, &cursor, triangles, 5, &box );
		calls += 1;
	}
	VENSURE( total == 12 && calls == 3 );
	VENSURE( box.stats.callCount == 3 && box.stats.maxCapacity == 5 && box.stats.maxWritten == 5 );

	// Budget slices.
	TestResetProviderStats( &box.stats );
	cursor = MakeCursor( 4 );
	total = 0;
	calls = 0;
	while ( cursor.done == false && calls < 100 )
	{
		cursor.workBudget = 4;
		total += TestBoxProvider( all, &cursor, triangles, 16, &box );
		VENSURE( cursor.workSpent <= 4 );
		calls += 1;
	}
	VENSURE( total == 12 && calls == 4 && box.stats.maxWorkSpent == 4 );

	// Stalls leave the cursor untouched.
	TestResetProviderStats( &box.stats );
	cursor = MakeCursor( 1 );
	count = TestBoxProvider( all, &cursor, triangles, 16, &box );
	VENSURE( count == 0 && cursor.workSpent == 0 && cursor.done == false && cursor.sourceRevision == 0u );
	cursor.workBudget = 0;
	VENSURE( TestBoxProvider( all, &cursor, triangles, 16, &box ) == 0 );
	cursor.workBudget = 100;
	VENSURE( TestBoxProvider( all, &cursor, triangles, 0, &box ) == 0 );
	VENSURE( box.stats.stalledCalls == 3 );

	// A new revision restarts the set.
	cursor = MakeCursor( 3 );
	VENSURE( TestBoxProvider( all, &cursor, triangles, 16, &box ) == 2 );
	box.revision = 2u;
	cursor.workBudget = 100;
	count = TestBoxProvider( all, &cursor, triangles, 16, &box );
	VENSURE( count == 12 && cursor.done && cursor.sourceRevision == 2u && box.stats.restartCount == 1 );

	b3AABB away = { { 20.0f, 20.0f, 20.0f }, { 30.0f, 30.0f, 30.0f } };
	cursor = MakeCursor( 100 );
	VENSURE( TestBoxProvider( away, &cursor, triangles, 16, &box ) == 0 && cursor.done );
	return 0;
}

static int WallProviderTest( void )
{
	TestWallContext wall =
		TestMakeWallContext( (b3Vec3){ 0.0f, 5.0f, 0.0f }, (b3Vec3){ 2.0f, 0.0f, 0.0f }, 4.0f, 3.0f );
	b3AABB all = { { -9.0f, -9.0f, -9.0f }, { 9.0f, 9.0f, 9.0f } };
	b3vTriangle triangles[4];

	b3vTriangleCursor cursor = MakeCursor( 100 );
	int32_t count = TestWallProvider( all, &cursor, triangles, 4, &wall );
	VENSURE( count == 2 && cursor.done );
	for ( int32_t i = 0; i < count; ++i )
	{
		VENSURE_SMALL( TriangleNormal( triangles[i] ).x - 1.0f, 1e-5f );
		VENSURE_SMALL( triangles[i].a.x, 1e-5f );
	}
	VENSURE_SMALL( fabsf( triangles[0].a.z ) - 4.0f, 1e-5f );
	VENSURE_SMALL( fabsf( triangles[0].a.y - 5.0f ) - 3.0f, 1e-5f );

	b3AABB away = { { 20.0f, 20.0f, 20.0f }, { 30.0f, 30.0f, 30.0f } };
	cursor = MakeCursor( 100 );
	VENSURE( TestWallProvider( away, &cursor, triangles, 4, &wall ) == 0 && cursor.done );
	return 0;
}

static int ManyTriangleProviderTest( void )
{
	TestManyTriangleContext many = TestMakeManyTriangleContext( 10 );
	b3AABB region = { { 0.0f, 0.0f, 0.0f }, { 3.5f, 3.5f, 3.5f } };
	b3vTriangle triangles[16];

	b3vTriangleCursor cursor = MakeCursor( 100 );
	int32_t count = TestManyTriangleProvider( region, &cursor, triangles, 16, &many );
	VENSURE( count == 10 && cursor.done );
	for ( int32_t i = 0; i < count; ++i )
	{
		VENSURE_SMALL( TriangleNormal( triangles[i] ).y - 1.0f, 1e-5f );
		VENSURE( triangles[i].a.x >= 0.0f && triangles[i].c.x <= 3.5f && triangles[i].b.z <= 3.5f );
		for ( int32_t j = 0; j < i; ++j )
		{
			VENSURE( triangles[i].a.x != triangles[j].a.x || triangles[i].a.z != triangles[j].a.z );
		}
	}

	float baseY = triangles[0].a.y;
	many.offset.y = 0.25f;
	many.revision = 2u;
	cursor = MakeCursor( 100 );
	count = TestManyTriangleProvider( region, &cursor, triangles, 16, &many );
	VENSURE( count == 10 );
	VENSURE_SMALL( triangles[0].a.y - baseY - 0.25f, 1e-6f );

	many.triangleCount = 0;
	cursor = MakeCursor( 100 );
	VENSURE( TestManyTriangleProvider( region, &cursor, triangles, 16, &many ) == 0 && cursor.done );
	return 0;
}

typedef struct TaskRecord
{
	int32_t calls;
	int32_t starts[16];
	int32_t workers[16];
	int32_t visits[16];
} TaskRecord;

static void RecordTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	TaskRecord* record = (TaskRecord*)taskContext;
	if ( record->calls < B3V_ARRAY_COUNT( record->starts ) )
	{
		record->starts[record->calls] = startIndex;
		record->workers[record->calls] = workerIndex;
	}
	record->calls += 1;
	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		record->visits[i] += 1;
	}
}

static int TaskSystemTest( void )
{
	TaskRecord record;
	memset( &record, 0, sizeof( record ) );
	b3vTaskSystem serial = TestSerialTasks();
	VENSURE( serial.workerCount == 1 );
	b3vRunParallelFor( &serial, RecordTask, 10, 4, &record );
	VENSURE( record.calls == 1 && record.starts[0] == 0 && record.workers[0] == 0 );

	memset( &record, 0, sizeof( record ) );
	b3vTaskSystem shuffled = TestShuffledTasks( 3 );
	VENSURE( shuffled.workerCount == 3 );
	b3vRunParallelFor( &shuffled, RecordTask, 10, 4, &record );
	VENSURE( record.calls == 3 );
	VENSURE( record.starts[0] == 8 && record.starts[1] == 4 && record.starts[2] == 0 );
	VENSURE( record.workers[0] == 2 && record.workers[1] == 1 && record.workers[2] == 0 );
	for ( int32_t i = 0; i < 16; ++i )
	{
		VENSURE( record.visits[i] == ( i < 10 ? 1 : 0 ) );
	}

	memset( &record, 0, sizeof( record ) );
	b3vRunParallelFor( &shuffled, RecordTask, 5, 0, &record );
	VENSURE( record.calls == 5 && record.starts[0] == 4 );
	b3vRunParallelFor( &shuffled, RecordTask, 0, 4, &record );
	VENSURE( record.calls == 5 );
	return 0;
}

int TestVortexelInternal( void )
{
	VRUN_SUBTEST( AlignedSizeTest );
	VRUN_SUBTEST( AllocationTest );
	VRUN_SUBTEST( SpatialHashBuildTest );
	VRUN_SUBTEST( SpatialHashAllocationFailureTest );
	VRUN_SUBTEST( SpatialHashInvalidArgumentTest );
	VRUN_SUBTEST( SpatialHashDestroyedTest );
	VRUN_SUBTEST( SpatialHashLargeItemTest );
	VRUN_SUBTEST( SpatialHashSaturationTest );
	VRUN_SUBTEST( BitSetTest );
	VRUN_SUBTEST( SortingTest );
	VRUN_SUBTEST( ClosestPointTest );
	VRUN_SUBTEST( BoxDistanceTest );
	VRUN_SUBTEST( RotationTest );
	VRUN_SUBTEST( NoiseAndChecksumTest );
	VRUN_SUBTEST( PlaneProviderTest );
	VRUN_SUBTEST( BoxProviderTest );
	VRUN_SUBTEST( WallProviderTest );
	VRUN_SUBTEST( ManyTriangleProviderTest );
	VRUN_SUBTEST( TaskSystemTest );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// The shared test runner defines B3V_TEST_EXTERNAL_MAIN and calls TestVortexelInternal itself.
#ifndef B3V_TEST_EXTERNAL_MAIN
int main( void )
{
	VRUN_TEST( TestVortexelInternal );
	printf( "vortexel_test passed, byte count %lld\n", (long long)b3vGetByteCount() );
	return 0;
}
#endif
