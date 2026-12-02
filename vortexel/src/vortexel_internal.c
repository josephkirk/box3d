// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "vortexel_internal.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined( _WIN32 )
#include <malloc.h>
#endif

// Allocation

static b3vAllocator s_allocator;
static bool s_hasAllocator = false;
static int64_t s_byteCount = 0;
static b3vLogFcn* s_logFcn = NULL;

static void* DefaultAlloc( size_t size, int32_t alignment, void* context )
{
	B3V_UNUSED( context );
#if defined( _WIN32 )
	return _aligned_malloc( size, (size_t)alignment );
#else
	size_t mask = (size_t)alignment - 1u;
	return aligned_alloc( (size_t)alignment, ( size + mask ) & ~mask );
#endif
}

static void DefaultFree( void* memory, size_t size, void* context )
{
	B3V_UNUSED( size );
	B3V_UNUSED( context );
#if defined( _WIN32 )
	_aligned_free( memory );
#else
	free( memory );
#endif
}

void b3vSetAllocator( const b3vAllocator* allocator )
{
	// Memory must be released by the allocator that produced it.
	B3V_ASSERT( s_byteCount == 0 );

	if ( allocator == NULL )
	{
		s_hasAllocator = false;
		memset( &s_allocator, 0, sizeof( s_allocator ) );
		return;
	}

	B3V_ASSERT( allocator->allocFcn != NULL && allocator->freeFcn != NULL );
	s_allocator = *allocator;
	s_hasAllocator = true;
}

int64_t b3vGetByteCount( void )
{
	return s_byteCount;
}

int64_t b3vAlignedSize( int64_t size )
{
	if ( size < 0 || size > B3V_MAX_ALLOC_BYTES )
	{
		return -1;
	}
	return ( size + ( B3V_ALIGNMENT - 1 ) ) & ~(int64_t)( B3V_ALIGNMENT - 1 );
}

// A zero size request returns NULL without calling the hook; b3vFree accepts NULL.
void* b3vAlloc( size_t size )
{
	// Checked before the signed conversion so huge values cannot wrap.
	if ( size == 0u || size > (size_t)B3V_MAX_ALLOC_BYTES )
	{
		return NULL;
	}

	int64_t rounded = b3vAlignedSize( (int64_t)size );
	if ( rounded <= 0 || s_byteCount > INT64_MAX - rounded )
	{
		return NULL;
	}

	void* memory;
	if ( s_hasAllocator )
	{
		memory = s_allocator.allocFcn( (size_t)rounded, B3V_ALIGNMENT, s_allocator.context );
	}
	else
	{
		memory = DefaultAlloc( (size_t)rounded, B3V_ALIGNMENT, NULL );
	}

	if ( memory != NULL )
	{
		s_byteCount += rounded;
	}

	return memory;
}

void* b3vAllocZeroed( size_t size )
{
	void* memory = b3vAlloc( size );
	if ( memory != NULL )
	{
		int64_t rounded = b3vAlignedSize( (int64_t)size );
		if ( rounded > 0 )
		{
			memset( memory, 0, (size_t)rounded );
		}
	}
	return memory;
}

void b3vFree( void* memory, size_t size )
{
	if ( memory == NULL )
	{
		return;
	}

	// No allocation can have such a size, so the arguments are corrupt and nothing is released.
	if ( size == 0u || size > (size_t)B3V_MAX_ALLOC_BYTES )
	{
		B3V_ASSERT( false );
		return;
	}

	int64_t rounded = b3vAlignedSize( (int64_t)size );
	if ( rounded <= 0 )
	{
		B3V_ASSERT( false );
		return;
	}

	if ( s_hasAllocator )
	{
		s_allocator.freeFcn( memory, (size_t)rounded, s_allocator.context );
	}
	else
	{
		DefaultFree( memory, (size_t)rounded, NULL );
	}

	if ( s_byteCount >= rounded )
	{
		s_byteCount -= rounded;
	}
	else
	{
		B3V_ASSERT( false );
		s_byteCount = 0;
	}
}

// Logging

void b3vSetLogFcn( b3vLogFcn* logFcn )
{
	s_logFcn = logFcn;
}

void b3vLog( const char* format, ... )
{
	if ( s_logFcn == NULL )
	{
		return;
	}

	char buffer[512];
	va_list args;
	va_start( args, format );
	vsnprintf( buffer, sizeof( buffer ), format, args );
	va_end( args );
	buffer[sizeof( buffer ) - 1] = '\0';

	s_logFcn( buffer );
}

// Tasks

b3vTaskSystem b3vDefaultTaskSystem( void )
{
	b3vTaskSystem taskSystem = { NULL, NULL, NULL, NULL, 1 };
	return taskSystem;
}

void b3vRunParallelFor( const b3vTaskSystem* taskSystem, b3vTaskFcn* task, int32_t itemCount, int32_t minRange,
						void* taskContext )
{
	if ( itemCount <= 0 )
	{
		return;
	}

	if ( minRange < 1 )
	{
		minRange = 1;
	}

	if ( taskSystem != NULL && taskSystem->parallelFor != NULL )
	{
		taskSystem->parallelFor( task, itemCount, minRange, taskContext, taskSystem->schedulerContext );
	}
	else if ( taskSystem != NULL && taskSystem->enqueueTask != NULL )
	{
		void* handle = taskSystem->enqueueTask( task, itemCount, minRange, taskContext, taskSystem->schedulerContext );
		if ( handle != NULL )
		{
			B3V_ASSERT( taskSystem->finishTask != NULL );
			if ( taskSystem->finishTask != NULL )
			{
				taskSystem->finishTask( handle, taskSystem->schedulerContext );
			}
		}
	}
	else
	{
		task( 0, itemCount, 0, taskContext );
	}
}

// Version, hashing, defaults

b3Version b3vGetVersion( void )
{
	b3Version version = { B3V_VERSION_MAJOR, B3V_VERSION_MINOR, B3V_VERSION_REVISION };
	return version;
}

uint32_t b3vHashBytes( uint32_t hash, const void* data, int32_t byteCount )
{
	const uint8_t* bytes = (const uint8_t*)data;
	for ( int32_t i = 0; i < byteCount; ++i )
	{
		hash ^= bytes[i];
		hash *= 16777619u;
	}
	return hash;
}

uint32_t b3vChecksum( const void* data, int32_t byteCount )
{
	return b3vHashBytes( B3V_HASH_INIT, data, byteCount );
}

b3vDebugDraw b3vDefaultDebugDraw( void )
{
	b3vDebugDraw draw = { 0 };
	draw.cullCenter = b3Pos_zero;
	draw.cullRadius = 48.0f;
	draw.flags = 0u;
	draw.maxPrimitives = 20000;
	return draw;
}

b3vMemoryLimits b3vDefaultMemoryLimits( void )
{
	b3vMemoryLimits limits;
	limits.geometryBytes = 65 * B3V_MIB;
	limits.turbulenceBytes = 15 * B3V_MIB;
	limits.thermalBytes = 5 * B3V_MIB;
	limits.physicsBytes = 10 * B3V_MIB;
	limits.totalBytes = 100 * B3V_MIB;
	return limits;
}

// Bits

int32_t b3vPopCount64( uint64_t bits )
{
	bits = bits - ( ( bits >> 1 ) & 0x5555555555555555ull );
	bits = ( bits & 0x3333333333333333ull ) + ( ( bits >> 2 ) & 0x3333333333333333ull );
	bits = ( bits + ( bits >> 4 ) ) & 0x0F0F0F0F0F0F0F0Full;
	return (int32_t)( ( bits * 0x0101010101010101ull ) >> 56 );
}

b3vBitSet b3vCreateBitSet( int32_t bitCount )
{
	b3vBitSet set = { NULL, 0 };
	if ( bitCount <= 0 )
	{
		return set;
	}

	// Widened so that bit counts near INT32_MAX do not overflow while rounding up.
	int32_t wordCount = (int32_t)( ( (int64_t)bitCount + 63 ) >> 6 );
	set.bits = (uint64_t*)b3vAllocZeroed( (size_t)wordCount * sizeof( uint64_t ) );
	if ( set.bits != NULL )
	{
		set.wordCount = wordCount;
	}
	return set;
}

void b3vDestroyBitSet( b3vBitSet* set )
{
	if ( set == NULL || set->bits == NULL )
	{
		return;
	}

	b3vFree( set->bits, (size_t)set->wordCount * sizeof( uint64_t ) );
	set->bits = NULL;
	set->wordCount = 0;
}

void b3vClearBitSet( b3vBitSet* set )
{
	if ( set == NULL || set->bits == NULL )
	{
		return;
	}

	memset( set->bits, 0, (size_t)set->wordCount * sizeof( uint64_t ) );
}

// Sorting

void b3vCountingSort( const int32_t* bucketOfItem, int32_t itemCount, int32_t bucketCount, int32_t* bucketStart,
					  int32_t* bucketCursor, int32_t* sortedItems )
{
	memset( bucketStart, 0, (size_t)( bucketCount + 1 ) * sizeof( int32_t ) );

	for ( int32_t i = 0; i < itemCount; ++i )
	{
		int32_t bucket = bucketOfItem[i];
		B3V_ASSERT( 0 <= bucket && bucket < bucketCount );
		bucketStart[bucket + 1] += 1;
	}

	for ( int32_t b = 0; b < bucketCount; ++b )
	{
		bucketStart[b + 1] += bucketStart[b];
		bucketCursor[b] = bucketStart[b];
	}

	for ( int32_t i = 0; i < itemCount; ++i )
	{
		int32_t bucket = bucketOfItem[i];
		sortedItems[bucketCursor[bucket]] = i;
		bucketCursor[bucket] += 1;
	}
}

void b3vSortIndices( int32_t* values, int32_t count )
{
	for ( int32_t i = 1; i < count; ++i )
	{
		int32_t value = values[i];
		int32_t j = i - 1;
		while ( j >= 0 && values[j] > value )
		{
			values[j + 1] = values[j];
			--j;
		}
		values[j + 1] = value;
	}
}

// Spatial hash

// Floor to a cell coordinate. NaN and huge values clamp so the integer conversion is defined.
static int32_t CellCoordinate( float value, float inverseCellSize )
{
	float f = floorf( value * inverseCellSize );
	if ( !( f > -1.0e9f ) )
	{
		f = -1.0e9f;
	}
	if ( f > 1.0e9f )
	{
		f = 1.0e9f;
	}
	return (int32_t)f;
}

static int32_t CellBucket( const b3vSpatialHash* hash, int32_t cx, int32_t cy, int32_t cz )
{
	return (int32_t)( b3vHash3i( cx, cy, cz ) & (uint32_t)( hash->bucketCount - 1 ) );
}

static bool HasStorage( const b3vSpatialHash* hash )
{
	return hash != NULL && hash->bucketStart != NULL;
}

// Aligned byte size of count indices, or -1 when such an array cannot be requested.
static int64_t IndexArrayBytes( int64_t count )
{
	if ( count < 0 || count > (int64_t)( (size_t)B3V_MAX_ALLOC_BYTES / sizeof( int32_t ) ) )
	{
		return -1;
	}
	return b3vAlignedSize( count * (int64_t)sizeof( int32_t ) );
}

static int32_t ScratchCount( int32_t maxCellsPerItem )
{
	return maxCellsPerItem > B3V_HASH_STACK_CELLS ? maxCellsPerItem : 0;
}

int64_t b3vSpatialHash_ComputeMemory( int32_t bucketCount, int32_t entryCapacity, int32_t overflowCapacity,
									  int32_t maxCellsPerItem )
{
	if ( bucketCount <= 0 || ( bucketCount & ( bucketCount - 1 ) ) != 0 || entryCapacity < 0 || overflowCapacity < 0 ||
		 maxCellsPerItem < 1 )
	{
		return -1;
	}

	int64_t counts[] = { (int64_t)bucketCount + 1, bucketCount, entryCapacity, overflowCapacity,
						 ScratchCount( maxCellsPerItem ) };

	int64_t total = 0;
	for ( int32_t i = 0; i < B3V_ARRAY_COUNT( counts ); ++i )
	{
		int64_t bytes = IndexArrayBytes( counts[i] );
		if ( bytes < 0 || total > INT64_MAX - bytes )
		{
			return -1;
		}
		total += bytes;
	}

	return total;
}

// An empty array stays NULL and counts as success.
static bool AllocIndexArray( int32_t** array, int64_t count )
{
	if ( count == 0 )
	{
		*array = NULL;
		return true;
	}

	*array = (int32_t*)b3vAllocZeroed( (size_t)count * sizeof( int32_t ) );
	return *array != NULL;
}

bool b3vSpatialHash_Create( b3vSpatialHash* hash, float cellSize, int32_t bucketCount, int32_t entryCapacity,
							int32_t overflowCapacity, int32_t maxCellsPerItem )
{
	if ( hash == NULL )
	{
		return false;
	}

	memset( hash, 0, sizeof( *hash ) );

	// A denormal cell size has an infinite inverse, which is as unusable as a zero size.
	if ( !isfinite( cellSize ) || !( cellSize > 0.0f ) || !isfinite( 1.0f / cellSize ) ||
		 b3vSpatialHash_ComputeMemory( bucketCount, entryCapacity, overflowCapacity, maxCellsPerItem ) < 0 )
	{
		return false;
	}

	hash->cellSize = cellSize;
	hash->inverseCellSize = 1.0f / cellSize;
	hash->bucketCount = bucketCount;
	hash->entryCapacity = entryCapacity;
	hash->overflowCapacity = overflowCapacity;
	hash->maxCellsPerItem = maxCellsPerItem;

	// bucketStart comes first: b3vSpatialHash_Destroy treats a hash without it as empty.
	bool allocated = AllocIndexArray( &hash->bucketStart, (int64_t)bucketCount + 1 ) &&
					 AllocIndexArray( &hash->bucketCursor, bucketCount ) &&
					 AllocIndexArray( &hash->entries, entryCapacity ) &&
					 AllocIndexArray( &hash->overflow, overflowCapacity ) &&
					 AllocIndexArray( &hash->scratchBuckets, ScratchCount( maxCellsPerItem ) );

	if ( allocated == false )
	{
		b3vSpatialHash_Destroy( hash );
		return false;
	}

	return true;
}

void b3vSpatialHash_Destroy( b3vSpatialHash* hash )
{
	if ( hash == NULL )
	{
		return;
	}

	if ( HasStorage( hash ) )
	{
		b3vFree( hash->bucketStart, ( (size_t)hash->bucketCount + 1u ) * sizeof( int32_t ) );
		b3vFree( hash->bucketCursor, (size_t)hash->bucketCount * sizeof( int32_t ) );
		b3vFree( hash->entries, (size_t)hash->entryCapacity * sizeof( int32_t ) );
		b3vFree( hash->overflow, (size_t)hash->overflowCapacity * sizeof( int32_t ) );
		b3vFree( hash->scratchBuckets, (size_t)ScratchCount( hash->maxCellsPerItem ) * sizeof( int32_t ) );
	}

	memset( hash, 0, sizeof( *hash ) );
}

// Unique ascending buckets of the cells covered by box. Returns -1 when the box covers more than
// maxCells cells. Cells are enumerated z, y, x, then the bucket list is sorted and deduplicated.
static int32_t CollectItemBuckets( const b3vSpatialHash* hash, b3AABB box, int32_t maxCells, int32_t* buckets )
{
	float inv = hash->inverseCellSize;
	int32_t x0 = CellCoordinate( box.lowerBound.x, inv );
	int32_t y0 = CellCoordinate( box.lowerBound.y, inv );
	int32_t z0 = CellCoordinate( box.lowerBound.z, inv );
	int32_t x1 = CellCoordinate( box.upperBound.x, inv );
	int32_t y1 = CellCoordinate( box.upperBound.y, inv );
	int32_t z1 = CellCoordinate( box.upperBound.z, inv );

	if ( x1 < x0 || y1 < y0 || z1 < z0 )
	{
		return 0;
	}

	// Differences stay below 2.0e9 after clamping, so int64 holds each factor. Checked stepwise to avoid overflow.
	int64_t cells = (int64_t)x1 - (int64_t)x0 + 1;
	if ( cells > maxCells )
	{
		return -1;
	}
	cells *= (int64_t)y1 - (int64_t)y0 + 1;
	if ( cells > maxCells )
	{
		return -1;
	}
	cells *= (int64_t)z1 - (int64_t)z0 + 1;
	if ( cells > maxCells )
	{
		return -1;
	}

	int32_t count = 0;
	for ( int32_t cz = z0; cz <= z1; ++cz )
	{
		for ( int32_t cy = y0; cy <= y1; ++cy )
		{
			for ( int32_t cx = x0; cx <= x1; ++cx )
			{
				buckets[count++] = CellBucket( hash, cx, cy, cz );
			}
		}
	}

	b3vSortIndices( buckets, count );

	int32_t unique = 0;
	for ( int32_t i = 0; i < count; ++i )
	{
		if ( unique == 0 || buckets[unique - 1] != buckets[i] )
		{
			buckets[unique++] = buckets[i];
		}
	}

	return unique;
}

void b3vSpatialHash_BuildBoxes( b3vSpatialHash* hash, const b3AABB* boxes, const uint8_t* active, int32_t itemCount )
{
	if ( HasStorage( hash ) == false )
	{
		return;
	}

	int32_t stackBuckets[B3V_HASH_STACK_CELLS];
	int32_t* buckets = hash->scratchBuckets != NULL ? hash->scratchBuckets : stackBuckets;

	memset( hash->bucketStart, 0, (size_t)( hash->bucketCount + 1 ) * sizeof( int32_t ) );
	hash->entryCount = 0;
	hash->overflowCount = 0;
	hash->droppedCount = 0;

	// Pass 1: count entries per bucket and collect overflow items.
	int32_t entryCount = 0;
	for ( int32_t i = 0; i < itemCount; ++i )
	{
		if ( active != NULL && active[i] == 0 )
		{
			continue;
		}

		int32_t count = CollectItemBuckets( hash, boxes[i], hash->maxCellsPerItem, buckets );
		if ( count < 0 || count > hash->entryCapacity - entryCount )
		{
			if ( hash->overflowCount < hash->overflowCapacity )
			{
				hash->overflow[hash->overflowCount++] = i;
			}
			else
			{
				hash->droppedCount += 1;
			}
			continue;
		}

		for ( int32_t k = 0; k < count; ++k )
		{
			hash->bucketStart[buckets[k] + 1] += 1;
		}
		entryCount += count;
	}

	for ( int32_t b = 0; b < hash->bucketCount; ++b )
	{
		hash->bucketStart[b + 1] += hash->bucketStart[b];
		hash->bucketCursor[b] = hash->bucketStart[b];
	}

	// Pass 2: the same placement decisions, now writing entries in ascending item order.
	int32_t written = 0;
	for ( int32_t i = 0; i < itemCount; ++i )
	{
		if ( active != NULL && active[i] == 0 )
		{
			continue;
		}

		int32_t count = CollectItemBuckets( hash, boxes[i], hash->maxCellsPerItem, buckets );
		if ( count < 0 || count > hash->entryCapacity - written )
		{
			continue;
		}

		for ( int32_t k = 0; k < count; ++k )
		{
			hash->entries[hash->bucketCursor[buckets[k]]++] = i;
		}
		written += count;
	}

	B3V_ASSERT( written == entryCount );
	hash->entryCount = entryCount;
}

static b3Vec3 ReadPoint( const void* firstPoint, int32_t strideBytes, int32_t index )
{
	b3Vec3 point;
	memcpy( &point, (const uint8_t*)firstPoint + (size_t)index * (size_t)strideBytes, sizeof( point ) );
	return point;
}

void b3vSpatialHash_BuildPoints( b3vSpatialHash* hash, const void* firstPoint, int32_t strideBytes, int32_t itemCount )
{
	if ( HasStorage( hash ) == false )
	{
		return;
	}

	B3V_ASSERT( strideBytes >= (int32_t)sizeof( b3Vec3 ) );

	memset( hash->bucketStart, 0, (size_t)( hash->bucketCount + 1 ) * sizeof( int32_t ) );
	hash->entryCount = 0;
	hash->overflowCount = 0;
	hash->droppedCount = 0;

	// Items past the entry capacity are always evaluated through the overflow list.
	int32_t hashed = b3vMinInt( itemCount, hash->entryCapacity );
	for ( int32_t i = hashed; i < itemCount; ++i )
	{
		if ( hash->overflowCount < hash->overflowCapacity )
		{
			hash->overflow[hash->overflowCount++] = i;
		}
		else
		{
			hash->droppedCount += 1;
		}
	}

	for ( int32_t i = 0; i < hashed; ++i )
	{
		int32_t bucket = b3vSpatialHash_BucketOf( hash, ReadPoint( firstPoint, strideBytes, i ) );
		hash->bucketStart[bucket + 1] += 1;
	}

	for ( int32_t b = 0; b < hash->bucketCount; ++b )
	{
		hash->bucketStart[b + 1] += hash->bucketStart[b];
		hash->bucketCursor[b] = hash->bucketStart[b];
	}

	for ( int32_t i = 0; i < hashed; ++i )
	{
		int32_t bucket = b3vSpatialHash_BucketOf( hash, ReadPoint( firstPoint, strideBytes, i ) );
		hash->entries[hash->bucketCursor[bucket]++] = i;
	}

	hash->entryCount = hashed;
}

int32_t b3vSpatialHash_BucketOf( const b3vSpatialHash* hash, b3Vec3 point )
{
	if ( HasStorage( hash ) == false )
	{
		return -1;
	}

	float inv = hash->inverseCellSize;
	return CellBucket( hash, CellCoordinate( point.x, inv ), CellCoordinate( point.y, inv ),
					   CellCoordinate( point.z, inv ) );
}

int32_t b3vSpatialHash_CollectBuckets( const b3vSpatialHash* hash, b3AABB box, int32_t* buckets, int32_t capacity )
{
	if ( HasStorage( hash ) == false || buckets == NULL || capacity <= 0 )
	{
		return 0;
	}

	float inv = hash->inverseCellSize;
	int32_t x0 = CellCoordinate( box.lowerBound.x, inv );
	int32_t y0 = CellCoordinate( box.lowerBound.y, inv );
	int32_t z0 = CellCoordinate( box.lowerBound.z, inv );
	int32_t x1 = CellCoordinate( box.upperBound.x, inv );
	int32_t y1 = CellCoordinate( box.upperBound.y, inv );
	int32_t z1 = CellCoordinate( box.upperBound.z, inv );

	// No more unique buckets exist than the hash holds, which also bounds the enumeration of huge boxes.
	int32_t limit = b3vMinInt( capacity, hash->bucketCount );
	int32_t count = 0;

	for ( int32_t cz = z0; cz <= z1 && count < limit; ++cz )
	{
		for ( int32_t cy = y0; cy <= y1 && count < limit; ++cy )
		{
			for ( int32_t cx = x0; cx <= x1 && count < limit; ++cx )
			{
				int32_t bucket = CellBucket( hash, cx, cy, cz );

				// Sorted insertion, skipping duplicates.
				int32_t j = count;
				while ( j > 0 && buckets[j - 1] > bucket )
				{
					--j;
				}

				if ( j > 0 && buckets[j - 1] == bucket )
				{
					continue;
				}

				for ( int32_t k = count; k > j; --k )
				{
					buckets[k] = buckets[k - 1];
				}
				buckets[j] = bucket;
				count += 1;
			}
		}
	}

	return count;
}

void b3vSpatialHash_QueryPoint( const b3vSpatialHash* hash, b3Vec3 point, b3vSpatialHashVisitFcn* fcn, void* context )
{
	if ( HasStorage( hash ) == false || fcn == NULL )
	{
		return;
	}

	int32_t bucket = b3vSpatialHash_BucketOf( hash, point );
	for ( int32_t e = hash->bucketStart[bucket]; e < hash->bucketStart[bucket + 1]; ++e )
	{
		if ( fcn( hash->entries[e], context ) == false )
		{
			return;
		}
	}

	for ( int32_t o = 0; o < hash->overflowCount; ++o )
	{
		if ( fcn( hash->overflow[o], context ) == false )
		{
			return;
		}
	}
}

// Geometry helpers

b3Vec3 b3vClosestPointOnTriangle( b3Vec3 p, b3Vec3 a, b3Vec3 b, b3Vec3 c )
{
	b3Vec3 ab = b3Sub( b, a );
	b3Vec3 ac = b3Sub( c, a );

	b3Vec3 ap = b3Sub( p, a );
	float d1 = b3Dot( ab, ap );
	float d2 = b3Dot( ac, ap );
	if ( d1 <= 0.0f && d2 <= 0.0f )
	{
		return a;
	}

	b3Vec3 bp = b3Sub( p, b );
	float d3 = b3Dot( ab, bp );
	float d4 = b3Dot( ac, bp );
	if ( d3 >= 0.0f && d4 <= d3 )
	{
		return b;
	}

	float vc = d1 * d4 - d3 * d2;
	if ( vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f )
	{
		float v = d1 / ( d1 - d3 );
		return b3MulAdd( a, v, ab );
	}

	b3Vec3 cp = b3Sub( p, c );
	float d5 = b3Dot( ab, cp );
	float d6 = b3Dot( ac, cp );
	if ( d6 >= 0.0f && d5 <= d6 )
	{
		return c;
	}

	float vb = d5 * d2 - d1 * d6;
	if ( vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f )
	{
		float w = d2 / ( d2 - d6 );
		return b3MulAdd( a, w, ac );
	}

	float va = d3 * d6 - d5 * d4;
	if ( va <= 0.0f && ( d4 - d3 ) >= 0.0f && ( d5 - d6 ) >= 0.0f )
	{
		float w = ( d4 - d3 ) / ( ( d4 - d3 ) + ( d5 - d6 ) );
		return b3MulAdd( b, w, b3Sub( c, b ) );
	}

	// Interior. A degenerate triangle has no area to project onto, so fall back to vertex a.
	float sum = va + vb + vc;
	if ( sum == 0.0f )
	{
		return a;
	}

	float denom = 1.0f / sum;
	float v = vb * denom;
	float w = vc * denom;
	return b3MulAdd( b3MulAdd( a, v, ab ), w, ac );
}

float b3vBoxSignedDistance( b3Vec3 localPoint, b3Vec3 halfExtents, b3Vec3* localNormal )
{
	b3Vec3 q = { fabsf( localPoint.x ) - halfExtents.x, fabsf( localPoint.y ) - halfExtents.y,
				 fabsf( localPoint.z ) - halfExtents.z };

	// Zero maps to the positive side so the result never depends on the sign of zero.
	b3Vec3 s = { localPoint.x < 0.0f ? -1.0f : 1.0f, localPoint.y < 0.0f ? -1.0f : 1.0f,
				 localPoint.z < 0.0f ? -1.0f : 1.0f };

	b3Vec3 outside = { b3vMaxFloat( q.x, 0.0f ), b3vMaxFloat( q.y, 0.0f ), b3vMaxFloat( q.z, 0.0f ) };
	float outsideLength = b3Length( outside );

	if ( outsideLength > 0.0f )
	{
		if ( localNormal != NULL )
		{
			float inv = 1.0f / outsideLength;
			b3Vec3 n = { s.x * outside.x * inv, s.y * outside.y * inv, s.z * outside.z * inv };
			*localNormal = n;
		}
		return outsideLength;
	}

	// Inside or on the surface: the axis of least penetration gives the normal, ties favor x then y then z.
	b3Vec3 n = b3Vec3_zero;
	float distance = q.x;
	n.x = s.x;
	if ( q.y > distance )
	{
		distance = q.y;
		n = b3Vec3_zero;
		n.y = s.y;
	}
	if ( q.z > distance )
	{
		distance = q.z;
		n = b3Vec3_zero;
		n.z = s.z;
	}

	if ( localNormal != NULL )
	{
		*localNormal = n;
	}
	return distance;
}

b3Quat b3vQuatFromTo( b3Vec3 from, b3Vec3 to )
{
	b3Vec3 f = b3Normalize( from );
	b3Vec3 t = b3Normalize( to );
	if ( b3LengthSquared( f ) == 0.0f || b3LengthSquared( t ) == 0.0f )
	{
		return b3Quat_identity;
	}

	float d = b3Dot( f, t );
	if ( d < -0.999999f )
	{
		// Opposite vectors: rotate half a turn about any axis perpendicular to from.
		b3Vec3 axis = fabsf( f.x ) < 0.9f ? b3Cross( f, b3Vec3_axisX ) : b3Cross( f, b3Vec3_axisY );
		axis = b3Normalize( axis );
		b3Quat q = { axis, 0.0f };
		return q;
	}

	b3Vec3 axis = b3Cross( f, t );
	b3Quat q = { axis, 1.0f + d };
	return b3NormalizeQuat( q );
}

// First order integration followed by normalization. It avoids sinf and cosf, whose results differ
// between math libraries, so rotations stay bit-identical across compilers.
b3Quat b3vIntegrateRotation( b3Quat q, b3Vec3 angularVelocity, float timeStep )
{
	float h = 0.5f * timeStep;
	b3Quat w = { { h * angularVelocity.x, h * angularVelocity.y, h * angularVelocity.z }, 0.0f };
	b3Quat dq = b3MulQuat( w, q );
	b3Quat result = { { q.v.x + dq.v.x, q.v.y + dq.v.y, q.v.z + dq.v.z }, q.s + dq.s };
	return b3NormalizeQuat( result );
}

// Noise

static int32_t NoiseFloor( float value, float* fraction )
{
	float f = floorf( value );
	if ( !( f > -1.0e9f ) )
	{
		f = -1.0e9f;
	}
	if ( f > 1.0e9f )
	{
		f = 1.0e9f;
	}
	*fraction = value - f;
	return (int32_t)f;
}

static float NoiseLattice( int32_t ix, int32_t iy, int32_t iz, uint32_t seed )
{
	uint32_t h = b3vHashU32( b3vHash3i( ix, iy, iz ) ^ seed );
	return (float)( h & 0xFFFFFFu ) / 8388607.5f - 1.0f;
}

static float NoiseFade( float t )
{
	return t * t * ( 3.0f - 2.0f * t );
}

float b3vValueNoise3( b3Vec3 p, uint32_t seed )
{
	float tx, ty, tz;
	int32_t ix = NoiseFloor( p.x, &tx );
	int32_t iy = NoiseFloor( p.y, &ty );
	int32_t iz = NoiseFloor( p.z, &tz );

	float fx = NoiseFade( tx );
	float fy = NoiseFade( ty );
	float fz = NoiseFade( tz );

	// Corner k = cx + 2 cy + 4 cz.
	float v[8];
	for ( int32_t k = 0; k < 8; ++k )
	{
		v[k] = NoiseLattice( ix + ( k & 1 ), iy + ( ( k >> 1 ) & 1 ), iz + ( ( k >> 2 ) & 1 ), seed );
	}

	float x00 = b3vLerpFloat( v[0], v[1], fx );
	float x10 = b3vLerpFloat( v[2], v[3], fx );
	float x01 = b3vLerpFloat( v[4], v[5], fx );
	float x11 = b3vLerpFloat( v[6], v[7], fx );
	float y0 = b3vLerpFloat( x00, x10, fy );
	float y1 = b3vLerpFloat( x01, x11, fy );
	return b3vLerpFloat( y0, y1, fz );
}
