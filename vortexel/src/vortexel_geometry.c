// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "vortexel_internal.h"

#include "box3d_vortexel/vortexel_geometry.h"

#include <float.h>
#include <string.h>

#define B3V_SCRATCH_FLOATS ( 2 * B3V_BLOCK_INTERIOR_COUNT )

typedef struct b3vBlockGrid
{
	int32_t* blockIndex;
	uint16_t* occupancy;
	uint8_t* sdfPool;
	uint64_t* occlusionPool;
	b3vBlockMeta* meta;
	int32_t* freeList;
	int32_t* haloWorklist;
	b3vBitSet haloDirty;
	int32_t freeCount;
	int32_t blockCapacity;
	int32_t slotCount;
	int32_t blockCount[3];
	int32_t windowMin[3];
	float voxelSize;
} b3vBlockGrid;

typedef struct b3vRasterFrame
{
	const b3vFrameRegion* regions;
	const b3vPackedTriRef* rootRefs;
	const b3vTriangle* staging;
	float* regionScratch;
	float* activeScratch;
	uint64_t* regionOcclusion;
	uint64_t* activeOcclusion;
	int32_t regionCount;
	int32_t sampleThreshold;
	int32_t maxDepth;
	int64_t samples;
	int32_t leaves;
} b3vRasterFrame;

int32_t b3vBlockGrid_Slot( const b3vBlockGrid* grid, int32_t blockX, int32_t blockY, int32_t blockZ );
void b3vBlockGrid_SlotBlock( const b3vBlockGrid* grid, int32_t slot, int32_t block[3] );
void b3vBlockGrid_Release( b3vBlockGrid* grid, int32_t slot );
void b3vBlockGrid_MarkHaloDependents( b3vBlockGrid* grid, int32_t blockX, int32_t blockY, int32_t blockZ );
void b3vBlockGrid_Rasterize( const b3vBlockGrid* grid, b3vRasterFrame* frame, const b3vTaskSystem* taskSystem );
int32_t b3vBlockGrid_Commit( b3vBlockGrid* grid, const b3vRasterFrame* frame );
void b3vBlockGrid_UpdateHalos( b3vBlockGrid* grid, const b3vTaskSystem* taskSystem );

// Keeps slot indices and per slot byte counts far from integer limits.
#define MAX_SLOTS ( 1 << 28 )
// Lattice coordinates beyond this magnitude are treated as outside every window.
#define MAX_GRID_COORDINATE 1.0e9f
// Colliders that cover more hash cells than this go to the overflow list.
#define COLLIDER_MAX_CELLS 64
#define COLLIDER_QUERY_BUCKETS 64
// Absolute margin of the provider query box in meters.
#define QUERY_EPSILON 1e-4f

struct b3vGeometry
{
	b3vGeometryDef def;
	b3vBlockGrid grid;
	int64_t byteCount;

	// Ring buffer of queued slots. Each slot is queued at most once.
	int32_t* queue;
	b3vBitSet enqueued;
	int32_t queueHead;
	int32_t queueCount;
	int32_t focusBlock[3];
	bool started;

	b3vTriangle* staging;
	b3vPackedTriRef* rootRefs;
	b3vFrameRegion* frameRegions;
	float* regionScratch;
	float* activeScratch;
	uint64_t* regionOcclusion;
	uint64_t* activeOcclusion;
	b3vActiveRegion active;

	b3vDynamicCollider* colliders;
	b3AABB* colliderBounds;
	b3vSpatialHash colliderHash;
	int32_t colliderCount;
	uint64_t staticRevision;

	b3vGeometryStats stats;
};

B3V_STATIC_ASSERT( sizeof( struct b3vGeometry ) < 4096, "the module object stays below 4 KiB" );

// Definition and memory

b3vGeometryDef b3vDefaultGeometryDef( void )
{
	b3vGeometryDef def;
	memset( &def, 0, sizeof( def ) );
	def.anchor = b3Pos_zero;
	def.voxelSize = 0.5f;
	def.voxelCountX = 448;
	def.voxelCountY = 224;
	def.voxelCountZ = 448;
	def.blockCapacity = 32768;
	def.triangleStagingCapacity = 16384;
	def.maxRegionsPerFrame = 1000;
	def.maxTrianglesPerFrame = 4000;
	def.maxTrianglesPerRegion = 65536;
	def.maxGatherWorkPerFrame = 65536;
	def.subdivSampleThreshold = 48;
	def.maxSubdivDepth = 6;
	def.occlusionBias = 0.25f;
	def.recenterBlocks = 2;
	def.colliderCapacity = 1024;
	def.colliderBucketCount = 4096;
	def.colliderEntryCapacity = 8192;
	def.colliderOverflowCapacity = 256;
	def.colliderCellSize = 4.0f;
	def.colliderQueryMargin = 1.0f;
	def.autoBuild = true;
	def.triangleProvider = NULL;
	def.triangleProviderContext = NULL;
	def.taskSystem = b3vDefaultTaskSystem();
	def.internalValue = B3V_SECRET_COOKIE;
	return def;
}

static int64_t SlotCountOf( const b3vGeometryDef* def )
{
	int64_t layer = (int64_t)( def->voxelCountX / B3V_BLOCK_INTERIOR ) * ( def->voxelCountY / B3V_BLOCK_INTERIOR );
	// The layer is checked first so that the product cannot overflow.
	return layer > MAX_SLOTS ? layer : layer * ( def->voxelCountZ / B3V_BLOCK_INTERIOR );
}

static bool IsValidWindowCount( int32_t count )
{
	return count > 0 && count % B3V_BLOCK_INTERIOR == 0;
}

static bool IsValidDef( const b3vGeometryDef* def )
{
	if ( def == NULL || def->internalValue != B3V_SECRET_COOKIE )
	{
		return false;
	}
	if ( !( def->voxelSize > 0.0f ) || !isfinite( def->voxelSize ) || !isfinite( 1.0f / def->voxelSize ) )
	{
		return false;
	}
	if ( IsValidWindowCount( def->voxelCountX ) == false || IsValidWindowCount( def->voxelCountY ) == false ||
		 IsValidWindowCount( def->voxelCountZ ) == false )
	{
		return false;
	}

	int64_t slots = SlotCountOf( def );
	if ( slots > MAX_SLOTS || def->blockCapacity < 1 || def->blockCapacity > slots )
	{
		return false;
	}
	if ( def->maxRegionsPerFrame < 1 || def->maxTrianglesPerFrame < 1 || def->maxTrianglesPerRegion < 1 ||
		 def->maxGatherWorkPerFrame < 1 || def->triangleStagingCapacity < def->maxTrianglesPerFrame )
	{
		return false;
	}
	if ( def->maxSubdivDepth < 0 || def->maxSubdivDepth > B3V_MAX_SUBDIV_DEPTH || def->subdivSampleThreshold < 0 ||
		 !isfinite( def->occlusionBias ) || def->recenterBlocks < 0 )
	{
		return false;
	}
	if ( def->colliderCapacity < 0 || !( def->colliderCellSize > 0.0f ) || !isfinite( def->colliderCellSize ) ||
		 !isfinite( 1.0f / def->colliderCellSize ) || !( def->colliderQueryMargin >= 0.0f ) ||
		 !isfinite( def->colliderQueryMargin ) )
	{
		return false;
	}
	if ( b3vSpatialHash_ComputeMemory( def->colliderBucketCount, def->colliderEntryCapacity, def->colliderOverflowCapacity,
									   COLLIDER_MAX_CELLS ) < 0 )
	{
		return false;
	}
	return def->taskSystem.workerCount >= 1 && def->taskSystem.workerCount <= B3V_MAX_WORKERS;
}

// Requested byte size of every array of a geometry.
typedef enum GeometryArray
{
	arrayBlockIndex,
	arrayOccupancy,
	arrayQueue,
	arrayEnqueuedBits,
	arrayHaloBits,
	arrayHaloWorklist,
	arraySdfPool,
	arrayOcclusionPool,
	arrayBlockMeta,
	arrayFreeList,
	arrayStaging,
	arrayRootRefs,
	arrayFrameRegions,
	arrayRegionScratch,
	arrayActiveScratch,
	arrayRegionOcclusion,
	arrayActiveOcclusion,
	arrayColliders,
	arrayColliderBounds,
	arrayCount
} GeometryArray;

static void ComputeArraySizes( const b3vGeometryDef* def, int64_t sizes[arrayCount] )
{
	int64_t slots = SlotCountOf( def );
	int64_t blocks = def->blockCapacity;
	int64_t triangles = def->triangleStagingCapacity;
	int64_t regions = def->maxRegionsPerFrame;
	int64_t colliders = def->colliderCapacity;
	int64_t bitBytes = ( ( slots + 63 ) / 64 ) * (int64_t)sizeof( uint64_t );
	int64_t scratchBytes = B3V_SCRATCH_FLOATS * (int64_t)sizeof( float );

	sizes[arrayBlockIndex] = slots * (int64_t)sizeof( int32_t );
	sizes[arrayOccupancy] = slots * (int64_t)sizeof( uint16_t );
	sizes[arrayQueue] = slots * (int64_t)sizeof( int32_t );
	sizes[arrayEnqueuedBits] = bitBytes;
	sizes[arrayHaloBits] = bitBytes;
	sizes[arrayHaloWorklist] = slots * (int64_t)sizeof( int32_t );
	sizes[arraySdfPool] = blocks * B3V_BLOCK_SAMPLE_COUNT;
	sizes[arrayOcclusionPool] = blocks * B3V_BLOCK_OCCLUSION_WORDS * (int64_t)sizeof( uint64_t );
	sizes[arrayBlockMeta] = blocks * (int64_t)sizeof( b3vBlockMeta );
	sizes[arrayFreeList] = blocks * (int64_t)sizeof( int32_t );
	sizes[arrayStaging] = triangles * (int64_t)sizeof( b3vTriangle );
	sizes[arrayRootRefs] = triangles * (int64_t)sizeof( b3vPackedTriRef );
	sizes[arrayFrameRegions] = regions * (int64_t)sizeof( b3vFrameRegion );
	sizes[arrayRegionScratch] = regions * scratchBytes;
	sizes[arrayActiveScratch] = scratchBytes;
	sizes[arrayRegionOcclusion] = regions * B3V_BLOCK_OCCLUSION_WORDS * (int64_t)sizeof( uint64_t );
	sizes[arrayActiveOcclusion] = B3V_BLOCK_OCCLUSION_WORDS * (int64_t)sizeof( uint64_t );
	sizes[arrayColliders] = colliders * (int64_t)sizeof( b3vDynamicCollider );
	sizes[arrayColliderBounds] = colliders * (int64_t)sizeof( b3AABB );
}

int64_t b3vComputeGeometryMemory( const b3vGeometryDef* def )
{
	if ( IsValidDef( def ) == false )
	{
		return -1;
	}

	int64_t sizes[arrayCount];
	ComputeArraySizes( def, sizes );

	int64_t total = b3vAlignedSize( (int64_t)sizeof( b3vGeometry ) ) +
					b3vSpatialHash_ComputeMemory( def->colliderBucketCount, def->colliderEntryCapacity,
												  def->colliderOverflowCapacity, COLLIDER_MAX_CELLS );
	for ( int32_t i = 0; i < arrayCount; ++i )
	{
		int64_t bytes = b3vAlignedSize( sizes[i] );
		if ( bytes < 0 || (uint64_t)sizes[i] > (uint64_t)SIZE_MAX || total > INT64_MAX - bytes )
		{
			return -1;
		}
		total += bytes;
	}
	return total;
}

// Lifetime

// Skipped once an earlier allocation failed. A zero size array stays NULL.
static void* AllocArray( int64_t bytes, bool* ok )
{
	if ( *ok == false || bytes == 0 )
	{
		return NULL;
	}
	void* memory = b3vAllocZeroed( (size_t)bytes );
	*ok = memory != NULL;
	return memory;
}

static b3vBitSet AllocBits( int32_t bitCount, bool* ok )
{
	b3vBitSet set = { NULL, 0 };
	if ( *ok )
	{
		set = b3vCreateBitSet( bitCount );
		*ok = set.bits != NULL;
	}
	return set;
}

// Frees every block. Pool index 0 is handed out first.
static void ResetBlocks( b3vBlockGrid* grid )
{
	for ( int32_t s = 0; s < grid->slotCount; ++s )
	{
		grid->blockIndex[s] = B3V_NULL_BLOCK;
		grid->occupancy[s] = 0u;
	}
	for ( int32_t k = 0; k < grid->blockCapacity; ++k )
	{
		grid->freeList[k] = grid->blockCapacity - 1 - k;
	}
	grid->freeCount = grid->blockCapacity;
	b3vClearBitSet( &grid->haloDirty );
}

b3vGeometry* b3vGeometry_Create( const b3vGeometryDef* def )
{
	int64_t byteCount = b3vComputeGeometryMemory( def );
	if ( byteCount < 0 )
	{
		B3V_ASSERT( false );
		return NULL;
	}

	b3vGeometry* geometry = (b3vGeometry*)b3vAllocZeroed( sizeof( b3vGeometry ) );
	if ( geometry == NULL )
	{
		return NULL;
	}

	geometry->def = *def;
	geometry->byteCount = byteCount;
	geometry->staticRevision = 1;

	b3vBlockGrid* grid = &geometry->grid;
	grid->blockCapacity = def->blockCapacity;
	grid->slotCount = (int32_t)SlotCountOf( def );
	grid->blockCount[0] = def->voxelCountX / B3V_BLOCK_INTERIOR;
	grid->blockCount[1] = def->voxelCountY / B3V_BLOCK_INTERIOR;
	grid->blockCount[2] = def->voxelCountZ / B3V_BLOCK_INTERIOR;
	grid->voxelSize = def->voxelSize;
	// Until the first step the window is centered on the anchor.
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		grid->windowMin[axis] = -( grid->blockCount[axis] / 2 );
	}

	int64_t sizes[arrayCount];
	ComputeArraySizes( def, sizes );

	bool ok = true;
	grid->blockIndex = (int32_t*)AllocArray( sizes[arrayBlockIndex], &ok );
	grid->occupancy = (uint16_t*)AllocArray( sizes[arrayOccupancy], &ok );
	geometry->queue = (int32_t*)AllocArray( sizes[arrayQueue], &ok );
	geometry->enqueued = AllocBits( grid->slotCount, &ok );
	grid->haloDirty = AllocBits( grid->slotCount, &ok );
	grid->haloWorklist = (int32_t*)AllocArray( sizes[arrayHaloWorklist], &ok );
	grid->sdfPool = (uint8_t*)AllocArray( sizes[arraySdfPool], &ok );
	grid->occlusionPool = (uint64_t*)AllocArray( sizes[arrayOcclusionPool], &ok );
	grid->meta = (b3vBlockMeta*)AllocArray( sizes[arrayBlockMeta], &ok );
	grid->freeList = (int32_t*)AllocArray( sizes[arrayFreeList], &ok );
	geometry->staging = (b3vTriangle*)AllocArray( sizes[arrayStaging], &ok );
	geometry->rootRefs = (b3vPackedTriRef*)AllocArray( sizes[arrayRootRefs], &ok );
	geometry->frameRegions = (b3vFrameRegion*)AllocArray( sizes[arrayFrameRegions], &ok );
	geometry->regionScratch = (float*)AllocArray( sizes[arrayRegionScratch], &ok );
	geometry->activeScratch = (float*)AllocArray( sizes[arrayActiveScratch], &ok );
	geometry->regionOcclusion = (uint64_t*)AllocArray( sizes[arrayRegionOcclusion], &ok );
	geometry->activeOcclusion = (uint64_t*)AllocArray( sizes[arrayActiveOcclusion], &ok );
	geometry->colliders = (b3vDynamicCollider*)AllocArray( sizes[arrayColliders], &ok );
	geometry->colliderBounds = (b3AABB*)AllocArray( sizes[arrayColliderBounds], &ok );
	ok = ok && b3vSpatialHash_Create( &geometry->colliderHash, def->colliderCellSize, def->colliderBucketCount,
									  def->colliderEntryCapacity, def->colliderOverflowCapacity, COLLIDER_MAX_CELLS );

	if ( ok == false )
	{
		b3vGeometry_Destroy( geometry );
		return NULL;
	}

	ResetBlocks( grid );
	b3vSpatialHash_BuildBoxes( &geometry->colliderHash, geometry->colliderBounds, NULL, 0 );
	return geometry;
}

void b3vGeometry_Destroy( b3vGeometry* geometry )
{
	if ( geometry == NULL )
	{
		return;
	}

	int64_t sizes[arrayCount];
	ComputeArraySizes( &geometry->def, sizes );
	b3vBlockGrid* grid = &geometry->grid;

	// b3vFree ignores the arrays that were never allocated.
	b3vFree( grid->blockIndex, (size_t)sizes[arrayBlockIndex] );
	b3vFree( grid->occupancy, (size_t)sizes[arrayOccupancy] );
	b3vFree( geometry->queue, (size_t)sizes[arrayQueue] );
	b3vDestroyBitSet( &geometry->enqueued );
	b3vDestroyBitSet( &grid->haloDirty );
	b3vFree( grid->haloWorklist, (size_t)sizes[arrayHaloWorklist] );
	b3vFree( grid->sdfPool, (size_t)sizes[arraySdfPool] );
	b3vFree( grid->occlusionPool, (size_t)sizes[arrayOcclusionPool] );
	b3vFree( grid->meta, (size_t)sizes[arrayBlockMeta] );
	b3vFree( grid->freeList, (size_t)sizes[arrayFreeList] );
	b3vFree( geometry->staging, (size_t)sizes[arrayStaging] );
	b3vFree( geometry->rootRefs, (size_t)sizes[arrayRootRefs] );
	b3vFree( geometry->frameRegions, (size_t)sizes[arrayFrameRegions] );
	b3vFree( geometry->regionScratch, (size_t)sizes[arrayRegionScratch] );
	b3vFree( geometry->activeScratch, (size_t)sizes[arrayActiveScratch] );
	b3vFree( geometry->regionOcclusion, (size_t)sizes[arrayRegionOcclusion] );
	b3vFree( geometry->activeOcclusion, (size_t)sizes[arrayActiveOcclusion] );
	b3vFree( geometry->colliders, (size_t)sizes[arrayColliders] );
	b3vFree( geometry->colliderBounds, (size_t)sizes[arrayColliderBounds] );
	b3vSpatialHash_Destroy( &geometry->colliderHash );
	b3vFree( geometry, sizeof( b3vGeometry ) );
}

// Region queue

static void Enqueue( b3vGeometry* geometry, int32_t slot )
{
	if ( b3vGetBit( &geometry->enqueued, slot ) )
	{
		return;
	}
	int32_t tail = ( geometry->queueHead + geometry->queueCount ) % geometry->grid.slotCount;
	geometry->queue[tail] = slot;
	geometry->queueCount += 1;
	b3vSetBit( &geometry->enqueued, slot );
}

static void PopQueue( b3vGeometry* geometry )
{
	b3vClearBit( &geometry->enqueued, geometry->queue[geometry->queueHead] );
	geometry->queueHead = ( geometry->queueHead + 1 ) % geometry->grid.slotCount;
	geometry->queueCount -= 1;
}

static void ClearQueue( b3vGeometry* geometry )
{
	geometry->queueHead = 0;
	geometry->queueCount = 0;
	b3vClearBitSet( &geometry->enqueued );
}

static bool InWindow( const b3vGeometry* geometry, const int32_t windowMin[3], const int32_t block[3] )
{
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		int64_t offset = (int64_t)block[axis] - (int64_t)windowMin[axis];
		if ( offset < 0 || offset >= geometry->grid.blockCount[axis] )
		{
			return false;
		}
	}
	return true;
}

typedef struct BulkEnqueue
{
	// Non NULL after a scroll: only blocks outside this earlier window are visited.
	const int32_t* previousMin;
	bool unallocatedOnly;
	bool enqueue;
} BulkEnqueue;

static void VisitBlock( b3vGeometry* geometry, const BulkEnqueue* bulk, int32_t x, int32_t y, int32_t z )
{
	b3vBlockGrid* grid = &geometry->grid;
	const int32_t block[3] = { x, y, z };
	if ( bulk->previousMin != NULL )
	{
		if ( InWindow( geometry, bulk->previousMin, block ) )
		{
			return;
		}
		b3vBlockGrid_MarkHaloDependents( grid, x, y, z );
	}

	int32_t slot = b3vBlockGrid_Slot( grid, x, y, z );
	B3V_ASSERT( slot >= 0 );
	if ( bulk->enqueue && ( bulk->unallocatedOnly == false || grid->blockIndex[slot] == B3V_NULL_BLOCK ) )
	{
		Enqueue( geometry, slot );
	}
}

// Visits the window blocks in Chebyshev rings around the focus block, each ring in ascending ( y, z, x ).
static void VisitWindow( b3vGeometry* geometry, const BulkEnqueue* bulk )
{
	const int32_t* focus = geometry->focusBlock;
	int32_t lower[3], upper[3];
	int32_t firstRing = 0;
	int32_t lastRing = 0;
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		lower[axis] = geometry->grid.windowMin[axis];
		upper[axis] = lower[axis] + geometry->grid.blockCount[axis] - 1;
		firstRing = b3vMaxInt( firstRing, b3vMaxInt( lower[axis] - focus[axis], focus[axis] - upper[axis] ) );
		lastRing = b3vMaxInt( lastRing, b3vMaxInt( focus[axis] - lower[axis], upper[axis] - focus[axis] ) );
	}

	for ( int32_t r = firstRing; r <= lastRing; ++r )
	{
		int32_t x0 = b3vMaxInt( lower[0], focus[0] - r ), x1 = b3vMinInt( upper[0], focus[0] + r );
		int32_t y0 = b3vMaxInt( lower[1], focus[1] - r ), y1 = b3vMinInt( upper[1], focus[1] + r );
		int32_t z0 = b3vMaxInt( lower[2], focus[2] - r ), z1 = b3vMinInt( upper[2], focus[2] + r );
		for ( int32_t y = y0; y <= y1; ++y )
		{
			for ( int32_t z = z0; z <= z1; ++z )
			{
				if ( y == focus[1] - r || y == focus[1] + r || z == focus[2] - r || z == focus[2] + r )
				{
					for ( int32_t x = x0; x <= x1; ++x )
					{
						VisitBlock( geometry, bulk, x, y, z );
					}
					continue;
				}

				// Inside the ring only the two x faces remain, and r is positive here or on the face above.
				if ( focus[0] - r >= x0 && focus[0] - r <= x1 )
				{
					VisitBlock( geometry, bulk, focus[0] - r, y, z );
				}
				if ( focus[0] + r >= x0 && focus[0] + r <= x1 )
				{
					VisitBlock( geometry, bulk, focus[0] + r, y, z );
				}
			}
		}
	}
}

// Window scrolling (phase 1)

// Lattice coordinate of a continuous grid value. false for NaN and for values far outside any window.
static bool GridCoordinate( float value, int32_t* coordinate )
{
	float f = floorf( value );
	if ( !( fabsf( f ) < MAX_GRID_COORDINATE ) )
	{
		*coordinate = 0;
		return false;
	}
	*coordinate = (int32_t)f;
	return true;
}

static void ScrollWindow( b3vGeometry* geometry, b3Pos focus )
{
	b3vBlockGrid* grid = &geometry->grid;
	b3Vec3 local = b3vToLocal( geometry->def.anchor, focus );
	float h = grid->voxelSize;
	int32_t v[3];
	bool valid = GridCoordinate( local.x / h, v + 0 );
	valid = GridCoordinate( local.y / h, v + 1 ) && valid;
	valid = GridCoordinate( local.z / h, v + 2 ) && valid;
	if ( valid )
	{
		for ( int32_t axis = 0; axis < 3; ++axis )
		{
			geometry->focusBlock[axis] = b3vFloorDiv( v[axis], B3V_BLOCK_INTERIOR );
		}
	}

	int32_t desired[3];
	bool drifted = false;
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		int32_t half = grid->blockCount[axis] / 2;
		desired[axis] = geometry->focusBlock[axis] - half;
		int32_t drift = geometry->focusBlock[axis] - ( grid->windowMin[axis] + half );
		drifted = drifted || drift >= geometry->def.recenterBlocks || -drift >= geometry->def.recenterBlocks;
	}

	if ( geometry->started == false )
	{
		geometry->started = true;
		memcpy( grid->windowMin, desired, sizeof( desired ) );
		BulkEnqueue bulk = { NULL, false, geometry->def.autoBuild };
		VisitWindow( geometry, &bulk );
		return;
	}

	if ( drifted == false || memcmp( grid->windowMin, desired, sizeof( desired ) ) == 0 )
	{
		return;
	}

	for ( int32_t s = 0; s < grid->slotCount; ++s )
	{
		int32_t pool = grid->blockIndex[s];
		if ( pool == B3V_NULL_BLOCK )
		{
			continue;
		}
		const b3vBlockMeta* meta = grid->meta + pool;
		const int32_t block[3] = { meta->blockX, meta->blockY, meta->blockZ };
		if ( InWindow( geometry, desired, block ) == false )
		{
			b3vBlockGrid_Release( grid, s );
		}
	}

	if ( geometry->active.active != 0 )
	{
		const int32_t block[3] = { geometry->active.blockX, geometry->active.blockY, geometry->active.blockZ };
		if ( InWindow( geometry, desired, block ) == false )
		{
			geometry->active.active = 0;
		}
	}

	int32_t previous[3];
	memcpy( previous, grid->windowMin, sizeof( previous ) );
	memcpy( grid->windowMin, desired, sizeof( desired ) );
	geometry->staticRevision += 1;
	BulkEnqueue bulk = { previous, false, geometry->def.autoBuild };
	VisitWindow( geometry, &bulk );
}

// Frame spread gather (phase 2)

typedef struct GatherState
{
	int32_t regions;
	// Triangles staged this frame.
	int32_t staged;
	int32_t work;
} GatherState;

static int32_t TrianglesLeft( const b3vGeometry* geometry, const GatherState* state )
{
	return b3vMinInt( geometry->def.maxTrianglesPerFrame - state->staged, geometry->def.triangleStagingCapacity - state->staged );
}

static bool HasBudget( const b3vGeometry* geometry, const GatherState* state )
{
	return TrianglesLeft( geometry, state ) > 0 && geometry->def.maxGatherWorkPerFrame - state->work > 0;
}

// Interior grid points of the block grown by the band.
static b3AABB RegionQueryBox( float h, const int32_t block[3] )
{
	float lower[3], upper[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		int32_t first = block[axis] * B3V_BLOCK_INTERIOR;
		lower[axis] = (float)( first - 2 ) * h - QUERY_EPSILON;
		upper[axis] = (float)( first + 6 + 2 ) * h + QUERY_EPSILON;
	}
	b3AABB box = { { lower[0], lower[1], lower[2] }, { upper[0], upper[1], upper[2] } };
	return box;
}

// One provider call, writing after the triangles already staged.
static int32_t GatherTriangles( b3vGeometry* geometry, GatherState* state, const int32_t block[3], b3vTriangleCursor* cursor )
{
	int32_t budget = geometry->def.maxGatherWorkPerFrame - state->work;
	cursor->workBudget = budget;
	cursor->workSpent = 0;
	if ( geometry->def.triangleProvider == NULL )
	{
		cursor->done = true;
		return 0;
	}

	int32_t left = TrianglesLeft( geometry, state );
	int32_t count = geometry->def.triangleProvider( RegionQueryBox( geometry->grid.voxelSize, block ), cursor,
													geometry->staging + state->staged, left,
													geometry->def.triangleProviderContext );
	B3V_ASSERT( 0 <= count && count <= left );
	B3V_ASSERT( 0 <= cursor->workSpent && cursor->workSpent <= budget );
	state->work += b3vClampInt( cursor->workSpent, 0, budget );
	return b3vClampInt( count, 0, left );
}

static bool IsStalled( const b3vTriangleCursor* cursor, int32_t count )
{
	return count == 0 && cursor->workSpent == 0 && cursor->done == false;
}

// Applies the per region limit, stages the accepted triangles and records the frame region.
static int32_t AddFrameRegion( b3vGeometry* geometry, GatherState* state, b3vTriangleCursor* cursor, int32_t slot,
							   int32_t emitted, int32_t count, int32_t flags )
{
	int32_t room = geometry->def.maxTrianglesPerRegion - emitted;
	if ( count > room || ( count == room && cursor->done == false ) )
	{
		count = room;
		geometry->stats.truncatedRegions += 1;
		cursor->done = true;
	}

	for ( int32_t t = state->staged; t < state->staged + count; ++t )
	{
		geometry->rootRefs[t] = b3vMakeRootTriRef( (uint32_t)t );
	}

	b3vFrameRegion region = { slot, state->staged, count, flags | ( cursor->done ? B3V_REGION_FINAL_SLICE : 0 ) };
	geometry->frameRegions[state->regions] = region;
	state->regions += 1;
	state->staged += count;
	return count;
}

static void ResumeActiveRegion( b3vGeometry* geometry, GatherState* state )
{
	b3vActiveRegion* active = &geometry->active;
	if ( active->active == 0 || HasBudget( geometry, state ) == false )
	{
		return;
	}

	const int32_t block[3] = { active->blockX, active->blockY, active->blockZ };
	int32_t count = GatherTriangles( geometry, state, block, &active->cursor );
	if ( IsStalled( &active->cursor, count ) )
	{
		return;
	}

	// A restart is detected before the region limit so that the new set is never capped by the old count.
	int32_t flags = B3V_REGION_ACTIVE_SCRATCH;
	if ( active->cursor.sourceRevision != active->revision )
	{
		geometry->stats.regionRestarts += 1;
		active->emitted = 0;
		active->revision = active->cursor.sourceRevision;
		flags |= B3V_REGION_FIRST_SLICE;
	}

	active->emitted += AddFrameRegion( geometry, state, &active->cursor, active->slot, active->emitted, count, flags );
	geometry->stats.continuedSlices += 1;
	if ( active->cursor.done )
	{
		active->active = 0;
	}
}

// Returns the frame region that continues next frame, or -1.
static int32_t GatherNewRegions( b3vGeometry* geometry, GatherState* state )
{
	while ( geometry->active.active == 0 && geometry->queueCount > 0 && state->regions < geometry->def.maxRegionsPerFrame &&
			HasBudget( geometry, state ) )
	{
		int32_t slot = geometry->queue[geometry->queueHead];
		int32_t block[3];
		b3vBlockGrid_SlotBlock( &geometry->grid, slot, block );

		b3vTriangleCursor cursor;
		memset( &cursor, 0, sizeof( cursor ) );
		int32_t count = GatherTriangles( geometry, state, block, &cursor );
		if ( IsStalled( &cursor, count ) )
		{
			break;
		}

		PopQueue( geometry );
		count = AddFrameRegion( geometry, state, &cursor, slot, 0, count, B3V_REGION_FIRST_SLICE );
		if ( cursor.done == false )
		{
			b3vActiveRegion active = { cursor, cursor.sourceRevision, slot, block[0], block[1], block[2], count, 1 };
			geometry->active = active;
			return state->regions - 1;
		}
	}
	return -1;
}

void b3vGeometry_Step( b3vGeometry* geometry, b3Pos focus )
{
	if ( geometry == NULL )
	{
		return;
	}

	uint64_t ticks = b3GetTicks();
	ScrollWindow( geometry, focus );

	GatherState state = { 0, 0, 0 };
	ResumeActiveRegion( geometry, &state );
	int32_t handoff = GatherNewRegions( geometry, &state );

	b3vRasterFrame frame = { 0 };
	frame.regions = geometry->frameRegions;
	frame.rootRefs = geometry->rootRefs;
	frame.staging = geometry->staging;
	frame.regionScratch = geometry->regionScratch;
	frame.activeScratch = geometry->activeScratch;
	frame.regionOcclusion = geometry->regionOcclusion;
	frame.activeOcclusion = geometry->activeOcclusion;
	frame.regionCount = state.regions;
	frame.sampleThreshold = geometry->def.subdivSampleThreshold;
	frame.maxDepth = geometry->def.maxSubdivDepth;
	b3vBlockGrid_Rasterize( &geometry->grid, &frame, &geometry->def.taskSystem );
	int32_t overflows = b3vBlockGrid_Commit( &geometry->grid, &frame );
	if ( frame.regionCount > 0 )
	{
		geometry->staticRevision += 1;
	}

	if ( handoff >= 0 )
	{
		memcpy( geometry->activeScratch, geometry->regionScratch + (size_t)handoff * B3V_SCRATCH_FLOATS,
				B3V_SCRATCH_FLOATS * sizeof( float ) );
		memcpy( geometry->activeOcclusion, geometry->regionOcclusion + (size_t)handoff * B3V_BLOCK_OCCLUSION_WORDS,
				B3V_BLOCK_OCCLUSION_WORDS * sizeof( uint64_t ) );
	}

	b3vBlockGrid_UpdateHalos( &geometry->grid, &geometry->def.taskSystem );

	b3vGeometryStats* stats = &geometry->stats;
	stats->regionsProcessed = state.regions;
	stats->trianglesProcessed = state.staged;
	stats->gatherWork = state.work;
	stats->leafTriangles = frame.leaves;
	stats->samplesEvaluated = frame.samples;
	stats->blockOverflows += overflows;
	stats->stepMilliseconds = b3GetMilliseconds( ticks );
}

// Build control

void b3vGeometry_RequestBuild( b3vGeometry* geometry, b3AABB localBounds )
{
	if ( geometry == NULL )
	{
		return;
	}

	const float lower[3] = { localBounds.lowerBound.x, localBounds.lowerBound.y, localBounds.lowerBound.z };
	const float upper[3] = { localBounds.upperBound.x, localBounds.upperBound.y, localBounds.upperBound.z };
	const b3vBlockGrid* grid = &geometry->grid;
	float h = grid->voxelSize;
	int32_t first[3], last[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		float windowFirst = (float)grid->windowMin[axis] * B3V_BLOCK_INTERIOR;
		float windowLast = (float)( grid->windowMin[axis] + grid->blockCount[axis] ) * B3V_BLOCK_INTERIOR - 1.0f;
		float v0 = floorf( ( lower[axis] - B3V_SDF_BAND_VOXELS * h ) / h );
		float v1 = floorf( ( upper[axis] + B3V_SDF_BAND_VOXELS * h ) / h );
		// Inverted and NaN bounds queue nothing.
		if ( !( lower[axis] <= upper[axis] && v1 >= windowFirst && v0 <= windowLast ) )
		{
			return;
		}
		first[axis] = b3vFloorDiv( (int32_t)b3vMaxFloat( v0, windowFirst ), B3V_BLOCK_INTERIOR );
		last[axis] = b3vFloorDiv( (int32_t)b3vMinFloat( v1, windowLast ), B3V_BLOCK_INTERIOR );
	}

	for ( int32_t y = first[1]; y <= last[1]; ++y )
	{
		for ( int32_t z = first[2]; z <= last[2]; ++z )
		{
			for ( int32_t x = first[0]; x <= last[0]; ++x )
			{
				int32_t slot = b3vBlockGrid_Slot( grid, x, y, z );
				if ( slot >= 0 )
				{
					Enqueue( geometry, slot );
				}
			}
		}
	}
}

// Before the first step the rings center on the middle of the window.
static void EnqueueWindow( b3vGeometry* geometry, bool unallocatedOnly )
{
	if ( geometry->started == false )
	{
		for ( int32_t axis = 0; axis < 3; ++axis )
		{
			geometry->focusBlock[axis] = geometry->grid.windowMin[axis] + geometry->grid.blockCount[axis] / 2;
		}
	}
	BulkEnqueue bulk = { NULL, unallocatedOnly, true };
	VisitWindow( geometry, &bulk );
}

void b3vGeometry_RequestFullBuild( b3vGeometry* geometry )
{
	if ( geometry != NULL )
	{
		EnqueueWindow( geometry, false );
	}
}

void b3vGeometry_Clear( b3vGeometry* geometry )
{
	if ( geometry == NULL )
	{
		return;
	}
	ResetBlocks( &geometry->grid );
	ClearQueue( geometry );
	geometry->active.active = 0;
	geometry->staticRevision += 1;
}

void b3vGeometry_EnableAutoBuild( b3vGeometry* geometry, bool flag )
{
	if ( geometry == NULL )
	{
		return;
	}
	geometry->def.autoBuild = flag;
	if ( flag )
	{
		EnqueueWindow( geometry, true );
	}
}

bool b3vGeometry_IsBuildComplete( const b3vGeometry* geometry )
{
	return geometry == NULL || ( geometry->queueCount == 0 && geometry->active.active == 0 );
}

// Colliders

b3vDynamicCollider b3vMakeSphereCollider( b3Vec3 center, float radius )
{
	b3vDynamicCollider collider;
	memset( &collider, 0, sizeof( collider ) );
	collider.center = center;
	collider.type = b3v_colliderSphere;
	collider.rotation = b3Quat_identity;
	collider.halfExtents.x = radius;
	collider.halfExtents.y = radius;
	collider.halfExtents.z = radius;
	collider.flags = B3V_COLLIDER_DEFAULT_FLAGS;
	return collider;
}

b3vDynamicCollider b3vMakeCapsuleCollider( b3Vec3 center, b3Quat rotation, float radius, float halfHeight )
{
	b3vDynamicCollider collider = b3vMakeSphereCollider( center, radius );
	collider.type = b3v_colliderCapsule;
	collider.rotation = rotation;
	collider.halfExtents.y = halfHeight;
	return collider;
}

b3vDynamicCollider b3vMakeBoxCollider( b3Vec3 center, b3Quat rotation, b3Vec3 halfExtents )
{
	b3vDynamicCollider collider = b3vMakeSphereCollider( center, 0.0f );
	collider.type = b3v_colliderBox;
	collider.rotation = rotation;
	collider.halfExtents = halfExtents;
	return collider;
}

float b3vColliderSignedDistance( const b3vDynamicCollider* collider, b3Vec3 localPosition, b3Vec3* normal )
{
	b3Vec3 q = b3InvRotateVector( collider->rotation, b3Sub( localPosition, collider->center ) );
	b3Vec3 n = b3Vec3_axisY;
	float distance = FLT_MAX;

	switch ( (b3vColliderType)collider->type )
	{
		case b3v_colliderSphere:
		case b3v_colliderCapsule:
		{
			// A sphere is a capsule with an empty segment.
			float halfHeight = collider->type == b3v_colliderCapsule ? collider->halfExtents.y : 0.0f;
			b3Vec3 offset = q;
			offset.y -= b3vClampFloat( q.y, -halfHeight, halfHeight );
			float length = b3Length( offset );
			if ( length >= 1e-6f )
			{
				n = b3MulSV( 1.0f / length, offset );
			}
			distance = length - collider->halfExtents.x;
		}
		break;

		case b3v_colliderBox:
			distance = b3vBoxSignedDistance( q, collider->halfExtents, &n );
			break;

		case b3v_colliderTypeCount:
		default:
			break;
	}

	if ( normal != NULL )
	{
		*normal = b3RotateVector( collider->rotation, n );
	}
	return distance;
}

b3Vec3 b3vColliderPointVelocity( const b3vDynamicCollider* collider, b3Vec3 localPosition )
{
	return b3Add( collider->linearVelocity, b3Cross( collider->angularVelocity, b3Sub( localPosition, collider->center ) ) );
}

b3AABB b3vColliderBounds( const b3vDynamicCollider* collider )
{
	b3Vec3 extent = b3Vec3_zero;
	float radius = collider->halfExtents.x;

	switch ( (b3vColliderType)collider->type )
	{
		case b3v_colliderSphere:
			extent.x = radius;
			extent.y = radius;
			extent.z = radius;
			break;

		case b3v_colliderCapsule:
		{
			b3Vec3 axis = { 0.0f, collider->halfExtents.y, 0.0f };
			axis = b3Abs( b3RotateVector( collider->rotation, axis ) );
			extent.x = axis.x + radius;
			extent.y = axis.y + radius;
			extent.z = axis.z + radius;
		}
		break;

		case b3v_colliderBox:
		{
			b3Vec3 x = { collider->halfExtents.x, 0.0f, 0.0f };
			b3Vec3 y = { 0.0f, collider->halfExtents.y, 0.0f };
			b3Vec3 z = { 0.0f, 0.0f, collider->halfExtents.z };
			x = b3Abs( b3RotateVector( collider->rotation, x ) );
			y = b3Abs( b3RotateVector( collider->rotation, y ) );
			z = b3Abs( b3RotateVector( collider->rotation, z ) );
			extent = b3Add( x, b3Add( y, z ) );
		}
		break;

		case b3v_colliderTypeCount:
		default:
			break;
	}

	b3AABB box = { b3Sub( collider->center, extent ), b3Add( collider->center, extent ) };
	return box;
}

void b3vGeometry_SetColliders( b3vGeometry* geometry, const b3vDynamicCollider* colliders, int32_t count )
{
	if ( geometry == NULL )
	{
		return;
	}

	count = colliders != NULL ? b3vMaxInt( count, 0 ) : 0;
	int32_t stored = b3vMinInt( count, geometry->def.colliderCapacity );
	if ( stored > 0 )
	{
		// The source may be the array returned by b3vGeometry_GetColliders.
		memmove( geometry->colliders, colliders, (size_t)stored * sizeof( b3vDynamicCollider ) );
	}

	float margin = geometry->def.colliderQueryMargin;
	b3Vec3 inflate = { margin, margin, margin };
	for ( int32_t i = 0; i < stored; ++i )
	{
		b3AABB box = b3vColliderBounds( geometry->colliders + i );
		box.lowerBound = b3Sub( box.lowerBound, inflate );
		box.upperBound = b3Add( box.upperBound, inflate );
		geometry->colliderBounds[i] = box;
	}

	geometry->colliderCount = stored;
	b3vSpatialHash_BuildBoxes( &geometry->colliderHash, geometry->colliderBounds, NULL, stored );
	geometry->stats.colliderOverflows = ( count - stored ) + geometry->colliderHash.droppedCount;
}

const b3vDynamicCollider* b3vGeometry_GetColliders( const b3vGeometry* geometry, int32_t* count )
{
	if ( count != NULL )
	{
		*count = geometry != NULL ? geometry->colliderCount : 0;
	}
	return geometry != NULL ? geometry->colliders : NULL;
}

typedef struct ColliderQuery
{
	const b3AABB* bounds;
	b3Vec3 point;
	int32_t* indices;
	int32_t capacity;
	int32_t written;
	int32_t total;
} ColliderQuery;

static bool CollectCollider( int32_t item, void* context )
{
	ColliderQuery* query = (ColliderQuery*)context;
	b3AABB box = query->bounds[item];
	b3Vec3 p = query->point;
	if ( !( p.x >= box.lowerBound.x && p.x <= box.upperBound.x && p.y >= box.lowerBound.y && p.y <= box.upperBound.y &&
			p.z >= box.lowerBound.z && p.z <= box.upperBound.z ) )
	{
		return true;
	}

	query->total += 1;

	// Sorted insertion that keeps the lowest indices once the output is full.
	int32_t i = query->written;
	if ( i == query->capacity )
	{
		if ( i == 0 || query->indices[i - 1] < item )
		{
			return true;
		}
		i -= 1;
	}
	else
	{
		query->written += 1;
	}

	while ( i > 0 && query->indices[i - 1] > item )
	{
		query->indices[i] = query->indices[i - 1];
		i -= 1;
	}
	query->indices[i] = item;
	return true;
}

int32_t b3vGeometry_QueryCollidersAtPoint( const b3vGeometry* geometry, b3Vec3 localPosition, int32_t* indices, int32_t capacity )
{
	if ( geometry == NULL )
	{
		return 0;
	}

	capacity = indices != NULL ? b3vMaxInt( capacity, 0 ) : 0;
	ColliderQuery query = { geometry->colliderBounds, localPosition, indices, capacity, 0, 0 };
	b3vSpatialHash_QueryPoint( &geometry->colliderHash, localPosition, CollectCollider, &query );
	return query.total;
}

typedef struct EntryRun
{
	const int32_t* next;
	const int32_t* end;
} EntryRun;

typedef struct BoundsQuery
{
	const b3AABB* bounds;
	b3AABB box;
	int32_t* indices;
	int32_t capacity;
	int32_t total;
} BoundsQuery;

static void CollectOverlapping( BoundsQuery* query, int32_t item )
{
	if ( b3AABB_Overlaps( query->bounds[item], query->box ) == false )
	{
		return;
	}

	if ( query->total < query->capacity )
	{
		query->indices[query->total] = item;
	}
	query->total += 1;
}

static void MergeRuns( EntryRun* runs, int32_t runCount, BoundsQuery* query )
{
	for ( ;; )
	{
		int32_t item = INT32_MAX;
		for ( int32_t r = 0; r < runCount; ++r )
		{
			if ( runs[r].next < runs[r].end && *runs[r].next < item )
			{
				item = *runs[r].next;
			}
		}

		if ( item == INT32_MAX )
		{
			return;
		}

		for ( int32_t r = 0; r < runCount; ++r )
		{
			if ( runs[r].next < runs[r].end && *runs[r].next == item )
			{
				runs[r].next += 1;
			}
		}
		CollectOverlapping( query, item );
	}
}

int32_t b3vGeometry_QueryCollidersInAABB( const b3vGeometry* geometry, b3AABB localBounds, int32_t* indices, int32_t capacity )
{
	if ( geometry == NULL || !( localBounds.lowerBound.x <= localBounds.upperBound.x ) ||
		 !( localBounds.lowerBound.y <= localBounds.upperBound.y ) ||
		 !( localBounds.lowerBound.z <= localBounds.upperBound.z ) )
	{
		return 0;
	}

	capacity = indices != NULL ? b3vMaxInt( capacity, 0 ) : 0;
	BoundsQuery query = { geometry->colliderBounds, localBounds, indices, capacity, 0 };
	const b3vSpatialHash* hash = &geometry->colliderHash;
	int32_t buckets[COLLIDER_QUERY_BUCKETS];
	int32_t bucketCount = b3vSpatialHash_CollectBuckets( hash, localBounds, buckets, COLLIDER_QUERY_BUCKETS );

	if ( bucketCount == COLLIDER_QUERY_BUCKETS && bucketCount < hash->bucketCount )
	{
		for ( int32_t i = 0; i < geometry->colliderCount; ++i )
		{
			CollectOverlapping( &query, i );
		}
		return query.total;
	}

	EntryRun runs[COLLIDER_QUERY_BUCKETS + 1];
	int32_t runCount = 0;
	for ( int32_t b = 0; b < bucketCount; ++b )
	{
		int32_t start = hash->bucketStart[buckets[b]];
		int32_t end = hash->bucketStart[buckets[b] + 1];
		if ( start < end )
		{
			runs[runCount].next = hash->entries + start;
			runs[runCount].end = hash->entries + end;
			runCount += 1;
		}
	}
	if ( hash->overflowCount > 0 )
	{
		runs[runCount].next = hash->overflow;
		runs[runCount].end = hash->overflow + hash->overflowCount;
		runCount += 1;
	}
	MergeRuns( runs, runCount, &query );
	return query.total;
}

// SDF queries

// Codes of an allocated block of the window, or NULL.
static const uint8_t* FindCodes( const b3vGeometry* geometry, int32_t blockX, int32_t blockY, int32_t blockZ )
{
	const b3vBlockGrid* grid = &geometry->grid;
	int32_t slot = b3vBlockGrid_Slot( grid, blockX, blockY, blockZ );
	if ( slot < 0 || grid->blockIndex[slot] == B3V_NULL_BLOCK )
	{
		return NULL;
	}
	return grid->sdfPool + (size_t)grid->blockIndex[slot] * B3V_BLOCK_SAMPLE_COUNT;
}

// Neighbor fallback of an unallocated base block: every corner reads the interior sample of its own block.
static void LoadFallbackCorners( const b3vGeometry* geometry, const int32_t base[3], uint8_t codes[8], bool* allocated )
{
	for ( int32_t k = 0; k < 8; ++k )
	{
		int32_t g[3] = { base[0] + ( k & 1 ), base[1] + ( ( k >> 1 ) & 1 ), base[2] + ( k >> 2 ) };
		int32_t block[3], local[3];
		for ( int32_t axis = 0; axis < 3; ++axis )
		{
			block[axis] = b3vFloorDiv( g[axis], B3V_BLOCK_INTERIOR );
			local[axis] = b3vFloorMod( g[axis], B3V_BLOCK_INTERIOR );
		}
		const uint8_t* source = FindCodes( geometry, block[0], block[1], block[2] );
		if ( source != NULL )
		{
			codes[k] = source[b3vBlockSampleIndex( local[0], local[1], local[2] )];
			*allocated = true;
		}
	}
}

bool b3vGeometry_SampleSdfCell( const b3vGeometry* geometry, b3Vec3 localPosition, b3vSdfCell* cell )
{
	memset( cell, 0, sizeof( *cell ) );
	float h = geometry != NULL ? geometry->grid.voxelSize : 1.0f;
	for ( int32_t k = 0; k < 8; ++k )
	{
		cell->distances[k] = B3V_SDF_BAND_VOXELS * h;
	}
	if ( geometry == NULL )
	{
		return false;
	}

	float invH = 1.0f / h;
	const float g[3] = { localPosition.x * invH, localPosition.y * invH, localPosition.z * invH };
	int32_t base[3];
	float fraction[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		if ( GridCoordinate( g[axis], base + axis ) == false )
		{
			return false;
		}
		// Rounding can lift the fraction of a tiny negative value to one.
		fraction[axis] = b3vMinFloat( g[axis] - (float)base[axis], 0.99999994f );
	}
	cell->fraction.x = fraction[0];
	cell->fraction.y = fraction[1];
	cell->fraction.z = fraction[2];
	cell->cellMin.x = (float)base[0] * h;
	cell->cellMin.y = (float)base[1] * h;
	cell->cellMin.z = (float)base[2] * h;

	int32_t block[3], local[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		block[axis] = b3vFloorDiv( base[axis], B3V_BLOCK_INTERIOR );
		local[axis] = b3vFloorMod( base[axis], B3V_BLOCK_INTERIOR );
	}

	uint8_t codes[8] = { 0 };
	const uint8_t* source = FindCodes( geometry, block[0], block[1], block[2] );
	if ( source != NULL )
	{
		cell->allocated = true;
		const uint8_t* cornerPtr = source + b3vBlockSampleIndex( local[0], local[1], local[2] );
		const int32_t strideZ = B3V_BLOCK_SIZE * B3V_BLOCK_SIZE;
		codes[0] = cornerPtr[0];
		codes[1] = cornerPtr[1];
		codes[2] = cornerPtr[B3V_BLOCK_SIZE];
		codes[3] = cornerPtr[B3V_BLOCK_SIZE + 1];
		codes[4] = cornerPtr[strideZ];
		codes[5] = cornerPtr[strideZ + 1];
		codes[6] = cornerPtr[strideZ + B3V_BLOCK_SIZE];
		codes[7] = cornerPtr[strideZ + B3V_BLOCK_SIZE + 1];
	}
	else if ( local[0] == 6 || local[1] == 6 || local[2] == 6 )
	{
		// Only these cells have corners owned by another block.
		LoadFallbackCorners( geometry, base, codes, &cell->allocated );
	}

	for ( int32_t k = 0; k < 8; ++k )
	{
		cell->distances[k] = b3vDecodeSdf( codes[k] ) * h;
	}
	return cell->allocated;
}

float b3vGeometry_SampleSdf( const b3vGeometry* geometry, b3Vec3 localPosition )
{
	b3vSdfCell cell;
	if ( b3vGeometry_SampleSdfCell( geometry, localPosition, &cell ) == false )
	{
		// Corner zero holds exactly the band distance, free of interpolation rounding.
		return cell.distances[0];
	}

	b3Vec3 f = cell.fraction;
	float distance = 0.0f;
	for ( int32_t k = 0; k < 8; ++k )
	{
		float wx = ( k & 1 ) != 0 ? f.x : 1.0f - f.x;
		float wy = ( k & 2 ) != 0 ? f.y : 1.0f - f.y;
		float wz = ( k & 4 ) != 0 ? f.z : 1.0f - f.z;
		distance += wx * wy * wz * cell.distances[k];
	}
	return distance;
}

// Hi-Res Occlusion queries

float b3vGeometry_GetOcclusionVoxelSize( const b3vGeometry* geometry )
{
	return geometry != NULL ? geometry->grid.voxelSize / (float)B3V_OCCLUSION_SUBDIV : 0.0f;
}

static const uint64_t* FindOcclusionWords( const b3vGeometry* geometry, int32_t blockX, int32_t blockY, int32_t blockZ )
{
	const b3vBlockGrid* grid = &geometry->grid;
	int32_t slot = b3vBlockGrid_Slot( grid, blockX, blockY, blockZ );
	if ( slot < 0 || grid->blockIndex[slot] == B3V_NULL_BLOCK || grid->occupancy[slot] == 0u )
	{
		return NULL;
	}
	return grid->occlusionPool + (size_t)grid->blockIndex[slot] * B3V_BLOCK_OCCLUSION_WORDS;
}

bool b3vGeometry_IsOccluded( const b3vGeometry* geometry, int32_t voxelX, int32_t voxelY, int32_t voxelZ )
{
	if ( geometry == NULL )
	{
		return false;
	}

	const uint64_t* words = FindOcclusionWords( geometry, b3vFloorDiv( voxelX, B3V_BLOCK_OCCLUSION_INTERIOR ),
												b3vFloorDiv( voxelY, B3V_BLOCK_OCCLUSION_INTERIOR ),
												b3vFloorDiv( voxelZ, B3V_BLOCK_OCCLUSION_INTERIOR ) );
	if ( words == NULL )
	{
		return false;
	}

	uint32_t row = b3vBlockOcclusionRow( words, b3vFloorMod( voxelY, B3V_BLOCK_OCCLUSION_INTERIOR ),
										 b3vFloorMod( voxelZ, B3V_BLOCK_OCCLUSION_INTERIOR ) );
	return ( ( row >> b3vFloorMod( voxelX, B3V_BLOCK_OCCLUSION_INTERIOR ) ) & 1u ) != 0u;
}

bool b3vGeometry_IsOccludedAt( const b3vGeometry* geometry, b3Vec3 localPosition )
{
	if ( geometry == NULL )
	{
		return false;
	}

	float invSubH = (float)B3V_OCCLUSION_SUBDIV / geometry->grid.voxelSize;
	int32_t x, y, z;
	bool valid = GridCoordinate( localPosition.x * invSubH, &x );
	valid = GridCoordinate( localPosition.y * invSubH, &y ) && valid;
	valid = GridCoordinate( localPosition.z * invSubH, &z ) && valid;
	return valid && b3vGeometry_IsOccluded( geometry, x, y, z );
}

typedef struct LocalSpan
{
	int32_t lower;
	int32_t upper;
} LocalSpan;

static LocalSpan ClipToBlock( int32_t first, int32_t count, int32_t block )
{
	int64_t origin = (int64_t)block * B3V_BLOCK_OCCLUSION_INTERIOR;
	int64_t lower = (int64_t)first - origin;
	int64_t upper = lower + count;
	LocalSpan span;
	span.lower = lower > 0 ? (int32_t)lower : 0;
	span.upper = upper < B3V_BLOCK_OCCLUSION_INTERIOR ? (int32_t)upper : B3V_BLOCK_OCCLUSION_INTERIOR;
	return span;
}

static int32_t CountBlockPoints( const uint64_t* words, LocalSpan x, LocalSpan y, LocalSpan z )
{
	uint32_t mask = ( ( 1u << ( x.upper - x.lower ) ) - 1u ) << x.lower;
	int32_t count = 0;
	for ( int32_t oz = z.lower; oz < z.upper; ++oz )
	{
		for ( int32_t oy = y.lower; oy < y.upper; ++oy )
		{
			count += b3vPopCount64( b3vBlockOcclusionRow( words, oy, oz ) & mask );
		}
	}
	return count;
}

int32_t b3vGeometry_CountOccludedPoints( const b3vGeometry* geometry, int32_t voxelX, int32_t voxelY, int32_t voxelZ,
										 int32_t countX, int32_t countY, int32_t countZ )
{
	if ( geometry == NULL || countX <= 0 || countY <= 0 || countZ <= 0 )
	{
		return 0;
	}

	const int32_t first[3] = { voxelX, voxelY, voxelZ };
	const int32_t count[3] = { countX, countY, countZ };
	int32_t lower[3], upper[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		lower[axis] = b3vFloorDiv( first[axis], B3V_BLOCK_OCCLUSION_INTERIOR );
		upper[axis] = b3vFloorDiv( first[axis] + ( count[axis] - 1 ), B3V_BLOCK_OCCLUSION_INTERIOR );
	}

	int32_t occluded = 0;
	for ( int32_t bz = lower[2]; bz <= upper[2]; ++bz )
	{
		for ( int32_t by = lower[1]; by <= upper[1]; ++by )
		{
			for ( int32_t bx = lower[0]; bx <= upper[0]; ++bx )
			{
				const uint64_t* words = FindOcclusionWords( geometry, bx, by, bz );
				if ( words != NULL )
				{
					occluded += CountBlockPoints( words, ClipToBlock( voxelX, countX, bx ), ClipToBlock( voxelY, countY, by ),
												  ClipToBlock( voxelZ, countZ, bz ) );
				}
			}
		}
	}
	return occluded;
}

int32_t b3vGeometry_TestCellOcclusion( const b3vGeometry* geometry, int32_t baseX, int32_t baseY, int32_t baseZ,
									   int32_t k, float solidThreshold, bool* outBlocked )
{
	if ( outBlocked != NULL )
	{
		*outBlocked = false;
	}
	if ( geometry == NULL || k <= 0 )
	{
		return 0;
	}

	float required = solidThreshold * (float)( k * k );
	if ( k > 16 )
	{
		int32_t count = b3vGeometry_CountOccludedPoints( geometry, baseX, baseY, baseZ, k, k, k );
		if ( outBlocked != NULL && count > 0 && (float)count >= required )
		{
			for ( int32_t axis = 0; axis < 3; ++axis )
			{
				int32_t size[3] = { 1, 1, 1 };
				size[axis] = k;
				int32_t columns = 0;
				for ( int32_t column = 0; column < k * k; ++column )
				{
					int32_t start[3] = { baseX, baseY, baseZ };
					start[( axis + 1 ) % 3] += column % k;
					start[( axis + 2 ) % 3] += column / k;
					columns += b3vGeometry_CountOccludedPoints( geometry, start[0], start[1], start[2], size[0], size[1],
																size[2] ) > 0
								   ? 1
								   : 0;
					if ( (float)columns >= required )
					{
						*outBlocked = true;
						return count;
					}
				}
			}
		}
		return count;
	}

	uint16_t projXY[16] = { 0 };
	uint16_t projXZ[16] = { 0 };
	uint16_t projYZ[16] = { 0 };

	const int32_t first[3] = { baseX, baseY, baseZ };
	int32_t lower[3], upper[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		lower[axis] = b3vFloorDiv( first[axis], B3V_BLOCK_OCCLUSION_INTERIOR );
		upper[axis] = b3vFloorDiv( first[axis] + ( k - 1 ), B3V_BLOCK_OCCLUSION_INTERIOR );
	}

	int32_t count = 0;
	for ( int32_t bz = lower[2]; bz <= upper[2]; ++bz )
	{
		LocalSpan zSpan = ClipToBlock( baseZ, k, bz );
		int32_t lzBase = (int32_t)( (int64_t)bz * B3V_BLOCK_OCCLUSION_INTERIOR + zSpan.lower - baseZ );
		for ( int32_t by = lower[1]; by <= upper[1]; ++by )
		{
			LocalSpan ySpan = ClipToBlock( baseY, k, by );
			int32_t lyBase = (int32_t)( (int64_t)by * B3V_BLOCK_OCCLUSION_INTERIOR + ySpan.lower - baseY );
			for ( int32_t bx = lower[0]; bx <= upper[0]; ++bx )
			{
				const uint64_t* words = FindOcclusionWords( geometry, bx, by, bz );
				if ( words == NULL )
				{
					continue;
				}
				LocalSpan xSpan = ClipToBlock( baseX, k, bx );
				int32_t lxBase = (int32_t)( (int64_t)bx * B3V_BLOCK_OCCLUSION_INTERIOR + xSpan.lower - baseX );
				uint64_t mask = ( (uint64_t)1 << ( xSpan.upper - xSpan.lower ) ) - 1u;

				for ( int32_t oz = zSpan.lower; oz < zSpan.upper; ++oz )
				{
					int32_t lz = lzBase + ( oz - zSpan.lower );
					for ( int32_t oy = ySpan.lower; oy < ySpan.upper; ++oy )
					{
						uint64_t slice = ( (uint64_t)b3vBlockOcclusionRow( words, oy, oz ) >> xSpan.lower ) & mask;
						if ( slice == 0u )
						{
							continue;
						}
						count += b3vPopCount64( slice );
						if ( outBlocked != NULL )
						{
							int32_t ly = lyBase + ( oy - ySpan.lower );
							uint16_t shifted = (uint16_t)( slice << lxBase );
							projXY[ly] |= shifted;
							projXZ[lz] |= shifted;
							projYZ[lz] |= (uint16_t)( 1u << ly );
						}
					}
				}
			}
		}
	}

	if ( outBlocked != NULL && count > 0 && (float)count >= required )
	{
		int32_t cXY = 0;
		int32_t cXZ = 0;
		int32_t cYZ = 0;
		for ( int32_t i = 0; i < k; ++i )
		{
			cXY += b3vPopCount64( projXY[i] );
			cXZ += b3vPopCount64( projXZ[i] );
			cYZ += b3vPopCount64( projYZ[i] );
		}
		if ( (float)cXY >= required || (float)cXZ >= required || (float)cYZ >= required )
		{
			*outBlocked = true;
		}
	}

	return count;
}

int32_t b3vGeometry_GetBlockOccupancy( const b3vGeometry* geometry, int32_t blockX, int32_t blockY, int32_t blockZ )
{
	if ( geometry == NULL )
	{
		return 0;
	}
	int32_t slot = b3vBlockGrid_Slot( &geometry->grid, blockX, blockY, blockZ );
	return slot >= 0 ? (int32_t)geometry->grid.occupancy[slot] : 0;
}

float b3vGeometry_GetTerrainComplexity( const b3vGeometry* geometry, b3Vec3 localPosition )
{
	if ( geometry == NULL )
	{
		return 0.0f;
	}

	const b3vBlockGrid* grid = &geometry->grid;
	float invH = 1.0f / grid->voxelSize;
	const float g[3] = { localPosition.x * invH, localPosition.y * invH, localPosition.z * invH };
	int32_t block[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		int32_t v;
		if ( GridCoordinate( g[axis], &v ) == false )
		{
			return 0.0f;
		}
		block[axis] = b3vFloorDiv( v, B3V_BLOCK_INTERIOR );
	}

	int32_t minB[3], maxB[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		int32_t wMin = grid->windowMin[axis];
		int32_t wMax = wMin + grid->blockCount[axis] - 1;
		int32_t lo = block[axis] - 1;
		int32_t hi = block[axis] + 1;
		minB[axis] = lo > wMin ? lo : wMin;
		maxB[axis] = hi < wMax ? hi : wMax;
		if ( minB[axis] > maxB[axis] )
		{
			return 0.0f;
		}
	}

	int32_t countX = grid->blockCount[0];
	int32_t countY = grid->blockCount[1];
	int32_t countZ = grid->blockCount[2];
	int32_t sum = 0;
	for ( int32_t bz = minB[2]; bz <= maxB[2]; ++bz )
	{
		int32_t sz = b3vFloorMod( bz, countZ );
		int32_t zOffset = sz * countY;
		for ( int32_t by = minB[1]; by <= maxB[1]; ++by )
		{
			int32_t sy = b3vFloorMod( by, countY );
			int32_t rowOffset = ( sy + zOffset ) * countX;
			for ( int32_t bx = minB[0]; bx <= maxB[0]; ++bx )
			{
				int32_t sx = b3vFloorMod( bx, countX );
				sum += (int32_t)grid->occupancy[sx + rowOffset];
			}
		}
	}
	return (float)sum / (float)( 27 * B3V_BLOCK_OCCLUSION_INTERIOR_COUNT );
}

b3vRayHit b3vGeometry_Raycast( const b3vGeometry* geometry, b3Vec3 localOrigin, b3Vec3 translation )
{
	b3vRayHit result;
	memset( &result, 0, sizeof( result ) );
	if ( geometry == NULL )
	{
		return result;
	}

	float subH = b3vGeometry_GetOcclusionVoxelSize( geometry );
	const float origin[3] = { localOrigin.x / subH, localOrigin.y / subH, localOrigin.z / subH };
	const float direction[3] = { translation.x / subH, translation.y / subH, translation.z / subH };
	int32_t voxel[3];
	int32_t step[3];
	float tMax[3];
	float tDelta[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		if ( GridCoordinate( origin[axis], voxel + axis ) == false || !isfinite( direction[axis] ) )
		{
			return result;
		}

		step[axis] = direction[axis] > 0.0f ? 1 : ( direction[axis] < 0.0f ? -1 : 0 );
		tMax[axis] = FLT_MAX;
		tDelta[axis] = FLT_MAX;
		if ( step[axis] != 0 )
		{
			float face = (float)voxel[axis] + ( step[axis] > 0 ? 1.0f : 0.0f );
			tMax[axis] = ( face - origin[axis] ) / direction[axis];
			tDelta[axis] = fabsf( 1.0f / direction[axis] );
		}
	}

	float fraction = 0.0f;
	b3Vec3 normal = b3Neg( b3Normalize( translation ) );
	for ( int32_t i = 0; i < B3V_MAX_RAY_STEPS; ++i )
	{
		if ( b3vGeometry_IsOccluded( geometry, voxel[0], voxel[1], voxel[2] ) )
		{
			result.hit = true;
			result.fraction = fraction;
			result.point = b3MulAdd( localOrigin, fraction, translation );
			result.normal = normal;
			result.voxelX = voxel[0];
			result.voxelY = voxel[1];
			result.voxelZ = voxel[2];
			return result;
		}

		int32_t axis = tMax[0] <= tMax[1] ? ( tMax[0] <= tMax[2] ? 0 : 2 ) : ( tMax[1] <= tMax[2] ? 1 : 2 );
		fraction = tMax[axis];
		if ( step[axis] == 0 || !( fraction <= 1.0f ) )
		{
			break;
		}
		voxel[axis] += step[axis];
		tMax[axis] += tDelta[axis];

		float components[3] = { 0.0f, 0.0f, 0.0f };
		components[axis] = (float)-step[axis];
		normal.x = components[0];
		normal.y = components[1];
		normal.z = components[2];
	}
	return result;
}

// Views and statistics

b3vGeometryBufferView b3vGeometry_GetBufferView( const b3vGeometry* geometry )
{
	b3vGeometryBufferView view;
	memset( &view, 0, sizeof( view ) );
	if ( geometry == NULL )
	{
		return view;
	}

	const b3vBlockGrid* grid = &geometry->grid;
	view.blockIndexTable = grid->blockIndex;
	view.blockOccupancy = grid->occupancy;
	view.sdfPool = grid->sdfPool;
	view.occlusionPool = grid->occlusionPool;
	view.blockCountX = grid->blockCount[0];
	view.blockCountY = grid->blockCount[1];
	view.blockCountZ = grid->blockCount[2];
	view.blockCapacity = grid->blockCapacity;
	view.windowMinBlockX = grid->windowMin[0];
	view.windowMinBlockY = grid->windowMin[1];
	view.windowMinBlockZ = grid->windowMin[2];
	view.voxelSize = grid->voxelSize;
	view.colliders = geometry->colliders;
	view.colliderCount = geometry->colliderCount;
	return view;
}

b3vGeometryStats b3vGeometry_GetStats( const b3vGeometry* geometry )
{
	b3vGeometryStats stats;
	memset( &stats, 0, sizeof( stats ) );
	if ( geometry == NULL )
	{
		return stats;
	}

	stats = geometry->stats;
	stats.blockCapacity = geometry->grid.blockCapacity;
	stats.allocatedBlocks = geometry->grid.blockCapacity - geometry->grid.freeCount;
	stats.queuedRegions = geometry->queueCount + ( geometry->active.active != 0 ? 1 : 0 );
	stats.colliderCount = geometry->colliderCount;
	stats.byteCount = geometry->byteCount;
	return stats;
}

b3Pos b3vGeometry_GetAnchor( const b3vGeometry* geometry )
{
	return geometry != NULL ? geometry->def.anchor : b3Pos_zero;
}

float b3vGeometry_GetVoxelSize( const b3vGeometry* geometry )
{
	return geometry != NULL ? geometry->grid.voxelSize : 0.0f;
}

// Debug draw

#define COLOR_BLOCK 0x4682B4u
#define COLOR_SURFACE 0x32CD32u
#define COLOR_OCCLUSION 0xCD853Fu
#define COLOR_COLLIDER 0xDAA520u
#define COLOR_QUEUE 0x9370DBu

typedef struct DrawState
{
	const b3vDebugDraw* draw;
	b3Pos anchor;
	b3Vec3 cullCenter;
	int32_t remaining;
} DrawState;

// Consumes one primitive when a sphere of the given radius around p reaches the cull sphere.
static bool TakePrimitive( DrawState* state, b3Vec3 p, float radius )
{
	if ( state->remaining <= 0 || !( b3Length( b3Sub( p, state->cullCenter ) ) <= state->draw->cullRadius + radius ) )
	{
		return false;
	}
	state->remaining -= 1;
	return true;
}

static void DrawBlockBox( DrawState* state, float h, const int32_t block[3], uint32_t color )
{
	float half = 0.5f * (float)B3V_BLOCK_INTERIOR * h;
	b3Vec3 center = { (float)block[0] * 2.0f * half + half, (float)block[1] * 2.0f * half + half,
					  (float)block[2] * 2.0f * half + half };
	b3Vec3 extents = { half, half, half };
	if ( state->draw->drawBoxFcn != NULL && TakePrimitive( state, center, b3Length( extents ) ) )
	{
		state->draw->drawBoxFcn( b3vToWorld( state->anchor, center ), b3Quat_identity, extents, color, state->draw->context );
	}
}

static void DrawSurfacePoints( DrawState* state, const b3vBlockGrid* grid, int32_t pool, const int32_t block[3] )
{
	float h = grid->voxelSize;
	const uint8_t* codes = grid->sdfPool + (size_t)pool * B3V_BLOCK_SAMPLE_COUNT;
	for ( int32_t j = 0; j < B3V_BLOCK_INTERIOR_COUNT; ++j )
	{
		int32_t lx = j % 7, ly = ( j / 7 ) % 7, lz = j / 49;
		uint8_t code = codes[b3vBlockSampleIndex( lx, ly, lz )];
		if ( code < 120u || code > 136u )
		{
			continue;
		}

		b3Vec3 p = { (float)( block[0] * 7 + lx ) * h, (float)( block[1] * 7 + ly ) * h, (float)( block[2] * 7 + lz ) * h };
		if ( TakePrimitive( state, p, 0.0f ) )
		{
			state->draw->drawPointFcn( b3vToWorld( state->anchor, p ), 4.0f, COLOR_SURFACE, state->draw->context );
		}
	}
}

static void DrawOcclusionPoints( DrawState* state, const b3vBlockGrid* grid, int32_t pool, const int32_t block[3] )
{
	float subH = grid->voxelSize / (float)B3V_OCCLUSION_SUBDIV;
	const uint64_t* words = grid->occlusionPool + (size_t)pool * B3V_BLOCK_OCCLUSION_WORDS;
	for ( int32_t j = 0; j < B3V_BLOCK_OCCLUSION_INTERIOR_COUNT; ++j )
	{
		int32_t ox = j % 14, oy = ( j / 14 ) % 14, oz = j / 196;
		if ( ( ( b3vBlockOcclusionRow( words, oy, oz ) >> ox ) & 1u ) == 0u )
		{
			continue;
		}

		b3Vec3 p = { ( (float)( block[0] * B3V_BLOCK_OCCLUSION_INTERIOR + ox ) + 0.5f ) * subH,
					 ( (float)( block[1] * B3V_BLOCK_OCCLUSION_INTERIOR + oy ) + 0.5f ) * subH,
					 ( (float)( block[2] * B3V_BLOCK_OCCLUSION_INTERIOR + oz ) + 0.5f ) * subH };
		if ( TakePrimitive( state, p, 0.0f ) )
		{
			state->draw->drawPointFcn( b3vToWorld( state->anchor, p ), 3.0f, COLOR_OCCLUSION, state->draw->context );
		}
	}
}

static void DrawBlockPoints( DrawState* state, const b3vBlockGrid* grid, int32_t pool, const int32_t block[3] )
{
	if ( state->draw->drawPointFcn == NULL )
	{
		return;
	}
	if ( ( state->draw->flags & B3V_DRAW_SDF_SURFACE ) != 0u )
	{
		DrawSurfacePoints( state, grid, pool, block );
	}
	if ( ( state->draw->flags & B3V_DRAW_OCCLUSION ) != 0u )
	{
		DrawOcclusionPoints( state, grid, pool, block );
	}
}

static void DrawCollider( DrawState* state, const b3vDynamicCollider* collider )
{
	const b3vDebugDraw* draw = state->draw;
	b3AABB box = b3vColliderBounds( collider );
	float radius = 0.5f * b3Length( b3Sub( box.upperBound, box.lowerBound ) );
	b3Pos center = b3vToWorld( state->anchor, collider->center );

	switch ( (b3vColliderType)collider->type )
	{
		case b3v_colliderSphere:
			if ( draw->drawSphereFcn != NULL && TakePrimitive( state, collider->center, radius ) )
			{
				draw->drawSphereFcn( center, collider->halfExtents.x, COLOR_COLLIDER, draw->context );
			}
			break;

		case b3v_colliderCapsule:
			if ( draw->drawCapsuleFcn != NULL && TakePrimitive( state, collider->center, radius ) )
			{
				b3Vec3 axis = { 0.0f, collider->halfExtents.y, 0.0f };
				axis = b3RotateVector( collider->rotation, axis );
				draw->drawCapsuleFcn( b3vToWorld( state->anchor, b3Sub( collider->center, axis ) ),
									  b3vToWorld( state->anchor, b3Add( collider->center, axis ) ), collider->halfExtents.x,
									  COLOR_COLLIDER, draw->context );
			}
			break;

		case b3v_colliderBox:
			if ( draw->drawBoxFcn != NULL && TakePrimitive( state, collider->center, radius ) )
			{
				draw->drawBoxFcn( center, collider->rotation, collider->halfExtents, COLOR_COLLIDER, draw->context );
			}
			break;

		case b3v_colliderTypeCount:
		default:
			break;
	}
}

void b3vGeometry_Draw( const b3vGeometry* geometry, const b3vDebugDraw* draw )
{
	if ( geometry == NULL || draw == NULL )
	{
		return;
	}

	const b3vBlockGrid* grid = &geometry->grid;
	DrawState state = { draw, geometry->def.anchor, b3vToLocal( geometry->def.anchor, draw->cullCenter ), draw->maxPrimitives };

	if ( ( draw->flags & ( B3V_DRAW_GEOMETRY_BLOCKS | B3V_DRAW_SDF_SURFACE | B3V_DRAW_OCCLUSION ) ) != 0u )
	{
		float blockRadius = (float)B3V_BLOCK_INTERIOR * grid->voxelSize * 0.8660254f;
		for ( int32_t s = 0; s < grid->slotCount && state.remaining > 0; ++s )
		{
			int32_t pool = grid->blockIndex[s];
			if ( pool == B3V_NULL_BLOCK )
			{
				continue;
			}
			int32_t block[3];
			b3vBlockGrid_SlotBlock( grid, s, block );
			if ( ( draw->flags & B3V_DRAW_GEOMETRY_BLOCKS ) != 0u )
			{
				DrawBlockBox( &state, grid->voxelSize, block, COLOR_BLOCK );
			}

			float side = (float)B3V_BLOCK_INTERIOR * grid->voxelSize;
			b3Vec3 center = { ( (float)block[0] + 0.5f ) * side, ( (float)block[1] + 0.5f ) * side,
							  ( (float)block[2] + 0.5f ) * side };
			if ( ( draw->flags & ( B3V_DRAW_SDF_SURFACE | B3V_DRAW_OCCLUSION ) ) != 0u &&
				 b3Length( b3Sub( center, state.cullCenter ) ) <= draw->cullRadius + blockRadius )
			{
				DrawBlockPoints( &state, grid, pool, block );
			}
		}
	}

	if ( ( draw->flags & B3V_DRAW_BUILD_QUEUE ) != 0u )
	{
		if ( geometry->active.active != 0 )
		{
			const int32_t block[3] = { geometry->active.blockX, geometry->active.blockY, geometry->active.blockZ };
			DrawBlockBox( &state, grid->voxelSize, block, COLOR_QUEUE );
		}
		for ( int32_t i = 0; i < geometry->queueCount && state.remaining > 0; ++i )
		{
			int32_t block[3];
			b3vBlockGrid_SlotBlock( grid, geometry->queue[( geometry->queueHead + i ) % grid->slotCount], block );
			DrawBlockBox( &state, grid->voxelSize, block, COLOR_QUEUE );
		}
	}

	if ( ( draw->flags & B3V_DRAW_COLLIDERS ) != 0u )
	{
		for ( int32_t i = 0; i < geometry->colliderCount; ++i )
		{
			DrawCollider( &state, geometry->colliders + i );
		}
	}
}

uint64_t b3vGeometry_GetStaticRevision( const b3vGeometry* geometry )
{
	return geometry != NULL ? geometry->staticRevision : 0;
}
