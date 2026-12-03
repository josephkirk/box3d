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

// Candidates closer than this in voxels are ties, decided by face alignment.
#define DISTANCE_TIE 1e-5f

// Window slots

static int32_t ToroidalSlot( const b3vBlockGrid* grid, int32_t blockX, int32_t blockY, int32_t blockZ )
{
	int32_t sx = b3vFloorMod( blockX, grid->blockCount[0] );
	int32_t sy = b3vFloorMod( blockY, grid->blockCount[1] );
	int32_t sz = b3vFloorMod( blockZ, grid->blockCount[2] );
	return sx + grid->blockCount[0] * ( sy + grid->blockCount[1] * sz );
}

static bool InRange( int32_t value, int32_t lower, int32_t count )
{
	int64_t offset = (int64_t)value - (int64_t)lower;
	return offset >= 0 && offset < count;
}

int32_t b3vBlockGrid_Slot( const b3vBlockGrid* grid, int32_t blockX, int32_t blockY, int32_t blockZ )
{
	if ( InRange( blockX, grid->windowMin[0], grid->blockCount[0] ) == false ||
		 InRange( blockY, grid->windowMin[1], grid->blockCount[1] ) == false ||
		 InRange( blockZ, grid->windowMin[2], grid->blockCount[2] ) == false )
	{
		return -1;
	}
	return ToroidalSlot( grid, blockX, blockY, blockZ );
}

void b3vBlockGrid_SlotBlock( const b3vBlockGrid* grid, int32_t slot, int32_t block[3] )
{
	int32_t s[3];
	s[0] = slot % grid->blockCount[0];
	s[1] = ( slot / grid->blockCount[0] ) % grid->blockCount[1];
	s[2] = slot / ( grid->blockCount[0] * grid->blockCount[1] );
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		block[axis] = grid->windowMin[axis] + b3vFloorMod( s[axis] - grid->windowMin[axis], grid->blockCount[axis] );
	}
}

void b3vBlockGrid_Release( b3vBlockGrid* grid, int32_t slot )
{
	int32_t pool = grid->blockIndex[slot];
	B3V_ASSERT( pool != B3V_NULL_BLOCK && grid->freeCount < grid->blockCapacity );
	grid->freeList[grid->freeCount++] = pool;
	grid->blockIndex[slot] = B3V_NULL_BLOCK;
	grid->occupancy[slot] = 0u;
}

// Halos of a block and of its 7 lower neighbors read its interior. Slots are marked without a window test:
// after a scroll the slot of a departed neighbor is held by a block on the other side of the window.
void b3vBlockGrid_MarkHaloDependents( b3vBlockGrid* grid, int32_t blockX, int32_t blockY, int32_t blockZ )
{
	for ( int32_t e = 0; e < 8; ++e )
	{
		int32_t slot = ToroidalSlot( grid, blockX - ( e & 1 ), blockY - ( ( e >> 1 ) & 1 ), blockZ - ( e >> 2 ) );
		b3vSetBit( &grid->haloDirty, slot );
	}
}

// Packed triangle references

void b3vDecodeTriRefBarycentric( b3vPackedTriRef ref, int32_t corners[3][3], int32_t* scale )
{
	uint32_t depth = b3vTriRefDepth( ref );
	B3V_ASSERT( depth <= B3V_MAX_SUBDIV_DEPTH );
	depth = depth < B3V_MAX_SUBDIV_DEPTH ? depth : B3V_MAX_SUBDIV_DEPTH;

	int32_t s = (int32_t)( 1u << depth );
	for ( int32_t i = 0; i < 3; ++i )
	{
		for ( int32_t w = 0; w < 3; ++w )
		{
			corners[i][w] = i == w ? s : 0;
		}
	}

	for ( uint32_t level = 1; level <= depth; ++level )
	{
		// Rows: A, B, C, mAB, mBC, mCA. Midpoints are exact while level stays within depth.
		int32_t points[6][3];
		for ( int32_t w = 0; w < 3; ++w )
		{
			for ( int32_t e = 0; e < 3; ++e )
			{
				points[e][w] = corners[e][w];
				points[3 + e][w] = ( corners[e][w] + corners[( e + 1 ) % 3][w] ) / 2;
			}
		}

		// Child order: corner A, corner B, corner C, center.
		static const uint8_t children[4][3] = { { 0, 3, 5 }, { 3, 1, 4 }, { 5, 4, 2 }, { 4, 5, 3 } };
		const uint8_t* child = children[b3vTriRefChildCode( ref, level )];
		for ( int32_t i = 0; i < 3; ++i )
		{
			memcpy( corners[i], points[child[i]], sizeof( points[0] ) );
		}
	}

	*scale = s;
}

b3vTriangle b3vDecodeTriRef( b3vPackedTriRef ref, const b3vTriangle* source )
{
	int32_t corners[3][3];
	int32_t scale;
	b3vDecodeTriRefBarycentric( ref, corners, &scale );

	b3Vec3 vertices[3];
	for ( int32_t i = 0; i < 3; ++i )
	{
		float fa = (float)corners[i][0] / (float)scale;
		float fb = (float)corners[i][1] / (float)scale;
		float fc = (float)corners[i][2] / (float)scale;
		vertices[i].x = ( fa * source->a.x + fb * source->b.x ) + fc * source->c.x;
		vertices[i].y = ( fa * source->a.y + fb * source->b.y ) + fc * source->c.y;
		vertices[i].z = ( fa * source->a.z + fb * source->b.z ) + fc * source->c.z;
	}

	b3vTriangle triangle = { vertices[0], vertices[1], vertices[2] };
	return triangle;
}

// Rasterization

typedef struct SampleRange
{
	int32_t first[3];
	int32_t last[3];
} SampleRange;

// Interior samples of the region at lattice point lo that lie in the triangle box grown by the band.
// Returns the sample count, zero when the box misses the region.
static int32_t ClipSampleRange( const b3vTriangle* tri, const int32_t lo[3], float h, SampleRange* range )
{
	b3Vec3 lowerBound = b3Min( tri->a, b3Min( tri->b, tri->c ) );
	b3Vec3 upperBound = b3Max( tri->a, b3Max( tri->b, tri->c ) );
	const float lower[3] = { lowerBound.x, lowerBound.y, lowerBound.z };
	const float upper[3] = { upperBound.x, upperBound.y, upperBound.z };
	float pad = B3V_SDF_BAND_VOXELS * h;

	int32_t count = 1;
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		float boxLower = lower[axis] - pad;
		float boxUpper = upper[axis] + pad;
		// Phrased so that a NaN vertex culls the triangle before any integer conversion.
		bool overlap = boxUpper >= (float)lo[axis] * h && boxLower <= (float)( lo[axis] + 6 ) * h;
		if ( overlap == false )
		{
			return 0;
		}
		range->first[axis] = (int32_t)b3vClampFloat( ceilf( boxLower / h ) - (float)lo[axis], 0.0f, 7.0f );
		range->last[axis] = (int32_t)b3vClampFloat( floorf( boxUpper / h ) - (float)lo[axis], -1.0f, 6.0f );
		count *= b3vMaxInt( range->last[axis] - range->first[axis] + 1, 0 );
	}
	return count;
}

static void RasterizeLeaf( const b3vTriangle* tri, const int32_t lo[3], float h, const SampleRange* range, float* scratch )
{
	b3Vec3 ab = b3Sub( tri->b, tri->a );
	b3Vec3 ac = b3Sub( tri->c, tri->a );
	b3Vec3 n = b3Cross( ab, ac );
	float areaSquared = b3LengthSquared( n );
	float edgeSquared = b3vMaxFloat( b3LengthSquared( ab ),
									 b3vMaxFloat( b3LengthSquared( ac ), b3LengthSquared( b3Sub( tri->c, tri->b ) ) ) );
	bool degenerate = areaSquared <= 1e-12f * edgeSquared * edgeSquared;
	float normalLength = sqrtf( areaSquared );

	for ( int32_t lz = range->first[2]; lz <= range->last[2]; ++lz )
	{
		for ( int32_t ly = range->first[1]; ly <= range->last[1]; ++ly )
		{
			for ( int32_t lx = range->first[0]; lx <= range->last[0]; ++lx )
			{
				b3Vec3 p = { (float)( lo[0] + lx ) * h, (float)( lo[1] + ly ) * h, (float)( lo[2] + lz ) * h };
				b3Vec3 dv = b3Sub( p, b3vClosestPointOnTriangle( p, tri->a, tri->b, tri->c ) );
				float length = b3Length( dv );
				float distance = length / h;
				if ( !( distance < B3V_SDF_BAND_VOXELS ) )
				{
					continue;
				}

				// A degenerate triangle has no front side, so it reads as outside.
				float signedDistance = distance;
				float alignment = 0.0f;
				if ( degenerate == false )
				{
					float side = b3Dot( dv, n );
					signedDistance = side >= 0.0f ? distance : -distance;
					alignment = distance > 1e-6f ? fabsf( side ) / ( normalLength * length ) : 1.0f;
				}

				// At shared edges and vertices the most face-like candidate decides the sign.
				float* sample = scratch + 2 * ( ( lz * 7 + ly ) * 7 + lx );
				float difference = distance - fabsf( sample[0] );
				if ( difference < -DISTANCE_TIE || ( fabsf( difference ) <= DISTANCE_TIE && alignment > sample[1] ) )
				{
					sample[0] = signedDistance;
					sample[1] = alignment;
				}
			}
		}
	}
}

static void ClipOcclusionRange( const b3vTriangle* tri, const int32_t lo[3], float subH, float radius, SampleRange* range )
{
	b3Vec3 lowerBound = b3Min( tri->a, b3Min( tri->b, tri->c ) );
	b3Vec3 upperBound = b3Max( tri->a, b3Max( tri->b, tri->c ) );
	const float lower[3] = { lowerBound.x, lowerBound.y, lowerBound.z };
	const float upper[3] = { upperBound.x, upperBound.y, upperBound.z };
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		float base = (float)( B3V_OCCLUSION_SUBDIV * lo[axis] ) + 0.5f;
		float first = ceilf( ( lower[axis] - radius ) / subH - base );
		float last = floorf( ( upper[axis] + radius ) / subH - base );
		range->first[axis] = (int32_t)b3vClampFloat( first, 0.0f, (float)B3V_BLOCK_OCCLUSION_INTERIOR );
		range->last[axis] = (int32_t)b3vClampFloat( last, -1.0f, (float)( B3V_BLOCK_OCCLUSION_INTERIOR - 1 ) );
	}
}

static void MarkLeafOcclusion( const b3vTriangle* tri, const int32_t lo[3], float h, uint64_t* words )
{
	float subH = h / (float)B3V_OCCLUSION_SUBDIV;
	float radius = 0.5f * subH * 1.7320508f;
	float radiusSquared = radius * radius;
	SampleRange range;
	ClipOcclusionRange( tri, lo, subH, radius, &range );

	b3Vec3 n = b3Cross( b3Sub( tri->b, tri->a ), b3Sub( tri->c, tri->a ) );
	float planeLimit = 1.001f * radiusSquared * b3LengthSquared( n );

	for ( int32_t oz = range.first[2]; oz <= range.last[2]; ++oz )
	{
		for ( int32_t oy = range.first[1]; oy <= range.last[1]; ++oy )
		{
			for ( int32_t ox = range.first[0]; ox <= range.last[0]; ++ox )
			{
				int32_t bit = b3vBlockOcclusionBitIndex( ox, oy, oz );
				uint64_t mask = (uint64_t)1 << ( bit & 63 );
				if ( ( words[bit >> 6] & mask ) != 0u )
				{
					continue;
				}

				b3Vec3 p = { ( (float)( B3V_OCCLUSION_SUBDIV * lo[0] + ox ) + 0.5f ) * subH,
							 ( (float)( B3V_OCCLUSION_SUBDIV * lo[1] + oy ) + 0.5f ) * subH,
							 ( (float)( B3V_OCCLUSION_SUBDIV * lo[2] + oz ) + 0.5f ) * subH };
				float side = b3Dot( b3Sub( p, tri->a ), n );
				if ( side * side > planeLimit )
				{
					continue;
				}

				b3Vec3 closest = b3vClosestPointOnTriangle( p, tri->a, tri->b, tri->c );
				if ( b3LengthSquared( b3Sub( p, closest ) ) <= radiusSquared )
				{
					words[bit >> 6] |= mask;
				}
			}
		}
	}
}

typedef struct RasterCounter
{
	int64_t samples;
	int32_t leaves;
} RasterCounter;

typedef struct RasterContext
{
	const b3vBlockGrid* grid;
	const b3vRasterFrame* frame;
	RasterCounter counters[B3V_MAX_WORKERS];
} RasterContext;

static float* RegionScratch( const b3vRasterFrame* frame, int32_t regionIndex )
{
	if ( ( frame->regions[regionIndex].flags & B3V_REGION_ACTIVE_SCRATCH ) != 0 )
	{
		return frame->activeScratch;
	}
	return frame->regionScratch + (size_t)regionIndex * B3V_SCRATCH_FLOATS;
}

// Largest axis extent of the triangle box without the band.
static float MaxExtent( const b3vTriangle* tri )
{
	b3Vec3 lo = b3Min( tri->a, b3Min( tri->b, tri->c ) );
	b3Vec3 hi = b3Max( tri->a, b3Max( tri->b, tri->c ) );
	return b3vMaxFloat( hi.x - lo.x, b3vMaxFloat( hi.y - lo.y, hi.z - lo.z ) );
}

static uint64_t* RegionOcclusion( const b3vRasterFrame* frame, int32_t regionIndex )
{
	if ( ( frame->regions[regionIndex].flags & B3V_REGION_ACTIVE_SCRATCH ) != 0 )
	{
		return frame->activeOcclusion;
	}
	return frame->regionOcclusion + (size_t)regionIndex * B3V_BLOCK_OCCLUSION_WORDS;
}

static void RasterizeRef( const b3vRasterFrame* frame, b3vPackedTriRef root, const int32_t lo[3], float h, float* scratch,
						  uint64_t* occlusion, RasterCounter* counter )
{
	b3vPackedTriRef stack[3 * B3V_MAX_SUBDIV_DEPTH + 1];
	int32_t top = 0;
	stack[top++] = root;

	while ( top > 0 )
	{
		b3vPackedTriRef ref = stack[--top];
		b3vTriangle tri = b3vDecodeTriRef( ref, frame->staging + ref.triIndex );
		SampleRange range;
		int32_t count = ClipSampleRange( &tri, lo, h, &range );
		if ( count == 0 )
		{
			continue;
		}

		if ( count > frame->sampleThreshold && (int32_t)b3vTriRefDepth( ref ) < frame->maxDepth &&
			 MaxExtent( &tri ) > B3V_SDF_BAND_VOXELS * h )
		{
			for ( int32_t code = 3; code >= 0; --code )
			{
				stack[top++] = b3vTriRefChild( ref, (uint32_t)code );
			}
			continue;
		}

		RasterizeLeaf( &tri, lo, h, &range, scratch );
		MarkLeafOcclusion( &tri, lo, h, occlusion );
		counter->samples += count;
		counter->leaves += 1;
	}
}

static void RasterizeRegions( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	RasterContext* context = (RasterContext*)taskContext;
	const b3vRasterFrame* frame = context->frame;
	B3V_ASSERT( 0 <= workerIndex && workerIndex < B3V_MAX_WORKERS );

	for ( int32_t r = startIndex; r < endIndex; ++r )
	{
		const b3vFrameRegion* region = frame->regions + r;
		float* scratch = RegionScratch( frame, r );
		uint64_t* occlusion = RegionOcclusion( frame, r );
		if ( ( region->flags & B3V_REGION_FIRST_SLICE ) != 0 )
		{
			memset( occlusion, 0, B3V_BLOCK_OCCLUSION_WORDS * sizeof( uint64_t ) );
			for ( int32_t j = 0; j < B3V_BLOCK_INTERIOR_COUNT; ++j )
			{
				scratch[2 * j] = FLT_MAX;
				scratch[2 * j + 1] = 0.0f;
			}
		}

		int32_t block[3];
		b3vBlockGrid_SlotBlock( context->grid, region->slot, block );
		const int32_t lo[3] = { block[0] * B3V_BLOCK_INTERIOR, block[1] * B3V_BLOCK_INTERIOR, block[2] * B3V_BLOCK_INTERIOR };

		for ( int32_t t = 0; t < region->triCount; ++t )
		{
			RasterizeRef( frame, frame->rootRefs[region->triStart + t], lo, context->grid->voxelSize, scratch, occlusion,
						  context->counters + workerIndex );
		}
	}
}

void b3vBlockGrid_Rasterize( const b3vBlockGrid* grid, b3vRasterFrame* frame, const b3vTaskSystem* taskSystem )
{
	RasterContext context;
	memset( &context, 0, sizeof( context ) );
	context.grid = grid;
	context.frame = frame;
	b3vRunParallelFor( taskSystem, RasterizeRegions, frame->regionCount, 1, &context );

	frame->samples = 0;
	frame->leaves = 0;
	for ( int32_t i = 0; i < B3V_MAX_WORKERS; ++i )
	{
		frame->samples += context.counters[i].samples;
		frame->leaves += context.counters[i].leaves;
	}
}

// Commit

static bool IsTouched( const float* scratch )
{
	for ( int32_t j = 0; j < B3V_BLOCK_INTERIOR_COUNT; ++j )
	{
		if ( scratch[2 * j] != FLT_MAX )
		{
			return true;
		}
	}
	return false;
}

static void WriteInterior( b3vBlockGrid* grid, int32_t slot, int32_t pool, const float* scratch, const uint64_t* occlusion )
{
	uint8_t* codes = grid->sdfPool + (size_t)pool * B3V_BLOCK_SAMPLE_COUNT;
	uint64_t* words = grid->occlusionPool + (size_t)pool * B3V_BLOCK_OCCLUSION_WORDS;

	for ( int32_t lz = 0; lz < B3V_BLOCK_INTERIOR; ++lz )
	{
		for ( int32_t ly = 0; ly < B3V_BLOCK_INTERIOR; ++ly )
		{
			for ( int32_t lx = 0; lx < B3V_BLOCK_INTERIOR; ++lx )
			{
				float distance = scratch[2 * ( ( lz * 7 + ly ) * 7 + lx )];
				uint8_t code = distance == FLT_MAX ? (uint8_t)B3V_SDF_UNSET : b3vEncodeSdf( distance );
				codes[b3vBlockSampleIndex( lx, ly, lz )] = code;
			}
		}
	}

	int32_t occupied = 0;
	for ( int32_t w = 0; w < B3V_BLOCK_OCCLUSION_WORDS; ++w )
	{
		words[w] = occlusion[w];
		occupied += b3vPopCount64( occlusion[w] );
	}

	grid->meta[pool].occupiedCount = (uint16_t)occupied;
	grid->occupancy[slot] = (uint16_t)occupied;
}

int32_t b3vBlockGrid_Commit( b3vBlockGrid* grid, const b3vRasterFrame* frame )
{
	int32_t overflows = 0;
	for ( int32_t r = 0; r < frame->regionCount; ++r )
	{
		const b3vFrameRegion* region = frame->regions + r;
		if ( ( region->flags & B3V_REGION_FINAL_SLICE ) == 0 )
		{
			continue;
		}

		const float* scratch = RegionScratch( frame, r );
		int32_t slot = region->slot;
		int32_t block[3];
		b3vBlockGrid_SlotBlock( grid, slot, block );
		int32_t pool = grid->blockIndex[slot];

		if ( IsTouched( scratch ) == false )
		{
			if ( pool != B3V_NULL_BLOCK )
			{
				b3vBlockGrid_Release( grid, slot );
				b3vBlockGrid_MarkHaloDependents( grid, block[0], block[1], block[2] );
			}
			continue;
		}

		if ( pool == B3V_NULL_BLOCK )
		{
			if ( grid->freeCount == 0 )
			{
				overflows += 1;
				continue;
			}
			pool = grid->freeList[--grid->freeCount];
			grid->blockIndex[slot] = pool;
			memset( grid->sdfPool + (size_t)pool * B3V_BLOCK_SAMPLE_COUNT, 0, B3V_BLOCK_SAMPLE_COUNT );
			memset( grid->occlusionPool + (size_t)pool * B3V_BLOCK_OCCLUSION_WORDS, 0,
					B3V_BLOCK_OCCLUSION_WORDS * sizeof( uint64_t ) );
			b3vBlockMeta meta = { block[0], block[1], block[2], 0u, 0u };
			grid->meta[pool] = meta;
		}

		WriteInterior( grid, slot, pool, scratch, RegionOcclusion( frame, r ) );
		b3vBlockGrid_MarkHaloDependents( grid, block[0], block[1], block[2] );
	}
	return overflows;
}

static int32_t BlockColor( const b3vBlockMeta* meta )
{
	return ( meta->blockX & 1 ) | ( ( meta->blockY & 1 ) << 1 ) | ( ( meta->blockZ & 1 ) << 2 );
}

static void CopySdfHalo( uint8_t* codes, const uint8_t* const neighbors[8] )
{
	for ( int32_t lz = 0; lz < B3V_BLOCK_SIZE; ++lz )
	{
		for ( int32_t ly = 0; ly < B3V_BLOCK_SIZE; ++ly )
		{
			int32_t first = ( ly == 7 || lz == 7 ) ? 0 : 7;
			for ( int32_t lx = first; lx < B3V_BLOCK_SIZE; ++lx )
			{
				int32_t ex = lx == 7, ey = ly == 7, ez = lz == 7;
				const uint8_t* source = neighbors[ex + 2 * ey + 4 * ez];
				uint8_t code = source != NULL ? source[b3vBlockSampleIndex( lx - 7 * ex, ly - 7 * ey, lz - 7 * ez )]
											  : (uint8_t)B3V_SDF_UNSET;
				codes[b3vBlockSampleIndex( lx, ly, lz )] = code;
			}
		}
	}
}

static void CopyOcclusionHalo( uint64_t* words, const uint64_t* const neighbors[8] )
{
	for ( int32_t oz = 0; oz < B3V_BLOCK_OCCLUSION_SIZE; ++oz )
	{
		int32_t ez = oz >= B3V_OCCLUSION_HALO_START;
		int32_t sz = oz - ez * B3V_BLOCK_OCCLUSION_INTERIOR;
		for ( int32_t oy = 0; oy < B3V_BLOCK_OCCLUSION_SIZE; ++oy )
		{
			int32_t ey = oy >= B3V_OCCLUSION_HALO_START;
			int32_t sy = oy - ey * B3V_BLOCK_OCCLUSION_INTERIOR;
			const uint64_t* base = ( ey | ez ) != 0 ? neighbors[2 * ey + 4 * ez] : words;
			const uint64_t* side = neighbors[1 + 2 * ey + 4 * ez];
			uint32_t low = base != NULL ? b3vBlockOcclusionRow( base, sy, sz ) & 0x3FFFu : 0u;
			uint32_t high = side != NULL ? b3vBlockOcclusionRow( side, sy, sz ) & 0x3u : 0u;
			uint64_t row = (uint64_t)( low | ( high << B3V_OCCLUSION_HALO_START ) );
			int32_t bit = b3vBlockOcclusionBitIndex( 0, oy, oz );
			words[bit >> 6] = ( words[bit >> 6] & ~( (uint64_t)0xFFFF << ( bit & 63 ) ) ) | ( row << ( bit & 63 ) );
		}
	}
}

static void CopyHalos( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	b3vBlockGrid* grid = (b3vBlockGrid*)taskContext;

	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		int32_t pool = grid->blockIndex[grid->haloWorklist[i]];
		const b3vBlockMeta* meta = grid->meta + pool;

		const uint8_t* codes[8] = { NULL };
		const uint64_t* words[8] = { NULL };
		for ( int32_t e = 1; e < 8; ++e )
		{
			int32_t slot = b3vBlockGrid_Slot( grid, meta->blockX + ( e & 1 ), meta->blockY + ( ( e >> 1 ) & 1 ),
											  meta->blockZ + ( e >> 2 ) );
			if ( slot >= 0 && grid->blockIndex[slot] != B3V_NULL_BLOCK )
			{
				codes[e] = grid->sdfPool + (size_t)grid->blockIndex[slot] * B3V_BLOCK_SAMPLE_COUNT;
				words[e] = grid->occlusionPool + (size_t)grid->blockIndex[slot] * B3V_BLOCK_OCCLUSION_WORDS;
			}
		}

		CopySdfHalo( grid->sdfPool + (size_t)pool * B3V_BLOCK_SAMPLE_COUNT, codes );
		CopyOcclusionHalo( grid->occlusionPool + (size_t)pool * B3V_BLOCK_OCCLUSION_WORDS, words );
	}
}

static int32_t CollectHaloWork( b3vBlockGrid* grid, int32_t color )
{
	int32_t count = 0;
	for ( int32_t w = 0; w < grid->haloDirty.wordCount; ++w )
	{
		uint64_t word = grid->haloDirty.bits[w];
		for ( int32_t b = 0; word != 0u; ++b, word >>= 1 )
		{
			if ( ( word & 1u ) == 0u )
			{
				continue;
			}
			int32_t pool = grid->blockIndex[64 * w + b];
			if ( pool != B3V_NULL_BLOCK && BlockColor( grid->meta + pool ) == color )
			{
				grid->haloWorklist[count++] = 64 * w + b;
			}
		}
	}
	return count;
}

void b3vBlockGrid_UpdateHalos( b3vBlockGrid* grid, const b3vTaskSystem* taskSystem )
{
	for ( int32_t color = 0; color < 8; ++color )
	{
		int32_t count = CollectHaloWork( grid, color );
		b3vRunParallelFor( taskSystem, CopyHalos, count, 4, grid );
	}
	b3vClearBitSet( &grid->haloDirty );
}
