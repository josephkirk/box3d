// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

// The Geometry header comes first so that G15 proves it is self contained and pulls no higher module.
#include "box3d_vortexel/vortexel_geometry.h"

#if defined( B3V_TURBULENCE_HEADER ) || defined( B3V_THERMAL_HEADER ) || defined( B3V_PHYSICS_HEADER ) ||                          \
	defined( B3V_BRIDGE_HEADER )
#error "vortexel_geometry.h must not include a higher Vortexel header"
#endif

#include "vortexel_internal.h"
#include "vortexel_test_helpers.h"
#include "vortexel_test_macros.h"

#include <stdlib.h>
#include <string.h>

int VortexelGeometryTest( void );

// Fixtures

#define MAX_LIST_TRIANGLES 1024

// Serves a fixed triangle array with the cursor contract of b3vTriangleProviderFcn.
typedef struct ListContext
{
	b3vTriangle triangles[MAX_LIST_TRIANGLES];
	int32_t count;
} ListContext;

static bool TriangleOverlaps( const b3vTriangle* t, b3AABB box )
{
	b3Vec3 lower = b3Min( t->a, b3Min( t->b, t->c ) );
	b3Vec3 upper = b3Max( t->a, b3Max( t->b, t->c ) );
	return lower.x <= box.upperBound.x && box.lowerBound.x <= upper.x && lower.y <= box.upperBound.y &&
		   box.lowerBound.y <= upper.y && lower.z <= box.upperBound.z && box.lowerBound.z <= upper.z;
}

static int32_t ListProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
							 void* context )
{
	const ListContext* list = (const ListContext*)context;
	int32_t index = cursor->sourceRevision == 0u ? 0 : (int32_t)cursor->state[0];
	bool pending = index < list->count;
	if ( cursor->workBudget < 1 || ( pending && ( cursor->workBudget < 2 || capacity < 1 ) ) )
	{
		cursor->workSpent = 0;
		return 0;
	}

	int32_t spent = 1;
	int32_t written = 0;
	while ( index < list->count && spent < cursor->workBudget && written < capacity )
	{
		if ( TriangleOverlaps( list->triangles + index, localBounds ) )
		{
			triangles[written++] = list->triangles[index];
		}
		index += 1;
		spent += 1;
	}

	cursor->state[0] = (uint64_t)index;
	cursor->sourceRevision = 1u;
	cursor->workSpent = spent;
	cursor->done = index >= list->count;
	return written;
}

static void AddTriangle( ListContext* list, b3Vec3 a, b3Vec3 b, b3Vec3 c )
{
	B3V_ASSERT( list->count < MAX_LIST_TRIANGLES );
	b3vTriangle t = { a, b, c };
	list->triangles[list->count++] = t;
}

// Two triangles with winding p0, p1, p2, p3.
static void AddQuad( ListContext* list, b3Vec3 p0, b3Vec3 p1, b3Vec3 p2, b3Vec3 p3 )
{
	AddTriangle( list, p0, p1, p2 );
	AddTriangle( list, p0, p2, p3 );
}

static b3Vec3 Vec( float x, float y, float z )
{
	b3Vec3 v = { x, y, z };
	return v;
}

static b3Pos Focus( float x, float y, float z )
{
	return b3vVec3ToPos( Vec( x, y, z ) );
}

static b3vGeometryDef MakeDef( b3vTriangleProviderFcn* provider, void* context, int32_t nx, int32_t ny, int32_t nz,
							   int32_t blockCapacity )
{
	b3vGeometryDef def = b3vDefaultGeometryDef();
	def.voxelCountX = nx;
	def.voxelCountY = ny;
	def.voxelCountZ = nz;
	def.blockCapacity = blockCapacity;
	def.triangleProvider = provider;
	def.triangleProviderContext = context;
	return def;
}

static int32_t SlotCount( b3vGeometryBufferView view )
{
	return view.blockCountX * view.blockCountY * view.blockCountZ;
}

// Absolute block coordinate held by a slot of the current window.
static void SlotBlock( b3vGeometryBufferView view, int32_t slot, int32_t* bx, int32_t* by, int32_t* bz )
{
	int32_t sx = slot % view.blockCountX;
	int32_t sy = ( slot / view.blockCountX ) % view.blockCountY;
	int32_t sz = slot / ( view.blockCountX * view.blockCountY );
	*bx = view.windowMinBlockX + b3vFloorMod( sx - view.windowMinBlockX, view.blockCountX );
	*by = view.windowMinBlockY + b3vFloorMod( sy - view.windowMinBlockY, view.blockCountY );
	*bz = view.windowMinBlockZ + b3vFloorMod( sz - view.windowMinBlockZ, view.blockCountZ );
}

// Pool index of an absolute block, or B3V_NULL_BLOCK when outside the window or unallocated.
static int32_t PoolIndex( b3vGeometryBufferView view, int32_t bx, int32_t by, int32_t bz )
{
	if ( bx < view.windowMinBlockX || bx >= view.windowMinBlockX + view.blockCountX || by < view.windowMinBlockY ||
		 by >= view.windowMinBlockY + view.blockCountY || bz < view.windowMinBlockZ ||
		 bz >= view.windowMinBlockZ + view.blockCountZ )
	{
		return B3V_NULL_BLOCK;
	}
	int32_t slot = b3vFloorMod( bx, view.blockCountX ) +
				   view.blockCountX * ( b3vFloorMod( by, view.blockCountY ) + view.blockCountY * b3vFloorMod( bz, view.blockCountZ ) );
	return view.blockIndexTable[slot];
}

static const uint8_t* BlockCodes( b3vGeometryBufferView view, int32_t pool )
{
	return view.sdfPool + (size_t)pool * B3V_BLOCK_SAMPLE_COUNT;
}

static const uint64_t* BlockBits( b3vGeometryBufferView view, int32_t pool )
{
	return view.occlusionPool + (size_t)pool * B3V_BLOCK_OCCLUSION_WORDS;
}

static int32_t OcclusionBit( b3vGeometryBufferView view, int32_t pool, int32_t ox, int32_t oy, int32_t oz )
{
	int32_t bit = ( oz * B3V_BLOCK_OCCLUSION_SIZE + oy ) * B3V_BLOCK_OCCLUSION_SIZE + ox;
	return (int32_t)( ( BlockBits( view, pool )[bit >> 6] >> ( bit & 63 ) ) & 1u );
}

static int32_t InteriorOccupancy( b3vGeometryBufferView view, int32_t pool )
{
	int32_t count = 0;
	for ( int32_t oz = 0; oz < B3V_BLOCK_OCCLUSION_INTERIOR; ++oz )
	{
		for ( int32_t oy = 0; oy < B3V_BLOCK_OCCLUSION_INTERIOR; ++oy )
		{
			for ( int32_t ox = 0; ox < B3V_BLOCK_OCCLUSION_INTERIOR; ++ox )
			{
				count += OcclusionBit( view, pool, ox, oy, oz );
			}
		}
	}
	return count;
}

static bool OcclusionHaloMatches( b3vGeometryBufferView view, int32_t pool, int32_t bx, int32_t by, int32_t bz )
{
	for ( int32_t j = 0; j < 64 * B3V_BLOCK_OCCLUSION_WORDS; ++j )
	{
		int32_t ox = j & 15, oy = ( j >> 4 ) & 15, oz = j >> 8;
		int32_t ex = ox >= B3V_OCCLUSION_HALO_START, ey = oy >= B3V_OCCLUSION_HALO_START, ez = oz >= B3V_OCCLUSION_HALO_START;
		if ( ex + ey + ez == 0 )
		{
			continue;
		}

		int32_t other = PoolIndex( view, bx + ex, by + ey, bz + ez );
		int32_t expected = other != B3V_NULL_BLOCK
							   ? OcclusionBit( view, other, ox - 14 * ex, oy - 14 * ey, oz - 14 * ez )
							   : 0;
		if ( OcclusionBit( view, pool, ox, oy, oz ) != expected )
		{
			printf( "occlusion halo mismatch at block (%d, %d, %d) sub (%d, %d, %d)\n", bx, by, bz, ox, oy, oz );
			return false;
		}
	}
	return true;
}

static bool HalosAreConsistent( const b3vGeometry* geometry )
{
	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );
	for ( int32_t slot = 0; slot < SlotCount( view ); ++slot )
	{
		int32_t pool = view.blockIndexTable[slot];
		if ( pool == B3V_NULL_BLOCK )
		{
			continue;
		}

		int32_t bx, by, bz;
		SlotBlock( view, slot, &bx, &by, &bz );
		if ( OcclusionHaloMatches( view, pool, bx, by, bz ) == false ||
			 InteriorOccupancy( view, pool ) != (int32_t)view.blockOccupancy[slot] )
		{
			return false;
		}
		for ( int32_t j = 0; j < B3V_BLOCK_SAMPLE_COUNT; ++j )
		{
			int32_t lx = j & 7, ly = ( j >> 3 ) & 7, lz = j >> 6;
			if ( lx < 7 && ly < 7 && lz < 7 )
			{
				continue;
			}

			int32_t ex = lx == 7, ey = ly == 7, ez = lz == 7;
			int32_t other = PoolIndex( view, bx + ex, by + ey, bz + ez );
			uint8_t code = 0;
			if ( other != B3V_NULL_BLOCK )
			{
				code = BlockCodes( view, other )[b3vBlockSampleIndex( lx - 7 * ex, ly - 7 * ey, lz - 7 * ez )];
			}

			if ( BlockCodes( view, pool )[j] != code )
			{
				printf( "halo mismatch at block (%d, %d, %d) sample (%d, %d, %d)\n", bx, by, bz, lx, ly, lz );
				return false;
			}
		}
	}
	return true;
}

// Allocated slots map to distinct pool indices and their number matches the statistics.
static bool BlockTableIsConsistent( const b3vGeometry* geometry )
{
	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );
	uint8_t* seen = (uint8_t*)calloc( (size_t)view.blockCapacity, 1 );
	if ( seen == NULL )
	{
		return false;
	}

	bool ok = true;
	int32_t count = 0;
	for ( int32_t slot = 0; slot < SlotCount( view ); ++slot )
	{
		int32_t pool = view.blockIndexTable[slot];
		if ( pool == B3V_NULL_BLOCK )
		{
			ok = ok && view.blockOccupancy[slot] == 0u;
			continue;
		}
		if ( pool < 0 || pool >= view.blockCapacity || seen[pool] != 0u )
		{
			ok = false;
			break;
		}
		seen[pool] = 1u;
		count += 1;
	}

	free( seen );
	return ok && count == b3vGeometry_GetStats( geometry ).allocatedBlocks;
}

// Both geometries allocate the same slots with codes that differ by at most tolerance. With a zero
// tolerance the occlusion words and occupancy must match too.
static bool SameBlocks( const b3vGeometry* a, const b3vGeometry* b, int32_t tolerance )
{
	b3vGeometryBufferView va = b3vGeometry_GetBufferView( a );
	b3vGeometryBufferView vb = b3vGeometry_GetBufferView( b );
	if ( SlotCount( va ) != SlotCount( vb ) )
	{
		return false;
	}

	for ( int32_t slot = 0; slot < SlotCount( va ); ++slot )
	{
		int32_t pa = va.blockIndexTable[slot];
		int32_t pb = vb.blockIndexTable[slot];
		if ( ( pa == B3V_NULL_BLOCK ) != ( pb == B3V_NULL_BLOCK ) )
		{
			printf( "slot %d allocation differs\n", slot );
			return false;
		}
		if ( pa == B3V_NULL_BLOCK )
		{
			continue;
		}
		for ( int32_t j = 0; j < B3V_BLOCK_SAMPLE_COUNT; ++j )
		{
			int32_t difference = abs( (int32_t)BlockCodes( va, pa )[j] - (int32_t)BlockCodes( vb, pb )[j] );
			if ( difference > tolerance )
			{
				printf( "slot %d sample %d differs by %d\n", slot, j, difference );
				return false;
			}
		}
		if ( tolerance == 0 && ( memcmp( BlockBits( va, pa ), BlockBits( vb, pb ), B3V_BLOCK_OCCLUSION_WORDS * sizeof( uint64_t ) ) != 0 ||
								 va.blockOccupancy[slot] != vb.blockOccupancy[slot] ) )
		{
			printf( "slot %d occlusion differs\n", slot );
			return false;
		}
	}
	return true;
}

// Copy of the codes of block (0, 0, 0). Returns false when it is unallocated.
static bool CopyOriginBlock( const b3vGeometry* geometry, uint8_t codes[B3V_BLOCK_SAMPLE_COUNT] )
{
	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );
	int32_t pool = PoolIndex( view, 0, 0, 0 );
	if ( pool == B3V_NULL_BLOCK )
	{
		return false;
	}
	memcpy( codes, BlockCodes( view, pool ), B3V_BLOCK_SAMPLE_COUNT );
	return true;
}

// G1

static int TriRefLayoutTest( void )
{
	VENSURE( sizeof( b3vPackedTriRef ) == 8 );

	b3vRandom random = b3vMakeRandom( 11u, 3u );
	for ( uint32_t depth = 0; depth <= B3V_MAX_SUBDIV_DEPTH; ++depth )
	{
		for ( int32_t trial = 0; trial < 64; ++trial )
		{
			uint32_t triIndex = b3vRandomU32( &random );
			uint32_t codes[B3V_MAX_SUBDIV_DEPTH] = { 0 };
			b3vPackedTriRef ref = b3vMakeRootTriRef( triIndex );

			// Independent reference in unit barycentric weights. Powers of two stay exact in double.
			double expected[3][3] = { { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } };
			for ( uint32_t k = 0; k < depth; ++k )
			{
				codes[k] = b3vRandomU32( &random ) & 3u;
				ref = b3vTriRefChild( ref, codes[k] );

				// Rows: A, B, C, mAB, mBC, mCA.
				double points[6][3];
				for ( int32_t w = 0; w < 3; ++w )
				{
					for ( int32_t e = 0; e < 3; ++e )
					{
						points[e][w] = expected[e][w];
						points[3 + e][w] = 0.5 * ( expected[e][w] + expected[( e + 1 ) % 3][w] );
					}
				}

				const int32_t pick[4][3] = { { 0, 3, 5 }, { 3, 1, 4 }, { 5, 4, 2 }, { 4, 5, 3 } };
				for ( int32_t i = 0; i < 3; ++i )
				{
					memcpy( expected[i], points[pick[codes[k]][i]], sizeof( expected[i] ) );
				}
			}

			VENSURE( ref.triIndex == triIndex );
			VENSURE( b3vTriRefDepth( ref ) == depth );
			VENSURE( ( ref.subdiv & B3V_TRIREF_FLAGS_MASK ) == 0u );
			for ( uint32_t k = 0; k < depth; ++k )
			{
				VENSURE( b3vTriRefChildCode( ref, k + 1u ) == codes[k] );
			}

			b3vPackedTriRef copy = b3vTriRefFromU64( b3vTriRefToU64( ref ) );
			VENSURE( copy.triIndex == ref.triIndex && copy.subdiv == ref.subdiv );

			int32_t corners[3][3];
			int32_t scale = 0;
			b3vDecodeTriRefBarycentric( ref, corners, &scale );
			VENSURE( scale == (int32_t)( 1u << depth ) );
			for ( int32_t i = 0; i < 3; ++i )
			{
				VENSURE( corners[i][0] + corners[i][1] + corners[i][2] == scale );
				for ( int32_t w = 0; w < 3; ++w )
				{
					VENSURE( corners[i][w] >= 0 );
					VENSURE( (double)corners[i][w] == expected[i][w] * (double)scale );
				}
			}
		}
	}
	return 0;
}

// G2

static bool SameVec( b3Vec3 a, b3Vec3 b )
{
	return a.x == b.x && a.y == b.y && a.z == b.z;
}

static b3Vec3 Midpoint( b3Vec3 a, b3Vec3 b )
{
	return Vec( 0.5f * a.x + 0.5f * b.x, 0.5f * a.y + 0.5f * b.y, 0.5f * a.z + 0.5f * b.z );
}

static float TriangleArea( b3vTriangle t )
{
	return 0.5f * b3Length( b3Cross( b3Sub( t.b, t.a ), b3Sub( t.c, t.a ) ) );
}

static int TriRefDecodeTest( void )
{
	b3vTriangle source = { { 0.5f, 1.25f, -2.0f }, { 6.5f, 2.0f, -1.0f }, { 1.5f, 7.0f, 3.5f } };
	b3Vec3 mab = Midpoint( source.a, source.b );
	b3Vec3 mbc = Midpoint( source.b, source.c );
	b3Vec3 mca = Midpoint( source.c, source.a );
	b3vTriangle children[4] = {
		{ source.a, mab, mca }, { mab, source.b, mbc }, { mca, mbc, source.c }, { mbc, mca, mab } };

	b3vPackedTriRef root = b3vMakeRootTriRef( 0u );
	b3vTriangle same = b3vDecodeTriRef( root, &source );
	VENSURE( SameVec( same.a, source.a ) && SameVec( same.b, source.b ) && SameVec( same.c, source.c ) );

	for ( uint32_t code = 0; code < 4u; ++code )
	{
		b3vTriangle t = b3vDecodeTriRef( b3vTriRefChild( root, code ), &source );
		VENSURE( SameVec( t.a, children[code].a ) );
		VENSURE( SameVec( t.b, children[code].b ) );
		VENSURE( SameVec( t.c, children[code].c ) );
	}

	b3Vec3 normal = b3Normalize( b3Cross( b3Sub( source.b, source.a ), b3Sub( source.c, source.a ) ) );
	double sum = 0.0;
	for ( uint32_t leaf = 0; leaf < 64u; ++leaf )
	{
		b3vPackedTriRef ref = b3vTriRefChild( root, leaf & 3u );
		ref = b3vTriRefChild( ref, ( leaf >> 2 ) & 3u );
		ref = b3vTriRefChild( ref, leaf >> 4 );
		b3vTriangle t = b3vDecodeTriRef( ref, &source );
		sum += (double)TriangleArea( t );
		b3Vec3 n = b3Normalize( b3Cross( b3Sub( t.b, t.a ), b3Sub( t.c, t.a ) ) );
		VENSURE( b3Dot( n, normal ) > 1.0f - 1e-5f );
	}
	double parent = (double)TriangleArea( source );
	VENSURE( fabs( sum - parent ) <= 1e-5 * parent );
	return 0;
}

// G3

static int SdfCodecTest( void )
{
	VENSURE( b3vEncodeSdf( 0.0f ) == 128u );
	VENSURE( b3vEncodeSdf( -2.0f ) == 1u );
	VENSURE( b3vEncodeSdf( -10.0f ) == 1u );
	VENSURE( b3vEncodeSdf( 2.0f ) == 255u );
	VENSURE( b3vEncodeSdf( 10.0f ) == 255u );
	VENSURE( b3vEncodeSdf( sqrtf( -1.0f ) ) == B3V_SDF_UNSET );
	VENSURE( b3vDecodeSdf( B3V_SDF_UNSET ) == 2.0f );
	VENSURE( b3vDecodeSdf( 128u ) == 0.0f );

	b3vRandom random = b3vMakeRandom( 21u, 5u );
	for ( int32_t i = 0; i < 1000; ++i )
	{
		float d = b3vRandomRange( &random, -2.0f, 2.0f );
		VENSURE( fabsf( b3vDecodeSdf( b3vEncodeSdf( d ) ) - d ) <= 0.5f / 63.5f + 1e-6f );
	}

	VENSURE( b3vBlockSampleIndex( 0, 0, 0 ) == 0 );
	VENSURE( b3vBlockSampleIndex( 1, 2, 3 ) == ( 3 * 8 + 2 ) * 8 + 1 );
	VENSURE( b3vBlockSampleIndex( 7, 7, 7 ) == 511 );
	return 0;
}

// G4

static int BlockMappingTest( void )
{
	VENSURE( b3vFloorDiv( -1, 7 ) == -1 && b3vFloorMod( -1, 7 ) == 6 );
	VENSURE( b3vFloorDiv( -7, 7 ) == -1 && b3vFloorMod( -7, 7 ) == 0 );
	VENSURE( b3vFloorDiv( -8, 7 ) == -2 && b3vFloorMod( -8, 7 ) == 6 );
	VENSURE( b3vFloorDiv( 6, 7 ) == 0 && b3vFloorDiv( 7, 7 ) == 1 );

	b3vRandom random = b3vMakeRandom( 31u, 7u );
	for ( int32_t i = 0; i < 1000; ++i )
	{
		int32_t v = (int32_t)( b3vRandomU32( &random ) % 2000001u ) - 1000000;
		int32_t block = b3vFloorDiv( v, B3V_BLOCK_INTERIOR );
		int32_t local = v - B3V_BLOCK_INTERIOR * block;
		VENSURE( local >= 0 && local <= 6 );
		VENSURE( local == b3vFloorMod( v, B3V_BLOCK_INTERIOR ) );
		// The far trilinear corner stays inside the 8 stored samples.
		VENSURE( local + 1 <= 7 );
		VENSURE( B3V_BLOCK_INTERIOR * block + local == v );
	}

	// The cell lookup reports corner 0 at the lattice point below the query, also for negative coordinates.
	b3vGeometryDef def = MakeDef( NULL, NULL, 14, 14, 14, 8 );
	b3vGeometry* geometry = TestBuildGeometry( &def, 10 );
	VENSURE( geometry != NULL );
	b3vSdfCell cell;
	VENSURE( b3vGeometry_SampleSdfCell( geometry, Vec( -0.1f, -3.5f, 1.3f ), &cell ) == false );
	VENSURE( SameVec( cell.cellMin, Vec( -0.5f, -3.5f, 1.0f ) ) );
	VENSURE_SMALL( cell.fraction.x - 0.8f, 1e-5f );
	VENSURE_SMALL( cell.fraction.y, 1e-5f );
	VENSURE_SMALL( cell.fraction.z - 0.6f, 1e-5f );
	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G5, G6, G12

#define PLANE_HEIGHT 10.25f

static b3vGeometry* BuildPlaneGeometry( TestPlaneContext* plane )
{
	*plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), PLANE_HEIGHT );
	b3vGeometryDef def = MakeDef( TestPlaneProvider, plane, 56, 56, 56, 512 );
	return TestBuildGeometry( &def, 100 );
}

static int CountsMatchPointQueries( const b3vGeometry* geometry )
{
	b3vRandom random = b3vMakeRandom( 91u, 17u );
	int32_t nonZero = 0;
	for ( int32_t trial = 0; trial < 300; ++trial )
	{
		int32_t x = (int32_t)( b3vRandomU32( &random ) % 140u ) - 70;
		int32_t y = (int32_t)( b3vRandomU32( &random ) % 40u ) + 20;
		int32_t z = (int32_t)( b3vRandomU32( &random ) % 140u ) - 70;
		int32_t nx = (int32_t)( b3vRandomU32( &random ) % 20u );
		int32_t ny = (int32_t)( b3vRandomU32( &random ) % 20u );
		int32_t nz = (int32_t)( b3vRandomU32( &random ) % 20u );
		int32_t expected = 0;
		for ( int32_t k = 0; k < nx * ny * nz; ++k )
		{
			expected += b3vGeometry_IsOccluded( geometry, x + k % nx, y + ( k / nx ) % ny, z + k / ( nx * ny ) ) ? 1 : 0;
		}
		VENSURE( b3vGeometry_CountOccludedPoints( geometry, x, y, z, nx, ny, nz ) == expected );
		nonZero += expected > 0 ? 1 : 0;
	}
	VENSURE( nonZero > 20 );
	return 0;
}

static int PlaneBuildTest( void )
{
	TestPlaneContext plane;
	b3vGeometry* geometry = BuildPlaneGeometry( &plane );
	VENSURE( geometry != NULL );

	// Within 0.75 m every corner of the sampled cell lies inside the 1 m band, so trilinear reads are exact
	// up to quantization.
	const float places[] = { -13.2f, -3.3f, 0.0f, 0.25f, 7.9f, 12.6f };
	const float offsets[] = { -0.75f, -0.6f, -0.5f, -0.3f, -0.1f, 0.0f, 0.1f, 0.33f, 0.5f, 0.75f };
	for ( int32_t i = 0; i < VARRAY_COUNT( places ); ++i )
	{
		for ( int32_t k = 0; k < VARRAY_COUNT( offsets ); ++k )
		{
			b3Vec3 p = Vec( places[i], PLANE_HEIGHT + offsets[k], places[VARRAY_COUNT( places ) - 1 - i] );
			VENSURE_SMALL( b3vGeometry_SampleSdf( geometry, p ) - offsets[k], 0.01f );
		}
	}

	// At 0.9 m one layer of the cell is beyond the band and reads +1 m on both sides of the plane, so the
	// result is the trilinear blend of that value with the stored layer at -/+0.75 m (1.5 voxels).
	float storedAbove = 0.5f * b3vDecodeSdf( b3vEncodeSdf( 1.5f ) );
	float storedBelow = 0.5f * b3vDecodeSdf( b3vEncodeSdf( -1.5f ) );
	for ( int32_t i = 0; i < VARRAY_COUNT( places ); ++i )
	{
		float x = places[i];
		float z = places[VARRAY_COUNT( places ) - 1 - i];

		// The cell spans y = 11.0 to 11.5 with fraction 0.3.
		float above = b3vGeometry_SampleSdf( geometry, Vec( x, PLANE_HEIGHT + 0.9f, z ) );
		VENSURE_SMALL( above - ( 0.7f * storedAbove + 0.3f * 1.0f ), 1e-5f );

		// The cell spans y = 9.0 to 9.5 with fraction 0.7.
		float below = b3vGeometry_SampleSdf( geometry, Vec( x, PLANE_HEIGHT - 0.9f, z ) );
		VENSURE_SMALL( below - ( 0.3f * 1.0f + 0.7f * storedBelow ), 1e-5f );
	}

	VENSURE( b3vGeometry_SampleSdf( geometry, Vec( 1.0f, 13.0f, 1.0f ) ) == 1.0f );
	VENSURE( b3vGeometry_SampleSdf( geometry, Vec( 1.0f, 100.0f, 1.0f ) ) == 1.0f );

	b3vSdfCell cell;
	VENSURE( b3vGeometry_SampleSdfCell( geometry, Vec( 1.0f, 10.1f, 1.0f ), &cell ) );
	VENSURE( cell.allocated );
	VENSURE( b3vGeometry_SampleSdfCell( geometry, Vec( 1.0f, 2.1f, 1.0f ), &cell ) == false );
	for ( int32_t k = 0; k < 8; ++k )
	{
		VENSURE( cell.distances[k] == 1.0f );
	}

	VENSURE( b3vGeometry_GetOcclusionVoxelSize( geometry ) == 0.25f );
	VENSURE( b3vGeometry_IsOccluded( geometry, 0, 39, 0 ) == false );
	VENSURE( b3vGeometry_IsOccluded( geometry, 0, 40, 0 ) );
	VENSURE( b3vGeometry_IsOccluded( geometry, 0, 41, 0 ) );
	VENSURE( b3vGeometry_IsOccluded( geometry, 0, 42, 0 ) == false );
	VENSURE( b3vGeometry_IsOccluded( geometry, 0, 400, 0 ) == false );
	VENSURE( b3vGeometry_IsOccludedAt( geometry, Vec( 0.0f, 10.4f, 0.0f ) ) );
	VENSURE( b3vGeometry_IsOccludedAt( geometry, Vec( 0.0f, 9.9f, 0.0f ) ) == false );
	VENSURE( b3vGeometry_IsOccludedAt( geometry, Vec( 0.0f, PLANE_HEIGHT + 1.0f, 0.0f ) ) == false );
	VENSURE( b3vGeometry_CountOccludedPoints( geometry, 0, 39, 0, 2, 4, 2 ) == 8 );
	VENSURE( b3vGeometry_CountOccludedPoints( geometry, -3, 40, -3, 2, 1, 2 ) == 4 );
	VENSURE( b3vGeometry_CountOccludedPoints( geometry, 0, 39, 0, 0, 4, 2 ) == 0 );
	VENSURE( CountsMatchPointQueries( geometry ) == 0 );
	VENSURE( b3vGeometry_GetBlockOccupancy( geometry, 0, 2, 0 ) == 392 );
	VENSURE( b3vGeometry_GetBlockOccupancy( geometry, 0, 3, 0 ) == 0 );
	VENSURE( b3vGeometry_GetBlockOccupancy( geometry, 100, 2, 0 ) == 0 );
	float complexity = b3vGeometry_GetTerrainComplexity( geometry, Vec( 0.0f, 10.0f, 0.0f ) );
	VENSURE_SMALL( complexity - ( 9.0f * 392.0f ) / ( 27.0f * 2744.0f ), 1e-6f );

	// The band touches block layers y = 2 and y = 3 of the 8 x 8 columns.
	b3vGeometryStats stats = b3vGeometry_GetStats( geometry );
	VENSURE( stats.allocatedBlocks == 128 );
	VENSURE( stats.blockCapacity == 512 );
	VENSURE( stats.queuedRegions == 0 );
	VENSURE( stats.blockOverflows == 0 && stats.truncatedRegions == 0 );
	VENSURE( BlockTableIsConsistent( geometry ) );

	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );
	VENSURE( view.blockCountX == 8 && view.blockCountY == 8 && view.blockCountZ == 8 );
	VENSURE( view.windowMinBlockX == -4 && view.windowMinBlockY == -4 && view.windowMinBlockZ == -4 );
	VENSURE( view.blockCapacity == 512 && view.voxelSize == 0.5f );
	VENSURE( view.colliderCount == 0 );
	VENSURE( b3vGeometry_GetVoxelSize( geometry ) == 0.5f );

	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int HaloConsistencyTest( void )
{
	TestPlaneContext plane;
	b3vGeometry* geometry = BuildPlaneGeometry( &plane );
	VENSURE( geometry != NULL );
	VENSURE( HalosAreConsistent( geometry ) );

	// A tilted plane produces nontrivial halos on all three axes.
	TestPlaneContext tilted = TestMakePlaneContext( Vec( 1.0f, 2.0f, 0.7f ), 1.3f );
	b3vGeometryDef def = MakeDef( TestPlaneProvider, &tilted, 56, 56, 56, 512 );
	b3vGeometry* other = TestBuildGeometry( &def, 100 );
	VENSURE( other != NULL );
	VENSURE( b3vGeometry_GetStats( other ).allocatedBlocks > 0 );
	VENSURE( HalosAreConsistent( other ) );

	b3vGeometry_Destroy( other );
	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G7. Every case but (a) uses a window of one block, so block (0, 0, 0) is the only region.

static b3vGeometryDef SingleRegionDef( b3vTriangleProviderFcn* provider, void* context, int32_t trianglesPerFrame )
{
	b3vGeometryDef def = MakeDef( provider, context, 7, 7, 7, 1 );
	def.maxTrianglesPerFrame = trianglesPerFrame;
	return def;
}

// Unsliced build of the many triangle set. The offset moves the whole set.
static b3vGeometry* BuildManyReference( TestManyTriangleContext* many, int32_t count, b3Vec3 offset )
{
	*many = TestMakeManyTriangleContext( count );
	many->offset = offset;
	b3vGeometryDef def = SingleRegionDef( TestManyTriangleProvider, many, 4000 );
	return TestBuildGeometry( &def, 10 );
}

typedef struct RecordingContext
{
	TestManyTriangleContext many;
	b3AABB bounds;
} RecordingContext;

static int32_t RecordingProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
								  void* context )
{
	RecordingContext* recording = (RecordingContext*)context;
	recording->bounds = localBounds;
	return TestManyTriangleProvider( localBounds, cursor, triangles, capacity, &recording->many );
}

// Reference holding only the first prefix triangles of the set that query bounds receive.
static b3vGeometry* BuildPrefixReference( ListContext* list, b3AABB bounds, int32_t count, int32_t prefix, b3Vec3 offset )
{
	TestManyTriangleContext many = TestMakeManyTriangleContext( count );
	many.offset = offset;
	b3vTriangleCursor cursor = { 0 };
	cursor.workBudget = 2 * MAX_LIST_TRIANGLES;
	int32_t written = TestManyTriangleProvider( bounds, &cursor, list->triangles, MAX_LIST_TRIANGLES, &many );
	if ( written != count )
	{
		return NULL;
	}
	list->count = prefix;
	b3vGeometryDef def = SingleRegionDef( ListProvider, list, 4000 );
	return TestBuildGeometry( &def, 10 );
}

static int RegionBudgetCase( void )
{
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), PLANE_HEIGHT );
	b3vGeometryDef def = MakeDef( TestPlaneProvider, &plane, 56, 56, 56, 512 );
	def.maxRegionsPerFrame = 100;
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );

	b3vGeometry_Step( geometry, def.anchor );
	b3vGeometryStats stats = b3vGeometry_GetStats( geometry );
	VENSURE( stats.regionsProcessed == 100 );
	VENSURE( stats.queuedRegions == 412 );

	int32_t frames = 1;
	while ( b3vGeometry_IsBuildComplete( geometry ) == false && frames < 20 )
	{
		b3vGeometry_Step( geometry, def.anchor );
		VENSURE( b3vGeometry_GetStats( geometry ).regionsProcessed <= 100 );
		frames += 1;
	}
	VENSURE( frames == 6 );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 128 );

	b3vGeometry_Destroy( geometry );
	return 0;
}

static int TriangleBudgetCase( void )
{
	TestManyTriangleContext referenceContext, movedContext;
	b3vGeometry* reference = BuildManyReference( &referenceContext, 1000, b3Vec3_zero );
	b3vGeometry* moved = BuildManyReference( &movedContext, 1000, Vec( 0.0f, 0.25f, 0.0f ) );
	VENSURE( reference != NULL && moved != NULL );
	VENSURE( b3vGeometry_GetStats( reference ).allocatedBlocks == 1 );
	uint8_t referenceCodes[B3V_BLOCK_SAMPLE_COUNT], movedCodes[B3V_BLOCK_SAMPLE_COUNT];
	VENSURE( CopyOriginBlock( reference, referenceCodes ) && CopyOriginBlock( moved, movedCodes ) );
	VENSURE( memcmp( referenceCodes, movedCodes, sizeof( referenceCodes ) ) != 0 );

	TestManyTriangleContext many = TestMakeManyTriangleContext( 1000 );
	b3vGeometryDef def = SingleRegionDef( TestManyTriangleProvider, &many, 300 );
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );

	for ( int32_t frame = 1; frame <= 4; ++frame )
	{
		b3vGeometry_Step( geometry, def.anchor );
		b3vGeometryStats stats = b3vGeometry_GetStats( geometry );
		VENSURE( stats.trianglesProcessed == ( frame < 4 ? 300 : 100 ) );
		VENSURE( many.stats.maxCapacity <= 300 );
		VENSURE( many.stats.callCount == frame );
		VENSURE( stats.allocatedBlocks == ( frame < 4 ? 0 : 1 ) );
		VENSURE( stats.queuedRegions == ( frame < 4 ? 1 : 0 ) );
		VENSURE( b3vGeometry_IsBuildComplete( geometry ) == ( frame == 4 ) );
	}
	VENSURE( b3vGeometry_GetStats( geometry ).continuedSlices == 3 );
	VENSURE( b3vGeometry_GetStats( geometry ).truncatedRegions == 0 );
	VENSURE( b3vGeometry_GetStats( geometry ).regionRestarts == 0 );
	VENSURE( SameBlocks( reference, geometry, 0 ) );

	// A rebuild keeps the previous block until the slice that reports done.
	uint8_t before[B3V_BLOCK_SAMPLE_COUNT], during[B3V_BLOCK_SAMPLE_COUNT];
	VENSURE( CopyOriginBlock( geometry, before ) );
	many.offset = Vec( 0.0f, 0.25f, 0.0f );
	many.revision = 2u;
	b3vGeometry_RequestFullBuild( geometry );
	for ( int32_t frame = 1; frame <= 3; ++frame )
	{
		b3vGeometry_Step( geometry, def.anchor );
		VENSURE( CopyOriginBlock( geometry, during ) );
		VENSURE( memcmp( before, during, sizeof( before ) ) == 0 );
	}
	b3vGeometry_Step( geometry, def.anchor );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) );
	VENSURE( SameBlocks( moved, geometry, 0 ) );

	b3vGeometry_Destroy( geometry );
	b3vGeometry_Destroy( moved );
	b3vGeometry_Destroy( reference );
	return 0;
}

static int WorkBudgetCase( void )
{
	TestManyTriangleContext referenceContext;
	b3vGeometry* reference = BuildManyReference( &referenceContext, 1000, b3Vec3_zero );
	VENSURE( reference != NULL );

	TestManyTriangleContext many = TestMakeManyTriangleContext( 1000 );
	b3vGeometryDef def = SingleRegionDef( TestManyTriangleProvider, &many, 4000 );
	def.maxGatherWorkPerFrame = 120;
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	int32_t frames = 0;
	do
	{
		b3vGeometry_Step( geometry, def.anchor );
		frames += 1;
		VENSURE( b3vGeometry_GetStats( geometry ).gatherWork <= 120 );
		VENSURE( many.stats.maxWorkSpent <= 120 );
		VENSURE( many.stats.callCount == frames );
	}
	while ( b3vGeometry_IsBuildComplete( geometry ) == false && frames < 20 );
	VENSURE( frames == 9 );
	VENSURE( SameBlocks( reference, geometry, 0 ) );
	b3vGeometry_Destroy( geometry );
	b3vGeometry_Destroy( reference );

	// Two regions of 119 triangles: the first one spends exactly 120 units.
	for ( int32_t extra = 0; extra <= 1; ++extra )
	{
		many = TestMakeManyTriangleContext( 119 );
		def = MakeDef( TestManyTriangleProvider, &many, 14, 7, 7, 2 );
		def.maxGatherWorkPerFrame = 120 + extra;
		geometry = b3vGeometry_Create( &def );
		VENSURE( geometry != NULL );
		b3vGeometry_Step( geometry, def.anchor );
		b3vGeometryStats stats = b3vGeometry_GetStats( geometry );
		// Without work left there is no second call. With one unit left the call stalls.
		VENSURE( many.stats.callCount == 1 + extra );
		VENSURE( many.stats.stalledCalls == extra );
		VENSURE( stats.regionsProcessed == 1 );
		VENSURE( stats.queuedRegions == 1 );
		VENSURE( stats.gatherWork == 120 );
		VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 4 ) == 1 );
		VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 2 );
		b3vGeometry_Destroy( geometry );
	}

	// A budget that never allows progress leaves the region queued.
	many = TestMakeManyTriangleContext( 1000 );
	def = SingleRegionDef( TestManyTriangleProvider, &many, 4000 );
	def.maxGatherWorkPerFrame = 1;
	geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 3 ) == -1 );
	b3vGeometryStats stats = b3vGeometry_GetStats( geometry );
	VENSURE( many.stats.callCount == 3 && many.stats.stalledCalls == 3 );
	VENSURE( stats.queuedRegions == 1 && stats.regionsProcessed == 0 && stats.allocatedBlocks == 0 );
	VENSURE( stats.gatherWork == 0 && stats.continuedSlices == 0 );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int SameCountEditCase( void )
{
	TestManyTriangleContext movedContext;
	b3vGeometry* moved = BuildManyReference( &movedContext, 1000, Vec( 0.0f, 0.25f, 0.0f ) );
	VENSURE( moved != NULL );

	TestManyTriangleContext many = TestMakeManyTriangleContext( 1000 );
	b3vGeometryDef def = SingleRegionDef( TestManyTriangleProvider, &many, 300 );
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	b3vGeometry_Step( geometry, def.anchor );

	many.offset = Vec( 0.0f, 0.25f, 0.0f );
	many.revision = 2u;
	b3vGeometry_Step( geometry, def.anchor );
	VENSURE( b3vGeometry_GetStats( geometry ).regionRestarts == 1 );
	VENSURE( b3vGeometry_GetStats( geometry ).trianglesProcessed == 300 );
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 10 ) == 3 );
	VENSURE( b3vGeometry_GetStats( geometry ).regionRestarts == 1 );
	VENSURE( many.stats.restartCount == 1 );
	// Identical codes prove that the restart slice reset the scratch: nothing of the old set remains.
	VENSURE( SameBlocks( moved, geometry, 0 ) );

	b3vGeometry_Destroy( geometry );
	b3vGeometry_Destroy( moved );
	return 0;
}

static int ScrollDropCase( void )
{
	TestManyTriangleContext many = TestMakeManyTriangleContext( 1000 );
	b3vGeometryDef def = SingleRegionDef( TestManyTriangleProvider, &many, 300 );
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 10 ) == 4 );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 1 );

	// Leave a region half gathered over an allocated block, then move the window away from it.
	b3vGeometry_RequestFullBuild( geometry );
	b3vGeometry_Step( geometry, def.anchor );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) == false );
	int32_t slices = b3vGeometry_GetStats( geometry ).continuedSlices;
	many.triangleCount = 0;
	b3Pos away = Focus( 100.0f, 0.0f, 0.0f );
	b3vGeometry_Step( geometry, away );
	b3vGeometryStats stats = b3vGeometry_GetStats( geometry );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) );
	VENSURE( stats.allocatedBlocks == 0 );
	VENSURE( stats.continuedSlices == slices && stats.regionRestarts == 0 );

	// The only pool block is free again.
	many.triangleCount = 1000;
	b3vGeometry_RequestFullBuild( geometry );
	VENSURE( TestStepGeometryUntilComplete( geometry, away, 10 ) == 4 );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 1 );
	VENSURE( b3vGeometry_GetStats( geometry ).blockOverflows == 0 );
	VENSURE( BlockTableIsConsistent( geometry ) );

	b3vGeometry_Destroy( geometry );
	return 0;
}

static int TruncationCase( void )
{
	RecordingContext recording = { TestMakeManyTriangleContext( 1000 ), { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
	b3vGeometryDef def = SingleRegionDef( RecordingProvider, &recording, 4000 );
	def.maxTrianglesPerRegion = 500;
	b3vGeometry* geometry = TestBuildGeometry( &def, 1 );
	VENSURE( geometry != NULL );
	VENSURE( b3vGeometry_GetStats( geometry ).truncatedRegions == 1 );
	VENSURE( b3vGeometry_GetStats( geometry ).trianglesProcessed == 500 );

	static ListContext list;
	b3vGeometry* reference = BuildPrefixReference( &list, recording.bounds, 1000, 500, b3Vec3_zero );
	VENSURE( reference != NULL );
	VENSURE( SameBlocks( reference, geometry, 0 ) );
	b3vGeometry_Destroy( reference );
	b3vGeometry_Destroy( geometry );

	// A set that ends exactly at the limit is complete, not truncated.
	TestManyTriangleContext exact = TestMakeManyTriangleContext( 500 );
	def = SingleRegionDef( TestManyTriangleProvider, &exact, 4000 );
	def.maxTrianglesPerRegion = 500;
	geometry = TestBuildGeometry( &def, 1 );
	VENSURE( geometry != NULL );
	VENSURE( b3vGeometry_GetStats( geometry ).truncatedRegions == 0 );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int NearLimitRestartCase( void )
{
	RecordingContext recording = { TestMakeManyTriangleContext( 600 ), { { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } } };
	b3vGeometryDef def = SingleRegionDef( RecordingProvider, &recording, 499 );
	def.maxTrianglesPerRegion = 500;
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );

	b3vGeometry_Step( geometry, def.anchor );
	VENSURE( b3vGeometry_GetStats( geometry ).trianglesProcessed == 499 );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) == false );

	b3Vec3 offset = Vec( 0.0f, 0.25f, 0.0f );
	recording.many.offset = offset;
	recording.many.revision = 2u;
	b3vGeometry_Step( geometry, def.anchor );
	b3vGeometryStats stats = b3vGeometry_GetStats( geometry );
	VENSURE( stats.regionRestarts == 1 );
	VENSURE( stats.trianglesProcessed == 499 );
	VENSURE( stats.truncatedRegions == 0 );
	VENSURE( stats.allocatedBlocks == 0 );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) == false );

	b3vGeometry_Step( geometry, def.anchor );
	stats = b3vGeometry_GetStats( geometry );
	VENSURE( stats.trianglesProcessed == 1 );
	VENSURE( stats.truncatedRegions == 1 );
	VENSURE( stats.regionRestarts == 1 );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) );

	static ListContext list;
	b3vGeometry* reference = BuildPrefixReference( &list, recording.bounds, 600, 500, offset );
	VENSURE( reference != NULL );
	VENSURE( SameBlocks( reference, geometry, 0 ) );

	b3vGeometry_Destroy( reference );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int FrameSpreadingTest( void )
{
	VRUN_SUBTEST( RegionBudgetCase );
	VRUN_SUBTEST( TriangleBudgetCase );
	VRUN_SUBTEST( WorkBudgetCase );
	VRUN_SUBTEST( SameCountEditCase );
	VRUN_SUBTEST( ScrollDropCase );
	VRUN_SUBTEST( TruncationCase );
	VRUN_SUBTEST( NearLimitRestartCase );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G8

static b3vGeometry* BuildCounted( const b3vGeometryDef* def, int64_t* samples, int64_t* leaves )
{
	b3vGeometry* geometry = b3vGeometry_Create( def );
	if ( geometry == NULL )
	{
		return NULL;
	}

	*samples = 0;
	*leaves = 0;
	for ( int32_t step = 0; step < 100; ++step )
	{
		b3vGeometry_Step( geometry, def->anchor );
		*samples += b3vGeometry_GetStats( geometry ).samplesEvaluated;
		*leaves += b3vGeometry_GetStats( geometry ).leafTriangles;
		if ( b3vGeometry_IsBuildComplete( geometry ) )
		{
			return geometry;
		}
	}

	b3vGeometry_Destroy( geometry );
	return NULL;
}

static int SubdivisionEquivalenceTest( void )
{
	// A long diagonal triangle whose box covers most of the window while its area covers little of it.
	static ListContext list;
	list.count = 0;
	AddTriangle( &list, Vec( -26.1f, -25.3f, -24.7f ), Vec( 25.9f, 24.2f, 26.4f ), Vec( -20.2f, -25.6f, -19.9f ) );

	b3vGeometryDef def = MakeDef( ListProvider, &list, 112, 112, 112, 4096 );
	def.maxSubdivDepth = 0;
	int64_t flatSamples, flatLeaves;
	b3vGeometry* flat = BuildCounted( &def, &flatSamples, &flatLeaves );

	def.maxSubdivDepth = 6;
	int64_t samples, leaves;
	b3vGeometry* subdivided = BuildCounted( &def, &samples, &leaves );
	VENSURE( flat != NULL && subdivided != NULL );

	printf( "    G8 samples %lld -> %lld, leaves %lld -> %lld, blocks %d\n", (long long)flatSamples, (long long)samples,
			(long long)flatLeaves, (long long)leaves, b3vGeometry_GetStats( flat ).allocatedBlocks );
	VENSURE( b3vGeometry_GetStats( flat ).allocatedBlocks > 20 );
	VENSURE( SameBlocks( flat, subdivided, 1 ) );
	VENSURE( leaves > 1 && leaves > flatLeaves );
	VENSURE( samples < flatSamples );

	b3vGeometry_Destroy( subdivided );
	b3vGeometry_Destroy( flat );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// A triangle no wider than the band stays whole. G8 covers a wide triangle that still subdivides.
static int SubdivisionExtentStopTest( void )
{
	// The window is one region and the box of this 0.25 m triangle grown by the band holds 4^3 samples,
	// which is above the sample threshold.
	static ListContext list;
	list.count = 0;
	AddTriangle( &list, Vec( 1.6f, 1.6f, 1.6f ), Vec( 1.85f, 1.6f, 1.6f ), Vec( 1.6f, 1.6f, 1.85f ) );

	b3vGeometryDef def = SingleRegionDef( ListProvider, &list, 4000 );
	VENSURE( def.voxelSize == 0.5f && def.subdivSampleThreshold < 64 && def.maxSubdivDepth > 0 );
	int64_t samples, leaves;
	b3vGeometry* geometry = BuildCounted( &def, &samples, &leaves );
	VENSURE( geometry != NULL );
	VENSURE( leaves == 1 );
	VENSURE( samples == 64 );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 1 );

	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G9

static int ManualBuildTest( void )
{
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), PLANE_HEIGHT );
	b3vGeometryDef def = MakeDef( TestPlaneProvider, &plane, 56, 56, 56, 512 );
	def.autoBuild = false;
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	for ( int32_t i = 0; i < 10; ++i )
	{
		b3vGeometry_Step( geometry, def.anchor );
	}
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 0 );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) );
	VENSURE( plane.stats.callCount == 0 );

	// Expanded by 1 m the box spans blocks x -1..1, y 2..3 and z -1..1.
	b3AABB box = { { 0.0f, 10.0f, 0.0f }, { 3.0f, 10.5f, 3.0f } };
	b3vGeometry_RequestBuild( geometry, box );
	VENSURE( b3vGeometry_GetStats( geometry ).queuedRegions == 18 );
	// A second request adds nothing.
	b3vGeometry_RequestBuild( geometry, box );
	VENSURE( b3vGeometry_GetStats( geometry ).queuedRegions == 18 );
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 4 ) == 1 );
	VENSURE( plane.stats.callCount == 18 );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 18 );

	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );
	for ( int32_t slot = 0; slot < SlotCount( view ); ++slot )
	{
		if ( view.blockIndexTable[slot] == B3V_NULL_BLOCK )
		{
			continue;
		}
		int32_t bx, by, bz;
		SlotBlock( view, slot, &bx, &by, &bz );
		VENSURE( bx >= -1 && bx <= 1 && by >= 2 && by <= 3 && bz >= -1 && bz <= 1 );
	}

	// Bounds outside the window or inverted queue nothing.
	b3AABB outside = { { 500.0f, 0.0f, 0.0f }, { 501.0f, 1.0f, 1.0f } };
	b3AABB inverted = { { 3.0f, 3.0f, 3.0f }, { -3.0f, -3.0f, -3.0f } };
	b3vGeometry_RequestBuild( geometry, outside );
	b3vGeometry_RequestBuild( geometry, inverted );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) );

	// Scrolling in manual mode queues nothing.
	b3vGeometry_Step( geometry, Focus( 7.0f, 0.0f, 0.0f ) );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) );
	b3vGeometry_Step( geometry, def.anchor );

	// Enabling automatic builds queues every unallocated slot.
	int32_t allocated = b3vGeometry_GetStats( geometry ).allocatedBlocks;
	b3vGeometry_EnableAutoBuild( geometry, true );
	VENSURE( b3vGeometry_GetStats( geometry ).queuedRegions == 512 - allocated );
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 4 ) == 1 );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 128 );

	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G10

static int ScrollingTest( void )
{
	// The pool holds exactly the blocks of one window, so a leaked block shows up as an overflow.
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), PLANE_HEIGHT );
	b3vGeometryDef def = MakeDef( TestPlaneProvider, &plane, 56, 56, 56, 128 );
	def.maxRegionsPerFrame = 1;
	b3vGeometry* geometry = TestBuildGeometry( &def, 600 );
	VENSURE( geometry != NULL );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 128 );

	// One block of drift is tolerated.
	b3vGeometry_Step( geometry, Focus( 4.0f, 0.0f, 0.0f ) );
	VENSURE( b3vGeometry_GetBufferView( geometry ).windowMinBlockX == -4 );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) );

	b3Pos away = Focus( 20.0f, 0.0f, 0.0f );
	b3vGeometry_Step( geometry, away );
	b3vGeometryStats stats = b3vGeometry_GetStats( geometry );
	VENSURE( b3vGeometry_GetBufferView( geometry ).windowMinBlockX == 1 );
	VENSURE( stats.allocatedBlocks == 48 );
	VENSURE( stats.queuedRegions == 319 );
	VENSURE( BlockTableIsConsistent( geometry ) );

	VENSURE( TestStepGeometryUntilComplete( geometry, away, 600 ) > 0 );
	stats = b3vGeometry_GetStats( geometry );
	VENSURE( stats.allocatedBlocks == 128 && stats.blockOverflows == 0 );
	VENSURE( BlockTableIsConsistent( geometry ) );
	VENSURE( HalosAreConsistent( geometry ) );
	VENSURE_SMALL( b3vGeometry_SampleSdf( geometry, Vec( 30.0f, PLANE_HEIGHT + 0.1f, 1.0f ) ) - 0.1f, 0.01f );
	VENSURE( b3vGeometry_SampleSdf( geometry, Vec( -10.0f, PLANE_HEIGHT + 0.1f, 1.0f ) ) == 1.0f );

	// Scrolling back must also clear halos that referenced blocks which left on the high side.
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 600 ) > 0 );
	VENSURE( HalosAreConsistent( geometry ) );
	b3vGeometry* fresh = TestBuildGeometry( &def, 600 );
	VENSURE( fresh != NULL );
	VENSURE( SameBlocks( fresh, geometry, 0 ) );
	b3vGeometry_Destroy( fresh );

	// A jump farther than the window replaces everything.
	VENSURE( TestStepGeometryUntilComplete( geometry, Focus( -900.0f, 0.0f, 700.0f ), 600 ) > 0 );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 128 );
	VENSURE( b3vGeometry_GetStats( geometry ).blockOverflows == 0 );
	VENSURE( HalosAreConsistent( geometry ) );

	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G11

static int CheckDistance( const b3vDynamicCollider* collider, b3Vec3 p, float distance, b3Vec3 normal )
{
	b3Vec3 n;
	float d = b3vColliderSignedDistance( collider, p, &n );
	VENSURE_SMALL( d - distance, 1e-5f );
	VENSURE_SMALL( b3Length( n ) - 1.0f, 1e-5f );
	VENSURE_SMALL( n.x - normal.x, 1e-5f );
	VENSURE_SMALL( n.y - normal.y, 1e-5f );
	VENSURE_SMALL( n.z - normal.z, 1e-5f );
	VENSURE( b3vColliderSignedDistance( collider, p, NULL ) == d );
	return 0;
}

static int CheckBounds( const b3vDynamicCollider* collider, b3Vec3 lower, b3Vec3 upper )
{
	b3AABB box = b3vColliderBounds( collider );
	VENSURE_SMALL( box.lowerBound.x - lower.x, 1e-5f );
	VENSURE_SMALL( box.lowerBound.y - lower.y, 1e-5f );
	VENSURE_SMALL( box.lowerBound.z - lower.z, 1e-5f );
	VENSURE_SMALL( box.upperBound.x - upper.x, 1e-5f );
	VENSURE_SMALL( box.upperBound.y - upper.y, 1e-5f );
	VENSURE_SMALL( box.upperBound.z - upper.z, 1e-5f );
	return 0;
}

static int ColliderShapeCase( void )
{
	b3vDynamicCollider sphere = b3vMakeSphereCollider( Vec( 1.0f, 2.0f, 3.0f ), 0.5f );
	VENSURE( sphere.type == b3v_colliderSphere && sphere.flags == B3V_COLLIDER_DEFAULT_FLAGS );
	VENSURE( CheckDistance( &sphere, Vec( 1.0f, 2.0f, 3.2f ), -0.3f, Vec( 0.0f, 0.0f, 1.0f ) ) == 0 );
	VENSURE( CheckDistance( &sphere, Vec( 1.5f, 2.0f, 3.0f ), 0.0f, Vec( 1.0f, 0.0f, 0.0f ) ) == 0 );
	VENSURE( CheckDistance( &sphere, Vec( 1.0f, 4.0f, 3.0f ), 1.5f, Vec( 0.0f, 1.0f, 0.0f ) ) == 0 );
	VENSURE( CheckDistance( &sphere, Vec( 1.0f, 2.0f, 3.0f ), -0.5f, Vec( 0.0f, 1.0f, 0.0f ) ) == 0 );
	VENSURE( CheckBounds( &sphere, Vec( 0.5f, 1.5f, 2.5f ), Vec( 1.5f, 2.5f, 3.5f ) ) == 0 );

	// Turned a quarter about Z, the capsule axis lies along X.
	b3Quat aboutZ = b3MakeQuatFromAxisAngle( Vec( 0.0f, 0.0f, 1.0f ), 0.5f * B3_PI );
	b3vDynamicCollider capsule = b3vMakeCapsuleCollider( b3Vec3_zero, aboutZ, 0.25f, 1.0f );
	VENSURE( capsule.type == b3v_colliderCapsule );
	VENSURE( CheckDistance( &capsule, Vec( 0.5f, 0.1f, 0.0f ), -0.15f, Vec( 0.0f, 1.0f, 0.0f ) ) == 0 );
	VENSURE( CheckDistance( &capsule, Vec( 0.25f, 0.25f, 0.0f ), 0.0f, Vec( 0.0f, 1.0f, 0.0f ) ) == 0 );
	VENSURE( CheckDistance( &capsule, Vec( 2.0f, 0.0f, 0.0f ), 0.75f, Vec( 1.0f, 0.0f, 0.0f ) ) == 0 );
	VENSURE( CheckBounds( &capsule, Vec( -1.25f, -0.25f, -0.25f ), Vec( 1.25f, 0.25f, 0.25f ) ) == 0 );

	// Turned a quarter about Y, the box has world half extents (3, 2, 1).
	b3Quat aboutY = b3MakeQuatFromAxisAngle( Vec( 0.0f, 1.0f, 0.0f ), 0.5f * B3_PI );
	b3vDynamicCollider box = b3vMakeBoxCollider( Vec( 1.0f, 0.0f, 0.0f ), aboutY, Vec( 1.0f, 2.0f, 3.0f ) );
	VENSURE( box.type == b3v_colliderBox );
	VENSURE( CheckDistance( &box, Vec( 5.0f, 0.0f, 0.0f ), 1.0f, Vec( 1.0f, 0.0f, 0.0f ) ) == 0 );
	float third = 1.0f / sqrtf( 3.0f );
	VENSURE( CheckDistance( &box, Vec( 5.0f, 3.0f, 2.0f ), sqrtf( 3.0f ), Vec( third, third, third ) ) == 0 );
	VENSURE( CheckDistance( &box, Vec( 3.5f, 0.0f, 0.0f ), -0.5f, Vec( 1.0f, 0.0f, 0.0f ) ) == 0 );
	VENSURE( CheckDistance( &box, Vec( 1.0f, 2.0f, 0.0f ), 0.0f, Vec( 0.0f, 1.0f, 0.0f ) ) == 0 );
	VENSURE( CheckBounds( &box, Vec( -2.0f, -2.0f, -1.0f ), Vec( 4.0f, 2.0f, 1.0f ) ) == 0 );

	box.linearVelocity = Vec( 1.0f, 0.0f, 0.0f );
	box.angularVelocity = Vec( 0.0f, 0.0f, 2.0f );
	b3Vec3 v = b3vColliderPointVelocity( &box, Vec( 1.0f, 1.0f, 0.0f ) );
	VENSURE( v.x == -1.0f && v.y == 0.0f && v.z == 0.0f );
	return 0;
}

static int ColliderQueryCase( void )
{
	b3vGeometryDef def = MakeDef( NULL, NULL, 14, 14, 14, 8 );
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );

	b3vDynamicCollider colliders[5];
	colliders[0] = b3vMakeSphereCollider( b3Vec3_zero, 1.0f );
	colliders[1] = b3vMakeSphereCollider( Vec( 10.0f, 0.0f, 0.0f ), 1.0f );
	colliders[2] = b3vMakeBoxCollider( Vec( 0.5f, 0.0f, 0.0f ), b3Quat_identity, Vec( 0.5f, 0.5f, 0.5f ) );
	colliders[3] = b3vMakeSphereCollider( b3Vec3_zero, 5.0f );
	// Covers more cells than one item may occupy, so it lands in the overflow list.
	colliders[4] = b3vMakeBoxCollider( b3Vec3_zero, b3Quat_identity, Vec( 100.0f, 100.0f, 100.0f ) );
	b3vGeometry_SetColliders( geometry, colliders, 5 );

	int32_t count = 0;
	const b3vDynamicCollider* stored = b3vGeometry_GetColliders( geometry, &count );
	VENSURE( count == 5 && memcmp( stored, colliders, sizeof( colliders ) ) == 0 );
	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );
	VENSURE( view.colliders == stored && view.colliderCount == 5 );

	int32_t indices[8] = { 0 };
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, b3Vec3_zero, indices, 8 ) == 4 );
	VENSURE( indices[0] == 0 && indices[1] == 2 && indices[2] == 3 && indices[3] == 4 );
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, Vec( 10.0f, 0.0f, 0.0f ), indices, 8 ) == 2 );
	VENSURE( indices[0] == 1 && indices[1] == 4 );
	// Inside the inflated bounds of collider 3 only, besides the huge one.
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, Vec( 2.4f, 0.0f, 0.0f ), indices, 8 ) == 2 );
	VENSURE( indices[0] == 3 && indices[1] == 4 );

	indices[2] = -7;
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, b3Vec3_zero, indices, 2 ) == 4 );
	VENSURE( indices[0] == 0 && indices[1] == 2 && indices[2] == -7 );
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, b3Vec3_zero, NULL, 0 ) == 4 );

	VENSURE( b3vGeometry_GetStats( geometry ).colliderCount == 5 );
	VENSURE( b3vGeometry_GetStats( geometry ).colliderOverflows == 0 );
	b3vGeometry_SetColliders( geometry, NULL, 0 );
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, b3Vec3_zero, indices, 8 ) == 0 );
	b3vGeometry_Destroy( geometry );

	// Colliders beyond capacity are dropped.
	def.colliderCapacity = 4;
	geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	b3vGeometry_SetColliders( geometry, colliders, 5 );
	VENSURE( b3vGeometry_GetStats( geometry ).colliderCount == 4 );
	VENSURE( b3vGeometry_GetStats( geometry ).colliderOverflows == 1 );
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, b3Vec3_zero, indices, 8 ) == 3 );
	b3vGeometry_Destroy( geometry );

	// So are large colliders that find no room in the overflow list.
	def.colliderCapacity = 8;
	def.colliderOverflowCapacity = 0;
	geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	b3vGeometry_SetColliders( geometry, colliders, 5 );
	VENSURE( b3vGeometry_GetStats( geometry ).colliderCount == 5 );
	VENSURE( b3vGeometry_GetStats( geometry ).colliderOverflows == 1 );
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, b3Vec3_zero, indices, 8 ) == 3 );
	b3vGeometry_Destroy( geometry );

	// A zero capacity is allowed.
	def.colliderCapacity = 0;
	geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	VENSURE( b3vGetByteCount() == b3vComputeGeometryMemory( &def ) );
	b3vGeometry_SetColliders( geometry, colliders, 5 );
	VENSURE( b3vGeometry_GetStats( geometry ).colliderCount == 0 );
	VENSURE( b3vGeometry_GetStats( geometry ).colliderOverflows == 5 );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static b3AABB Box( float x0, float y0, float z0, float x1, float y1, float z1 )
{
	b3AABB box = { { x0, y0, z0 }, { x1, y1, z1 } };
	return box;
}

static int CheckRandomAabbQueries( b3vGeometry* geometry )
{
	b3vRandom random = b3vMakeRandom( 57u, 9u );
	b3vDynamicCollider colliders[200];
	for ( int32_t i = 0; i < 200; ++i )
	{
		b3Vec3 center = Vec( b3vRandomRange( &random, -20.0f, 20.0f ), b3vRandomRange( &random, -20.0f, 20.0f ),
							 b3vRandomRange( &random, -20.0f, 20.0f ) );
		colliders[i] = b3vMakeSphereCollider( center, b3vRandomRange( &random, 0.1f, 3.0f ) );
	}
	b3vGeometry_SetColliders( geometry, colliders, 200 );
	VENSURE( b3vGeometry_GetStats( geometry ).colliderOverflows == 0 );

	for ( int32_t q = 0; q < 300; ++q )
	{
		b3Vec3 lower = Vec( b3vRandomRange( &random, -22.0f, 20.0f ), b3vRandomRange( &random, -22.0f, 20.0f ),
							b3vRandomRange( &random, -22.0f, 20.0f ) );
		float size = q % 10 == 0 ? 40.0f : b3vRandomRange( &random, 0.0f, 6.0f );
		b3AABB query = { lower, b3Add( lower, Vec( size, size, size ) ) };

		int32_t indices[200];
		int32_t total = b3vGeometry_QueryCollidersInAABB( geometry, query, indices, 200 );
		int32_t expected = 0;
		for ( int32_t i = 0; i < 200; ++i )
		{
			if ( b3AABB_Overlaps( b3vColliderBounds( colliders + i ), query ) )
			{
				VENSURE( expected < total && indices[expected] == i );
				expected += 1;
			}
		}
		VENSURE( total == expected );
	}
	return 0;
}

static int ColliderAabbQueryCase( void )
{
	b3vGeometryDef def = MakeDef( NULL, NULL, 14, 14, 14, 8 );
	def.colliderQueryMargin = 0.0f;
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );

	b3vDynamicCollider colliders[5];
	colliders[0] = b3vMakeSphereCollider( b3Vec3_zero, 1.0f );
	colliders[1] = b3vMakeSphereCollider( Vec( 10.0f, 0.0f, 0.0f ), 1.0f );
	colliders[2] = b3vMakeBoxCollider( Vec( 2.0f, 0.0f, 0.0f ), b3Quat_identity, Vec( 0.5f, 0.5f, 0.5f ) );
	colliders[3] = b3vMakeBoxCollider( b3Vec3_zero, b3Quat_identity, Vec( 100.0f, 100.0f, 100.0f ) );
	colliders[4] = b3vMakeSphereCollider( Vec( 4.5f, 0.0f, 0.0f ), 0.25f );
	b3vGeometry_SetColliders( geometry, colliders, 5 );
	int64_t bytes = b3vGetByteCount();

	int32_t indices[8] = { 0 };
	b3AABB near = Box( 1.1f, -0.1f, -0.1f, 1.6f, 0.1f, 0.1f );
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, Vec( 1.35f, 0.0f, 0.0f ), indices, 8 ) == 1 );
	VENSURE( b3vGeometry_QueryCollidersInAABB( geometry, near, indices, 8 ) == 2 );
	VENSURE( indices[0] == 2 && indices[1] == 3 );
	VENSURE( b3vGeometry_QueryCollidersInAABB( geometry, Box( 1.0f, 0.0f, 0.0f, 1.6f, 0.0f, 0.0f ), indices, 8 ) == 3 );
	VENSURE( indices[0] == 0 && indices[1] == 2 && indices[2] == 3 );

	b3AABB wide = Box( -2.0f, -1.0f, -1.0f, 12.0f, 1.0f, 1.0f );
	VENSURE( b3vGeometry_QueryCollidersInAABB( geometry, wide, indices, 8 ) == 5 );
	VENSURE( indices[0] == 0 && indices[1] == 1 && indices[2] == 2 && indices[3] == 3 && indices[4] == 4 );
	indices[2] = -7;
	VENSURE( b3vGeometry_QueryCollidersInAABB( geometry, wide, indices, 2 ) == 5 );
	VENSURE( indices[0] == 0 && indices[1] == 1 && indices[2] == -7 );
	VENSURE( b3vGeometry_QueryCollidersInAABB( geometry, wide, NULL, 0 ) == 5 );

	b3AABB huge = Box( -1.0e4f, -1.0e4f, -1.0e4f, 1.0e4f, 1.0e4f, 1.0e4f );
	VENSURE( b3vGeometry_QueryCollidersInAABB( geometry, huge, indices, 8 ) == 5 );
	VENSURE( indices[0] == 0 && indices[4] == 4 );
	VENSURE( b3vGeometry_QueryCollidersInAABB( geometry, Box( 1.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f ), indices, 8 ) == 0 );
	VENSURE( b3vGeometry_QueryCollidersInAABB( NULL, wide, indices, 8 ) == 0 );
	VENSURE( b3vGetByteCount() == bytes );

	VENSURE( CheckRandomAabbQueries( geometry ) == 0 );
	b3vGeometry_SetColliders( geometry, NULL, 0 );
	VENSURE( b3vGeometry_QueryCollidersInAABB( geometry, wide, indices, 8 ) == 0 );
	b3vGeometry_Destroy( geometry );

	b3vDynamicCollider single = b3vMakeSphereCollider( b3Vec3_zero, 1.0f );

	b3vGeometryDef zeroEntry = MakeDef( NULL, NULL, 14, 14, 14, 8 );
	zeroEntry.colliderEntryCapacity = 0;
	zeroEntry.colliderOverflowCapacity = 8;
	zeroEntry.colliderQueryMargin = 0.0f;
	b3vGeometry* gZeroEntry = b3vGeometry_Create( &zeroEntry );
	VENSURE( gZeroEntry != NULL );
	b3vGeometry_SetColliders( gZeroEntry, &single, 1 );
	VENSURE( b3vGeometry_QueryCollidersInAABB( gZeroEntry, wide, indices, 8 ) == 1 );
	VENSURE( indices[0] == 0 );
	b3vGeometry_Destroy( gZeroEntry );

	b3vGeometryDef zeroOverflow = MakeDef( NULL, NULL, 14, 14, 14, 8 );
	zeroOverflow.colliderEntryCapacity = 16;
	zeroOverflow.colliderOverflowCapacity = 0;
	zeroOverflow.colliderQueryMargin = 0.0f;
	b3vGeometry* gZeroOverflow = b3vGeometry_Create( &zeroOverflow );
	VENSURE( gZeroOverflow != NULL );
	b3vGeometry_SetColliders( gZeroOverflow, &single, 1 );
	VENSURE( b3vGeometry_QueryCollidersInAABB( gZeroOverflow, wide, indices, 8 ) == 1 );
	VENSURE( indices[0] == 0 );
	b3vGeometry_Destroy( gZeroOverflow );

	b3vGeometryDef zeroBoth = MakeDef( NULL, NULL, 14, 14, 14, 8 );
	zeroBoth.colliderEntryCapacity = 0;
	zeroBoth.colliderOverflowCapacity = 0;
	zeroBoth.colliderQueryMargin = 0.0f;
	b3vGeometry* gZeroBoth = b3vGeometry_Create( &zeroBoth );
	VENSURE( gZeroBoth != NULL );
	b3vGeometry_SetColliders( gZeroBoth, &single, 1 );
	VENSURE( b3vGeometry_QueryCollidersInAABB( gZeroBoth, wide, indices, 8 ) == 0 );
	b3vGeometry_Destroy( gZeroBoth );

	return 0;
}

static int CollidersTest( void )
{
	VRUN_SUBTEST( ColliderShapeCase );
	VRUN_SUBTEST( ColliderQueryCase );
	VRUN_SUBTEST( ColliderAabbQueryCase );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G12

static int RaycastTest( void )
{
	TestPlaneContext plane;
	b3vGeometry* geometry = BuildPlaneGeometry( &plane );
	VENSURE( geometry != NULL );

	b3vRayHit down = b3vGeometry_Raycast( geometry, Vec( 1.1f, 20.0f, 1.3f ), Vec( 0.0f, -20.0f, 0.0f ) );
	VENSURE( down.hit );
	VENSURE_SMALL( down.point.y - 10.5f, 1e-4f );
	VENSURE( SameVec( down.normal, Vec( 0.0f, 1.0f, 0.0f ) ) );
	VENSURE( down.voxelX == 4 && down.voxelY == 41 && down.voxelZ == 5 );
	VENSURE_SMALL( down.point.y - ( 20.0f - 20.0f * down.fraction ), 1e-4f );

	b3vRayHit up = b3vGeometry_Raycast( geometry, Vec( 1.1f, 0.0f, 1.3f ), Vec( 0.0f, 20.0f, 0.0f ) );
	VENSURE( up.hit && up.voxelY == 40 );
	VENSURE_SMALL( up.point.y - 10.0f, 1e-4f );
	VENSURE( SameVec( up.normal, Vec( 0.0f, -1.0f, 0.0f ) ) );

	b3vRayHit parallel = b3vGeometry_Raycast( geometry, Vec( -10.0f, 12.0f, 0.3f ), Vec( 20.0f, 0.0f, 0.0f ) );
	VENSURE( parallel.hit == false );
	b3vRayHit tooShort = b3vGeometry_Raycast( geometry, Vec( 1.1f, 20.0f, 1.3f ), Vec( 0.0f, -9.0f, 0.0f ) );
	VENSURE( tooShort.hit == false );
	b3vRayHit still = b3vGeometry_Raycast( geometry, Vec( 1.1f, 20.0f, 1.3f ), b3Vec3_zero );
	VENSURE( still.hit == false );

	b3Vec3 translation = Vec( 3.0f, -4.0f, 0.0f );
	b3vRayHit inside = b3vGeometry_Raycast( geometry, Vec( 0.0f, 10.0f, 0.0f ), translation );
	VENSURE( inside.hit && inside.fraction == 0.0f );
	VENSURE( SameVec( inside.point, Vec( 0.0f, 10.0f, 0.0f ) ) );
	VENSURE_SMALL( inside.normal.x + 0.6f, 1e-6f );
	VENSURE_SMALL( inside.normal.y - 0.8f, 1e-6f );

	b3vRayHit slant = b3vGeometry_Raycast( geometry, Vec( -5.07f, 14.0f, -2.02f ), Vec( 8.0f, -8.0f, 3.0f ) );
	VENSURE( slant.hit && slant.voxelY == 41 );
	VENSURE_SMALL( slant.point.y - 10.5f, 1e-4f );
	VENSURE( SameVec( slant.normal, Vec( 0.0f, 1.0f, 0.0f ) ) );

	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static void AddWallAcrossX( ListContext* list, float x )
{
	AddQuad( list, Vec( x, -4.0f, -4.0f ), Vec( x, 4.0f, -4.0f ), Vec( x, 4.0f, 4.0f ), Vec( x, -4.0f, 4.0f ) );
}

static int CheckCorridor( const b3vGeometry* geometry, int32_t gap )
{
	float h = b3vGeometry_GetOcclusionVoxelSize( geometry );
	VENSURE( b3vGeometry_CountOccludedPoints( geometry, gap - 1, -12, -12, 1, 24, 24 ) == 24 * 24 );
	VENSURE( b3vGeometry_CountOccludedPoints( geometry, gap, -12, -12, 1, 24, 24 ) == 0 );
	VENSURE( b3vGeometry_CountOccludedPoints( geometry, gap + 1, -12, -12, 1, 24, 24 ) == 24 * 24 );

	float x = ( (float)gap + 0.5f ) * h;
	b3vRayHit along = b3vGeometry_Raycast( geometry, Vec( x, -6.0f, 0.3f ), Vec( 0.0f, 12.0f, 0.0f ) );
	VENSURE( along.hit == false );
	b3vRayHit right = b3vGeometry_Raycast( geometry, Vec( x, 0.3f, 0.3f ), Vec( 2.0f, 0.0f, 0.0f ) );
	VENSURE( right.hit && right.voxelX == gap + 1 );
	VENSURE_SMALL( right.point.x - (float)( gap + 1 ) * h, 1e-5f );
	b3vRayHit left = b3vGeometry_Raycast( geometry, Vec( x, 0.3f, 0.3f ), Vec( -2.0f, 0.0f, 0.0f ) );
	VENSURE( left.hit && left.voxelX == gap - 1 );
	VENSURE_SMALL( left.point.x - (float)gap * h, 1e-5f );
	return 0;
}

static int ThinFeatureTest( void )
{
	static ListContext list;
	list.count = 0;
	AddWallAcrossX( &list, 0.125f );
	AddWallAcrossX( &list, 0.625f );
	AddWallAcrossX( &list, 3.375f );
	AddWallAcrossX( &list, 3.875f );
	b3vGeometryDef def = MakeDef( ListProvider, &list, 56, 56, 56, 512 );
	b3vGeometry* geometry = TestBuildGeometry( &def, 10 );
	VENSURE( geometry != NULL );

	VENSURE( CheckCorridor( geometry, 1 ) == 0 );
	VENSURE( CheckCorridor( geometry, 14 ) == 0 );
	VENSURE( b3vGeometry_IsOccludedAt( geometry, Vec( 0.1f, 0.0f, 0.0f ) ) );
	VENSURE( b3vGeometry_IsOccludedAt( geometry, Vec( 0.375f, 0.0f, 0.0f ) ) == false );
	VENSURE( b3vGeometry_IsOccludedAt( geometry, Vec( 0.6f, 0.0f, 0.0f ) ) );
	VENSURE( HalosAreConsistent( geometry ) );

	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G13

// Over-allocating allocator that fails the call with index failIndex.
typedef struct FailingAllocator
{
	int32_t calls;
	int32_t failIndex;
} FailingAllocator;

static void* FailingAlloc( size_t size, int32_t alignment, void* context )
{
	FailingAllocator* failing = (FailingAllocator*)context;
	if ( failing->calls++ == failing->failIndex )
	{
		return NULL;
	}
	uint8_t* raw = (uint8_t*)malloc( size + (size_t)alignment + sizeof( void* ) );
	if ( raw == NULL )
	{
		return NULL;
	}
	uintptr_t address = (uintptr_t)( raw + sizeof( void* ) );
	address = ( address + (uintptr_t)alignment - 1u ) & ~( (uintptr_t)alignment - 1u );
	void* memory = raw + ( address - (uintptr_t)raw );
	( (void**)memory )[-1] = raw;
	return memory;
}

static void FailingFree( void* memory, size_t size, void* context )
{
	B3V_UNUSED( size );
	B3V_UNUSED( context );
	free( ( (void**)memory )[-1] );
}

static int CountingAssert( const char* condition, const char* fileName, int lineNumber )
{
	B3V_UNUSED( condition );
	B3V_UNUSED( fileName );
	B3V_UNUSED( lineNumber );
	return 0;
}

static int ReportingAssert( const char* condition, const char* fileName, int lineNumber )
{
	printf( "BOX3D ASSERTION: %s, %s, line %d\n", condition, fileName, lineNumber );
	return 1;
}

static int InvalidDefCase( void )
{
	b3vGeometryDef defs[16];
	for ( int32_t i = 0; i < VARRAY_COUNT( defs ); ++i )
	{
		defs[i] = MakeDef( NULL, NULL, 14, 14, 14, 8 );
	}
	defs[0].internalValue = 0;
	defs[1].voxelSize = 0.0f;
	defs[2].voxelCountX = 0;
	defs[3].voxelCountY = 13;
	defs[4].voxelCountZ = -7;
	defs[5].blockCapacity = 0;
	defs[6].blockCapacity = 9;
	defs[7].maxRegionsPerFrame = 0;
	defs[8].maxTrianglesPerFrame = 0;
	defs[9].maxTrianglesPerRegion = 0;
	defs[10].maxGatherWorkPerFrame = 0;
	defs[11].triangleStagingCapacity = defs[11].maxTrianglesPerFrame - 1;
	defs[12].maxSubdivDepth = B3V_MAX_SUBDIV_DEPTH + 1;
	defs[13].colliderBucketCount = 100;
	defs[14].taskSystem.workerCount = 0;
	defs[15].taskSystem.workerCount = B3V_MAX_WORKERS + 1;

	// Creation asserts on an invalid definition and returns NULL when execution continues.
	b3SetAssertFcn( CountingAssert );
	int32_t created = 0;
	for ( int32_t i = 0; i < VARRAY_COUNT( defs ); ++i )
	{
		created += b3vGeometry_Create( defs + i ) != NULL;
	}
	b3vGeometry* none = b3vGeometry_Create( NULL );
	b3SetAssertFcn( ReportingAssert );

	VENSURE( created == 0 && none == NULL );
	VENSURE( b3vComputeGeometryMemory( NULL ) == -1 );
	VENSURE( b3vComputeGeometryMemory( defs + 1 ) == -1 );
	VENSURE( b3vGetByteCount() == 0 );
	b3vGeometry_Destroy( NULL );
	return 0;
}

static int AllocationFailureCase( void )
{
	b3vGeometryDef def = MakeDef( NULL, NULL, 14, 14, 14, 8 );
	FailingAllocator failing = { 0, 0 };
	b3vAllocator allocator = { FailingAlloc, FailingFree, &failing };
	b3vSetAllocator( &allocator );

	int32_t failures = 0;
	bool leaked = false;
	b3vGeometry* geometry = NULL;
	while ( geometry == NULL && failures < 100 && leaked == false )
	{
		failing.calls = 0;
		failing.failIndex = failures;
		geometry = b3vGeometry_Create( &def );
		if ( geometry == NULL )
		{
			leaked = b3vGetByteCount() != 0;
			failures += 1;
		}
	}
	int64_t bytes = b3vGetByteCount();
	b3vGeometry_Destroy( geometry );
	int64_t remaining = b3vGetByteCount();
	b3vSetAllocator( NULL );

	VENSURE( leaked == false && geometry != NULL );
	VENSURE( failures >= 18 );
	VENSURE( bytes == b3vComputeGeometryMemory( &def ) );
	VENSURE( remaining == 0 );
	return 0;
}

static int MemoryCase( void )
{
	b3vGeometryDef def = b3vDefaultGeometryDef();
	int64_t bytes = b3vComputeGeometryMemory( &def );
	VENSURE( bytes > 0 && bytes <= 65 * B3V_MIB );

	int64_t before = b3vGetByteCount();
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	VENSURE( b3vGetByteCount() - before == bytes );
	VENSURE( b3vGeometry_GetStats( geometry ).byteCount == bytes );
	printf( "    G13 default geometry bytes %lld\n", (long long)bytes );
	b3vGeometry_Destroy( geometry );

	def = MakeDef( NULL, NULL, 21, 7, 35, 5 );
	def.triangleStagingCapacity = 4001;
	def.maxRegionsPerFrame = 3;
	geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	VENSURE( b3vGetByteCount() == b3vComputeGeometryMemory( &def ) );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int MemoryTest( void )
{
	VRUN_SUBTEST( MemoryCase );
	VRUN_SUBTEST( InvalidDefCase );
	VRUN_SUBTEST( AllocationFailureCase );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G14

typedef struct BufferChecksums
{
	uint32_t sdf;
	uint32_t occlusion;
	uint32_t index;
	uint32_t occupancy;
	int64_t samples;
	int64_t leaves;
	int32_t blocks;
} BufferChecksums;

static bool BuildChecksums( const b3vGeometryDef* def, BufferChecksums* sums )
{
	b3vGeometry* geometry = BuildCounted( def, &sums->samples, &sums->leaves );
	if ( geometry == NULL )
	{
		return false;
	}
	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );
	sums->sdf = b3vChecksum( view.sdfPool, view.blockCapacity * B3V_BLOCK_SAMPLE_COUNT );
	sums->occlusion = b3vChecksum( view.occlusionPool, view.blockCapacity * B3V_BLOCK_OCCLUSION_WORDS * 8 );
	sums->index = b3vChecksum( view.blockIndexTable, SlotCount( view ) * 4 );
	sums->occupancy = b3vChecksum( view.blockOccupancy, SlotCount( view ) * 2 );
	sums->blocks = b3vGeometry_GetStats( geometry ).allocatedBlocks;
	b3vGeometry_Destroy( geometry );
	return true;
}

static int DeterminismTest( void )
{
	// Box and ground plane scene.
	static ListContext list;
	list.count = 0;
	AddQuad( &list, Vec( -20.0f, PLANE_HEIGHT, -20.0f ), Vec( -20.0f, PLANE_HEIGHT, 20.0f ), Vec( 20.0f, PLANE_HEIGHT, 20.0f ),
			 Vec( 20.0f, PLANE_HEIGHT, -20.0f ) );
	b3AABB box = { { -3.1f, 1.3f, -1.7f }, { 4.2f, 8.4f, 5.6f } };
	TestBoxContext boxContext = TestMakeBoxContext( box );
	b3vTriangleCursor cursor = { 0 };
	cursor.workBudget = 100;
	int32_t written = TestBoxProvider( box, &cursor, list.triangles + list.count, 12, &boxContext );
	VENSURE( written == 12 );
	list.count += written;

	b3vGeometryDef def = MakeDef( ListProvider, &list, 56, 56, 56, 512 );
	// The second pass also slices regions across frames.
	for ( int32_t pass = 0; pass < 2; ++pass )
	{
		def.maxTrianglesPerFrame = pass == 0 ? 4000 : 37;

		BufferChecksums serial, shuffled;
		def.taskSystem = TestSerialTasks();
		VENSURE( BuildChecksums( &def, &serial ) );
		def.taskSystem = TestShuffledTasks( 7 );
		VENSURE( BuildChecksums( &def, &shuffled ) );

		VENSURE( serial.blocks > 100 );
		VENSURE( serial.sdf == shuffled.sdf );
		VENSURE( serial.occlusion == shuffled.occlusion );
		VENSURE( serial.index == shuffled.index );
		VENSURE( serial.occupancy == shuffled.occupancy );
		VENSURE( serial.samples == shuffled.samples && serial.leaves == shuffled.leaves );
		VENSURE( serial.blocks == shuffled.blocks );
		printf( "    G14 pass %d blocks %d sdf %08x occlusion %08x index %08x occupancy %08x\n", pass, serial.blocks, serial.sdf,
				serial.occlusion, serial.index, serial.occupancy );
	}
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G15

static int HeaderIsolationTest( void )
{
	// The compile time check at the top of this file does the work.
#if !defined( B3V_GEOMETRY_HEADER ) || !defined( B3V_TYPES_HEADER ) || !defined( B3V_BASE_HEADER )
#error "geometry header chain is incomplete"
#endif
	return 0;
}

// G16

typedef struct BoundaryContext
{
	TestPlaneContext plane;
	ListContext extra;
} BoundaryContext;

// The extra triangle and the plane never reach the same query box, so one source serves each region.
static int32_t BoundaryProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
								 void* context )
{
	BoundaryContext* boundary = (BoundaryContext*)context;
	if ( TriangleOverlaps( boundary->extra.triangles, localBounds ) )
	{
		return ListProvider( localBounds, cursor, triangles, capacity, &boundary->extra );
	}
	return TestPlaneProvider( localBounds, cursor, triangles, capacity, &boundary->plane );
}

static int BoundaryFallbackTest( void )
{
	const float h = 0.5f;
	b3Pos focus = Focus( 35.0f, 0.0f, 0.0f );
	float yz = 2.25f * h;

	// Front side toward -X, at x = 71.5 h.
	TestPlaneContext plane = TestMakePlaneContext( Vec( -1.0f, 0.0f, 0.0f ), -71.5f * h );
	b3vGeometryDef def = MakeDef( TestPlaneProvider, &plane, 56, 14, 14, 32 );
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	VENSURE( TestStepGeometryUntilComplete( geometry, focus, 4 ) > 0 );

	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );
	VENSURE( PoolIndex( view, 9, 0, 0 ) == B3V_NULL_BLOCK );
	VENSURE( PoolIndex( view, 10, 0, 0 ) != B3V_NULL_BLOCK );

	b3Vec3 half = Vec( 69.5f * h, yz, yz );
	b3Vec3 near = Vec( 69.9f * h, yz, yz );
	float atHalf = b3vGeometry_SampleSdf( geometry, half );
	float atNear = b3vGeometry_SampleSdf( geometry, near );
	VENSURE_SMALL( atHalf - 1.75f * h, 0.01f );
	VENSURE_SMALL( atNear - 1.55f * h, 0.01f );
	// Continuous with the allocated block across the boundary.
	VENSURE_SMALL( b3vGeometry_SampleSdf( geometry, Vec( 69.999f * h, yz, yz ) ) - 1.5f * h, 0.01f );
	VENSURE_SMALL( b3vGeometry_SampleSdf( geometry, Vec( 70.001f * h, yz, yz ) ) - 1.5f * h, 0.01f );

	b3vSdfCell cell;
	VENSURE( b3vGeometry_SampleSdfCell( geometry, half, &cell ) );
	VENSURE( cell.allocated );
	for ( int32_t k = 0; k < 8; ++k )
	{
		if ( ( k & 1 ) == 0 )
		{
			VENSURE( cell.distances[k] == 2.0f * h );
		}
		else
		{
			VENSURE_SMALL( cell.distances[k] - 1.5f * h, 0.01f );
		}
	}

	for ( int32_t l = 0; l <= 5; ++l )
	{
		b3Vec3 p = Vec( ( 63.0f + (float)l + 0.5f ) * h, yz, yz );
		VENSURE( b3vGeometry_SampleSdf( geometry, p ) == 2.0f * h );
		VENSURE( b3vGeometry_SampleSdfCell( geometry, p, &cell ) == false );
	}

	// With block 9 allocated by a remote triangle, the halo path gives the same boundary values.
	static BoundaryContext boundary;
	boundary.plane = TestMakePlaneContext( Vec( -1.0f, 0.0f, 0.0f ), -71.5f * h );
	boundary.extra.count = 0;
	AddTriangle( &boundary.extra, Vec( 64.0f * h, 0.5f, 0.5f ), Vec( 64.0f * h, 1.5f, 0.5f ), Vec( 64.0f * h, 0.5f, 1.5f ) );
	def.triangleProvider = BoundaryProvider;
	def.triangleProviderContext = &boundary;
	b3vGeometry* reference = b3vGeometry_Create( &def );
	VENSURE( reference != NULL );
	VENSURE( TestStepGeometryUntilComplete( reference, focus, 4 ) > 0 );
	VENSURE( PoolIndex( b3vGeometry_GetBufferView( reference ), 9, 0, 0 ) != B3V_NULL_BLOCK );
	VENSURE_SMALL( b3vGeometry_SampleSdf( reference, half ) - atHalf, 1e-6f );
	VENSURE_SMALL( b3vGeometry_SampleSdf( reference, near ) - atNear, 1e-6f );
	VENSURE( HalosAreConsistent( reference ) );

	b3vGeometry_Destroy( reference );
	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// G17

// Finds an unallocated block in layer y = 2. With openAbove all 7 upper neighbors must be unallocated,
// otherwise the +x neighbor must be allocated.
static bool FindOverflowBlock( b3vGeometryBufferView view, bool openAbove, int32_t* bx, int32_t* bz )
{
	for ( int32_t z = view.windowMinBlockZ; z < view.windowMinBlockZ + view.blockCountZ; ++z )
	{
		for ( int32_t x = view.windowMinBlockX; x < view.windowMinBlockX + view.blockCountX; ++x )
		{
			if ( PoolIndex( view, x, 2, z ) != B3V_NULL_BLOCK )
			{
				continue;
			}

			bool open = true;
			for ( int32_t e = 1; e < 8; ++e )
			{
				open = open && PoolIndex( view, x + ( e & 1 ), 2 + ( ( e >> 1 ) & 1 ), z + ( e >> 2 ) ) == B3V_NULL_BLOCK;
			}

			if ( openAbove ? open : PoolIndex( view, x + 1, 2, z ) != B3V_NULL_BLOCK )
			{
				*bx = x;
				*bz = z;
				return true;
			}
		}
	}
	return false;
}

static int CheckUnallocatedRead( const b3vGeometry* geometry, b3Vec3 p )
{
	b3vSdfCell cell;
	VENSURE( b3vGeometry_SampleSdf( geometry, p ) == 1.0f );
	VENSURE( b3vGeometry_SampleSdfCell( geometry, p, &cell ) == false );
	VENSURE( cell.allocated == false );
	return 0;
}

static int OverflowReadCase( const b3vGeometry* geometry )
{
	const float h = 0.5f;
	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );

	// (1) Every upper neighbor is unallocated: interior and boundary points on the plane read +2h.
	int32_t bx = 0, bz = 0;
	VENSURE( FindOverflowBlock( view, true, &bx, &bz ) );
	for ( int32_t l = 0; l < 7; ++l )
	{
		for ( int32_t m = 0; m < 7; ++m )
		{
			b3Vec3 p = Vec( ( (float)( 7 * bx + l ) + 0.5f ) * h, PLANE_HEIGHT, ( (float)( 7 * bz + m ) + 0.5f ) * h );
			VENSURE( CheckUnallocatedRead( geometry, p ) == 0 );
		}
	}
	VENSURE( b3vGeometry_IsOccluded( geometry, 14 * bx + 6, 40, 14 * bz + 6 ) == false );

	// (2) The +x neighbor is allocated.
	VENSURE( FindOverflowBlock( view, false, &bx, &bz ) );
	int32_t neighbor = PoolIndex( view, bx + 1, 2, bz );
	for ( int32_t ky = 0; ky <= 5; ++ky )
	{
		for ( int32_t kz = 0; kz <= 5; ++kz )
		{
			float gy = (float)( 14 + ky ) + 0.4f;
			float gz = (float)( 7 * bz + kz ) + 0.6f;
			for ( int32_t l = 0; l <= 5; ++l )
			{
				b3Vec3 p = Vec( ( (float)( 7 * bx + l ) + 0.3f ) * h, gy * h, gz * h );
				VENSURE( CheckUnallocatedRead( geometry, p ) == 0 );
			}

			b3Vec3 p = Vec( ( (float)( 7 * bx + 6 ) + 0.7f ) * h, gy * h, gz * h );
			// Section 9.2 fractions, which differ from 0.7, 0.4 and 0.6 by the rounding of p.
			b3Vec3 g = Vec( p.x / h, p.y / h, p.z / h );
			b3Vec3 f = Vec( g.x - floorf( g.x ), g.y - floorf( g.y ), g.z - floorf( g.z ) );
			float expected = 0.0f;
			for ( int32_t k = 0; k < 8; ++k )
			{
				int32_t cx = k & 1, cy = ( k >> 1 ) & 1, cz = k >> 2;
				float w = ( cx ? f.x : 1.0f - f.x ) * ( cy ? f.y : 1.0f - f.y ) * ( cz ? f.z : 1.0f - f.z );
				float d = 2.0f;
				if ( cx == 1 )
				{
					d = b3vDecodeSdf( BlockCodes( view, neighbor )[b3vBlockSampleIndex( 0, ky + cy, kz + cz )] );
				}
				expected += w * ( d * h );
			}

			b3vSdfCell cell;
			VENSURE_SMALL( b3vGeometry_SampleSdf( geometry, p ) - expected, 1e-6f );
			VENSURE( b3vGeometry_SampleSdfCell( geometry, p, &cell ) );
			VENSURE( cell.allocated );
		}
	}

	// The neighbor codes near the plane are real surface codes, not the unset value.
	VENSURE( BlockCodes( view, neighbor )[b3vBlockSampleIndex( 0, 5, 3 )] != B3V_SDF_UNSET );
	return 0;
}

static int PoolSaturationTest( void )
{
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), PLANE_HEIGHT );
	b3vGeometryDef def = MakeDef( TestPlaneProvider, &plane, 224, 56, 14, 64 );
	b3vGeometry* geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	int64_t bytes = b3vGetByteCount();
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 10 ) > 0 );
	VENSURE( b3vGetByteCount() == bytes );

	// The plane touches 32 x 2 columns in 2 layers: 128 regions for 64 blocks. An allocation count equal
	// to the capacity means the free list is empty.
	b3vGeometryStats stats = b3vGeometry_GetStats( geometry );
	VENSURE( stats.allocatedBlocks == 64 );
	VENSURE( stats.blockOverflows == 128 - 64 );
	VENSURE( BlockTableIsConsistent( geometry ) );
	VENSURE( HalosAreConsistent( geometry ) );
	VENSURE( OverflowReadCase( geometry ) == 0 );

	b3vGeometryBufferView view = b3vGeometry_GetBufferView( geometry );
	size_t indexBytes = (size_t)SlotCount( view ) * sizeof( int32_t );
	size_t sdfBytes = (size_t)view.blockCapacity * B3V_BLOCK_SAMPLE_COUNT;
	size_t occlusionBytes = (size_t)view.blockCapacity * B3V_BLOCK_OCCLUSION_WORDS * sizeof( uint64_t );
	uint8_t* copy = (uint8_t*)malloc( indexBytes + sdfBytes + occlusionBytes );
	VENSURE( copy != NULL );
	memcpy( copy, view.blockIndexTable, indexBytes );
	memcpy( copy + indexBytes, view.sdfPool, sdfBytes );
	memcpy( copy + indexBytes + sdfBytes, view.occlusionPool, occlusionBytes );

	b3vGeometry_RequestFullBuild( geometry );
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 10 ) > 0 );
	bool same = memcmp( copy, view.blockIndexTable, indexBytes ) == 0 &&
				memcmp( copy + indexBytes, view.sdfPool, sdfBytes ) == 0 &&
				memcmp( copy + indexBytes + sdfBytes, view.occlusionPool, occlusionBytes ) == 0;
	free( copy );
	VENSURE( same );
	stats = b3vGeometry_GetStats( geometry );
	VENSURE( stats.allocatedBlocks == 64 );
	VENSURE( stats.blockOverflows == 2 * 64 );
	VENSURE( b3vGetByteCount() == bytes );

	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// Window control and anchor handling

static int ControlTest( void )
{
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), PLANE_HEIGHT );
	b3vGeometryDef def = MakeDef( TestPlaneProvider, &plane, 56, 56, 56, 512 );
	def.anchor = Focus( 4096.0f, -512.0f, 1024.0f );
	b3vGeometry* geometry = TestBuildGeometry( &def, 4 );
	VENSURE( geometry != NULL );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 128 );
	b3Vec3 anchor = b3vPosToVec3( b3vGeometry_GetAnchor( geometry ) );
	VENSURE( anchor.x == 4096.0f && anchor.y == -512.0f && anchor.z == 1024.0f );
	VENSURE_SMALL( b3vGeometry_SampleSdf( geometry, Vec( 1.0f, 10.5f, 1.0f ) ) - 0.25f, 0.01f );

	b3vGeometry_Clear( geometry );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 0 );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) );
	VENSURE( b3vGeometry_SampleSdf( geometry, Vec( 1.0f, 10.5f, 1.0f ) ) == 1.0f );
	b3vGeometry_Step( geometry, def.anchor );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 0 );
	VENSURE( BlockTableIsConsistent( geometry ) );

	b3vGeometry_RequestFullBuild( geometry );
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 4 ) > 0 );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 128 );

	// A rebuild frees blocks that no triangle reaches any more.
	plane.offset = 1000.0f;
	plane.revision = 2u;
	b3vGeometry_RequestFullBuild( geometry );
	VENSURE( TestStepGeometryUntilComplete( geometry, def.anchor, 4 ) > 0 );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 0 );
	VENSURE( BlockTableIsConsistent( geometry ) );
	b3vGeometry_Destroy( geometry );

	// Clearing drops a partially gathered region.
	TestManyTriangleContext many = TestMakeManyTriangleContext( 1000 );
	def = SingleRegionDef( TestManyTriangleProvider, &many, 300 );
	geometry = b3vGeometry_Create( &def );
	VENSURE( geometry != NULL );
	b3vGeometry_Step( geometry, def.anchor );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) == false );
	b3vGeometry_Clear( geometry );
	VENSURE( b3vGeometry_IsBuildComplete( geometry ) );
	b3vGeometry_Step( geometry, def.anchor );
	VENSURE( many.stats.callCount == 1 );
	b3vGeometry_Destroy( geometry );

	// Without a provider every region is empty.
	def = MakeDef( NULL, NULL, 14, 14, 14, 8 );
	geometry = TestBuildGeometry( &def, 4 );
	VENSURE( geometry != NULL );
	VENSURE( b3vGeometry_GetStats( geometry ).allocatedBlocks == 0 );
	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

// Debug draw

typedef struct DrawCounts
{
	int32_t points;
	int32_t boxes;
	int32_t spheres;
	int32_t capsules;
} DrawCounts;

static void CountPoint( b3Pos p, float size, uint32_t color, void* context )
{
	B3V_UNUSED( p );
	B3V_UNUSED( size );
	B3V_UNUSED( color );
	( (DrawCounts*)context )->points += 1;
}

static void CountBox( b3Pos center, b3Quat rotation, b3Vec3 halfExtents, uint32_t color, void* context )
{
	B3V_UNUSED( center );
	B3V_UNUSED( rotation );
	B3V_UNUSED( halfExtents );
	B3V_UNUSED( color );
	( (DrawCounts*)context )->boxes += 1;
}

static void CountSphere( b3Pos center, float radius, uint32_t color, void* context )
{
	B3V_UNUSED( center );
	B3V_UNUSED( radius );
	B3V_UNUSED( color );
	( (DrawCounts*)context )->spheres += 1;
}

static void CountCapsule( b3Pos p1, b3Pos p2, float radius, uint32_t color, void* context )
{
	B3V_UNUSED( p1 );
	B3V_UNUSED( p2 );
	B3V_UNUSED( radius );
	B3V_UNUSED( color );
	( (DrawCounts*)context )->capsules += 1;
}

static DrawCounts DrawWith( const b3vGeometry* geometry, uint32_t flags, float cullRadius, int32_t maxPrimitives )
{
	DrawCounts counts = { 0, 0, 0, 0 };
	b3vDebugDraw draw = b3vDefaultDebugDraw();
	draw.drawPointFcn = CountPoint;
	draw.drawBoxFcn = CountBox;
	draw.drawSphereFcn = CountSphere;
	draw.drawCapsuleFcn = CountCapsule;
	draw.context = &counts;
	draw.flags = flags;
	draw.cullRadius = cullRadius;
	draw.maxPrimitives = maxPrimitives;
	b3vGeometry_Draw( geometry, &draw );
	return counts;
}

static int DebugDrawTest( void )
{
	TestPlaneContext plane;
	b3vGeometry* geometry = BuildPlaneGeometry( &plane );
	VENSURE( geometry != NULL );

	VENSURE( DrawWith( geometry, B3V_DRAW_GEOMETRY_BLOCKS, 1000.0f, 100000 ).boxes == 128 );
	VENSURE( DrawWith( geometry, B3V_DRAW_GEOMETRY_BLOCKS, 1000.0f, 10 ).boxes == 10 );
	VENSURE( DrawWith( geometry, B3V_DRAW_OCCLUSION, 1000.0f, 100000 ).points == 64 * 392 );
	// Codes 120..136 are the samples within 1/8 voxel of the surface, which this plane does not have.
	VENSURE( DrawWith( geometry, B3V_DRAW_SDF_SURFACE, 1000.0f, 100000 ).points == 0 );
	DrawCounts near = DrawWith( geometry, B3V_DRAW_OCCLUSION, 2.0f, 100000 );
	VENSURE( near.points == 0 );
	VENSURE( DrawWith( geometry, 0u, 1000.0f, 100000 ).boxes == 0 );

	b3vGeometry_RequestFullBuild( geometry );
	VENSURE( DrawWith( geometry, B3V_DRAW_BUILD_QUEUE, 1000.0f, 100000 ).boxes == 512 );

	b3vDynamicCollider colliders[3];
	colliders[0] = b3vMakeSphereCollider( b3Vec3_zero, 1.0f );
	colliders[1] = b3vMakeCapsuleCollider( Vec( 3.0f, 0.0f, 0.0f ), b3Quat_identity, 0.5f, 1.0f );
	colliders[2] = b3vMakeBoxCollider( Vec( -3.0f, 0.0f, 0.0f ), b3Quat_identity, Vec( 1.0f, 1.0f, 1.0f ) );
	b3vGeometry_SetColliders( geometry, colliders, 3 );
	DrawCounts shapes = DrawWith( geometry, B3V_DRAW_COLLIDERS, 100.0f, 100 );
	VENSURE( shapes.spheres == 1 && shapes.capsules == 1 && shapes.boxes == 1 );

	// A draw adapter without callbacks and a missing adapter are both ignored.
	b3vDebugDraw empty = b3vDefaultDebugDraw();
	empty.flags = 0xFFFFFFFFu;
	b3vGeometry_Draw( geometry, &empty );
	b3vGeometry_Draw( geometry, NULL );

	b3vGeometry_Destroy( geometry );

	// A plane on a lattice layer produces surface points.
	TestPlaneContext flat = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), 10.0f );
	b3vGeometryDef def = MakeDef( TestPlaneProvider, &flat, 56, 56, 56, 512 );
	geometry = TestBuildGeometry( &def, 4 );
	VENSURE( geometry != NULL );
	VENSURE( DrawWith( geometry, B3V_DRAW_SDF_SURFACE, 1000.0f, 100000 ).points == 64 * 49 );
	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

int VortexelGeometryTest( void )
{
	VRUN_SUBTEST( TriRefLayoutTest );		   // G1
	VRUN_SUBTEST( TriRefDecodeTest );		   // G2
	VRUN_SUBTEST( SdfCodecTest );			   // G3
	VRUN_SUBTEST( BlockMappingTest );		   // G4
	VRUN_SUBTEST( PlaneBuildTest );			   // G5
	VRUN_SUBTEST( HaloConsistencyTest );	   // G6
	VRUN_SUBTEST( FrameSpreadingTest );		   // G7
	VRUN_SUBTEST( SubdivisionEquivalenceTest ); // G8
	VRUN_SUBTEST( SubdivisionExtentStopTest );
	VRUN_SUBTEST( ManualBuildTest );		   // G9
	VRUN_SUBTEST( ScrollingTest );			   // G10
	VRUN_SUBTEST( CollidersTest );			   // G11
	VRUN_SUBTEST( RaycastTest );			   // G12
	VRUN_SUBTEST( ThinFeatureTest );
	VRUN_SUBTEST( MemoryTest );				   // G13
	VRUN_SUBTEST( DeterminismTest );		   // G14
	VRUN_SUBTEST( HeaderIsolationTest );	   // G15
	VRUN_SUBTEST( BoundaryFallbackTest );	   // G16
	VRUN_SUBTEST( PoolSaturationTest );		   // G17
	VRUN_SUBTEST( ControlTest );
	VRUN_SUBTEST( DebugDrawTest );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}
