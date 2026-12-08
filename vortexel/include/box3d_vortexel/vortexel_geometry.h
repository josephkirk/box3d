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
	const uint16_t* blockOccupancy;
	/// blockCapacity * 512 codes. Sample (lx, ly, lz) at (lz * 8 + ly) * 8 + lx.
	const uint8_t* sdfPool;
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

B3V_API float b3vGeometry_GetOcclusionVoxelSize( const b3vGeometry* geometry );

B3V_API bool b3vGeometry_IsOccluded( const b3vGeometry* geometry, int32_t voxelX, int32_t voxelY, int32_t voxelZ );

B3V_API bool b3vGeometry_IsOccludedAt( const b3vGeometry* geometry, b3Vec3 localPosition );

B3V_API int32_t b3vGeometry_CountOccludedPoints( const b3vGeometry* geometry, int32_t voxelX, int32_t voxelY,
												 int32_t voxelZ, int32_t countX, int32_t countY, int32_t countZ );

B3V_API int32_t b3vGeometry_GetBlockOccupancy( const b3vGeometry* geometry, int32_t blockX, int32_t blockY,
											   int32_t blockZ );

B3V_API float b3vGeometry_GetTerrainComplexity( const b3vGeometry* geometry, b3Vec3 localPosition );

/// DDA ray cast against Hi-Res Occlusion. translation is the full ray; at most B3V_MAX_RAY_STEPS voxels.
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
