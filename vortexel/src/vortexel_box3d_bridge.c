// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_box3d_bridge.h"

#include "vortexel_internal.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"
#include "box3d/constants.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define B3V_BRIDGE_BVH_STACK 64
#define BRIDGE_FNV_OFFSET 14695981039346656037ull
#define BRIDGE_FNV_PRIME 1099511628211ull
#define BRIDGE_LEAF_TYPE 3u
#define BRIDGE_MAX_SCRATCH ( 1 << 24 )

typedef struct b3vBridgeRegion
{
	uint64_t ticket;
	uint64_t fingerprint;
	uint64_t staticRevision;
	int32_t shapeCount;
	int32_t shapeIdx;
	int32_t meshBvhStack[B3V_BRIDGE_BVH_STACK];
	int32_t meshBvhTop;
	int32_t leafNode;
	int32_t leafTriOffset;
	int32_t compoundChildIdx;
	int32_t compoundSubcursor;
	int32_t rowOffset;
	int32_t columnOffset;
	int32_t cellTriangle;
	int32_t faceIndex;
	int32_t fanTriangle;
	int32_t written;
	int32_t padding;
} b3vBridgeRegion;

B3V_STATIC_ASSERT( sizeof( b3vBridgeRegion ) == 336, "b3vBridgeRegion must be 336 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, ticket ) == 0, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, fingerprint ) == 8, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, staticRevision ) == 16, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, shapeCount ) == 24, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, shapeIdx ) == 28, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, meshBvhStack ) == 32, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, meshBvhTop ) == 288, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, leafNode ) == 292, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, leafTriOffset ) == 296, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, compoundChildIdx ) == 300, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, compoundSubcursor ) == 304, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, rowOffset ) == 308, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, columnOffset ) == 312, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, cellTriangle ) == 316, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, faceIndex ) == 320, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, fanTriangle ) == 324, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, written ) == 328, "b3vBridgeRegion layout" );
B3V_STATIC_ASSERT( offsetof( b3vBridgeRegion, padding ) == 332, "b3vBridgeRegion layout" );

struct b3vBridge
{
	b3vBridgeDef def;
	b3ShapeId* shapeScratch;
	b3ShapeId* regionShapes;
	b3vBridgeRegion* region;
	uint64_t staticRevision;
	uint64_t nextTicket;
	b3vBridgeStats stats;
	int32_t maxMeshBvhTop;
	int32_t hullFanEdge;
};

typedef enum CollectMode
{
	collectRegion = 0,
	collectColliders = 1,
	collectWind = 2,
} CollectMode;

typedef struct CollectContext
{
	const b3vBridge* bridge;
	b3ShapeId* ids;
	int32_t count;
	int32_t capacity;
	int32_t dropped;
	CollectMode mode;
} CollectContext;

typedef struct SliceContext
{
	b3vBridge* bridge;
	b3vBridgeRegion* region;
	b3vTriangle* triangles;
	int32_t capacity;
	int32_t written;
	int32_t budget;
	int32_t spent;
	b3WorldTransform bodyTransform;
} SliceContext;

static uint64_t HashBytes( uint64_t hash, const void* data, size_t byteCount )
{
	const uint8_t* bytes = (const uint8_t*)data;
	for ( size_t i = 0; i < byteCount; ++i )
	{
		hash ^= (uint64_t)bytes[i];
		hash *= BRIDGE_FNV_PRIME;
	}
	return hash;
}

static uint64_t HashU64( uint64_t hash, uint64_t value )
{
	return HashBytes( hash, &value, sizeof( value ) );
}

static uint64_t HashI32( uint64_t hash, int32_t value )
{
	return HashBytes( hash, &value, sizeof( value ) );
}

static uint64_t HashFloat( uint64_t hash, float value )
{
	return HashBytes( hash, &value, sizeof( value ) );
}

static uint64_t HashPointer( uint64_t hash, const void* pointer )
{
	uintptr_t value = (uintptr_t)pointer;
	return HashBytes( hash, &value, sizeof( value ) );
}

static uint64_t HashVec3( uint64_t hash, b3Vec3 v )
{
	hash = HashFloat( hash, v.x );
	hash = HashFloat( hash, v.y );
	return HashFloat( hash, v.z );
}

static uint64_t Mix64( uint64_t a, uint64_t b )
{
	uint64_t x = a ^ ( b * 0x9E3779B97F4A7C15ull );
	x ^= x >> 30;
	x *= 0xBF58476D1CE4E5B9ull;
	x ^= x >> 27;
	x *= 0x94D049BB133111EBull;
	x ^= x >> 31;
	return x;
}

static b3AABB EmptyBox( void )
{
	b3AABB box;
	box.lowerBound = (b3Vec3){ FLT_MAX, FLT_MAX, FLT_MAX };
	box.upperBound = (b3Vec3){ -FLT_MAX, -FLT_MAX, -FLT_MAX };
	return box;
}

static b3AABB AddPoint( b3AABB box, b3Vec3 p )
{
	box.lowerBound = b3Min( box.lowerBound, p );
	box.upperBound = b3Max( box.upperBound, p );
	return box;
}

static bool Overlaps( b3AABB a, b3AABB b )
{
	return a.lowerBound.x <= b.upperBound.x && b.lowerBound.x <= a.upperBound.x && a.lowerBound.y <= b.upperBound.y &&
		   b.lowerBound.y <= a.upperBound.y && a.lowerBound.z <= b.upperBound.z && b.lowerBound.z <= a.upperBound.z;
}

static b3Vec3 BoxCorner( b3AABB box, int32_t index )
{
	b3Vec3 p;
	p.x = ( index & 1 ) != 0 ? box.upperBound.x : box.lowerBound.x;
	p.y = ( index & 2 ) != 0 ? box.upperBound.y : box.lowerBound.y;
	p.z = ( index & 4 ) != 0 ? box.upperBound.z : box.lowerBound.z;
	return p;
}

static b3AABB TransformBox( b3Transform transform, b3AABB box )
{
	b3AABB result = EmptyBox();
	for ( int32_t i = 0; i < 8; ++i )
	{
		result = AddPoint( result, b3TransformPoint( transform, BoxCorner( box, i ) ) );
	}
	return result;
}

static b3AABB ShapeSpaceBox( b3WorldTransform transform, b3Pos anchor, b3AABB localBounds )
{
	b3AABB result = EmptyBox();
	for ( int32_t i = 0; i < 8; ++i )
	{
		b3Pos world = b3vToWorld( anchor, BoxCorner( localBounds, i ) );
		result = AddPoint( result, b3InvTransformWorldPoint( transform, world ) );
	}
	return result;
}

static b3AABB InverseTransformBox( b3Transform transform, b3AABB box )
{
	b3AABB result = EmptyBox();
	for ( int32_t i = 0; i < 8; ++i )
	{
		result = AddPoint( result, b3InvTransformPoint( transform, BoxCorner( box, i ) ) );
	}
	return result;
}

static b3AABB ScaleBox( b3AABB box, b3Vec3 scale )
{
	b3Vec3 a = b3Mul( box.lowerBound, scale );
	b3Vec3 b = b3Mul( box.upperBound, scale );
	b3AABB result;
	result.lowerBound = b3Min( a, b );
	result.upperBound = b3Max( a, b );
	return result;
}

static b3AABB UnscaleBox( b3AABB box, b3Vec3 scale )
{
	b3Vec3 inverse = { 1.0f / scale.x, 1.0f / scale.y, 1.0f / scale.z };
	return ScaleBox( box, inverse );
}

static b3AABB TriangleBox( b3Vec3 a, b3Vec3 b, b3Vec3 c )
{
	b3AABB box;
	box.lowerBound = b3Min( a, b3Min( b, c ) );
	box.upperBound = b3Max( a, b3Max( b, c ) );
	return box;
}

static bool CollectShape( b3ShapeId shapeId, void* context )
{
	CollectContext* collect = (CollectContext*)context;
	if ( b3Shape_IsValid( shapeId ) == false || b3Shape_IsSensor( shapeId ) )
	{
		return true;
	}

	const b3vBridgeDef* def = &collect->bridge->def;
	b3BodyType bodyType = b3Body_GetType( b3Shape_GetBody( shapeId ) );
	bool thin = ( b3Shape_GetFilter( shapeId ).categoryBits & def->thinCategoryBits ) != 0;
	bool accept = false;

	if ( collect->mode == collectRegion )
	{
		accept = bodyType == b3_staticBody && thin == false;
	}
	else if ( collect->mode == collectColliders )
	{
		if ( bodyType == b3_staticBody )
		{
			b3ShapeType shapeType = b3Shape_GetType( shapeId );
			bool primitive = shapeType == b3_sphereShape || shapeType == b3_capsuleShape;
			accept = thin || ( def->includeStaticPrimitives && primitive );
		}
		else if ( bodyType == b3_kinematicBody )
		{
			accept = def->includeKinematic;
		}
		else
		{
			accept = def->includeDynamic;
		}
	}
	else
	{
		accept = bodyType == b3_dynamicBody;
	}

	if ( accept == false )
	{
		return true;
	}

	if ( collect->count < collect->capacity )
	{
		collect->ids[collect->count] = shapeId;
		collect->count += 1;
	}
	else
	{
		collect->dropped += 1;
	}
	return true;
}

static int CompareShapeIds( const void* a, const void* b )
{
	uint64_t ka = b3StoreShapeId( *(const b3ShapeId*)a );
	uint64_t kb = b3StoreShapeId( *(const b3ShapeId*)b );
	return ka < kb ? -1 : ( ka > kb ? 1 : 0 );
}

static int32_t CollectSorted( b3vBridge* bridge, b3AABB localBounds, b3QueryFilter filter, CollectMode mode,
							  b3ShapeId* ids )
{
	CollectContext collect;
	collect.bridge = bridge;
	collect.ids = ids;
	collect.count = 0;
	collect.capacity = bridge->def.shapeScratchCapacity;
	collect.dropped = 0;
	collect.mode = mode;

	b3AABB worldBox = b3vLocalToWorldAABB( bridge->def.anchor, localBounds );
	(void)b3World_OverlapAABB( bridge->def.worldId, worldBox, filter, CollectShape, &collect );
	bridge->stats.droppedShapes += collect.dropped;

	if ( collect.count > 1 )
	{
		qsort( ids, (size_t)collect.count, sizeof( b3ShapeId ), CompareShapeIds );
	}
	return collect.count;
}

static uint64_t HashShape( uint64_t hash, b3ShapeId shapeId )
{
	b3ShapeType type = b3Shape_GetType( shapeId );
	b3WorldTransform transform = b3Body_GetTransform( b3Shape_GetBody( shapeId ) );
	hash = HashU64( hash, b3StoreShapeId( shapeId ) );
	hash = HashI32( hash, (int32_t)type );
	hash = HashBytes( hash, &transform.p.x, sizeof( transform.p.x ) );
	hash = HashBytes( hash, &transform.p.y, sizeof( transform.p.y ) );
	hash = HashBytes( hash, &transform.p.z, sizeof( transform.p.z ) );
	hash = HashVec3( hash, transform.q.v );
	hash = HashFloat( hash, transform.q.s );

	switch ( type )
	{
		case b3_meshShape:
		{
			b3Mesh mesh = b3Shape_GetMesh( shapeId );
			hash = HashPointer( hash, mesh.data );
			if ( mesh.data != NULL )
			{
				hash = HashU64( hash, mesh.data->hash );
				hash = HashI32( hash, mesh.data->byteCount );
			}
			hash = HashVec3( hash, mesh.scale );
			break;
		}

		case b3_heightShape:
		{
			const b3HeightFieldData* heightField = b3Shape_GetHeightField( shapeId );
			hash = HashPointer( hash, heightField );
			if ( heightField != NULL )
			{
				hash = HashU64( hash, heightField->hash );
				hash = HashI32( hash, heightField->byteCount );
			}
			break;
		}

		case b3_hullShape:
		{
			const b3HullData* hull = b3Shape_GetHull( shapeId );
			hash = HashPointer( hash, hull );
			if ( hull != NULL )
			{
				hash = HashU64( hash, hull->hash );
				hash = HashI32( hash, hull->byteCount );
			}
			break;
		}

		case b3_compoundShape:
		{
			const b3CompoundData* compound = b3Shape_GetCompound( shapeId );
			hash = HashPointer( hash, compound );
			if ( compound != NULL )
			{
				hash = HashVec3( hash, compound->bounds.lowerBound );
				hash = HashVec3( hash, compound->bounds.upperBound );
				hash = HashI32( hash, compound->byteCount );
				hash = HashI32( hash, compound->nodeCount );
				hash = HashI32( hash, compound->capsuleCount );
				hash = HashI32( hash, compound->hullCount );
				hash = HashI32( hash, compound->meshCount );
				hash = HashI32( hash, compound->sphereCount );
			}
			break;
		}

		default:
			break;
	}
	return hash;
}

static uint64_t Fingerprint( const b3vBridge* bridge, uint64_t staticRevision, int32_t count )
{
	uint64_t hash = HashU64( BRIDGE_FNV_OFFSET, staticRevision );
	for ( int32_t i = 0; i < count; ++i )
	{
		hash = HashShape( hash, bridge->regionShapes[i] );
	}
	return hash;
}

static void ResetChildSubcursor( b3vBridgeRegion* region )
{
	region->meshBvhTop = -1;
	region->leafNode = -1;
	region->leafTriOffset = 0;
	region->rowOffset = 0;
	region->columnOffset = 0;
	region->cellTriangle = 0;
	region->faceIndex = 0;
	region->fanTriangle = 0;
}

static void ResetSubcursor( b3vBridgeRegion* region )
{
	ResetChildSubcursor( region );
	region->compoundChildIdx = 0;
	region->compoundSubcursor = 0;
}

static bool Spend( SliceContext* slice )
{
	if ( slice->spent >= slice->budget )
	{
		return false;
	}
	slice->spent += 1;
	return true;
}

static b3Vec3 SliceToLocal( const SliceContext* slice, b3Transform childTransform, b3Vec3 point )
{
	b3Pos world = b3TransformWorldPoint( slice->bodyTransform, b3TransformPoint( childTransform, point ) );
	return b3SubPos( world, slice->bridge->def.anchor );
}

static bool Emit( SliceContext* slice, b3Transform childTransform, b3Vec3 a, b3Vec3 b, b3Vec3 c )
{
	if ( slice->written >= slice->capacity )
	{
		return false;
	}

	b3vTriangle* triangle = slice->triangles + slice->written;
	triangle->a = SliceToLocal( slice, childTransform, a );
	triangle->b = SliceToLocal( slice, childTransform, b );
	triangle->c = SliceToLocal( slice, childTransform, c );
	slice->written += 1;
	slice->region->written += 1;
	return true;
}

static void PushNode( SliceContext* slice, int32_t node )
{
	b3vBridgeRegion* region = slice->region;
	region->meshBvhStack[region->meshBvhTop] = node;
	region->meshBvhTop += 1;
	if ( region->meshBvhTop > slice->bridge->maxMeshBvhTop )
	{
		slice->bridge->maxMeshBvhTop = region->meshBvhTop;
	}
}

static bool EmitMesh( SliceContext* slice, b3Mesh mesh, b3Transform childTransform, b3AABB box )
{
	b3vBridgeRegion* region = slice->region;
	const b3MeshData* data = mesh.data;
	if ( data == NULL || data->nodeCount <= 0 )
	{
		return true;
	}

	if ( data->treeHeight >= B3V_BRIDGE_BVH_STACK )
	{
		if ( region->meshBvhTop == -1 )
		{
			slice->bridge->stats.droppedShapes += 1;
		}
		return true;
	}

	const b3MeshNode* nodes = b3GetMeshNodes( data );
	const b3Vec3* vertices = b3GetMeshVertices( data );
	const b3MeshTriangle* triangles = b3GetMeshTriangles( data );
	if ( nodes == NULL || vertices == NULL || triangles == NULL )
	{
		return true;
	}

	b3AABB meshBox = UnscaleBox( box, mesh.scale );
	bool flip = mesh.scale.x * mesh.scale.y * mesh.scale.z < 0.0f;

	if ( region->meshBvhTop == -1 )
	{
		region->meshBvhTop = 0;
		region->leafNode = -1;
		region->leafTriOffset = 0;
		PushNode( slice, 0 );
	}

	for ( ;; )
	{
		if ( region->leafNode >= 0 )
		{
			const b3MeshNode* leaf = nodes + region->leafNode;
			int32_t count = (int32_t)leaf->data.asLeaf.triangleCount;
			int32_t first = (int32_t)leaf->triangleOffset;
			while ( region->leafTriOffset < count )
			{
				if ( Spend( slice ) == false )
				{
					return false;
				}

				b3MeshTriangle triangle = triangles[first + region->leafTriOffset];
				b3Vec3 v1 = vertices[triangle.index1];
				b3Vec3 v2 = vertices[triangle.index2];
				b3Vec3 v3 = vertices[triangle.index3];
				if ( Overlaps( TriangleBox( v1, v2, v3 ), meshBox ) )
				{
					b3Vec3 a = b3Mul( mesh.scale, v1 );
					b3Vec3 b = b3Mul( mesh.scale, flip ? v3 : v2 );
					b3Vec3 c = b3Mul( mesh.scale, flip ? v2 : v3 );
					if ( Emit( slice, childTransform, a, b, c ) == false )
					{
						return false;
					}
				}
				region->leafTriOffset += 1;
			}
			region->leafNode = -1;
			region->leafTriOffset = 0;
		}

		if ( region->meshBvhTop == 0 )
		{
			return true;
		}

		int32_t index = region->meshBvhStack[region->meshBvhTop - 1];
		if ( Spend( slice ) == false )
		{
			return false;
		}
		region->meshBvhTop -= 1;
		slice->bridge->stats.bvhNodesPopped += 1;

		const b3MeshNode* node = nodes + index;
		b3AABB nodeBox;
		nodeBox.lowerBound = node->lowerBound;
		nodeBox.upperBound = node->upperBound;
		if ( Overlaps( nodeBox, meshBox ) == false )
		{
			continue;
		}

		if ( node->data.asLeaf.type == BRIDGE_LEAF_TYPE )
		{
			region->leafNode = index;
			region->leafTriOffset = 0;
			continue;
		}

		B3V_ASSERT( region->meshBvhTop + 2 <= B3V_BRIDGE_BVH_STACK );
		if ( region->meshBvhTop + 2 > B3V_BRIDGE_BVH_STACK )
		{
			slice->bridge->stats.droppedShapes += 1;
			region->meshBvhTop = 0;
			return true;
		}
		PushNode( slice, index + (int32_t)node->data.asNode.childOffset );
		PushNode( slice, index + 1 );
	}
}

static bool EmitHull( SliceContext* slice, const b3HullData* hull, b3Transform childTransform, b3AABB box )
{
	b3vBridgeRegion* region = slice->region;
	if ( hull == NULL || hull->version != B3_HULL_VERSION )
	{
		return true;
	}

	const b3Vec3* points = b3GetHullPoints( hull );
	const b3HullHalfEdge* edges = b3GetHullEdges( hull );
	const b3HullFace* faces = b3GetHullFaces( hull );
	const b3Plane* planes = b3GetHullPlanes( hull );
	if ( points == NULL || edges == NULL || faces == NULL || planes == NULL )
	{
		return true;
	}

	while ( region->faceIndex < hull->faceCount )
	{
		int32_t first = (int32_t)faces[region->faceIndex].edge;
		int32_t edge;
		if ( region->fanTriangle == 0 )
		{
			if ( Spend( slice ) == false )
			{
				return false;
			}

			b3AABB faceBox = EmptyBox();
			edge = first;
			int32_t guard = 0;
			do
			{
				faceBox = AddPoint( faceBox, points[edges[edge].origin] );
				edge = (int32_t)edges[edge].next;
				guard += 1;
			}
			while ( edge != first && guard < hull->edgeCount );

			if ( Overlaps( faceBox, box ) == false )
			{
				region->faceIndex += 1;
				region->fanTriangle = 0;
				slice->bridge->hullFanEdge = -1;
				continue;
			}

			edge = (int32_t)edges[first].next;
			slice->bridge->hullFanEdge = edge;
		}
		else
		{
			edge = slice->bridge->hullFanEdge;
			if ( edge < 0 || edge >= hull->edgeCount )
			{
				edge = (int32_t)edges[first].next;
				for ( int32_t k = 0; k < region->fanTriangle; ++k )
				{
					edge = (int32_t)edges[edge].next;
				}
				slice->bridge->hullFanEdge = edge;
			}
		}

		b3Vec3 normal = planes[region->faceIndex].normal;
		b3Vec3 origin = points[edges[first].origin];
		while ( (int32_t)edges[edge].next != first )
		{
			if ( region->fanTriangle > 0 && Spend( slice ) == false )
			{
				return false;
			}

			int32_t next = (int32_t)edges[edge].next;
			b3Vec3 b = points[edges[edge].origin];
			b3Vec3 c = points[edges[next].origin];
			bool swap = b3Dot( b3Cross( b3Sub( b, origin ), b3Sub( c, origin ) ), normal ) < 0.0f;
			if ( Emit( slice, childTransform, origin, swap ? c : b, swap ? b : c ) == false )
			{
				return false;
			}
			region->fanTriangle += 1;
			edge = next;
			slice->bridge->hullFanEdge = edge;
		}

		region->faceIndex += 1;
		region->fanTriangle = 0;
		slice->bridge->hullFanEdge = -1;
	}
	return true;
}

static int32_t FloorCell( float value, int32_t upper )
{
	if ( !( value >= -1.0f ) )
	{
		return -1;
	}
	if ( value > (float)upper )
	{
		return upper;
	}
	return (int32_t)floorf( value );
}

static b3Vec3 HeightFieldCorner( const b3HeightFieldData* heightField, const uint16_t* heights, int32_t row,
								 int32_t column )
{
	int32_t index = row * heightField->columnCount + column;
	float height = heightField->minHeight + heightField->heightScale * (float)heights[index];
	b3Vec3 corner = { (float)column, height, (float)row };
	return b3Mul( heightField->scale, corner );
}

static bool EmitHeightField( SliceContext* slice, const b3HeightFieldData* heightField, b3AABB box )
{
	b3vBridgeRegion* region = slice->region;
	if ( heightField == NULL || heightField->rowCount < 2 || heightField->columnCount < 2 )
	{
		return true;
	}

	const uint16_t* heights = b3GetHeightFieldCompressedHeights( heightField );
	const uint8_t* materials = b3GetHeightFieldMaterialIndices( heightField );
	if ( heights == NULL )
	{
		return true;
	}

	b3Vec3 scale = heightField->scale;
	int32_t lastRow = heightField->rowCount - 2;
	int32_t lastColumn = heightField->columnCount - 2;
	int32_t minRow = b3vMaxInt( FloorCell( box.lowerBound.z / scale.z, heightField->rowCount ), 0 );
	int32_t maxRow = b3vMinInt( FloorCell( box.upperBound.z / scale.z, heightField->rowCount ), lastRow );
	int32_t minColumn = b3vMaxInt( FloorCell( box.lowerBound.x / scale.x, heightField->columnCount ), 0 );
	int32_t maxColumn = b3vMinInt( FloorCell( box.upperBound.x / scale.x, heightField->columnCount ), lastColumn );
	if ( minRow > maxRow || minColumn > maxColumn )
	{
		return true;
	}

	b3Transform identity = b3Transform_identity;
	while ( minRow + region->rowOffset <= maxRow )
	{
		int32_t row = minRow + region->rowOffset;
		int32_t column = minColumn + region->columnOffset;
		if ( Spend( slice ) == false )
		{
			return false;
		}

		int32_t cell = row * ( heightField->columnCount - 1 ) + column;
		if ( materials == NULL || materials[cell] != B3_HEIGHT_FIELD_HOLE )
		{
			b3Vec3 p11 = HeightFieldCorner( heightField, heights, row, column );
			b3Vec3 p12 = HeightFieldCorner( heightField, heights, row, column + 1 );
			b3Vec3 p21 = HeightFieldCorner( heightField, heights, row + 1, column );
			b3Vec3 p22 = HeightFieldCorner( heightField, heights, row + 1, column + 1 );
			b3AABB cellBox = TriangleBox( p11, p12, p21 );
			cellBox = AddPoint( cellBox, p22 );

			if ( Overlaps( cellBox, box ) )
			{
				bool clockwise = heightField->clockwise != 0;
				if ( region->cellTriangle == 0 )
				{
					bool ok =
						clockwise ? Emit( slice, identity, p11, p12, p21 ) : Emit( slice, identity, p11, p21, p12 );
					if ( ok == false )
					{
						return false;
					}
					region->cellTriangle = 1;
				}

				bool ok = clockwise ? Emit( slice, identity, p22, p21, p12 ) : Emit( slice, identity, p22, p12, p21 );
				if ( ok == false )
				{
					return false;
				}
			}
		}

		region->cellTriangle = 0;
		region->columnOffset += 1;
		if ( minColumn + region->columnOffset > maxColumn )
		{
			region->columnOffset = 0;
			region->rowOffset += 1;
		}
	}
	return true;
}

static bool EmitCompound( SliceContext* slice, const b3CompoundData* compound, b3AABB box )
{
	b3vBridgeRegion* region = slice->region;
	if ( compound == NULL )
	{
		return true;
	}

	int32_t childCount = compound->capsuleCount + compound->hullCount + compound->meshCount + compound->sphereCount;
	while ( region->compoundChildIdx < childCount )
	{
		b3ChildShape child = b3GetCompoundChild( compound, region->compoundChildIdx );
		bool isHull = child.type == b3_hullShape && child.hull != NULL;
		bool isMesh = child.type == b3_meshShape && child.mesh.data != NULL;

		if ( region->compoundSubcursor == 0 )
		{
			if ( Spend( slice ) == false )
			{
				return false;
			}

			bool visit = false;
			if ( isHull )
			{
				visit = Overlaps( TransformBox( child.transform, child.hull->aabb ), box );
			}
			else if ( isMesh )
			{
				b3AABB bounds = ScaleBox( child.mesh.data->bounds, child.mesh.scale );
				visit = Overlaps( TransformBox( child.transform, bounds ), box );
			}

			if ( visit == false )
			{
				region->compoundChildIdx += 1;
				continue;
			}
			region->compoundSubcursor = 1;
		}

		b3AABB childBox = InverseTransformBox( child.transform, box );
		bool finished = isHull ? EmitHull( slice, child.hull, child.transform, childBox )
							   : EmitMesh( slice, child.mesh, child.transform, childBox );
		if ( finished == false )
		{
			return false;
		}

		region->compoundSubcursor = 0;
		region->compoundChildIdx += 1;
		ResetChildSubcursor( region );
	}
	return true;
}

static bool EmitShape( SliceContext* slice, b3ShapeId shapeId, b3AABB shapeBox )
{
	b3Transform identity = b3Transform_identity;
	switch ( b3Shape_GetType( shapeId ) )
	{
		case b3_meshShape:
			return EmitMesh( slice, b3Shape_GetMesh( shapeId ), identity, shapeBox );
		case b3_heightShape:
			return EmitHeightField( slice, b3Shape_GetHeightField( shapeId ), shapeBox );
		case b3_hullShape:
			return EmitHull( slice, b3Shape_GetHull( shapeId ), identity, shapeBox );
		case b3_compoundShape:
			return EmitCompound( slice, b3Shape_GetCompound( shapeId ), shapeBox );
		default:
			return true;
	}
}

static bool IsRegionValid( const b3vBridge* bridge )
{
	const b3vBridgeRegion* region = bridge->region;
	if ( bridge->staticRevision != region->staticRevision )
	{
		return false;
	}

	for ( int32_t i = 0; i < region->shapeCount; ++i )
	{
		if ( b3Shape_IsValid( bridge->regionShapes[i] ) == false )
		{
			return false;
		}
	}

	return Fingerprint( bridge, region->staticRevision, region->shapeCount ) == region->fingerprint;
}

static void StartRegion( SliceContext* slice, b3AABB localBounds, b3vTriangleCursor* cursor )
{
	b3vBridge* bridge = slice->bridge;
	b3vBridgeRegion* region = bridge->region;

	int32_t count = CollectSorted( bridge, localBounds, bridge->def.staticFilter, collectRegion, bridge->regionShapes );
	slice->spent += 1;
	bridge->stats.regionStarts += 1;

	if ( bridge->nextTicket == 0 )
	{
		bridge->nextTicket = 1;
	}

	region->ticket = bridge->nextTicket;
	bridge->nextTicket += 1;
	region->staticRevision = bridge->staticRevision;
	region->fingerprint = Fingerprint( bridge, region->staticRevision, count );
	region->shapeCount = count;
	region->shapeIdx = 0;
	region->written = 0;
	region->padding = 0;
	ResetSubcursor( region );
	slice->bridge->hullFanEdge = -1;

	cursor->state[0] = region->ticket;
	cursor->state[1] = 0;
	cursor->state[2] = 0;
	cursor->state[3] = 0;
	cursor->done = false;
	cursor->sourceRevision = Mix64( region->ticket, region->fingerprint ) | 1ull;
}

static bool IsValidBridgeDef( const b3vBridgeDef* def )
{
	if ( def->internalValue != B3V_SECRET_COOKIE )
	{
		return false;
	}
	if ( def->shapeScratchCapacity < 1 || def->shapeScratchCapacity > BRIDGE_MAX_SCRATCH )
	{
		return false;
	}
	if ( !( def->windDrag >= 0.0f ) || !isfinite( def->windDrag ) || !isfinite( def->windLift ) ||
		 !( def->windMaxSpeed >= 0.0f ) || !isfinite( def->windMaxSpeed ) )
	{
		return false;
	}
	return b3IsValidPosition( def->anchor );
}

static size_t ScratchBytes( const b3vBridgeDef* def )
{
	return (size_t)def->shapeScratchCapacity * sizeof( b3ShapeId );
}

b3vBridgeDef b3vDefaultBridgeDef( void )
{
	b3vBridgeDef def;
	memset( &def, 0, sizeof( def ) );
	def.worldId = b3_nullWorldId;
	def.anchor = b3Pos_zero;
	def.staticFilter = b3DefaultQueryFilter();
	def.thinCategoryBits = 0;
	def.movingFilter = b3DefaultQueryFilter();
	def.includeKinematic = true;
	def.includeDynamic = true;
	def.includeStaticPrimitives = true;
	def.shapeScratchCapacity = 4096;
	def.windDrag = 1.0f;
	def.windLift = 0.0f;
	def.windMaxSpeed = 10.0f;
	def.windFilter = b3DefaultQueryFilter();
	def.wakeOnWind = false;
	def.internalValue = B3V_SECRET_COOKIE;
	return def;
}

int64_t b3vComputeBridgeMemory( const b3vBridgeDef* def )
{
	if ( def == NULL || IsValidBridgeDef( def ) == false )
	{
		return -1;
	}

	int64_t scratch = b3vAlignedSize( (int64_t)ScratchBytes( def ) );
	return b3vAlignedSize( (int64_t)sizeof( b3vBridge ) ) + 2 * scratch +
		   b3vAlignedSize( (int64_t)sizeof( b3vBridgeRegion ) );
}

b3vBridge* b3vBridge_Create( const b3vBridgeDef* def )
{
	if ( def == NULL )
	{
		return NULL;
	}

	B3V_ASSERT( def->internalValue == B3V_SECRET_COOKIE );
	B3V_ASSERT( b3World_IsValid( def->worldId ) );
	B3V_ASSERT( b3GetLengthUnitsPerMeter() == 1.0f );
	if ( IsValidBridgeDef( def ) == false || b3World_IsValid( def->worldId ) == false )
	{
		return NULL;
	}

	b3vBridge* bridge = (b3vBridge*)b3vAllocZeroed( sizeof( b3vBridge ) );
	if ( bridge == NULL )
	{
		return NULL;
	}

	bridge->def = *def;
	bridge->staticRevision = 1;
	bridge->nextTicket = 1;
	bridge->shapeScratch = (b3ShapeId*)b3vAllocZeroed( ScratchBytes( def ) );
	bridge->regionShapes = (b3ShapeId*)b3vAllocZeroed( ScratchBytes( def ) );
	bridge->region = (b3vBridgeRegion*)b3vAllocZeroed( sizeof( b3vBridgeRegion ) );

	if ( bridge->shapeScratch == NULL || bridge->regionShapes == NULL || bridge->region == NULL )
	{
		b3vBridge_Destroy( bridge );
		return NULL;
	}

	ResetSubcursor( bridge->region );
	bridge->hullFanEdge = -1;
	return bridge;
}

void b3vBridge_Destroy( b3vBridge* bridge )
{
	if ( bridge == NULL )
	{
		return;
	}

	b3vFree( bridge->region, sizeof( b3vBridgeRegion ) );
	b3vFree( bridge->regionShapes, ScratchBytes( &bridge->def ) );
	b3vFree( bridge->shapeScratch, ScratchBytes( &bridge->def ) );
	b3vFree( bridge, sizeof( b3vBridge ) );
}

int32_t b3vBridge_ProvideTriangles( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles,
									int32_t capacity, void* context )
{
	b3vBridge* bridge = (b3vBridge*)context;
	if ( bridge == NULL || cursor == NULL )
	{
		return 0;
	}

	b3vBridgeRegion* region = bridge->region;
	SliceContext slice;
	slice.bridge = bridge;
	slice.region = region;
	slice.triangles = triangles;
	slice.capacity = triangles != NULL && capacity > 0 ? capacity : 0;
	slice.written = 0;
	slice.budget = cursor->workBudget;
	slice.spent = 0;
	slice.bodyTransform = b3MakeWorldTransform( b3Transform_identity );
	cursor->workSpent = 0;

	if ( cursor->state[0] != 0 && cursor->state[0] == region->ticket )
	{
		int64_t setup = 1 + (int64_t)region->shapeCount;
		if ( (int64_t)slice.budget <= setup )
		{
			bridge->stats.stalledCalls += 1;
			return 0;
		}

		slice.spent = (int32_t)setup;
		if ( IsRegionValid( bridge ) )
		{
			bridge->stats.regionResumes += 1;
		}
		else
		{
			bridge->stats.regionRestarts += 1;
			region->ticket = 0;
			StartRegion( &slice, localBounds, cursor );
		}
	}
	else
	{
		if ( slice.budget <= 0 )
		{
			bridge->stats.stalledCalls += 1;
			return 0;
		}
		StartRegion( &slice, localBounds, cursor );
	}

	while ( region->shapeIdx < region->shapeCount )
	{
		b3ShapeId shapeId = bridge->regionShapes[region->shapeIdx];
		slice.bodyTransform = b3Body_GetTransform( b3Shape_GetBody( shapeId ) );
		b3AABB shapeBox = ShapeSpaceBox( slice.bodyTransform, bridge->def.anchor, localBounds );
		if ( EmitShape( &slice, shapeId, shapeBox ) == false )
		{
			cursor->state[1] = (uint64_t)(uint32_t)region->shapeIdx | ( (uint64_t)(uint32_t)region->written << 32 );
			cursor->workSpent = slice.spent;
			return slice.written;
		}

		region->shapeIdx += 1;
		ResetSubcursor( region );
		bridge->hullFanEdge = -1;
	}

	cursor->state[1] = (uint64_t)(uint32_t)region->shapeIdx | ( (uint64_t)(uint32_t)region->written << 32 );
	cursor->done = true;
	region->ticket = 0;
	cursor->workSpent = slice.spent;
	return slice.written;
}

void b3vBridge_NotifyStaticChanged( b3vBridge* bridge )
{
	if ( bridge == NULL )
	{
		return;
	}

	bridge->staticRevision += 1;
	if ( bridge->staticRevision == 0 )
	{
		bridge->staticRevision = 1;
	}
}

b3vBridgeStats b3vBridge_GetStats( const b3vBridge* bridge )
{
	if ( bridge == NULL )
	{
		b3vBridgeStats empty;
		memset( &empty, 0, sizeof( empty ) );
		return empty;
	}
	return bridge->stats;
}

int32_t b3vBridge_GetMaxMeshBvhTop( const struct b3vBridge* bridge )
{
	return bridge != NULL ? bridge->maxMeshBvhTop : 0;
}

static b3AABB LocalShapeAABB( const b3vBridge* bridge, b3ShapeId shapeId, b3WorldTransform transform )
{
	b3Transform localTransform;
	localTransform.p = b3SubPos( transform.p, bridge->def.anchor );
	localTransform.q = transform.q;

	switch ( b3Shape_GetType( shapeId ) )
	{
		case b3_sphereShape:
		{
			b3Sphere sphere = b3Shape_GetSphere( shapeId );
			return b3ComputeSphereAABB( &sphere, localTransform );
		}

		case b3_capsuleShape:
		{
			b3Capsule capsule = b3Shape_GetCapsule( shapeId );
			return b3ComputeCapsuleAABB( &capsule, localTransform );
		}

		case b3_hullShape:
			return b3ComputeHullAABB( b3Shape_GetHull( shapeId ), localTransform );

		case b3_meshShape:
		{
			b3Mesh mesh = b3Shape_GetMesh( shapeId );
			return b3ComputeMeshAABB( mesh.data, localTransform, mesh.scale );
		}

		case b3_heightShape:
			return b3ComputeHeightFieldAABB( b3Shape_GetHeightField( shapeId ), localTransform );

		case b3_compoundShape:
			return b3ComputeCompoundAABB( b3Shape_GetCompound( shapeId ), localTransform );

		default:
		{
			b3AABB world = b3Shape_GetAABB( shapeId );
			b3AABB local;
			local.lowerBound = b3SubPos( b3ToPos( world.lowerBound ), bridge->def.anchor );
			local.upperBound = b3SubPos( b3ToPos( world.upperBound ), bridge->def.anchor );
			return local;
		}
	}
}

static b3vDynamicCollider MakeCollider( const b3vBridge* bridge, b3ShapeId shapeId )
{
	b3vDynamicCollider collider;
	memset( &collider, 0, sizeof( collider ) );

	b3BodyId bodyId = b3Shape_GetBody( shapeId );
	b3WorldTransform transform = b3Body_GetTransform( bodyId );
	bool isStatic = b3Body_GetType( bodyId ) == b3_staticBody;
	bool thin = isStatic && ( b3Shape_GetFilter( shapeId ).categoryBits & bridge->def.thinCategoryBits ) != 0;
	b3Pos worldCenter;
	b3Vec3 localCenter = b3Vec3_zero;
	bool hasLocalCenter = false;
	collider.rotation = b3Quat_identity;

	switch ( b3Shape_GetType( shapeId ) )
	{
		case b3_sphereShape:
		{
			b3Sphere sphere = b3Shape_GetSphere( shapeId );
			worldCenter = b3TransformWorldPoint( transform, sphere.center );
			collider.type = (uint32_t)b3v_colliderSphere;
			collider.halfExtents = (b3Vec3){ sphere.radius, sphere.radius, sphere.radius };
			break;
		}

		case b3_capsuleShape:
		{
			b3Capsule capsule = b3Shape_GetCapsule( shapeId );
			b3Vec3 middle = b3Lerp( capsule.center1, capsule.center2, 0.5f );
			b3Vec3 axis = b3Sub( capsule.center2, capsule.center1 );
			worldCenter = b3TransformWorldPoint( transform, middle );
			collider.type = (uint32_t)b3v_colliderCapsule;
			collider.rotation = b3MulQuat( transform.q, b3vQuatFromTo( b3Vec3_axisY, axis ) );
			collider.halfExtents = (b3Vec3){ capsule.radius, 0.5f * b3Length( axis ), capsule.radius };
			break;
		}

		case b3_hullShape:
		{
			const b3HullData* hull = b3Shape_GetHull( shapeId );
			b3AABB box = hull->aabb;
			b3Vec3 center = b3Lerp( box.lowerBound, box.upperBound, 0.5f );
			worldCenter = b3TransformWorldPoint( transform, center );
			collider.type = (uint32_t)b3v_colliderBox;
			collider.rotation = transform.q;
			collider.halfExtents = b3MulSV( 0.5f, b3Sub( box.upperBound, box.lowerBound ) );
			break;
		}

		default:
		{
			b3AABB localBox = LocalShapeAABB( bridge, shapeId, transform );
			localCenter = b3Lerp( localBox.lowerBound, localBox.upperBound, 0.5f );
			hasLocalCenter = true;
			worldCenter = b3vToWorld( bridge->def.anchor, localCenter );
			collider.type = (uint32_t)b3v_colliderBox;
			collider.halfExtents = b3MulSV( 0.5f, b3Sub( localBox.upperBound, localBox.lowerBound ) );
			break;
		}
	}

	collider.center = hasLocalCenter ? localCenter : b3SubPos( worldCenter, bridge->def.anchor );
	if ( isStatic == false )
	{
		collider.linearVelocity = b3Body_GetWorldPointVelocity( bodyId, worldCenter );
		collider.angularVelocity = b3Body_GetAngularVelocity( bodyId );
	}
	collider.flags = B3V_COLLIDER_DEFAULT_FLAGS | ( thin ? B3V_COLLIDER_THIN_STATIC : 0u );
	collider.tag = b3StoreShapeId( shapeId );
	return collider;
}

int32_t b3vBridge_GatherColliders( b3vBridge* bridge, b3AABB localBounds, b3vDynamicCollider* colliders,
								   int32_t capacity )
{
	if ( bridge == NULL )
	{
		return 0;
	}

	int32_t count =
		CollectSorted( bridge, localBounds, bridge->def.movingFilter, collectColliders, bridge->shapeScratch );
	int32_t limit = colliders != NULL ? b3vMinInt( count, capacity ) : 0;
	for ( int32_t i = 0; i < limit; ++i )
	{
		colliders[i] = MakeCollider( bridge, bridge->shapeScratch[i] );
	}
	return count;
}

int32_t b3vBridge_ApplyWind( b3vBridge* bridge, b3AABB localBounds, b3vWindSampleFcn* sampleFcn, void* sampleContext )
{
	if ( bridge == NULL || sampleFcn == NULL )
	{
		return 0;
	}

	int32_t count = CollectSorted( bridge, localBounds, bridge->def.windFilter, collectWind, bridge->shapeScratch );
	int32_t applied = 0;
	for ( int32_t i = 0; i < count; ++i )
	{
		b3ShapeId shapeId = bridge->shapeScratch[i];
		b3WorldTransform transform = b3Body_GetTransform( b3Shape_GetBody( shapeId ) );
		b3AABB localBox = LocalShapeAABB( bridge, shapeId, transform );
		b3Vec3 localCenter = b3Lerp( localBox.lowerBound, localBox.upperBound, 0.5f );
		b3Vec3 wind = sampleFcn( localCenter, sampleContext );
		if ( b3IsValidVec3( wind ) == false )
		{
			continue;
		}
		b3Shape_ApplyWind( shapeId, wind, bridge->def.windDrag, bridge->def.windLift, bridge->def.windMaxSpeed,
						   bridge->def.wakeOnWind );
		applied += 1;
	}
	return applied;
}

b3Pos b3vBridge_GetAnchor( const b3vBridge* bridge )
{
	return bridge != NULL ? bridge->def.anchor : b3Pos_zero;
}

b3WorldId b3vBridge_GetWorld( const b3vBridge* bridge )
{
	return bridge != NULL ? bridge->def.worldId : b3_nullWorldId;
}
