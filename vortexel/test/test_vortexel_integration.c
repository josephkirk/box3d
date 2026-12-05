// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel.h"
#include "vortexel_internal.h"
#include "vortexel_test_helpers.h"
#include "vortexel_test_macros.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define INTEGRATION_MAX_TRIANGLES 16384
#define INTEGRATION_HUGE_BUDGET 1000000000
#define INTEGRATION_MAX_CALLS 100000

int VortexelIntegrationTest( void );

static b3vTriangle s_reference[INTEGRATION_MAX_TRIANGLES];
static b3vTriangle s_sliced[INTEGRATION_MAX_TRIANGLES];

typedef struct GatherRun
{
	int32_t count;
	int32_t calls;
	int32_t stalls;
	int32_t badCalls;
	bool done;
} GatherRun;

static b3WorldId CreateTestWorld( b3Vec3 gravity )
{
	b3WorldDef def = b3DefaultWorldDef();
	def.gravity = gravity;
	return b3CreateWorld( &def );
}

static b3Pos OffsetPos( b3Pos anchor, float x, float y, float z )
{
	b3Vec3 offset = { x, y, z };
	return b3OffsetPos( anchor, offset );
}

static b3BodyId CreateBody( b3WorldId world, b3BodyType type, b3Pos position, b3Quat rotation )
{
	b3BodyDef def = b3DefaultBodyDef();
	def.type = type;
	def.position = position;
	def.rotation = rotation;
	return b3CreateBody( world, &def );
}

static b3AABB LocalBox( b3Vec3 center, b3Vec3 halfExtents )
{
	b3AABB box;
	box.lowerBound = b3Sub( center, halfExtents );
	box.upperBound = b3Add( center, halfExtents );
	return box;
}

static b3vBridgeDef MakeBridgeDef( b3WorldId world, b3Pos anchor )
{
	b3vBridgeDef def = b3vDefaultBridgeDef();
	def.worldId = world;
	def.anchor = anchor;
	return def;
}

static GatherRun Gather( b3vBridge* bridge, b3AABB box, b3vTriangle* out, int32_t outCapacity, int32_t capacityPerCall,
						 int32_t budgetPerCall, int32_t shapeCount )
{
	GatherRun run;
	memset( &run, 0, sizeof( run ) );
	b3vTriangleCursor cursor;
	memset( &cursor, 0, sizeof( cursor ) );

	while ( run.done == false && run.calls < INTEGRATION_MAX_CALLS )
	{
		int32_t capacity = b3vMinInt( capacityPerCall, outCapacity - run.count );
		bool resume = cursor.state[0] != 0;
		cursor.workBudget = budgetPerCall;
		cursor.workSpent = 0;
		int32_t n = b3vBridge_ProvideTriangles( box, &cursor, out + run.count, capacity, bridge );
		run.calls += 1;

		if ( n < 0 || n > capacity || cursor.workSpent < 0 || cursor.workSpent > cursor.workBudget )
		{
			run.badCalls += 1;
		}

		bool stalled = n == 0 && cursor.workSpent == 0 && cursor.done == false;
		if ( stalled )
		{
			run.stalls += 1;
		}
		else
		{
			int32_t setup = resume ? 1 + shapeCount : 1;
			if ( n == 0 && cursor.workSpent <= setup && cursor.done == false )
			{
				run.badCalls += 1;
			}
		}

		run.count += n;
		run.done = cursor.done;
	}
	return run;
}

static GatherRun GatherSingle( b3vBridge* bridge, b3AABB box, b3vTriangle* out )
{
	return Gather( bridge, box, out, INTEGRATION_MAX_TRIANGLES, INTEGRATION_MAX_TRIANGLES, INTEGRATION_HUGE_BUDGET, 0 );
}

static b3Vec3 TriangleNormal( const b3vTriangle* triangle )
{
	return b3Cross( b3Sub( triangle->b, triangle->a ), b3Sub( triangle->c, triangle->a ) );
}

static b3Vec3 TriangleCentroid( const b3vTriangle* triangle )
{
	return b3MulSV( 1.0f / 3.0f, b3Add( triangle->a, b3Add( triangle->b, triangle->c ) ) );
}

static bool IsBoxCorner( b3Vec3 p, b3Vec3 center, b3Vec3 halfExtents, float tolerance )
{
	b3Vec3 d = b3Sub( p, center );
	return fabsf( fabsf( d.x ) - halfExtents.x ) <= tolerance && fabsf( fabsf( d.y ) - halfExtents.y ) <= tolerance &&
		   fabsf( fabsf( d.z ) - halfExtents.z ) <= tolerance;
}

static bool CheckBoxTriangles( const b3vTriangle* triangles, int32_t count, b3Vec3 center, b3Vec3 halfExtents,
							   float tolerance )
{
	for ( int32_t i = 0; i < count; ++i )
	{
		const b3vTriangle* t = triangles + i;
		if ( IsBoxCorner( t->a, center, halfExtents, tolerance ) == false ||
			 IsBoxCorner( t->b, center, halfExtents, tolerance ) == false ||
			 IsBoxCorner( t->c, center, halfExtents, tolerance ) == false )
		{
			return false;
		}

		if ( b3Dot( TriangleNormal( t ), b3Sub( TriangleCentroid( t ), center ) ) <= 0.0f )
		{
			return false;
		}
	}
	return true;
}

static int BridgeTrianglesTest( void )
{
	b3Pos anchor = { 100.0f, 0.0f, -50.0f };
	b3WorldId world = CreateTestWorld( b3Vec3_zero );
	b3ShapeDef shapeDef = b3DefaultShapeDef();

	b3Vec3 meshExtent = { 1.0f, 0.5f, 0.75f };
	b3MeshData* meshData = b3CreateBoxMesh( b3Vec3_zero, meshExtent, false );
	b3BodyId meshBody = CreateBody( world, b3_staticBody, OffsetPos( anchor, 10.0f, 1.0f, 0.0f ), b3Quat_identity );
	b3Vec3 unitScale = { 1.0f, 1.0f, 1.0f };
	b3CreateMeshShape( meshBody, &shapeDef, meshData, unitScale );

	b3BoxHull hull = b3MakeBoxHull( 0.5f, 1.0f, 0.25f );
	b3BodyId hullBody = CreateBody( world, b3_staticBody, OffsetPos( anchor, 20.0f, 1.0f, 0.0f ), b3Quat_identity );
	b3CreateHullShape( hullBody, &shapeDef, &hull.base );

	b3Vec3 gridScale = { 1.0f, 1.0f, 2.0f };
	b3HeightFieldData* heightField = b3CreateGrid( 5, 6, gridScale, false );
	b3BodyId gridBody = CreateBody( world, b3_staticBody, OffsetPos( anchor, 30.0f, 0.0f, 0.0f ), b3Quat_identity );
	b3CreateHeightFieldShape( gridBody, &shapeDef, heightField );

	b3vBridgeDef bridgeDef = MakeBridgeDef( world, anchor );
	int64_t before = b3vGetByteCount();
	b3vBridge* bridge = b3vBridge_Create( &bridgeDef );
	VENSURE( bridge != NULL );
	VENSURE( b3vGetByteCount() - before == b3vComputeBridgeMemory( &bridgeDef ) );
	VENSURE( b3vBridge_GetWorld( bridge ).index1 == world.index1 );
	b3Pos bridgeAnchor = b3vBridge_GetAnchor( bridge );
	VENSURE( bridgeAnchor.x == anchor.x && bridgeAnchor.y == anchor.y && bridgeAnchor.z == anchor.z );

	b3Vec3 meshCenter = { 10.0f, 1.0f, 0.0f };
	b3Vec3 searchExtent = { 3.0f, 3.0f, 3.0f };
	GatherRun run = GatherSingle( bridge, LocalBox( meshCenter, searchExtent ), s_reference );
	VENSURE( run.done && run.calls == 1 && run.badCalls == 0 && run.count == 12 );
	VENSURE( CheckBoxTriangles( s_reference, run.count, meshCenter, meshExtent, 1.0e-5f ) );

	b3Vec3 hullCenter = { 20.0f, 1.0f, 0.0f };
	b3Vec3 hullExtent = { 0.5f, 1.0f, 0.25f };
	run = GatherSingle( bridge, LocalBox( hullCenter, searchExtent ), s_reference );
	VENSURE( run.done && run.badCalls == 0 && run.count == 12 );
	VENSURE( CheckBoxTriangles( s_reference, run.count, hullCenter, hullExtent, 1.0e-5f ) );

	b3AABB gridBox;
	gridBox.lowerBound = (b3Vec3){ 29.0f, -1.0f, -1.0f };
	gridBox.upperBound = (b3Vec3){ 36.0f, 1.0f, 9.0f };
	run = GatherSingle( bridge, gridBox, s_reference );
	VENSURE( run.done && run.badCalls == 0 && run.count == 2 * 4 * 5 );
	for ( int32_t i = 0; i < run.count; ++i )
	{
		const b3vTriangle* t = s_reference + i;
		b3Vec3 n = b3Normalize( TriangleNormal( t ) );
		VENSURE( n.y > 0.999f );
		const b3Vec3* vertices = &t->a;
		for ( int32_t k = 0; k < 3; ++k )
		{
			b3Vec3 v = vertices[k];
			VENSURE( fabsf( v.y ) < 0.01f );
			VENSURE( v.x >= 30.0f - 1.0e-5f && v.x <= 35.0f + 1.0e-5f && v.z >= -1.0e-5f && v.z <= 8.0f + 1.0e-5f );
			VENSURE_SMALL( v.x - floorf( v.x + 0.5f ), 1.0e-5f );
			VENSURE_SMALL( 0.5f * v.z - floorf( 0.5f * v.z + 0.5f ), 1.0e-5f );
		}
	}

	b3vBridgeStats stats = b3vBridge_GetStats( bridge );
	VENSURE( stats.regionStarts == 3 && stats.regionResumes == 0 && stats.stalledCalls == 0 );

	b3vBridge_Destroy( bridge );
	b3DestroyWorld( world );
	b3DestroyMesh( meshData );
	b3DestroyHeightField( heightField );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

#if defined( BOX3D_DOUBLE_PRECISION )
static int BridgeLargeWorldOffsetTest( void );

static int BridgeLargeWorldTest( void )
{
	b3Pos anchor = { 1.0e6, 0.0, 1.0e6 };
	b3WorldId world = CreateTestWorld( b3Vec3_zero );
	b3ShapeDef shapeDef = b3DefaultShapeDef();

	b3Vec3 meshExtent = { 0.5f, 0.5f, 0.5f };
	b3MeshData* meshData = b3CreateBoxMesh( b3Vec3_zero, meshExtent, false );
	b3BodyId meshBody = CreateBody( world, b3_staticBody, OffsetPos( anchor, 3.0f, 1.0f, 2.0f ), b3Quat_identity );
	b3Vec3 unitScale = { 1.0f, 1.0f, 1.0f };
	b3CreateMeshShape( meshBody, &shapeDef, meshData, unitScale );

	b3BoxHull hull = b3MakeBoxHull( 0.25f, 0.75f, 0.5f );
	b3BodyId hullBody = CreateBody( world, b3_staticBody, OffsetPos( anchor, -3.0f, 1.0f, -2.0f ), b3Quat_identity );
	b3CreateHullShape( hullBody, &shapeDef, &hull.base );

	b3vBridgeDef bridgeDef = MakeBridgeDef( world, anchor );
	b3vBridge* bridge = b3vBridge_Create( &bridgeDef );
	VENSURE( bridge != NULL );

	b3Vec3 searchExtent = { 2.0f, 2.0f, 2.0f };
	b3Vec3 meshCenter = { 3.0f, 1.0f, 2.0f };
	GatherRun run = GatherSingle( bridge, LocalBox( meshCenter, searchExtent ), s_reference );
	VENSURE( run.done && run.badCalls == 0 && run.count == 12 );
	VENSURE( CheckBoxTriangles( s_reference, run.count, meshCenter, meshExtent, 1.0e-3f ) );

	b3Vec3 hullCenter = { -3.0f, 1.0f, -2.0f };
	b3Vec3 hullExtent = { 0.25f, 0.75f, 0.5f };
	run = GatherSingle( bridge, LocalBox( hullCenter, searchExtent ), s_reference );
	VENSURE( run.done && run.badCalls == 0 && run.count == 12 );
	VENSURE( CheckBoxTriangles( s_reference, run.count, hullCenter, hullExtent, 1.0e-3f ) );

	b3vBridge_Destroy( bridge );
	b3DestroyWorld( world );
	b3DestroyMesh( meshData );
	VENSURE( b3vGetByteCount() == 0 );
	return BridgeLargeWorldOffsetTest();
}
#endif

static bool NearVec3( b3Vec3 a, b3Vec3 b, float tolerance )
{
	return fabsf( a.x - b.x ) <= tolerance && fabsf( a.y - b.y ) <= tolerance && fabsf( a.z - b.z ) <= tolerance;
}

static const b3vDynamicCollider* FindCollider( const b3vDynamicCollider* colliders, int32_t count, b3ShapeId shapeId )
{
	uint64_t tag = b3StoreShapeId( shapeId );
	for ( int32_t i = 0; i < count; ++i )
	{
		if ( colliders[i].tag == tag )
		{
			return colliders + i;
		}
	}
	return NULL;
}

static b3Vec3 ExpectedPointVelocity( b3BodyId bodyId, b3Pos worldPoint )
{
	b3Vec3 r = b3SubPos( worldPoint, b3Body_GetWorldCenter( bodyId ) );
	return b3Add( b3Body_GetLinearVelocity( bodyId ), b3Cross( b3Body_GetAngularVelocity( bodyId ), r ) );
}

static int BridgeCollidersTest( void )
{
	b3Pos anchor = { 5.0f, 0.0f, 5.0f };
	uint64_t thinBit = 0x10u;
	b3WorldId world = CreateTestWorld( b3Vec3_zero );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.filter.categoryBits = 0x1u;

	b3BodyId sphereBody = CreateBody( world, b3_dynamicBody, OffsetPos( anchor, 0.0f, 2.0f, 0.0f ), b3Quat_identity );
	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	b3ShapeId sphereShape = b3CreateSphereShape( sphereBody, &shapeDef, &sphere );
	b3Body_SetLinearVelocity( sphereBody, (b3Vec3){ 1.0f, 2.0f, 3.0f } );
	b3Body_SetAngularVelocity( sphereBody, (b3Vec3){ 0.0f, 0.0f, 4.0f } );

	b3Quat capsuleRotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, 0.5f * B3_PI );
	b3BodyId capsuleBody = CreateBody( world, b3_dynamicBody, OffsetPos( anchor, 3.0f, 2.0f, 0.0f ), capsuleRotation );
	b3Capsule capsule = { { 0.0f, -0.5f, 0.0f }, { 0.0f, 0.5f, 0.0f }, 0.25f };
	b3ShapeId capsuleShape = b3CreateCapsuleShape( capsuleBody, &shapeDef, &capsule );
	b3Body_SetLinearVelocity( capsuleBody, (b3Vec3){ -1.0f, 0.0f, 0.5f } );

	b3Quat boxRotation = b3MakeQuatFromAxisAngle( b3Vec3_axisY, B3_PI / 6.0f );
	b3BodyId boxBody = CreateBody( world, b3_dynamicBody, OffsetPos( anchor, -3.0f, 2.0f, 0.0f ), boxRotation );
	b3BoxHull boxHull = b3MakeBoxHull( 0.5f, 0.25f, 1.0f );
	b3ShapeId boxShape = b3CreateHullShape( boxBody, &shapeDef, &boxHull.base );
	b3Sphere tip = { { 1.5f, 0.0f, 0.0f }, 0.2f };
	b3ShapeId tipShape = b3CreateSphereShape( boxBody, &shapeDef, &tip );
	b3Body_SetLinearVelocity( boxBody, (b3Vec3){ 0.0f, 0.0f, -1.0f } );
	b3Body_SetAngularVelocity( boxBody, (b3Vec3){ 0.0f, 3.0f, 0.0f } );

	b3ShapeDef thinDef = b3DefaultShapeDef();
	thinDef.filter.categoryBits = thinBit;
	b3BodyId thinBody = CreateBody( world, b3_staticBody, OffsetPos( anchor, 0.0f, 0.0f, 4.0f ), b3Quat_identity );
	b3BoxHull thinHull = b3MakeBoxHull( 2.0f, 0.1f, 2.0f );
	b3ShapeId thinShape = b3CreateHullShape( thinBody, &thinDef, &thinHull.base );

	b3BodyId staticBody = CreateBody( world, b3_staticBody, OffsetPos( anchor, 0.0f, 0.0f, -4.0f ), b3Quat_identity );
	b3BoxHull staticHull = b3MakeBoxHull( 1.0f, 0.5f, 1.0f );
	b3ShapeId staticShape = b3CreateHullShape( staticBody, &shapeDef, &staticHull.base );

	b3BodyId ballBody = CreateBody( world, b3_staticBody, OffsetPos( anchor, 0.0f, 0.0f, 8.0f ), b3Quat_identity );
	b3Sphere ball = { { 0.0f, 0.0f, 0.0f }, 0.75f };
	b3ShapeId ballShape = b3CreateSphereShape( ballBody, &shapeDef, &ball );

	b3vBridgeDef bridgeDef = MakeBridgeDef( world, anchor );
	bridgeDef.thinCategoryBits = thinBit;
	b3vBridge* bridge = b3vBridge_Create( &bridgeDef );
	VENSURE( bridge != NULL );

	b3Vec3 everywhere = { 20.0f, 20.0f, 20.0f };
	b3AABB all = LocalBox( b3Vec3_zero, everywhere );
	b3vDynamicCollider colliders[16];
	int32_t count = b3vBridge_GatherColliders( bridge, all, colliders, 16 );
	VENSURE( count == 6 );
	VENSURE( FindCollider( colliders, count, staticShape ) == NULL );
	for ( int32_t i = 1; i < count; ++i )
	{
		VENSURE( colliders[i - 1].tag < colliders[i].tag );
	}

	const b3vDynamicCollider* c = FindCollider( colliders, count, sphereShape );
	VENSURE( c != NULL && c->type == (uint32_t)b3v_colliderSphere && c->flags == B3V_COLLIDER_DEFAULT_FLAGS );
	VENSURE( NearVec3( c->center, (b3Vec3){ 0.0f, 2.0f, 0.0f }, 1.0e-5f ) && c->halfExtents.x == 0.5f );
	VENSURE( NearVec3( c->linearVelocity, (b3Vec3){ 1.0f, 2.0f, 3.0f }, 1.0e-4f ) );
	VENSURE( NearVec3( c->angularVelocity, (b3Vec3){ 0.0f, 0.0f, 4.0f }, 1.0e-4f ) );

	c = FindCollider( colliders, count, capsuleShape );
	VENSURE( c != NULL && c->type == (uint32_t)b3v_colliderCapsule );
	VENSURE( NearVec3( c->center, (b3Vec3){ 3.0f, 2.0f, 0.0f }, 1.0e-5f ) );
	VENSURE_SMALL( c->halfExtents.x - 0.25f, 1.0e-6f );
	VENSURE_SMALL( c->halfExtents.y - 0.5f, 1.0e-6f );
	VENSURE( NearVec3( b3RotateVector( c->rotation, b3Vec3_axisY ), b3RotateVector( capsuleRotation, b3Vec3_axisY ),
					   1.0e-5f ) );
	VENSURE( NearVec3( c->linearVelocity, (b3Vec3){ -1.0f, 0.0f, 0.5f }, 1.0e-4f ) );

	c = FindCollider( colliders, count, boxShape );
	VENSURE( c != NULL && c->type == (uint32_t)b3v_colliderBox );
	VENSURE( NearVec3( c->center, (b3Vec3){ -3.0f, 2.0f, 0.0f }, 1.0e-5f ) );
	VENSURE( NearVec3( c->halfExtents, (b3Vec3){ 0.5f, 0.25f, 1.0f }, 1.0e-5f ) );
	VENSURE( fabsf( b3Dot( c->rotation.v, boxRotation.v ) + c->rotation.s * boxRotation.s ) > 0.99999f );
	b3Pos boxWorldCenter = b3vToWorld( anchor, c->center );
	VENSURE( NearVec3( c->linearVelocity, ExpectedPointVelocity( boxBody, boxWorldCenter ), 1.0e-4f ) );
	VENSURE( b3Length( b3Sub( c->linearVelocity, b3Body_GetLinearVelocity( boxBody ) ) ) > 0.1f );
	VENSURE( NearVec3( c->angularVelocity, (b3Vec3){ 0.0f, 3.0f, 0.0f }, 1.0e-4f ) );

	c = FindCollider( colliders, count, tipShape );
	VENSURE( c != NULL && c->type == (uint32_t)b3v_colliderSphere );
	b3Vec3 tipLocal = b3SubPos( b3TransformWorldPoint( b3Body_GetTransform( boxBody ), tip.center ), anchor );
	VENSURE( NearVec3( c->center, tipLocal, 1.0e-5f ) && c->halfExtents.x == 0.2f );
	VENSURE(
		NearVec3( c->linearVelocity, ExpectedPointVelocity( boxBody, b3vToWorld( anchor, c->center ) ), 1.0e-4f ) );

	c = FindCollider( colliders, count, thinShape );
	VENSURE( c != NULL && c->type == (uint32_t)b3v_colliderBox );
	VENSURE( c->flags == ( B3V_COLLIDER_DEFAULT_FLAGS | B3V_COLLIDER_THIN_STATIC ) );
	VENSURE( NearVec3( c->center, (b3Vec3){ 0.0f, 0.0f, 4.0f }, 1.0e-5f ) );
	VENSURE( NearVec3( c->linearVelocity, b3Vec3_zero, 0.0f ) && NearVec3( c->angularVelocity, b3Vec3_zero, 0.0f ) );

	c = FindCollider( colliders, count, ballShape );
	VENSURE( c != NULL && c->type == (uint32_t)b3v_colliderSphere && c->flags == B3V_COLLIDER_DEFAULT_FLAGS );
	VENSURE( NearVec3( c->center, (b3Vec3){ 0.0f, 0.0f, 8.0f }, 1.0e-5f ) && c->halfExtents.x == 0.75f );

	b3vDynamicCollider limited[3];
	memset( limited, 0xAB, sizeof( limited ) );
	VENSURE( b3vBridge_GatherColliders( bridge, all, limited, 2 ) == 6 );
	VENSURE( memcmp( limited, colliders, 2 * sizeof( b3vDynamicCollider ) ) == 0 );
	VENSURE( limited[2].type == 0xABABABABu );
	VENSURE( b3vBridge_GatherColliders( bridge, all, NULL, 0 ) == 6 );

	b3Vec3 thinExtent = { 2.5f, 1.0f, 1.9f };
	GatherRun run = GatherSingle( bridge, LocalBox( (b3Vec3){ 0.0f, 0.0f, 4.0f }, thinExtent ), s_reference );
	VENSURE( run.done && run.count == 0 );
	run = GatherSingle( bridge, LocalBox( (b3Vec3){ 0.0f, 0.0f, 8.0f }, (b3Vec3){ 1.0f, 1.0f, 1.0f } ), s_reference );
	VENSURE( run.done && run.count == 0 );
	run = GatherSingle( bridge, LocalBox( (b3Vec3){ 0.0f, 0.0f, -4.0f }, thinExtent ), s_reference );
	VENSURE( run.done && run.count == 12 );
	VENSURE( CheckBoxTriangles( s_reference, run.count, (b3Vec3){ 0.0f, 0.0f, -4.0f }, (b3Vec3){ 1.0f, 0.5f, 1.0f },
								1.0e-5f ) );
	b3vBridge_Destroy( bridge );

	bridgeDef.includeDynamic = false;
	bridgeDef.includeStaticPrimitives = false;
	bridge = b3vBridge_Create( &bridgeDef );
	VENSURE( bridge != NULL );
	count = b3vBridge_GatherColliders( bridge, all, colliders, 16 );
	VENSURE( count == 1 && colliders[0].tag == b3StoreShapeId( thinShape ) );
	b3vBridge_Destroy( bridge );

	b3DestroyWorld( world );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static b3HeightFieldData* CreateTerrain( b3WorldId world, int32_t count, float spacing )
{
	b3Vec3 scale = { spacing, 1.0f, spacing };
	b3HeightFieldData* heightField = b3CreateGrid( count, count, scale, false );
	float half = 0.5f * spacing * (float)( count - 1 );
	b3Pos corner = { -half, 0.0f, -half };
	b3BodyId body = CreateBody( world, b3_staticBody, corner, b3Quat_identity );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3CreateHeightFieldShape( body, &shapeDef, heightField );
	return heightField;
}

static b3vSystemDef MakeSmallSystemDef( b3WorldId world )
{
	b3vSystemDef def = b3vDefaultSystemDef();
	def.worldId = world;
	def.geometry.voxelCountX = 84;
	def.geometry.voxelCountY = 42;
	def.geometry.voxelCountZ = 84;
	def.geometry.blockCapacity = 864;
	def.geometry.triangleStagingCapacity = 8192;
	def.geometry.maxTrianglesPerFrame = 8192;
	def.geometry.colliderCapacity = 64;
	def.turbulence.cellCountX = 16;
	def.turbulence.cellCountY = 8;
	def.turbulence.cellCountZ = 16;
	def.thermal.nodeCapacity = 512;
	def.thermal.nodeBucketCount = 1024;
	def.thermal.eventCapacity = 256;
	def.thermal.heatSourceCapacity = 16;
	def.physics.particleCapacity = 256;
	def.physics.particleBucketCount = 1024;
	def.colliderGatherRadius = 16.0f;
	def.windBodyRadius = 16.0f;
	return def;
}

static int ClickToGoTest( void )
{
	b3WorldId world = CreateTestWorld( (b3Vec3){ 0.0f, -10.0f, 0.0f } );
	b3HeightFieldData* terrain = CreateTerrain( world, 101, 1.0f );

	b3vSystemDef expectedDef = b3vDefaultSystemDef();
	expectedDef.worldId = world;
	b3vMemoryBudget expected = b3vComputeSystemMemory( &expectedDef );

	int64_t before = b3vGetByteCount();
	b3vSystem* system = b3vSystem_CreateForWorld( world, b3Pos_zero );
	VENSURE( system != NULL );
	VENSURE( b3vGetByteCount() - before == expected.totalBytes );

	b3vMemoryBudget memory = b3vSystem_GetMemory( system );
	b3vMemoryLimits limits = b3vDefaultMemoryLimits();
	VENSURE( memory.totalBytes == expected.totalBytes && memory.totalBytes < limits.totalBytes );
	VENSURE( memory.geometryBytes > 0 && memory.geometryBytes <= limits.geometryBytes );
	VENSURE( memory.turbulenceBytes > 0 && memory.turbulenceBytes <= limits.turbulenceBytes );
	VENSURE( memory.thermalBytes > 0 && memory.thermalBytes <= limits.thermalBytes );
	VENSURE( memory.physicsBytes > 0 && memory.physicsBytes <= limits.physicsBytes );
	VENSURE( memory.systemBytes > 0 );
	printf( "    click-to-go system %lld bytes (%.2f MiB)\n", (long long)memory.totalBytes,
			(double)memory.totalBytes / ( 1024.0 * 1024.0 ) );

	VENSURE( b3vSystem_GetGeometry( system ) != NULL && b3vSystem_GetTurbulence( system ) != NULL );
	VENSURE( b3vSystem_GetThermal( system ) != NULL && b3vSystem_GetPhysics( system ) != NULL );
	VENSURE( b3vSystem_GetBridge( system ) != NULL );

	b3Pos focus = b3Pos_zero;
	int32_t steps = 0;
	do
	{
		b3vSystem_Step( system, focus, 1.0f / 60.0f );
		steps += 1;
	}
	while ( b3vGeometry_IsBuildComplete( b3vSystem_GetGeometry( system ) ) == false && steps < 200 );
	VENSURE( b3vGeometry_IsBuildComplete( b3vSystem_GetGeometry( system ) ) );
	printf( "    click-to-go build complete after %d steps\n", steps );

	b3vSystemStats stats = b3vSystem_GetStats( system );
	VENSURE( stats.geometry.allocatedBlocks > 0 && stats.memory.totalBytes == memory.totalBytes );

	b3Pos ground = { 0.25f, 0.0f, 0.25f };
	VENSURE( fabsf( b3vSystem_SampleDistance( system, ground ) ) < 0.1f );
	b3Pos above = { 0.25f, 10.0f, 0.25f };
	VENSURE( b3vSystem_SampleDistance( system, above ) > 0.9f );

	b3vRayHit hit = b3vSystem_Raycast( system, above, (b3Vec3){ 0.0f, -20.0f, 0.0f } );
	VENSURE( hit.hit && fabsf( hit.point.y ) < 0.5f && hit.normal.y == 1.0f );

	b3vTurbulence_SetGlobalWind( b3vSystem_GetTurbulence( system ), (b3Vec3){ 6.0f, 0.0f, 0.0f } );
	for ( int32_t i = 0; i < 30; ++i )
	{
		b3vSystem_Step( system, focus, 1.0f / 60.0f );
	}
	b3Pos air = { 0.0f, 6.0f, 0.0f };
	b3Vec3 wind = b3vSystem_SampleWind( system, air );
	VENSURE( b3Length( wind ) > 0.1f && wind.x > 0.0f );

	b3vSystem_Destroy( system );
	VENSURE( b3vGetByteCount() == 0 );
	b3DestroyWorld( world );
	b3DestroyHeightField( terrain );
	return 0;
}

static bool AllFinite( const float* values, int32_t count )
{
	for ( int32_t i = 0; i < count; ++i )
	{
		if ( isfinite( values[i] ) == false )
		{
			return false;
		}
	}
	return true;
}

static bool RecordsFinite( const void* records, int32_t count, int32_t strideBytes, int32_t floatCount )
{
	const uint8_t* bytes = (const uint8_t*)records;
	for ( int32_t i = 0; i < count; ++i )
	{
		float values[16];
		memcpy( values, bytes + (size_t)i * (size_t)strideBytes, (size_t)floatCount * sizeof( float ) );
		if ( AllFinite( values, floatCount ) == false )
		{
			return false;
		}
	}
	return true;
}

static b3vSystem* CreatePipelineSystem( b3WorldId world )
{
	b3vSystemDef def = MakeSmallSystemDef( world );
	def.turbulence.globalWind = (b3Vec3){ 4.0f, 0.0f, 1.0f };
	b3vSystem* system = b3vSystem_Create( &def );
	if ( system == NULL )
	{
		return NULL;
	}

	b3vThermalNodeDef nodes[144];
	for ( int32_t i = 0; i < 144; ++i )
	{
		nodes[i] = b3vDefaultThermalNodeDef();
		nodes[i].position = (b3Pos){ -4.4f + 0.8f * (float)( i % 12 ), 0.3f, -4.4f + 0.8f * (float)( i / 12 ) };
		nodes[i].radius = 0.5f;
		nodes[i].igniteTime = 0.2f;
		nodes[i].burnDuration = 2.0f;
	}
	b3vThermal* thermal = b3vSystem_GetThermal( system );
	if ( b3vThermal_AddNodes( thermal, nodes, 144 ) != 0 )
	{
		b3vSystem_Destroy( system );
		return NULL;
	}
	b3vThermal_IgniteNode( thermal, 66 );

	b3vPhysics* physics = b3vSystem_GetPhysics( system );
	b3vParticleShape box = b3vMakeBoxShape( (b3Vec3){ 0.1f, 0.08f, 0.12f } );
	b3vParticleShape rock = b3vMakeRockShape( 0.15f, 7u );
	int32_t boxIndex = b3vPhysics_AddShape( physics, &box );
	int32_t rockIndex = b3vPhysics_AddShape( physics, &rock );
	b3vParticleDef particles[100];
	for ( int32_t i = 0; i < 100; ++i )
	{
		particles[i] = b3vDefaultParticleDef();
		particles[i].position = (b3Pos){ -2.0f + 0.4f * (float)( i % 10 ), 1.5f + 0.3f * (float)( i / 10 ), 1.0f };
		particles[i].linearVelocity = (b3Vec3){ 0.5f * (float)( i % 3 ) - 0.5f, 0.0f, 0.25f * (float)( i % 5 ) };
		particles[i].shapeIndex = ( i % 2 ) == 0 ? boxIndex : rockIndex;
		particles[i].lifetime = 0.0f;
	}
	if ( boxIndex < 0 || rockIndex < 0 || b3vPhysics_Spawn( physics, particles, 100 ) != 100 )
	{
		b3vSystem_Destroy( system );
		return NULL;
	}
	return system;
}

typedef struct PipelineDigest
{
	uint32_t geometry;
	uint32_t turbulence;
	uint32_t thermal;
	uint32_t physics;
	bool finite;
	int32_t burned;
	int32_t particles;
} PipelineDigest;

static PipelineDigest DigestSystem( b3vSystem* system )
{
	PipelineDigest digest;
	memset( &digest, 0, sizeof( digest ) );
	digest.finite = true;

	b3vGeometryBufferView geometry = b3vGeometry_GetBufferView( b3vSystem_GetGeometry( system ) );
	int32_t slots = geometry.blockCountX * geometry.blockCountY * geometry.blockCountZ;
	digest.geometry = b3vChecksum( geometry.sdfPool, geometry.blockCapacity * B3V_BLOCK_SAMPLE_COUNT );
	digest.geometry = b3vHashBytes( digest.geometry, geometry.occlusionPool,
									geometry.blockCapacity * B3V_BLOCK_OCCLUSION_WORDS * (int32_t)sizeof( uint64_t ) );
	digest.geometry = b3vHashBytes( digest.geometry, geometry.blockIndexTable, slots * (int32_t)sizeof( int32_t ) );

	b3vTurbulenceBufferView turbulence = b3vTurbulence_GetBufferView( b3vSystem_GetTurbulence( system ) );
	int32_t nx = turbulence.cellCountX;
	int32_t ny = turbulence.cellCountY;
	int32_t nz = turbulence.cellCountZ;
	int32_t cells = nx * ny * nz;
	int32_t facesX = ( nx + 1 ) * ny * nz;
	int32_t facesY = nx * ( ny + 1 ) * nz;
	int32_t facesZ = nx * ny * ( nz + 1 );
	digest.turbulence = b3vChecksum( turbulence.velocity, cells * (int32_t)sizeof( b3Vec3 ) );
	digest.turbulence = b3vHashBytes( digest.turbulence, turbulence.pressure, cells * (int32_t)sizeof( float ) );
	digest.turbulence = b3vHashBytes( digest.turbulence, turbulence.faceX, facesX * (int32_t)sizeof( float ) );
	digest.turbulence = b3vHashBytes( digest.turbulence, turbulence.faceY, facesY * (int32_t)sizeof( float ) );
	digest.turbulence = b3vHashBytes( digest.turbulence, turbulence.faceZ, facesZ * (int32_t)sizeof( float ) );
	digest.finite = digest.finite && AllFinite( &turbulence.velocity[0].x, 3 * cells );
	digest.finite = digest.finite && AllFinite( turbulence.pressure, cells );
	digest.finite = digest.finite && AllFinite( turbulence.faceX, facesX ) && AllFinite( turbulence.faceY, facesY ) &&
					AllFinite( turbulence.faceZ, facesZ );

	b3vThermalBufferView thermal = b3vThermal_GetBufferView( b3vSystem_GetThermal( system ) );
	digest.thermal = b3vChecksum( thermal.nodes, thermal.nodeCount * (int32_t)sizeof( b3vThermalNode ) );
	digest.finite =
		digest.finite && RecordsFinite( thermal.nodes, thermal.nodeCount, (int32_t)sizeof( b3vThermalNode ), 15 );

	b3vPhysicsBufferView physics = b3vPhysics_GetBufferView( b3vSystem_GetPhysics( system ) );
	digest.physics = b3vChecksum( physics.particles, physics.particleCount * (int32_t)sizeof( b3vParticle ) );
	digest.finite =
		digest.finite && RecordsFinite( physics.particles, physics.particleCount, (int32_t)sizeof( b3vParticle ), 15 );
	digest.particles = physics.particleCount;

	b3vThermalStats thermalStats = b3vThermal_GetStats( b3vSystem_GetThermal( system ) );
	digest.burned = thermalStats.burningCount + thermalStats.burnedOutCount;
	return digest;
}

static int FullPipelineTest( void )
{
	b3WorldId world = CreateTestWorld( (b3Vec3){ 0.0f, -10.0f, 0.0f } );
	b3HeightFieldData* terrain = CreateTerrain( world, 41, 1.0f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();

	b3BoxHull wall = b3MakeBoxHull( 0.25f, 1.5f, 3.0f );
	b3BodyId wallBody = CreateBody( world, b3_staticBody, (b3Pos){ 5.0f, 1.5f, 0.0f }, b3Quat_identity );
	b3CreateHullShape( wallBody, &shapeDef, &wall.base );

	b3BoxHull crate = b3MakeBoxHull( 0.4f, 0.4f, 0.4f );
	b3BodyId crateBody = CreateBody( world, b3_dynamicBody, (b3Pos){ -3.0f, 3.0f, -2.0f }, b3Quat_identity );
	b3CreateHullShape( crateBody, &shapeDef, &crate.base );

	b3vSystem* systemA = CreatePipelineSystem( world );
	b3vSystem* systemB = CreatePipelineSystem( world );
	VENSURE( systemA != NULL && systemB != NULL );

	b3Pos focus = { 0.0f, 2.0f, 0.0f };
	for ( int32_t frame = 0; frame < 300; ++frame )
	{
		b3World_Step( world, 1.0f / 60.0f, 4 );
		b3vSystem_Step( systemA, focus, 1.0f / 60.0f );
		b3vSystem_Step( systemB, focus, 1.0f / 60.0f );
	}

	PipelineDigest a = DigestSystem( systemA );
	PipelineDigest b = DigestSystem( systemB );
	VENSURE( a.finite && b.finite );
	VENSURE( a.geometry == b.geometry && a.turbulence == b.turbulence );
	VENSURE( a.thermal == b.thermal && a.physics == b.physics );
	VENSURE( a.burned > 1 && a.particles == 100 );

	b3vSystemStats stats = b3vSystem_GetStats( systemA );
	VENSURE( stats.geometry.allocatedBlocks > 0 && stats.geometry.colliderCount >= 1 );
	VENSURE( isfinite( stats.stepMilliseconds ) );
	b3Pos probe = { 0.0f, 3.0f, 0.0f };
	b3Vec3 wind = b3vSystem_SampleWind( systemA, probe );
	VENSURE( isfinite( wind.x ) && isfinite( wind.y ) && isfinite( wind.z ) && b3Length( wind ) > 0.1f );

	b3vSystem_Destroy( systemA );
	b3vSystem_Destroy( systemB );
	VENSURE( b3vGetByteCount() == 0 );
	b3DestroyWorld( world );
	b3DestroyHeightField( terrain );
	return 0;
}

static int ApplyWindRun( bool applyWind, float* speedHalf, float* speedFull, int32_t* affected )
{
	b3WorldId world = CreateTestWorld( b3Vec3_zero );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3BodyId body = CreateBody( world, b3_dynamicBody, (b3Pos){ 0.0f, 1.0f, 0.0f }, b3Quat_identity );
	b3CreateHullShape( body, &shapeDef, &box.base );

	b3vSystemDef def = MakeSmallSystemDef( world );
	def.moduleFlags = (uint32_t)b3v_moduleTurbulence;
	def.turbulence.enableSimulation = false;
	def.turbulence.globalWind = (b3Vec3){ 8.0f, 0.0f, 0.0f };
	def.applyWindToBodies = applyWind;
	b3vSystem* system = b3vSystem_Create( &def );
	VENSURE( system != NULL && b3vSystem_GetBridge( system ) != NULL && b3vSystem_GetGeometry( system ) == NULL );

	for ( int32_t frame = 0; frame < 60; ++frame )
	{
		b3World_Step( world, 1.0f / 60.0f, 4 );
		b3vSystem_Step( system, b3Body_GetPosition( body ), 1.0f / 60.0f );
		if ( frame == 29 )
		{
			*speedHalf = b3Body_GetLinearVelocity( body ).x;
		}
	}
	b3Vec3 velocity = b3Body_GetLinearVelocity( body );
	*speedFull = velocity.x;
	VENSURE( fabsf( velocity.y ) < 1.0e-3f && fabsf( velocity.z ) < 1.0e-3f );

	b3Vec3 extent = { 4.0f, 4.0f, 4.0f };
	b3AABB around = LocalBox( b3SubPos( b3Body_GetPosition( body ), b3Pos_zero ), extent );
	*affected = b3vBridge_ApplyWind( b3vSystem_GetBridge( system ), around, NULL, NULL );

	b3vSystem_Destroy( system );
	b3DestroyWorld( world );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static b3Vec3 ConstantWind( b3Vec3 localPosition, void* context )
{
	B3V_UNUSED( localPosition );
	return *(const b3Vec3*)context;
}

static int NonFiniteWindTest( void );

static int ApplyWindTest( void )
{
	float half = 0.0f;
	float full = 0.0f;
	int32_t affected = -1;
	VENSURE( ApplyWindRun( true, &half, &full, &affected ) == 0 );
	VENSURE( half > 0.1f && full > half && full > 1.0f && affected == 0 );

	float stillHalf = 1.0f;
	float stillFull = 1.0f;
	VENSURE( ApplyWindRun( false, &stillHalf, &stillFull, &affected ) == 0 );
	VENSURE( stillHalf == 0.0f && stillFull == 0.0f );

	b3WorldId world = CreateTestWorld( b3Vec3_zero );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3BodyId dynamicBody = CreateBody( world, b3_dynamicBody, (b3Pos){ 0.0f, 1.0f, 0.0f }, b3Quat_identity );
	b3CreateHullShape( dynamicBody, &shapeDef, &box.base );
	b3BodyId staticBody = CreateBody( world, b3_staticBody, (b3Pos){ 2.0f, 1.0f, 0.0f }, b3Quat_identity );
	b3CreateHullShape( staticBody, &shapeDef, &box.base );
	b3vBridgeDef bridgeDef = MakeBridgeDef( world, b3Pos_zero );
	b3vBridge* bridge = b3vBridge_Create( &bridgeDef );
	VENSURE( bridge != NULL );
	b3Vec3 wind = { 0.0f, 0.0f, 9.0f };
	b3Vec3 extent = { 8.0f, 8.0f, 8.0f };
	VENSURE( b3vBridge_ApplyWind( bridge, LocalBox( b3Vec3_zero, extent ), ConstantWind, &wind ) == 1 );
	b3World_Step( world, 1.0f / 60.0f, 4 );
	VENSURE( b3Body_GetLinearVelocity( dynamicBody ).z > 0.0f );
	b3vBridge_Destroy( bridge );
	b3DestroyWorld( world );
	VENSURE( b3vGetByteCount() == 0 );
	return NonFiniteWindTest();
}

static b3BodyId CreateLightCrate( b3WorldId world, b3Pos position )
{
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.baseMaterial.friction = 0.3f;
	b3BoxHull hull = b3MakeBoxHull( 0.4f, 0.4f, 0.4f );
	b3BodyId body = CreateBody( world, b3_dynamicBody, position, b3Quat_identity );
	b3CreateHullShape( body, &shapeDef, &hull.base );
	return body;
}

#define GROUND_LEAF_COUNT 12

static int GroundWindAndLeavesTest( void )
{
	b3WorldId world = CreateTestWorld( (b3Vec3){ 0.0f, -10.0f, 0.0f } );
	b3ShapeDef groundDef = b3DefaultShapeDef();
	b3BoxHull groundHull = b3MakeBoxHull( 20.0f, 1.0f, 20.0f );
	b3BodyId groundBody = CreateBody( world, b3_staticBody, (b3Pos){ 0.0f, -1.0f, 0.0f }, b3Quat_identity );
	b3CreateHullShape( groundBody, &groundDef, &groundHull.base );

	b3Pos openStart = { -4.5f, 0.4f, 3.5f };
	b3Pos indoorStart = { 4.5f, 0.4f, -3.5f };
	b3BodyId openCrate = CreateLightCrate( world, openStart );
	b3BodyId indoorCrate = CreateLightCrate( world, indoorStart );

	b3vSystemDef def = MakeSmallSystemDef( world );
	def.turbulence.cellCountX = 24;
	def.turbulence.cellCountY = 12;
	def.turbulence.cellCountZ = 24;
	def.turbulence.globalWind = (b3Vec3){ 8.0f, 0.0f, 0.0f };
	def.applyWindToBodies = true;
	b3vSystem* system = b3vSystem_Create( &def );
	VENSURE( system != NULL );

	b3vIndoorVolumeDef volume = { { 4.5f, 1.0f, -3.5f }, b3Quat_identity, { 1.5f, 1.5f, 1.5f }, 0.25f };
	b3vTurbulence_SetIndoorVolumes( b3vSystem_GetTurbulence( system ), &volume, 1 );

	b3vPhysics* physics = b3vSystem_GetPhysics( system );
	b3vParticleShape leaf = b3vMakeLeafQuadShape( 0.1f, 0.15f, 0.005f );
	int32_t leafIndex = b3vPhysics_AddShape( physics, &leaf );
	VENSURE( leafIndex >= 0 );
	b3vParticleDef leaves[GROUND_LEAF_COUNT];
	for ( int32_t i = 0; i < GROUND_LEAF_COUNT; ++i )
	{
		leaves[i] = b3vDefaultParticleDef();
		leaves[i].position = (b3Pos){ -4.5f + 0.5f * (float)( i % 4 ), 0.1f, -2.5f - 0.5f * (float)( i / 4 ) };
		leaves[i].shapeIndex = leafIndex;
	}
	VENSURE( b3vPhysics_Spawn( physics, leaves, GROUND_LEAF_COUNT ) == GROUND_LEAF_COUNT );

	b3Pos focus = { 0.0f, 2.0f, 0.0f };
	int32_t wokenLeaves = 0;
	for ( int32_t frame = 0; frame < 120; ++frame )
	{
		b3World_Step( world, 1.0f / 60.0f, 4 );
		b3vSystem_Step( system, focus, 1.0f / 60.0f );
		b3vPhysicsStats stats = b3vPhysics_GetStats( physics );
		wokenLeaves += stats.wakeUps;
	}

	int32_t count = 0;
	const b3vParticle* particles = b3vPhysics_GetParticles( physics, &count );
	VENSURE( count == GROUND_LEAF_COUNT );
	float leafDrift = 0.0f;
	for ( int32_t i = 0; i < count; ++i )
	{
		leafDrift += particles[i].position.x - ( -4.5f + 0.5f * (float)( i % 4 ) );
	}
	leafDrift /= (float)count;

	b3Vec3 openMove = b3SubPos( b3Body_GetPosition( openCrate ), openStart );
	b3Vec3 indoorMove = b3SubPos( b3Body_GetPosition( indoorCrate ), indoorStart );
	b3Vec3 openWind = b3vSystem_SampleWind( system, b3Body_GetPosition( openCrate ) );
	b3Vec3 indoorWind = b3vSystem_SampleWind( system, b3Body_GetPosition( indoorCrate ) );
	printf( "    ground wind: open crate moved %g (wind %g), indoor crate moved %g (wind %g), leaf drift %g, wake-ups %d\n",
			openMove.x, openWind.x, b3Length( indoorMove ), b3Length( indoorWind ), leafDrift, wokenLeaves );
	VENSURE( openWind.x > 2.0f );
	VENSURE( openMove.x > 0.5f );
	VENSURE( b3Length( indoorWind ) < 0.1f );
	VENSURE( fabsf( indoorMove.x ) < 0.05f && fabsf( indoorMove.z ) < 0.05f );
	VENSURE( wokenLeaves > 0 );
	VENSURE( leafDrift > 0.25f );

	b3vSystem_Destroy( system );
	b3DestroyWorld( world );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

#define SAMPLE_RECORD_CAPACITY 16

typedef struct SampleRecorder
{
	b3Vec3 positions[SAMPLE_RECORD_CAPACITY];
	int32_t count;
	int32_t invalidEvery;
} SampleRecorder;

static float MakeInfinity( void )
{
	volatile float big = FLT_MAX;
	return big * 2.0f;
}

static b3Vec3 RecordSample( b3Vec3 localPosition, void* context )
{
	SampleRecorder* recorder = (SampleRecorder*)context;
	int32_t index = recorder->count;
	if ( index < SAMPLE_RECORD_CAPACITY )
	{
		recorder->positions[index] = localPosition;
	}
	recorder->count += 1;

	b3Vec3 wind = { 6.0f, 0.0f, 0.0f };
	if ( recorder->invalidEvery > 0 )
	{
		int32_t phase = index % recorder->invalidEvery;
		if ( phase == 0 )
		{
			wind.x = NAN;
		}
		else if ( phase == 1 )
		{
			wind.y = MakeInfinity();
		}
		else if ( phase == 2 )
		{
			wind.z = -MakeInfinity();
		}
	}
	return wind;
}

static b3Vec3 BoxMiddle( b3AABB box )
{
	return b3Lerp( box.lowerBound, box.upperBound, 0.5f );
}

static b3Vec3 BoxHalf( b3AABB box )
{
	return b3MulSV( 0.5f, b3Sub( box.upperBound, box.lowerBound ) );
}

#if defined( BOX3D_DOUBLE_PRECISION )
static bool RecordedNear( const SampleRecorder* recorder, b3Vec3 expected, float tolerance )
{
	int32_t count = b3vMinInt( recorder->count, SAMPLE_RECORD_CAPACITY );
	for ( int32_t i = 0; i < count; ++i )
	{
		if ( NearVec3( recorder->positions[i], expected, tolerance ) )
		{
			return true;
		}
	}
	return false;
}

static bool ColliderNear( const b3vDynamicCollider* colliders, int32_t count, b3ShapeId shapeId, b3Vec3 center,
						  b3Vec3 halfExtents, float tolerance )
{
	const b3vDynamicCollider* collider = FindCollider( colliders, count, shapeId );
	return collider != NULL && NearVec3( collider->center, center, tolerance ) &&
		   NearVec3( collider->halfExtents, halfExtents, tolerance );
}

static int BridgeLargeWorldOffsetTest( void )
{
	b3Pos anchor = { 1.0e6, 0.0, 1.0e6 };
	uint64_t thinBit = 0x10u;
	float tolerance = 1.0e-4f;
	b3WorldId world = CreateTestWorld( b3Vec3_zero );
	b3ShapeDef thinDef = b3DefaultShapeDef();
	thinDef.filter.categoryBits = thinBit;
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.filter.categoryBits = 0x1u;
	b3Vec3 unitScale = { 1.0f, 1.0f, 1.0f };

	b3Vec3 meshOffset = { 10.01f, 0.02f, -0.03f };
	b3Vec3 compoundOffset = { 20.01f, 0.02f, -0.03f };
	b3Vec3 gridOffset = { 30.01f, 0.02f, -0.03f };
	b3Vec3 movingMeshOffset = { -10.01f, 1.02f, -0.03f };
	b3Vec3 capsuleOffset = { -20.01f, 1.02f, 0.03f };
	b3Vec3 hullOffset = { 0.01f, 2.02f, -10.03f };

	b3MeshData* meshData = b3CreateBoxMesh( b3Vec3_zero, (b3Vec3){ 0.5f, 0.25f, 0.4f }, false );
	b3BodyId meshBody = CreateBody( world, b3_staticBody, b3OffsetPos( anchor, meshOffset ), b3Quat_identity );
	b3ShapeId meshShape = b3CreateMeshShape( meshBody, &thinDef, meshData, unitScale );
	b3AABB meshBox = b3ComputeMeshAABB( meshData, b3Transform_identity, unitScale );

	b3BoxHull childHull = b3MakeBoxHull( 0.3f, 0.2f, 0.1f );
	b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
	b3CompoundHullDef hullDef = { 0 };
	hullDef.hull = &childHull.base;
	hullDef.transform = b3Transform_identity;
	hullDef.transform.p = (b3Vec3){ 0.25f, 0.0f, 0.0f };
	hullDef.material = material;
	b3CompoundDef compoundDef = { 0 };
	compoundDef.hulls = &hullDef;
	compoundDef.hullCount = 1;
	b3CompoundData* compound = b3CreateCompound( &compoundDef );
	VENSURE( compound != NULL );
	b3BodyId compoundBody = CreateBody( world, b3_staticBody, b3OffsetPos( anchor, compoundOffset ), b3Quat_identity );
	b3ShapeId compoundShape = b3CreateBakedCompoundShape( compoundBody, &thinDef, compound );
	b3AABB compoundBox = b3ComputeCompoundAABB( compound, b3Transform_identity );

	b3HeightFieldData* grid = b3CreateGrid( 5, 5, (b3Vec3){ 0.5f, 1.0f, 0.5f }, false );
	b3BodyId gridBody = CreateBody( world, b3_staticBody, b3OffsetPos( anchor, gridOffset ), b3Quat_identity );
	b3ShapeId gridShape = b3CreateHeightFieldShape( gridBody, &thinDef, grid );
	b3AABB gridBox = b3ComputeHeightFieldAABB( grid, b3Transform_identity );

	b3BodyId movingMeshBody =
		CreateBody( world, b3_dynamicBody, b3OffsetPos( anchor, movingMeshOffset ), b3Quat_identity );
	b3ShapeId movingMeshShape = b3CreateMeshShape( movingMeshBody, &shapeDef, meshData, unitScale );

	b3Capsule capsule = { { -0.3f, 0.0f, 0.0f }, { 0.5f, 0.0f, 0.0f }, 0.1f };
	b3BodyId capsuleBody = CreateBody( world, b3_dynamicBody, b3OffsetPos( anchor, capsuleOffset ), b3Quat_identity );
	b3ShapeId capsuleShape = b3CreateCapsuleShape( capsuleBody, &shapeDef, &capsule );
	b3AABB capsuleBox = b3ComputeCapsuleAABB( &capsule, b3Transform_identity );

	b3BoxHull hull = b3MakeBoxHull( 0.2f, 0.3f, 0.4f );
	b3BodyId hullBody = CreateBody( world, b3_dynamicBody, b3OffsetPos( anchor, hullOffset ), b3Quat_identity );
	b3ShapeId hullShape = b3CreateHullShape( hullBody, &shapeDef, &hull.base );
	b3AABB hullBox = b3ComputeHullAABB( &hull.base, b3Transform_identity );

	b3vBridgeDef bridgeDef = MakeBridgeDef( world, anchor );
	bridgeDef.thinCategoryBits = thinBit;
	b3vBridge* bridge = b3vBridge_Create( &bridgeDef );
	VENSURE( bridge != NULL );

	b3Vec3 everywhere = { 100.0f, 100.0f, 100.0f };
	b3AABB all = LocalBox( b3Vec3_zero, everywhere );
	b3vDynamicCollider colliders[16];
	int32_t count = b3vBridge_GatherColliders( bridge, all, colliders, 16 );
	VENSURE( count == 6 );
	VENSURE( ColliderNear( colliders, count, meshShape, b3Add( meshOffset, BoxMiddle( meshBox ) ), BoxHalf( meshBox ),
						   tolerance ) );
	VENSURE( ColliderNear( colliders, count, compoundShape, b3Add( compoundOffset, BoxMiddle( compoundBox ) ),
						   BoxHalf( compoundBox ), tolerance ) );
	VENSURE( ColliderNear( colliders, count, gridShape, b3Add( gridOffset, BoxMiddle( gridBox ) ), BoxHalf( gridBox ),
						   tolerance ) );
	VENSURE( ColliderNear( colliders, count, movingMeshShape, b3Add( movingMeshOffset, BoxMiddle( meshBox ) ),
						   BoxHalf( meshBox ), tolerance ) );
	const b3vDynamicCollider* capsuleCollider = FindCollider( colliders, count, capsuleShape );
	VENSURE( capsuleCollider != NULL &&
			 NearVec3( capsuleCollider->center, b3Add( capsuleOffset, BoxMiddle( capsuleBox ) ), tolerance ) );
	const b3vDynamicCollider* hullCollider = FindCollider( colliders, count, hullShape );
	VENSURE( hullCollider != NULL &&
			 NearVec3( hullCollider->center, b3Add( hullOffset, BoxMiddle( hullBox ) ), tolerance ) );

	b3Vec3 snapped = { 1.0e6f + meshOffset.x, meshOffset.y, 1.0e6f + meshOffset.z };
	VENSURE( fabs( (double)snapped.x - ( 1.0e6 + (double)meshOffset.x ) ) > 10.0 * (double)tolerance );

	SampleRecorder recorder;
	memset( &recorder, 0, sizeof( recorder ) );
	VENSURE( b3vBridge_ApplyWind( bridge, all, RecordSample, &recorder ) == 3 );
	VENSURE( recorder.count == 3 );
	VENSURE( RecordedNear( &recorder, b3Add( movingMeshOffset, BoxMiddle( meshBox ) ), tolerance ) );
	VENSURE( RecordedNear( &recorder, b3Add( capsuleOffset, BoxMiddle( capsuleBox ) ), tolerance ) );
	VENSURE( RecordedNear( &recorder, b3Add( hullOffset, BoxMiddle( hullBox ) ), tolerance ) );

	b3vBridge_Destroy( bridge );
	b3DestroyWorld( world );
	b3DestroyCompound( compound );
	b3DestroyHeightField( grid );
	b3DestroyMesh( meshData );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}
#endif

static int NonFiniteWindTest( void )
{
	b3WorldId world = CreateTestWorld( b3Vec3_zero );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	shapeDef.density = 1.0f;
	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	b3BodyId bodies[4];
	for ( int32_t i = 0; i < 4; ++i )
	{
		bodies[i] = CreateBody( world, b3_dynamicBody, (b3Pos){ 3.0f * (float)i, 1.0f, 0.0f }, b3Quat_identity );
		b3CreateHullShape( bodies[i], &shapeDef, &box.base );
	}

	b3vBridgeDef bridgeDef = MakeBridgeDef( world, b3Pos_zero );
	b3vBridge* bridge = b3vBridge_Create( &bridgeDef );
	VENSURE( bridge != NULL );
	b3Vec3 extent = { 20.0f, 20.0f, 20.0f };
	b3AABB all = LocalBox( b3Vec3_zero, extent );

	SampleRecorder recorder;
	memset( &recorder, 0, sizeof( recorder ) );
	recorder.invalidEvery = 4;
	for ( int32_t step = 0; step < 30; ++step )
	{
		recorder.count = 0;
		VENSURE( b3vBridge_ApplyWind( bridge, all, RecordSample, &recorder ) == 1 );
		VENSURE( recorder.count == 4 );
		b3World_Step( world, 1.0f / 60.0f, 4 );
	}

	int32_t moving = 0;
	for ( int32_t i = 0; i < 4; ++i )
	{
		b3Vec3 v = b3Body_GetLinearVelocity( bodies[i] );
		b3Vec3 w = b3Body_GetAngularVelocity( bodies[i] );
		b3Pos p = b3Body_GetPosition( bodies[i] );
		VENSURE( b3IsValidVec3( v ) && b3IsValidVec3( w ) && b3IsValidPosition( p ) );
		if ( v.x != 0.0f || v.y != 0.0f || v.z != 0.0f )
		{
			VENSURE( v.x > 0.0f && fabsf( v.y ) < 1.0e-3f && fabsf( v.z ) < 1.0e-3f );
			moving += 1;
		}
	}
	VENSURE( moving == 1 );

	recorder.invalidEvery = 1;
	recorder.count = 0;
	VENSURE( b3vBridge_ApplyWind( bridge, all, RecordSample, &recorder ) == 0 && recorder.count == 4 );

	b3vBridgeDef badDef = bridgeDef;
	badDef.windDrag = NAN;
	VENSURE( b3vComputeBridgeMemory( &badDef ) < 0 && b3vBridge_Create( &badDef ) == NULL );
	badDef = bridgeDef;
	badDef.windLift = MakeInfinity();
	VENSURE( b3vComputeBridgeMemory( &badDef ) < 0 && b3vBridge_Create( &badDef ) == NULL );
	badDef = bridgeDef;
	badDef.windMaxSpeed = -1.0f;
	VENSURE( b3vComputeBridgeMemory( &badDef ) < 0 && b3vBridge_Create( &badDef ) == NULL );
	badDef = bridgeDef;
	badDef.anchor.y = MakeInfinity();
	VENSURE( b3vComputeBridgeMemory( &badDef ) < 0 && b3vBridge_Create( &badDef ) == NULL );
	badDef = bridgeDef;
	badDef.anchor.z = NAN;
	VENSURE( b3vComputeBridgeMemory( &badDef ) < 0 && b3vBridge_Create( &badDef ) == NULL );

	b3vBridge_Destroy( bridge );
	b3DestroyWorld( world );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

typedef struct DrawCounter
{
	int32_t calls;
} DrawCounter;

static void CountSegment( b3Pos p1, b3Pos p2, uint32_t color, void* context )
{
	B3V_UNUSED( p1 );
	B3V_UNUSED( p2 );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->calls += 1;
}

static void CountPoint( b3Pos p, float size, uint32_t color, void* context )
{
	B3V_UNUSED( p );
	B3V_UNUSED( size );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->calls += 1;
}

static void CountBox( b3Pos center, b3Quat rotation, b3Vec3 halfExtents, uint32_t color, void* context )
{
	B3V_UNUSED( center );
	B3V_UNUSED( rotation );
	B3V_UNUSED( halfExtents );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->calls += 1;
}

static void CountSphere( b3Pos center, float radius, uint32_t color, void* context )
{
	B3V_UNUSED( center );
	B3V_UNUSED( radius );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->calls += 1;
}

static void CountCapsule( b3Pos p1, b3Pos p2, float radius, uint32_t color, void* context )
{
	B3V_UNUSED( p1 );
	B3V_UNUSED( p2 );
	B3V_UNUSED( radius );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->calls += 1;
}

static b3vDebugDraw MakeCountingDraw( DrawCounter* counter, b3Pos center )
{
	b3vDebugDraw draw = b3vDefaultDebugDraw();
	draw.drawSegmentFcn = CountSegment;
	draw.drawPointFcn = CountPoint;
	draw.drawArrowFcn = CountSegment;
	draw.drawBoxFcn = CountBox;
	draw.drawSphereFcn = CountSphere;
	draw.drawCapsuleFcn = CountCapsule;
	draw.context = counter;
	draw.cullCenter = center;
	draw.cullRadius = 8.0f;
	draw.flags = 0x3FFFu;
	draw.maxPrimitives = 500;
	return draw;
}

static void PopulateModules( b3vSystem* system )
{
	b3vThermal* thermal = b3vSystem_GetThermal( system );
	if ( thermal != NULL )
	{
		b3vThermalNodeDef nodes[9];
		for ( int32_t i = 0; i < 9; ++i )
		{
			nodes[i] = b3vDefaultThermalNodeDef();
			nodes[i].position = (b3Pos){ -1.0f + (float)( i % 3 ), 0.3f, 4.0f + (float)( i / 3 ) };
			nodes[i].igniteTime = 0.1f;
		}
		(void)b3vThermal_AddNodes( thermal, nodes, 9 );
		b3vThermal_IgniteNode( thermal, 4 );
	}

	b3vPhysics* physics = b3vSystem_GetPhysics( system );
	if ( physics != NULL )
	{
		b3vParticleShape sphere = b3vMakeSphereShape( 0.1f );
		int32_t shapeIndex = b3vPhysics_AddShape( physics, &sphere );
		b3vParticleDef particles[8];
		for ( int32_t i = 0; i < 8; ++i )
		{
			particles[i] = b3vDefaultParticleDef();
			particles[i].position = (b3Pos){ -4.0f + (float)i, 0.5f, -4.0f };
			particles[i].shapeIndex = shapeIndex;
		}
		(void)b3vPhysics_Spawn( physics, particles, 8 );
	}
}

static int ModuleFlagsCase( b3WorldId world, b3BodyId sphereBody, uint32_t flags )
{
	b3vSystemDef def = MakeSmallSystemDef( world );
	def.moduleFlags = flags;
	def.turbulence.globalWind = (b3Vec3){ 3.0f, 0.0f, 0.0f };
	bool hasGeometry = ( flags & (uint32_t)b3v_moduleGeometry ) != 0;
	bool hasTurbulence = ( flags & (uint32_t)b3v_moduleTurbulence ) != 0;
	bool hasThermal = ( flags & (uint32_t)b3v_moduleThermal ) != 0;
	bool hasPhysics = ( flags & (uint32_t)b3v_modulePhysics ) != 0;

	b3vMemoryBudget budget = b3vComputeSystemMemory( &def );
	b3vSystemDef withGeometry = def;
	withGeometry.moduleFlags = flags | (uint32_t)b3v_moduleGeometry;
	b3vMemoryBudget geometryBudget = b3vComputeSystemMemory( &withGeometry );
	int64_t scratch = b3vAlignedSize( (int64_t)def.geometry.colliderCapacity * (int64_t)sizeof( b3vDynamicCollider ) );
	VENSURE( geometryBudget.systemBytes - budget.systemBytes == ( hasGeometry ? 0 : scratch ) );
	VENSURE( ( budget.geometryBytes > 0 ) == hasGeometry && ( budget.turbulenceBytes > 0 ) == hasTurbulence );
	VENSURE( ( budget.thermalBytes > 0 ) == hasThermal && ( budget.physicsBytes > 0 ) == hasPhysics );

	int64_t before = b3vGetByteCount();
	b3vSystem* system = b3vSystem_Create( &def );
	VENSURE( system != NULL );
	VENSURE( b3vGetByteCount() - before == budget.totalBytes );
	VENSURE( ( b3vSystem_GetGeometry( system ) != NULL ) == hasGeometry );
	VENSURE( ( b3vSystem_GetTurbulence( system ) != NULL ) == hasTurbulence );
	VENSURE( ( b3vSystem_GetThermal( system ) != NULL ) == hasThermal );
	VENSURE( ( b3vSystem_GetPhysics( system ) != NULL ) == hasPhysics );
	VENSURE( b3vSystem_GetBridge( system ) != NULL );

	PopulateModules( system );
	b3Pos focus = { 0.0f, 1.0f, 0.0f };
	int32_t terrainContacts = 0;
	for ( int32_t step = 0; step < 30; ++step )
	{
		b3World_Step( world, 1.0f / 60.0f, 4 );
		b3vSystem_Step( system, focus, 1.0f / 60.0f );
		b3vSystemStats stats = b3vSystem_GetStats( system );
		terrainContacts += stats.physics.terrainContacts;
		if ( hasGeometry == false )
		{
			VENSURE( stats.physics.terrainContacts == 0 && stats.physics.colliderContacts == 0 );
			VENSURE( stats.turbulence.solidCells == 0 );
		}
	}

	b3Pos probe = { 0.0f, 3.0f, 0.0f };
	b3Vec3 wind = b3vSystem_SampleWind( system, probe );
	if ( hasTurbulence )
	{
		VENSURE( b3Length( wind ) > 0.0f );
	}
	else
	{
		VENSURE( wind.x == 0.0f && wind.y == 0.0f && wind.z == 0.0f );
	}

	if ( hasGeometry == false )
	{
		VENSURE( b3vSystem_SampleDistance( system, b3Pos_zero ) == 2.0f * def.geometry.voxelSize );
		b3vRayHit hit = b3vSystem_Raycast( system, probe, (b3Vec3){ 0.0f, -10.0f, 0.0f } );
		VENSURE( hit.hit == false );
	}
	else
	{
		VENSURE( fabsf( b3vSystem_SampleDistance( system, (b3Pos){ 0.25f, 0.0f, 0.25f } ) ) < 0.1f );
		int32_t colliderCount = 0;
		(void)b3vGeometry_GetColliders( b3vSystem_GetGeometry( system ), &colliderCount );
		VENSURE( colliderCount == 1 );
	}

	if ( hasPhysics )
	{
		b3vPhysicsBufferView view = b3vPhysics_GetBufferView( b3vSystem_GetPhysics( system ) );
		VENSURE( view.particleCount == 8 );
		for ( int32_t i = 0; i < view.particleCount; ++i )
		{
			const b3vParticle* particle = view.particles + i;
			if ( hasGeometry == false )
			{
				VENSURE( particle->position.y < 0.0f );
			}
			else
			{
				VENSURE( particle->position.y > -0.2f );
			}
			if ( hasTurbulence == false )
			{
				VENSURE( particle->linearVelocity.x == 0.0f && particle->linearVelocity.z == 0.0f );
			}
		}
		if ( hasGeometry )
		{
			VENSURE( terrainContacts > 0 );
		}
	}

	if ( hasThermal )
	{
		b3vThermalStats thermalStats = b3vThermal_GetStats( b3vSystem_GetThermal( system ) );
		VENSURE( thermalStats.nodeCount == 9 && thermalStats.burningCount >= 1 );
	}

	DrawCounter counter = { 0 };
	b3vDebugDraw draw = MakeCountingDraw( &counter, focus );
	b3vSystem_Draw( system, &draw );
	b3vSystem_Draw( system, NULL );
	if ( flags == 0u )
	{
		VENSURE( counter.calls == 0 );
	}

	b3vSystem_Destroy( system );
	VENSURE( b3vGetByteCount() == before );
	b3Body_SetTransform( sphereBody, (b3Pos){ 0.0f, 2.0f, 0.0f }, b3Quat_identity );
	b3Body_SetLinearVelocity( sphereBody, b3Vec3_zero );
	return 0;
}

static int ModuleFlagsTest( void )
{
	b3WorldId world = CreateTestWorld( (b3Vec3){ 0.0f, -10.0f, 0.0f } );
	b3HeightFieldData* terrain = CreateTerrain( world, 41, 1.0f );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3BodyId sphereBody = CreateBody( world, b3_dynamicBody, (b3Pos){ 0.0f, 2.0f, 0.0f }, b3Quat_identity );
	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.5f };
	b3CreateSphereShape( sphereBody, &shapeDef, &sphere );

	for ( uint32_t flags = 0; flags < 16u; ++flags )
	{
		if ( ModuleFlagsCase( world, sphereBody, flags ) != 0 )
		{
			printf( "    module flags case 0x%X failed\n", flags );
			return 1;
		}
	}

	DrawCounter counter = { 0 };
	b3vDebugDraw draw = MakeCountingDraw( &counter, b3Pos_zero );
	b3vSystem_Step( NULL, b3Pos_zero, 1.0f / 60.0f );
	b3vSystem_Draw( NULL, &draw );
	VENSURE( counter.calls == 0 );
	VENSURE( b3vSystem_GetGeometry( NULL ) == NULL && b3vSystem_GetTurbulence( NULL ) == NULL );
	VENSURE( b3vSystem_GetThermal( NULL ) == NULL && b3vSystem_GetPhysics( NULL ) == NULL );
	VENSURE( b3vSystem_GetBridge( NULL ) == NULL );
	b3Vec3 wind = b3vSystem_SampleWind( NULL, b3Pos_zero );
	VENSURE( wind.x == 0.0f && wind.y == 0.0f && wind.z == 0.0f );
	VENSURE( b3vSystem_GetMemory( NULL ).totalBytes == 0 );
	b3vSystem_Destroy( NULL );

	b3DestroyWorld( world );
	b3DestroyHeightField( terrain );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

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

static bool RejectsWithoutAllocation( const b3vSystemDef* def )
{
	int64_t before = b3vGetByteCount();
	b3vSystem* system = b3vSystem_Create( def );
	bool rejected = system == NULL && b3vGetByteCount() == before;
	b3vSystem_Destroy( system );
	return rejected;
}

static int MemoryLimitsTest( void )
{
	b3WorldId world = CreateTestWorld( (b3Vec3){ 0.0f, -10.0f, 0.0f } );
	b3vSystemDef def = MakeSmallSystemDef( world );
	b3vMemoryBudget budget = b3vComputeSystemMemory( &def );
	VENSURE( budget.totalBytes > 0 );

	b3vSystemDef limited = def;
	limited.limits.geometryBytes = budget.geometryBytes - 1;
	VENSURE( RejectsWithoutAllocation( &limited ) );
	limited = def;
	limited.limits.turbulenceBytes = budget.turbulenceBytes - 1;
	VENSURE( RejectsWithoutAllocation( &limited ) );
	limited = def;
	limited.limits.thermalBytes = budget.thermalBytes - 1;
	VENSURE( RejectsWithoutAllocation( &limited ) );
	limited = def;
	limited.limits.physicsBytes = budget.physicsBytes - 1;
	VENSURE( RejectsWithoutAllocation( &limited ) );
	limited = def;
	limited.limits.totalBytes = budget.totalBytes;
	VENSURE( RejectsWithoutAllocation( &limited ) );

	limited.limits.totalBytes = budget.totalBytes + 1;
	b3vSystem* system = b3vSystem_Create( &limited );
	VENSURE( system != NULL && b3vGetByteCount() == budget.totalBytes );
	b3vSystem_Destroy( system );
	VENSURE( b3vGetByteCount() == 0 );

	b3vSystemDef large = b3vDefaultSystemDef();
	large.worldId = world;
	large.geometry.blockCapacity = 59502;
	b3vMemoryBudget largeBudget = b3vComputeSystemMemory( &large );
	VENSURE( largeBudget.geometryBytes > large.limits.geometryBytes );
	VENSURE( RejectsWithoutAllocation( &large ) );
	large.geometry.blockCapacity = 59501;
	largeBudget = b3vComputeSystemMemory( &large );
	VENSURE( largeBudget.geometryBytes <= large.limits.geometryBytes &&
			 largeBudget.totalBytes < large.limits.totalBytes );

	limited = def;
	limited.geometry.maxGatherWorkPerFrame = limited.bridge.shapeScratchCapacity + 63;
	VENSURE( RejectsWithoutAllocation( &limited ) );
	limited.worldId = b3_nullWorldId;
	system = b3vSystem_Create( &limited );
	VENSURE( system != NULL && b3vSystem_GetBridge( system ) == NULL );
	VENSURE( b3vGetByteCount() == b3vComputeSystemMemory( &limited ).totalBytes );
	b3vSystem_Destroy( system );
	VENSURE( b3vGetByteCount() == 0 );

	limited = def;
	limited.thermal.nodeCapacity = 0;
	VENSURE( RejectsWithoutAllocation( &limited ) );
	limited = def;
	limited.turbulence.cellSize = 0.75f;
	VENSURE( b3vComputeSystemMemory( &limited ).totalBytes < 0 );
	VENSURE( RejectsWithoutAllocation( &limited ) );
	limited.moduleFlags = (uint32_t)b3v_moduleTurbulence;
	VENSURE( b3vComputeSystemMemory( &limited ).totalBytes > 0 );
	limited = def;
	limited.internalValue = 0;
	VENSURE( b3vComputeSystemMemory( &limited ).totalBytes < 0 );
	VENSURE( b3vSystem_Create( NULL ) == NULL );

	float infinity = MakeInfinity();
	float radii[3] = { infinity, -infinity, NAN };
	for ( int32_t i = 0; i < 3; ++i )
	{
		limited = def;
		limited.colliderGatherRadius = radii[i];
		VENSURE( RejectsWithoutAllocation( &limited ) );
		limited = def;
		limited.windBodyRadius = radii[i];
		VENSURE( RejectsWithoutAllocation( &limited ) );
		limited = def;
		limited.anchor.x = radii[i];
		VENSURE( RejectsWithoutAllocation( &limited ) );
		limited = def;
		limited.anchor.y = radii[i];
		VENSURE( RejectsWithoutAllocation( &limited ) );
		limited = def;
		limited.anchor.z = radii[i];
		VENSURE( RejectsWithoutAllocation( &limited ) );
	}
	limited = def;
	limited.colliderGatherRadius = 0.0f;
	limited.windBodyRadius = 0.0f;
	system = b3vSystem_Create( &limited );
	VENSURE( system != NULL );
	b3vSystem_Destroy( system );
	VENSURE( b3vGetByteCount() == 0 );

	b3vBridgeDef bridgeDef = MakeBridgeDef( world, b3Pos_zero );
	bridgeDef.shapeScratchCapacity = 0;
	VENSURE( b3vComputeBridgeMemory( &bridgeDef ) < 0 && b3vBridge_Create( &bridgeDef ) == NULL );
	VENSURE( b3vGetByteCount() == 0 );

	FailingAllocator failing = { 0, 0 };
	b3vAllocator allocator = { FailingAlloc, FailingFree, &failing };
	b3vSetAllocator( &allocator );
	int32_t failures = 0;
	bool leaked = false;
	system = NULL;
	while ( system == NULL && failures < 200 && leaked == false )
	{
		failing.calls = 0;
		failing.failIndex = failures;
		system = b3vSystem_Create( &def );
		if ( system == NULL )
		{
			leaked = b3vGetByteCount() != 0;
			failures += 1;
		}
	}
	int64_t created = b3vGetByteCount();
	b3vSystem_Destroy( system );
	int64_t remaining = b3vGetByteCount();
	b3vSetAllocator( NULL );
	VENSURE( leaked == false && system != NULL && created == budget.totalBytes && remaining == 0 );
	VENSURE( failures >= 6 );

	b3DestroyWorld( world );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

#define RESUME_SHAPES 4
#define RESUME_DIVISIONS 13
#define RESUME_BUDGET ( 1 + RESUME_SHAPES + 9 )
#define RESUME_TRIANGLES ( 6 * RESUME_DIVISIONS * RESUME_DIVISIONS * 2 + 2 * 39 * 39 + 12 + 12 + 12 )

typedef struct ResumeScene
{
	b3Pos anchor;
	b3WorldId world;
	b3MeshData* mesh;
	b3MeshData* childMesh;
	b3HeightFieldData* heightField;
	b3CompoundData* compound;
	b3BoxHull hull;
	b3BoxHull childHull;
	b3BodyId hullBody;
	b3ShapeId hullShape;
	b3vBridge* bridge;
	b3AABB box;
	int32_t treeHeight;
} ResumeScene;

static b3MeshData* CreateSubdividedBoxMesh( int32_t divisions )
{
	b3Vec3 axes[6][2] = {
		{ { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } }, { { 0.0f, 0.0f, 1.0f }, { 0.0f, 1.0f, 0.0f } },
		{ { 0.0f, 0.0f, 1.0f }, { 1.0f, 0.0f, 0.0f } }, { { 1.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } },
		{ { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f } }, { { 0.0f, 1.0f, 0.0f }, { 1.0f, 0.0f, 0.0f } },
	};

	int32_t side = divisions + 1;
	int32_t vertexCount = 6 * side * side;
	int32_t triangleCount = 6 * divisions * divisions * 2;
	b3Vec3* vertices = (b3Vec3*)malloc( (size_t)vertexCount * sizeof( b3Vec3 ) );
	int32_t* indices = (int32_t*)malloc( (size_t)triangleCount * 3u * sizeof( int32_t ) );
	if ( vertices == NULL || indices == NULL )
	{
		free( vertices );
		free( indices );
		return NULL;
	}

	int32_t t = 0;
	for ( int32_t face = 0; face < 6; ++face )
	{
		b3Vec3 u = axes[face][0];
		b3Vec3 v = axes[face][1];
		b3Vec3 normal = b3Cross( u, v );
		int32_t base = face * side * side;
		for ( int32_t j = 0; j < side; ++j )
		{
			for ( int32_t i = 0; i < side; ++i )
			{
				float a = -1.0f + 2.0f * (float)i / (float)divisions;
				float b = -1.0f + 2.0f * (float)j / (float)divisions;
				vertices[base + j * side + i] = b3Add( normal, b3Add( b3MulSV( a, u ), b3MulSV( b, v ) ) );
			}
		}
		for ( int32_t j = 0; j < divisions; ++j )
		{
			for ( int32_t i = 0; i < divisions; ++i )
			{
				int32_t i00 = base + j * side + i;
				int32_t i10 = i00 + 1;
				int32_t i01 = i00 + side;
				int32_t i11 = i01 + 1;
				int32_t quad[6] = { i00, i10, i11, i00, i11, i01 };
				memcpy( indices + 3 * t, quad, sizeof( quad ) );
				t += 2;
			}
		}
	}

	b3MeshDef def = { 0 };
	def.vertices = vertices;
	def.indices = indices;
	def.vertexCount = vertexCount;
	def.triangleCount = triangleCount;
	def.useMedianSplit = true;
	b3MeshData* mesh = b3CreateMesh( &def, NULL, 0 );
	free( vertices );
	free( indices );
	return mesh;
}

static bool CreateResumeScene( ResumeScene* scene )
{
	memset( scene, 0, sizeof( *scene ) );
	scene->anchor = (b3Pos){ 3.0f, 0.0f, -2.0f };
	scene->world = CreateTestWorld( b3Vec3_zero );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3Vec3 unitScale = { 1.0f, 1.0f, 1.0f };

	scene->mesh = CreateSubdividedBoxMesh( RESUME_DIVISIONS );
	if ( scene->mesh == NULL )
	{
		return false;
	}
	b3BodyId meshBody =
		CreateBody( scene->world, b3_staticBody, OffsetPos( scene->anchor, -3.0f, 1.0f, -3.0f ), b3Quat_identity );
	b3CreateMeshShape( meshBody, &shapeDef, scene->mesh, unitScale );

	b3Vec3 gridScale = { 0.25f, 1.0f, 0.25f };
	scene->heightField = b3CreateGrid( 40, 40, gridScale, false );
	b3BodyId gridBody =
		CreateBody( scene->world, b3_staticBody, OffsetPos( scene->anchor, -5.0f, 0.0f, -5.0f ), b3Quat_identity );
	b3CreateHeightFieldShape( gridBody, &shapeDef, scene->heightField );

	scene->hull = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	scene->hullBody =
		CreateBody( scene->world, b3_staticBody, OffsetPos( scene->anchor, 3.0f, 1.0f, -3.0f ), b3Quat_identity );
	scene->hullShape = b3CreateHullShape( scene->hullBody, &shapeDef, &scene->hull.base );

	scene->childHull = b3MakeBoxHull( 0.4f, 0.3f, 0.2f );
	scene->childMesh = b3CreateBoxMesh( b3Vec3_zero, (b3Vec3){ 0.3f, 0.3f, 0.3f }, false );
	b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
	b3CompoundHullDef hullDef = { 0 };
	hullDef.hull = &scene->childHull.base;
	hullDef.transform = b3Transform_identity;
	hullDef.transform.p = (b3Vec3){ 0.5f, 0.0f, 0.0f };
	hullDef.material = material;
	b3CompoundMeshDef meshDef = { 0 };
	meshDef.meshData = scene->childMesh;
	meshDef.transform = b3Transform_identity;
	meshDef.transform.p = (b3Vec3){ -0.5f, 0.0f, 0.0f };
	meshDef.scale = unitScale;
	meshDef.materials = &material;
	meshDef.materialCount = 1;
	b3CompoundDef compoundDef = { 0 };
	compoundDef.hulls = &hullDef;
	compoundDef.hullCount = 1;
	compoundDef.meshes = &meshDef;
	compoundDef.meshCount = 1;
	scene->compound = b3CreateCompound( &compoundDef );
	if ( scene->compound == NULL )
	{
		return false;
	}
	b3BodyId compoundBody =
		CreateBody( scene->world, b3_staticBody, OffsetPos( scene->anchor, 3.0f, 1.0f, 3.0f ), b3Quat_identity );
	b3CreateBakedCompoundShape( compoundBody, &shapeDef, scene->compound );

	b3vBridgeDef bridgeDef = MakeBridgeDef( scene->world, scene->anchor );
	scene->bridge = b3vBridge_Create( &bridgeDef );
	scene->box.lowerBound = (b3Vec3){ -6.0f, -2.0f, -6.0f };
	scene->box.upperBound = (b3Vec3){ 6.0f, 4.0f, 6.0f };

	b3ChildShape meshChild = b3GetCompoundChild( scene->compound, 1 );
	scene->treeHeight = b3vMaxInt( scene->mesh->treeHeight, meshChild.mesh.data->treeHeight );
	return scene->bridge != NULL && meshChild.type == b3_meshShape;
}

static void DestroyResumeScene( ResumeScene* scene )
{
	b3vBridge_Destroy( scene->bridge );
	b3DestroyWorld( scene->world );
	b3DestroyCompound( scene->compound );
	b3DestroyMesh( scene->childMesh );
	b3DestroyMesh( scene->mesh );
	b3DestroyHeightField( scene->heightField );
}

static int32_t SliceCalls( ResumeScene* scene, b3vTriangleCursor* cursor, int32_t calls, b3vTriangle* out )
{
	int32_t count = 0;
	for ( int32_t i = 0; i < calls; ++i )
	{
		cursor->workBudget = RESUME_BUDGET;
		cursor->workSpent = 0;
		count += b3vBridge_ProvideTriangles( scene->box, cursor, out + count, INTEGRATION_MAX_TRIANGLES - count,
											 scene->bridge );
	}
	return count;
}

static int32_t FinishSlices( ResumeScene* scene, b3vTriangleCursor* cursor, b3vTriangle* out, int32_t count )
{
	int32_t calls = 0;
	while ( cursor->done == false && calls < INTEGRATION_MAX_CALLS )
	{
		cursor->workBudget = RESUME_BUDGET;
		cursor->workSpent = 0;
		count += b3vBridge_ProvideTriangles( scene->box, cursor, out + count, INTEGRATION_MAX_TRIANGLES - count,
											 scene->bridge );
		calls += 1;
	}
	return count;
}

static bool SameCursor( const b3vTriangleCursor* a, const b3vTriangleCursor* b )
{
	return memcmp( a->state, b->state, sizeof( a->state ) ) == 0 && a->sourceRevision == b->sourceRevision &&
		   a->done == b->done;
}

static int BridgeResumeSlicingTest( void )
{
	ResumeScene scene;
	VENSURE( CreateResumeScene( &scene ) );

	b3vBridgeStats s0 = b3vBridge_GetStats( scene.bridge );
	GatherRun single = GatherSingle( scene.bridge, scene.box, s_reference );
	b3vBridgeStats s1 = b3vBridge_GetStats( scene.bridge );
	VENSURE( single.done && single.calls == 1 && single.badCalls == 0 && single.count == RESUME_TRIANGLES );
	VENSURE( s1.regionStarts == s0.regionStarts + 1 && s1.regionResumes == s0.regionResumes );
	int64_t singlePops = s1.bvhNodesPopped - s0.bvhNodesPopped;
	VENSURE( singlePops > 0 && s1.droppedShapes == 0 );

	GatherRun byCapacity = Gather( scene.bridge, scene.box, s_sliced, INTEGRATION_MAX_TRIANGLES, 37,
								   INTEGRATION_HUGE_BUDGET, RESUME_SHAPES );
	b3vBridgeStats s2 = b3vBridge_GetStats( scene.bridge );
	VENSURE( byCapacity.done && byCapacity.badCalls == 0 && byCapacity.stalls == 0 );
	VENSURE( byCapacity.count == single.count && byCapacity.calls == ( single.count + 36 ) / 37 );
	VENSURE( memcmp( s_sliced, s_reference, (size_t)single.count * sizeof( b3vTriangle ) ) == 0 );
	VENSURE( s2.regionStarts == s1.regionStarts + 1 );
	VENSURE( s2.regionResumes == s1.regionResumes + byCapacity.calls - 1 && s2.regionRestarts == 0 );
	VENSURE( s2.bvhNodesPopped - s1.bvhNodesPopped == singlePops );

	memset( s_sliced, 0, sizeof( s_sliced ) );
	GatherRun byWork = Gather( scene.bridge, scene.box, s_sliced, INTEGRATION_MAX_TRIANGLES, INTEGRATION_MAX_TRIANGLES,
							   RESUME_BUDGET, RESUME_SHAPES );
	b3vBridgeStats s3 = b3vBridge_GetStats( scene.bridge );
	VENSURE( byWork.done && byWork.badCalls == 0 && byWork.stalls == 0 && byWork.calls > 100 );
	VENSURE( byWork.count == single.count );
	VENSURE( memcmp( s_sliced, s_reference, (size_t)single.count * sizeof( b3vTriangle ) ) == 0 );
	VENSURE( s3.regionStarts == s2.regionStarts + 1 );
	VENSURE( s3.regionResumes == s2.regionResumes + byWork.calls - 1 && s3.regionRestarts == 0 );
	VENSURE( s3.bvhNodesPopped - s2.bvhNodesPopped == singlePops );
	VENSURE( s3.stalledCalls == 0 && s3.droppedShapes == 0 );

	int32_t maxTop = b3vBridge_GetMaxMeshBvhTop( scene.bridge );
	VENSURE( maxTop >= 1 && maxTop <= scene.treeHeight + 1 );
	printf( "    resume: %d triangles, %d work slices, %lld BVH pops, max stack %d of tree height %d\n", single.count,
			byWork.calls, (long long)singlePops, maxTop, scene.treeHeight );

	DestroyResumeScene( &scene );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int BridgeResumeTransformTest( void )
{
	ResumeScene scene;
	VENSURE( CreateResumeScene( &scene ) );

	b3vTriangleCursor cursor;
	memset( &cursor, 0, sizeof( cursor ) );
	int32_t before = SliceCalls( &scene, &cursor, 5, s_sliced );
	VENSURE( before > 0 && cursor.done == false );
	uint64_t revision = cursor.sourceRevision;
	b3vBridgeStats s0 = b3vBridge_GetStats( scene.bridge );

	b3Body_SetTransform( scene.hullBody, OffsetPos( scene.anchor, 3.0f, 1.25f, -3.0f ), b3Quat_identity );

	cursor.workBudget = RESUME_BUDGET;
	cursor.workSpent = 0;
	int32_t count = b3vBridge_ProvideTriangles( scene.box, &cursor, s_sliced, INTEGRATION_MAX_TRIANGLES, scene.bridge );
	b3vBridgeStats s1 = b3vBridge_GetStats( scene.bridge );
	VENSURE( s1.regionRestarts == s0.regionRestarts + 1 && s1.regionStarts == s0.regionStarts + 1 );
	VENSURE( s1.regionResumes == s0.regionResumes );
	VENSURE( cursor.sourceRevision != revision && cursor.sourceRevision != 0 );
	VENSURE( cursor.workSpent <= RESUME_BUDGET );
	count = FinishSlices( &scene, &cursor, s_sliced, count );

	GatherRun reference = GatherSingle( scene.bridge, scene.box, s_reference );
	VENSURE( cursor.done && reference.count == RESUME_TRIANGLES && count == reference.count );
	VENSURE( memcmp( s_sliced, s_reference, (size_t)count * sizeof( b3vTriangle ) ) == 0 );

	DestroyResumeScene( &scene );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int BridgeResumeCompoundEditTest( void )
{
	ResumeScene scene;
	VENSURE( CreateResumeScene( &scene ) );

	GatherRun original = GatherSingle( scene.bridge, scene.box, s_reference );
	VENSURE( original.count == RESUME_TRIANGLES );

	b3vTriangleCursor cursor;
	memset( &cursor, 0, sizeof( cursor ) );
	VENSURE( SliceCalls( &scene, &cursor, 5, s_sliced ) > 0 && cursor.done == false );
	b3vBridgeStats s0 = b3vBridge_GetStats( scene.bridge );

	b3ChildShape child = b3GetCompoundChild( scene.compound, 0 );
	VENSURE( child.type == b3_hullShape );
	b3HullData* hull = (b3HullData*)child.hull;
	b3Vec3* points = (b3Vec3*)( (uint8_t*)hull + hull->pointOffset );
	int32_t byteCount = hull->byteCount;
	b3AABB bounds = hull->aabb;
	for ( int32_t i = 0; i < hull->vertexCount; ++i )
	{
		points[i].x = ( bounds.lowerBound.x + bounds.upperBound.x ) - points[i].x;
	}
	VENSURE( b3GetCompoundChild( scene.compound, 0 ).hull == child.hull && hull->byteCount == byteCount );
	b3vBridge_NotifyStaticChanged( scene.bridge );

	cursor.workBudget = RESUME_BUDGET;
	cursor.workSpent = 0;
	int32_t count = b3vBridge_ProvideTriangles( scene.box, &cursor, s_sliced, INTEGRATION_MAX_TRIANGLES, scene.bridge );
	b3vBridgeStats s1 = b3vBridge_GetStats( scene.bridge );
	VENSURE( s1.regionRestarts == s0.regionRestarts + 1 && s1.regionStarts == s0.regionStarts + 1 );
	count = FinishSlices( &scene, &cursor, s_sliced, count );

	GatherRun mutated = GatherSingle( scene.bridge, scene.box, s_reference );
	VENSURE( cursor.done && mutated.count == RESUME_TRIANGLES && count == mutated.count );
	VENSURE( memcmp( s_sliced, s_reference, (size_t)count * sizeof( b3vTriangle ) ) == 0 );

	for ( int32_t i = 0; i < hull->vertexCount; ++i )
	{
		points[i].x = ( bounds.lowerBound.x + bounds.upperBound.x ) - points[i].x;
	}
	b3vBridge_NotifyStaticChanged( scene.bridge );
	GatherRun restored = GatherSingle( scene.bridge, scene.box, s_sliced );
	VENSURE( restored.count == original.count );
	VENSURE( memcmp( s_sliced, s_reference, (size_t)restored.count * sizeof( b3vTriangle ) ) != 0 );

	DestroyResumeScene( &scene );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int BridgeResumeDestroyTest( void )
{
	ResumeScene scene;
	VENSURE( CreateResumeScene( &scene ) );

	b3vTriangleCursor cursor;
	memset( &cursor, 0, sizeof( cursor ) );
	VENSURE( SliceCalls( &scene, &cursor, 5, s_sliced ) > 0 && cursor.done == false );
	b3vBridgeStats s0 = b3vBridge_GetStats( scene.bridge );

	b3DestroyShape( scene.hullShape, false );
	VENSURE( b3Shape_IsValid( scene.hullShape ) == false );

	cursor.workBudget = RESUME_BUDGET;
	cursor.workSpent = 0;
	int32_t count = b3vBridge_ProvideTriangles( scene.box, &cursor, s_sliced, INTEGRATION_MAX_TRIANGLES, scene.bridge );
	b3vBridgeStats s1 = b3vBridge_GetStats( scene.bridge );
	VENSURE( s1.regionRestarts == s0.regionRestarts + 1 && s1.regionStarts == s0.regionStarts + 1 );
	count = FinishSlices( &scene, &cursor, s_sliced, count );

	GatherRun reference = GatherSingle( scene.bridge, scene.box, s_reference );
	VENSURE( cursor.done && reference.count == RESUME_TRIANGLES - 12 && count == reference.count );
	VENSURE( memcmp( s_sliced, s_reference, (size_t)count * sizeof( b3vTriangle ) ) == 0 );

	DestroyResumeScene( &scene );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int BridgeResumeBudgetTest( void )
{
	ResumeScene scene;
	VENSURE( CreateResumeScene( &scene ) );

	b3vTriangleCursor cursor;
	memset( &cursor, 0, sizeof( cursor ) );
	b3vTriangleCursor snapshot = cursor;
	b3vBridgeStats s0 = b3vBridge_GetStats( scene.bridge );

	cursor.workBudget = 0;
	int32_t n = b3vBridge_ProvideTriangles( scene.box, &cursor, s_sliced, INTEGRATION_MAX_TRIANGLES, scene.bridge );
	b3vBridgeStats s1 = b3vBridge_GetStats( scene.bridge );
	VENSURE( n == 0 && cursor.workSpent == 0 && SameCursor( &cursor, &snapshot ) );
	VENSURE( s1.regionStarts == s0.regionStarts && s1.stalledCalls == s0.stalledCalls + 1 );

	cursor.workBudget = 1;
	n = b3vBridge_ProvideTriangles( scene.box, &cursor, s_sliced, INTEGRATION_MAX_TRIANGLES, scene.bridge );
	b3vBridgeStats s2 = b3vBridge_GetStats( scene.bridge );
	VENSURE( n == 0 && cursor.workSpent == 1 && cursor.done == false && cursor.state[0] != 0 );
	VENSURE( cursor.sourceRevision != 0 && s2.regionStarts == s1.regionStarts + 1 );
	VENSURE( s2.stalledCalls == s1.stalledCalls && s2.bvhNodesPopped == s1.bvhNodesPopped );

	snapshot = cursor;
	for ( int32_t attempt = 0; attempt < 3; ++attempt )
	{
		cursor.workBudget = 1 + RESUME_SHAPES;
		n = b3vBridge_ProvideTriangles( scene.box, &cursor, s_sliced, INTEGRATION_MAX_TRIANGLES, scene.bridge );
		VENSURE( n == 0 && cursor.workSpent == 0 && SameCursor( &cursor, &snapshot ) );
	}
	b3vBridgeStats s3 = b3vBridge_GetStats( scene.bridge );
	VENSURE( s3.stalledCalls == s2.stalledCalls + 3 && s3.regionStarts == s2.regionStarts );
	VENSURE( s3.regionResumes == s2.regionResumes && s3.regionRestarts == s2.regionRestarts );

	cursor.workBudget = 1 + RESUME_SHAPES + 1;
	n = b3vBridge_ProvideTriangles( scene.box, &cursor, s_sliced, INTEGRATION_MAX_TRIANGLES, scene.bridge );
	b3vBridgeStats s4 = b3vBridge_GetStats( scene.bridge );
	VENSURE( cursor.workSpent == 1 + RESUME_SHAPES + 1 && cursor.done == false );
	VENSURE( s4.regionResumes == s3.regionResumes + 1 && s4.regionStarts == s3.regionStarts );
	VENSURE( s4.stalledCalls == s3.stalledCalls );
	VENSURE( n + ( s4.bvhNodesPopped - s3.bvhNodesPopped ) >= 1 || cursor.state[1] != snapshot.state[1] );
	VENSURE( cursor.sourceRevision == snapshot.sourceRevision && cursor.state[0] == snapshot.state[0] );

	int32_t count = FinishSlices( &scene, &cursor, s_sliced, n );
	GatherRun reference = GatherSingle( scene.bridge, scene.box, s_reference );
	VENSURE( cursor.done && count == reference.count && reference.count == RESUME_TRIANGLES );
	VENSURE( memcmp( s_sliced, s_reference, (size_t)count * sizeof( b3vTriangle ) ) == 0 );

	DestroyResumeScene( &scene );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int BridgeResumeCylinderTest( void )
{
	b3WorldId world = CreateTestWorld( b3Vec3_zero );
	b3ShapeDef shapeDef = b3DefaultShapeDef();
	b3HullData* cylinder = b3CreateCylinder( 2.0f, 1.0f, 0.0f, 16 );
	VENSURE( cylinder != NULL );
	b3BodyId body = CreateBody( world, b3_staticBody, (b3Pos){ 1.0f, 1.5f, -2.0f }, b3Quat_identity );
	b3CreateHullShape( body, &shapeDef, cylinder );

	b3vBridgeDef bridgeDef = MakeBridgeDef( world, b3Pos_zero );
	b3vBridge* bridge = b3vBridge_Create( &bridgeDef );
	VENSURE( bridge != NULL );
	b3Vec3 extent = { 3.0f, 3.0f, 3.0f };
	b3AABB box = LocalBox( (b3Vec3){ 1.0f, 1.5f, -2.0f }, extent );

	GatherRun single = GatherSingle( bridge, box, s_reference );
	VENSURE( single.done && single.calls == 1 && single.badCalls == 0 );
	VENSURE( single.count >= 2 * 14 + 16 );

	int32_t setup = 1 + 1;
	int32_t capacities[4] = { 1, INTEGRATION_MAX_TRIANGLES, INTEGRATION_MAX_TRIANGLES, 1 };
	int32_t budgets[4] = { INTEGRATION_HUGE_BUDGET, setup + 2, setup + 1, setup + 1 };
	for ( int32_t c = 0; c < 4; ++c )
	{
		memset( s_sliced, 0, sizeof( s_sliced ) );
		GatherRun sliced = Gather( bridge, box, s_sliced, INTEGRATION_MAX_TRIANGLES, capacities[c], budgets[c], 1 );
		VENSURE( sliced.done && sliced.badCalls == 0 && sliced.stalls == 0 );
		VENSURE( sliced.count == single.count );
		VENSURE( sliced.calls >= single.count / b3vMinInt( capacities[c], budgets[c] ) );
		VENSURE( memcmp( s_sliced, s_reference, (size_t)single.count * sizeof( b3vTriangle ) ) == 0 );
	}

	b3vTriangleCursor cursor;
	memset( &cursor, 0, sizeof( cursor ) );
	int32_t total = 0;
	int32_t calls = 0;
	while ( cursor.done == false && calls < INTEGRATION_MAX_CALLS )
	{
		cursor.workBudget = setup + 2;
		cursor.workSpent = 0;
		int32_t n =
			b3vBridge_ProvideTriangles( box, &cursor, s_sliced + total, INTEGRATION_MAX_TRIANGLES - total, bridge );
		VENSURE( n >= 0 && n <= cursor.workSpent - 1 && cursor.workSpent <= cursor.workBudget );
		total += n;
		calls += 1;
	}
	VENSURE( cursor.done && total == single.count );

	b3vBridge_Destroy( bridge );
	b3DestroyWorld( world );
	b3DestroyHull( cylinder );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int BridgeResumeTest( void )
{
	VENSURE( BridgeResumeSlicingTest() == 0 );
	VENSURE( BridgeResumeTransformTest() == 0 );
	VENSURE( BridgeResumeCompoundEditTest() == 0 );
	VENSURE( BridgeResumeDestroyTest() == 0 );
	VENSURE( BridgeResumeBudgetTest() == 0 );
	VENSURE( BridgeResumeCylinderTest() == 0 );
	return 0;
}

#define FIRE_CHAIN_COUNT 40

typedef struct FireRun
{
	int32_t ignitedEvents;
	int32_t ignitedNodes;
	uint8_t states[FIRE_CHAIN_COUNT];
	float heat[FIRE_CHAIN_COUNT];
} FireRun;

// Thermal-only system with a straight chain of nodes 0.9 m apart (each links to its two neighbors) and
// node 0 ignited. spreadRate 4 ignites a link in 0.5 s, faster than a 1 s frame.
static b3vSystem* CreateFireChainSystem( float fixedTimeStep, int32_t maxSubSteps )
{
	b3vSystemDef def = b3vDefaultSystemDef();
	def.moduleFlags = (uint32_t)b3v_moduleThermal;
	def.thermal.nodeCapacity = 64;
	def.thermal.nodeBucketCount = 64;
	def.thermal.eventCapacity = 64;
	def.thermal.heatSourceCapacity = 4;
	def.thermal.spreadRate = 4.0f;
	def.fixedTimeStep = fixedTimeStep;
	def.maxSubSteps = maxSubSteps;
	b3vSystem* system = b3vSystem_Create( &def );
	if ( system == NULL )
	{
		return NULL;
	}

	b3vThermalNodeDef nodes[FIRE_CHAIN_COUNT];
	for ( int32_t i = 0; i < FIRE_CHAIN_COUNT; ++i )
	{
		nodes[i] = b3vDefaultThermalNodeDef();
		nodes[i].position = b3Pos_zero;
		nodes[i].position.x = 0.9f * (float)i;
	}

	b3vThermal* thermal = b3vSystem_GetThermal( system );
	if ( b3vThermal_AddNodes( thermal, nodes, FIRE_CHAIN_COUNT ) != 0 )
	{
		b3vSystem_Destroy( system );
		return NULL;
	}
	b3vThermal_IgniteNode( thermal, 0 );
	return system;
}

static int RunFireChain( float fixedTimeStep, int32_t maxSubSteps, float frameTime, int32_t frames,
						 int32_t expectedSubSteps, FireRun* run )
{
	memset( run, 0, sizeof( *run ) );
	b3vSystem* system = CreateFireChainSystem( fixedTimeStep, maxSubSteps );
	VENSURE( system != NULL );
	b3vThermal* thermal = b3vSystem_GetThermal( system );

	for ( int32_t frame = 0; frame < frames; ++frame )
	{
		b3vSystem_Step( system, b3Pos_zero, frameTime );
		VENSURE( b3vSystem_GetStats( system ).subStepCount == expectedSubSteps );

		b3vThermalEvents events = b3vThermal_GetEvents( thermal );
		VENSURE( events.droppedCount == 0 );
		for ( int32_t i = 0; i < events.count; ++i )
		{
			if ( events.events[i].type == (uint8_t)b3v_thermalEventIgnited )
			{
				run->ignitedEvents += 1;
			}
		}
	}

	for ( int32_t i = 0; i < FIRE_CHAIN_COUNT; ++i )
	{
		b3vThermalNode node = b3vThermal_GetNode( thermal, i );
		run->states[i] = node.state;
		run->heat[i] = node.heatAccum;
		if ( node.state == (uint8_t)b3v_thermalBurning || node.state == (uint8_t)b3v_thermalBurnedOut )
		{
			run->ignitedNodes += 1;
		}
	}

	b3vSystem_Destroy( system );
	return 0;
}

static bool SameFire( const FireRun* a, const FireRun* b )
{
	return a->ignitedEvents == b->ignitedEvents && a->ignitedNodes == b->ignitedNodes &&
		   memcmp( a->states, b->states, sizeof( a->states ) ) == 0 &&
		   memcmp( a->heat, b->heat, sizeof( a->heat ) ) == 0;
}

static int FixedStepTest( void )
{
	b3vSystemDef def = b3vDefaultSystemDef();
	VENSURE( def.fixedTimeStep == 1.0f / 60.0f && def.maxSubSteps == 8 );

	// Invalid loop settings are rejected.
	VENSURE( CreateFireChainSystem( -1.0f / 60.0f, 8 ) == NULL );
	VENSURE( CreateFireChainSystem( NAN, 8 ) == NULL );
	VENSURE( CreateFireChainSystem( INFINITY, 8 ) == NULL );
	VENSURE( CreateFireChainSystem( 1.0f / 60.0f, 0 ) == NULL );
	VENSURE( b3vGetByteCount() == 0 );

	// 10 s of fire at 60, 10 and 1 frames per second runs the same 600 fixed steps: identical fire, and
	// every ignition is reported exactly once even when one call runs 60 steps.
	FireRun fixed60, fixed10, fixed1;
	VENSURE( RunFireChain( 1.0f / 60.0f, 8, 1.0f / 60.0f, 600, 1, &fixed60 ) == 0 );
	VENSURE( RunFireChain( 1.0f / 60.0f, 8, 0.1f, 100, 6, &fixed10 ) == 0 );
	VENSURE( RunFireChain( 1.0f / 60.0f, 60, 1.0f, 10, 60, &fixed1 ) == 0 );
	printf( "    fixed step: %d of %d nodes ignited after 10 s at 60, 10 and 1 fps\n", fixed60.ignitedNodes,
			FIRE_CHAIN_COUNT );
	VENSURE( fixed60.ignitedNodes > 10 && fixed60.ignitedNodes < FIRE_CHAIN_COUNT );
	VENSURE( fixed60.ignitedEvents == fixed60.ignitedNodes );
	VENSURE( SameFire( &fixed60, &fixed10 ) );
	VENSURE( SameFire( &fixed60, &fixed1 ) );

	// Disabling the loop at 60 fps matches the default exactly, but at 1 fps fire advances only one link
	// per call and falls behind: the frame-rate dependence the loop removes.
	FireRun direct60, direct1;
	VENSURE( RunFireChain( 0.0f, 8, 1.0f / 60.0f, 600, 1, &direct60 ) == 0 );
	VENSURE( RunFireChain( 0.0f, 8, 1.0f, 10, 1, &direct1 ) == 0 );
	printf( "    one step per call: %d nodes at 60 fps, %d nodes at 1 fps\n", direct60.ignitedNodes,
			direct1.ignitedNodes );
	VENSURE( SameFire( &fixed60, &direct60 ) );
	VENSURE( direct1.ignitedNodes <= 11 && direct1.ignitedNodes < fixed60.ignitedNodes );

	// Accumulator, cap and per-call events.
	b3vSystem* system = CreateFireChainSystem( 1.0f / 60.0f, 8 );
	VENSURE( system != NULL );
	b3vThermal* thermal = b3vSystem_GetThermal( system );

	// A 1 s hitch runs 8 steps and drops the rest. The forced ignition happens in the first of the
	// 8 steps and is still reported after the last one.
	b3vSystem_Step( system, b3Pos_zero, 1.0f );
	b3vSystemStats stats = b3vSystem_GetStats( system );
	VENSURE( stats.subStepCount == 8 );
	VENSURE( stats.accumulatedTime == 0.0f );
	VENSURE_SMALL( stats.droppedTime - ( 1.0f - 8.0f / 60.0f ), 1.0e-5f );
	b3vThermalEvents events = b3vThermal_GetEvents( thermal );
	VENSURE( events.count == 1 && events.events[0].nodeIndex == 0 &&
			 events.events[0].type == (uint8_t)b3v_thermalEventIgnited );

	// Half a step runs nothing, keeps the time, and reports no stale events.
	b3vSystem_Step( system, b3Pos_zero, 1.0f / 120.0f );
	stats = b3vSystem_GetStats( system );
	VENSURE( stats.subStepCount == 0 );
	VENSURE_SMALL( stats.accumulatedTime - 1.0f / 120.0f, 1.0e-6f );
	VENSURE( stats.thermal.stepMilliseconds == 0.0f );
	VENSURE( b3vThermal_GetEvents( thermal ).count == 0 );

	// The second half completes one step.
	b3vSystem_Step( system, b3Pos_zero, 1.0f / 120.0f );
	stats = b3vSystem_GetStats( system );
	VENSURE( stats.subStepCount == 1 );
	VENSURE_SMALL( stats.accumulatedTime, 1.0e-6f );

	// Zero, negative and non-finite frame times advance nothing.
	b3vSystem_Step( system, b3Pos_zero, 0.0f );
	VENSURE( b3vSystem_GetStats( system ).subStepCount == 0 );
	b3vSystem_Step( system, b3Pos_zero, -1.0f );
	VENSURE( b3vSystem_GetStats( system ).subStepCount == 0 );
	b3vSystem_Step( system, b3Pos_zero, INFINITY );
	stats = b3vSystem_GetStats( system );
	VENSURE( stats.subStepCount == 0 && isfinite( stats.accumulatedTime ) );

	b3vSystem_Destroy( system );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

int VortexelIntegrationTest( void )
{
	VENSURE( b3vGetByteCount() == 0 );
	VRUN_SUBTEST( BridgeTrianglesTest );
	VENSURE( b3vGetByteCount() == 0 );
#if defined( BOX3D_DOUBLE_PRECISION )
	VRUN_SUBTEST( BridgeLargeWorldTest );
	VENSURE( b3vGetByteCount() == 0 );
#endif
	VRUN_SUBTEST( BridgeCollidersTest );
	VENSURE( b3vGetByteCount() == 0 );
	VRUN_SUBTEST( ClickToGoTest );
	VENSURE( b3vGetByteCount() == 0 );
	VRUN_SUBTEST( FullPipelineTest );
	VENSURE( b3vGetByteCount() == 0 );
	VRUN_SUBTEST( ApplyWindTest );
	VENSURE( b3vGetByteCount() == 0 );
	VRUN_SUBTEST( GroundWindAndLeavesTest );
	VENSURE( b3vGetByteCount() == 0 );
	VRUN_SUBTEST( ModuleFlagsTest );
	VENSURE( b3vGetByteCount() == 0 );
	VRUN_SUBTEST( MemoryLimitsTest );
	VENSURE( b3vGetByteCount() == 0 );
	VRUN_SUBTEST( BridgeResumeTest );
	VENSURE( b3vGetByteCount() == 0 );
	VRUN_SUBTEST( FixedStepTest );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}
