// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_geometry.h"
#include "box3d_vortexel/vortexel_physics.h"
#include "box3d_vortexel/vortexel_turbulence.h"

#include "vortexel_internal.h"
#include "vortexel_test_helpers.h"
#include "vortexel_test_macros.h"

#include <stdlib.h>
#include <string.h>

int VortexelPhysicsTest( void );

#define TIME_STEP ( 1.0f / 60.0f )

// Fixtures

static b3Vec3 Vec( float x, float y, float z )
{
	b3Vec3 v = { x, y, z };
	return v;
}

static b3vPhysicsDef MakePhysicsDef( int32_t particleCapacity )
{
	b3vPhysicsDef def = b3vDefaultPhysicsDef();
	def.particleCapacity = particleCapacity;
	return def;
}

// The tests use a zero anchor, so world and anchor space coincide.
static b3vParticleDef MakeParticleDef( int32_t shapeIndex, b3Vec3 position )
{
	b3vParticleDef def = b3vDefaultParticleDef();
	def.shapeIndex = shapeIndex;
	def.position = b3vVec3ToPos( position );
	return def;
}

static int32_t SpawnOne( b3vPhysics* physics, int32_t shapeIndex, b3Vec3 position )
{
	b3vParticleDef def = MakeParticleDef( shapeIndex, position );
	return b3vPhysics_Spawn( physics, &def, 1 );
}

static void StepFrames( b3vPhysics* physics, int32_t frameCount )
{
	for ( int32_t i = 0; i < frameCount; ++i )
	{
		b3vPhysics_Step( physics, TIME_STEP );
	}
}

static const b3vParticle* Particle( const b3vPhysics* physics, int32_t index )
{
	int32_t count = 0;
	const b3vParticle* particles = b3vPhysics_GetParticles( physics, &count );
	B3V_ASSERT( 0 <= index && index < count );
	return particles + index;
}

static float LowestVertexHeight( const b3vPhysics* physics, int32_t index, b3Vec3 up )
{
	b3vPhysicsBufferView view = b3vPhysics_GetBufferView( physics );
	const b3vParticle* particle = view.particles + index;
	const b3vParticleShape* shape = view.shapes + particle->shapeIndex;
	float lowest = 1.0e30f;
	for ( int32_t k = 0; k < shape->vertexCount; ++k )
	{
		b3Vec3 r = b3RotateVector( particle->rotation, b3MulSV( particle->scale, shape->vertices[k] ) );
		lowest = b3vMinFloat( lowest, b3Dot( up, b3Add( particle->position, r ) ) );
	}
	return lowest;
}

// A 28 m window around the anchor, built completely in a few steps.
static b3vGeometryDef MakeGeometryDef( b3vTriangleProviderFcn* provider, void* context )
{
	b3vGeometryDef def = b3vDefaultGeometryDef();
	def.voxelCountX = 56;
	def.voxelCountY = 56;
	def.voxelCountZ = 56;
	def.blockCapacity = 512;
	def.triangleProvider = provider;
	def.triangleProviderContext = context;
	return def;
}

// Open pit: a floor at height zero and four inward facing walls leaning out at 45 degrees. A vertical wall
// on a grid plane turns the whole corner cell into one diagonal contact plane, which makes particles hop.
#define PIT_HALF_WIDTH 1.0f
#define PIT_HEIGHT 4.0f
#define PIT_TRIANGLE_COUNT 10

typedef struct PitContext
{
	b3vTriangle triangles[PIT_TRIANGLE_COUNT];
} PitContext;

// Corners run counter-clockwise seen from the front side.
static void AddPitQuad( PitContext* pit, int32_t quad, b3Vec3 p0, b3Vec3 p1, b3Vec3 p2, b3Vec3 p3 )
{
	pit->triangles[2 * quad] = ( b3vTriangle ){ p0, p1, p2 };
	pit->triangles[2 * quad + 1] = ( b3vTriangle ){ p0, p2, p3 };
}

static void MakePit( PitContext* pit )
{
	float h = PIT_HALF_WIDTH;
	float t = PIT_HEIGHT;
	float o = PIT_HALF_WIDTH + PIT_HEIGHT;
	AddPitQuad( pit, 0, Vec( -h, 0.0f, -h ), Vec( -h, 0.0f, h ), Vec( h, 0.0f, h ), Vec( h, 0.0f, -h ) );
	AddPitQuad( pit, 1, Vec( h, 0.0f, -h ), Vec( h, 0.0f, h ), Vec( o, t, o ), Vec( o, t, -o ) );
	AddPitQuad( pit, 2, Vec( -h, 0.0f, h ), Vec( -h, 0.0f, -h ), Vec( -o, t, -o ), Vec( -o, t, o ) );
	AddPitQuad( pit, 3, Vec( h, 0.0f, h ), Vec( -h, 0.0f, h ), Vec( -o, t, o ), Vec( o, t, o ) );
	AddPitQuad( pit, 4, Vec( -h, 0.0f, -h ), Vec( h, 0.0f, -h ), Vec( o, t, -o ), Vec( -o, t, -o ) );
}

// Distance of a point above the nearest of the five pit surfaces.
static float PitSurfaceDistance( b3Vec3 p )
{
	float diagonal = sqrtf( 0.5f );
	float wallX = diagonal * ( PIT_HALF_WIDTH - fabsf( p.x ) + p.y );
	float wallZ = diagonal * ( PIT_HALF_WIDTH - fabsf( p.z ) + p.y );
	return b3vMinFloat( p.y, b3vMinFloat( wallX, wallZ ) );
}

static bool TriangleOverlaps( const b3vTriangle* triangle, b3AABB bounds )
{
	b3Vec3 lower = b3Min( triangle->a, b3Min( triangle->b, triangle->c ) );
	b3Vec3 upper = b3Max( triangle->a, b3Max( triangle->b, triangle->c ) );
	return lower.x <= bounds.upperBound.x && bounds.lowerBound.x <= upper.x && lower.y <= bounds.upperBound.y &&
		   bounds.lowerBound.y <= upper.y && lower.z <= bounds.upperBound.z && bounds.lowerBound.z <= upper.z;
}

// Follows the cursor contract: state[0] is the next triangle of the pit to examine.
static int32_t PitProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
							void* context )
{
	const PitContext* pit = (const PitContext*)context;
	int32_t next = cursor->sourceRevision == 0u ? 0 : (int32_t)cursor->state[0];
	int32_t budget = cursor->workBudget;
	if ( budget < 1 || ( next < PIT_TRIANGLE_COUNT && ( budget < 2 || capacity < 1 ) ) )
	{
		cursor->workSpent = 0;
		return 0;
	}

	int32_t spent = 1;
	int32_t written = 0;
	while ( next < PIT_TRIANGLE_COUNT && spent < budget && written < capacity )
	{
		if ( TriangleOverlaps( pit->triangles + next, localBounds ) )
		{
			triangles[written] = pit->triangles[next];
			written += 1;
		}
		next += 1;
		spent += 1;
	}

	cursor->state[0] = (uint64_t)next;
	cursor->sourceRevision = 1u;
	cursor->workSpent = spent;
	cursor->done = next >= PIT_TRIANGLE_COUNT;
	return written;
}

// P1

static int LayoutTest( void )
{
	VENSURE( sizeof( b3vParticle ) == 64 );
	VENSURE( offsetof( b3vParticle, position ) == 0 );
	VENSURE( offsetof( b3vParticle, scale ) == 12 );
	VENSURE( offsetof( b3vParticle, rotation ) == 16 );
	VENSURE( offsetof( b3vParticle, linearVelocity ) == 32 );
	VENSURE( offsetof( b3vParticle, restTime ) == 44 );
	VENSURE( offsetof( b3vParticle, angularVelocity ) == 48 );
	VENSURE( offsetof( b3vParticle, shapeIndex ) == 60 );
	VENSURE( offsetof( b3vParticle, flags ) == 62 );

	VENSURE( sizeof( b3vParticleShape ) == 236 );
	VENSURE( offsetof( b3vParticleShape, vertices ) == 0 );
	VENSURE( offsetof( b3vParticleShape, vertexCount ) == 192 );
	VENSURE( offsetof( b3vParticleShape, type ) == 196 );
	VENSURE( offsetof( b3vParticleShape, circumRadius ) == 200 );
	VENSURE( offsetof( b3vParticleShape, inRadius ) == 204 );
	VENSURE( offsetof( b3vParticleShape, invInertia ) == 208 );
	VENSURE( offsetof( b3vParticleShape, friction ) == 220 );
	VENSURE( offsetof( b3vParticleShape, restitution ) == 224 );
	VENSURE( offsetof( b3vParticleShape, windResponse ) == 228 );
	VENSURE( offsetof( b3vParticleShape, flags ) == 232 );
	return 0;
}

// P2

static int CheckShape( const b3vParticleShape* shape, b3vParticleShapeType type, int32_t vertexCount, float inRadius )
{
	VENSURE( shape->type == (uint32_t)type );
	VENSURE( shape->vertexCount == vertexCount );
	VENSURE_SMALL( shape->inRadius - inRadius, 1.0e-6f );

	b3Vec3 sum = b3Vec3_zero;
	float radius = 0.0f;
	for ( int32_t i = 0; i < shape->vertexCount; ++i )
	{
		sum = b3Add( sum, shape->vertices[i] );
		radius = b3vMaxFloat( radius, b3Length( shape->vertices[i] ) );
	}

	VENSURE_SMALL( b3Length( sum ) / (float)vertexCount, 1.0e-6f );
	VENSURE_SMALL( shape->circumRadius - radius, 1.0e-6f );
	return 0;
}

static int CheckMaterial( const b3vParticleShape* shape, float friction, float restitution, float windResponse,
						  uint32_t flags )
{
	VENSURE( shape->friction == friction );
	VENSURE( shape->restitution == restitution );
	VENSURE( shape->windResponse == windResponse );
	VENSURE( shape->flags == flags );
	return 0;
}

static int ShapeBuilderTest( void )
{
	b3vParticleShape tetra = b3vMakeTetraShape( 0.5f );
	VENSURE( CheckShape( &tetra, b3v_particleTetra, 4, 0.5f / 3.0f ) == 0 );
	VENSURE( CheckMaterial( &tetra, 0.6f, 0.25f, 0.05f, 0u ) == 0 );
	VENSURE_SMALL( tetra.circumRadius - 0.5f, 1.0e-6f );

	b3vParticleShape box = b3vMakeBoxShape( Vec( 0.1f, 0.2f, 0.3f ) );
	VENSURE( CheckShape( &box, b3v_particleBox, 8, 0.1f ) == 0 );
	VENSURE( CheckMaterial( &box, 0.6f, 0.25f, 0.05f, 0u ) == 0 );
	VENSURE_SMALL( box.circumRadius - sqrtf( 0.14f ), 1.0e-6f );
	VENSURE_SMALL( box.invInertia.x - 3.0f / 0.13f, 1.0e-4f );
	VENSURE_SMALL( box.invInertia.y - 3.0f / 0.10f, 1.0e-4f );
	VENSURE_SMALL( box.invInertia.z - 3.0f / 0.05f, 1.0e-4f );
	// Binary corner order with x fastest
	VENSURE( box.vertices[1].x > 0.0f && box.vertices[1].y < 0.0f && box.vertices[1].z < 0.0f );
	VENSURE( box.vertices[6].x < 0.0f && box.vertices[6].y > 0.0f && box.vertices[6].z > 0.0f );

	b3vParticleShape octahedron = b3vMakeOctahedronShape( 0.4f );
	VENSURE( CheckShape( &octahedron, b3v_particleOctahedron, 6, 0.4f / sqrtf( 3.0f ) ) == 0 );
	VENSURE( CheckMaterial( &octahedron, 0.6f, 0.25f, 0.05f, 0u ) == 0 );
	VENSURE_SMALL( octahedron.circumRadius - 0.4f, 1.0e-6f );

	b3vParticleShape prism = b3vMakeTriPrismShape( 0.3f, 0.5f );
	VENSURE( CheckShape( &prism, b3v_particleTriPrism, 6, 0.15f ) == 0 );
	VENSURE( CheckMaterial( &prism, 0.6f, 0.25f, 0.05f, 0u ) == 0 );
	VENSURE_SMALL( prism.circumRadius - sqrtf( 0.34f ), 1.0e-6f );

	b3vParticleShape leaf = b3vMakeLeafQuadShape( 0.1f, 0.2f, 0.005f );
	VENSURE( CheckShape( &leaf, b3v_particleLeafQuad, 4, 0.005f ) == 0 );
	VENSURE( CheckMaterial( &leaf, 0.8f, 0.05f, 4.0f, B3V_SHAPE_THIN ) == 0 );
	VENSURE_SMALL( leaf.circumRadius - sqrtf( 0.05f ), 1.0e-6f );
	// The flat axis uses 5 percent of the larger half size
	VENSURE_SMALL( leaf.invInertia.x - 3.0f / ( 0.01f * 0.01f + 0.2f * 0.2f ), 1.0e-3f );

	b3vParticleShape rock = b3vMakeRockShape( 1.0f, 17u );
	VENSURE( CheckShape( &rock, b3v_particleRock, 12, 0.75f * 0.7947f ) == 0 );
	VENSURE( CheckMaterial( &rock, 0.7f, 0.2f, 0.03f, 0u ) == 0 );
	VENSURE( 0.7f < rock.circumRadius && rock.circumRadius < 1.15f );

	b3vParticleShape same = b3vMakeRockShape( 1.0f, 17u );
	b3vParticleShape other = b3vMakeRockShape( 1.0f, 18u );
	VENSURE( memcmp( &rock, &same, sizeof( rock ) ) == 0 );
	VENSURE( memcmp( &rock, &other, sizeof( rock ) ) != 0 );
	return 0;
}

// P3

static int WeldingTest( void )
{
	b3vRandom random = b3vMakeRandom( 5u, 1u );
	b3Vec3 points[24];
	for ( int32_t i = 0; i < 24; ++i )
	{
		int32_t corner = i % 8;
		points[i].x = ( ( corner & 1 ) != 0 ? 0.2f : -0.2f ) + b3vRandomRange( &random, -1.0e-5f, 1.0e-5f );
		points[i].y = ( ( corner & 2 ) != 0 ? 0.2f : -0.2f ) + b3vRandomRange( &random, -1.0e-5f, 1.0e-5f );
		points[i].z = ( ( corner & 4 ) != 0 ? 0.2f : -0.2f ) + b3vRandomRange( &random, -1.0e-5f, 1.0e-5f );
	}

	b3Vec3 welded[24];
	VENSURE( b3vWeldVertices( points, 24, 1.0e-4f, welded, 24 ) == 8 );
	for ( int32_t i = 0; i < 8; ++i )
	{
		// First occurrence wins
		VENSURE( memcmp( welded + i, points + i, sizeof( b3Vec3 ) ) == 0 );
	}

	b3Vec3 small[4];
	small[3] = Vec( 9.0f, 9.0f, 9.0f );
	VENSURE( b3vWeldVertices( points, 24, 1.0e-4f, small, 3 ) == 8 );
	VENSURE( small[3].x == 9.0f );

	b3vParticleShape shape;
	VENSURE( b3vMakeCustomShape( points, 24, 1.0e-4f, 0.0f, &shape ) );
	VENSURE( shape.vertexCount == 8 );
	VENSURE( shape.type == (uint32_t)b3v_particleCustom );
	VENSURE( CheckMaterial( &shape, 0.6f, 0.25f, 0.05f, 0u ) == 0 );
	VENSURE_SMALL( shape.inRadius - 0.15f, 1.0e-4f );
	VENSURE( b3vMakeCustomShape( points, 24, 1.0e-4f, 0.05f, &shape ) );
	VENSURE( shape.inRadius == 0.05f );

	b3Vec3 many[17];
	for ( int32_t i = 0; i < 17; ++i )
	{
		many[i] = Vec( 0.1f * (float)i, 0.01f * (float)( i * i ), (float)( i % 3 ) );
	}
	VENSURE( b3vMakeCustomShape( many, 17, 1.0e-4f, 0.0f, &shape ) == false );
	VENSURE( b3vMakeCustomShape( many, 16, 1.0e-4f, 0.0f, &shape ) );
	VENSURE( shape.vertexCount == 16 );
	VENSURE( b3vMakeCustomShape( many, 3, 1.0e-4f, 0.0f, &shape ) == false );
	return 0;
}

// A mesh export may repeat a few corners many times, so the input size has no limit of its own.
#define DUPLICATE_POINT_COUNT 70000

// Every eighth point repeats one corner of a unit box.
static void FillBoxCorners( b3Vec3* points )
{
	for ( int32_t i = 0; i < DUPLICATE_POINT_COUNT; ++i )
	{
		int32_t corner = i % 8;
		points[i] = Vec( ( corner & 1 ) != 0 ? 0.5f : -0.5f, ( corner & 2 ) != 0 ? 0.5f : -0.5f,
						 ( corner & 4 ) != 0 ? 0.5f : -0.5f );
	}
}

static int LargeInputWeldingTest( void )
{
	b3Vec3* points = (b3Vec3*)malloc( DUPLICATE_POINT_COUNT * sizeof( b3Vec3 ) );
	VENSURE( points != NULL );
	FillBoxCorners( points );

	// The output only has to hold the unique points.
	b3Vec3 welded[8];
	int32_t weldedCount = b3vWeldVertices( points, DUPLICATE_POINT_COUNT, 1.0e-4f, welded, 8 );
	bool firstWins = weldedCount == 8 && memcmp( welded, points, sizeof( welded ) ) == 0;

	b3vParticleShape shape;
	bool made = b3vMakeCustomShape( points, DUPLICATE_POINT_COUNT, 1.0e-4f, 0.0f, &shape );
	free( points );

	VENSURE( weldedCount == 8 );
	VENSURE( firstWins );
	VENSURE( made );
	VENSURE( shape.vertexCount == 8 );
	for ( int32_t i = 0; i < 8; ++i )
	{
		VENSURE( fabsf( shape.vertices[i].x ) == 0.5f );
		VENSURE( fabsf( shape.vertices[i].y ) == 0.5f );
		VENSURE( fabsf( shape.vertices[i].z ) == 0.5f );
	}
	VENSURE_SMALL( shape.circumRadius - sqrtf( 0.75f ), 1.0e-6f );
	return 0;
}

// P4

static void PlanarCorners( b3Vec3 normal, b3Vec3 cellMin, float size, float offset, float distances[8] )
{
	for ( int32_t k = 0; k < 8; ++k )
	{
		b3Vec3 corner = { cellMin.x + ( ( k & 1 ) != 0 ? size : 0.0f ), cellMin.y + ( ( k & 2 ) != 0 ? size : 0.0f ),
						  cellMin.z + ( ( k & 4 ) != 0 ? size : 0.0f ) };
		distances[k] = b3Dot( normal, corner ) - offset;
	}
}

static int RepresentativeNormalTest( void )
{
	b3vRandom random = b3vMakeRandom( 11u, 2u );
	int32_t tested = 0;
	while ( tested < 50 )
	{
		b3Vec3 m = { b3vRandomRange( &random, -1.0f, 1.0f ), b3vRandomRange( &random, -1.0f, 1.0f ),
					 b3vRandomRange( &random, -1.0f, 1.0f ) };
		if ( b3Length( m ) < 0.1f )
		{
			continue;
		}
		m = b3Normalize( m );

		b3Vec3 cellMin = { b3vRandomRange( &random, -2.0f, 2.0f ), b3vRandomRange( &random, -2.0f, 2.0f ),
						   b3vRandomRange( &random, -2.0f, 2.0f ) };
		float distances[8];
		PlanarCorners( m, cellMin, 0.5f, b3vRandomRange( &random, -1.0f, 1.0f ), distances );

		b3Vec3 n = b3vComputeRepresentativeNormal( distances, Vec( 0.0f, 1.0f, 0.0f ) );
		VENSURE_SMALL( b3Distance( n, m ), 1.0e-4f );
		tested += 1;
	}

	float flat[8] = { 0.3f, 0.3f, 0.3f, 0.3f, 0.3f, 0.3f, 0.3f, 0.3f };
	b3Vec3 fallback = { 0.0f, 0.0f, 1.0f };
	b3Vec3 n = b3vComputeRepresentativeNormal( flat, fallback );
	VENSURE( n.x == fallback.x && n.y == fallback.y && n.z == fallback.z );
	return 0;
}

// P5

static int RestOnGroundTest( void )
{
	float ground = 10.25f;
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), ground );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.geometry = geometry;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	b3vParticleShape box = b3vMakeBoxShape( Vec( 0.25f, 0.2f, 0.25f ) );
	VENSURE( b3vPhysics_AddShape( physics, &box ) == 0 );

	b3vParticleDef particleDef = MakeParticleDef( 0, Vec( 0.3f, ground + 1.0f, 0.2f ) );
	particleDef.rotation = b3MakeQuatFromAxisAngle( b3Normalize( Vec( 1.0f, 0.0f, 1.0f ) ), 0.2f );
	VENSURE( b3vPhysics_Spawn( physics, &particleDef, 1 ) == 1 );

	StepFrames( physics, 180 );

	const b3vParticle* particle = Particle( physics, 0 );
	VENSURE( ( particle->flags & B3V_PARTICLE_RESTING ) != 0 );
	VENSURE( ( particle->flags & B3V_PARTICLE_TERRAIN_CONTACT ) != 0 );
	VENSURE_SMALL( LowestVertexHeight( physics, 0, Vec( 0.0f, 1.0f, 0.0f ) ) - ground, 0.03f );
	VENSURE( b3Length( particle->linearVelocity ) == 0.0f );
	VENSURE( b3Length( particle->angularVelocity ) == 0.0f );
	VENSURE( b3vPhysics_GetStats( physics ).restingCount == 1 );
	VENSURE( b3vPhysics_GetStats( physics ).terrainContacts == 1 );

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// P6

static int SlopeSettlingTest( void )
{
	float angle = 20.0f * B3_PI / 180.0f;
	b3Vec3 normal = { sinf( angle ), cosf( angle ), 0.0f };
	TestPlaneContext plane = TestMakePlaneContext( normal, 0.0f );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.geometry = geometry;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	b3vParticleShape box = b3vMakeBoxShape( Vec( 0.25f, 0.15f, 0.25f ) );
	box.friction = 0.6f;
	VENSURE( b3vPhysics_AddShape( physics, &box ) == 0 );

	b3vParticleDef particleDef = MakeParticleDef( 0, b3MulSV( 0.17f, normal ) );
	particleDef.rotation = b3MakeQuatFromAxisAngle( Vec( 0.0f, 0.0f, 1.0f ), -angle );
	VENSURE( b3vPhysics_Spawn( physics, &particleDef, 1 ) == 1 );

	StepFrames( physics, 180 );
	b3Vec3 start = Particle( physics, 0 )->position;
	StepFrames( physics, 60 );
	b3Vec3 end = Particle( physics, 0 )->position;

	VENSURE( b3Distance( start, end ) < 0.01f );
	// Still on the surface and close to where it started
	VENSURE_SMALL( b3Dot( normal, end ) - 0.15f, 0.05f );
	VENSURE( b3Length( end ) < 1.0f );

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// Resting contact settling must not hold debris on a slope steeper than its friction angle.
static int SteepSlopeSlidingTest( void )
{
	float angle = 40.0f * B3_PI / 180.0f;
	b3Vec3 normal = { sinf( angle ), cosf( angle ), 0.0f };
	TestPlaneContext plane = TestMakePlaneContext( normal, 0.0f );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	b3vPhysicsDef def = MakePhysicsDef( 1 );
	def.geometry = geometry;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	b3vParticleShape box = b3vMakeBoxShape( Vec( 0.1f, 0.06f, 0.1f ) );
	VENSURE( b3vPhysics_AddShape( physics, &box ) == 0 );

	b3vParticleDef particleDef = MakeParticleDef( 0, b3MulSV( 0.061f, normal ) );
	particleDef.rotation = b3MakeQuatFromAxisAngle( Vec( 0.0f, 0.0f, 1.0f ), -angle );
	VENSURE( b3vPhysics_Spawn( physics, &particleDef, 1 ) == 1 );

	StepFrames( physics, 90 );

	VENSURE( ( Particle( physics, 0 )->flags & B3V_PARTICLE_RESTING ) == 0 );
	VENSURE( b3Length( Particle( physics, 0 )->position ) > 1.0f );

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// P7

typedef struct BounceResult
{
	/// Largest center height after the first contact.
	float reboundHeight;
	float maxUpwardSpeed;
	float finalHeight;
	bool touched;
} BounceResult;

static BounceResult DropOctahedron( const b3vGeometry* geometry, float radius, float gap, int32_t frameCount )
{
	BounceResult result = { 0 };
	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.geometry = geometry;
	b3vPhysics* physics = b3vPhysics_Create( &def );

	b3vParticleShape octahedron = b3vMakeOctahedronShape( radius );
	octahedron.restitution = 0.5f;
	b3vPhysics_AddShape( physics, &octahedron );
	SpawnOne( physics, 0, Vec( 0.25f, radius + gap, 0.25f ) );

	for ( int32_t i = 0; i < frameCount; ++i )
	{
		b3vPhysics_Step( physics, TIME_STEP );
		const b3vParticle* particle = Particle( physics, 0 );
		if ( ( particle->flags & B3V_PARTICLE_TERRAIN_CONTACT ) != 0 )
		{
			result.touched = true;
		}

		if ( result.touched )
		{
			result.reboundHeight = b3vMaxFloat( result.reboundHeight, particle->position.y );
			result.maxUpwardSpeed = b3vMaxFloat( result.maxUpwardSpeed, particle->linearVelocity.y );
		}
		result.finalHeight = particle->position.y;
	}

	b3vPhysics_Destroy( physics );
	return result;
}

static int RestitutionTest( void )
{
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), 0.0f );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	float radius = 0.25f;
	BounceResult high = DropOctahedron( geometry, radius, 1.0f, 120 );
	VENSURE( high.touched );
	VENSURE( high.maxUpwardSpeed > 1.0f );
	VENSURE( high.reboundHeight - radius > 0.05f );
	VENSURE( high.reboundHeight - radius < 1.0f );

	// A gap of 5 mm gives an impact speed below the 0.5 m/s restitution threshold.
	BounceResult low = DropOctahedron( geometry, radius, 0.005f, 60 );
	VENSURE( low.touched );
	VENSURE( low.maxUpwardSpeed < 0.05f );
	VENSURE_SMALL( low.finalHeight - radius, 0.02f );

	b3vGeometry_Destroy( geometry );
	return 0;
}

// P8

static int ParticlePairTest( void )
{
	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.gravity = b3Vec3_zero;
	def.linearDamping = 0.0f;
	def.angularDamping = 0.0f;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	float radius = 0.2f;
	b3vParticleShape octahedron = b3vMakeOctahedronShape( radius );
	octahedron.windResponse = 0.0f;
	VENSURE( b3vPhysics_AddShape( physics, &octahedron ) == 0 );

	b3vParticleDef defs[2];
	defs[0] = MakeParticleDef( 0, Vec( -0.3f, 0.0f, 0.0f ) );
	defs[0].linearVelocity = Vec( 1.5f, 0.1f, 0.0f );
	defs[1] = MakeParticleDef( 0, Vec( 0.3f, 0.02f, 0.0f ) );
	defs[1].linearVelocity = Vec( -0.5f, 0.0f, 0.0f );
	VENSURE( b3vPhysics_Spawn( physics, defs, 2 ) == 2 );

	b3Vec3 before = b3Add( defs[0].linearVelocity, defs[1].linearVelocity );
	int32_t contactSteps = 0;
	for ( int32_t i = 0; i < 60; ++i )
	{
		b3vPhysics_Step( physics, TIME_STEP );
		contactSteps += b3vPhysics_GetStats( physics ).particleContacts > 0 ? 1 : 0;
	}

	const b3vParticle* a = Particle( physics, 0 );
	const b3vParticle* b = Particle( physics, 1 );
	b3Vec3 after = b3Add( a->linearVelocity, b->linearVelocity );
	b3Vec3 d = b3Sub( b->position, a->position );

	VENSURE( contactSteps > 0 );
	VENSURE( b3Distance( before, after ) < 1.0e-4f );
	VENSURE( b3Length( d ) > 2.0f * octahedron.inRadius );
	VENSURE( b3Dot( b3Sub( b->linearVelocity, a->linearVelocity ), d ) > 0.0f );
	VENSURE( b3vPhysics_GetStats( physics ).particleContacts == 0 );

	b3vPhysics_Destroy( physics );
	return 0;
}

// Awake particles that keep pushing each other apart while slow must still reach the rest delay.
static int SlowOverlapRestTest( void )
{
	float ground = 0.25f;
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), ground );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	// A weak push keeps the correction above the wake length for far longer than the rest delay of 0.5 s.
	b3vPhysicsDef def = MakePhysicsDef( 2 );
	def.geometry = geometry;
	def.particlePushFactor = 0.01f;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	b3vParticleShape box = b3vMakeBoxShape( Vec( 0.1f, 0.1f, 0.1f ) );
	VENSURE( b3vPhysics_AddShape( physics, &box ) == 0 );
	VENSURE( SpawnOne( physics, 0, Vec( 0.0f, ground + 0.1f, 0.0f ) ) == 1 );
	VENSURE( SpawnOne( physics, 0, Vec( 0.1f, ground + 0.1f, 0.0f ) ) == 1 );

	StepFrames( physics, 60 );

	const b3vParticle* a = Particle( physics, 0 );
	const b3vParticle* b = Particle( physics, 1 );
	// Pushed apart, but still overlapping
	float distance = b3Distance( a->position, b->position );
	VENSURE( 0.12f < distance && distance < 2.0f * box.inRadius );
	VENSURE( ( a->flags & B3V_PARTICLE_RESTING ) != 0 );
	VENSURE( ( b->flags & B3V_PARTICLE_RESTING ) != 0 );

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// P9

#define PILE_COUNT 200

static void AddPileShapes( b3vPhysics* physics )
{
	b3vParticleShape shapes[5];
	shapes[0] = b3vMakeTetraShape( 0.15f );
	shapes[1] = b3vMakeBoxShape( Vec( 0.1f, 0.08f, 0.12f ) );
	shapes[2] = b3vMakeOctahedronShape( 0.14f );
	shapes[3] = b3vMakeTriPrismShape( 0.13f, 0.08f );
	shapes[4] = b3vMakeRockShape( 0.13f, 3u );
	for ( int32_t i = 0; i < 5; ++i )
	{
		b3vPhysics_AddShape( physics, shapes + i );
	}
}

typedef float SurfaceDistanceFcn( b3Vec3 p );

// Smallest surface distance over every world space vertex of every particle. Negative is penetration.
static float LowestVertexDistance( const b3vPhysics* physics, SurfaceDistanceFcn* distance )
{
	b3vPhysicsBufferView view = b3vPhysics_GetBufferView( physics );
	float lowest = 1.0e30f;
	for ( int32_t i = 0; i < view.particleCount; ++i )
	{
		const b3vParticle* particle = view.particles + i;
		const b3vParticleShape* shape = view.shapes + particle->shapeIndex;
		for ( int32_t k = 0; k < shape->vertexCount; ++k )
		{
			b3Vec3 r = b3RotateVector( particle->rotation, b3MulSV( particle->scale, shape->vertices[k] ) );
			lowest = b3vMinFloat( lowest, distance( b3Add( particle->position, r ) ) );
		}
	}
	return lowest;
}

// The mixed pile in a grid above floorHeight. Returns NULL on failure.
static b3vPhysics* CreatePile( const b3vGeometry* geometry, float floorHeight )
{
	b3vPhysicsDef def = MakePhysicsDef( PILE_COUNT );
	def.geometry = geometry;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	if ( physics == NULL )
	{
		return NULL;
	}
	AddPileShapes( physics );

	b3vRandom random = b3vMakeRandom( 21u, 3u );
	for ( int32_t i = 0; i < PILE_COUNT; ++i )
	{
		int32_t column = i % 6;
		int32_t row = ( i / 6 ) % 6;
		int32_t layer = i / 36;
		b3Vec3 position = { -0.75f + 0.3f * (float)column, floorHeight + 0.3f + 0.3f * (float)layer,
							-0.75f + 0.3f * (float)row };
		b3vParticleDef particleDef = MakeParticleDef( i % 5, position );
		b3Vec3 axis = { b3vRandomRange( &random, -1.0f, 1.0f ), 1.0f, b3vRandomRange( &random, -1.0f, 1.0f ) };
		particleDef.rotation = b3MakeQuatFromAxisAngle( b3Normalize( axis ), b3vRandomRange( &random, -3.0f, 3.0f ) );
		if ( b3vPhysics_Spawn( physics, &particleDef, 1 ) != 1 )
		{
			b3vPhysics_Destroy( physics );
			return NULL;
		}
	}

	return physics;
}

static float MaxParticleSpeed( const b3vPhysics* physics )
{
	int32_t count = 0;
	const b3vParticle* particles = b3vPhysics_GetParticles( physics, &count );
	float maxSpeed = 0.0f;
	for ( int32_t i = 0; i < count; ++i )
	{
		maxSpeed = b3vMaxFloat( maxSpeed, b3Length( particles[i].linearVelocity ) );
	}
	return maxSpeed;
}

static int PileStabilityTest( void )
{
	PitContext pit;
	MakePit( &pit );
	b3vGeometryDef geometryDef = MakeGeometryDef( PitProvider, &pit );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	b3vPhysics* physics = CreatePile( geometry, 0.0f );
	VENSURE( physics != NULL );

	StepFrames( physics, 300 );

	float maxSpeed = MaxParticleSpeed( physics );
	float lowest = LowestVertexDistance( physics, PitSurfaceDistance );
	b3vPhysicsStats stats = b3vPhysics_GetStats( physics );
	printf( "    pile: max speed %.3f m/s, lowest vertex %.4f m above the surface, resting %d\n", maxSpeed, lowest,
			stats.restingCount );
	VENSURE( stats.particleCount == PILE_COUNT );
	VENSURE( maxSpeed < 0.5f );
	VENSURE( lowest >= -0.1f );

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// A resting pile must not creep into the terrain over 20 seconds.

#define WALLED_FLOOR_HEIGHT 0.25f
#define WALLED_HALF_WIDTH 1.0f

// Flat terrain floor, whose distance field is exact, between four static box colliders.
static float WalledFloorDistance( b3Vec3 p )
{
	float walls = b3vMinFloat( WALLED_HALF_WIDTH - fabsf( p.x ), WALLED_HALF_WIDTH - fabsf( p.z ) );
	return b3vMinFloat( p.y - WALLED_FLOOR_HEIGHT, walls );
}

static int WalledPileCreepTest( void )
{
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), WALLED_FLOOR_HEIGHT );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	float offset = WALLED_HALF_WIDTH + 0.5f;
	b3Vec3 sideX = { 0.5f, 3.0f, 2.0f };
	b3Vec3 sideZ = { 2.0f, 3.0f, 0.5f };
	b3vDynamicCollider walls[4];
	walls[0] = b3vMakeBoxCollider( Vec( offset, 3.0f, 0.0f ), b3Quat_identity, sideX );
	walls[1] = b3vMakeBoxCollider( Vec( -offset, 3.0f, 0.0f ), b3Quat_identity, sideX );
	walls[2] = b3vMakeBoxCollider( Vec( 0.0f, 3.0f, offset ), b3Quat_identity, sideZ );
	walls[3] = b3vMakeBoxCollider( Vec( 0.0f, 3.0f, -offset ), b3Quat_identity, sideZ );
	b3vGeometry_SetColliders( geometry, walls, 4 );

	b3vPhysics* physics = CreatePile( geometry, WALLED_FLOOR_HEIGHT );
	VENSURE( physics != NULL );

	StepFrames( physics, 1200 );

	float lowest = LowestVertexDistance( physics, WalledFloorDistance );
	b3vPhysicsStats stats = b3vPhysics_GetStats( physics );
	printf( "    walled pile after 20 s: lowest vertex %.4f m above the surface, resting %d\n", lowest,
			stats.restingCount );
	VENSURE( stats.particleCount == PILE_COUNT );
	VENSURE( lowest >= -0.05f );

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// The pit corners carry a few centimeters of static error from the one plane contact model, so the pit pile
// is held to the P9 bound and must not sink further after it has settled.
static int PitPileCreepTest( void )
{
	PitContext pit;
	MakePit( &pit );
	b3vGeometryDef geometryDef = MakeGeometryDef( PitProvider, &pit );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	b3vPhysics* physics = CreatePile( geometry, 0.0f );
	VENSURE( physics != NULL );

	StepFrames( physics, 300 );
	float early = LowestVertexDistance( physics, PitSurfaceDistance );
	StepFrames( physics, 900 );
	float late = LowestVertexDistance( physics, PitSurfaceDistance );

	printf( "    pit pile: lowest vertex %.4f m after 5 s, %.4f m after 20 s\n", early, late );
	VENSURE( b3vPhysics_GetStats( physics ).particleCount == PILE_COUNT );
	VENSURE( late >= -0.1f );
	VENSURE( late >= early - 0.01f );

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// P10

#define PEBBLE_COUNT 3

static int DynamicColliderTest( void )
{
	b3vGeometryDef geometryDef = MakeGeometryDef( NULL, NULL );
	b3vGeometry* geometry = b3vGeometry_Create( &geometryDef );
	VENSURE( geometry != NULL );

	b3vDynamicCollider colliders[2];
	colliders[0] = b3vMakeBoxCollider( Vec( 0.0f, -0.5f, 0.0f ), b3Quat_identity, Vec( 5.0f, 0.5f, 5.0f ) );
	colliders[0].flags = B3V_COLLIDER_PUSHES_PARTICLES | B3V_COLLIDER_THIN_STATIC;
	b3vGeometry_SetColliders( geometry, colliders, 1 );

	b3vPhysicsDef def = MakePhysicsDef( PEBBLE_COUNT );
	def.geometry = geometry;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	b3vParticleShape pebble = b3vMakeBoxShape( Vec( 0.08f, 0.06f, 0.08f ) );
	VENSURE( b3vPhysics_AddShape( physics, &pebble ) == 0 );
	for ( int32_t i = 0; i < PEBBLE_COUNT; ++i )
	{
		VENSURE( SpawnOne( physics, 0, Vec( 0.6f * (float)i, 0.08f, 0.0f ) ) == 1 );
	}

	StepFrames( physics, 180 );
	VENSURE( b3vPhysics_GetStats( physics ).restingCount == PEBBLE_COUNT );
	VENSURE( b3vPhysics_GetStats( physics ).colliderContacts == PEBBLE_COUNT );

	colliders[1] = b3vMakeBoxCollider( Vec( -0.6f, 0.15f, 0.0f ), b3Quat_identity, Vec( 0.05f, 0.2f, 0.5f ) );
	colliders[1].linearVelocity = Vec( 4.0f, 0.0f, 0.0f );

	float maxSpeedAlong[PEBBLE_COUNT] = { 0.0f };
	bool woke[PEBBLE_COUNT] = { false };
	int32_t wakeUps = 0;
	for ( int32_t step = 0; step < 30; ++step )
	{
		colliders[1].center.x += colliders[1].linearVelocity.x * TIME_STEP;
		b3vGeometry_SetColliders( geometry, colliders, 2 );
		b3vPhysics_Step( physics, TIME_STEP );
		wakeUps += b3vPhysics_GetStats( physics ).wakeUps;

		for ( int32_t i = 0; i < PEBBLE_COUNT; ++i )
		{
			const b3vParticle* particle = Particle( physics, i );
			maxSpeedAlong[i] = b3vMaxFloat( maxSpeedAlong[i], particle->linearVelocity.x );
			woke[i] = woke[i] || ( particle->flags & B3V_PARTICLE_RESTING ) == 0;
		}
	}

	VENSURE( wakeUps >= PEBBLE_COUNT );
	for ( int32_t i = 0; i < PEBBLE_COUNT; ++i )
	{
		VENSURE( woke[i] );
		VENSURE( maxSpeedAlong[i] > 1.0f );
		VENSURE( Particle( physics, i )->position.x > 0.6f * (float)i + 0.2f );
	}

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// Candidate lists longer than the local query buffer must not hide a pushing collider.

#define PASSIVE_COLLIDER_COUNT 70

static int ManyColliderTest( void )
{
	b3vGeometryDef geometryDef = MakeGeometryDef( NULL, NULL );
	b3vGeometry* geometry = b3vGeometry_Create( &geometryDef );
	VENSURE( geometry != NULL );

	b3vDynamicCollider colliders[PASSIVE_COLLIDER_COUNT + 1];
	for ( int32_t i = 0; i < PASSIVE_COLLIDER_COUNT; ++i )
	{
		colliders[i] = b3vMakeBoxCollider( b3Vec3_zero, b3Quat_identity, Vec( 0.5f, 0.5f, 0.5f ) );
		colliders[i].flags = B3V_COLLIDER_OCCLUDES_WIND;
	}

	// The face of the pushing box lies just behind the particle center.
	b3vDynamicCollider* pusher = colliders + PASSIVE_COLLIDER_COUNT;
	*pusher = b3vMakeBoxCollider( Vec( -0.25f, 0.0f, 0.0f ), b3Quat_identity, Vec( 0.2f, 0.5f, 0.5f ) );
	pusher->flags = B3V_COLLIDER_PUSHES_PARTICLES;
	pusher->linearVelocity = Vec( 3.0f, 0.0f, 0.0f );
	b3vGeometry_SetColliders( geometry, colliders, PASSIVE_COLLIDER_COUNT + 1 );
	VENSURE( b3vGeometry_GetStats( geometry ).colliderOverflows == 0 );
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, b3Vec3_zero, NULL, 0 ) == PASSIVE_COLLIDER_COUNT + 1 );

	b3vPhysicsDef def = MakePhysicsDef( 1 );
	def.geometry = geometry;
	def.gravity = b3Vec3_zero;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	b3vParticleShape octahedron = b3vMakeOctahedronShape( 0.2f );
	VENSURE( b3vPhysics_AddShape( physics, &octahedron ) == 0 );
	VENSURE( SpawnOne( physics, 0, b3Vec3_zero ) == 1 );

	b3vPhysics_Step( physics, TIME_STEP );

	VENSURE( b3vPhysics_GetStats( physics ).colliderContacts == 1 );
	VENSURE( Particle( physics, 0 )->linearVelocity.x > 1.0f );

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// P11

static int WakeUpTest( void )
{
	float ground = 0.25f;
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), ground );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	b3vTurbulenceDef turbulenceDef = b3vDefaultTurbulenceDef();
	turbulenceDef.enableSimulation = false;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &turbulenceDef );
	VENSURE( turbulence != NULL );

	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.geometry = geometry;
	def.turbulence = turbulence;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	b3vParticleShape leaf = b3vMakeLeafQuadShape( 0.1f, 0.15f, 0.005f );
	b3vParticleShape rock = b3vMakeRockShape( 0.12f, 5u );
	VENSURE( rock.type == (uint32_t)b3v_particleRock );
	VENSURE( b3vPhysics_AddShape( physics, &leaf ) == 0 );
	VENSURE( b3vPhysics_AddShape( physics, &rock ) == 1 );
	VENSURE( SpawnOne( physics, 0, Vec( 0.0f, ground + 0.03f, 0.0f ) ) == 1 );
	VENSURE( SpawnOne( physics, 1, Vec( 2.0f, ground + 0.1f, 0.0f ) ) == 1 );

	StepFrames( physics, 180 );
	VENSURE( ( Particle( physics, 0 )->flags & B3V_PARTICLE_RESTING ) != 0 );
	VENSURE( ( Particle( physics, 1 )->flags & B3V_PARTICLE_RESTING ) != 0 );

	// Still air leaves the resting leaf alone
	StepFrames( physics, 60 );
	VENSURE( ( Particle( physics, 0 )->flags & B3V_PARTICLE_RESTING ) != 0 );

	b3vTurbulence_SetGlobalWind( turbulence, Vec( 6.0f, 0.0f, 0.0f ) );
	float maxSpin = 0.0f;
	bool leafWoke = false;
	for ( int32_t i = 0; i < 30; ++i )
	{
		b3vPhysics_Step( physics, TIME_STEP );
		const b3vParticle* particle = Particle( physics, 0 );
		maxSpin = b3vMaxFloat( maxSpin, b3Length( particle->angularVelocity ) );
		leafWoke = leafWoke || ( particle->flags & B3V_PARTICLE_RESTING ) == 0;
		VENSURE( ( Particle( physics, 1 )->flags & B3V_PARTICLE_RESTING ) != 0 );
	}

	VENSURE( leafWoke );
	VENSURE( maxSpin > 5.0f );

	b3vPhysics_Destroy( physics );
	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int WindWakeLightDebrisTest( void )
{
	float ground = 0.25f;
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), ground );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	b3vTurbulenceDef turbulenceDef = b3vDefaultTurbulenceDef();
	turbulenceDef.enableSimulation = false;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &turbulenceDef );
	VENSURE( turbulence != NULL );

	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.geometry = geometry;
	def.turbulence = turbulence;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	b3vParticleShape debris = b3vMakeBoxShape( Vec( 0.1f, 0.04f, 0.12f ) );
	debris.windResponse = 1.5f;
	debris.friction = 0.3f;
	b3vParticleShape rock = b3vMakeRockShape( 0.12f, 5u );
	rock.windResponse = 0.03f;
	rock.friction = 0.7f;
	VENSURE( b3vPhysics_AddShape( physics, &debris ) == 0 );
	VENSURE( b3vPhysics_AddShape( physics, &rock ) == 1 );
	VENSURE( SpawnOne( physics, 0, Vec( 0.0f, ground + 0.06f, 0.0f ) ) == 1 );
	VENSURE( SpawnOne( physics, 1, Vec( -2.0f, ground + 0.1f, 0.0f ) ) == 1 );

	StepFrames( physics, 180 );
	VENSURE( ( Particle( physics, 0 )->flags & B3V_PARTICLE_RESTING ) != 0 );
	VENSURE( ( Particle( physics, 1 )->flags & B3V_PARTICLE_RESTING ) != 0 );
	b3Vec3 debrisStart = Particle( physics, 0 )->position;
	b3Vec3 rockStart = Particle( physics, 1 )->position;

	b3vTurbulence_SetGlobalWind( turbulence, Vec( 12.0f, 0.0f, 0.0f ) );
	bool debrisWoke = false;
	for ( int32_t i = 0; i < 60; ++i )
	{
		b3vPhysics_Step( physics, TIME_STEP );
		debrisWoke = debrisWoke || ( Particle( physics, 0 )->flags & B3V_PARTICLE_RESTING ) == 0;
		VENSURE( ( Particle( physics, 1 )->flags & B3V_PARTICLE_RESTING ) != 0 );
	}

	b3Vec3 debrisEnd = Particle( physics, 0 )->position;
	b3Vec3 rockEnd = Particle( physics, 1 )->position;
	printf( "    wind wake: debris moved %g, rock moved %g\n", debrisEnd.x - debrisStart.x,
			b3Length( b3Sub( rockEnd, rockStart ) ) );
	VENSURE( debrisWoke );
	VENSURE( debrisEnd.x - debrisStart.x > 0.5f );
	VENSURE( b3Length( b3Sub( rockEnd, rockStart ) ) < 1.0e-4f );

	b3vPhysics_Destroy( physics );
	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	return 0;
}

// P12

static int32_t FindByTag( const b3vPhysics* physics, uint32_t tag )
{
	b3vPhysicsBufferView view = b3vPhysics_GetBufferView( physics );
	for ( int32_t i = 0; i < view.particleCount; ++i )
	{
		if ( view.tags[i] == tag )
		{
			return i;
		}
	}
	return -1;
}

#define LIFETIME_COUNT 20

static int LifetimeTest( void )
{
	b3vPhysicsDef def = MakePhysicsDef( LIFETIME_COUNT );
	def.enableParticleCollision = false;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	b3vPhysics* reference = b3vPhysics_Create( &def );
	VENSURE( physics != NULL && reference != NULL );

	b3vParticleShape box = b3vMakeBoxShape( Vec( 0.1f, 0.1f, 0.1f ) );
	VENSURE( b3vPhysics_AddShape( physics, &box ) == 0 );
	VENSURE( b3vPhysics_AddShape( reference, &box ) == 0 );

	for ( int32_t i = 0; i < LIFETIME_COUNT; ++i )
	{
		b3vParticleDef particleDef = MakeParticleDef( 0, Vec( 2.0f * (float)i, 1.0f, 0.0f ) );
		particleDef.linearVelocity = Vec( 0.1f * (float)i, 2.0f, 0.0f );
		particleDef.angularVelocity = Vec( 0.0f, 0.2f * (float)i, 1.0f );
		particleDef.tag = (uint32_t)( 100 + i );
		particleDef.lifetime = ( i % 2 ) == 0 ? 1.0f : 0.0f;
		VENSURE( b3vPhysics_Spawn( physics, &particleDef, 1 ) == 1 );
		if ( particleDef.lifetime == 0.0f )
		{
			VENSURE( b3vPhysics_Spawn( reference, &particleDef, 1 ) == 1 );
		}
	}

	StepFrames( physics, 59 );
	StepFrames( reference, 59 );
	VENSURE( b3vPhysics_GetStats( physics ).particleCount == LIFETIME_COUNT );

	int32_t removed = 0;
	for ( int32_t i = 0; i < 2; ++i )
	{
		StepFrames( physics, 1 );
		StepFrames( reference, 1 );
		removed += b3vPhysics_GetStats( physics ).removedCount;
	}

	b3vPhysicsBufferView view = b3vPhysics_GetBufferView( physics );
	b3vPhysicsBufferView expected = b3vPhysics_GetBufferView( reference );
	VENSURE( removed == LIFETIME_COUNT / 2 );
	VENSURE( view.particleCount == LIFETIME_COUNT / 2 );
	VENSURE( expected.particleCount == LIFETIME_COUNT / 2 );
	for ( int32_t i = 0; i < expected.particleCount; ++i )
	{
		int32_t index = FindByTag( physics, expected.tags[i] );
		VENSURE( index >= 0 );
		VENSURE( view.lifetimes[index] == 0.0f );
		VENSURE( memcmp( view.particles + index, expected.particles + i, sizeof( b3vParticle ) ) == 0 );
	}

	b3vPhysics_Clear( physics );
	VENSURE( b3vPhysics_GetStats( physics ).particleCount == 0 );

	b3vPhysics_Destroy( reference );
	b3vPhysics_Destroy( physics );
	return 0;
}

// API behavior outside the numbered plan

typedef struct DrawCounter
{
	int32_t boxes;
	int32_t points;
} DrawCounter;

static void CountBox( b3Pos center, b3Quat rotation, b3Vec3 halfExtents, uint32_t color, void* context )
{
	VMAYBE_UNUSED( center );
	VMAYBE_UNUSED( rotation );
	VMAYBE_UNUSED( halfExtents );
	VMAYBE_UNUSED( color );
	( (DrawCounter*)context )->boxes += 1;
}

static void CountPoint( b3Pos p, float size, uint32_t color, void* context )
{
	VMAYBE_UNUSED( p );
	VMAYBE_UNUSED( size );
	VMAYBE_UNUSED( color );
	( (DrawCounter*)context )->points += 1;
}

static int ApiTest( void )
{
	b3vPhysicsDef def = MakePhysicsDef( 16 );
	def.shapeCapacity = 1;
	def.gravity = b3Vec3_zero;
	def.killHeight = -5.0f;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );

	b3vParticleShape box = b3vMakeBoxShape( Vec( 0.1f, 0.1f, 0.1f ) );
	box.windResponse = 0.0f;
	VENSURE( b3vPhysics_AddShape( physics, &box ) == 0 );
	VENSURE( b3vPhysics_AddShape( physics, &box ) == -1 );

	b3vParticleDef defs[20];
	for ( int32_t i = 0; i < 20; ++i )
	{
		defs[i] = MakeParticleDef( 0, Vec( 1.0f * (float)i, 0.0f, 0.0f ) );
		defs[i].flags = 0xFFFFu;
	}
	VENSURE( b3vPhysics_Spawn( physics, defs, 20 ) == 16 );
	VENSURE( Particle( physics, 0 )->flags == B3V_PARTICLE_NO_PARTICLE_COLLISION );

	b3vPhysics_ApplyRadialImpulse( physics, Vec( -1.0f, 0.0f, 0.0f ), 4.0f, 8.0f );
	VENSURE_SMALL( Particle( physics, 0 )->linearVelocity.x - 6.0f, 1.0e-5f );
	VENSURE_SMALL( Particle( physics, 2 )->linearVelocity.x - 2.0f, 1.0e-5f );
	VENSURE( Particle( physics, 3 )->linearVelocity.x == 0.0f );

	DrawCounter counter = { 0, 0 };
	b3vDebugDraw draw = b3vDefaultDebugDraw();
	draw.drawBoxFcn = CountBox;
	draw.drawPointFcn = CountPoint;
	draw.context = &counter;
	draw.flags = B3V_DRAW_PARTICLES | B3V_DRAW_PARTICLE_CONTACTS;
	draw.cullRadius = 100.0f;
	b3vPhysics_Draw( physics, &draw );
	VENSURE( counter.boxes == 16 && counter.points == 0 );
	draw.maxPrimitives = 5;
	counter.boxes = 0;
	b3vPhysics_Draw( physics, &draw );
	VENSURE( counter.boxes == 5 );

	// Below the kill height
	b3vPhysics_Clear( physics );
	VENSURE( SpawnOne( physics, 0, Vec( 0.0f, -6.0f, 0.0f ) ) == 1 );
	b3vPhysics_Step( physics, TIME_STEP );
	VENSURE( b3vPhysics_GetStats( physics ).particleCount == 0 );
	VENSURE( b3vPhysics_GetStats( physics ).removedCount == 1 );

	b3vPhysics_Destroy( physics );
	return 0;
}

// P13

typedef struct FailingAllocator
{
	int32_t callCount;
	// Zero-based index of the allocation call that fails
	int32_t failIndex;
} FailingAllocator;

static void* FailingAlloc( size_t size, int32_t alignment, void* context )
{
	FailingAllocator* allocator = (FailingAllocator*)context;
	int32_t index = allocator->callCount;
	allocator->callCount += 1;
	if ( index == allocator->failIndex )
	{
		return NULL;
	}

	// The base pointer is stored just below the aligned address.
	void* base = malloc( size + (size_t)alignment + sizeof( void* ) );
	if ( base == NULL )
	{
		return NULL;
	}

	uintptr_t mask = (uintptr_t)alignment - 1u;
	uintptr_t address = ( (uintptr_t)base + sizeof( void* ) + mask ) & ~mask;
	( (void**)address )[-1] = base;
	return (void*)address;
}

static void FailingFree( void* memory, size_t size, void* context )
{
	VMAYBE_UNUSED( size );
	VMAYBE_UNUSED( context );
	free( ( (void**)memory )[-1] );
}

// Welding never allocates. Unique points beyond the output and the 256 point stack buffer are counted with a stack
// bit set, which covers inputs of up to 65536 points.

#define WELD_STACK_POINTS 256
#define WELD_COUNTED_POINTS 65536
#define WELD_UNIQUE_POINTS 1000

typedef struct WeldRun
{
	int32_t count;
	int32_t allocationCalls;
} WeldRun;

// Welds with an installed allocator that counts its calls and fails the first one.
static WeldRun RunWeld( const b3Vec3* points, int32_t count, b3Vec3* welded, int32_t capacity )
{
	FailingAllocator state = { 0, 0 };
	b3vAllocator allocator = { FailingAlloc, FailingFree, &state };
	b3vSetAllocator( &allocator );
	WeldRun run;
	run.count = b3vWeldVertices( points, count, 1.0e-4f, welded, capacity );
	run.allocationCalls = state.callCount;
	b3vSetAllocator( NULL );
	return run;
}

// Cycles through uniqueCount distinct points.
static void FillCycle( b3Vec3* points, int32_t uniqueCount )
{
	for ( int32_t i = 0; i < DUPLICATE_POINT_COUNT; ++i )
	{
		points[i] = Vec( (float)( i % uniqueCount ), 0.0f, 0.0f );
	}
}

static int WeldAllocationFreeTest( void )
{
	VENSURE( b3vGetByteCount() == 0 );
	b3Vec3* points = (b3Vec3*)malloc( DUPLICATE_POINT_COUNT * sizeof( b3Vec3 ) );
	VENSURE( points != NULL );

	// Few unique points in a large input, counted without an output and with one that is too small
	FillBoxCorners( points );
	WeldRun query = RunWeld( points, DUPLICATE_POINT_COUNT, NULL, 0 );
	b3Vec3 small[5];
	small[4] = Vec( 9.0f, 9.0f, 9.0f );
	WeldRun truncated = RunWeld( points, DUPLICATE_POINT_COUNT, small, 4 );
	bool smallWritten = memcmp( small, points, 4 * sizeof( b3Vec3 ) ) == 0 && small[4].x == 9.0f;

	// More unique points than the stack buffer holds, at the largest counted input
	FillCycle( points, WELD_UNIQUE_POINTS );
	WeldRun counted = RunWeld( points, WELD_COUNTED_POINTS, NULL, 0 );
	WeldRun tooLarge = RunWeld( points, WELD_COUNTED_POINTS + 1, NULL, 0 );
	WeldRun large = RunWeld( points, DUPLICATE_POINT_COUNT, small, 4 );
	bool largeWritten = memcmp( small, points, 4 * sizeof( b3Vec3 ) ) == 0 && small[4].x == 9.0f;

	// A large input is exact while the output and the stack buffer hold its unique points.
	FillCycle( points, WELD_STACK_POINTS + 4 );
	WeldRun full = RunWeld( points, DUPLICATE_POINT_COUNT, small, 4 );
	FillCycle( points, WELD_STACK_POINTS + 5 );
	WeldRun overflow = RunWeld( points, DUPLICATE_POINT_COUNT, small, 4 );
	free( points );

	VENSURE( query.count == 8 && query.allocationCalls == 0 );
	VENSURE( truncated.count == 8 && truncated.allocationCalls == 0 );
	VENSURE( smallWritten );
	VENSURE( counted.count == WELD_UNIQUE_POINTS && counted.allocationCalls == 0 );
	VENSURE( tooLarge.count == -1 && tooLarge.allocationCalls == 0 );
	VENSURE( large.count == -1 && large.allocationCalls == 0 );
	VENSURE( largeWritten );
	VENSURE( full.count == WELD_STACK_POINTS + 4 && full.allocationCalls == 0 );
	VENSURE( overflow.count == -1 && overflow.allocationCalls == 0 );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

#define BENCHMARK_COUNT 10000
#define BENCHMARK_FRAMES 60

static void SpawnBlock( b3vPhysics* physics, int32_t count, int32_t shapeCount, float spacing, uint64_t seed )
{
	b3vRandom random = b3vMakeRandom( seed, 4u );
	for ( int32_t i = 0; i < count; ++i )
	{
		b3Vec3 position = { spacing * (float)( i % 25 ), 1.0f + spacing * (float)( i / 625 ),
							spacing * (float)( ( i / 25 ) % 25 ) };
		b3vParticleDef def = MakeParticleDef( i % shapeCount, position );
		def.linearVelocity.x = b3vRandomRange( &random, -0.5f, 0.5f );
		def.linearVelocity.y = b3vRandomRange( &random, -0.5f, 0.5f );
		def.linearVelocity.z = b3vRandomRange( &random, -0.5f, 0.5f );
		def.angularVelocity.y = b3vRandomRange( &random, -3.0f, 3.0f );
		def.tag = (uint32_t)i;
		// Every seventh particle expires during the run
		def.lifetime = ( i % 7 ) == 0 ? b3vRandomRange( &random, 0.5f, 4.0f ) : 0.0f;
		b3vPhysics_Spawn( physics, &def, 1 );
	}
}

static void RunBenchmark( b3vPhysics* physics )
{
	AddPileShapes( physics );
	SpawnBlock( physics, BENCHMARK_COUNT, 5, 0.1f, 8u );

	int64_t contacts = 0;
	uint64_t ticks = b3GetTicks();
	for ( int32_t i = 0; i < BENCHMARK_FRAMES; ++i )
	{
		b3vPhysics_Step( physics, TIME_STEP );
		contacts += b3vPhysics_GetStats( physics ).particleContacts;
	}
	float milliseconds = b3GetMilliseconds( ticks );

	printf( "    benchmark: %d particles, %d frames, %.2f ms per step, %d particles in contact per step\n", BENCHMARK_COUNT,
			BENCHMARK_FRAMES, milliseconds / (float)BENCHMARK_FRAMES, (int32_t)( contacts / BENCHMARK_FRAMES ) );
}

static int MemoryTest( void )
{
	b3vPhysicsDef def = b3vDefaultPhysicsDef();
	VENSURE( def.particleCapacity == BENCHMARK_COUNT );
	int64_t expected = b3vComputePhysicsMemory( &def );
	VENSURE( expected > 0 );
	VENSURE( expected <= 10 * B3V_MIB );

	int64_t before = b3vGetByteCount();
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );
	VENSURE( b3vGetByteCount() - before == expected );
	VENSURE( b3vPhysics_GetStats( physics ).byteCount == expected );
	printf( "    memory: %lld bytes\n", (long long)expected );

	RunBenchmark( physics );

	// Stepping never allocates
	VENSURE( b3vGetByteCount() - before == expected );
	b3vPhysics_Destroy( physics );
	VENSURE( b3vGetByteCount() == before );

	b3vPhysicsDef invalid = def;
	invalid.particleBucketCount = 1000;
	VENSURE( b3vComputePhysicsMemory( &invalid ) == -1 );

	// Every allocation of Create fails once and leaves nothing behind
	VENSURE( b3vGetByteCount() == 0 );
	int32_t failures = 0;
	bool created = false;
	for ( int32_t failIndex = 0; failIndex < 64 && created == false; ++failIndex )
	{
		FailingAllocator state = { 0, failIndex };
		b3vAllocator allocator = { FailingAlloc, FailingFree, &state };
		b3vSetAllocator( &allocator );
		b3vPhysics* candidate = b3vPhysics_Create( &def );
		if ( candidate == NULL )
		{
			failures += 1;
		}
		else
		{
			created = true;
			b3vPhysics_Destroy( candidate );
		}
		int64_t leaked = b3vGetByteCount();
		b3vSetAllocator( NULL );
		VENSURE( leaked == 0 );
	}

	VENSURE( created );
	VENSURE( failures >= 8 );
	return 0;
}

// P14

typedef struct Checksums
{
	uint32_t particles;
	uint32_t tags;
	uint32_t lifetimes;
	int32_t count;
	int64_t contacts;
} Checksums;

#define DETERMINISM_COUNT 1500

static Checksums RunDeterminismScene( b3vTaskSystem taskSystem )
{
	Checksums result = { 0 };
	b3vPhysicsDef def = MakePhysicsDef( DETERMINISM_COUNT );
	def.taskSystem = taskSystem;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	if ( physics == NULL )
	{
		return result;
	}

	AddPileShapes( physics );
	b3vParticleShape leaf = b3vMakeLeafQuadShape( 0.08f, 0.1f, 0.01f );
	b3vPhysics_AddShape( physics, &leaf );
	SpawnBlock( physics, DETERMINISM_COUNT, 6, 0.11f, 99u );

	for ( int32_t i = 0; i < 300; ++i )
	{
		if ( i == 100 )
		{
			b3vPhysicsBufferView view = b3vPhysics_GetBufferView( physics );
			b3vPhysics_ApplyRadialImpulse( physics, view.particles[0].position, 3.0f, 4.0f );
		}
		b3vPhysics_Step( physics, TIME_STEP );
		result.contacts += b3vPhysics_GetStats( physics ).particleContacts;
	}

	b3vPhysicsBufferView view = b3vPhysics_GetBufferView( physics );
	result.count = view.particleCount;
	result.particles = b3vChecksum( view.particles, view.particleCount * (int32_t)sizeof( b3vParticle ) );
	result.tags = b3vChecksum( view.tags, view.particleCount * (int32_t)sizeof( uint32_t ) );
	result.lifetimes = b3vChecksum( view.lifetimes, view.particleCount * (int32_t)sizeof( float ) );

	b3vPhysics_Destroy( physics );
	return result;
}

static int DeterminismTest( void )
{
	Checksums serial = RunDeterminismScene( TestSerialTasks() );
	Checksums shuffled = RunDeterminismScene( TestShuffledTasks( 7 ) );

	VENSURE( serial.count > 0 && serial.count < DETERMINISM_COUNT );
	VENSURE( serial.contacts > 0 );
	VENSURE( serial.count == shuffled.count );
	VENSURE( serial.contacts == shuffled.contacts );
	VENSURE( serial.particles == shuffled.particles );
	VENSURE( serial.tags == shuffled.tags );
	VENSURE( serial.lifetimes == shuffled.lifetimes );
	return 0;
}

static int RoundShapeBuilderTest( void )
{
	b3vParticleShape sphere = b3vMakeSphereShape( 0.2f );
	VENSURE( sphere.type == (uint32_t)b3v_particleSphere && sphere.vertexCount == 0 );
	VENSURE( sphere.circumRadius == 0.2f && sphere.inRadius == 0.2f );
	VENSURE_SMALL( sphere.invInertia.x - 62.5f, 1.0e-3f );
	VENSURE( sphere.invInertia.y == sphere.invInertia.x && sphere.invInertia.z == sphere.invInertia.x );
	VENSURE( CheckMaterial( &sphere, 0.6f, 0.25f, 0.05f, 0u ) == 0 );

	b3vParticleShape capsule = b3vMakeCapsuleShape( 0.1f, 0.3f );
	VENSURE( capsule.type == (uint32_t)b3v_particleCapsule && capsule.vertexCount == 2 );
	VENSURE( capsule.vertices[0].x == 0.0f && capsule.vertices[0].y == -0.3f && capsule.vertices[0].z == 0.0f );
	VENSURE( capsule.vertices[1].x == 0.0f && capsule.vertices[1].y == 0.3f && capsule.vertices[1].z == 0.0f );
	VENSURE_SMALL( capsule.circumRadius - 0.4f, 1.0e-6f );
	VENSURE( capsule.inRadius == 0.1f );
	VENSURE_SMALL( capsule.invInertia.x - 20.93244f, 1.0e-3f );
	VENSURE_SMALL( capsule.invInertia.y - 207.5472f, 1.0e-2f );
	VENSURE( capsule.invInertia.z == capsule.invInertia.x );
	VENSURE( CheckMaterial( &capsule, 0.6f, 0.25f, 0.05f, 0u ) == 0 );

	b3vPhysicsDef def = MakePhysicsDef( 4 );
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );
	VENSURE( b3vPhysics_AddShape( physics, &sphere ) == 0 );
	VENSURE( b3vPhysics_AddShape( physics, &capsule ) == 1 );
	b3vParticleShape broken = capsule;
	broken.vertexCount = 1;
	VENSURE( b3vPhysics_AddShape( physics, &broken ) == -1 );
	broken = b3vMakeBoxShape( Vec( 0.1f, 0.1f, 0.1f ) );
	broken.vertexCount = 0;
	VENSURE( b3vPhysics_AddShape( physics, &broken ) == -1 );
	b3vPhysics_Destroy( physics );
	return 0;
}

static int AddRoundShapes( b3vPhysics* physics )
{
	b3vParticleShape sphere = b3vMakeSphereShape( 0.2f );
	b3vParticleShape capsule = b3vMakeCapsuleShape( 0.1f, 0.3f );
	VENSURE( b3vPhysics_AddShape( physics, &sphere ) == 0 );
	VENSURE( b3vPhysics_AddShape( physics, &capsule ) == 1 );
	return 0;
}

static int RoundShapeDropTest( void )
{
	float ground = 0.0f;
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), ground );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.geometry = geometry;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );
	VENSURE( AddRoundShapes( physics ) == 0 );

	b3vParticleDef defs[2];
	defs[0] = MakeParticleDef( 0, Vec( -2.0f, 2.0f, 0.2f ) );
	defs[1] = MakeParticleDef( 1, Vec( 2.0f, 2.0f, 0.3f ) );
	defs[1].rotation = b3MakeQuatFromAxisAngle( Vec( 0.0f, 0.0f, 1.0f ), 1.3f );
	VENSURE( b3vPhysics_Spawn( physics, defs, 2 ) == 2 );

	float rebound[2] = { 0.0f, 0.0f };
	for ( int32_t step = 0; step < 600; ++step )
	{
		b3vPhysics_Step( physics, TIME_STEP );
		for ( int32_t i = 0; i < 2; ++i )
		{
			rebound[i] = b3vMaxFloat( rebound[i], Particle( physics, i )->linearVelocity.y );
		}
	}

	const b3vParticle* ball = Particle( physics, 0 );
	const b3vParticle* rod = Particle( physics, 1 );
	printf( "    round drop: rebound %g and %g, heights %g and %g\n", rebound[0], rebound[1], ball->position.y,
			rod->position.y );
	VENSURE( rebound[0] > 0.5f && rebound[0] < 4.0f );
	VENSURE( rebound[1] > 0.1f && rebound[1] < 4.0f );
	VENSURE( ( ball->flags & B3V_PARTICLE_RESTING ) != 0 && ( rod->flags & B3V_PARTICLE_RESTING ) != 0 );
	VENSURE_SMALL( ball->position.y - ( ground + 0.2f ), 0.02f );
	VENSURE_SMALL( rod->position.y - ( ground + 0.1f ), 0.02f );
	b3Vec3 axis = b3RotateVector( rod->rotation, Vec( 0.0f, 1.0f, 0.0f ) );
	VENSURE_SMALL( axis.y, 0.05f );
	VENSURE( b3vPhysics_GetStats( physics ).restingCount == 2 );
	VENSURE( b3vPhysics_GetStats( physics ).terrainContacts == 2 );

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int RoundShapeRollingTest( void )
{
	TestPlaneContext plane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), 0.0f );
	b3vGeometryDef geometryDef = MakeGeometryDef( TestPlaneProvider, &plane );
	b3vGeometry* geometry = TestBuildGeometry( &geometryDef, 200 );
	VENSURE( geometry != NULL );

	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.geometry = geometry;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );
	VENSURE( AddRoundShapes( physics ) == 0 );

	b3vParticleDef defs[2];
	defs[0] = MakeParticleDef( 0, Vec( -8.0f, 0.2f, -3.0f ) );
	defs[0].linearVelocity = Vec( 3.0f, 0.0f, 0.0f );
	defs[1] = MakeParticleDef( 1, Vec( -8.0f, 0.1f, 3.0f ) );
	defs[1].rotation = b3MakeQuatFromAxisAngle( Vec( 1.0f, 0.0f, 0.0f ), 0.5f * B3_PI );
	defs[1].linearVelocity = Vec( 3.0f, 0.0f, 0.0f );
	VENSURE( b3vPhysics_Spawn( physics, defs, 2 ) == 2 );

	StepFrames( physics, 30 );
	for ( int32_t i = 0; i < 2; ++i )
	{
		const b3vParticle* p = Particle( physics, i );
		float radius = i == 0 ? 0.2f : 0.1f;
		VENSURE( p->linearVelocity.x > 0.5f );
		VENSURE( p->angularVelocity.z < -1.0f );
		VENSURE_SMALL( p->linearVelocity.x + p->angularVelocity.z * radius, 0.15f );
	}

	StepFrames( physics, 900 );
	for ( int32_t i = 0; i < 2; ++i )
	{
		const b3vParticle* p = Particle( physics, i );
		printf( "    round roll: particle %d stopped at x %g\n", i, p->position.x );
		VENSURE( ( p->flags & B3V_PARTICLE_RESTING ) != 0 );
		VENSURE( p->position.x > -6.5f && p->position.x < 8.0f );
		VENSURE( b3Length( p->linearVelocity ) == 0.0f && b3Length( p->angularVelocity ) == 0.0f );
	}

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int RoundShapeColliderTest( void )
{
	b3vGeometryDef geometryDef = MakeGeometryDef( NULL, NULL );
	b3vGeometry* geometry = b3vGeometry_Create( &geometryDef );
	VENSURE( geometry != NULL );

	b3vDynamicCollider colliders[2];
	colliders[0] = b3vMakeBoxCollider( Vec( 0.0f, -0.5f, 0.0f ), b3Quat_identity, Vec( 5.0f, 0.5f, 5.0f ) );
	colliders[0].flags = B3V_COLLIDER_PUSHES_PARTICLES | B3V_COLLIDER_THIN_STATIC;
	b3vGeometry_SetColliders( geometry, colliders, 1 );

	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.geometry = geometry;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );
	VENSURE( AddRoundShapes( physics ) == 0 );
	b3vParticleDef defs[2];
	defs[0] = MakeParticleDef( 0, Vec( 0.0f, 0.2f, -0.2f ) );
	defs[1] = MakeParticleDef( 1, Vec( 0.0f, 0.1f, 0.35f ) );
	defs[1].rotation = b3MakeQuatFromAxisAngle( Vec( 1.0f, 0.0f, 0.0f ), 0.5f * B3_PI );
	VENSURE( b3vPhysics_Spawn( physics, defs, 2 ) == 2 );

	StepFrames( physics, 180 );
	VENSURE( b3vPhysics_GetStats( physics ).restingCount == 2 );
	VENSURE( b3vPhysics_GetStats( physics ).colliderContacts == 2 );
	VENSURE_SMALL( Particle( physics, 0 )->position.y - 0.2f, 0.02f );
	VENSURE_SMALL( Particle( physics, 1 )->position.y - 0.1f, 0.02f );

	colliders[1] = b3vMakeBoxCollider( Vec( -0.7f, 0.15f, 0.0f ), b3Quat_identity, Vec( 0.05f, 0.2f, 1.0f ) );
	colliders[1].linearVelocity = Vec( 4.0f, 0.0f, 0.0f );
	for ( int32_t step = 0; step < 30; ++step )
	{
		colliders[1].center.x += colliders[1].linearVelocity.x * TIME_STEP;
		b3vGeometry_SetColliders( geometry, colliders, 2 );
		b3vPhysics_Step( physics, TIME_STEP );
	}

	for ( int32_t i = 0; i < 2; ++i )
	{
		const b3vParticle* p = Particle( physics, i );
		VENSURE( ( p->flags & B3V_PARTICLE_RESTING ) == 0 );
		VENSURE( p->position.x > 0.8f );
		VENSURE( p->linearVelocity.x > 0.5f );
	}

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int RoundShapeZeroMarginColliderTest( void )
{
	b3vGeometryDef geometryDef = MakeGeometryDef( NULL, NULL );
	geometryDef.colliderQueryMargin = 0.0f;
	b3vGeometry* geometry = b3vGeometry_Create( &geometryDef );
	VENSURE( geometry != NULL );

	b3vDynamicCollider box = b3vMakeBoxCollider( b3Vec3_zero, b3Quat_identity, Vec( 0.5f, 2.0f, 2.0f ) );
	box.linearVelocity = Vec( 4.0f, 0.0f, 0.0f );
	b3vGeometry_SetColliders( geometry, &box, 1 );

	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.geometry = geometry;
	def.gravity = b3Vec3_zero;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );
	b3vParticleShape sphere = b3vMakeSphereShape( 0.5f );
	b3vParticleShape capsule = b3vMakeCapsuleShape( 0.5f, 0.3f );
	VENSURE( b3vPhysics_AddShape( physics, &sphere ) == 0 );
	VENSURE( b3vPhysics_AddShape( physics, &capsule ) == 1 );

	b3vParticleDef defs[2];
	defs[0] = MakeParticleDef( 0, Vec( 0.75f, 0.0f, -1.0f ) );
	defs[1] = MakeParticleDef( 1, Vec( 0.75f, 0.0f, 1.0f ) );
	VENSURE( b3vPhysics_Spawn( physics, defs, 2 ) == 2 );

	b3vPhysics_Step( physics, TIME_STEP );
	VENSURE( b3vPhysics_GetStats( physics ).colliderContacts == 2 );
	for ( int32_t i = 0; i < 2; ++i )
	{
		const b3vParticle* p = Particle( physics, i );
		VENSURE( ( p->flags & B3V_PARTICLE_COLLIDER_CONTACT ) != 0 );
		VENSURE( p->linearVelocity.x > 3.0f );
		VENSURE( p->position.x > 0.85f );
	}

	b3vPhysics_Destroy( physics );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int RoundShapePairTest( void )
{
	b3vPhysicsDef def = MakePhysicsDef( 4 );
	def.gravity = b3Vec3_zero;
	def.linearDamping = 0.0f;
	def.angularDamping = 0.0f;
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );
	VENSURE( AddRoundShapes( physics ) == 0 );

	b3vParticleDef defs[2];
	defs[0] = MakeParticleDef( 0, Vec( -0.4f, 0.0f, 0.0f ) );
	defs[0].linearVelocity = Vec( 1.5f, 0.0f, 0.0f );
	defs[1] = MakeParticleDef( 1, Vec( 0.4f, 0.0f, 0.0f ) );
	defs[1].linearVelocity = Vec( -0.5f, 0.0f, 0.0f );
	VENSURE( b3vPhysics_Spawn( physics, defs, 2 ) == 2 );

	int32_t contactSteps = 0;
	float closest = 1.0f;
	for ( int32_t i = 0; i < 60; ++i )
	{
		b3vPhysics_Step( physics, TIME_STEP );
		contactSteps += b3vPhysics_GetStats( physics ).particleContacts > 0 ? 1 : 0;
		closest = b3vMinFloat( closest, b3Distance( Particle( physics, 0 )->position, Particle( physics, 1 )->position ) );
	}

	b3Vec3 d = b3Sub( Particle( physics, 1 )->position, Particle( physics, 0 )->position );
	b3Vec3 relative = b3Sub( Particle( physics, 1 )->linearVelocity, Particle( physics, 0 )->linearVelocity );
	VENSURE( contactSteps > 0 );
	VENSURE( closest > 0.25f && closest < 0.3f );
	VENSURE( b3Length( d ) > 0.3f );
	VENSURE( b3Dot( relative, d ) > 0.0f );

	b3vPhysics_Destroy( physics );
	return 0;
}

typedef struct RoundDrawCounter
{
	int32_t spheres;
	int32_t capsules;
	int32_t boxes;
	float sphereRadius;
	float capsuleLength;
	float capsuleRadius;
} RoundDrawCounter;

static void RecordSphere( b3Pos center, float radius, uint32_t color, void* context )
{
	B3V_UNUSED( center );
	B3V_UNUSED( color );
	RoundDrawCounter* counter = (RoundDrawCounter*)context;
	counter->spheres += 1;
	counter->sphereRadius = radius;
}

static void RecordCapsule( b3Pos p1, b3Pos p2, float radius, uint32_t color, void* context )
{
	B3V_UNUSED( color );
	RoundDrawCounter* counter = (RoundDrawCounter*)context;
	counter->capsules += 1;
	counter->capsuleLength = b3Length( b3SubPos( p2, p1 ) );
	counter->capsuleRadius = radius;
}

static void RecordBox( b3Pos center, b3Quat rotation, b3Vec3 halfExtents, uint32_t color, void* context )
{
	B3V_UNUSED( center );
	B3V_UNUSED( rotation );
	B3V_UNUSED( halfExtents );
	B3V_UNUSED( color );
	( (RoundDrawCounter*)context )->boxes += 1;
}

static int RoundShapeDrawTest( void )
{
	b3vPhysicsDef def = MakePhysicsDef( 4 );
	b3vPhysics* physics = b3vPhysics_Create( &def );
	VENSURE( physics != NULL );
	VENSURE( AddRoundShapes( physics ) == 0 );
	b3vParticleDef defs[2];
	defs[0] = MakeParticleDef( 0, Vec( 0.0f, 0.0f, 0.0f ) );
	defs[0].scale = 2.0f;
	defs[1] = MakeParticleDef( 1, Vec( 1.0f, 0.0f, 0.0f ) );
	defs[1].scale = 2.0f;
	VENSURE( b3vPhysics_Spawn( physics, defs, 2 ) == 2 );

	RoundDrawCounter counter = { 0 };
	b3vDebugDraw draw = b3vDefaultDebugDraw();
	draw.drawSphereFcn = RecordSphere;
	draw.drawCapsuleFcn = RecordCapsule;
	draw.context = &counter;
	draw.flags = B3V_DRAW_PARTICLES;
	draw.cullRadius = 100.0f;
	draw.maxPrimitives = 100;
	b3vPhysics_Draw( physics, &draw );
	VENSURE( counter.spheres == 1 && counter.capsules == 1 );
	VENSURE_SMALL( counter.sphereRadius - 0.4f, 1.0e-6f );
	VENSURE_SMALL( counter.capsuleRadius - 0.2f, 1.0e-6f );
	VENSURE_SMALL( counter.capsuleLength - 1.2f, 1.0e-5f );

	RoundDrawCounter fallback = { 0 };
	draw.drawSphereFcn = NULL;
	draw.drawCapsuleFcn = NULL;
	draw.drawBoxFcn = RecordBox;
	draw.context = &fallback;
	b3vPhysics_Draw( physics, &draw );
	VENSURE( fallback.boxes == 2 );

	b3vPhysics_Destroy( physics );
	return 0;
}

int VortexelPhysicsTest( void )
{
	VRUN_SUBTEST( LayoutTest );
	VRUN_SUBTEST( ShapeBuilderTest );
	VRUN_SUBTEST( RoundShapeBuilderTest );
	VRUN_SUBTEST( RoundShapeDropTest );
	VRUN_SUBTEST( RoundShapeRollingTest );
	VRUN_SUBTEST( RoundShapeColliderTest );
	VRUN_SUBTEST( RoundShapeZeroMarginColliderTest );
	VRUN_SUBTEST( RoundShapePairTest );
	VRUN_SUBTEST( RoundShapeDrawTest );
	VRUN_SUBTEST( WeldingTest );
	VRUN_SUBTEST( LargeInputWeldingTest );
	VRUN_SUBTEST( RepresentativeNormalTest );
	VRUN_SUBTEST( RestOnGroundTest );
	VRUN_SUBTEST( SlopeSettlingTest );
	VRUN_SUBTEST( SteepSlopeSlidingTest );
	VRUN_SUBTEST( RestitutionTest );
	VRUN_SUBTEST( ParticlePairTest );
	VRUN_SUBTEST( SlowOverlapRestTest );
	VRUN_SUBTEST( PileStabilityTest );
	VRUN_SUBTEST( WalledPileCreepTest );
	VRUN_SUBTEST( PitPileCreepTest );
	VRUN_SUBTEST( DynamicColliderTest );
	VRUN_SUBTEST( ManyColliderTest );
	VRUN_SUBTEST( WakeUpTest );
	VRUN_SUBTEST( WindWakeLightDebrisTest );
	VRUN_SUBTEST( LifetimeTest );
	VRUN_SUBTEST( ApiTest );
	VRUN_SUBTEST( WeldAllocationFreeTest );
	VRUN_SUBTEST( MemoryTest );
	VRUN_SUBTEST( DeterminismTest );

	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}
