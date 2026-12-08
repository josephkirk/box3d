// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_turbulence.h"

// T15: the Turbulence header must not pull any higher module.
#if defined( B3V_THERMAL_HEADER ) || defined( B3V_PHYSICS_HEADER ) || defined( B3V_BRIDGE_HEADER )
#error "vortexel_turbulence.h includes a higher module"
#endif

#include "vortexel_internal.h"
#include "vortexel_test_helpers.h"
#include "vortexel_test_macros.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

int VortexelTurbulenceTest( void );

#define STEP ( 1.0f / 60.0f )

static b3Vec3 Vec( float x, float y, float z )
{
	b3Vec3 v = { x, y, z };
	return v;
}

static b3Pos Position( float x, float y, float z )
{
	return b3vVec3ToPos( Vec( x, y, z ) );
}

static b3vTurbulenceDef SmallDef( int32_t countX, int32_t countY, int32_t countZ )
{
	b3vTurbulenceDef def = b3vDefaultTurbulenceDef();
	def.cellCountX = countX;
	def.cellCountY = countY;
	def.cellCountZ = countZ;
	return def;
}

static void Run( b3vTurbulence* turbulence, b3Pos focus, int32_t steps )
{
	for ( int32_t i = 0; i < steps; ++i )
	{
		b3vTurbulence_Step( turbulence, focus, STEP );
	}
}

// Geometry window centered on the origin at the default 0.5 m voxel size. Returns NULL on failure.
static b3vGeometry* BuildScene( int32_t countX, int32_t countY, int32_t countZ, b3vTriangleProviderFcn* provider,
								void* context )
{
	b3vGeometryDef def = b3vDefaultGeometryDef();
	def.voxelCountX = countX;
	def.voxelCountY = countY;
	def.voxelCountZ = countZ;
	// One block for every slot, so that no region is dropped.
	def.blockCapacity = ( countX / 7 ) * ( countY / 7 ) * ( countZ / 7 );
	def.triangleProvider = provider;
	def.triangleProviderContext = context;

	b3vGeometry* geometry = b3vGeometry_Create( &def );
	if ( geometry == NULL )
	{
		return NULL;
	}

	for ( int32_t i = 0; i < 10000; ++i )
	{
		b3vGeometry_Step( geometry, def.anchor );
		if ( b3vGeometry_IsBuildComplete( geometry ) )
		{
			return geometry;
		}
	}

	b3vGeometry_Destroy( geometry );
	return NULL;
}

static int32_t CellOf( const b3vTurbulenceBufferView* view, int32_t x, int32_t y, int32_t z )
{
	return x + view->cellCountX * ( y + view->cellCountY * z );
}

// Center of a cell given by grid indices.
static b3Vec3 CenterOf( const b3vTurbulenceBufferView* view, int32_t x, int32_t y, int32_t z )
{
	float h = view->cellSize;
	return Vec( ( (float)( view->originCellX + x ) + 0.5f ) * h, ( (float)( view->originCellY + y ) + 0.5f ) * h,
				( (float)( view->originCellZ + z ) + 0.5f ) * h );
}

static bool IsSolid( const b3vTurbulenceBufferView* view, int32_t x, int32_t y, int32_t z )
{
	if ( x < 0 || y < 0 || z < 0 || x >= view->cellCountX || y >= view->cellCountY || z >= view->cellCountZ )
	{
		return false;
	}
	return ( view->cellFlags[CellOf( view, x, y, z )] & B3V_CELL_SOLID ) != 0u;
}

typedef struct FaceSet
{
	const float* values;
	int32_t dims[3];
	int32_t count;
} FaceSet;

static FaceSet Faces( const b3vTurbulenceBufferView* view, int32_t axis )
{
	FaceSet set;
	set.values = axis == 0 ? view->faceX : ( axis == 1 ? view->faceY : view->faceZ );
	set.dims[0] = view->cellCountX + ( axis == 0 ? 1 : 0 );
	set.dims[1] = view->cellCountY + ( axis == 1 ? 1 : 0 );
	set.dims[2] = view->cellCountZ + ( axis == 2 ? 1 : 0 );
	set.count = set.dims[0] * set.dims[1] * set.dims[2];
	return set;
}

static float FaceValue( const b3vTurbulenceBufferView* view, int32_t axis, int32_t x, int32_t y, int32_t z )
{
	FaceSet set = Faces( view, axis );
	return set.values[x + set.dims[0] * ( y + set.dims[1] * z )];
}

static bool IsEnclosed( const b3vTurbulenceBufferView* view, int32_t x, int32_t y, int32_t z )
{
	return IsSolid( view, x - 1, y, z ) && IsSolid( view, x + 1, y, z ) && IsSolid( view, x, y - 1, z ) &&
		   IsSolid( view, x, y + 1, z ) && IsSolid( view, x, y, z - 1 ) && IsSolid( view, x, y, z + 1 );
}

// RMS divergence of the stored faces over solvable cells, in the evaluation order of the solver.
static float DivergenceRms( const b3vTurbulenceBufferView* view )
{
	double sum = 0.0;
	int32_t count = 0;
	for ( int32_t z = 0; z < view->cellCountZ; ++z )
	{
		for ( int32_t y = 0; y < view->cellCountY; ++y )
		{
			for ( int32_t x = 0; x < view->cellCountX; ++x )
			{
				if ( IsSolid( view, x, y, z ) || IsEnclosed( view, x, y, z ) )
				{
					continue;
				}
				float dx = FaceValue( view, 0, x + 1, y, z ) - FaceValue( view, 0, x, y, z );
				float dy = FaceValue( view, 1, x, y + 1, z ) - FaceValue( view, 1, x, y, z );
				float dz = FaceValue( view, 2, x, y, z + 1 ) - FaceValue( view, 2, x, y, z );
				float d = ( dx + dy + dz ) / view->cellSize;
				sum += (double)d * (double)d;
				count += 1;
			}
		}
	}
	return count > 0 ? (float)sqrt( sum / (double)count ) : 0.0f;
}

// No public setter exists for the faces, so the projection tests write through the buffer view.
static void RandomizeFaces( b3vTurbulence* turbulence, uint64_t seed )
{
	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	b3vRandom random = b3vMakeRandom( seed, 1u );
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		FaceSet set = Faces( &view, axis );
		float* values = (float*)set.values;
		for ( int32_t i = 0; i < set.count; ++i )
		{
			values[i] = b3vRandomRange( &random, -1.0f, 1.0f );
		}
	}
}

// Faces touching a solid cell carry the mean normal velocity of their solid cells.
static int CheckSolidFaces( const b3vTurbulenceBufferView* view )
{
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		FaceSet set = Faces( view, axis );
		for ( int32_t i = 0; i < set.count; ++i )
		{
			int32_t hi[3] = { i % set.dims[0], ( i / set.dims[0] ) % set.dims[1], i / ( set.dims[0] * set.dims[1] ) };
			int32_t lo[3] = { hi[0], hi[1], hi[2] };
			lo[axis] -= 1;

			bool loSolid = IsSolid( view, lo[0], lo[1], lo[2] );
			bool hiSolid = IsSolid( view, hi[0], hi[1], hi[2] );
			if ( loSolid == false && hiSolid == false )
			{
				continue;
			}

			float sum = 0.0f;
			float count = 0.0f;
			if ( loSolid )
			{
				b3Vec3 v = view->solidVelocity[CellOf( view, lo[0], lo[1], lo[2] )];
				sum += axis == 0 ? v.x : ( axis == 1 ? v.y : v.z );
				count += 1.0f;
			}
			if ( hiSolid )
			{
				b3Vec3 v = view->solidVelocity[CellOf( view, hi[0], hi[1], hi[2] )];
				sum += axis == 0 ? v.x : ( axis == 1 ? v.y : v.z );
				count += 1.0f;
			}
			VENSURE_SMALL( set.values[i] - sum / count, 1.0e-6f );
		}
	}
	return 0;
}

static bool AllFinite( const float* values, int32_t count )
{
	for ( int32_t i = 0; i < count; ++i )
	{
		if ( isfinite( values[i] ) == 0 )
		{
			return false;
		}
	}
	return true;
}

static int EmitterLayoutTest( void )
{
	VENSURE( sizeof( b3vWindEmitter ) == 80 );
	VENSURE( offsetof( b3vWindEmitter, position ) == 0 );
	VENSURE( offsetof( b3vWindEmitter, radius ) == 12 );
	VENSURE( offsetof( b3vWindEmitter, rotation ) == 16 );
	VENSURE( offsetof( b3vWindEmitter, halfExtents ) == 32 );
	VENSURE( offsetof( b3vWindEmitter, axialSpeed ) == 44 );
	VENSURE( offsetof( b3vWindEmitter, radialSpeed ) == 48 );
	VENSURE( offsetof( b3vWindEmitter, swirlSpeed ) == 52 );
	VENSURE( offsetof( b3vWindEmitter, turbulence ) == 56 );
	VENSURE( offsetof( b3vWindEmitter, turbulenceFrequency ) == 60 );
	VENSURE( offsetof( b3vWindEmitter, innerFraction ) == 64 );
	VENSURE( offsetof( b3vWindEmitter, falloffExponent ) == 68 );
	VENSURE( offsetof( b3vWindEmitter, intensity ) == 72 );
	VENSURE( offsetof( b3vWindEmitter, packedBits ) == 76 );

	uint32_t flagSets[4] = { B3V_EMITTER_ACTIVE, B3V_EMITTER_ACTIVE | B3V_EMITTER_CALM_ZONE,
							 B3V_EMITTER_ANALYTIC_ONLY | B3V_EMITTER_IGNORE_OCCLUSION, 0xFFu };

	for ( int32_t shape = 0; shape < b3v_windShapeCount; ++shape )
	{
		for ( int32_t falloff = 0; falloff < b3v_falloffCurveCount; ++falloff )
		{
			for ( int32_t i = 0; i < 4; ++i )
			{
				b3vWindEmitter emitter;
				memset( &emitter, 0, sizeof( emitter ) );
				emitter.packedBits = b3vPackEmitterBits( (b3vWindShape)shape, (b3vFalloffCurve)falloff, flagSets[i] );
				VENSURE( b3vEmitterShape( &emitter ) == (b3vWindShape)shape );
				VENSURE( b3vEmitterFalloff( &emitter ) == (b3vFalloffCurve)falloff );
				VENSURE( b3vEmitterFlags( &emitter ) == flagSets[i] );
				VENSURE( ( emitter.packedBits >> 24 ) == 0u );
			}
		}
	}

	b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
	def.flags = 0u;
	b3vWindEmitter made = b3vMakeWindEmitter( b3Pos_zero, &def );
	VENSURE( b3vEmitterFlags( &made ) == B3V_EMITTER_ACTIVE );

	return 0;
}

static b3vWindEmitter MakeShape( b3vWindShape shape, b3vFalloffCurve falloff, b3Quat rotation )
{
	b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
	def.shape = shape;
	def.falloff = falloff;
	def.rotation = rotation;
	def.radialSpeed = 0.0f;
	def.turbulence = 0.0f;
	return b3vMakeWindEmitter( b3Pos_zero, &def );
}

static int EmitterShapesTest( void )
{
	// Sphere: radius 4, inner 0.25, linear falloff. Half radius gives s = 1/3.
	b3vWindEmitter sphere = MakeShape( b3v_windSphere, b3v_falloffLinear, b3Quat_identity );
	sphere.radialSpeed = 5.0f;
	b3Vec3 v = b3vEvaluateWindEmitter( &sphere, Vec( 2.0f, 0.0f, 0.0f ), 0.0f, 1.0f, 1u );
	VENSURE_SMALL( v.x - 5.0f * ( 2.0f / 3.0f ), 1.0e-5f );
	VENSURE_SMALL( v.y, 1.0e-6f );
	VENSURE_SMALL( v.z, 1.0e-6f );
	v = b3vEvaluateWindEmitter( &sphere, Vec( 0.0f, 0.0f, -2.0f ), 0.0f, 1.0f, 1u );
	VENSURE( v.z < 0.0f );
	VENSURE( b3vWindEmitterWeight( &sphere, Vec( 4.1f, 0.0f, 0.0f ), 1.0f ) == 0.0f );
	VENSURE( b3vWindEmitterWeight( &sphere, Vec( 4.1f, 0.0f, 0.0f ), 1.15f ) > 0.0f );
	VENSURE( b3Length( b3vEvaluateWindEmitter( &sphere, Vec( 4.1f, 0.0f, 0.0f ), 0.0f, 1.0f, 1u ) ) == 0.0f );

	// Box: axial speed along the rotated +Y axis, which points along +X here.
	b3Quat quarter = b3vQuatFromTo( b3Vec3_axisY, b3Vec3_axisX );
	b3vWindEmitter box = MakeShape( b3v_windBox, b3v_falloffConstant, quarter );
	box.axialSpeed = 3.0f;
	v = b3vEvaluateWindEmitter( &box, Vec( 0.5f, 0.5f, 0.5f ), 0.0f, 1.0f, 1u );
	VENSURE_SMALL( v.x - 3.0f, 1.0e-5f );
	VENSURE_SMALL( v.y, 1.0e-5f );
	VENSURE_SMALL( v.z, 1.0e-5f );
	VENSURE( b3vWindEmitterWeight( &box, Vec( 2.5f, 0.0f, 0.0f ), 1.0f ) == 0.0f );

	// Cylinder: swirl is orthogonal to the axis and to the radius, counter-clockwise about +Y.
	b3vWindEmitter cylinder = MakeShape( b3v_windCylinder, b3v_falloffConstant, b3Quat_identity );
	cylinder.swirlSpeed = 4.0f;
	b3Vec3 p = Vec( 2.0f, 0.5f, 0.0f );
	v = b3vEvaluateWindEmitter( &cylinder, p, 0.0f, 1.0f, 1u );
	VENSURE_SMALL( v.y, 1.0e-5f );
	VENSURE_SMALL( v.x, 1.0e-5f );
	VENSURE_SMALL( v.z + 4.0f, 1.0e-5f );
	VENSURE( b3vWindEmitterWeight( &cylinder, Vec( 0.0f, 2.5f, 0.0f ), 1.0f ) == 0.0f );
	VENSURE( b3vWindEmitterWeight( &cylinder, Vec( 4.5f, 0.0f, 0.0f ), 1.0f ) == 0.0f );

	// Cone: apex at the position, opening along +Y.
	b3vWindEmitter cone = MakeShape( b3v_windCone, b3v_falloffConstant, b3Quat_identity );
	cone.axialSpeed = 2.0f;
	VENSURE( b3vWindEmitterWeight( &cone, Vec( 0.0f, -0.1f, 0.0f ), 1.0f ) == 0.0f );
	VENSURE( b3vWindEmitterWeight( &cone, Vec( 0.0f, 2.5f, 0.0f ), 1.0f ) == 0.0f );
	VENSURE( b3vWindEmitterWeight( &cone, Vec( 3.0f, 0.5f, 0.0f ), 1.0f ) == 0.0f );
	VENSURE( b3vWindEmitterWeight( &cone, Vec( 0.0f, 1.0f, 0.0f ), 1.0f ) == 1.0f );
	b3AABB bounds = b3vWindEmitterBounds( &cone, 1.0f );
	VENSURE( bounds.upperBound.y >= 2.0f && bounds.lowerBound.y <= 0.0f && bounds.upperBound.x >= 4.0f );

	// Falloff curves at n = 0, inner, the middle of the falloff range and 1.
	float expected[4][4] = {
		{ 1.0f, 1.0f, 1.0f, 1.0f },
		{ 1.0f, 1.0f, 0.5f, 0.0f },
		{ 1.0f, 1.0f, 0.5f, 0.0f },
		{ 1.0f, 1.0f, 0.25f, 0.0f },
	};
	float distances[4] = { 0.0f, 0.25f, 0.625f, 1.0f };
	for ( int32_t curve = 0; curve < b3v_falloffCurveCount; ++curve )
	{
		b3vWindEmitter unit = MakeShape( b3v_windSphere, (b3vFalloffCurve)curve, b3Quat_identity );
		unit.radius = 1.0f;
		for ( int32_t i = 0; i < 4; ++i )
		{
			float weight = b3vWindEmitterWeight( &unit, Vec( distances[i], 0.0f, 0.0f ), 1.0f );
			VENSURE_SMALL( weight - expected[curve][i], 1.0e-6f );
		}
	}

	return 0;
}

static int EmitterHashTest( void )
{
	b3vTurbulenceDef def = b3vDefaultTurbulenceDef();
	def.enableSimulation = false;
	def.globalWind = Vec( 1.0f, 0.5f, -0.25f );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	b3vRandom random = b3vMakeRandom( 12345u, 3u );
	for ( int32_t i = 0; i < 200; ++i )
	{
		b3vWindEmitterDef emitter = b3vDefaultWindEmitterDef();
		emitter.position = Position( b3vRandomRange( &random, -40.0f, 40.0f ), b3vRandomRange( &random, -40.0f, 40.0f ),
									 b3vRandomRange( &random, -40.0f, 40.0f ) );
		b3Quat q = { { b3vRandomRange( &random, -1.0f, 1.0f ), b3vRandomRange( &random, -1.0f, 1.0f ),
					   b3vRandomRange( &random, -1.0f, 1.0f ) },
					 b3vRandomRange( &random, 0.1f, 1.0f ) };
		emitter.rotation = b3NormalizeQuat( q );
		emitter.shape = (b3vWindShape)( b3vRandomU32( &random ) % (uint32_t)b3v_windShapeCount );
		emitter.falloff = (b3vFalloffCurve)( b3vRandomU32( &random ) % (uint32_t)b3v_falloffCurveCount );
		emitter.radius = i % 25 == 0 ? 45.0f : b3vRandomRange( &random, 1.0f, 9.0f );
		float size = i % 25 == 0 ? 45.0f : b3vRandomRange( &random, 1.0f, 9.0f );
		emitter.halfExtents = Vec( size, size, size );
		emitter.axialSpeed = b3vRandomRange( &random, -3.0f, 3.0f );
		emitter.swirlSpeed = b3vRandomRange( &random, -3.0f, 3.0f );
		emitter.turbulence = b3vRandomRange( &random, 0.0f, 0.5f );
		if ( i % 41 == 7 )
		{
			emitter.flags |= B3V_EMITTER_CALM_ZONE;
			emitter.intensity = 0.5f;
		}
		VENSURE( b3vTurbulence_IsEmitterValid( turbulence, b3vTurbulence_CreateEmitter( turbulence, &emitter ) ) );
	}

	b3vTurbulence_Step( turbulence, b3Pos_zero, STEP );
	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	VENSURE( view.emitterOverflowCount > 0 );
	VENSURE( view.emitterOverflowCount < 200 );

	int32_t covered = 0;
	for ( int32_t n = 0; n < 1000; ++n )
	{
		b3Vec3 p = Vec( b3vRandomRange( &random, -50.0f, 50.0f ), b3vRandomRange( &random, -50.0f, 50.0f ),
						b3vRandomRange( &random, -50.0f, 50.0f ) );
		float calm = 1.0f;
		b3Vec3 sum = b3Vec3_zero;
		for ( int32_t slot = 0; slot < view.emitterSlotCount; ++slot )
		{
			const b3vWindEmitter* emitter = view.emitters + slot;
			uint32_t flags = b3vEmitterFlags( emitter );
			if ( ( flags & B3V_EMITTER_ACTIVE ) == 0u )
			{
				continue;
			}
			if ( ( flags & B3V_EMITTER_CALM_ZONE ) != 0u )
			{
				float weight = b3vWindEmitterWeight( emitter, p, view.fallbackRangeScale );
				calm *= 1.0f - b3vSaturate( weight * emitter->intensity );
				continue;
			}
			uint32_t seed = def.noiseSeed ^ b3vHashU32( (uint32_t)slot );
			b3Vec3 v = b3vEvaluateWindEmitter( emitter, p, view.time, view.fallbackRangeScale, seed );
			sum = b3Add( sum, v );
		}
		covered += b3LengthSquared( sum ) > 0.0f ? 1 : 0;
		b3Vec3 expected = b3MulAdd( sum, calm * view.fallbackAttenuation, view.globalWind );
		b3Vec3 actual = b3vTurbulence_SampleFallbackWind( turbulence, p );
		VENSURE_SMALL( actual.x - expected.x, 1.0e-5f );
		VENSURE_SMALL( actual.y - expected.y, 1.0e-5f );
		VENSURE_SMALL( actual.z - expected.z, 1.0e-5f );
	}
	VENSURE( covered > 500 );

	b3vTurbulence_Destroy( turbulence );
	return 0;
}

static int EmitterLifetimeTest( void )
{
	b3vTurbulenceDef def = b3vDefaultTurbulenceDef();
	def.enableSimulation = false;
	def.emitterCapacity = 2;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	b3vWindEmitterDef timed = b3vDefaultWindEmitterDef();
	timed.lifetime = 0.5f;
	b3vWindEmitterDef permanent = b3vDefaultWindEmitterDef();

	b3vWindEmitterId first = b3vTurbulence_CreateEmitter( turbulence, &timed );
	b3vWindEmitterId second = b3vTurbulence_CreateEmitter( turbulence, &permanent );
	b3vWindEmitterId full = b3vTurbulence_CreateEmitter( turbulence, &permanent );
	VENSURE( first.index1 == 1 && second.index1 == 2 );
	VENSURE( full.index1 == 0 );
	VENSURE( b3vTurbulence_GetStats( turbulence ).activeEmitters == 2 );

	Run( turbulence, b3Pos_zero, 29 );
	VENSURE( b3vTurbulence_IsEmitterValid( turbulence, first ) );
	Run( turbulence, b3Pos_zero, 2 );
	VENSURE( b3vTurbulence_IsEmitterValid( turbulence, first ) == false );
	VENSURE( b3vTurbulence_IsEmitterValid( turbulence, second ) );
	VENSURE( b3vTurbulence_GetStats( turbulence ).activeEmitters == 1 );

	b3vWindEmitterId reused = b3vTurbulence_CreateEmitter( turbulence, &permanent );
	VENSURE( reused.index1 == first.index1 );
	VENSURE( reused.generation == (uint16_t)( first.generation + 1u ) );

	// Calls through the stale handle must leave the new emitter alone.
	b3vTurbulence_SetEmitterIntensity( turbulence, first, 7.0f );
	b3vTurbulence_DestroyEmitter( turbulence, first );
	VENSURE( b3vTurbulence_IsEmitterValid( turbulence, reused ) );
	VENSURE( b3vTurbulence_GetEmitter( turbulence, reused ).intensity == 1.0f );
	VENSURE( b3vTurbulence_GetEmitter( turbulence, first ).packedBits == 0u );
	VENSURE( b3vTurbulence_IsEmitterValid( turbulence, b3v_nullEmitterId ) == false );

	// A moved emitter is found at its new place after the next step.
	b3vTurbulence_SetEmitterTransform( turbulence, reused, Position( 100.0f, 0.0f, 0.0f ), b3Quat_identity );
	b3vTurbulence_DestroyEmitter( turbulence, second );
	Run( turbulence, b3Pos_zero, 1 );
	VENSURE( b3Length( b3vTurbulence_SampleWind( turbulence, Vec( 102.0f, 0.0f, 0.0f ) ) ) > 0.0f );
	VENSURE( b3Length( b3vTurbulence_SampleWind( turbulence, Vec( 2.0f, 0.0f, 0.0f ) ) ) == 0.0f );

	b3vTurbulence_Destroy( turbulence );
	return 0;
}

static int UniformWindTest( void )
{
	b3vTurbulenceDef def = b3vDefaultTurbulenceDef();
	def.globalWind = Vec( 5.0f, 0.0f, 0.0f );
	// The default attenuation applies outside the grid only. The domain faces carry the full global wind.
	VENSURE( def.fallbackAttenuation == 0.85f );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	Run( turbulence, b3Pos_zero, 120 );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	const int32_t margin = 8;
	float worst = 0.0f;
	for ( int32_t z = margin; z < view.cellCountZ - margin; ++z )
	{
		for ( int32_t y = margin; y < view.cellCountY - margin; ++y )
		{
			for ( int32_t x = margin; x < view.cellCountX - margin; ++x )
			{
				float error = b3Length( b3Sub( view.velocity[CellOf( &view, x, y, z )], view.globalWind ) );
				worst = b3vMaxFloat( worst, error );
			}
		}
	}

	b3vTurbulenceStats stats = b3vTurbulence_GetStats( turbulence );
	printf( "    uniform wind: worst interior error %g, residual %g\n", worst, stats.divergenceResidual );
	VENSURE( worst < 0.2f );
	VENSURE( stats.divergenceResidual < 0.05f );
	VENSURE( stats.cellCount == 64 * 32 * 64 );
	VENSURE( stats.solidCells == 0 );

	b3Vec3 outside = b3vTurbulence_SampleWind( turbulence, Vec( 100.0f, 0.5f, 0.5f ) );
	VENSURE_SMALL( outside.x - 0.85f * def.globalWind.x, 1.0e-6f );
	VENSURE( outside.y == 0.0f && outside.z == 0.0f );

	b3vTurbulence_Destroy( turbulence );
	return 0;
}

// A gridded atmosphere drives the grid to a field that varies in space: a shear u = (0.25 z, 0, 0), which has no
// divergence. The fallback outside the grid follows the field too.
static int AtmosphereGridTest( void )
{
	enum
	{
		count = 9
	};
	b3Vec3 field[count * count * count];
	for ( int32_t z = 0; z < count; ++z )
	{
		for ( int32_t y = 0; y < count; ++y )
		{
			for ( int32_t x = 0; x < count; ++x )
			{
				float pz = -16.0f + 4.0f * (float)z;
				field[x + count * ( y + count * z )] = Vec( 0.25f * pz, 0.0f, 0.0f );
			}
		}
	}
	b3vAtmosphereGrid grid = { field, count, count, count, Vec( -16.0f, -16.0f, -16.0f ), 4.0f };

	b3vTurbulenceDef def = SmallDef( 32, 16, 32 );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	// Invalid grids are refused and leave no field behind.
	b3vAtmosphereGrid bad = grid;
	bad.cellSize = 0.0f;
	VENSURE( b3vTurbulence_SetAtmosphereGrid( turbulence, &bad ) == false );
	bad = grid;
	bad.velocity = NULL;
	VENSURE( b3vTurbulence_SetAtmosphereGrid( turbulence, &bad ) == false );
	VENSURE( b3Length( b3vTurbulence_SampleAtmosphere( turbulence, Vec( 0.0f, 0.0f, 8.0f ) ) ) == 0.0f );

	VENSURE( b3vTurbulence_SetAtmosphereGrid( turbulence, &grid ) );
	b3Vec3 atCenter = b3vTurbulence_SampleAtmosphere( turbulence, Vec( 0.0f, 0.0f, 8.0f ) );
	VENSURE_SMALL( atCenter.x - 2.0f, 1.0e-6f );
	b3Vec3 between = b3vTurbulence_SampleAtmosphere( turbulence, Vec( 1.0f, 3.0f, 2.0f ) );
	VENSURE_SMALL( between.x - 0.5f, 1.0e-5f );
	// Clamped at the edges of the field.
	b3Vec3 past = b3vTurbulence_SampleAtmosphere( turbulence, Vec( 0.0f, 0.0f, 100.0f ) );
	VENSURE_SMALL( past.x - 4.0f, 1.0e-6f );

	Run( turbulence, b3Pos_zero, 240 );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	const int32_t margin = 6;
	float worst = 0.0f;
	for ( int32_t z = margin; z < view.cellCountZ - margin; ++z )
	{
		for ( int32_t y = margin; y < view.cellCountY - margin; ++y )
		{
			for ( int32_t x = margin; x < view.cellCountX - margin; ++x )
			{
				float pz = ( (float)( view.originCellZ + z ) + 0.5f ) * view.cellSize;
				b3Vec3 expected = Vec( 0.25f * pz, 0.0f, 0.0f );
				worst = b3vMaxFloat( worst, b3Length( b3Sub( view.velocity[CellOf( &view, x, y, z )], expected ) ) );
			}
		}
	}
	printf( "    atmosphere grid: worst interior error %g\n", worst );
	VENSURE( worst < 0.25f );

	// Outside the grid the fallback is the attenuated field, here at z = 12 where the field is 3 m/s.
	b3Vec3 outside = b3vTurbulence_SampleWind( turbulence, Vec( 100.0f, 0.5f, 12.0f ) );
	VENSURE_SMALL( outside.x - def.fallbackAttenuation * 3.0f, 1.0e-5f );

	// Clearing the field returns to the uniform global wind.
	VENSURE( b3vTurbulence_SetAtmosphereGrid( turbulence, NULL ) );
	b3Vec3 cleared = b3vTurbulence_SampleWind( turbulence, Vec( 100.0f, 0.5f, 12.0f ) );
	VENSURE( b3Length( cleared ) == 0.0f );

	b3vTurbulence_Destroy( turbulence );
	return 0;
}

static b3vTurbulenceDef ProjectionDef( int32_t count, const b3vGeometry* geometry )
{
	b3vTurbulenceDef def = SmallDef( count, count, count );
	def.geometry = geometry;
	def.pressureIterations = 100;
	def.pressureRelaxation = 1.0f;
	return def;
}

// Initializes the grid, writes random faces and runs one zero length step, which keeps the faces
// through advection and forces so that only the boundary conditions and the projection act.
static int ProjectRandomField( b3vTurbulence* turbulence, float* ratio )
{
	b3vTurbulence_Step( turbulence, b3Pos_zero, STEP );
	RandomizeFaces( turbulence, 99u );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	float before = DivergenceRms( &view );
	b3vTurbulence_Step( turbulence, b3Pos_zero, 0.0f );
	view = b3vTurbulence_GetBufferView( turbulence );
	float after = DivergenceRms( &view );

	b3vTurbulenceStats stats = b3vTurbulence_GetStats( turbulence );
	VENSURE( before > 0.0f );
	VENSURE_SMALL( after - stats.divergenceResidual, 1.0e-6f * after );
	*ratio = before / b3vMaxFloat( after, 1.0e-30f );
	printf( "    projection: rms %g -> %g\n", before, after );
	return 0;
}

static int ProjectionTest( void )
{
	b3vTurbulenceDef def = ProjectionDef( 16, NULL );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	float ratio = 0.0f;
	VENSURE( ProjectRandomField( turbulence, &ratio ) == 0 );
	VENSURE( ratio >= 10.0f );
	b3vTurbulence_Destroy( turbulence );

	// A one sided wall facing +X whose band fills exactly the cells starting at x = 0.
	TestWallContext wall = TestMakeWallContext( Vec( 0.75f, 0.0f, 0.0f ), Vec( 1.0f, 0.0f, 0.0f ), 20.0f, 20.0f );
	b3vGeometry* geometry = BuildScene( 56, 56, 56, TestWallProvider, &wall );
	VENSURE( geometry != NULL );

	def = ProjectionDef( 16, geometry );
	turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );
	VENSURE( ProjectRandomField( turbulence, &ratio ) == 0 );
	VENSURE( ratio >= 10.0f );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	VENSURE( b3vTurbulence_GetStats( turbulence ).solidCells == 16 * 16 );
	VENSURE( IsSolid( &view, -view.originCellX, 3, 5 ) );
	VENSURE( CheckSolidFaces( &view ) == 0 );
	VENSURE( FaceValue( &view, 0, -view.originCellX, 3, 5 ) == 0.0f );

	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int EnclosedCellTest( void )
{
	b3AABB shell = { { -0.25f, -0.25f, -0.25f }, { 1.25f, 1.25f, 1.25f } };
	TestBoxContext box = TestMakeBoxContext( shell );
	b3vGeometry* geometry = BuildScene( 56, 56, 56, TestBoxProvider, &box );
	VENSURE( geometry != NULL );

	b3vTurbulenceDef def = ProjectionDef( 8, geometry );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	float ratio = 0.0f;
	VENSURE( ProjectRandomField( turbulence, &ratio ) == 0 );
	VENSURE( ratio >= 10.0f );
	Run( turbulence, b3Pos_zero, 9 );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	int32_t x = -view.originCellX;
	int32_t y = -view.originCellY;
	int32_t z = -view.originCellZ;
	int32_t cell = CellOf( &view, x, y, z );

	VENSURE( IsSolid( &view, x, y, z ) == false );
	VENSURE( IsEnclosed( &view, x, y, z ) );
	VENSURE( view.pressure[cell] == 0.0f );
	VENSURE( b3Length( view.velocity[cell] ) == 0.0f );
	VENSURE( FaceValue( &view, 0, x, y, z ) == 0.0f && FaceValue( &view, 0, x + 1, y, z ) == 0.0f );
	VENSURE( FaceValue( &view, 1, x, y, z ) == 0.0f && FaceValue( &view, 1, x, y + 1, z ) == 0.0f );
	VENSURE( FaceValue( &view, 2, x, y, z ) == 0.0f && FaceValue( &view, 2, x, y, z + 1 ) == 0.0f );
	VENSURE( CheckSolidFaces( &view ) == 0 );

	int32_t cellCount = view.cellCountX * view.cellCountY * view.cellCountZ;
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		FaceSet set = Faces( &view, axis );
		VENSURE( AllFinite( set.values, set.count ) );
	}
	VENSURE( AllFinite( &view.velocity[0].x, 3 * cellCount ) );
	VENSURE( AllFinite( &view.solidVelocity[0].x, 3 * cellCount ) );
	VENSURE( AllFinite( view.pressure, cellCount ) );
	VENSURE( AllFinite( view.injectionWeight, cellCount ) );

	// The reference sum skips the enclosed cell, so equality shows that the solver skips it too.
	float residual = b3vTurbulence_GetStats( turbulence ).divergenceResidual;
	VENSURE_SMALL( DivergenceRms( &view ) - residual, 1.0e-6f * residual );

	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int MovingColliderScene( b3vTaskSystem tasks, uint32_t* checksum )
{
	b3vGeometry* geometry = BuildScene( 56, 56, 56, NULL, NULL );
	VENSURE( geometry != NULL );

	b3vDynamicCollider collider = b3vMakeBoxCollider( Vec( 0.5f, 0.5f, 0.5f ), b3Quat_identity, Vec( 2.2f, 1.4f, 1.8f ) );
	collider.flags = B3V_COLLIDER_OCCLUDES_WIND;
	collider.linearVelocity = Vec( 3.0f, 0.0f, 0.0f );
	collider.angularVelocity = Vec( 0.0f, 2.0f, 0.0f );
	b3vGeometry_SetColliders( geometry, &collider, 1 );

	b3vTurbulenceDef def = SmallDef( 16, 12, 16 );
	def.geometry = geometry;
	def.globalWind = Vec( 2.0f, 0.0f, 1.0f );
	def.taskSystem = tasks;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	Run( turbulence, b3Pos_zero, 3 );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	int32_t cellCount = view.cellCountX * view.cellCountY * view.cellCountZ;
	int32_t covered = 0;
	for ( int32_t z = 0; z < view.cellCountZ; ++z )
	{
		for ( int32_t y = 0; y < view.cellCountY; ++y )
		{
			for ( int32_t x = 0; x < view.cellCountX; ++x )
			{
				b3Vec3 center = CenterOf( &view, x, y, z );
				b3Vec3 normal;
				if ( b3vColliderSignedDistance( &collider, center, &normal ) > 0.0f )
				{
					continue;
				}
				covered += 1;
				int32_t cell = CellOf( &view, x, y, z );
				b3Vec3 expected = b3vColliderPointVelocity( &collider, center );
				VENSURE( ( view.cellFlags[cell] & B3V_CELL_COLLIDER ) != 0u );
				VENSURE( IsSolid( &view, x, y, z ) );
				VENSURE_SMALL( view.solidVelocity[cell].x - expected.x, 1.0e-6f );
				VENSURE_SMALL( view.solidVelocity[cell].y - expected.y, 1.0e-6f );
				VENSURE_SMALL( view.solidVelocity[cell].z - expected.z, 1.0e-6f );
				VENSURE( memcmp( view.velocity + cell, view.solidVelocity + cell, sizeof( b3Vec3 ) ) == 0 );
			}
		}
	}
	VENSURE( covered > 20 );
	VENSURE( CheckSolidFaces( &view ) == 0 );
	*checksum = b3vChecksum( view.solidVelocity, cellCount * (int32_t)sizeof( b3Vec3 ) );

	b3vGeometry_SetColliders( geometry, NULL, 0 );
	Run( turbulence, b3Pos_zero, 1 );
	view = b3vTurbulence_GetBufferView( turbulence );
	for ( int32_t cell = 0; cell < cellCount; ++cell )
	{
		VENSURE( view.cellFlags[cell] == 0u || ( view.cellFlags[cell] & B3V_CELL_SOLID ) == 0u );
		VENSURE( b3Length( view.solidVelocity[cell] ) == 0.0f );
	}

	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int SolidVelocityTest( void )
{
	uint32_t serial = 0u;
	uint32_t shuffled = 1u;
	VENSURE( MovingColliderScene( TestSerialTasks(), &serial ) == 0 );
	VENSURE( MovingColliderScene( TestShuffledTasks( 7 ), &shuffled ) == 0 );
	VENSURE( serial == shuffled );
	return 0;
}

// More candidates at one point than the fixed query buffer holds, with the only wind collider last.
static int ColliderOverflowTest( void )
{
	b3vGeometry* geometry = BuildScene( 56, 56, 56, NULL, NULL );
	VENSURE( geometry != NULL );

	b3vDynamicCollider colliders[71];
	for ( int32_t i = 0; i < 70; ++i )
	{
		colliders[i] = b3vMakeBoxCollider( Vec( 0.5f, 0.5f, 0.5f ), b3Quat_identity, Vec( 1.2f, 1.2f, 1.2f ) );
		colliders[i].flags = B3V_COLLIDER_PUSHES_PARTICLES;
		colliders[i].linearVelocity = Vec( -9.0f, 0.0f, 0.0f );
	}
	colliders[70] = b3vMakeBoxCollider( Vec( 0.5f, 0.5f, 0.5f ), b3Quat_identity, Vec( 1.2f, 1.2f, 1.2f ) );
	colliders[70].flags = B3V_COLLIDER_OCCLUDES_WIND;
	colliders[70].linearVelocity = Vec( 3.0f, 0.0f, 0.0f );
	colliders[70].angularVelocity = Vec( 0.0f, 2.0f, 0.0f );
	b3vGeometry_SetColliders( geometry, colliders, 71 );

	b3Vec3 probe = { 1.5f, 0.5f, 0.5f };
	int32_t candidates[64];
	VENSURE( b3vGeometry_QueryCollidersAtPoint( geometry, probe, candidates, 64 ) == 71 );
	VENSURE( candidates[63] == 63 );

	b3vTurbulenceDef def = SmallDef( 16, 12, 16 );
	def.geometry = geometry;
	def.globalWind = Vec( 2.0f, 0.0f, 1.0f );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	Run( turbulence, b3Pos_zero, 3 );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	int32_t x = 1 - view.originCellX;
	int32_t y = -view.originCellY;
	int32_t z = -view.originCellZ;
	int32_t cell = CellOf( &view, x, y, z );
	b3Vec3 expected = b3vColliderPointVelocity( colliders + 70, probe );
	VENSURE( IsSolid( &view, x, y, z ) );
	VENSURE( ( view.cellFlags[cell] & B3V_CELL_COLLIDER ) != 0u );
	VENSURE_SMALL( view.solidVelocity[cell].x - expected.x, 1.0e-6f );
	VENSURE_SMALL( view.solidVelocity[cell].y - expected.y, 1.0e-6f );
	VENSURE_SMALL( view.solidVelocity[cell].z - expected.z, 1.0e-6f );
	VENSURE( memcmp( view.velocity + cell, view.solidVelocity + cell, sizeof( b3Vec3 ) ) == 0 );
	VENSURE( b3vTurbulence_GetStats( turbulence ).solidCells == 27 );
	VENSURE( CheckSolidFaces( &view ) == 0 );

	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static TestWallContext ShelterWall( void )
{
	return TestMakeWallContext( Vec( 0.25f, 0.0f, 0.0f ), Vec( -1.0f, 0.0f, 0.0f ), 6.0f, 8.0f );
}

static b3vTurbulenceDef ShelterDef( const b3vGeometry* geometry )
{
	b3vTurbulenceDef def = SmallDef( 32, 16, 32 );
	def.geometry = geometry;
	def.globalWind = Vec( 5.0f, 0.0f, 0.0f );
	return def;
}

// Mean speed of the fluid cells in a half-open range of absolute cell coordinates.
static float MeanSpeed( const b3vTurbulenceBufferView* view, const int32_t lower[3], const int32_t upper[3] )
{
	float sum = 0.0f;
	int32_t count = 0;
	for ( int32_t z = lower[2]; z < upper[2]; ++z )
	{
		for ( int32_t y = lower[1]; y < upper[1]; ++y )
		{
			for ( int32_t x = lower[0]; x < upper[0]; ++x )
			{
				int32_t gx = x - view->originCellX;
				int32_t gy = y - view->originCellY;
				int32_t gz = z - view->originCellZ;
				if ( IsSolid( view, gx, gy, gz ) )
				{
					continue;
				}
				sum += b3Length( view->velocity[CellOf( view, gx, gy, gz )] );
				count += 1;
			}
		}
	}
	return count > 0 ? sum / (float)count : 0.0f;
}

static int WallShelterTest( void )
{
	TestWallContext wall = ShelterWall();
	b3vGeometry* geometry = BuildScene( 84, 42, 84, TestWallProvider, &wall );
	VENSURE( geometry != NULL );
	b3vTurbulenceDef def = ShelterDef( geometry );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	Run( turbulence, b3Pos_zero, 180 );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	int32_t cellCount = view.cellCountX * view.cellCountY * view.cellCountZ;
	int32_t solidCells = 0;
	for ( int32_t cell = 0; cell < cellCount; ++cell )
	{
		if ( ( view.cellFlags[cell] & B3V_CELL_SOLID ) != 0u )
		{
			solidCells += 1;
			VENSURE( b3Length( view.velocity[cell] ) == 0.0f );
		}
	}
	VENSURE( solidCells >= 16 * 12 );

	int32_t leeLower[3] = { 1, -6, -5 };
	int32_t leeUpper[3] = { 5, 6, 5 };
	int32_t openLower[3] = { -4, -6, 10 };
	int32_t openUpper[3] = { 5, 6, 14 };
	float lee = MeanSpeed( &view, leeLower, leeUpper );
	float open = MeanSpeed( &view, openLower, openUpper );
	printf( "    wall shelter: leeward %g, open %g, solid cells %d\n", lee, open, solidCells );
	VENSURE( open > 3.0f );
	VENSURE( lee < 0.5f * open );

	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int CountSolidLayer( const b3vGeometry* geometry, int32_t axis, int32_t layer, int32_t* total )
{
	b3vTurbulenceDef def = SmallDef( 16, 16, 16 );
	def.geometry = geometry;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	if ( turbulence == NULL )
	{
		return -1;
	}
	Run( turbulence, b3Pos_zero, 1 );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	const int32_t origin[3] = { view.originCellX, view.originCellY, view.originCellZ };
	int32_t inLayer = 0;
	*total = 0;
	for ( int32_t c = 0; c < 16 * 16 * 16; ++c )
	{
		const int32_t index[3] = { c % 16, ( c / 16 ) % 16, c / 256 };
		if ( ( view.cellFlags[c] & B3V_CELL_SOLID ) != 0u )
		{
			*total += 1;
			inLayer += origin[axis] + index[axis] == layer ? 1 : 0;
		}
	}
	b3vTurbulence_Destroy( turbulence );
	return inLayer;
}

static int ThinGeometrySolidTest( void )
{
	int32_t total = 0;

	TestPlaneContext floorPlane = TestMakePlaneContext( Vec( 0.0f, 1.0f, 0.0f ), 0.125f );
	b3vGeometry* geometry = BuildScene( 56, 56, 56, TestPlaneProvider, &floorPlane );
	VENSURE( geometry != NULL );
	VENSURE( b3vGeometry_GetOcclusionVoxelSize( geometry ) == 0.25f );
	VENSURE( CountSolidLayer( geometry, 1, 0, &total ) == 16 * 16 );
	VENSURE( total == 16 * 16 );
	b3vGeometry_Destroy( geometry );

	TestWallContext wall = TestMakeWallContext( Vec( 0.625f, 0.0f, 0.0f ), Vec( 1.0f, 0.0f, 0.0f ), 6.0f, 4.0f );
	geometry = BuildScene( 56, 56, 56, TestWallProvider, &wall );
	VENSURE( geometry != NULL );
	VENSURE( CountSolidLayer( geometry, 0, 0, &total ) == 12 * 8 );
	VENSURE( total == 12 * 8 );
	b3vGeometry_Destroy( geometry );

	TestWallContext pole = TestMakeWallContext( Vec( 0.625f, 0.0f, 0.625f ), Vec( 0.0f, 0.0f, 1.0f ), 0.005f, 4.0f );
	geometry = BuildScene( 56, 56, 56, TestWallProvider, &pole );
	VENSURE( geometry != NULL );
	VENSURE( b3vGeometry_IsOccludedAt( geometry, Vec( 0.6f, 0.1f, 0.6f ) ) );
	VENSURE( CountSolidLayer( geometry, 0, 0, &total ) == 0 );
	VENSURE( total == 0 );
	b3vGeometry_Destroy( geometry );

	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int DualMaskTest( void )
{
	TestWallContext wall = ShelterWall();
	b3vGeometry* geometry = BuildScene( 84, 42, 84, TestWallProvider, &wall );
	VENSURE( geometry != NULL );
	b3vTurbulenceDef def = ShelterDef( geometry );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	Run( turbulence, b3Pos_zero, 60 );

	b3Vec3 stagnation = { -0.5f, 0.5f, 0.5f };
	b3Vec3 openAir = { -9.5f, 0.5f, 12.5f };
	float stagnationWeight = b3vTurbulence_SampleInjectionWeight( turbulence, stagnation );
	float openWeight = b3vTurbulence_SampleInjectionWeight( turbulence, openAir );
	float nearMask = 1.0f - b3vSmoothstep( def.complexityLow, def.complexityHigh,
										   b3vGeometry_GetTerrainComplexity( geometry, stagnation ) );
	float openMask = 1.0f - b3vSmoothstep( def.complexityLow, def.complexityHigh,
										   b3vGeometry_GetTerrainComplexity( geometry, openAir ) );
	printf( "    dual mask: stagnation %g, open %g, complexity masks %g and %g\n", stagnationWeight, openWeight, nearMask,
			openMask );

	VENSURE( openWeight > 0.5f );
	VENSURE( stagnationWeight < 0.5f * openWeight );
	VENSURE( nearMask < 1.0f );
	VENSURE( openMask == 1.0f );

	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	return 0;
}

static int IndoorMaskTest( void )
{
	b3vTurbulenceDef def = SmallDef( 24, 16, 24 );
	def.globalWind = Vec( 5.0f, 0.0f, 0.0f );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	b3vIndoorVolumeDef volume = { b3Pos_zero, b3Quat_identity, { 5.0f, 4.0f, 5.0f }, 2.0f };
	b3vTurbulence_SetIndoorVolumes( turbulence, &volume, 1 );
	VENSURE( b3vTurbulence_GetIndoorWeight( turbulence, Vec( 1.0f, 1.0f, 1.0f ) ) == 1.0f );
	VENSURE_SMALL( b3vTurbulence_GetIndoorWeight( turbulence, Vec( 6.0f, 0.0f, 0.0f ) ) - 0.5f, 1.0e-5f );
	VENSURE( b3vTurbulence_GetIndoorWeight( turbulence, Vec( 8.0f, 0.0f, 0.0f ) ) == 0.0f );

	b3vWindEmitterDef emitterDef = b3vDefaultWindEmitterDef();
	emitterDef.radius = 2.0f;
	emitterDef.radialSpeed = 0.0f;
	emitterDef.axialSpeed = 6.0f;
	b3vWindEmitterId id = b3vTurbulence_CreateEmitter( turbulence, &emitterDef );
	b3vWindEmitter emitter = b3vTurbulence_GetEmitter( turbulence, id );

	Run( turbulence, b3Pos_zero, 30 );

	b3Vec3 inside = { 0.5f, 0.5f, 0.5f };
	b3Vec3 quiet = { -3.5f, -2.5f, -3.5f };
	VENSURE( b3vTurbulence_SampleInjectionWeight( turbulence, inside ) == 0.0f );
	VENSURE( b3vTurbulence_SampleInjectionWeight( turbulence, quiet ) == 0.0f );
	VENSURE( b3vTurbulence_GetStats( turbulence ).indoorCells > 0 );

	uint32_t seed = def.noiseSeed ^ b3vHashU32( (uint32_t)( id.index1 - 1 ) );
	b3Vec3 expected = b3vEvaluateWindEmitter( &emitter, inside, b3vTurbulence_GetTime( turbulence ),
											  def.fallbackRangeScale, seed );
	b3Vec3 fallback = b3vTurbulence_SampleFallbackWind( turbulence, inside );
	VENSURE_SMALL( fallback.x - expected.x, 1.0e-6f );
	VENSURE_SMALL( fallback.y - expected.y, 1.0e-6f );
	VENSURE_SMALL( fallback.z - expected.z, 1.0e-6f );
	VENSURE( b3Length( b3vTurbulence_SampleFallbackWind( turbulence, quiet ) ) == 0.0f );

	b3Vec3 outdoors = b3vTurbulence_SampleFallbackWind( turbulence, Vec( 30.0f, 0.0f, 0.0f ) );
	VENSURE_SMALL( outdoors.x - 5.0f * def.fallbackAttenuation, 1.0e-6f );

	b3Vec3 wind = b3vTurbulence_SampleWind( turbulence, inside );
	printf( "    indoor emitter wind: %g %g %g\n", wind.x, wind.y, wind.z );
	VENSURE( wind.y > 1.0f );

	b3vTurbulence_Destroy( turbulence );
	return 0;
}

static bool CellFlagsAt( const b3vTurbulenceBufferView* view, b3Vec3 p, uint32_t mask )
{
	int32_t x = (int32_t)floorf( p.x ) - view->originCellX;
	int32_t y = (int32_t)floorf( p.y ) - view->originCellY;
	int32_t z = (int32_t)floorf( p.z ) - view->originCellZ;
	return ( view->cellFlags[CellOf( view, x, y, z )] & mask ) == mask;
}

static int SurfaceAndColliderSamplingTest( void )
{
	b3AABB floorBox = { { -30.0f, -3.0f, -30.0f }, { 30.0f, 0.0f, 30.0f } };
	TestBoxContext floorContext = TestMakeBoxContext( floorBox );
	b3vGeometry* geometry = BuildScene( 84, 42, 84, TestBoxProvider, &floorContext );
	VENSURE( geometry != NULL );

	b3vDynamicCollider crate = b3vMakeBoxCollider( Vec( -5.5f, 0.5f, -5.5f ), b3Quat_identity, Vec( 0.45f, 0.45f, 0.45f ) );
	crate.flags = B3V_COLLIDER_OCCLUDES_WIND;
	b3vGeometry_SetColliders( geometry, &crate, 1 );

	b3vTurbulenceDef def = SmallDef( 32, 16, 32 );
	def.geometry = geometry;
	def.globalWind = Vec( 8.0f, 0.0f, 0.0f );
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	b3vIndoorVolumeDef volume = { { 7.5f, 1.0f, 7.5f }, b3Quat_identity, { 2.5f, 2.0f, 2.5f }, 0.25f };
	b3vTurbulence_SetIndoorVolumes( turbulence, &volume, 1 );

	Run( turbulence, b3Pos_zero, 90 );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	b3Vec3 surfacePoint = { 0.5f, 0.15f, 2.5f };
	b3Vec3 indoorPoint = { 7.5f, 0.15f, 7.5f };
	b3Vec3 cratePoint = { -5.5f, 0.4f, -5.5f };
	VENSURE( CellFlagsAt( &view, surfacePoint, B3V_CELL_SOLID ) );
	VENSURE( CellFlagsAt( &view, indoorPoint, B3V_CELL_SOLID | B3V_CELL_INDOOR ) );
	VENSURE( CellFlagsAt( &view, cratePoint, B3V_CELL_SOLID | B3V_CELL_COLLIDER ) );

	b3Vec3 open = b3vTurbulence_SampleWind( turbulence, Vec( 0.5f, 3.5f, 2.5f ) );
	b3Vec3 surface = b3vTurbulence_SampleWind( turbulence, surfacePoint );
	b3Vec3 indoor = b3vTurbulence_SampleWind( turbulence, indoorPoint );
	b3Vec3 atCrate = b3vTurbulence_SampleWind( turbulence, cratePoint );
	printf( "    surface sampling: open %g, surface %g, indoor %g, crate %g\n", b3Length( open ),
			b3Length( surface ), b3Length( indoor ), b3Length( atCrate ) );
	VENSURE( open.x > 4.0f );
	VENSURE( surface.x > 0.5f * b3Length( open ) );
	VENSURE( b3Length( indoor ) == 0.0f );
	VENSURE( atCrate.x > 0.25f * b3Length( open ) );

	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );

	TestWallContext wall = ShelterWall();
	geometry = BuildScene( 84, 42, 84, TestWallProvider, &wall );
	VENSURE( geometry != NULL );
	b3vTurbulenceDef shelterDef = ShelterDef( geometry );
	shelterDef.globalWind = Vec( 8.0f, 0.0f, 0.0f );
	turbulence = b3vTurbulence_Create( &shelterDef );
	VENSURE( turbulence != NULL );

	Run( turbulence, b3Pos_zero, 180 );

	view = b3vTurbulence_GetBufferView( turbulence );
	b3Vec3 insideWall = { 0.5f, 0.5f, 0.5f };
	VENSURE( CellFlagsAt( &view, insideWall, B3V_CELL_SOLID ) );
	float lee = b3Length( b3vTurbulence_SampleWind( turbulence, Vec( 1.5f, 0.5f, 0.5f ) ) );
	float windward = b3Length( b3vTurbulence_SampleWind( turbulence, Vec( -9.5f, 0.5f, 12.5f ) ) );
	float wallCore = b3Length( b3vTurbulence_SampleWind( turbulence, insideWall ) );
	printf( "    wall sampling: leeward %g, open %g, inside wall %g\n", lee, windward, wallCore );
	VENSURE( windward > 4.0f );
	VENSURE( lee < 0.5f * windward );
	VENSURE( wallCore == 0.0f );

	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

static int RecenteringTest( void )
{
	b3vTurbulenceDef def = SmallDef( 24, 16, 24 );
	def.pressureIterations = 0;
	def.vorticityStrength = 0.0f;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	b3vWindEmitterDef emitterDef = b3vDefaultWindEmitterDef();
	emitterDef.position = Position( 1.0f, 0.5f, -1.0f );
	emitterDef.radius = 7.0f;
	emitterDef.swirlSpeed = 3.0f;
	emitterDef.axialSpeed = 2.0f;
	b3vWindEmitterId id = b3vTurbulence_CreateEmitter( turbulence, &emitterDef );
	Run( turbulence, b3Pos_zero, 5 );
	b3vTurbulence_DestroyEmitter( turbulence, id );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	int32_t oldOrigin[3] = { view.originCellX, view.originCellY, view.originCellZ };
	float* saved[3];
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		FaceSet set = Faces( &view, axis );
		saved[axis] = (float*)b3vAlloc( (size_t)set.count * sizeof( float ) );
		VENSURE( saved[axis] != NULL );
		memcpy( saved[axis], set.values, (size_t)set.count * sizeof( float ) );
	}

	b3vTurbulence_SetGlobalWind( turbulence, Vec( 3.0f, 1.0f, 2.0f ) );
	b3vTurbulence_Step( turbulence, Position( 6.5f, -4.5f, 5.5f ), 0.0f );

	view = b3vTurbulence_GetBufferView( turbulence );
	int32_t shift[3] = { view.originCellX - oldOrigin[0], view.originCellY - oldOrigin[1], view.originCellZ - oldOrigin[2] };
	VENSURE( shift[0] == 6 && shift[1] == -5 && shift[2] == 5 );

	int32_t copied = 0;
	int32_t moving = 0;
	int32_t exposed = 0;
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		FaceSet set = Faces( &view, axis );
		for ( int32_t i = 0; i < set.count; ++i )
		{
			int32_t index[3] = { i % set.dims[0], ( i / set.dims[0] ) % set.dims[1], i / ( set.dims[0] * set.dims[1] ) };
			int32_t old[3];
			bool inside = true;
			for ( int32_t k = 0; k < 3; ++k )
			{
				old[k] = index[k] + shift[k];
				inside = inside && old[k] >= 0 && old[k] < set.dims[k];
			}

			// Domain boundary faces take the unattenuated atmospheric wind in every step.
			bool boundary = index[axis] == 0 || index[axis] == set.dims[axis] - 1;

			if ( inside && boundary == false )
			{
				int32_t j = old[0] + set.dims[0] * ( old[1] + set.dims[1] * old[2] );
				VENSURE( memcmp( set.values + i, saved[axis] + j, sizeof( float ) ) == 0 );
				copied += 1;
				moving += saved[axis][j] != 0.0f ? 1 : 0;
			}
			else
			{
				b3Vec3 p = Vec( (float)( view.originCellX + index[0] ) + ( axis == 0 ? 0.0f : 0.5f ),
								(float)( view.originCellY + index[1] ) + ( axis == 1 ? 0.0f : 0.5f ),
								(float)( view.originCellZ + index[2] ) + ( axis == 2 ? 0.0f : 0.5f ) );
				// Newly exposed interior faces take the fallback wind.
				b3Vec3 fill = boundary ? view.globalWind : b3vTurbulence_SampleFallbackWind( turbulence, p );
				float expected = axis == 0 ? fill.x : ( axis == 1 ? fill.y : fill.z );
				VENSURE( set.values[i] == expected );
				VENSURE( expected != 0.0f );
				exposed += 1;
			}
		}
	}
	VENSURE( copied > 1000 && moving > 100 && exposed > 1000 );

	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		FaceSet set = Faces( &view, axis );
		b3vFree( saved[axis], (size_t)set.count * sizeof( float ) );
	}
	b3vTurbulence_Destroy( turbulence );
	return 0;
}

// Largest change between samples 1 cm apart along +X.
static float LargestJump( const b3vTurbulence* turbulence, float from, float to )
{
	float largest = 0.0f;
	b3Vec3 previous = b3vTurbulence_SampleWind( turbulence, Vec( from, 0.3f, 0.3f ) );
	int32_t count = (int32_t)( ( to - from ) / 0.01f );
	for ( int32_t i = 1; i <= count; ++i )
	{
		b3Vec3 wind = b3vTurbulence_SampleWind( turbulence, Vec( from + 0.01f * (float)i, 0.3f, 0.3f ) );
		largest = b3vMaxFloat( largest, b3Length( b3Sub( wind, previous ) ) );
		previous = wind;
	}
	return largest;
}

static int FallbackModeTest( void )
{
	TestWallContext wall = ShelterWall();
	b3vGeometry* geometry = BuildScene( 84, 42, 84, TestWallProvider, &wall );
	VENSURE( geometry != NULL );

	b3vTurbulenceDef def = ShelterDef( geometry );
	def.enableSimulation = false;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	// Enabling has no effect on a module created without simulation.
	b3vTurbulence_EnableSimulation( turbulence, true );
	VENSURE( b3vTurbulence_IsSimulationEnabled( turbulence ) == false );
	Run( turbulence, b3Pos_zero, 5 );
	VENSURE( b3vTurbulence_GetBufferView( turbulence ).velocity == NULL );
	VENSURE( b3vTurbulence_GetStats( turbulence ).cellCount == 0 );

	b3Vec3 open = b3vTurbulence_SampleWind( turbulence, Vec( -12.0f, 0.2f, 12.0f ) );
	VENSURE_SMALL( open.x - 5.0f * def.fallbackAttenuation, 1.0e-6f );
	VENSURE( open.y == 0.0f && open.z == 0.0f );
	VENSURE( b3vGeometry_IsOccludedAt( geometry, Vec( 0.0f, 0.0f, 0.0f ) ) );
	VENSURE( b3Length( b3vTurbulence_SampleWind( turbulence, Vec( 0.0f, 0.0f, 0.0f ) ) ) == 0.0f );
	VENSURE( b3vTurbulence_SampleInjectionWeight( turbulence, Vec( 0.0f, 0.0f, 0.0f ) ) == 1.0f );
	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );

	// The grid spans [-8, 8], so its blend band along -X covers [-8, -4].
	def = SmallDef( 16, 16, 16 );
	def.globalWind = Vec( 5.0f, 0.0f, 0.0f );
	turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );
	b3vWindEmitterDef emitter = b3vDefaultWindEmitterDef();
	emitter.position = Position( -4.0f, 0.0f, 0.0f );
	emitter.radius = 6.0f;
	emitter.radialSpeed = 0.0f;
	emitter.axialSpeed = 2.0f;
	emitter.turbulence = 0.0f;
	b3vTurbulence_CreateEmitter( turbulence, &emitter );
	Run( turbulence, b3Pos_zero, 60 );

	float jump = LargestJump( turbulence, -11.0f, 0.0f );
	printf( "    blend band: largest 1 cm jump %g\n", jump );
	VENSURE( jump < 0.05f );

	b3Vec3 p = { 0.5f, 0.5f, 0.5f };
	b3Vec3 simulated = b3vTurbulence_SampleWind( turbulence, p );
	b3vTurbulence_EnableSimulation( turbulence, false );
	b3Vec3 fallback = b3vTurbulence_SampleWind( turbulence, p );
	b3Vec3 analytic = b3vTurbulence_SampleFallbackWind( turbulence, p );
	VENSURE( memcmp( &fallback, &analytic, sizeof( fallback ) ) == 0 );
	VENSURE( b3Length( b3Sub( simulated, fallback ) ) > 0.01f );

	b3vTurbulence_Destroy( turbulence );
	return 0;
}

// Outside the grid the sample is the fallback wind, never the value of the nearest boundary cell.
static int OutsideGridSampleTest( void )
{
	b3vTurbulenceDef def = SmallDef( 16, 16, 16 );
	def.globalWind = Vec( 5.0f, 0.0f, 0.0f );
	// Without a blend band every position inside the grid takes the full grid velocity.
	def.blendCells = 0;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	b3vWindEmitterDef emitter = b3vDefaultWindEmitterDef();
	emitter.position = Position( 6.0f, 0.0f, 0.0f );
	emitter.radius = 5.0f;
	emitter.radialSpeed = 0.0f;
	emitter.axialSpeed = 8.0f;
	emitter.turbulence = 0.0f;
	b3vTurbulence_CreateEmitter( turbulence, &emitter );
	Run( turbulence, b3Pos_zero, 60 );

	// The grid spans [-8, 8] on every axis.
	b3Vec3 interior = b3vTurbulence_SampleWind( turbulence, Vec( 7.99f, 0.5f, 0.5f ) );
	b3Vec3 beyond = b3vTurbulence_SampleWind( turbulence, Vec( 8.01f, 0.5f, 0.5f ) );
	VENSURE( b3Length( b3Sub( interior, beyond ) ) > 0.5f );

	b3Vec3 points[7] = { { 8.01f, 0.5f, 0.5f },	 { -8.01f, 0.5f, 0.5f }, { 6.0f, 8.01f, 0.5f }, { 6.0f, -8.01f, 0.5f },
						 { 6.0f, 0.5f, 8.01f },	 { 6.0f, 0.5f, -8.01f }, { 500.0f, 0.0f, 0.0f } };
	for ( int32_t i = 0; i < 7; ++i )
	{
		b3Vec3 sample = b3vTurbulence_SampleWind( turbulence, points[i] );
		b3Vec3 fallback = b3vTurbulence_SampleFallbackWind( turbulence, points[i] );
		VENSURE( memcmp( &sample, &fallback, sizeof( sample ) ) == 0 );
	}

	// A NaN coordinate lies outside the grid and must not reach the grid arrays.
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		b3Vec3 p = { axis == 0 ? NAN : 0.5f, axis == 1 ? NAN : 0.5f, axis == 2 ? NAN : 0.5f };
		b3Vec3 sample = b3vTurbulence_SampleWind( turbulence, p );
		b3Vec3 fallback = b3vTurbulence_SampleFallbackWind( turbulence, p );
		VENSURE( memcmp( &sample, &fallback, sizeof( sample ) ) == 0 );
	}

	b3vTurbulence_Destroy( turbulence );
	return 0;
}

typedef struct DrawCounter
{
	int32_t count;
} DrawCounter;

static void CountSegment( b3Pos p1, b3Pos p2, uint32_t color, void* context )
{
	B3V_UNUSED( p1 );
	B3V_UNUSED( p2 );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->count += 1;
}

static void CountPoint( b3Pos p, float size, uint32_t color, void* context )
{
	B3V_UNUSED( p );
	B3V_UNUSED( size );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->count += 1;
}

static void CountBox( b3Pos center, b3Quat rotation, b3Vec3 halfExtents, uint32_t color, void* context )
{
	B3V_UNUSED( center );
	B3V_UNUSED( rotation );
	B3V_UNUSED( halfExtents );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->count += 1;
}

static void CountSphere( b3Pos center, float radius, uint32_t color, void* context )
{
	B3V_UNUSED( center );
	B3V_UNUSED( radius );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->count += 1;
}

static int BufferViewTest( void )
{
	b3vTurbulenceDef def = SmallDef( 16, 12, 8 );
	def.globalWind = Vec( 3.0f, 0.0f, 1.0f );
	def.cellSize = 2.0f;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	b3vWindEmitterId ids[4];
	for ( int32_t i = 0; i < 4; ++i )
	{
		b3vWindEmitterDef emitter = b3vDefaultWindEmitterDef();
		emitter.position = Position( 5.0f * (float)i - 8.0f, 1.0f, -2.0f );
		emitter.shape = (b3vWindShape)i;
		emitter.radius = i == 3 ? 60.0f : 3.0f;
		emitter.halfExtents = i == 3 ? Vec( 60.0f, 60.0f, 60.0f ) : Vec( 2.0f, 3.0f, 2.0f );
		ids[i] = b3vTurbulence_CreateEmitter( turbulence, &emitter );
	}
	b3vIndoorVolumeDef volume = { b3Pos_zero, b3Quat_identity, { 2.0f, 2.0f, 2.0f }, 1.0f };
	b3vTurbulence_SetIndoorVolumes( turbulence, &volume, 1 );

	Run( turbulence, Position( 1.0f, 1.0f, 1.0f ), 3 );

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	VENSURE( view.cellCountX == 16 && view.cellCountY == 12 && view.cellCountZ == 8 );
	VENSURE( view.originCellX == -8 && view.originCellY == -6 && view.originCellZ == -4 );
	VENSURE( view.cellSize == 2.0f && view.blendCells == def.blendCells && view.simulationEnabled );
	VENSURE( view.velocity != NULL && view.faceX != NULL && view.faceY != NULL && view.faceZ != NULL );
	VENSURE( view.pressure != NULL && view.injectionWeight != NULL && view.cellFlags != NULL );
	VENSURE( view.solidVelocity != NULL && view.occlusion != NULL );
	VENSURE( view.indoorVolumeCount == 1 && view.indoorVolumes[0].blendDistance == 1.0f );
	VENSURE_SMALL( view.time - b3vTurbulence_GetTime( turbulence ), 0.0f );
	VENSURE( view.globalWind.x == 3.0f && view.globalWind.z == 1.0f );

	for ( int32_t z = 0; z < view.cellCountZ; ++z )
	{
		for ( int32_t y = 0; y < view.cellCountY; ++y )
		{
			for ( int32_t x = 0; x < view.cellCountX; ++x )
			{
				int32_t cell = CellOf( &view, x, y, z );
				b3Vec3 average = { 0.5f * ( FaceValue( &view, 0, x, y, z ) + FaceValue( &view, 0, x + 1, y, z ) ),
								   0.5f * ( FaceValue( &view, 1, x, y, z ) + FaceValue( &view, 1, x, y + 1, z ) ),
								   0.5f * ( FaceValue( &view, 2, x, y, z ) + FaceValue( &view, 2, x, y, z + 1 ) ) };
				VENSURE( memcmp( &average, view.velocity + cell, sizeof( average ) ) == 0 );
				b3Vec3 center = CenterOf( &view, x, y, z );
				VENSURE( b3vTurbulence_SampleInjectionWeight( turbulence, center ) == view.injectionWeight[cell] );
				VENSURE( b3vTurbulence_SamplePressure( turbulence, center ) == view.pressure[cell] );
			}
		}
	}
	VENSURE( b3vTurbulence_SampleInjectionWeight( turbulence, Vec( 500.0f, 0.0f, 0.0f ) ) == 1.0f );
	VENSURE( b3vTurbulence_SamplePressure( turbulence, Vec( 500.0f, 0.0f, 0.0f ) ) == 0.0f );

	VENSURE( view.emitterSlotCount == def.emitterCapacity );
	VENSURE( view.emitterBucketCount == def.emitterBucketCount && view.emitterCellSize == def.emitterCellSize );
	VENSURE( view.emitterBucketStart[0] == 0 );
	for ( int32_t b = 0; b < view.emitterBucketCount; ++b )
	{
		VENSURE( view.emitterBucketStart[b] <= view.emitterBucketStart[b + 1] );
		for ( int32_t e = view.emitterBucketStart[b]; e < view.emitterBucketStart[b + 1]; ++e )
		{
			VENSURE( view.emitterEntries[e] >= 0 && view.emitterEntries[e] < 4 );
			VENSURE( e == view.emitterBucketStart[b] || view.emitterEntries[e - 1] < view.emitterEntries[e] );
		}
	}
	VENSURE( view.emitterOverflowCount == 1 && view.emitterOverflow[0] == ids[3].index1 - 1 );
	for ( int32_t i = 0; i < 3; ++i )
	{
		int32_t slot = ids[i].index1 - 1;
		b3Vec3 p = view.emitters[slot].position;
		uint32_t hash = b3vHash3i( b3vFloorToInt( p.x / view.emitterCellSize ), b3vFloorToInt( p.y / view.emitterCellSize ),
								   b3vFloorToInt( p.z / view.emitterCellSize ) );
		int32_t bucket = (int32_t)( hash & (uint32_t)( view.emitterBucketCount - 1 ) );
		bool found = false;
		for ( int32_t e = view.emitterBucketStart[bucket]; e < view.emitterBucketStart[bucket + 1]; ++e )
		{
			found = found || view.emitterEntries[e] == slot;
		}
		VENSURE( found );
	}

	b3Vec3 points[2] = { { 0.0f, 0.0f, 0.0f }, { 9.0f, 1.0f, -2.0f } };
	b3Vec3 winds[2];
	b3vTurbulence_SampleWindBatch( turbulence, points, winds, 2 );
	for ( int32_t i = 0; i < 2; ++i )
	{
		b3Vec3 single = b3vTurbulence_SampleWind( turbulence, points[i] );
		VENSURE( memcmp( &single, winds + i, sizeof( single ) ) == 0 );
	}

	DrawCounter counter = { 0 };
	b3vDebugDraw draw = b3vDefaultDebugDraw();
	draw.drawSegmentFcn = CountSegment;
	draw.drawArrowFcn = CountSegment;
	draw.drawPointFcn = CountPoint;
	draw.drawBoxFcn = CountBox;
	draw.drawSphereFcn = CountSphere;
	draw.context = &counter;
	draw.flags = B3V_DRAW_EMITTERS | B3V_DRAW_INDOOR_VOLUMES;
	b3vTurbulence_Draw( turbulence, &draw );
	VENSURE( counter.count >= 5 );
	counter.count = 0;
	draw.flags = B3V_DRAW_WIND_FIELD | B3V_DRAW_PRESSURE | B3V_DRAW_INJECTION_MASK;
	draw.maxPrimitives = 100;
	b3vTurbulence_Draw( turbulence, &draw );
	VENSURE( counter.count == 100 );
	b3vTurbulence_Draw( turbulence, NULL );
	b3vTurbulence_Draw( NULL, &draw );

	b3vTurbulence_Destroy( turbulence );
	return 0;
}

typedef struct FailingAllocator
{
	int32_t remaining;
} FailingAllocator;

static void* FailingAlloc( size_t size, int32_t alignment, void* context )
{
	FailingAllocator* state = (FailingAllocator*)context;
	if ( state->remaining == 0 )
	{
		return NULL;
	}
	state->remaining -= 1;

	void* raw = malloc( size + (size_t)alignment + sizeof( void* ) );
	if ( raw == NULL )
	{
		return NULL;
	}
	uintptr_t mask = (uintptr_t)alignment - 1u;
	uintptr_t address = ( (uintptr_t)raw + sizeof( void* ) + mask ) & ~mask;
	( (void**)address )[-1] = raw;
	return (void*)address;
}

static void FailingFree( void* memory, size_t size, void* context )
{
	B3V_UNUSED( size );
	B3V_UNUSED( context );
	free( ( (void**)memory )[-1] );
}

static int MemoryTest( void )
{
	b3vTurbulenceDef def = b3vDefaultTurbulenceDef();
	int64_t full = b3vComputeTurbulenceMemory( &def );
	VENSURE( full > 0 && full <= 15 * B3V_MIB );
	printf( "    default memory: %lld bytes\n", (long long)full );

	int64_t before = b3vGetByteCount();
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );
	VENSURE( b3vGetByteCount() - before == full );
	VENSURE( b3vTurbulence_GetStats( turbulence ).byteCount == full );
	Run( turbulence, b3Pos_zero, 2 );
	VENSURE( b3vGetByteCount() - before == full );
	b3vTurbulence_Destroy( turbulence );
	VENSURE( b3vGetByteCount() == before );

	def.enableSimulation = false;
	int64_t analytic = b3vComputeTurbulenceMemory( &def );
	turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );
	VENSURE( b3vGetByteCount() - before == analytic );
	b3vTurbulence_Destroy( turbulence );
	VENSURE( b3vGetByteCount() == before );

	// The difference between both modes is exactly the grid arrays.
	int64_t cells = 64 * 32 * 64;
	int64_t coarseCells = 32 * 16 * 32;
	int64_t grid = 2 * b3vAlignedSize( 65 * 32 * 64 * 4 ) + 2 * b3vAlignedSize( 64 * 33 * 64 * 4 ) +
				   2 * b3vAlignedSize( 64 * 32 * 65 * 4 ) + 3 * b3vAlignedSize( cells * 12 ) + 5 * b3vAlignedSize( cells * 4 ) +
				   3 * b3vAlignedSize( cells ) + 2 * b3vAlignedSize( coarseCells * 4 ) + b3vAlignedSize( coarseCells );
	VENSURE( full - analytic == grid );
	VENSURE( analytic < B3V_MIB / 2 );

	// Every allocation failure unwinds without a leak.
	FailingAllocator state = { 0 };
	b3vAllocator allocator = { FailingAlloc, FailingFree, &state };
	b3vSetAllocator( &allocator );
	b3vTurbulenceDef small = SmallDef( 8, 8, 8 );
	int32_t failures = 0;
	for ( int32_t limit = 0; limit < 100; ++limit )
	{
		state.remaining = limit;
		turbulence = b3vTurbulence_Create( &small );
		if ( turbulence != NULL )
		{
			b3vTurbulence_Destroy( turbulence );
			break;
		}
		VENSURE( b3vGetByteCount() == 0 );
		failures += 1;
	}
	VENSURE( b3vGetByteCount() == 0 );
	b3vSetAllocator( NULL );
	VENSURE( failures > 20 && failures < 100 );

	return 0;
}

static int DeterminismScene( b3vTaskSystem tasks, uint32_t checksums[5] )
{
	b3vTurbulenceDef def = SmallDef( 24, 16, 24 );
	def.globalWind = Vec( 4.0f, 0.0f, 1.0f );
	def.taskSystem = tasks;
	b3vTurbulence* turbulence = b3vTurbulence_Create( &def );
	VENSURE( turbulence != NULL );

	b3vRandom random = b3vMakeRandom( 7u, 5u );
	for ( int32_t i = 0; i < 12; ++i )
	{
		b3vWindEmitterDef emitter = b3vDefaultWindEmitterDef();
		emitter.position = Position( b3vRandomRange( &random, -10.0f, 10.0f ), b3vRandomRange( &random, -6.0f, 6.0f ),
									 b3vRandomRange( &random, -10.0f, 10.0f ) );
		emitter.shape = (b3vWindShape)( i % b3v_windShapeCount );
		emitter.swirlSpeed = b3vRandomRange( &random, -4.0f, 4.0f );
		emitter.axialSpeed = b3vRandomRange( &random, -4.0f, 4.0f );
		emitter.lifetime = i % 3 == 0 ? 0.4f : 0.0f;
		if ( i == 5 )
		{
			emitter.flags |= B3V_EMITTER_CALM_ZONE;
		}
		if ( i == 8 )
		{
			emitter.flags |= B3V_EMITTER_ANALYTIC_ONLY;
		}
		b3vTurbulence_CreateEmitter( turbulence, &emitter );
	}
	b3vIndoorVolumeDef volume = { { 2.0f, 0.0f, 2.0f }, b3Quat_identity, { 3.0f, 3.0f, 3.0f }, 1.0f };
	b3vTurbulence_SetIndoorVolumes( turbulence, &volume, 1 );

	for ( int32_t step = 0; step < 60; ++step )
	{
		b3vTurbulence_Step( turbulence, Position( 0.2f * (float)step, 0.0f, -0.1f * (float)step ), STEP );
	}

	b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
	int32_t cellCount = view.cellCountX * view.cellCountY * view.cellCountZ;
	for ( int32_t axis = 0; axis < 3; ++axis )
	{
		FaceSet set = Faces( &view, axis );
		VENSURE( AllFinite( set.values, set.count ) );
		checksums[axis] = b3vChecksum( set.values, set.count * (int32_t)sizeof( float ) );
	}
	checksums[3] = b3vChecksum( view.velocity, cellCount * (int32_t)sizeof( b3Vec3 ) );
	checksums[4] = b3vChecksum( view.pressure, cellCount * (int32_t)sizeof( float ) );

	b3vTurbulence_Destroy( turbulence );
	return 0;
}

static int DeterminismTest( void )
{
	uint32_t serial[5] = { 0 };
	uint32_t shuffled[5] = { 0 };
	VENSURE( DeterminismScene( TestSerialTasks(), serial ) == 0 );
	VENSURE( DeterminismScene( TestShuffledTasks( 7 ), shuffled ) == 0 );
	for ( int32_t i = 0; i < 5; ++i )
	{
		VENSURE( serial[i] == shuffled[i] );
	}
	return 0;
}

// The preprocessor check at the top of this file fails the build when the isolation breaks.
static int HeaderIsolationTest( void )
{
#if defined( B3V_TURBULENCE_HEADER ) && defined( B3V_GEOMETRY_HEADER )
	return 0;
#else
	return 1;
#endif
}

int VortexelTurbulenceTest( void )
{
	VRUN_SUBTEST( EmitterLayoutTest );
	VRUN_SUBTEST( EmitterShapesTest );
	VRUN_SUBTEST( EmitterHashTest );
	VRUN_SUBTEST( EmitterLifetimeTest );
	VRUN_SUBTEST( UniformWindTest );
	VRUN_SUBTEST( ProjectionTest );
	VRUN_SUBTEST( EnclosedCellTest );
	VRUN_SUBTEST( SolidVelocityTest );
	VRUN_SUBTEST( ColliderOverflowTest );
	VRUN_SUBTEST( WallShelterTest );
	VRUN_SUBTEST( ThinGeometrySolidTest );
	VRUN_SUBTEST( DualMaskTest );
	VRUN_SUBTEST( IndoorMaskTest );
	VRUN_SUBTEST( SurfaceAndColliderSamplingTest );
	VRUN_SUBTEST( RecenteringTest );
	VRUN_SUBTEST( FallbackModeTest );
	VRUN_SUBTEST( OutsideGridSampleTest );
	VRUN_SUBTEST( AtmosphereGridTest );
	VRUN_SUBTEST( BufferViewTest );
	VRUN_SUBTEST( MemoryTest );
	VRUN_SUBTEST( DeterminismTest );
	VRUN_SUBTEST( HeaderIsolationTest );

	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}
