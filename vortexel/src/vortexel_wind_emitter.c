// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_turbulence.h"
#include "vortexel_internal.h"

#include <float.h>
#include <string.h>

// Emitter registry interface. The registry layout is private to this file. vortexel_turbulence.c
// declares the same prototypes, so both lists must stay identical.
typedef struct b3vEmitterRegistry b3vEmitterRegistry;

int64_t b3vEmitterRegistry_ComputeMemory( const b3vTurbulenceDef* def );
b3vEmitterRegistry* b3vEmitterRegistry_Create( const b3vTurbulenceDef* def );
void b3vEmitterRegistry_Destroy( b3vEmitterRegistry* registry );
b3vWindEmitterId b3vEmitterRegistry_Add( b3vEmitterRegistry* registry, const b3vWindEmitter* emitter, float lifetime );
void b3vEmitterRegistry_Remove( b3vEmitterRegistry* registry, b3vWindEmitterId id );
const b3vWindEmitter* b3vEmitterRegistry_Find( const b3vEmitterRegistry* registry, b3vWindEmitterId id );
void b3vEmitterRegistry_Replace( b3vEmitterRegistry* registry, b3vWindEmitterId id, const b3vWindEmitter* emitter );
void b3vEmitterRegistry_Update( b3vEmitterRegistry* registry, float timeStep );
b3Vec3 b3vEmitterRegistry_Evaluate( const b3vEmitterRegistry* registry, b3Vec3 localPosition, float time, float rangeScale,
									uint32_t requiredFlags, const b3AABB* presentBounds, bool occluded, float* calm );
void b3vEmitterRegistry_Inject( const b3vEmitterRegistry* registry, float* const faces[3], const uint8_t* cellFlags,
								const int32_t cellCounts[3], const int32_t originCell[3], float cellSize, float time,
								float couplingStep );
void b3vEmitterRegistry_FillView( const b3vEmitterRegistry* registry, b3vTurbulenceBufferView* view );
int32_t b3vEmitterRegistry_GetActiveCount( const b3vEmitterRegistry* registry );
int32_t b3vEmitterRegistry_GetAnalyticOnlyCount( const b3vEmitterRegistry* registry );

struct b3vEmitterRegistry
{
	b3vWindEmitter* emitters;
	uint16_t* generations;
	// Seconds left for finite emitters, negative for permanent and free slots.
	float* remaining;
	int32_t* freeList;
	// Hash input. Free slots hold an inverted box, which the hash skips.
	b3AABB* bounds;
	b3vSpatialHash hash;
	int32_t capacity;
	int32_t freeCount;
	int32_t activeCount;
	int32_t analyticOnlyCount;
	float hashRangeScale;
	uint32_t noiseSeed;
	bool dirty;
};

// Pure emitter functions

b3vWindEmitterDef b3vDefaultWindEmitterDef( void )
{
	b3vWindEmitterDef def;
	memset( &def, 0, sizeof( def ) );
	def.position = b3Pos_zero;
	def.rotation = b3Quat_identity;
	def.shape = b3v_windSphere;
	def.radius = 4.0f;
	def.halfExtents.x = 2.0f;
	def.halfExtents.y = 2.0f;
	def.halfExtents.z = 2.0f;
	def.axialSpeed = 0.0f;
	def.radialSpeed = 5.0f;
	def.swirlSpeed = 0.0f;
	def.turbulence = 0.2f;
	def.turbulenceFrequency = 0.25f;
	def.innerFraction = 0.25f;
	def.falloffExponent = 2.0f;
	def.intensity = 1.0f;
	def.falloff = b3v_falloffSmooth;
	def.flags = B3V_EMITTER_ACTIVE;
	def.lifetime = 0.0f;
	def.internalValue = B3V_SECRET_COOKIE;
	return def;
}

b3vWindEmitter b3vMakeWindEmitter( b3Pos anchor, const b3vWindEmitterDef* def )
{
	b3vWindEmitter emitter;
	memset( &emitter, 0, sizeof( emitter ) );
	emitter.position = b3vToLocal( anchor, def->position );
	emitter.radius = def->radius;
	emitter.rotation = b3NormalizeQuat( def->rotation );
	emitter.halfExtents = def->halfExtents;
	emitter.axialSpeed = def->axialSpeed;
	emitter.radialSpeed = def->radialSpeed;
	emitter.swirlSpeed = def->swirlSpeed;
	emitter.turbulence = def->turbulence;
	emitter.turbulenceFrequency = def->turbulenceFrequency;
	emitter.innerFraction = def->innerFraction;
	emitter.falloffExponent = def->falloffExponent;
	emitter.intensity = def->intensity;
	emitter.packedBits = b3vPackEmitterBits( def->shape, def->falloff, def->flags | B3V_EMITTER_ACTIVE );
	return emitter;
}

// Shape normalized distance of the emitter local point q. Values above 1 are outside.
static float ShapeDistance( const b3vWindEmitter* emitter, b3Vec3 q, float rangeScale )
{
	const float outside = 2.0f;
	float radius = emitter->radius * rangeScale;
	b3Vec3 h = b3MulSV( rangeScale, emitter->halfExtents );

	switch ( b3vEmitterShape( emitter ) )
	{
		case b3v_windSphere:
			return radius > 0.0f ? b3Length( q ) / radius : outside;

		case b3v_windBox:
			if ( !( h.x > 0.0f && h.y > 0.0f && h.z > 0.0f ) )
			{
				return outside;
			}
			return b3vMaxFloat( fabsf( q.x ) / h.x, b3vMaxFloat( fabsf( q.y ) / h.y, fabsf( q.z ) / h.z ) );

		case b3v_windCylinder:
			if ( !( radius > 0.0f && h.y > 0.0f ) )
			{
				return outside;
			}
			return b3vMaxFloat( sqrtf( q.x * q.x + q.z * q.z ) / radius, fabsf( q.y ) / h.y );

		case b3v_windCone:
		{
			if ( !( h.y > 0.0f ) || q.y < 0.0f || q.y > h.y )
			{
				return outside;
			}
			float allowed = b3vMaxFloat( radius * q.y / h.y, 1.0e-4f );
			return b3vMaxFloat( sqrtf( q.x * q.x + q.z * q.z ) / allowed, q.y / h.y );
		}

		case b3v_windShapeCount:
		default:
			return outside;
	}
}

// Falloff weight of the emitter local point q.
static float LocalWeight( const b3vWindEmitter* emitter, b3Vec3 q, float rangeScale )
{
	float n = ShapeDistance( emitter, q, rangeScale );
	if ( !( n <= 1.0f ) )
	{
		return 0.0f;
	}

	float inner = emitter->innerFraction;
	float s = b3vSaturate( ( n - inner ) / b3vMaxFloat( 1.0f - inner, 1.0e-4f ) );

	switch ( b3vEmitterFalloff( emitter ) )
	{
		case b3v_falloffConstant:
			return 1.0f;
		case b3v_falloffLinear:
			return 1.0f - s;
		case b3v_falloffSmooth:
			return 1.0f - b3vSmoothstep( 0.0f, 1.0f, s );
		case b3v_falloffPower:
			return powf( 1.0f - s, b3vMaxFloat( emitter->falloffExponent, 0.0f ) );
		case b3v_falloffCurveCount:
		default:
			return 0.0f;
	}
}

float b3vWindEmitterWeight( const b3vWindEmitter* emitter, b3Vec3 localPosition, float rangeScale )
{
	b3Vec3 q = b3InvRotateVector( emitter->rotation, b3Sub( localPosition, emitter->position ) );
	return LocalWeight( emitter, q, rangeScale );
}

static b3Vec3 EvaluateEmitterWithWeight( const b3vWindEmitter* emitter, b3Vec3 localPosition, b3Vec3 q, float weight,
										 float time, uint32_t noiseSeed )
{
	b3vWindShape shape = b3vEmitterShape( emitter );
	b3Vec3 axis = b3RotateVector( emitter->rotation, b3Vec3_axisY );
	b3Vec3 flat = { q.x, 0.0f, q.z };
	b3Vec3 radialLocal = ( shape == b3v_windSphere || shape == b3v_windBox ) ? q : flat;

	b3Vec3 radialDirection = b3Vec3_zero;
	float radialLength = b3Length( radialLocal );
	if ( radialLength > 1.0e-6f )
	{
		radialDirection = b3RotateVector( emitter->rotation, b3MulSV( 1.0f / radialLength, radialLocal ) );
	}

	b3Vec3 tangentDirection = b3Vec3_zero;
	if ( b3Length( flat ) > 1.0e-6f )
	{
		tangentDirection = b3Normalize( b3Cross( axis, b3RotateVector( emitter->rotation, flat ) ) );
	}

	b3Vec3 v = b3MulSV( emitter->axialSpeed, axis );
	v = b3MulAdd( v, emitter->radialSpeed, radialDirection );
	v = b3MulAdd( v, emitter->swirlSpeed, tangentDirection );

	if ( emitter->turbulence > 0.0f )
	{
		float drift = time * 0.75f;
		b3Vec3 p = b3MulSV( emitter->turbulenceFrequency, localPosition );
		p.x += drift;
		p.y += drift;
		p.z += drift;
		v = b3MulSV( 1.0f + emitter->turbulence * b3vValueNoise3( p, noiseSeed ), v );
	}

	return b3MulSV( emitter->intensity * weight, v );
}

b3Vec3 b3vEvaluateWindEmitter( const b3vWindEmitter* emitter, b3Vec3 localPosition, float time, float rangeScale,
							   uint32_t noiseSeed )
{
	b3Vec3 q = b3InvRotateVector( emitter->rotation, b3Sub( localPosition, emitter->position ) );
	float weight = LocalWeight( emitter, q, rangeScale );
	if ( !( weight > 0.0f ) )
	{
		return b3Vec3_zero;
	}
	return EvaluateEmitterWithWeight( emitter, localPosition, q, weight, time, noiseSeed );
}

b3AABB b3vWindEmitterBounds( const b3vWindEmitter* emitter, float rangeScale )
{
	float radius = emitter->radius * rangeScale;
	b3Vec3 h = b3MulSV( rangeScale, emitter->halfExtents );
	b3Vec3 localCenter = b3Vec3_zero;
	b3Vec3 half;

	switch ( b3vEmitterShape( emitter ) )
	{
		case b3v_windBox:
			half = h;
			break;

		case b3v_windCylinder:
			half.x = radius;
			half.y = h.y;
			half.z = radius;
			break;

		case b3v_windCone:
			// The apex sits at the position and the cone extends along local +Y.
			localCenter.y = 0.5f * h.y;
			half.x = b3vMaxFloat( radius, 1.0e-4f );
			half.y = 0.5f * h.y;
			half.z = half.x;
			break;

		case b3v_windSphere:
		case b3v_windShapeCount:
		default:
			half.x = radius;
			half.y = radius;
			half.z = radius;
			break;
	}

	b3Vec3 center = b3Add( emitter->position, b3RotateVector( emitter->rotation, localCenter ) );
	b3Vec3 extents = half;

	if ( b3vEmitterShape( emitter ) != b3v_windSphere )
	{
		b3Vec3 ax = b3Abs( b3RotateVector( emitter->rotation, b3Vec3_axisX ) );
		b3Vec3 ay = b3Abs( b3RotateVector( emitter->rotation, b3Vec3_axisY ) );
		b3Vec3 az = b3Abs( b3RotateVector( emitter->rotation, b3Vec3_axisZ ) );
		extents = b3MulSV( fabsf( half.x ), ax );
		extents = b3MulAdd( extents, fabsf( half.y ), ay );
		extents = b3MulAdd( extents, fabsf( half.z ), az );
	}

	// Slightly conservative so that rounding never excludes a point on the surface.
	extents.x = fabsf( extents.x ) * 1.0001f + 1.0e-4f;
	extents.y = fabsf( extents.y ) * 1.0001f + 1.0e-4f;
	extents.z = fabsf( extents.z ) * 1.0001f + 1.0e-4f;

	b3AABB box = { b3Sub( center, extents ), b3Add( center, extents ) };
	return box;
}

// Registry

static b3AABB EmptyBounds( void )
{
	b3AABB box = { { FLT_MAX, FLT_MAX, FLT_MAX }, { -FLT_MAX, -FLT_MAX, -FLT_MAX } };
	return box;
}

static bool BoundsOverlap( b3AABB a, b3AABB b )
{
	return a.lowerBound.x <= b.upperBound.x && b.lowerBound.x <= a.upperBound.x && a.lowerBound.y <= b.upperBound.y &&
		   b.lowerBound.y <= a.upperBound.y && a.lowerBound.z <= b.upperBound.z && b.lowerBound.z <= a.upperBound.z;
}

int64_t b3vEmitterRegistry_ComputeMemory( const b3vTurbulenceDef* def )
{
	int64_t capacity = def->emitterCapacity;
	int64_t hashBytes = b3vSpatialHash_ComputeMemory( def->emitterBucketCount, def->emitterEntryCapacity, def->emitterCapacity,
													  def->maxCellsPerEmitter );
	if ( capacity < 0 || hashBytes < 0 )
	{
		return -1;
	}

	int64_t total = b3vAlignedSize( (int64_t)sizeof( b3vEmitterRegistry ) );
	total += b3vAlignedSize( capacity * (int64_t)sizeof( b3vWindEmitter ) );
	total += b3vAlignedSize( capacity * (int64_t)sizeof( uint16_t ) );
	total += b3vAlignedSize( capacity * (int64_t)sizeof( float ) );
	total += b3vAlignedSize( capacity * (int64_t)sizeof( int32_t ) );
	total += b3vAlignedSize( capacity * (int64_t)sizeof( b3AABB ) );
	return total + hashBytes;
}

b3vEmitterRegistry* b3vEmitterRegistry_Create( const b3vTurbulenceDef* def )
{
	b3vEmitterRegistry* registry = (b3vEmitterRegistry*)b3vAllocZeroed( sizeof( b3vEmitterRegistry ) );
	if ( registry == NULL )
	{
		return NULL;
	}

	int32_t capacity = def->emitterCapacity;
	size_t count = (size_t)capacity;
	registry->capacity = capacity;
	registry->hashRangeScale = b3vMaxFloat( def->fallbackRangeScale, 1.0f );
	registry->noiseSeed = def->noiseSeed;

	registry->emitters = (b3vWindEmitter*)b3vAllocZeroed( count * sizeof( b3vWindEmitter ) );
	registry->generations = (uint16_t*)b3vAllocZeroed( count * sizeof( uint16_t ) );
	registry->remaining = (float*)b3vAllocZeroed( count * sizeof( float ) );
	registry->freeList = (int32_t*)b3vAllocZeroed( count * sizeof( int32_t ) );
	registry->bounds = (b3AABB*)b3vAllocZeroed( count * sizeof( b3AABB ) );

	bool allocated = capacity == 0 || ( registry->emitters != NULL && registry->generations != NULL &&
										registry->remaining != NULL && registry->freeList != NULL && registry->bounds != NULL );

	if ( allocated == false ||
		 b3vSpatialHash_Create( &registry->hash, def->emitterCellSize, def->emitterBucketCount, def->emitterEntryCapacity,
								capacity, def->maxCellsPerEmitter ) == false )
	{
		b3vEmitterRegistry_Destroy( registry );
		return NULL;
	}

	// Slot 0 pops first.
	registry->freeCount = capacity;
	for ( int32_t i = 0; i < capacity; ++i )
	{
		registry->freeList[i] = capacity - 1 - i;
		registry->remaining[i] = -1.0f;
		registry->bounds[i] = EmptyBounds();
	}

	return registry;
}

void b3vEmitterRegistry_Destroy( b3vEmitterRegistry* registry )
{
	if ( registry == NULL )
	{
		return;
	}

	size_t count = (size_t)registry->capacity;
	b3vSpatialHash_Destroy( &registry->hash );
	b3vFree( registry->emitters, count * sizeof( b3vWindEmitter ) );
	b3vFree( registry->generations, count * sizeof( uint16_t ) );
	b3vFree( registry->remaining, count * sizeof( float ) );
	b3vFree( registry->freeList, count * sizeof( int32_t ) );
	b3vFree( registry->bounds, count * sizeof( b3AABB ) );
	b3vFree( registry, sizeof( b3vEmitterRegistry ) );
}

// Slot of a live handle, or -1.
static int32_t FindSlot( const b3vEmitterRegistry* registry, b3vWindEmitterId id )
{
	int32_t slot = id.index1 - 1;
	if ( id.index1 <= 0 || slot >= registry->capacity || registry->generations[slot] != id.generation ||
		 ( b3vEmitterFlags( registry->emitters + slot ) & B3V_EMITTER_ACTIVE ) == 0u )
	{
		return -1;
	}
	return slot;
}

b3vWindEmitterId b3vEmitterRegistry_Add( b3vEmitterRegistry* registry, const b3vWindEmitter* emitter, float lifetime )
{
	if ( registry->freeCount == 0 )
	{
		return b3v_nullEmitterId;
	}

	int32_t slot = registry->freeList[--registry->freeCount];
	registry->generations[slot] = (uint16_t)( registry->generations[slot] + 1u );
	registry->emitters[slot] = *emitter;
	registry->remaining[slot] = lifetime > 0.0f ? lifetime : -1.0f;
	registry->bounds[slot] = b3vWindEmitterBounds( emitter, registry->hashRangeScale );
	registry->activeCount += 1;
	if ( ( b3vEmitterFlags( emitter ) & B3V_EMITTER_ANALYTIC_ONLY ) != 0u )
	{
		registry->analyticOnlyCount += 1;
	}
	registry->dirty = true;

	b3vWindEmitterId id = { slot + 1, registry->generations[slot], 0 };
	return id;
}

static void FreeSlot( b3vEmitterRegistry* registry, int32_t slot )
{
	if ( ( b3vEmitterFlags( registry->emitters + slot ) & ( B3V_EMITTER_ACTIVE | B3V_EMITTER_ANALYTIC_ONLY ) ) ==
		 ( B3V_EMITTER_ACTIVE | B3V_EMITTER_ANALYTIC_ONLY ) )
	{
		registry->analyticOnlyCount -= 1;
	}
	registry->emitters[slot].packedBits = 0u;
	registry->remaining[slot] = -1.0f;
	registry->bounds[slot] = EmptyBounds();
	registry->freeList[registry->freeCount++] = slot;
	registry->activeCount -= 1;
	registry->dirty = true;
}

void b3vEmitterRegistry_Remove( b3vEmitterRegistry* registry, b3vWindEmitterId id )
{
	int32_t slot = FindSlot( registry, id );
	if ( slot >= 0 )
	{
		FreeSlot( registry, slot );
	}
}

const b3vWindEmitter* b3vEmitterRegistry_Find( const b3vEmitterRegistry* registry, b3vWindEmitterId id )
{
	int32_t slot = FindSlot( registry, id );
	return slot >= 0 ? registry->emitters + slot : NULL;
}

void b3vEmitterRegistry_Replace( b3vEmitterRegistry* registry, b3vWindEmitterId id, const b3vWindEmitter* emitter )
{
	int32_t slot = FindSlot( registry, id );
	if ( slot < 0 )
	{
		return;
	}

	bool wasAnalytic = ( b3vEmitterFlags( registry->emitters + slot ) & B3V_EMITTER_ANALYTIC_ONLY ) != 0u;
	bool isAnalytic = ( b3vEmitterFlags( emitter ) & B3V_EMITTER_ANALYTIC_ONLY ) != 0u;
	registry->analyticOnlyCount += ( isAnalytic ? 1 : 0 ) - ( wasAnalytic ? 1 : 0 );

	b3AABB bounds = b3vWindEmitterBounds( emitter, registry->hashRangeScale );
	if ( memcmp( &bounds, registry->bounds + slot, sizeof( bounds ) ) != 0 )
	{
		registry->bounds[slot] = bounds;
		registry->dirty = true;
	}
	registry->emitters[slot] = *emitter;
}

void b3vEmitterRegistry_Update( b3vEmitterRegistry* registry, float timeStep )
{
	for ( int32_t slot = 0; slot < registry->capacity; ++slot )
	{
		if ( registry->remaining[slot] > 0.0f )
		{
			registry->remaining[slot] -= timeStep;
			if ( registry->remaining[slot] <= 0.0f )
			{
				FreeSlot( registry, slot );
			}
		}
	}

	if ( registry->dirty )
	{
		b3vSpatialHash_BuildBoxes( &registry->hash, registry->bounds, NULL, registry->capacity );
		registry->dirty = false;
	}
}

static uint32_t SlotSeed( const b3vEmitterRegistry* registry, int32_t slot )
{
	return registry->noiseSeed ^ b3vHashU32( (uint32_t)slot );
}

b3Vec3 b3vEmitterRegistry_Evaluate( const b3vEmitterRegistry* registry, b3Vec3 localPosition, float time, float rangeScale,
									uint32_t requiredFlags, const b3AABB* presentBounds, bool occluded, float* calm )
{
	b3Vec3 sum = b3Vec3_zero;
	if ( registry->activeCount == 0 ||
		 ( ( requiredFlags & B3V_EMITTER_ANALYTIC_ONLY ) != 0u && registry->analyticOnlyCount == 0 ) )
	{
		return sum;
	}
	const b3vSpatialHash* hash = &registry->hash;
	int32_t bucket = b3vSpatialHash_BucketOf( hash, localPosition );
	if ( bucket < 0 )
	{
		return sum;
	}

	int32_t entry = hash->bucketStart[bucket];
	int32_t entryEnd = hash->bucketStart[bucket + 1];
	int32_t overflow = 0;

	// Both lists ascend, so merging them visits the candidates in slot order.
	while ( entry < entryEnd || overflow < hash->overflowCount )
	{
		bool takeEntry = overflow >= hash->overflowCount || ( entry < entryEnd && hash->entries[entry] < hash->overflow[overflow] );
		int32_t slot = takeEntry ? hash->entries[entry++] : hash->overflow[overflow++];

		const b3vWindEmitter* emitter = registry->emitters + slot;
		uint32_t flags = b3vEmitterFlags( emitter );
		if ( ( flags & B3V_EMITTER_ACTIVE ) == 0u || ( flags & requiredFlags ) != requiredFlags )
		{
			continue;
		}

		// A present box selects the inflow of the grid domain boundary.
		if ( presentBounds != NULL && ( flags & B3V_EMITTER_ANALYTIC_ONLY ) != 0u )
		{
			continue;
		}

		if ( ( flags & B3V_EMITTER_CALM_ZONE ) != 0u )
		{
			float weight = b3vWindEmitterWeight( emitter, localPosition, rangeScale );
			*calm *= 1.0f - b3vSaturate( weight * emitter->intensity );
			continue;
		}

		// Emitters that reach the grid are injected into it and must not enter a second time as inflow.
		if ( presentBounds != NULL && BoundsOverlap( b3vWindEmitterBounds( emitter, 1.0f ), *presentBounds ) )
		{
			continue;
		}

		if ( occluded && ( flags & B3V_EMITTER_IGNORE_OCCLUSION ) == 0u )
		{
			continue;
		}

		sum = b3Add( sum, b3vEvaluateWindEmitter( emitter, localPosition, time, rangeScale, SlotSeed( registry, slot ) ) );
	}

	return sum;
}

// Grid coupling

static float Component( b3Vec3 v, int32_t axis )
{
	return axis == 0 ? v.x : ( axis == 1 ? v.y : v.z );
}

// Inclusive range of lattice indices in [0, count) whose coordinate lies in [lower, upper].
static bool IndexRange( float lower, float upper, int32_t count, int32_t* first, int32_t* last )
{
	float a = ceilf( lower );
	float b = floorf( upper );
	if ( !( a <= b ) || !( b >= 0.0f ) || !( a <= (float)( count - 1 ) ) )
	{
		return false;
	}
	*first = (int32_t)b3vMaxFloat( a, 0.0f );
	*last = (int32_t)b3vMinFloat( b, (float)( count - 1 ) );
	return true;
}

static void InjectAxis( const b3vWindEmitter* emitter, uint32_t seed, b3AABB bounds, float* faces, int32_t axis,
						const uint8_t* cellFlags, const int32_t cellCounts[3], const int32_t originCell[3], float cellSize,
						float time, float couplingStep )
{
	int32_t dims[3];
	int32_t first[3];
	int32_t last[3];
	float offset[3];

	for ( int32_t i = 0; i < 3; ++i )
	{
		dims[i] = cellCounts[i] + ( i == axis ? 1 : 0 );
		offset[i] = i == axis ? 0.0f : 0.5f;
		float shift = (float)originCell[i] + offset[i];
		if ( IndexRange( Component( bounds.lowerBound, i ) / cellSize - shift, Component( bounds.upperBound, i ) / cellSize - shift,
						 dims[i], first + i, last + i ) == false )
		{
			return;
		}
	}

	bool calmZone = ( b3vEmitterFlags( emitter ) & B3V_EMITTER_CALM_ZONE ) != 0u;
	int32_t cellStride[3] = { 1, cellCounts[0], cellCounts[0] * cellCounts[1] };

	int32_t index[3];
	for ( index[2] = first[2]; index[2] <= last[2]; ++index[2] )
	{
		for ( index[1] = first[1]; index[1] <= last[1]; ++index[1] )
		{
			for ( index[0] = first[0]; index[0] <= last[0]; ++index[0] )
			{
				int32_t cell = index[0] + cellCounts[0] * ( index[1] + cellCounts[1] * index[2] );
				if ( index[axis] > 0 && ( cellFlags[cell - cellStride[axis]] & B3V_CELL_SOLID ) != 0u )
				{
					continue;
				}
				if ( index[axis] < cellCounts[axis] && ( cellFlags[cell] & B3V_CELL_SOLID ) != 0u )
				{
					continue;
				}

				b3Vec3 position = { ( (float)( originCell[0] + index[0] ) + offset[0] ) * cellSize,
									( (float)( originCell[1] + index[1] ) + offset[1] ) * cellSize,
									( (float)( originCell[2] + index[2] ) + offset[2] ) * cellSize };
				b3Vec3 q = b3InvRotateVector( emitter->rotation, b3Sub( position, emitter->position ) );
				float weight = LocalWeight( emitter, q, 1.0f );
				if ( !( weight > 0.0f ) )
				{
					continue;
				}

				int32_t face = index[0] + dims[0] * ( index[1] + dims[1] * index[2] );
				if ( calmZone )
				{
					faces[face] *= 1.0f - b3vSaturate( couplingStep * weight * emitter->intensity );
				}
				else
				{
					b3Vec3 velocity = EvaluateEmitterWithWeight( emitter, position, q, weight, time, seed );
					faces[face] += b3vSaturate( couplingStep * weight ) * ( Component( velocity, axis ) - faces[face] );
				}
			}
		}
	}
}

void b3vEmitterRegistry_Inject( const b3vEmitterRegistry* registry, float* const faces[3], const uint8_t* cellFlags,
								const int32_t cellCounts[3], const int32_t originCell[3], float cellSize, float time,
								float couplingStep )
{
	for ( int32_t slot = 0; slot < registry->capacity; ++slot )
	{
		const b3vWindEmitter* emitter = registry->emitters + slot;
		uint32_t flags = b3vEmitterFlags( emitter );
		if ( ( flags & B3V_EMITTER_ACTIVE ) == 0u || ( flags & B3V_EMITTER_ANALYTIC_ONLY ) != 0u )
		{
			continue;
		}

		b3AABB bounds = b3vWindEmitterBounds( emitter, 1.0f );
		for ( int32_t axis = 0; axis < 3; ++axis )
		{
			InjectAxis( emitter, SlotSeed( registry, slot ), bounds, faces[axis], axis, cellFlags, cellCounts, originCell,
						cellSize, time, couplingStep );
		}
	}
}

void b3vEmitterRegistry_FillView( const b3vEmitterRegistry* registry, b3vTurbulenceBufferView* view )
{
	view->emitters = registry->emitters;
	view->emitterSlotCount = registry->capacity;
	view->emitterBucketStart = registry->hash.bucketStart;
	view->emitterEntries = registry->hash.entries;
	view->emitterBucketCount = registry->hash.bucketCount;
	view->emitterCellSize = registry->hash.cellSize;
	view->emitterOverflow = registry->hash.overflow;
	view->emitterOverflowCount = registry->hash.overflowCount;
}

int32_t b3vEmitterRegistry_GetActiveCount( const b3vEmitterRegistry* registry )
{
	return registry->activeCount;
}

int32_t b3vEmitterRegistry_GetAnalyticOnlyCount( const b3vEmitterRegistry* registry )
{
	return registry->analyticOnlyCount;
}
