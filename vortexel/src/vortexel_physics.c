// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_geometry.h"
#include "box3d_vortexel/vortexel_physics.h"
#include "box3d_vortexel/vortexel_turbulence.h"

#include "vortexel_internal.h"

#include <string.h>

#define B3V_PHYSICS_MIN_RANGE 256
#define B3V_PHYSICS_MAX_PARTICLES ( 1 << 22 )
#define B3V_PHYSICS_MAX_SHAPES 65535
#define B3V_PHYSICS_MAX_BUCKETS ( 1 << 24 )
#define B3V_PHYSICS_MAX_SUBSTEPS 64
#define B3V_PHYSICS_MAX_ITERATIONS 64

/// Local candidate buffer. A longer candidate list falls back to a scan over all colliders.
#define B3V_PHYSICS_COLLIDER_CANDIDATES 64

/// A particle contact correction above this length wakes a resting particle.
#define B3V_PHYSICS_WAKE_CORRECTION 1.0e-4f

/// Settling of face contacts. A face supports the particle when this many vertices lie close to the plane,
/// measured as a fraction of the circumradius. The speed bands are multiples of the sleep thresholds and the
/// damping rate is in 1/s.
#define B3V_PHYSICS_SETTLE_VERTICES 3
#define B3V_PHYSICS_SETTLE_SUPPORT_BAND 0.1f
#define B3V_PHYSICS_SETTLE_LINEAR_BAND 2.0f
#define B3V_PHYSICS_SETTLE_ANGULAR_BAND 4.0f
#define B3V_PHYSICS_SETTLE_DAMPING 120.0f

/// A neighbor box spans at most 4 hash cells per axis after rounding.
#define B3V_PHYSICS_NEIGHBOR_BUCKETS 64

/// Overlapping neighbors resolved per sweep over the neighbor buckets.
#define B3V_PHYSICS_OVERLAP_BATCH 32

#define B3V_PARTICLE_CONTACT_MASK ( B3V_PARTICLE_TERRAIN_CONTACT | B3V_PARTICLE_COLLIDER_CONTACT )

typedef struct b3vPhysicsContactProxy
{
	float x;
	float y;
	float z;
	float signedRadius;
} b3vPhysicsContactProxy;

struct b3vPhysics
{
	b3vPhysicsDef def;
	b3vParticle* particles;
	/// Remaining seconds. Zero lives until cleared.
	float* lifetimes;
	uint32_t* tags;
	b3Vec3* deltaV;
	b3Vec3* deltaX;
	b3Vec3* windCache;
	b3vPhysicsContactProxy* proxies;
	int32_t* particleBucket;
	uint8_t* bucketHasAwake;
	b3vParticleShape* shapes;
	b3vSpatialHash hash;
	int32_t particleCount;
	int32_t shapeCount;
	float maxShapeInRadius;
	uint32_t stepCounter;
	b3vPhysicsStats stats;
};

typedef struct StepContext
{
	b3vPhysics* physics;
	const b3vDynamicCollider* colliders;
	int32_t colliderCount;
	float subStep;
	float invLinearDamp;
	float invAngularDamp;
	float gravityLength;
	bool hasMovingColliders;
	b3Vec3 movingMin;
	b3Vec3 movingMax;
} StepContext;

static bool IsFiniteVec3( b3Vec3 v )
{
	return isfinite( v.x ) && isfinite( v.y ) && isfinite( v.z );
}

static bool IsFinitePos( b3Pos p )
{
	return isfinite( p.x ) && isfinite( p.y ) && isfinite( p.z );
}

static bool IsNonNegative( float x )
{
	return isfinite( x ) && x >= 0.0f;
}

static bool IsPositive( float x )
{
	return isfinite( x ) && x > 0.0f;
}

// Definitions

b3vPhysicsDef b3vDefaultPhysicsDef( void )
{
	b3vPhysicsDef def;
	memset( &def, 0, sizeof( def ) );
	def.anchor = b3Pos_zero;
	def.particleCapacity = 10000;
	def.shapeCapacity = 64;
	def.subStepCount = 2;
	def.gravity = ( b3Vec3 ){ 0.0f, -10.0f, 0.0f };
	def.upAxis = ( b3Vec3 ){ 0.0f, 1.0f, 0.0f };
	def.linearDamping = 0.05f;
	def.angularDamping = 0.1f;
	def.contactAngularDamping = 2.0f;
	def.restitutionThreshold = 0.5f;
	def.positionCorrection = 0.8f;
	def.linearSlop = 0.002f;
	def.contactIterations = 2;
	def.sleepLinearSpeed = 0.05f;
	def.sleepAngularSpeed = 0.2f;
	def.restDelay = 0.5f;
	def.enableParticleCollision = true;
	def.particleRestitution = 0.2f;
	def.particlePushFactor = 0.5f;
	def.wakeWindThreshold = 2.5f;
	def.wakeLiftScale = 0.35f;
	def.wakeSpin = 12.0f;
	def.wakeCooldown = 0.5f;
	def.wakeImpulseThreshold = 0.2f;
	def.killHeight = -1000.0f;
	def.maxLinearSpeed = 50.0f;
	def.maxAngularSpeed = 50.0f;
	def.particleBucketCount = 16384;
	def.seed = 0xC0FFEEu;
	def.taskSystem = b3vDefaultTaskSystem();
	def.internalValue = B3V_SECRET_COOKIE;
	return def;
}

static bool IsValidDef( const b3vPhysicsDef* def )
{
	if ( def == NULL || def->internalValue != B3V_SECRET_COOKIE )
	{
		return false;
	}

	bool counts = def->particleCapacity >= 1 && def->particleCapacity <= B3V_PHYSICS_MAX_PARTICLES &&
				  def->shapeCapacity >= 1 && def->shapeCapacity <= B3V_PHYSICS_MAX_SHAPES && def->subStepCount >= 1 &&
				  def->subStepCount <= B3V_PHYSICS_MAX_SUBSTEPS && def->contactIterations >= 1 &&
				  def->contactIterations <= B3V_PHYSICS_MAX_ITERATIONS && def->particleBucketCount >= 1 &&
				  def->particleBucketCount <= B3V_PHYSICS_MAX_BUCKETS &&
				  ( def->particleBucketCount & ( def->particleBucketCount - 1 ) ) == 0 && def->taskSystem.workerCount >= 1 &&
				  def->taskSystem.workerCount <= B3V_MAX_WORKERS;

	bool frame = IsFinitePos( def->anchor ) && IsFiniteVec3( def->gravity ) && IsFiniteVec3( def->upAxis ) &&
				 b3LengthSquared( def->upAxis ) > 1.0e-12f && !isnan( def->killHeight );

	bool contact = IsNonNegative( def->linearDamping ) && IsNonNegative( def->angularDamping ) &&
				   IsNonNegative( def->contactAngularDamping ) && IsNonNegative( def->restitutionThreshold ) &&
				   IsNonNegative( def->positionCorrection ) && def->positionCorrection <= 1.0f &&
				   IsNonNegative( def->linearSlop ) && IsNonNegative( def->particleRestitution ) &&
				   IsNonNegative( def->particlePushFactor );

	bool motion = IsNonNegative( def->sleepLinearSpeed ) && IsNonNegative( def->sleepAngularSpeed ) &&
				  IsNonNegative( def->restDelay ) && IsPositive( def->wakeWindThreshold ) &&
				  IsNonNegative( def->wakeLiftScale ) && IsNonNegative( def->wakeSpin ) && IsNonNegative( def->wakeCooldown ) &&
				  IsNonNegative( def->wakeImpulseThreshold ) && IsPositive( def->maxLinearSpeed ) &&
				  IsPositive( def->maxAngularSpeed );

	return counts && frame && contact && motion;
}

static int64_t ArrayBytes( int32_t count, size_t stride )
{
	return b3vAlignedSize( (int64_t)count * (int64_t)stride );
}

int64_t b3vComputePhysicsMemory( const b3vPhysicsDef* def )
{
	if ( IsValidDef( def ) == false )
	{
		return -1;
	}

	int32_t p = def->particleCapacity;
	int64_t total = b3vAlignedSize( (int64_t)sizeof( b3vPhysics ) );
	total += ArrayBytes( p, sizeof( b3vParticle ) );
	total += ArrayBytes( p, sizeof( float ) );
	total += ArrayBytes( p, sizeof( uint32_t ) );
	total += 3 * ArrayBytes( p, sizeof( b3Vec3 ) );
	total += ArrayBytes( p, sizeof( b3vPhysicsContactProxy ) );
	total += ArrayBytes( p, sizeof( int32_t ) );
	total += ArrayBytes( def->particleBucketCount, sizeof( uint8_t ) );
	total += ArrayBytes( def->shapeCapacity, sizeof( b3vParticleShape ) );
	total += b3vSpatialHash_ComputeMemory( def->particleBucketCount, p, 1, 1 );
	return total;
}

// Lifetime

b3vPhysics* b3vPhysics_Create( const b3vPhysicsDef* def )
{
	B3V_ASSERT( def != NULL && def->internalValue == B3V_SECRET_COOKIE );
	if ( IsValidDef( def ) == false )
	{
		B3V_ASSERT( false );
		return NULL;
	}

	b3vPhysics* physics = (b3vPhysics*)b3vAllocZeroed( sizeof( b3vPhysics ) );
	if ( physics == NULL )
	{
		return NULL;
	}

	physics->def = *def;
	physics->def.upAxis = b3Normalize( def->upAxis );

	size_t p = (size_t)def->particleCapacity;
	physics->particles = (b3vParticle*)b3vAllocZeroed( p * sizeof( b3vParticle ) );
	physics->lifetimes = (float*)b3vAllocZeroed( p * sizeof( float ) );
	physics->tags = (uint32_t*)b3vAllocZeroed( p * sizeof( uint32_t ) );
	physics->deltaV = (b3Vec3*)b3vAllocZeroed( p * sizeof( b3Vec3 ) );
	physics->deltaX = (b3Vec3*)b3vAllocZeroed( p * sizeof( b3Vec3 ) );
	physics->windCache = (b3Vec3*)b3vAllocZeroed( p * sizeof( b3Vec3 ) );
	physics->proxies = (b3vPhysicsContactProxy*)b3vAllocZeroed( p * sizeof( b3vPhysicsContactProxy ) );
	physics->particleBucket = (int32_t*)b3vAllocZeroed( p * sizeof( int32_t ) );
	physics->bucketHasAwake = (uint8_t*)b3vAllocZeroed( (size_t)def->particleBucketCount * sizeof( uint8_t ) );
	physics->shapes = (b3vParticleShape*)b3vAllocZeroed( (size_t)def->shapeCapacity * sizeof( b3vParticleShape ) );

	// The cell size is replaced before every build.
	bool hashCreated =
		b3vSpatialHash_Create( &physics->hash, 1.0f, def->particleBucketCount, def->particleCapacity, 1, 1 );

	if ( physics->particles == NULL || physics->lifetimes == NULL || physics->tags == NULL || physics->deltaV == NULL ||
		 physics->deltaX == NULL || physics->windCache == NULL || physics->proxies == NULL ||
		 physics->particleBucket == NULL || physics->bucketHasAwake == NULL || physics->shapes == NULL ||
		 hashCreated == false )
	{
		b3vPhysics_Destroy( physics );
		return NULL;
	}

	return physics;
}

void b3vPhysics_Destroy( b3vPhysics* physics )
{
	if ( physics == NULL )
	{
		return;
	}

	size_t p = (size_t)physics->def.particleCapacity;
	b3vFree( physics->particles, p * sizeof( b3vParticle ) );
	b3vFree( physics->lifetimes, p * sizeof( float ) );
	b3vFree( physics->tags, p * sizeof( uint32_t ) );
	b3vFree( physics->deltaV, p * sizeof( b3Vec3 ) );
	b3vFree( physics->deltaX, p * sizeof( b3Vec3 ) );
	b3vFree( physics->windCache, p * sizeof( b3Vec3 ) );
	b3vFree( physics->proxies, p * sizeof( b3vPhysicsContactProxy ) );
	b3vFree( physics->particleBucket, p * sizeof( int32_t ) );
	b3vFree( physics->bucketHasAwake, (size_t)physics->def.particleBucketCount * sizeof( uint8_t ) );
	b3vFree( physics->shapes, (size_t)physics->def.shapeCapacity * sizeof( b3vParticleShape ) );
	b3vSpatialHash_Destroy( &physics->hash );
	b3vFree( physics, sizeof( b3vPhysics ) );
}

// Shapes and particles

static bool HasValidVertexCount( const b3vParticleShape* shape )
{
	switch ( shape->type )
	{
		case b3v_particleSphere:
			return shape->vertexCount == 0;

		case b3v_particleCapsule:
			return shape->vertexCount == 2;

		default:
			return shape->vertexCount >= 1 && shape->vertexCount <= B3V_MAX_PARTICLE_VERTICES;
	}
}

static bool IsValidShape( const b3vParticleShape* shape )
{
	if ( HasValidVertexCount( shape ) == false )
	{
		return false;
	}

	for ( int32_t i = 0; i < shape->vertexCount; ++i )
	{
		if ( IsFiniteVec3( shape->vertices[i] ) == false )
		{
			return false;
		}
	}

	return IsNonNegative( shape->circumRadius ) && IsNonNegative( shape->inRadius ) && IsFiniteVec3( shape->invInertia ) &&
		   IsNonNegative( shape->friction ) && IsNonNegative( shape->restitution ) && IsNonNegative( shape->windResponse );
}

int32_t b3vPhysics_AddShape( b3vPhysics* physics, const b3vParticleShape* shape )
{
	if ( physics == NULL || shape == NULL || physics->shapeCount >= physics->def.shapeCapacity )
	{
		return -1;
	}

	if ( IsValidShape( shape ) == false )
	{
		b3vLog( "b3vPhysics_AddShape: invalid shape" );
		return -1;
	}

	int32_t index = physics->shapeCount;
	physics->shapes[index] = *shape;
	physics->maxShapeInRadius = b3vMaxFloat( physics->maxShapeInRadius, shape->inRadius );
	physics->shapeCount += 1;
	return index;
}

b3vParticleDef b3vDefaultParticleDef( void )
{
	b3vParticleDef def;
	memset( &def, 0, sizeof( def ) );
	def.position = b3Pos_zero;
	def.rotation = b3Quat_identity;
	def.scale = 1.0f;
	def.internalValue = B3V_SECRET_COOKIE;
	return def;
}

static bool IsValidParticleDef( const b3vPhysics* physics, const b3vParticleDef* def )
{
	return def->internalValue == B3V_SECRET_COOKIE && def->shapeIndex >= 0 && def->shapeIndex < physics->shapeCount &&
		   IsPositive( def->scale ) && IsFinitePos( def->position ) && IsFiniteVec3( def->rotation.v ) &&
		   isfinite( def->rotation.s ) && IsFiniteVec3( def->linearVelocity ) && IsFiniteVec3( def->angularVelocity ) &&
		   !isnan( def->lifetime );
}

int32_t b3vPhysics_Spawn( b3vPhysics* physics, const b3vParticleDef* defs, int32_t count )
{
	if ( physics == NULL || defs == NULL )
	{
		return 0;
	}

	int32_t spawned = 0;
	for ( int32_t i = 0; i < count && physics->particleCount < physics->def.particleCapacity; ++i )
	{
		const b3vParticleDef* def = defs + i;
		B3V_ASSERT( def->internalValue == B3V_SECRET_COOKIE );
		if ( IsValidParticleDef( physics, def ) == false )
		{
			b3vLog( "b3vPhysics_Spawn: skipped invalid definition %d", i );
			continue;
		}

		b3Quat rotation = def->rotation;
		bool degenerate = b3DotQuat( rotation, rotation ) < 1.0e-12f;

		int32_t index = physics->particleCount;
		b3vParticle* particle = physics->particles + index;
		memset( particle, 0, sizeof( *particle ) );
		particle->position = b3vToLocal( physics->def.anchor, def->position );
		particle->scale = def->scale;
		particle->rotation = degenerate ? b3Quat_identity : b3NormalizeQuat( rotation );
		particle->linearVelocity = def->linearVelocity;
		particle->angularVelocity = def->angularVelocity;
		particle->shapeIndex = (uint16_t)def->shapeIndex;
		particle->flags = (uint16_t)( def->flags & B3V_PARTICLE_NO_PARTICLE_COLLISION );
		physics->lifetimes[index] = def->lifetime > 0.0f ? def->lifetime : 0.0f;
		physics->tags[index] = def->tag;

		physics->particleCount += 1;
		spawned += 1;
	}

	return spawned;
}

static void ClearFlags( b3vParticle* particle, uint32_t bits )
{
	particle->flags = (uint16_t)( particle->flags & ~bits );
}

static void SetFlags( b3vParticle* particle, uint32_t bits )
{
	particle->flags = (uint16_t)( particle->flags | bits );
}

// Ends the resting state. A running wake cooldown stays in place.
static void WakeParticle( b3vParticle* particle )
{
	if ( ( particle->flags & B3V_PARTICLE_RESTING ) == 0 )
	{
		return;
	}

	ClearFlags( particle, B3V_PARTICLE_RESTING );
	SetFlags( particle, B3V_PARTICLE_WOKEN );
	particle->restTime = b3vMinFloat( particle->restTime, 0.0f );
}

void b3vPhysics_ApplyRadialImpulse( b3vPhysics* physics, b3Vec3 localCenter, float radius, float speed )
{
	if ( physics == NULL || !( radius > 0.0f ) )
	{
		return;
	}

	for ( int32_t i = 0; i < physics->particleCount; ++i )
	{
		b3vParticle* particle = physics->particles + i;
		b3Vec3 offset = b3Sub( particle->position, localCenter );
		float distance = b3Length( offset );
		if ( !( distance < radius ) )
		{
			continue;
		}

		b3Vec3 direction = distance > 1.0e-6f ? b3MulSV( 1.0f / distance, offset ) : physics->def.upAxis;
		particle->linearVelocity = b3MulAdd( particle->linearVelocity, speed * ( 1.0f - distance / radius ), direction );
		WakeParticle( particle );
	}
}

void b3vPhysics_Clear( b3vPhysics* physics )
{
	if ( physics == NULL )
	{
		return;
	}

	physics->particleCount = 0;
	memset( &physics->stats, 0, sizeof( physics->stats ) );
}

// Contacts

b3Vec3 b3vComputeRepresentativeNormal( const float cornerDistances[8], b3Vec3 fallback )
{
	b3Vec3 g = b3Vec3_zero;
	for ( int32_t k = 0; k < 8; ++k )
	{
		float d = cornerDistances[k];
		g.x += ( k & 1 ) != 0 ? d : -d;
		g.y += ( k & 2 ) != 0 ? d : -d;
		g.z += ( k & 4 ) != 0 ? d : -d;
	}

	float lengthSquared = b3Dot( g, g );
	if ( !( lengthSquared >= 1.0e-12f ) )
	{
		return fallback;
	}

	return b3MulSV( 1.0f / sqrtf( lengthSquared ), g );
}

static float TrilinearDistance( const b3vSdfCell* cell )
{
	b3Vec3 f = cell->fraction;
	float d = 0.0f;
	for ( int32_t k = 0; k < 8; ++k )
	{
		float wx = ( k & 1 ) != 0 ? f.x : 1.0f - f.x;
		float wy = ( k & 2 ) != 0 ? f.y : 1.0f - f.y;
		float wz = ( k & 4 ) != 0 ? f.z : 1.0f - f.z;
		d += wx * wy * wz * cell->distances[k];
	}
	return d;
}

static b3Vec3 ApplyInverseInertia( b3Quat q, b3Vec3 invInertia, b3Vec3 v )
{
	return b3RotateVector( q, b3Mul( invInertia, b3InvRotateVector( q, v ) ) );
}

// Inverse effective mass of a unit mass particle at lever arm r along a unit direction.
static float EffectiveInverseMass( const b3vParticle* particle, const b3vParticleShape* shape, b3Vec3 r, b3Vec3 direction )
{
	b3Vec3 angular = ApplyInverseInertia( particle->rotation, shape->invInertia, b3Cross( r, direction ) );
	return 1.0f + b3Dot( direction, b3Cross( angular, r ) );
}

static void ApplyImpulse( b3vParticle* particle, const b3vParticleShape* shape, b3Vec3 impulse, b3Vec3 r )
{
	particle->linearVelocity = b3Add( particle->linearVelocity, impulse );
	b3Vec3 delta = ApplyInverseInertia( particle->rotation, shape->invInertia, b3Cross( r, impulse ) );
	particle->angularVelocity = b3Add( particle->angularVelocity, delta );
}

static b3Vec3 PointVelocity( const b3vParticle* particle, b3Vec3 r, b3Vec3 surfaceVelocity )
{
	b3Vec3 u = b3Add( particle->linearVelocity, b3Cross( particle->angularVelocity, r ) );
	return b3Sub( u, surfaceVelocity );
}

// The vertex passes leave a rocking residual on small debris that rests on a face, which would keep it awake.
// Inside the settle band that residual spin and normal velocity are damped. Sliding stays up to friction, and
// an edge or corner contact that is far from a face stays free to tip over.
static void SettleFaceContact( const b3vPhysicsDef* def, b3vParticle* particle, b3Vec3 n, float subStep )
{
	float vn = b3Dot( particle->linearVelocity, n );
	if ( !( fabsf( vn ) < B3V_PHYSICS_SETTLE_LINEAR_BAND * def->sleepLinearSpeed ) ||
		 !( b3Length( particle->angularVelocity ) < B3V_PHYSICS_SETTLE_ANGULAR_BAND * def->sleepAngularSpeed ) )
	{
		return;
	}

	float damping = 1.0f / ( 1.0f + subStep * B3V_PHYSICS_SETTLE_DAMPING );
	particle->linearVelocity = b3MulAdd( particle->linearVelocity, ( damping - 1.0f ) * vn, n );
	particle->angularVelocity = b3MulSV( damping, particle->angularVelocity );
}

static int32_t ContactPointCount( const b3vParticleShape* shape )
{
	return shape->type == (uint32_t)b3v_particleSphere ? 1 : shape->vertexCount;
}

static b3Vec3 ContactArm( const b3vParticle* particle, const b3vParticleShape* shape, b3Vec3 n, int32_t k )
{
	float radius = shape->inRadius * particle->scale;
	if ( shape->type == (uint32_t)b3v_particleSphere )
	{
		return b3MulSV( -radius, n );
	}

	b3Vec3 r = b3RotateVector( particle->rotation, b3MulSV( particle->scale, shape->vertices[k] ) );
	return shape->type == (uint32_t)b3v_particleCapsule ? b3MulSub( r, radius, n ) : r;
}

static int32_t SettleSupportCount( const b3vParticleShape* shape )
{
	switch ( shape->type )
	{
		case b3v_particleSphere:
			return 1;

		case b3v_particleCapsule:
			return 2;

		default:
			return B3V_PHYSICS_SETTLE_VERTICES;
	}
}

static void SolvePlaneContact( const b3vPhysicsDef* def, b3vParticle* particle, const b3vParticleShape* shape, b3Vec3 n,
							   float centerDistance, const b3vDynamicCollider* collider, float subStep )
{
	b3Vec3 arms[B3V_MAX_PARTICLE_VERTICES];
	b3Vec3 surfaceVelocities[B3V_MAX_PARTICLE_VERTICES];
	int32_t contactCount = 0;
	int32_t supportCount = 0;
	float minSeparation = 0.0f;
	float supportSeparation = def->linearSlop + B3V_PHYSICS_SETTLE_SUPPORT_BAND * shape->circumRadius * particle->scale;

	int32_t pointCount = ContactPointCount( shape );
	for ( int32_t k = 0; k < pointCount; ++k )
	{
		b3Vec3 r = ContactArm( particle, shape, n, k );
		float separation = b3Dot( n, r ) + centerDistance;
		supportCount += separation < supportSeparation ? 1 : 0;
		if ( separation >= def->linearSlop )
		{
			continue;
		}

		arms[contactCount] = r;
		surfaceVelocities[contactCount] =
			collider != NULL ? b3vColliderPointVelocity( collider, b3Add( particle->position, r ) ) : b3Vec3_zero;
		minSeparation = b3vMinFloat( minSeparation, separation );
		contactCount += 1;
	}

	for ( int32_t iteration = 0; iteration < def->contactIterations; ++iteration )
	{
		for ( int32_t k = 0; k < contactCount; ++k )
		{
			b3Vec3 r = arms[k];
			float vn = b3Dot( PointVelocity( particle, r, surfaceVelocities[k] ), n );
			if ( !( vn < 0.0f ) )
			{
				continue;
			}

			float restitution = -vn > def->restitutionThreshold ? shape->restitution : 0.0f;
			float lambda = -( 1.0f + restitution ) * vn / EffectiveInverseMass( particle, shape, r, n );
			ApplyImpulse( particle, shape, b3MulSV( lambda, n ), r );

			// Coulomb friction at the same vertex
			b3Vec3 u = PointVelocity( particle, r, surfaceVelocities[k] );
			b3Vec3 ut = b3MulSub( u, b3Dot( u, n ), n );
			float slip = b3Length( ut );
			if ( slip > 1.0e-6f )
			{
				b3Vec3 t = b3MulSV( 1.0f / slip, ut );
				float lambdaT = b3vMaxFloat( -slip / EffectiveInverseMass( particle, shape, r, t ), -shape->friction * lambda );
				ApplyImpulse( particle, shape, b3MulSV( lambdaT, t ), r );
			}
		}
	}

	if ( minSeparation < -def->linearSlop )
	{
		float correction = ( -minSeparation - def->linearSlop ) * def->positionCorrection;
		particle->position = b3MulAdd( particle->position, correction, n );
	}

	float damping = 1.0f / ( 1.0f + subStep * def->contactAngularDamping );
	particle->angularVelocity = b3MulSV( damping, particle->angularVelocity );

	// A moving collider keeps driving its particles, so only static surfaces settle them.
	bool still = collider == NULL || ( b3LengthSquared( collider->linearVelocity ) == 0.0f &&
									   b3LengthSquared( collider->angularVelocity ) == 0.0f );
	if ( still && contactCount > 0 && supportCount >= SettleSupportCount( shape ) )
	{
		SettleFaceContact( def, particle, n, subStep );
	}
}

static void SolveTerrainContact( const b3vPhysics* physics, b3vParticle* particle, float subStep )
{
	const b3vParticleShape* shape = physics->shapes + particle->shapeIndex;
	b3vSdfCell cell;
	b3vGeometry_SampleSdfCell( physics->def.geometry, particle->position, &cell );
	if ( cell.allocated == false )
	{
		return;
	}

	float distance = TrilinearDistance( &cell );

	// Circumsphere early out
	if ( distance - shape->circumRadius * particle->scale > 0.0f )
	{
		return;
	}

	b3Vec3 n = b3vComputeRepresentativeNormal( cell.distances, physics->def.upAxis );
	SolvePlaneContact( &physics->def, particle, shape, n, distance, NULL, subStep );
	SetFlags( particle, B3V_PARTICLE_TERRAIN_CONTACT );
}

static void SolveColliderContact( const StepContext* context, b3vParticle* particle,
								  const b3vDynamicCollider* collider )
{
	if ( ( collider->flags & B3V_COLLIDER_PUSHES_PARTICLES ) == 0 )
	{
		return;
	}

	// A resting particle only reacts to colliders that move.
	bool resting = ( particle->flags & B3V_PARTICLE_RESTING ) != 0;
	if ( resting && b3LengthSquared( collider->linearVelocity ) == 0.0f &&
		 b3LengthSquared( collider->angularVelocity ) == 0.0f )
	{
		return;
	}

	const b3vPhysics* physics = context->physics;
	const b3vParticleShape* shape = physics->shapes + particle->shapeIndex;
	b3Vec3 n;
	float distance = b3vColliderSignedDistance( collider, particle->position, &n );
	if ( distance - shape->circumRadius * particle->scale > 0.0f )
	{
		return;
	}

	b3Vec3 before = particle->linearVelocity;
	SolvePlaneContact( &physics->def, particle, shape, n, distance, collider, context->subStep );
	SetFlags( particle, B3V_PARTICLE_COLLIDER_CONTACT );
	if ( b3Distance( particle->linearVelocity, before ) > physics->def.wakeImpulseThreshold )
	{
		WakeParticle( particle );
	}
}

static void SolveColliderContacts( const StepContext* context, b3vParticle* particle )
{
	const b3vGeometry* geometry = context->physics->def.geometry;
	int32_t candidates[B3V_PHYSICS_COLLIDER_CANDIDATES];
	const b3vParticleShape* shape = context->physics->shapes + particle->shapeIndex;
	float radius = shape->circumRadius * particle->scale;
	b3Vec3 extent = { radius, radius, radius };
	b3AABB bounds = { b3Sub( particle->position, extent ), b3Add( particle->position, extent ) };
	int32_t total = b3vGeometry_QueryCollidersInAABB( geometry, bounds, candidates, B3V_PHYSICS_COLLIDER_CANDIDATES );

	if ( total <= B3V_PHYSICS_COLLIDER_CANDIDATES )
	{
		for ( int32_t c = 0; c < total; ++c )
		{
			B3V_ASSERT( 0 <= candidates[c] && candidates[c] < context->colliderCount );
			SolveColliderContact( context, particle, context->colliders + candidates[c] );
		}
		return;
	}

	// The buffer cannot hold every candidate, so every collider is tested in the same ascending order.
	int32_t allCount = 0;
	const b3vDynamicCollider* all = b3vGeometry_GetColliders( geometry, &allCount );
	for ( int32_t i = 0; i < allCount; ++i )
	{
		SolveColliderContact( context, particle, all + i );
	}
}

// Passes

static void WindTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const StepContext* context = (const StepContext*)taskContext;
	b3vPhysics* physics = context->physics;

	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		b3vParticle* particle = physics->particles + i;
		ClearFlags( particle, B3V_PARTICLE_WOKEN );
		physics->windCache[i] = physics->def.turbulence != NULL
									? b3vTurbulence_SampleWind( physics->def.turbulence, particle->position )
									: b3Vec3_zero;
	}
}

static b3Vec3 ClampLength( b3Vec3 v, float maxLength )
{
	float lengthSquared = b3LengthSquared( v );
	if ( lengthSquared > maxLength * maxLength )
	{
		return b3MulSV( maxLength / sqrtf( lengthSquared ), v );
	}
	return v;
}

// The grid wind cannot slip under a flat resting leaf, so this intentional exaggeration flips it instead.
static void ApplyWakeOverreaction( const b3vPhysics* physics, b3vParticle* particle, int32_t index )
{
	const b3vPhysicsDef* def = &physics->def;
	b3Vec3 relative = b3Sub( physics->windCache[index], particle->linearVelocity );
	float speed = b3Length( relative );
	if ( !( speed > def->wakeWindThreshold ) )
	{
		return;
	}

	float strength = b3vMinFloat( 1.0f, ( speed - def->wakeWindThreshold ) / def->wakeWindThreshold + 0.5f );
	b3Vec3 up = def->upAxis;
	b3Vec3 horizontal = b3MulSub( relative, b3Dot( relative, up ), up );
	float horizontalLength = b3Length( horizontal );
	b3Vec3 axis = horizontalLength > 1.0e-6f ? b3MulSV( 1.0f / horizontalLength, b3Cross( up, horizontal ) )
											 : b3RotateVector( particle->rotation, b3Vec3_axisX );

	uint32_t hash = b3vHashCombine( b3vHashCombine( def->seed, (uint32_t)index ), physics->stepCounter );
	float jitter = 0.8f + 0.4f * (float)( hash >> 8 ) * ( 1.0f / 16777216.0f );

	particle->angularVelocity = b3MulAdd( particle->angularVelocity, def->wakeSpin * strength * jitter, axis );
	particle->linearVelocity = b3MulAdd( particle->linearVelocity, def->wakeLiftScale * speed * strength, up );
	ClearFlags( particle, B3V_PARTICLE_RESTING );
	SetFlags( particle, B3V_PARTICLE_WOKEN );
	particle->restTime = -def->wakeCooldown;
}

static float WakeJitter( const b3vPhysics* physics, int32_t index, uint32_t salt )
{
	uint32_t hash = b3vHashCombine( b3vHashCombine( physics->def.seed ^ salt, (uint32_t)index ), physics->stepCounter );
	return (float)( hash >> 8 ) * ( 1.0f / 16777216.0f );
}

static b3Vec3 HorizontalPart( b3Vec3 v, b3Vec3 up )
{
	return b3MulSub( v, b3Dot( v, up ), up );
}

static void ApplyWindWake( const StepContext* context, const b3vParticleShape* shape, b3vParticle* particle, int32_t index )
{
	const b3vPhysics* physics = context->physics;
	const b3vPhysicsDef* def = &physics->def;
	b3Vec3 relative = b3Sub( physics->windCache[index], particle->linearVelocity );
	float speed = b3Length( relative );
	float drive = shape->windResponse / particle->scale * speed;
	float grip = shape->friction * context->gravityLength;
	if ( !( drive > grip ) || !( speed > 1.0e-6f ) )
	{
		return;
	}

	float strength = b3vMinFloat( 1.0f, ( drive - grip ) / b3vMaxFloat( grip, 1.0e-6f ) + 0.5f );
	b3Vec3 up = def->upAxis;
	b3Vec3 horizontal = HorizontalPart( relative, up );
	float horizontalLength = b3Length( horizontal );
	b3Vec3 direction = horizontalLength > 1.0e-6f ? b3MulSV( 1.0f / horizontalLength, horizontal ) : b3Vec3_zero;
	b3Vec3 axis = horizontalLength > 1.0e-6f ? b3Cross( up, direction ) : b3RotateVector( particle->rotation, b3Vec3_axisX );
	float jitter = 0.8f + 0.4f * WakeJitter( physics, index, 0u );

	b3Vec3 v = b3MulAdd( particle->linearVelocity, 0.1f * speed * strength, direction );
	v = b3MulAdd( v, 0.25f * def->wakeLiftScale * speed * strength, up );
	particle->linearVelocity = ClampLength( v, def->maxLinearSpeed );
	particle->angularVelocity =
		ClampLength( b3MulAdd( particle->angularVelocity, 0.25f * def->wakeSpin * strength * jitter, axis ), def->maxAngularSpeed );
	ClearFlags( particle, B3V_PARTICLE_RESTING );
	SetFlags( particle, B3V_PARTICLE_WOKEN );
	particle->restTime = -def->wakeCooldown;
}

static b3Vec3 ThinAirAcceleration( const StepContext* context, const b3vParticle* particle, int32_t index, b3Vec3 relative,
								   b3Vec3* angularAcceleration )
{
	const b3vPhysics* physics = context->physics;
	const b3vPhysicsDef* def = &physics->def;
	b3Vec3 up = def->upAxis;
	b3Vec3 horizontal = HorizontalPart( relative, up );
	float windSpeed = b3Length( horizontal );
	*angularAcceleration = b3Vec3_zero;
	if ( !( windSpeed > 1.0e-6f ) )
	{
		return b3Vec3_zero;
	}

	float descent = b3vMaxFloat( 0.0f, -b3Dot( particle->linearVelocity, up ) );
	float glide = b3vMinFloat( def->wakeLiftScale * windSpeed * descent, 0.5f * context->gravityLength );

	b3Vec3 direction = b3MulSV( 1.0f / windSpeed, horizontal );
	b3Vec3 pitch = b3Cross( up, direction );
	float a = 2.0f * WakeJitter( physics, index, 0x9E3779B9u ) - 1.0f;
	float b = 2.0f * WakeJitter( physics, index, 0x85EBCA6Bu ) - 1.0f;
	float flutter = 0.5f * def->wakeSpin * windSpeed;
	*angularAcceleration = b3MulSV( flutter, b3Add( b3MulSV( a, pitch ), b3MulSV( b, direction ) ) );
	return b3MulSV( glide, up );
}

static void IntegrateVelocity( const StepContext* context, b3vParticle* particle, int32_t index, float subStep )
{
	const b3vPhysics* physics = context->physics;
	const b3vPhysicsDef* def = &physics->def;
	const b3vParticleShape* shape = physics->shapes + particle->shapeIndex;
	bool resting = ( particle->flags & B3V_PARTICLE_RESTING ) != 0;
	// Contact state of the previous substep
	bool touching = ( particle->flags & B3V_PARTICLE_CONTACT_MASK ) != 0;

	if ( resting == false )
	{
		float drag = shape->windResponse / particle->scale;
		b3Vec3 relative = b3Sub( physics->windCache[index], particle->linearVelocity );
		b3Vec3 acceleration = b3MulAdd( def->gravity, drag, relative );
		b3Vec3 angularAcceleration = b3Vec3_zero;
		if ( ( shape->flags & B3V_SHAPE_THIN ) != 0 && touching == false )
		{
			acceleration = b3Add( acceleration, ThinAirAcceleration( context, particle, index, relative, &angularAcceleration ) );
		}
		b3Vec3 v = b3MulAdd( particle->linearVelocity, subStep, acceleration );
		v = b3MulSV( context->invLinearDamp, v );
		b3Vec3 w = b3MulAdd( particle->angularVelocity, subStep, angularAcceleration );
		w = b3MulSV( context->invAngularDamp, w );
		particle->linearVelocity = ClampLength( v, def->maxLinearSpeed );
		particle->angularVelocity = ClampLength( w, def->maxAngularSpeed );
	}

	if ( particle->restTime < 0.0f )
	{
		particle->restTime = b3vMinFloat( 0.0f, particle->restTime + subStep );
	}

	if ( ( shape->flags & B3V_SHAPE_THIN ) != 0 && ( resting || touching ) && particle->restTime >= 0.0f )
	{
		ApplyWakeOverreaction( physics, particle, index );
	}
	else if ( ( shape->flags & B3V_SHAPE_THIN ) == 0 && resting && particle->restTime >= 0.0f )
	{
		ApplyWindWake( context, shape, particle, index );
	}
}

// Passes A to D only touch the particle itself, so they share one parallel loop.
static void IntegrateTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const StepContext* context = (const StepContext*)taskContext;
	b3vPhysics* physics = context->physics;
	float h = context->subStep;

	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		b3vParticle* particle = physics->particles + i;
		IntegrateVelocity( context, particle, i, h );

		bool awake = ( particle->flags & B3V_PARTICLE_RESTING ) == 0;
		if ( awake )
		{
			ClearFlags( particle, B3V_PARTICLE_CONTACT_MASK );
			particle->position = b3MulAdd( particle->position, h, particle->linearVelocity );
			particle->rotation = b3vIntegrateRotation( particle->rotation, particle->angularVelocity, h );

			if ( physics->def.geometry != NULL )
			{
				SolveTerrainContact( physics, particle, h );
			}
			if ( context->colliderCount > 0 )
			{
				SolveColliderContacts( context, particle );
			}
		}
		else if ( context->hasMovingColliders )
		{
			float r = physics->shapes[particle->shapeIndex].circumRadius * particle->scale;
			b3Vec3 p = particle->position;
			if ( p.x + r >= context->movingMin.x && p.x - r <= context->movingMax.x &&
				 p.y + r >= context->movingMin.y && p.y - r <= context->movingMax.y &&
				 p.z + r >= context->movingMin.z && p.z - r <= context->movingMax.z )
			{
				SolveColliderContacts( context, particle );
			}
		}
	}
}

static float PackSignedRadius( float radius, bool resting )
{
	uint32_t bits = 0u;
	memcpy( &bits, &radius, sizeof( bits ) );
	if ( resting )
	{
		bits |= 0x80000000u;
	}
	else
	{
		bits &= 0x7FFFFFFFu;
	}
	float out = 0.0f;
	memcpy( &out, &bits, sizeof( out ) );
	return out;
}

static bool IsSignedNegative( float value )
{
	uint32_t bits = 0u;
	memcpy( &bits, &value, sizeof( bits ) );
	return ( bits & 0x80000000u ) != 0u;
}

static void PrepareHashTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const StepContext* context = (const StepContext*)taskContext;
	b3vPhysics* physics = context->physics;
	const b3vParticle* particles = physics->particles;
	const b3vParticleShape* shapes = physics->shapes;
	const b3vSpatialHash* hash = &physics->hash;
	b3vPhysicsContactProxy* proxies = physics->proxies;
	int32_t* particleBucket = physics->particleBucket;

	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		const b3vParticle* particle = particles + i;
		bool skip = ( particle->flags & B3V_PARTICLE_NO_PARTICLE_COLLISION ) != 0;
		float radius = shapes[particle->shapeIndex].inRadius * particle->scale;
		proxies[i].x = particle->position.x;
		proxies[i].y = particle->position.y;
		proxies[i].z = particle->position.z;
		proxies[i].signedRadius = PackSignedRadius( radius, ( particle->flags & B3V_PARTICLE_RESTING ) != 0 );
		particleBucket[i] = skip ? -1 : b3vSpatialHash_BucketOf( hash, particle->position );
	}
}

// Keeps the smallest overlapping neighbor indices above afterIndex in ascending order.
static int32_t CollectOverlaps( const b3vPhysics* physics, int32_t index, const int32_t* buckets, int32_t bucketCount,
								int32_t afterIndex, int32_t* overlaps )
{
	const b3vSpatialHash* hash = &physics->hash;
	const b3vPhysicsContactProxy selfProxy = physics->proxies[index];
	float radius = fabsf( selfProxy.signedRadius );
	bool selfResting = IsSignedNegative( selfProxy.signedRadius );
	const b3vPhysicsContactProxy* proxies = physics->proxies;
	const uint8_t* bucketHasAwake = physics->bucketHasAwake;
	int32_t count = 0;

	for ( int32_t b = 0; b < bucketCount; ++b )
	{
		int32_t bucket = buckets[b];
		if ( selfResting && bucketHasAwake[bucket] == 0u )
		{
			continue;
		}
		int32_t end = hash->bucketStart[bucket + 1];
		for ( int32_t e = hash->bucketStart[bucket]; e < end; ++e )
		{
			int32_t j = hash->entries[e];
			if ( j == index || j <= afterIndex || ( count == B3V_PHYSICS_OVERLAP_BATCH && j > overlaps[count - 1] ) )
			{
				continue;
			}

			const b3vPhysicsContactProxy other = proxies[j];
			if ( selfResting && IsSignedNegative( other.signedRadius ) )
			{
				continue;
			}

			float sum = radius + fabsf( other.signedRadius );
			float dx = selfProxy.x - other.x;
			float dy = selfProxy.y - other.y;
			float dz = selfProxy.z - other.z;
			if ( !( dx * dx + dy * dy + dz * dz < sum * sum ) )
			{
				continue;
			}

			// Sorted insertion. A full batch drops its largest index.
			int32_t slot = count < B3V_PHYSICS_OVERLAP_BATCH ? count : count - 1;
			while ( slot > 0 && overlaps[slot - 1] > j )
			{
				overlaps[slot] = overlaps[slot - 1];
				--slot;
			}
			overlaps[slot] = j;
			count = b3vMinInt( count + 1, B3V_PHYSICS_OVERLAP_BATCH );
		}
	}

	return count;
}

// Jacobi accumulation: only the entries of particle index are written.
static void GatherParticleContacts( b3vPhysics* physics, int32_t index )
{
	const b3vPhysicsDef* def = &physics->def;
	const b3vParticle* particle = physics->particles + index;
	b3Vec3 dv = b3Vec3_zero;
	b3Vec3 dx = b3Vec3_zero;

	if ( ( particle->flags & B3V_PARTICLE_NO_PARTICLE_COLLISION ) == 0 )
	{
		b3vPhysicsContactProxy selfProxy = physics->proxies[index];
		float radius = fabsf( selfProxy.signedRadius );
		float reach = radius + 0.5f * physics->hash.cellSize;
		b3Vec3 extent = { reach, reach, reach };
		b3AABB box = { b3Sub( particle->position, extent ), b3Add( particle->position, extent ) };

		int32_t buckets[B3V_PHYSICS_NEIGHBOR_BUCKETS];
		int32_t bucketCount = b3vSpatialHash_CollectBuckets( &physics->hash, box, buckets, B3V_PHYSICS_NEIGHBOR_BUCKETS );
		if ( IsSignedNegative( selfProxy.signedRadius ) )
		{
			bool anyAwake = false;
			for ( int32_t b = 0; b < bucketCount; ++b )
			{
				if ( physics->bucketHasAwake[buckets[b]] != 0u )
				{
					anyAwake = true;
					break;
				}
			}
			if ( anyAwake == false )
			{
				physics->deltaV[index] = dv;
				physics->deltaX[index] = dx;
				return;
			}
		}

		int32_t overlaps[B3V_PHYSICS_OVERLAP_BATCH];
		int32_t afterIndex = -1;
		int32_t count = B3V_PHYSICS_OVERLAP_BATCH;
		while ( count == B3V_PHYSICS_OVERLAP_BATCH )
		{
			count = CollectOverlaps( physics, index, buckets, bucketCount, afterIndex, overlaps );
			for ( int32_t k = 0; k < count; ++k )
			{
				int32_t j = overlaps[k];
				const b3vParticle* other = physics->particles + j;
				float sum = radius + fabsf( physics->proxies[j].signedRadius );
				b3Vec3 d = b3Sub( particle->position, other->position );
				float distance = b3Length( d );
				b3Vec3 n;
				if ( distance > 1.0e-6f )
				{
					n = b3MulSV( 1.0f / distance, d );
				}
				else
				{
					n = index < j ? def->upAxis : b3Neg( def->upAxis );
				}

				float vn = b3Dot( b3Sub( particle->linearVelocity, other->linearVelocity ), n );
				if ( vn < 0.0f )
				{
					// Equal unit masses share the impulse.
					dv = b3MulAdd( dv, -( 1.0f + def->particleRestitution ) * 0.5f * vn, n );
				}
				dx = b3MulAdd( dx, 0.5f * ( sum - distance ) * def->particlePushFactor, n );
			}

			if ( count > 0 )
			{
				afterIndex = overlaps[count - 1];
			}
		}
	}

	physics->deltaV[index] = dv;
	physics->deltaX[index] = dx;
}

static void GatherTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const StepContext* context = (const StepContext*)taskContext;
	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		GatherParticleContacts( context->physics, i );
	}
}

static void ApplyTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const StepContext* context = (const StepContext*)taskContext;
	b3vPhysics* physics = context->physics;
	float wakeImpSq = physics->def.wakeImpulseThreshold * physics->def.wakeImpulseThreshold;
	float wakeCorrSq = B3V_PHYSICS_WAKE_CORRECTION * B3V_PHYSICS_WAKE_CORRECTION;

	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		b3vParticle* particle = physics->particles + i;

		// Only resting particles react here. Awake particles keep their rest time and settle while pushed.
		if ( ( particle->flags & B3V_PARTICLE_RESTING ) != 0 )
		{
			// Smaller pushes are absorbed whole, because a resting particle has no terrain contact to undo them.
			if ( !( b3LengthSquared( physics->deltaV[i] ) > wakeImpSq ||
					b3LengthSquared( physics->deltaX[i] ) > wakeCorrSq ) )
			{
				continue;
			}

			// A woken particle integrates again, so the next substep resolves its terrain contact.
			WakeParticle( particle );
		}

		particle->linearVelocity = b3Add( particle->linearVelocity, physics->deltaV[i] );
		particle->position = b3Add( particle->position, physics->deltaX[i] );
	}
}

static void SolveParticleContacts( StepContext* context )
{
	b3vPhysics* physics = context->physics;
	int32_t count = physics->particleCount;

	float maxScale = 0.0f;
	for ( int32_t i = 0; i < count; ++i )
	{
		maxScale = b3vMaxFloat( maxScale, physics->particles[i].scale );
	}

	float cellSize = 2.0f * physics->maxShapeInRadius * maxScale;
	if ( !( cellSize > 1.0e-6f ) || !isfinite( cellSize ) )
	{
		memset( physics->deltaV, 0, (size_t)count * sizeof( b3Vec3 ) );
		memset( physics->deltaX, 0, (size_t)count * sizeof( b3Vec3 ) );
		return;
	}

	physics->hash.cellSize = cellSize;
	physics->hash.inverseCellSize = 1.0f / cellSize;

	b3vRunParallelFor( &physics->def.taskSystem, PrepareHashTask, count, B3V_PHYSICS_MIN_RANGE, context );

	b3vSpatialHash* hash = &physics->hash;
	memset( hash->bucketStart, 0, (size_t)( hash->bucketCount + 1 ) * sizeof( int32_t ) );
	memset( physics->bucketHasAwake, 0, (size_t)hash->bucketCount * sizeof( uint8_t ) );
	hash->entryCount = 0;
	hash->overflowCount = 0;
	hash->droppedCount = 0;

	int32_t hashed = b3vMinInt( count, hash->entryCapacity );
	for ( int32_t i = hashed; i < count; ++i )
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

	int32_t inserted = 0;
	for ( int32_t i = 0; i < hashed; ++i )
	{
		int32_t bucket = physics->particleBucket[i];
		if ( bucket >= 0 )
		{
			hash->bucketStart[bucket + 1] += 1;
			if ( !IsSignedNegative( physics->proxies[i].signedRadius ) )
			{
				physics->bucketHasAwake[bucket] = 1u;
			}
			inserted += 1;
		}
	}

	for ( int32_t b = 0; b < hash->bucketCount; ++b )
	{
		hash->bucketStart[b + 1] += hash->bucketStart[b];
		hash->bucketCursor[b] = hash->bucketStart[b];
	}

	for ( int32_t i = 0; i < hashed; ++i )
	{
		int32_t bucket = physics->particleBucket[i];
		if ( bucket >= 0 )
		{
			hash->entries[hash->bucketCursor[bucket]++] = i;
		}
	}

	hash->entryCount = inserted;

	b3vRunParallelFor( &physics->def.taskSystem, GatherTask, count, B3V_PHYSICS_MIN_RANGE, context );
	b3vRunParallelFor( &physics->def.taskSystem, ApplyTask, count, B3V_PHYSICS_MIN_RANGE, context );
}

static void RestTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const StepContext* context = (const StepContext*)taskContext;
	b3vPhysics* physics = context->physics;
	const b3vPhysicsDef* def = &physics->def;
	float sleepLinSq = def->sleepLinearSpeed * def->sleepLinearSpeed;
	float sleepAngSq = def->sleepAngularSpeed * def->sleepAngularSpeed;

	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		b3vParticle* particle = physics->particles + i;
		bool touching = ( particle->flags & B3V_PARTICLE_CONTACT_MASK ) != 0;
		bool slow = b3LengthSquared( particle->linearVelocity ) < sleepLinSq &&
					b3LengthSquared( particle->angularVelocity ) < sleepAngSq;

		if ( touching && slow )
		{
			if ( particle->restTime >= 0.0f )
			{
				particle->restTime += context->subStep;
			}
		}
		else if ( particle->restTime > 0.0f )
		{
			particle->restTime = 0.0f;
		}

		if ( touching && particle->restTime >= def->restDelay )
		{
			SetFlags( particle, B3V_PARTICLE_RESTING );
		}

		// Pushes below the wake threshold are absorbed, so a resting particle never stores velocity.
		if ( ( particle->flags & B3V_PARTICLE_RESTING ) != 0 )
		{
			particle->linearVelocity = b3Vec3_zero;
			particle->angularVelocity = b3Vec3_zero;
		}
	}
}

// Serial swap-remove in ascending index order, so removals are deterministic.
static int32_t RemoveDeadParticles( b3vPhysics* physics, float timeStep )
{
	int32_t removed = 0;
	int32_t i = 0;
	while ( i < physics->particleCount )
	{
		bool dead = false;
		if ( physics->lifetimes[i] > 0.0f )
		{
			physics->lifetimes[i] -= timeStep;
			dead = !( physics->lifetimes[i] > 0.0f );
		}

		b3Vec3 position = physics->particles[i].position;
		if ( IsFiniteVec3( position ) == false || b3Dot( position, physics->def.upAxis ) < physics->def.killHeight )
		{
			dead = true;
		}

		if ( dead == false )
		{
			++i;
			continue;
		}

		// The particle moved into this slot is still unprocessed, so the index stays.
		int32_t last = physics->particleCount - 1;
		if ( i != last )
		{
			physics->particles[i] = physics->particles[last];
			physics->lifetimes[i] = physics->lifetimes[last];
			physics->tags[i] = physics->tags[last];
		}
		physics->particleCount = last;
		removed += 1;
	}

	return removed;
}

void b3vPhysics_Step( b3vPhysics* physics, float timeStep )
{
	if ( physics == NULL || !( timeStep > 0.0f ) || !isfinite( timeStep ) )
	{
		return;
	}

	uint64_t ticks = b3GetTicks();
	physics->stepCounter += 1;

	const b3vTaskSystem* taskSystem = &physics->def.taskSystem;
	StepContext context = { 0 };
	context.physics = physics;
	context.subStep = timeStep / (float)physics->def.subStepCount;
	context.invLinearDamp = 1.0f / ( 1.0f + context.subStep * physics->def.linearDamping );
	context.invAngularDamp = 1.0f / ( 1.0f + context.subStep * physics->def.angularDamping );
	context.gravityLength = b3Length( physics->def.gravity );
	if ( physics->def.geometry != NULL )
	{
		context.colliders = b3vGeometry_GetColliders( physics->def.geometry, &context.colliderCount );
		b3Vec3 mMin = { FLT_MAX, FLT_MAX, FLT_MAX };
		b3Vec3 mMax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
		for ( int32_t i = 0; i < context.colliderCount; ++i )
		{
			const b3vDynamicCollider* col = context.colliders + i;
			if ( ( col->flags & B3V_COLLIDER_PUSHES_PARTICLES ) == 0u )
			{
				continue;
			}
			if ( b3LengthSquared( col->linearVelocity ) == 0.0f && b3LengthSquared( col->angularVelocity ) == 0.0f )
			{
				continue;
			}
			float reach = fabsf( col->halfExtents.x ) + fabsf( col->halfExtents.y ) + fabsf( col->halfExtents.z ) + 0.01f;
			b3Vec3 ext = { reach, reach, reach };
			mMin = b3Min( mMin, b3Sub( col->center, ext ) );
			mMax = b3Max( mMax, b3Add( col->center, ext ) );
			context.hasMovingColliders = true;
		}
		context.movingMin = mMin;
		context.movingMax = mMax;
	}

	int32_t count = physics->particleCount;
	bool collide = physics->def.enableParticleCollision && count > 1;
	b3vRunParallelFor( taskSystem, WindTask, count, B3V_PHYSICS_MIN_RANGE, &context );

	for ( int32_t s = 0; s < physics->def.subStepCount; ++s )
	{
		b3vRunParallelFor( taskSystem, IntegrateTask, count, B3V_PHYSICS_MIN_RANGE, &context );
		if ( collide )
		{
			SolveParticleContacts( &context );
		}
		b3vRunParallelFor( taskSystem, RestTask, count, B3V_PHYSICS_MIN_RANGE, &context );
	}

	// Particles touched by another particle in the last substep, counted before removal reorders them.
	int32_t particleContacts = 0;
	for ( int32_t i = 0; collide && i < count; ++i )
	{
		if ( b3LengthSquared( physics->deltaX[i] ) > 0.0f || b3LengthSquared( physics->deltaV[i] ) > 0.0f )
		{
			particleContacts += 1;
		}
	}

	b3vPhysicsStats stats = { 0 };
	stats.particleContacts = particleContacts;
	stats.removedCount = RemoveDeadParticles( physics, timeStep );

	for ( int32_t i = 0; i < physics->particleCount; ++i )
	{
		uint32_t flags = physics->particles[i].flags;
		stats.restingCount += ( flags & B3V_PARTICLE_RESTING ) != 0 ? 1 : 0;
		stats.terrainContacts += ( flags & B3V_PARTICLE_TERRAIN_CONTACT ) != 0 ? 1 : 0;
		stats.colliderContacts += ( flags & B3V_PARTICLE_COLLIDER_CONTACT ) != 0 ? 1 : 0;
		stats.wakeUps += ( flags & B3V_PARTICLE_WOKEN ) != 0 ? 1 : 0;
	}

	stats.stepMilliseconds = b3GetMilliseconds( ticks );
	physics->stats = stats;
}

// Queries

const b3vParticle* b3vPhysics_GetParticles( const b3vPhysics* physics, int32_t* count )
{
	if ( count != NULL )
	{
		*count = physics != NULL ? physics->particleCount : 0;
	}
	return physics != NULL ? physics->particles : NULL;
}

b3vPhysicsBufferView b3vPhysics_GetBufferView( const b3vPhysics* physics )
{
	b3vPhysicsBufferView view = { 0 };
	if ( physics == NULL )
	{
		return view;
	}

	view.particles = physics->particles;
	view.tags = physics->tags;
	view.lifetimes = physics->lifetimes;
	view.particleCount = physics->particleCount;
	view.shapes = physics->shapes;
	view.shapeCount = physics->shapeCount;
	return view;
}

b3vPhysicsStats b3vPhysics_GetStats( const b3vPhysics* physics )
{
	b3vPhysicsStats stats = { 0 };
	if ( physics == NULL )
	{
		return stats;
	}

	stats = physics->stats;
	stats.particleCount = physics->particleCount;
	stats.byteCount = b3vComputePhysicsMemory( &physics->def );
	return stats;
}

b3Pos b3vPhysics_GetAnchor( const b3vPhysics* physics )
{
	return physics != NULL ? physics->def.anchor : b3Pos_zero;
}

// Debug draw

static bool DrawRoundParticle( const b3vPhysics* physics, const b3vParticle* particle, uint32_t color,
							   const b3vDebugDraw* draw )
{
	const b3vParticleShape* shape = physics->shapes + particle->shapeIndex;
	float radius = shape->inRadius * particle->scale;
	if ( shape->type == (uint32_t)b3v_particleSphere && draw->drawSphereFcn != NULL )
	{
		draw->drawSphereFcn( b3vToWorld( physics->def.anchor, particle->position ), radius, color, draw->context );
		return true;
	}

	if ( shape->type == (uint32_t)b3v_particleCapsule && draw->drawCapsuleFcn != NULL )
	{
		b3Vec3 p1 = b3Add( particle->position,
						   b3RotateVector( particle->rotation, b3MulSV( particle->scale, shape->vertices[0] ) ) );
		b3Vec3 p2 = b3Add( particle->position,
						   b3RotateVector( particle->rotation, b3MulSV( particle->scale, shape->vertices[1] ) ) );
		draw->drawCapsuleFcn( b3vToWorld( physics->def.anchor, p1 ), b3vToWorld( physics->def.anchor, p2 ), radius, color,
							  draw->context );
		return true;
	}
	return false;
}

static bool DrawParticle( const b3vPhysics* physics, const b3vParticle* particle, const b3vDebugDraw* draw )
{
	const b3vParticleShape* shape = physics->shapes + particle->shapeIndex;
	uint32_t color = ( particle->flags & B3V_PARTICLE_RESTING ) != 0 ? 0x806A50u : 0xC0A080u;

	if ( DrawRoundParticle( physics, particle, color, draw ) )
	{
		return true;
	}

	if ( draw->drawBoxFcn == NULL )
	{
		if ( draw->drawPointFcn == NULL )
		{
			return false;
		}
		draw->drawPointFcn( b3vToWorld( physics->def.anchor, particle->position ), 4.0f, color, draw->context );
		return true;
	}

	b3Vec3 lower = shape->vertexCount > 0 ? shape->vertices[0] : b3Vec3_zero;
	b3Vec3 upper = lower;
	for ( int32_t k = 1; k < shape->vertexCount; ++k )
	{
		lower = b3Min( lower, shape->vertices[k] );
		upper = b3Max( upper, shape->vertices[k] );
	}

	bool round = shape->type == (uint32_t)b3v_particleSphere || shape->type == (uint32_t)b3v_particleCapsule;
	float pad = round ? shape->inRadius : 0.0f;
	b3Vec3 padding = { pad, pad, pad };
	lower = b3Sub( lower, padding );
	upper = b3Add( upper, padding );

	b3Vec3 offset = b3RotateVector( particle->rotation, b3MulSV( 0.5f * particle->scale, b3Add( lower, upper ) ) );
	b3Pos center = b3vToWorld( physics->def.anchor, b3Add( particle->position, offset ) );
	b3Vec3 halfExtents = b3MulSV( 0.5f * particle->scale, b3Sub( upper, lower ) );
	draw->drawBoxFcn( center, particle->rotation, halfExtents, color, draw->context );
	return true;
}

void b3vPhysics_Draw( const b3vPhysics* physics, const b3vDebugDraw* draw )
{
	if ( physics == NULL || draw == NULL )
	{
		return;
	}

	bool shapes = ( draw->flags & B3V_DRAW_PARTICLES ) != 0 &&
				  ( draw->drawBoxFcn != NULL || draw->drawPointFcn != NULL || draw->drawSphereFcn != NULL ||
					draw->drawCapsuleFcn != NULL );
	bool contacts = ( draw->flags & B3V_DRAW_PARTICLE_CONTACTS ) != 0 && draw->drawPointFcn != NULL;
	if ( shapes == false && contacts == false )
	{
		return;
	}

	b3Vec3 cullCenter = b3vToLocal( physics->def.anchor, draw->cullCenter );
	float cullSquared = draw->cullRadius * draw->cullRadius;
	int32_t primitives = 0;

	for ( int32_t i = 0; i < physics->particleCount && primitives < draw->maxPrimitives; ++i )
	{
		const b3vParticle* particle = physics->particles + i;
		if ( b3DistanceSquared( particle->position, cullCenter ) > cullSquared )
		{
			continue;
		}

		if ( shapes && DrawParticle( physics, particle, draw ) )
		{
			primitives += 1;
		}

		if ( contacts && ( particle->flags & B3V_PARTICLE_CONTACT_MASK ) != 0 && primitives < draw->maxPrimitives )
		{
			draw->drawPointFcn( b3vToWorld( physics->def.anchor, particle->position ), 6.0f, 0xFF00FFu, draw->context );
			primitives += 1;
		}
	}
}
