// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_geometry.h"
#include "vortexel_turbulence.h"

#define B3V_PHYSICS_HEADER 1

#define B3V_MAX_PARTICLE_VERTICES 16

/// Shape flag: eligible for wake-up overreaction.
#define B3V_SHAPE_THIN 0x00000001u

/// Particle flag bits.
#define B3V_PARTICLE_RESTING 0x0001u
#define B3V_PARTICLE_TERRAIN_CONTACT 0x0002u
#define B3V_PARTICLE_COLLIDER_CONTACT 0x0004u
#define B3V_PARTICLE_WOKEN 0x0008u
#define B3V_PARTICLE_NO_PARTICLE_COLLISION 0x0010u

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vPhysics b3vPhysics;

typedef enum b3vParticleShapeType
{
	b3v_particleTetra = 0,
	b3v_particleBox = 1,
	b3v_particleOctahedron = 2,
	b3v_particleTriPrism = 3,
	b3v_particleLeafQuad = 4,
	b3v_particleRock = 5,
	b3v_particleCustom = 6,
	b3v_particleSphere = 7,
	b3v_particleCapsule = 8,
	b3v_particleShapeTypeCount
} b3vParticleShapeType;

/// Convex particle shape centered on its vertex centroid. Unit mass. 236 bytes.
typedef struct b3vParticleShape
{
	b3Vec3 vertices[B3V_MAX_PARTICLE_VERTICES];
	int32_t vertexCount;
	/// b3vParticleShapeType.
	uint32_t type;
	float circumRadius;
	float inRadius;
	/// Diagonal inverse inertia in the local frame for unit mass.
	b3Vec3 invInertia;
	float friction;
	float restitution;
	/// Wind drag rate (1/s).
	float windResponse;
	/// B3V_SHAPE_* bits.
	uint32_t flags;
} b3vParticleShape;

B3V_STATIC_ASSERT( sizeof( b3vParticleShape ) == 236, "b3vParticleShape must be 236 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, vertices ) == 0, "b3vParticleShape layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, vertexCount ) == 192, "b3vParticleShape layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, type ) == 196, "b3vParticleShape layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, circumRadius ) == 200, "b3vParticleShape layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, inRadius ) == 204, "b3vParticleShape layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, invInertia ) == 208, "b3vParticleShape layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, friction ) == 220, "b3vParticleShape layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, restitution ) == 224, "b3vParticleShape layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, windResponse ) == 228, "b3vParticleShape layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticleShape, flags ) == 232, "b3vParticleShape layout" );

/// Particle state in anchor space. 64 bytes, GPU-uploadable.
typedef struct b3vParticle
{
	b3Vec3 position;
	/// Uniform scale applied to the shape.
	float scale;
	b3Quat rotation;
	b3Vec3 linearVelocity;
	/// Seconds spent below the sleep thresholds while touching. Negative is a wake cooldown.
	float restTime;
	b3Vec3 angularVelocity;
	uint16_t shapeIndex;
	/// B3V_PARTICLE_* bits.
	uint16_t flags;
} b3vParticle;

B3V_STATIC_ASSERT( sizeof( b3vParticle ) == 64, "b3vParticle must be 64 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, position ) == 0, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, scale ) == 12, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, rotation ) == 16, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, linearVelocity ) == 32, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, restTime ) == 44, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, angularVelocity ) == 48, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, shapeIndex ) == 60, "b3vParticle layout" );
B3V_STATIC_ASSERT( offsetof( b3vParticle, flags ) == 62, "b3vParticle layout" );

typedef struct b3vParticleDef
{
	b3Pos position;
	b3Quat rotation;
	b3Vec3 linearVelocity;
	b3Vec3 angularVelocity;
	float scale;
	/// Seconds until removal. Zero or negative lives until cleared.
	float lifetime;
	int32_t shapeIndex;
	uint32_t tag;
	/// Initial B3V_PARTICLE_NO_PARTICLE_COLLISION only; other bits are ignored.
	uint16_t flags;
	int32_t internalValue;
} b3vParticleDef;

typedef struct b3vPhysicsDef
{
	b3Pos anchor;
	/// Read-only terrain and colliders. May be NULL.
	const b3vGeometry* geometry;
	/// Read-only wind. May be NULL.
	const b3vTurbulence* turbulence;
	/// Default 10000.
	int32_t particleCapacity;
	/// Default 64.
	int32_t shapeCapacity;
	/// Default 2.
	int32_t subStepCount;
	/// Default (0, -10, 0).
	b3Vec3 gravity;
	/// Default (0, 1, 0).
	b3Vec3 upAxis;
	/// Defaults 0.05 and 0.1 (1/s).
	float linearDamping;
	float angularDamping;
	/// Extra angular damping while touching (rolling resistance). Default 2.0.
	float contactAngularDamping;
	/// Below this approach speed restitution is zero. Default 0.5 m/s.
	float restitutionThreshold;
	/// Fraction of penetration removed per substep. Default 0.8.
	float positionCorrection;
	/// Allowed penetration. Default 0.002 m.
	float linearSlop;
	/// Vertex impulse passes per contact. Default 2.
	int32_t contactIterations;
	/// Sleep thresholds. Defaults 0.05 m/s and 0.2 rad/s.
	float sleepLinearSpeed;
	float sleepAngularSpeed;
	/// Seconds below thresholds before resting. Default 0.5.
	float restDelay;
	/// Default true.
	bool enableParticleCollision;
	/// Defaults 0.2 and 0.5.
	float particleRestitution;
	float particlePushFactor;
	/// Wake-up overreaction. Defaults 2.5 m/s, 0.35, 12 rad/s, 0.5 s.
	float wakeWindThreshold;
	float wakeLiftScale;
	float wakeSpin;
	float wakeCooldown;
	/// Velocity change that wakes a resting particle. Default 0.2 m/s.
	float wakeImpulseThreshold;
	/// Particles below this anchor-space height along upAxis are removed. Default -1000.
	float killHeight;
	/// Defaults 50 m/s and 50 rad/s.
	float maxLinearSpeed;
	float maxAngularSpeed;
	/// Particle hash bucket count (power of two). Default 16384.
	int32_t particleBucketCount;
	/// Seed of the wake jitter.
	uint32_t seed;
	b3vTaskSystem taskSystem;
	int32_t internalValue;
} b3vPhysicsDef;

typedef struct b3vPhysicsBufferView
{
	const b3vParticle* particles;
	const uint32_t* tags;
	const float* lifetimes;
	int32_t particleCount;
	const b3vParticleShape* shapes;
	int32_t shapeCount;
} b3vPhysicsBufferView;

B3V_API b3vPhysicsDef b3vDefaultPhysicsDef( void );
B3V_API int64_t b3vComputePhysicsMemory( const b3vPhysicsDef* def );
B3V_API b3vPhysics* b3vPhysics_Create( const b3vPhysicsDef* def );
B3V_API void b3vPhysics_Destroy( b3vPhysics* physics );

/// Regular tetrahedron with the given circumradius.
B3V_API b3vParticleShape b3vMakeTetraShape( float circumRadius );
B3V_API b3vParticleShape b3vMakeBoxShape( b3Vec3 halfExtents );
B3V_API b3vParticleShape b3vMakeOctahedronShape( float radius );
/// Equilateral triangle of circumradius radius in the XZ plane, extruded along Y.
B3V_API b3vParticleShape b3vMakeTriPrismShape( float radius, float halfHeight );
/// Flat quad in the XZ plane. halfThickness only sets the insphere. Flagged thin.
B3V_API b3vParticleShape b3vMakeLeafQuadShape( float halfWidth, float halfLength, float halfThickness );
/// Icosahedron with deterministic radial jitter in [0.75, 1] * radius.
B3V_API b3vParticleShape b3vMakeRockShape( float radius, uint32_t seed );
B3V_API b3vParticleShape b3vMakeSphereShape( float radius );
B3V_API b3vParticleShape b3vMakeCapsuleShape( float radius, float halfHeight );

/// Welds points closer than weldEps (first occurrence wins). Writes up to capacity points and
/// returns the unique count, which may exceed capacity. Allocation-free and thread-safe; returns
/// -1 only when count exceeds 65536 and the unique count exceeds capacity + 256.
B3V_API int32_t b3vWeldVertices( const b3Vec3* points, int32_t count, float weldEps, b3Vec3* welded, int32_t capacity );

/// Custom convex shape from at most 16 unique points after welding. inRadiusOverride <= 0 estimates it.
/// Returns false when fewer than 4 or more than 16 unique points remain.
B3V_API bool b3vMakeCustomShape( const b3Vec3* points, int32_t count, float weldEps, float inRadiusOverride,
								 b3vParticleShape* shape );

/// Returns the shape index or -1 when full.
B3V_API int32_t b3vPhysics_AddShape( b3vPhysics* physics, const b3vParticleShape* shape );

B3V_API b3vParticleDef b3vDefaultParticleDef( void );

/// Spawns up to the remaining capacity. Returns the number spawned.
B3V_API int32_t b3vPhysics_Spawn( b3vPhysics* physics, const b3vParticleDef* defs, int32_t count );

/// Adds outward velocity speed * (1 - d / radius) and wakes particles within radius.
B3V_API void b3vPhysics_ApplyRadialImpulse( b3vPhysics* physics, b3Vec3 localCenter, float radius, float speed );

B3V_API void b3vPhysics_Clear( b3vPhysics* physics );
B3V_API void b3vPhysics_Step( b3vPhysics* physics, float timeStep );

/// 8-corner representative normal. Corner k = cx + 2 * cy + 4 * cz. Returns fallback when degenerate.
B3V_API b3Vec3 b3vComputeRepresentativeNormal( const float cornerDistances[8], b3Vec3 fallback );

B3V_API const b3vParticle* b3vPhysics_GetParticles( const b3vPhysics* physics, int32_t* count );
B3V_API b3vPhysicsBufferView b3vPhysics_GetBufferView( const b3vPhysics* physics );
B3V_API b3vPhysicsStats b3vPhysics_GetStats( const b3vPhysics* physics );
B3V_API b3Pos b3vPhysics_GetAnchor( const b3vPhysics* physics );
B3V_API void b3vPhysics_Draw( const b3vPhysics* physics, const b3vDebugDraw* draw );

#ifdef __cplusplus
}
#endif
