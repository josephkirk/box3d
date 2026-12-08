// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_base.h"

#define B3V_TYPES_HEADER 1

#ifdef __cplusplus
extern "C" {
#endif

/// Module enable flags for b3vSystemDef::moduleFlags.
typedef enum b3vModuleFlags
{
	b3v_moduleGeometry = 0x00000001,
	b3v_moduleTurbulence = 0x00000002,
	b3v_moduleThermal = 0x00000004,
	b3v_modulePhysics = 0x00000008,
	b3v_moduleAll = 0x0000000F,
} b3vModuleFlags;

#define B3V_MIB ( (int64_t)1048576 )

/// Per-module memory ceilings checked when a system is created.
typedef struct b3vMemoryLimits
{
	int64_t geometryBytes;
	int64_t turbulenceBytes;
	int64_t thermalBytes;
	int64_t physicsBytes;
	/// The total must stay strictly below this value.
	int64_t totalBytes;
} b3vMemoryLimits;

/// 65, 15, 5, 10 and 100 MiB.
B3V_API b3vMemoryLimits b3vDefaultMemoryLimits( void );

/// Exact byte counts allocated by each module (module object included).
typedef struct b3vMemoryBudget
{
	int64_t geometryBytes;
	int64_t turbulenceBytes;
	int64_t thermalBytes;
	int64_t physicsBytes;
	/// Bridge and system scratch.
	int64_t systemBytes;
	int64_t totalBytes;
} b3vMemoryBudget;

/// Source triangle in anchor space. Front face is counter-clockwise: normal = cross(b - a, c - a).
typedef struct b3vTriangle
{
	b3Vec3 a;
	b3Vec3 b;
	b3Vec3 c;
} b3vTriangle;

B3V_STATIC_ASSERT( sizeof( b3vTriangle ) == 36, "b3vTriangle must be 36 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vTriangle, a ) == 0, "b3vTriangle layout" );
B3V_STATIC_ASSERT( offsetof( b3vTriangle, b ) == 12, "b3vTriangle layout" );
B3V_STATIC_ASSERT( offsetof( b3vTriangle, c ) == 24, "b3vTriangle layout" );

/// Resumable position inside the triangle set of one provider query. Zero-initialize to start a set.
typedef struct b3vTriangleCursor
{
	/// Provider-defined resume state. All zero means the start of the set.
	uint64_t state[4];
	/// Provider-defined revision of the source set. 0 before the first call, never 0 afterwards.
	uint64_t sourceRevision;
	/// In: work units the provider may spend on resumable extraction and validation in this call.
	int32_t workBudget;
	/// Out: work units spent in this call, never more than workBudget (excludes atomic one-time region-start broadphase/sort).
	int32_t workSpent;
	/// Out: true once every triangle of the set has been written.
	bool done;
} b3vTriangleCursor;

B3V_STATIC_ASSERT( sizeof( b3vTriangleCursor ) == 56, "b3vTriangleCursor must be 56 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vTriangleCursor, state ) == 0, "b3vTriangleCursor layout" );
B3V_STATIC_ASSERT( offsetof( b3vTriangleCursor, sourceRevision ) == 32, "b3vTriangleCursor layout" );
B3V_STATIC_ASSERT( offsetof( b3vTriangleCursor, workBudget ) == 40, "b3vTriangleCursor layout" );
B3V_STATIC_ASSERT( offsetof( b3vTriangleCursor, workSpent ) == 44, "b3vTriangleCursor layout" );
B3V_STATIC_ASSERT( offsetof( b3vTriangleCursor, done ) == 48, "b3vTriangleCursor layout" );

/// Writes the next triangles of the deterministic set overlapping localBounds (anchor space), starting
/// where cursor stopped, and returns the number written (0 to capacity). The provider stops when
/// capacity triangles are written, when cursor->workBudget is spent, or at the end of the set (then it
/// sets cursor->done). Each call recomputes the source revision; when it differs from a nonzero
/// cursor->sourceRevision, the provider restarts the set from its beginning and stores the new revision.
/// Resumable extraction and resume validation are bounded by cursor->workBudget; one-time atomic
/// broadphase/sort/start-fingerprint setup (when starting a fresh region with workBudget >= 1) is exempt
/// and charged as 1 flat unit. When the budget cannot cover setup plus forward progress, it writes nothing,
/// sets workSpent to 0 and leaves the cursor unchanged (a stalled call; standalone callers must raise budget).
typedef int32_t b3vTriangleProviderFcn( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles,
										int32_t capacity, void* context );

/// Returns the wind velocity at an anchor-space position.
typedef b3Vec3 b3vWindSampleFcn( b3Vec3 localPosition, void* context );

/// Bit layout of b3vPackedTriRef::subdiv. See DESIGN_SPEC section 8.1.
#define B3V_TRIREF_DEPTH_MASK 0x0000000Fu
#define B3V_TRIREF_PATH_SHIFT 4u
#define B3V_TRIREF_PATH_MASK 0x0FFFFFF0u
#define B3V_TRIREF_FLAGS_SHIFT 28u
#define B3V_TRIREF_FLAGS_MASK 0xF0000000u
#define B3V_MAX_SUBDIV_DEPTH 12

/// Child codes of a 4-way midpoint subdivision.
#define B3V_TRI_CHILD_CORNER_A 0u
#define B3V_TRI_CHILD_CORNER_B 1u
#define B3V_TRI_CHILD_CORNER_C 2u
#define B3V_TRI_CHILD_CENTER 3u

/// Reference to a source triangle or one of its subdivided descendants. 8 bytes, no vertices.
typedef struct b3vPackedTriRef
{
	/// Index into the Geometry triangle staging buffer.
	uint32_t triIndex;
	/// Bits 0-3 depth, bits 4-27 quadtree path (2 bits per level), bits 28-31 reserved (zero).
	uint32_t subdiv;
} b3vPackedTriRef;

B3V_STATIC_ASSERT( sizeof( b3vPackedTriRef ) == 8, "b3vPackedTriRef must be 8 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vPackedTriRef, triIndex ) == 0, "b3vPackedTriRef layout" );
B3V_STATIC_ASSERT( offsetof( b3vPackedTriRef, subdiv ) == 4, "b3vPackedTriRef layout" );

B3V_INLINE b3vPackedTriRef b3vMakeRootTriRef( uint32_t triIndex )
{
	b3vPackedTriRef ref;
	ref.triIndex = triIndex;
	ref.subdiv = 0u;
	return ref;
}

B3V_INLINE uint32_t b3vTriRefDepth( b3vPackedTriRef ref )
{
	return ref.subdiv & B3V_TRIREF_DEPTH_MASK;
}

/// Child code at level in [1, depth].
B3V_INLINE uint32_t b3vTriRefChildCode( b3vPackedTriRef ref, uint32_t level )
{
	return ( ref.subdiv >> ( B3V_TRIREF_PATH_SHIFT + 2u * ( level - 1u ) ) ) & 3u;
}

/// Appends one subdivision level. The parent depth must be below B3V_MAX_SUBDIV_DEPTH.
B3V_INLINE b3vPackedTriRef b3vTriRefChild( b3vPackedTriRef parent, uint32_t childCode )
{
	uint32_t depth = parent.subdiv & B3V_TRIREF_DEPTH_MASK;
	B3V_ASSERT( depth < (uint32_t)B3V_MAX_SUBDIV_DEPTH && childCode < 4u );
	b3vPackedTriRef child;
	child.triIndex = parent.triIndex;
	child.subdiv = ( parent.subdiv & ~B3V_TRIREF_DEPTH_MASK ) | ( childCode << ( B3V_TRIREF_PATH_SHIFT + 2u * depth ) ) |
				   ( depth + 1u );
	return child;
}

/// 64-bit view for GPU upload: low word triIndex, high word subdiv.
B3V_INLINE uint64_t b3vTriRefToU64( b3vPackedTriRef ref )
{
	return (uint64_t)ref.triIndex | ( (uint64_t)ref.subdiv << 32 );
}

B3V_INLINE b3vPackedTriRef b3vTriRefFromU64( uint64_t bits )
{
	b3vPackedTriRef ref;
	ref.triIndex = (uint32_t)( bits & 0xFFFFFFFFull );
	ref.subdiv = (uint32_t)( bits >> 32 );
	return ref;
}

/// Wind emitter primitive shape.
typedef enum b3vWindShape
{
	b3v_windSphere = 0,
	b3v_windBox = 1,
	b3v_windCone = 2,
	b3v_windCylinder = 3,
	b3v_windShapeCount
} b3vWindShape;

/// Emitter strength falloff over normalized distance.
typedef enum b3vFalloffCurve
{
	b3v_falloffConstant = 0,
	b3v_falloffLinear = 1,
	b3v_falloffSmooth = 2,
	b3v_falloffPower = 3,
	b3v_falloffCurveCount
} b3vFalloffCurve;

/// Emitter flags stored in bits 16-23 of b3vWindEmitter::packedBits.
#define B3V_EMITTER_ACTIVE 0x01u
/// Scales atmospheric wind down inside the emitter instead of adding velocity.
#define B3V_EMITTER_CALM_ZONE 0x02u
/// Never injected into the fluid grid; always added analytically at sample time.
#define B3V_EMITTER_ANALYTIC_ONLY 0x04u
/// Skips the Geometry occlusion factor in analytic evaluation.
#define B3V_EMITTER_IGNORE_OCCLUSION 0x08u

#define B3V_EMITTER_SHAPE_SHIFT 0u
#define B3V_EMITTER_FALLOFF_SHIFT 8u
#define B3V_EMITTER_FLAGS_SHIFT 16u
#define B3V_EMITTER_BYTE_MASK 0xFFu

/// GPU-uploadable wind emitter record. 80 bytes. Anchor space.
/// Local frame: rotation maps local axes to anchor space; local +Y is the emitter axis.
typedef struct b3vWindEmitter
{
	/// Sphere/box/cylinder center, or cone apex.
	b3Vec3 position;
	/// Sphere radius, cylinder radius, cone radius at its far end.
	float radius;
	b3Quat rotation;
	/// Box half extents. Cylinder: y is half height. Cone: y is length along +Y.
	b3Vec3 halfExtents;
	/// Speed along local +Y (meters per second).
	float axialSpeed;
	/// Speed away from the center (sphere, box) or the axis (cone, cylinder). Negative pulls inward.
	float radialSpeed;
	/// Tangential speed counter-clockwise about local +Y.
	float swirlSpeed;
	/// Noise amplitude relative to the local speed, in [0, 1].
	float turbulence;
	/// Noise spatial frequency (1 / meters).
	float turbulenceFrequency;
	/// Normalized distance where falloff starts, in [0, 1).
	float innerFraction;
	/// Exponent for b3v_falloffPower.
	float falloffExponent;
	/// Overall multiplier, animated by the game for fades.
	float intensity;
	/// Bits 0-7 shape, 8-15 falloff curve, 16-23 flags, 24-31 reserved (zero).
	uint32_t packedBits;
} b3vWindEmitter;

B3V_STATIC_ASSERT( sizeof( b3vWindEmitter ) == 80, "b3vWindEmitter must be 80 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, position ) == 0, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, radius ) == 12, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, rotation ) == 16, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, halfExtents ) == 32, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, axialSpeed ) == 44, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, radialSpeed ) == 48, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, swirlSpeed ) == 52, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, turbulence ) == 56, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, turbulenceFrequency ) == 60, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, innerFraction ) == 64, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, falloffExponent ) == 68, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, intensity ) == 72, "b3vWindEmitter layout" );
B3V_STATIC_ASSERT( offsetof( b3vWindEmitter, packedBits ) == 76, "b3vWindEmitter layout" );

B3V_INLINE uint32_t b3vPackEmitterBits( b3vWindShape shape, b3vFalloffCurve falloff, uint32_t flags )
{
	return ( (uint32_t)shape & B3V_EMITTER_BYTE_MASK ) | ( ( (uint32_t)falloff & B3V_EMITTER_BYTE_MASK ) << 8u ) |
		   ( ( flags & B3V_EMITTER_BYTE_MASK ) << 16u );
}

B3V_INLINE b3vWindShape b3vEmitterShape( const b3vWindEmitter* emitter )
{
	return (b3vWindShape)( ( emitter->packedBits >> B3V_EMITTER_SHAPE_SHIFT ) & B3V_EMITTER_BYTE_MASK );
}

B3V_INLINE b3vFalloffCurve b3vEmitterFalloff( const b3vWindEmitter* emitter )
{
	return (b3vFalloffCurve)( ( emitter->packedBits >> B3V_EMITTER_FALLOFF_SHIFT ) & B3V_EMITTER_BYTE_MASK );
}

B3V_INLINE uint32_t b3vEmitterFlags( const b3vWindEmitter* emitter )
{
	return ( emitter->packedBits >> B3V_EMITTER_FLAGS_SHIFT ) & B3V_EMITTER_BYTE_MASK;
}

/// Procedural collider primitive kinds.
typedef enum b3vColliderType
{
	b3v_colliderSphere = 0,
	b3v_colliderCapsule = 1,
	b3v_colliderBox = 2,
	b3v_colliderTypeCount
} b3vColliderType;

/// Collider acts as a wind occluder in Turbulence.
#define B3V_COLLIDER_OCCLUDES_WIND 0x00000001u
/// Collider pushes Tiny Physics particles.
#define B3V_COLLIDER_PUSHES_PARTICLES 0x00000002u
/// Static thin geometry routed around the SDF (for example roof boards).
#define B3V_COLLIDER_THIN_STATIC 0x00000004u
#define B3V_COLLIDER_DEFAULT_FLAGS ( B3V_COLLIDER_OCCLUDES_WIND | B3V_COLLIDER_PUSHES_PARTICLES )

/// Dynamic or thin collider in anchor space. 80 bytes.
/// Sphere: radius = halfExtents.x. Capsule: radius = halfExtents.x, segment along local Y in
/// [-halfExtents.y, +halfExtents.y]. Box: halfExtents.
typedef struct b3vDynamicCollider
{
	b3Vec3 center;
	/// b3vColliderType.
	uint32_t type;
	b3Quat rotation;
	b3Vec3 halfExtents;
	/// B3V_COLLIDER_* bits.
	uint32_t flags;
	b3Vec3 linearVelocity;
	b3Vec3 angularVelocity;
	/// Opaque application value (the bridge stores b3StoreShapeId).
	uint64_t tag;
} b3vDynamicCollider;

B3V_STATIC_ASSERT( sizeof( b3vDynamicCollider ) == 80, "b3vDynamicCollider must be 80 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, center ) == 0, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, type ) == 12, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, rotation ) == 16, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, halfExtents ) == 32, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, flags ) == 44, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, linearVelocity ) == 48, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, angularVelocity ) == 60, "b3vDynamicCollider layout" );
B3V_STATIC_ASSERT( offsetof( b3vDynamicCollider, tag ) == 72, "b3vDynamicCollider layout" );

/// Debug draw category flags for b3vDebugDraw::flags.
#define B3V_DRAW_GEOMETRY_BLOCKS 0x00000001u
#define B3V_DRAW_SDF_SURFACE 0x00000002u
#define B3V_DRAW_OCCLUSION 0x00000004u
#define B3V_DRAW_COLLIDERS 0x00000008u
#define B3V_DRAW_BUILD_QUEUE 0x00000010u
#define B3V_DRAW_WIND_FIELD 0x00000020u
#define B3V_DRAW_PRESSURE 0x00000040u
#define B3V_DRAW_INJECTION_MASK 0x00000080u
#define B3V_DRAW_EMITTERS 0x00000100u
#define B3V_DRAW_INDOOR_VOLUMES 0x00000200u
#define B3V_DRAW_THERMAL_NODES 0x00000400u
#define B3V_DRAW_THERMAL_LINKS 0x00000800u
#define B3V_DRAW_PARTICLES 0x00001000u
#define B3V_DRAW_PARTICLE_CONTACTS 0x00002000u

/// Debug draw adapter, independent of b3DebugDraw. Colors are 0xRRGGBB.
/// Any function pointer may be NULL, which skips that primitive kind.
typedef struct b3vDebugDraw
{
	void ( *drawSegmentFcn )( b3Pos p1, b3Pos p2, uint32_t color, void* context );
	void ( *drawPointFcn )( b3Pos p, float size, uint32_t color, void* context );
	void ( *drawArrowFcn )( b3Pos from, b3Pos to, uint32_t color, void* context );
	void ( *drawBoxFcn )( b3Pos center, b3Quat rotation, b3Vec3 halfExtents, uint32_t color, void* context );
	void ( *drawSphereFcn )( b3Pos center, float radius, uint32_t color, void* context );
	void ( *drawCapsuleFcn )( b3Pos p1, b3Pos p2, float radius, uint32_t color, void* context );
	void* context;
	/// Only content within cullRadius of cullCenter is drawn.
	b3Pos cullCenter;
	float cullRadius;
	/// B3V_DRAW_* bits.
	uint32_t flags;
	/// Upper bound on primitives emitted per module per draw call.
	int32_t maxPrimitives;
} b3vDebugDraw;

/// NULL callbacks, cullRadius 48 m, no flags, maxPrimitives 20000.
B3V_API b3vDebugDraw b3vDefaultDebugDraw( void );

typedef struct b3vGeometryStats
{
	int32_t allocatedBlocks;
	int32_t blockCapacity;
	int32_t queuedRegions;
	int32_t regionsProcessed;
	int32_t trianglesProcessed;
	int32_t leafTriangles;
	/// Regions that exceeded maxTrianglesPerRegion (cumulative).
	int32_t truncatedRegions;
	/// Region slices gathered as a continuation of an earlier frame (cumulative).
	int32_t continuedSlices;
	/// Active regions restarted because the source revision changed (cumulative).
	int32_t regionRestarts;
	/// Provider work units reported via cursor->workSpent in the last step, at most maxGatherWorkPerFrame.
	int32_t gatherWork;
	/// Touched regions not stored because the block pool was empty (cumulative).
	int32_t blockOverflows;
	int32_t colliderCount;
	int32_t colliderOverflows;
	int64_t samplesEvaluated;
	float stepMilliseconds;
	int64_t byteCount;
} b3vGeometryStats;

typedef struct b3vTurbulenceStats
{
	int32_t cellCount;
	int32_t solidCells;
	int32_t indoorCells;
	int32_t activeEmitters;
	int32_t pressureIterations;
	float maxSpeed;
	/// RMS divergence of the stored MAC faces before and after the pressure solve (Section 10.12).
	float divergenceInitial;
	float divergenceResidual;
	float meanInjectionWeight;
	float stepMilliseconds;
	bool simulationEnabled;
	int64_t byteCount;
} b3vTurbulenceStats;

typedef struct b3vThermalStats
{
	int32_t nodeCount;
	int32_t linkCount;
	int32_t idleCount;
	int32_t heatingCount;
	int32_t burningCount;
	int32_t burnedOutCount;
	int32_t eventCount;
	int32_t droppedEvents;
	float stepMilliseconds;
	int64_t byteCount;
} b3vThermalStats;

typedef struct b3vPhysicsStats
{
	int32_t particleCount;
	int32_t restingCount;
	int32_t terrainContacts;
	int32_t colliderContacts;
	int32_t particleContacts;
	int32_t wakeUps;
	int32_t removedCount;
	float stepMilliseconds;
	int64_t byteCount;
} b3vPhysicsStats;

typedef struct b3vSystemStats
{
	b3vGeometryStats geometry;
	b3vTurbulenceStats turbulence;
	b3vThermalStats thermal;
	b3vPhysicsStats physics;
	b3vMemoryBudget memory;
	/// Sum of the module stepMilliseconds. Each module's value covers all fixed steps of the last
	/// b3vSystem_Step, and is zero for a module that ran no step in it.
	float stepMilliseconds;
	/// Fixed steps run by the last b3vSystem_Step (zero when the frame was shorter than a step).
	int32_t subStepCount;
	/// Frame time not yet simulated, below one fixed step.
	float accumulatedTime;
	/// Simulation time dropped because a call needed more than maxSubSteps (cumulative).
	float droppedTime;
} b3vSystemStats;

#ifdef __cplusplus
}
#endif
