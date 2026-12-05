// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_geometry.h"

#define B3V_TURBULENCE_HEADER 1

/// Cell flag bits in b3vTurbulenceBufferView::cellFlags.
#define B3V_CELL_SOLID 0x01u
#define B3V_CELL_INDOOR 0x02u
#define B3V_CELL_BOUNDARY 0x04u
#define B3V_CELL_COLLIDER 0x08u

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vTurbulence b3vTurbulence;

/// Generational emitter handle. index1 is slot + 1; zero is null.
typedef struct b3vWindEmitterId
{
	int32_t index1;
	uint16_t generation;
	uint16_t padding;
} b3vWindEmitterId;

static const b3vWindEmitterId b3v_nullEmitterId = { 0, 0, 0 };

/// Emitter creation parameters. World position; converted to anchor space on creation.
typedef struct b3vWindEmitterDef
{
	b3Pos position;
	b3Quat rotation;
	b3vWindShape shape;
	float radius;
	b3Vec3 halfExtents;
	float axialSpeed;
	float radialSpeed;
	float swirlSpeed;
	float turbulence;
	float turbulenceFrequency;
	float innerFraction;
	float falloffExponent;
	float intensity;
	b3vFalloffCurve falloff;
	/// B3V_EMITTER_* bits. B3V_EMITTER_ACTIVE is forced on at creation.
	uint32_t flags;
	/// Seconds until automatic destruction. Zero or negative lives until destroyed.
	float lifetime;
	int32_t internalValue;
} b3vWindEmitterDef;

/// Gridded atmosphere: a wind field over a region of the world, for example the world control field of the game (a
/// storm, the weather of a region). With it the module covers the whole world: the grid simulates the air near the
/// focus, and everywhere else the wind is this field plus the emitters, blended at the grid edge. Cell-centered
/// velocities in anchor space, index x + countX * (y + countY * z). It is sampled trilinearly, clamped at its edges,
/// and added to the global wind wherever the module uses atmospheric wind: the injection target of every face, the
/// inflow of the domain boundary and the fallback outside the grid. The module keeps the pointer: the data must stay
/// valid until the grid is replaced or cleared, and must not change during b3vTurbulence_Step.
typedef struct b3vAtmosphereGrid
{
	/// Cell-centered velocities in m/s, indexed x + countX * (y + countY * z). The caller keeps the array alive and
	/// unmoved while the grid is set.
	const b3Vec3* velocity;
	/// Cell counts along each axis, at least 1.
	int32_t countX;
	int32_t countY;
	int32_t countZ;
	/// Anchor-space center of cell (0, 0, 0).
	b3Vec3 origin;
	float cellSize;
} b3vAtmosphereGrid;

/// Oriented box that suppresses atmospheric wind (world position).
typedef struct b3vIndoorVolumeDef
{
	b3Pos center;
	b3Quat rotation;
	b3Vec3 halfExtents;
	/// Distance outside the box over which the indoor weight fades from 1 to 0.
	float blendDistance;
} b3vIndoorVolumeDef;

/// Stored indoor volume in anchor space. 48 bytes.
typedef struct b3vIndoorVolume
{
	b3Vec3 center;
	float blendDistance;
	b3Quat rotation;
	b3Vec3 halfExtents;
	uint32_t flags;
} b3vIndoorVolume;

B3V_STATIC_ASSERT( sizeof( b3vIndoorVolume ) == 48, "b3vIndoorVolume must be 48 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vIndoorVolume, center ) == 0, "b3vIndoorVolume layout" );
B3V_STATIC_ASSERT( offsetof( b3vIndoorVolume, blendDistance ) == 12, "b3vIndoorVolume layout" );
B3V_STATIC_ASSERT( offsetof( b3vIndoorVolume, rotation ) == 16, "b3vIndoorVolume layout" );
B3V_STATIC_ASSERT( offsetof( b3vIndoorVolume, halfExtents ) == 32, "b3vIndoorVolume layout" );
B3V_STATIC_ASSERT( offsetof( b3vIndoorVolume, flags ) == 44, "b3vIndoorVolume layout" );

typedef struct b3vTurbulenceDef
{
	b3Pos anchor;
	/// Read-only occlusion source. May be NULL.
	const b3vGeometry* geometry;
	/// false allocates no grid and runs analytic fallback only.
	bool enableSimulation;
	/// Cell edge. With geometry it must be an integer multiple of the voxel size. Default 1.0.
	float cellSize;
	/// Default 64, 32, 64.
	int32_t cellCountX;
	int32_t cellCountY;
	int32_t cellCountZ;
	/// Grid shifts once focus drifts this many cells from the grid center. Default 4.
	int32_t recenterCells;
	/// Red-black Gauss-Seidel iterations. Default 20.
	int32_t pressureIterations;
	/// Successive over-relaxation factor in [1, 1.9]. Default 1.0.
	float pressureRelaxation;
	/// Vorticity confinement epsilon. Default 0.35.
	float vorticityStrength;
	/// Linear velocity damping (1/s). Default 0.05.
	float velocityDamping;
	/// Larger steps are clamped. Default 1/30.
	float maxTimeStep;
	float solidThreshold;
	/// Relaxation rate toward global wind (1/s). Default 1.5.
	float injectionRate;
	float complexityLow;
	float complexityHigh;
	/// Normalized pressure mask smoothstep edges. Defaults 0.1, 0.5.
	float pressureMaskLow;
	float pressureMaskHigh;
	/// Floor on the wind speed used to normalize pressure. Default 0.5 m/s.
	float minMaskWindSpeed;
	/// Width of the blend band at the domain edge, in cells. Default 4.
	int32_t blendCells;
	/// Fallback multiplier on atmospheric wind. Default 0.85.
	float fallbackAttenuation;
	/// Fallback emitter range expansion. Default 1.15.
	float fallbackRangeScale;
	/// Strength of the complexity mask in fallback evaluation. Default 0.7.
	float fallbackOcclusionStrength;
	/// Emitter relaxation rate inside the grid (1/s). Default 8.
	float emitterCoupling;
	/// Atmospheric wind. Default zero.
	b3Vec3 globalWind;
	/// Default 1024.
	int32_t emitterCapacity;
	/// Emitter hash. Defaults 4096 buckets, 16384 entries, 8 m cells, 64 cells per emitter.
	int32_t emitterBucketCount;
	int32_t emitterEntryCapacity;
	float emitterCellSize;
	int32_t maxCellsPerEmitter;
	/// Default 256.
	int32_t indoorVolumeCapacity;
	/// Indoor hash. Defaults 1024 buckets, 4096 entries, 8 m cells.
	int32_t indoorBucketCount;
	int32_t indoorEntryCapacity;
	float indoorCellSize;
	/// Seed of the emitter noise.
	uint32_t noiseSeed;
	b3vTaskSystem taskSystem;
	int32_t internalValue;
} b3vTurbulenceDef;

/// Flat buffers for GPU upload. Pointers stay valid until the next mutating call.
typedef struct b3vTurbulenceBufferView
{
	/// cellCount entries, index x + cellCountX * (y + cellCountY * z). NULL without simulation.
	/// Cell-centered average of the projected MAC faces.
	const b3Vec3* velocity;
	/// Staggered MAC face velocities (Section 10.1). NULL without simulation.
	/// faceX: (cellCountX + 1) * cellCountY * cellCountZ, index x + (cellCountX + 1) * (y + cellCountY * z).
	/// faceY: cellCountX * (cellCountY + 1) * cellCountZ, index x + cellCountX * (y + (cellCountY + 1) * z).
	/// faceZ: cellCountX * cellCountY * (cellCountZ + 1), index x + cellCountX * (y + cellCountY * z).
	const float* faceX;
	const float* faceY;
	const float* faceZ;
	const float* pressure;
	const float* injectionWeight;
	const uint8_t* cellFlags;
	/// Velocity of the solid covering each cell; zero for fluid and terrain cells.
	const b3Vec3* solidVelocity;
	/// Occluded fraction * 255.
	const uint8_t* occlusion;
	int32_t cellCountX;
	int32_t cellCountY;
	int32_t cellCountZ;
	/// Absolute cell coordinate of cell (0,0,0).
	int32_t originCellX;
	int32_t originCellY;
	int32_t originCellZ;
	float cellSize;
	/// Emitter slots (inactive slots have zero flags).
	const b3vWindEmitter* emitters;
	int32_t emitterSlotCount;
	/// CSR emitter hash: bucket b holds entries [bucketStart[b], bucketStart[b + 1]).
	const int32_t* emitterBucketStart;
	const int32_t* emitterEntries;
	int32_t emitterBucketCount;
	float emitterCellSize;
	/// Emitters too large for the hash; always evaluated.
	const int32_t* emitterOverflow;
	int32_t emitterOverflowCount;
	const b3vIndoorVolume* indoorVolumes;
	int32_t indoorVolumeCount;
	b3Vec3 globalWind;
	float fallbackAttenuation;
	float fallbackRangeScale;
	float time;
	int32_t blendCells;
	bool simulationEnabled;
} b3vTurbulenceBufferView;

B3V_API b3vTurbulenceDef b3vDefaultTurbulenceDef( void );
B3V_API int64_t b3vComputeTurbulenceMemory( const b3vTurbulenceDef* def );
B3V_API b3vTurbulence* b3vTurbulence_Create( const b3vTurbulenceDef* def );
B3V_API void b3vTurbulence_Destroy( b3vTurbulence* turbulence );

/// Recenters, rebuilds masks, injects wind and emitters, advects and projects.
B3V_API void b3vTurbulence_Step( b3vTurbulence* turbulence, b3Pos focus, float timeStep );

B3V_API void b3vTurbulence_SetGlobalWind( b3vTurbulence* turbulence, b3Vec3 wind );
B3V_API b3Vec3 b3vTurbulence_GetGlobalWind( const b3vTurbulence* turbulence );

/// Sets the gridded atmosphere, or clears it with NULL. Returns false (and clears it) for an invalid grid.
B3V_API bool b3vTurbulence_SetAtmosphereGrid( b3vTurbulence* turbulence, const b3vAtmosphereGrid* grid );

/// Atmospheric wind at an anchor-space point: the global wind plus the gridded atmosphere.
B3V_API b3Vec3 b3vTurbulence_SampleAtmosphere( const b3vTurbulence* turbulence, b3Vec3 localPosition );

/// Ignored when the module was created without simulation.
B3V_API void b3vTurbulence_EnableSimulation( b3vTurbulence* turbulence, bool flag );
B3V_API bool b3vTurbulence_IsSimulationEnabled( const b3vTurbulence* turbulence );

B3V_API b3vWindEmitterDef b3vDefaultWindEmitterDef( void );
B3V_API b3vWindEmitterId b3vTurbulence_CreateEmitter( b3vTurbulence* turbulence, const b3vWindEmitterDef* def );
B3V_API void b3vTurbulence_DestroyEmitter( b3vTurbulence* turbulence, b3vWindEmitterId id );
B3V_API bool b3vTurbulence_IsEmitterValid( const b3vTurbulence* turbulence, b3vWindEmitterId id );
B3V_API void b3vTurbulence_SetEmitterTransform( b3vTurbulence* turbulence, b3vWindEmitterId id, b3Pos position,
											   b3Quat rotation );
B3V_API void b3vTurbulence_SetEmitterIntensity( b3vTurbulence* turbulence, b3vWindEmitterId id, float intensity );
B3V_API b3vWindEmitter b3vTurbulence_GetEmitter( const b3vTurbulence* turbulence, b3vWindEmitterId id );

/// Builds an emitter record from a definition (anchor applied).
B3V_API b3vWindEmitter b3vMakeWindEmitter( b3Pos anchor, const b3vWindEmitterDef* def );

/// Analytic velocity of one emitter at an anchor-space point. rangeScale expands the shape.
B3V_API b3Vec3 b3vEvaluateWindEmitter( const b3vWindEmitter* emitter, b3Vec3 localPosition, float time,
									   float rangeScale, uint32_t noiseSeed );

/// Normalized falloff weight in [0, 1] of one emitter at a point (0 outside).
B3V_API float b3vWindEmitterWeight( const b3vWindEmitter* emitter, b3Vec3 localPosition, float rangeScale );

/// Anchor-space bounds of an emitter scaled by rangeScale.
B3V_API b3AABB b3vWindEmitterBounds( const b3vWindEmitter* emitter, float rangeScale );

/// Replaces all indoor volumes. Excess volumes beyond capacity are dropped.
B3V_API void b3vTurbulence_SetIndoorVolumes( b3vTurbulence* turbulence, const b3vIndoorVolumeDef* volumes, int32_t count );

/// 1 inside an indoor volume, fading to 0 across its blend distance.
B3V_API float b3vTurbulence_GetIndoorWeight( const b3vTurbulence* turbulence, b3Vec3 localPosition );

/// Final wind at an anchor-space point: simulation, fallback and analytic emitters blended.
B3V_API b3Vec3 b3vTurbulence_SampleWind( const b3vTurbulence* turbulence, b3Vec3 localPosition );

B3V_API void b3vTurbulence_SampleWindBatch( const b3vTurbulence* turbulence, const b3Vec3* localPositions, b3Vec3* winds,
											int32_t count );

/// Analytic fallback only (no grid contribution).
B3V_API b3Vec3 b3vTurbulence_SampleFallbackWind( const b3vTurbulence* turbulence, b3Vec3 localPosition );

/// Global wind injection weight of the cell containing localPosition (1 outside the grid).
B3V_API float b3vTurbulence_SampleInjectionWeight( const b3vTurbulence* turbulence, b3Vec3 localPosition );

/// Pressure of the cell containing localPosition (0 outside the grid).
B3V_API float b3vTurbulence_SamplePressure( const b3vTurbulence* turbulence, b3Vec3 localPosition );

B3V_API b3vTurbulenceBufferView b3vTurbulence_GetBufferView( const b3vTurbulence* turbulence );
B3V_API b3vTurbulenceStats b3vTurbulence_GetStats( const b3vTurbulence* turbulence );
B3V_API b3Pos b3vTurbulence_GetAnchor( const b3vTurbulence* turbulence );
B3V_API float b3vTurbulence_GetTime( const b3vTurbulence* turbulence );
B3V_API void b3vTurbulence_Draw( const b3vTurbulence* turbulence, const b3vDebugDraw* draw );

#ifdef __cplusplus
}
#endif
