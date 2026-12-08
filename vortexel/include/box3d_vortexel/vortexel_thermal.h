// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_turbulence.h"

#define B3V_THERMAL_HEADER 1

/// Node flag bits.
#define B3V_NODE_EXTINGUISHED 0x01u
#define B3V_NODE_FORCED_IGNITE 0x02u
#define B3V_NODE_NONFLAMMABLE 0x04u

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vThermal b3vThermal;

typedef enum b3vThermalState
{
	b3v_thermalIdle = 0,
	b3v_thermalHeating = 1,
	b3v_thermalBurning = 2,
	b3v_thermalBurnedOut = 3
} b3vThermalState;

typedef enum b3vHeatSourceType
{
	/// Adds exposure at rate seconds per second.
	b3v_heatRise = 0,
	/// Ignites every flammable unburned node in range.
	b3v_heatForcedIgnite = 1,
	/// Extinguishes every heating or burning node in range.
	b3v_heatForcedExtinguish = 2
} b3vHeatSourceType;

typedef enum b3vThermalEventType
{
	b3v_thermalEventIgnited = 0,
	b3v_thermalEventBurnedOut = 1,
	b3v_thermalEventExtinguished = 2
} b3vThermalEventType;

/// Spherical ignition node in anchor space. 64 bytes, GPU-uploadable.
typedef struct b3vThermalNode
{
	b3Vec3 position;
	float radius;
	/// Seconds of exposure needed to ignite.
	float igniteTime;
	/// Seconds of burning before burn-out.
	float burnDuration;
	/// Accumulated exposure seconds. Negative after extinguishing (wet).
	float heatAccum;
	float burnElapsed;
	/// Unit direction the fire arrived from (zero when ignited by a source).
	b3Vec3 incomingDir;
	/// burnElapsed / burnDuration in [0, 1].
	float burnProgress;
	/// Wind-driven flame tilt for shaders (zero unless burning).
	b3Vec3 flameTilt;
	/// b3vThermalState.
	uint8_t state;
	/// B3V_NODE_* bits.
	uint8_t flags;
	uint16_t padding;
} b3vThermalNode;

B3V_STATIC_ASSERT( sizeof( b3vThermalNode ) == 64, "b3vThermalNode must be 64 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, position ) == 0, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, radius ) == 12, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, igniteTime ) == 16, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, burnDuration ) == 20, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, heatAccum ) == 24, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, burnElapsed ) == 28, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, incomingDir ) == 32, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, burnProgress ) == 44, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, flameTilt ) == 48, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, state ) == 60, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, flags ) == 61, "b3vThermalNode layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalNode, padding ) == 62, "b3vThermalNode layout" );

/// CPU event. 24 bytes.
typedef struct b3vThermalEvent
{
	int32_t nodeIndex;
	/// b3vThermalEventType.
	uint8_t type;
	uint8_t padding[3];
	/// Module time when the event happened.
	float time;
	b3Vec3 position;
} b3vThermalEvent;

B3V_STATIC_ASSERT( sizeof( b3vThermalEvent ) == 24, "b3vThermalEvent must be 24 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vThermalEvent, nodeIndex ) == 0, "b3vThermalEvent layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalEvent, type ) == 4, "b3vThermalEvent layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalEvent, padding ) == 5, "b3vThermalEvent layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalEvent, time ) == 8, "b3vThermalEvent layout" );
B3V_STATIC_ASSERT( offsetof( b3vThermalEvent, position ) == 12, "b3vThermalEvent layout" );

/// Stored heat source in anchor space. 32 bytes.
typedef struct b3vHeatSource
{
	b3Vec3 position;
	float radius;
	float rate;
	/// Remaining seconds. Zero or negative means a single step.
	float remaining;
	/// b3vHeatSourceType.
	uint32_t type;
	uint32_t padding;
} b3vHeatSource;

B3V_STATIC_ASSERT( sizeof( b3vHeatSource ) == 32, "b3vHeatSource must be 32 bytes" );
B3V_STATIC_ASSERT( offsetof( b3vHeatSource, position ) == 0, "b3vHeatSource layout" );
B3V_STATIC_ASSERT( offsetof( b3vHeatSource, radius ) == 12, "b3vHeatSource layout" );
B3V_STATIC_ASSERT( offsetof( b3vHeatSource, rate ) == 16, "b3vHeatSource layout" );
B3V_STATIC_ASSERT( offsetof( b3vHeatSource, remaining ) == 20, "b3vHeatSource layout" );
B3V_STATIC_ASSERT( offsetof( b3vHeatSource, type ) == 24, "b3vHeatSource layout" );
B3V_STATIC_ASSERT( offsetof( b3vHeatSource, padding ) == 28, "b3vHeatSource layout" );

typedef struct b3vThermalNodeDef
{
	b3Pos position;
	float radius;
	float igniteTime;
	float burnDuration;
	bool flammable;
} b3vThermalNodeDef;

typedef struct b3vHeatSourceDef
{
	b3vHeatSourceType type;
	b3Pos position;
	float radius;
	float rate;
	float lifetime;
} b3vHeatSourceDef;

typedef struct b3vThermalDef
{
	b3Pos anchor;
	/// Read-only wind source. May be NULL.
	const b3vTurbulence* turbulence;
	/// Default 32768.
	int32_t nodeCapacity;
	/// Default 12.
	int32_t maxLinksPerNode;
	/// Nodes link when distance <= (ri + rj) * scale. Default 1.25.
	float linkDistanceScale;
	/// Exposure lost per second without input. Default 0.5.
	float coolingRate;
	/// Exposure per second a burning neighbor delivers. Default 1.0.
	float spreadRate;
	/// Downwind boost per m/s of wind along the link. Default 0.25.
	float windSpreadScale;
	/// Clamp of the wind factor. Defaults 0.25 and 4.0.
	float minWindFactor;
	float maxWindFactor;
	/// Uphill boost multiplied by the link direction's up component. Default 1.0.
	float upSlopeBoost;
	/// Flame tilt per m/s of horizontal wind. Default 0.15.
	float windTiltScale;
	/// Default 1.0.
	float maxFlameTilt;
	/// Extinguished nodes restart at -igniteTime * wetness. Default 1.0.
	float extinguishWetness;
	/// Default (0, 1, 0).
	b3Vec3 upAxis;
	/// Defaults 256 and 4096.
	int32_t heatSourceCapacity;
	int32_t eventCapacity;
	/// Node hash bucket count (power of two). Default 16384.
	int32_t nodeBucketCount;
	b3vTaskSystem taskSystem;
	int32_t internalValue;
} b3vThermalDef;

/// Events produced by the most recent step, in node index order.
typedef struct b3vThermalEvents
{
	const b3vThermalEvent* events;
	int32_t count;
	int32_t droppedCount;
} b3vThermalEvents;

typedef struct b3vThermalBufferView
{
	const b3vThermalNode* nodes;
	int32_t nodeCount;
	/// CSR links: node i heats from linkTargets[linkStart[i] .. linkStart[i + 1]).
	const int32_t* linkStart;
	const int32_t* linkTargets;
	int32_t linkCount;
} b3vThermalBufferView;

B3V_API b3vThermalDef b3vDefaultThermalDef( void );
B3V_API int64_t b3vComputeThermalMemory( const b3vThermalDef* def );
B3V_API b3vThermal* b3vThermal_Create( const b3vThermalDef* def );
B3V_API void b3vThermal_Destroy( b3vThermal* thermal );

/// radius 0.5, igniteTime 2, burnDuration 5, flammable.
B3V_API b3vThermalNodeDef b3vDefaultThermalNodeDef( void );

/// Adds nodes all-or-nothing. Returns the first new index or -1 when capacity is exceeded.
/// Links rebuild automatically at the next step.
B3V_API int32_t b3vThermal_AddNodes( b3vThermal* thermal, const b3vThermalNodeDef* defs, int32_t count );

B3V_API void b3vThermal_Clear( b3vThermal* thermal );
B3V_API void b3vThermal_RebuildLinks( b3vThermal* thermal );

/// Returns false when the source list is full.
B3V_API bool b3vThermal_AddHeatSource( b3vThermal* thermal, const b3vHeatSourceDef* def );

B3V_API void b3vThermal_IgniteNode( b3vThermal* thermal, int32_t nodeIndex );
B3V_API void b3vThermal_ExtinguishNode( b3vThermal* thermal, int32_t nodeIndex );

/// Idle, zero exposure and zero progress (regrowth).
B3V_API void b3vThermal_ResetNode( b3vThermal* thermal, int32_t nodeIndex );

B3V_API void b3vThermal_Step( b3vThermal* thermal, float timeStep );

B3V_API b3vThermalEvents b3vThermal_GetEvents( const b3vThermal* thermal );
B3V_API const b3vThermalNode* b3vThermal_GetNodes( const b3vThermal* thermal, int32_t* count );
B3V_API b3vThermalNode b3vThermal_GetNode( const b3vThermal* thermal, int32_t nodeIndex );

/// Writes up to capacity neighbor indices and returns the link count of the node.
B3V_API int32_t b3vThermal_GetLinks( const b3vThermal* thermal, int32_t nodeIndex, int32_t* neighbors, int32_t capacity );

/// Nodes whose sphere overlaps the query sphere, ascending index. Returns the total count.
B3V_API int32_t b3vThermal_QuerySphere( const b3vThermal* thermal, b3Vec3 localCenter, float radius, int32_t* indices,
										int32_t capacity );

B3V_API b3vThermalBufferView b3vThermal_GetBufferView( const b3vThermal* thermal );
B3V_API b3vThermalStats b3vThermal_GetStats( const b3vThermal* thermal );
B3V_API b3Pos b3vThermal_GetAnchor( const b3vThermal* thermal );
B3V_API void b3vThermal_Draw( const b3vThermal* thermal, const b3vDebugDraw* draw );

#ifdef __cplusplus
}
#endif
