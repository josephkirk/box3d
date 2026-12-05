// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_thermal.h"

#include "box3d_vortexel/vortexel_turbulence.h"
#include "vortexel_internal.h"

#include <string.h>

// Pending requests held in b3vThermal::transition between steps.
#define THERMAL_PENDING_IGNITE 0x01u
#define THERMAL_PENDING_EXTINGUISH 0x02u

// Smallest node range handed to a task.
#define THERMAL_MIN_RANGE 4

// A box of one cell half extent covers at most 4 cells per axis, rounding included.
#define THERMAL_NEIGHBOR_BUCKETS 64

// Keeps the inverse cell size finite for tiny nodes. Larger cells only add rejected candidates.
#define THERMAL_MIN_CELL_SIZE 0.001f

// Shorter incoming directions are reported as zero.
#define THERMAL_MIN_DIRECTION 1.0e-6f

#define THERMAL_COLOR_IDLE 0x4CAF50u
#define THERMAL_COLOR_HEATING 0xFFA000u
#define THERMAL_COLOR_BURNING 0xFF3D00u
#define THERMAL_COLOR_BURNED_OUT 0x555555u
#define THERMAL_COLOR_NONFLAMMABLE 0x607D8Bu
#define THERMAL_COLOR_LINK 0x808080u
#define THERMAL_POINT_SIZE 6.0f

struct b3vThermal
{
	b3vThermalDef def;
	b3vThermalNode* nodes;
	int32_t* linkStart;
	int32_t* linkTargets;
	/// Exposure rate each node receives from heat sources this step.
	float* sourceInput;
	b3Vec3* windAtNode;
	/// Node states at the start of the step, the only neighbor state the update pass reads.
	uint8_t* prevState;
	/// THERMAL_PENDING_* bits between steps. The update pass replaces them with event type + 1, or 0.
	uint8_t* transition;
	b3vSpatialHash nodeHash;
	b3vHeatSource* sources;
	b3vThermalEvent* events;
	int32_t nodeCount;
	int32_t linkCount;
	int32_t sourceCount;
	int32_t eventCount;
	int32_t droppedEvents;
	float maxRadius;
	float time;
	float stepMilliseconds;
	int64_t byteCount;
	bool linksDirty;
};

typedef struct ThermalSizes
{
	size_t nodes;
	size_t linkStart;
	size_t linkTargets;
	size_t sourceInput;
	size_t windAtNode;
	size_t prevState;
	size_t transition;
	size_t sources;
	size_t events;
} ThermalSizes;

typedef struct ThermalStepContext
{
	b3vThermal* thermal;
	/// Added to a thermal anchor-space position to reach turbulence anchor space.
	b3Vec3 windOffset;
	float timeStep;
	bool anyBurning;
	uint8_t workerHasBurning[B3V_MAX_WORKERS];
} ThermalStepContext;

// Definitions

b3vThermalDef b3vDefaultThermalDef( void )
{
	b3vThermalDef def = { 0 };
	def.anchor = b3Pos_zero;
	def.turbulence = NULL;
	def.nodeCapacity = 32768;
	def.maxLinksPerNode = 12;
	def.linkDistanceScale = 1.25f;
	def.coolingRate = 0.5f;
	def.spreadRate = 1.0f;
	def.windSpreadScale = 0.25f;
	def.minWindFactor = 0.25f;
	def.maxWindFactor = 4.0f;
	def.upSlopeBoost = 1.0f;
	def.windTiltScale = 0.15f;
	def.maxFlameTilt = 1.0f;
	def.extinguishWetness = 1.0f;
	def.upAxis = b3Vec3_axisY;
	def.heatSourceCapacity = 256;
	def.eventCapacity = 4096;
	def.nodeBucketCount = 16384;
	def.taskSystem = b3vDefaultTaskSystem();
	def.internalValue = B3V_SECRET_COOKIE;
	return def;
}

b3vThermalNodeDef b3vDefaultThermalNodeDef( void )
{
	b3vThermalNodeDef def;
	def.position = b3Pos_zero;
	def.radius = 0.5f;
	def.igniteTime = 2.0f;
	def.burnDuration = 5.0f;
	def.flammable = true;
	return def;
}

static bool IsNonNegative( float value )
{
	return isfinite( value ) && value >= 0.0f;
}

static bool IsPositive( float value )
{
	return isfinite( value ) && value > 0.0f;
}

static bool IsValidDef( const b3vThermalDef* def )
{
	if ( def->nodeCapacity < 1 || def->maxLinksPerNode < 1 ||
		 (int64_t)def->nodeCapacity * (int64_t)def->maxLinksPerNode > INT32_MAX )
	{
		return false;
	}

	if ( def->heatSourceCapacity < 0 || def->eventCapacity < 0 )
	{
		return false;
	}

	if ( IsPositive( def->linkDistanceScale ) == false || IsNonNegative( def->coolingRate ) == false ||
		 IsNonNegative( def->spreadRate ) == false || IsNonNegative( def->windSpreadScale ) == false ||
		 IsNonNegative( def->minWindFactor ) == false || IsNonNegative( def->maxWindFactor ) == false ||
		 def->maxWindFactor < def->minWindFactor || IsNonNegative( def->upSlopeBoost ) == false ||
		 IsNonNegative( def->windTiltScale ) == false || IsNonNegative( def->maxFlameTilt ) == false ||
		 IsNonNegative( def->extinguishWetness ) == false )
	{
		return false;
	}

	if ( b3IsValidPosition( def->anchor ) == false || b3IsValidVec3( def->upAxis ) == false ||
		 b3LengthSquared( b3Normalize( def->upAxis ) ) == 0.0f )
	{
		return false;
	}

	return 1 <= def->taskSystem.workerCount && def->taskSystem.workerCount <= B3V_MAX_WORKERS;
}

static ThermalSizes GetSizes( const b3vThermalDef* def )
{
	size_t nodeCapacity = (size_t)def->nodeCapacity;

	ThermalSizes sizes;
	sizes.nodes = nodeCapacity * sizeof( b3vThermalNode );
	sizes.linkStart = ( nodeCapacity + 1u ) * sizeof( int32_t );
	sizes.linkTargets = nodeCapacity * (size_t)def->maxLinksPerNode * sizeof( int32_t );
	sizes.sourceInput = nodeCapacity * sizeof( float );
	sizes.windAtNode = nodeCapacity * sizeof( b3Vec3 );
	sizes.prevState = nodeCapacity * sizeof( uint8_t );
	sizes.transition = nodeCapacity * sizeof( uint8_t );
	sizes.sources = (size_t)def->heatSourceCapacity * sizeof( b3vHeatSource );
	sizes.events = (size_t)def->eventCapacity * sizeof( b3vThermalEvent );
	return sizes;
}

int64_t b3vComputeThermalMemory( const b3vThermalDef* def )
{
	if ( def == NULL || IsValidDef( def ) == false )
	{
		return -1;
	}

	ThermalSizes sizes = GetSizes( def );
	size_t arrays[] = { sizeof( b3vThermal ), sizes.nodes,	   sizes.linkStart,	 sizes.linkTargets, sizes.sourceInput,
						sizes.windAtNode,	  sizes.prevState, sizes.transition, sizes.sources,		sizes.events };

	int64_t total = b3vSpatialHash_ComputeMemory( def->nodeBucketCount, def->nodeCapacity, 1, 1 );
	if ( total < 0 )
	{
		return -1;
	}

	for ( int32_t i = 0; i < B3V_ARRAY_COUNT( arrays ); ++i )
	{
		int64_t bytes = arrays[i] <= (size_t)B3V_MAX_ALLOC_BYTES ? b3vAlignedSize( (int64_t)arrays[i] ) : -1;
		if ( bytes < 0 || total > INT64_MAX - bytes )
		{
			return -1;
		}
		total += bytes;
	}

	return total;
}

// Lifetime

b3vThermal* b3vThermal_Create( const b3vThermalDef* def )
{
	if ( def == NULL )
	{
		return NULL;
	}

	B3V_ASSERT( def->internalValue == B3V_SECRET_COOKIE );
	int64_t byteCount = def->internalValue == B3V_SECRET_COOKIE ? b3vComputeThermalMemory( def ) : -1;
	B3V_ASSERT( byteCount > 0 );
	if ( byteCount < 0 )
	{
		return NULL;
	}

	b3vThermal* thermal = (b3vThermal*)b3vAllocZeroed( sizeof( b3vThermal ) );
	if ( thermal == NULL )
	{
		return NULL;
	}

	thermal->def = *def;
	thermal->def.upAxis = b3Normalize( def->upAxis );
	thermal->byteCount = byteCount;

	ThermalSizes sizes = GetSizes( def );
	thermal->nodes = (b3vThermalNode*)b3vAllocZeroed( sizes.nodes );
	thermal->linkStart = (int32_t*)b3vAllocZeroed( sizes.linkStart );
	thermal->linkTargets = (int32_t*)b3vAllocZeroed( sizes.linkTargets );
	thermal->sourceInput = (float*)b3vAllocZeroed( sizes.sourceInput );
	thermal->windAtNode = (b3Vec3*)b3vAllocZeroed( sizes.windAtNode );
	thermal->prevState = (uint8_t*)b3vAllocZeroed( sizes.prevState );
	thermal->transition = (uint8_t*)b3vAllocZeroed( sizes.transition );
	thermal->sources = (b3vHeatSource*)b3vAllocZeroed( sizes.sources );
	thermal->events = (b3vThermalEvent*)b3vAllocZeroed( sizes.events );

	bool allocated = thermal->nodes != NULL && thermal->linkStart != NULL && thermal->linkTargets != NULL &&
					 thermal->sourceInput != NULL && thermal->windAtNode != NULL && thermal->prevState != NULL &&
					 thermal->transition != NULL && ( sizes.sources == 0u || thermal->sources != NULL ) &&
					 ( sizes.events == 0u || thermal->events != NULL );

	// The cell size follows the largest node radius and is assigned at each link rebuild.
	allocated =
		allocated && b3vSpatialHash_Create( &thermal->nodeHash, 1.0f, def->nodeBucketCount, def->nodeCapacity, 1, 1 );

	if ( allocated == false )
	{
		b3vThermal_Destroy( thermal );
		return NULL;
	}

	return thermal;
}

void b3vThermal_Destroy( b3vThermal* thermal )
{
	if ( thermal == NULL )
	{
		return;
	}

	ThermalSizes sizes = GetSizes( &thermal->def );
	b3vSpatialHash_Destroy( &thermal->nodeHash );
	b3vFree( thermal->nodes, sizes.nodes );
	b3vFree( thermal->linkStart, sizes.linkStart );
	b3vFree( thermal->linkTargets, sizes.linkTargets );
	b3vFree( thermal->sourceInput, sizes.sourceInput );
	b3vFree( thermal->windAtNode, sizes.windAtNode );
	b3vFree( thermal->prevState, sizes.prevState );
	b3vFree( thermal->transition, sizes.transition );
	b3vFree( thermal->sources, sizes.sources );
	b3vFree( thermal->events, sizes.events );
	b3vFree( thermal, sizeof( b3vThermal ) );
}

// Nodes

static bool IsValidIndex( const b3vThermal* thermal, int32_t nodeIndex )
{
	return 0 <= nodeIndex && nodeIndex < thermal->nodeCount;
}

static bool IsValidNodeDef( const b3vThermalNodeDef* def )
{
	return b3IsValidPosition( def->position ) && IsPositive( def->radius ) && IsPositive( def->igniteTime ) &&
		   IsPositive( def->burnDuration );
}

int32_t b3vThermal_AddNodes( b3vThermal* thermal, const b3vThermalNodeDef* defs, int32_t count )
{
	if ( defs == NULL || count < 0 || count > thermal->def.nodeCapacity - thermal->nodeCount )
	{
		return -1;
	}

	for ( int32_t i = 0; i < count; ++i )
	{
		if ( IsValidNodeDef( defs + i ) == false )
		{
			b3vLog( "b3vThermal_AddNodes: invalid node definition at %d", i );
			return -1;
		}
	}

	int32_t first = thermal->nodeCount;
	for ( int32_t i = 0; i < count; ++i )
	{
		int32_t index = first + i;
		b3vThermalNode* node = thermal->nodes + index;
		memset( node, 0, sizeof( *node ) );
		node->position = b3vToLocal( thermal->def.anchor, defs[i].position );
		node->radius = defs[i].radius;
		node->igniteTime = defs[i].igniteTime;
		node->burnDuration = defs[i].burnDuration;
		node->state = (uint8_t)b3v_thermalIdle;
		node->flags = (uint8_t)( defs[i].flammable ? 0u : B3V_NODE_NONFLAMMABLE );

		thermal->sourceInput[index] = 0.0f;
		thermal->transition[index] = 0u;
		// Empty link list until the next rebuild.
		thermal->linkStart[index + 1] = thermal->linkStart[first];
		thermal->maxRadius = b3vMaxFloat( thermal->maxRadius, defs[i].radius );
	}

	thermal->nodeCount += count;
	thermal->linksDirty = thermal->linksDirty || count > 0;
	return first;
}

void b3vThermal_Clear( b3vThermal* thermal )
{
	thermal->nodeCount = 0;
	thermal->linkCount = 0;
	thermal->linkStart[0] = 0;
	thermal->sourceCount = 0;
	thermal->eventCount = 0;
	thermal->droppedEvents = 0;
	thermal->maxRadius = 0.0f;
	thermal->linksDirty = false;
}

// Links

static float NodeDistanceSquared( const b3vThermal* thermal, int32_t a, int32_t b )
{
	return b3LengthSquared( b3Sub( thermal->nodes[b].position, thermal->nodes[a].position ) );
}

// Writes the nearest neighbors of node i, ordered by (distance, index), into its fixed slot range
// and the neighbor count into linkStart[i + 1].
static void BuildNodeLinks( b3vThermal* thermal, int32_t i )
{
	const b3vSpatialHash* hash = &thermal->nodeHash;
	const b3vThermalNode* node = thermal->nodes + i;
	int32_t maxLinks = thermal->def.maxLinksPerNode;
	int32_t* slots = thermal->linkTargets + (size_t)i * (size_t)maxLinks;
	int32_t count = 0;

	b3Vec3 extent = { hash->cellSize, hash->cellSize, hash->cellSize };
	b3AABB box = { b3Sub( node->position, extent ), b3Add( node->position, extent ) };
	int32_t buckets[THERMAL_NEIGHBOR_BUCKETS];
	int32_t bucketCount = b3vSpatialHash_CollectBuckets( hash, box, buckets, THERMAL_NEIGHBOR_BUCKETS );

	for ( int32_t b = 0; b < bucketCount; ++b )
	{
		for ( int32_t e = hash->bucketStart[buckets[b]]; e < hash->bucketStart[buckets[b] + 1]; ++e )
		{
			int32_t j = hash->entries[e];
			if ( j == i )
			{
				continue;
			}

			float reach = ( node->radius + thermal->nodes[j].radius ) * thermal->def.linkDistanceScale;
			float distanceSquared = NodeDistanceSquared( thermal, i, j );
			if ( distanceSquared > reach * reach )
			{
				continue;
			}

			// Bounded insertion: the list never holds more than the nearest maxLinks candidates.
			int32_t position = count;
			while ( position > 0 )
			{
				int32_t other = slots[position - 1];
				float otherSquared = NodeDistanceSquared( thermal, i, other );
				if ( otherSquared < distanceSquared || ( otherSquared == distanceSquared && other < j ) )
				{
					break;
				}
				--position;
			}

			if ( position == maxLinks )
			{
				continue;
			}

			count = b3vMinInt( count + 1, maxLinks );
			for ( int32_t k = count - 1; k > position; --k )
			{
				slots[k] = slots[k - 1];
			}
			slots[position] = j;
		}
	}

	thermal->linkStart[i + 1] = count;
}

static void LinkTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		BuildNodeLinks( (b3vThermal*)taskContext, i );
	}
}

void b3vThermal_RebuildLinks( b3vThermal* thermal )
{
	if ( thermal->nodeCount > 0 )
	{
		float cellSize =
			b3vMaxFloat( 2.0f * thermal->maxRadius * thermal->def.linkDistanceScale, THERMAL_MIN_CELL_SIZE );
		thermal->nodeHash.cellSize = cellSize;
		thermal->nodeHash.inverseCellSize = 1.0f / cellSize;
		b3vSpatialHash_BuildPoints( &thermal->nodeHash, thermal->nodes, (int32_t)sizeof( b3vThermalNode ),
									thermal->nodeCount );
		b3vRunParallelFor( &thermal->def.taskSystem, LinkTask, thermal->nodeCount, THERMAL_MIN_RANGE, thermal );
	}

	// Compact in ascending node order. A list never moves past its own slot range, so no unread slot is overwritten.
	int32_t total = 0;
	thermal->linkStart[0] = 0;
	for ( int32_t i = 0; i < thermal->nodeCount; ++i )
	{
		int32_t count = thermal->linkStart[i + 1];
		const int32_t* slots = thermal->linkTargets + (size_t)i * (size_t)thermal->def.maxLinksPerNode;
		memmove( thermal->linkTargets + total, slots, (size_t)count * sizeof( int32_t ) );
		total += count;
		thermal->linkStart[i + 1] = total;
	}

	thermal->linkCount = total;
	thermal->linksDirty = false;
}

// Sources and requests

static bool NodeOverlapsSphere( const b3vThermalNode* node, b3Vec3 center, float radius )
{
	float reach = radius + node->radius;
	return reach >= 0.0f && b3LengthSquared( b3Sub( node->position, center ) ) <= reach * reach;
}

bool b3vThermal_AddHeatSource( b3vThermal* thermal, const b3vHeatSourceDef* def )
{
	if ( def == NULL || (uint32_t)def->type > (uint32_t)b3v_heatForcedExtinguish ||
		 b3IsValidPosition( def->position ) == false || IsNonNegative( def->radius ) == false ||
		 IsNonNegative( def->rate ) == false || isfinite( def->lifetime ) == 0 )
	{
		b3vLog( "b3vThermal_AddHeatSource: invalid heat source definition" );
		return false;
	}

	if ( thermal->sourceCount == thermal->def.heatSourceCapacity )
	{
		return false;
	}

	b3vHeatSource* source = thermal->sources + thermal->sourceCount;
	source->position = b3vToLocal( thermal->def.anchor, def->position );
	source->radius = def->radius;
	source->rate = def->rate;
	source->remaining = def->lifetime;
	source->type = (uint32_t)def->type;
	source->padding = 0u;
	thermal->sourceCount += 1;
	return true;
}

// Serial in insertion order so the float sums of overlapping sources are reproducible.
static void ApplyHeatSources( b3vThermal* thermal, float timeStep )
{
	int32_t kept = 0;
	for ( int32_t s = 0; s < thermal->sourceCount; ++s )
	{
		b3vHeatSource source = thermal->sources[s];

		for ( int32_t j = 0; j < thermal->nodeCount; ++j )
		{
			if ( NodeOverlapsSphere( thermal->nodes + j, source.position, source.radius ) == false )
			{
				continue;
			}

			if ( source.type == (uint32_t)b3v_heatRise )
			{
				thermal->sourceInput[j] += source.rate;
			}
			else if ( source.type == (uint32_t)b3v_heatForcedIgnite )
			{
				thermal->transition[j] |= (uint8_t)THERMAL_PENDING_IGNITE;
			}
			else
			{
				thermal->transition[j] |= (uint8_t)THERMAL_PENDING_EXTINGUISH;
			}
		}

		source.remaining -= timeStep;
		if ( source.remaining > 0.0f )
		{
			thermal->sources[kept++] = source;
		}
	}

	thermal->sourceCount = kept;
}

void b3vThermal_IgniteNode( b3vThermal* thermal, int32_t nodeIndex )
{
	if ( IsValidIndex( thermal, nodeIndex ) )
	{
		thermal->transition[nodeIndex] |= (uint8_t)THERMAL_PENDING_IGNITE;
	}
}

void b3vThermal_ExtinguishNode( b3vThermal* thermal, int32_t nodeIndex )
{
	if ( IsValidIndex( thermal, nodeIndex ) )
	{
		thermal->transition[nodeIndex] |= (uint8_t)THERMAL_PENDING_EXTINGUISH;
	}
}

void b3vThermal_ResetNode( b3vThermal* thermal, int32_t nodeIndex )
{
	if ( IsValidIndex( thermal, nodeIndex ) == false )
	{
		return;
	}

	b3vThermalNode* node = thermal->nodes + nodeIndex;
	node->heatAccum = 0.0f;
	node->burnElapsed = 0.0f;
	node->incomingDir = b3Vec3_zero;
	node->burnProgress = 0.0f;
	node->flameTilt = b3Vec3_zero;
	node->state = (uint8_t)b3v_thermalIdle;
	node->flags &= (uint8_t)B3V_NODE_NONFLAMMABLE;
	thermal->transition[nodeIndex] = 0u;
}

// State machine

static uint8_t EventCode( b3vThermalEventType type )
{
	return (uint8_t)( (int32_t)type + 1 );
}

static void Ignite( b3vThermalNode* node, b3Vec3 incomingDir )
{
	node->state = (uint8_t)b3v_thermalBurning;
	node->burnElapsed = 0.0f;
	node->burnProgress = 0.0f;
	node->incomingDir = incomingDir;
	node->flameTilt = b3Vec3_zero;
	node->flags &= (uint8_t)( ~B3V_NODE_EXTINGUISHED & 0xFFu );
}

static void Extinguish( b3vThermalNode* node, float wetness )
{
	node->state = (uint8_t)b3v_thermalIdle;
	node->heatAccum = -node->igniteTime * wetness;
	node->burnElapsed = 0.0f;
	node->burnProgress = 0.0f;
	node->incomingDir = b3Vec3_zero;
	node->flameTilt = b3Vec3_zero;
	node->flags &= (uint8_t)( ~B3V_NODE_FORCED_IGNITE & 0xFFu );
	node->flags |= (uint8_t)B3V_NODE_EXTINGUISHED;
}

// A step without exposure: heat is lost and wet nodes dry, both toward zero.
static void Relax( b3vThermalNode* node, float coolingRate, float timeStep )
{
	if ( node->heatAccum > 0.0f )
	{
		node->heatAccum = b3vMaxFloat( 0.0f, node->heatAccum - coolingRate * timeStep );
	}
	else
	{
		node->heatAccum = b3vMinFloat( 0.0f, node->heatAccum + coolingRate * timeStep );
	}
}

// Idle and heating nodes. Neighbors are seen only through prevState, windAtNode and their positions.
static uint8_t AccumulateHeat( b3vThermal* thermal, int32_t i, float timeStep, bool anyBurning )
{
	const b3vThermalDef* def = &thermal->def;
	b3vThermalNode* node = thermal->nodes + i;
	float input = thermal->sourceInput[i];
	b3Vec3 direction = b3Vec3_zero;

	if ( anyBurning == false && input <= 0.0f && node->state == (uint8_t)b3v_thermalIdle && node->heatAccum == 0.0f )
	{
		return 0u;
	}

	if ( anyBurning )
	{
		for ( int32_t k = thermal->linkStart[i]; k < thermal->linkStart[i + 1]; ++k )
		{
			int32_t j = thermal->linkTargets[k];
			if ( thermal->prevState[j] != (uint8_t)b3v_thermalBurning )
			{
				continue;
			}

			b3Vec3 d = b3Normalize( b3Sub( node->position, thermal->nodes[j].position ) );
			float windFactor = b3vClampFloat( 1.0f + def->windSpreadScale * b3Dot( thermal->windAtNode[j], d ),
											  def->minWindFactor, def->maxWindFactor );
			float slopeFactor = 1.0f + def->upSlopeBoost * b3vMaxFloat( 0.0f, b3Dot( d, def->upAxis ) );
			float contribution = def->spreadRate * windFactor * slopeFactor;
			input += contribution;
			direction = b3MulAdd( direction, contribution, d );
		}
	}

	if ( input > 0.0f )
	{
		node->state = (uint8_t)b3v_thermalHeating;
		node->heatAccum += input * timeStep;
	}
	else
	{
		Relax( node, def->coolingRate, timeStep );
	}

	if ( node->state != (uint8_t)b3v_thermalHeating )
	{
		return 0u;
	}

	if ( node->heatAccum >= node->igniteTime )
	{
		float length = b3Length( direction );
		Ignite( node, length < THERMAL_MIN_DIRECTION ? b3Vec3_zero : b3MulSV( 1.0f / length, direction ) );
		return EventCode( b3v_thermalEventIgnited );
	}

	if ( input <= 0.0f && node->heatAccum <= 0.0f )
	{
		node->state = (uint8_t)b3v_thermalIdle;
	}

	return 0u;
}

static b3Vec3 FlameTilt( const b3vThermalDef* def, b3Vec3 wind )
{
	b3Vec3 horizontal = b3MulSub( wind, b3Dot( wind, def->upAxis ), def->upAxis );
	b3Vec3 tilt = b3MulSV( def->windTiltScale, horizontal );
	float length = b3Length( tilt );
	if ( length > def->maxFlameTilt )
	{
		tilt = b3MulSV( def->maxFlameTilt / length, tilt );
	}
	return tilt;
}

static uint8_t AdvanceBurn( b3vThermal* thermal, int32_t i, float timeStep )
{
	b3vThermalNode* node = thermal->nodes + i;
	node->burnElapsed += timeStep;
	node->burnProgress = b3vSaturate( node->burnElapsed / node->burnDuration );

	if ( node->burnElapsed >= node->burnDuration )
	{
		node->state = (uint8_t)b3v_thermalBurnedOut;
		node->burnProgress = 1.0f;
		node->flameTilt = b3Vec3_zero;
		return EventCode( b3v_thermalEventBurnedOut );
	}

	node->flameTilt = FlameTilt( &thermal->def, thermal->windAtNode[i] );
	return 0u;
}

static void UpdateNode( b3vThermal* thermal, int32_t i, float timeStep, bool anyBurning )
{
	b3vThermalNode* node = thermal->nodes + i;
	uint32_t pending = thermal->transition[i];
	uint8_t event = 0u;

	if ( ( node->flags & B3V_NODE_NONFLAMMABLE ) == 0u )
	{
		bool burning = node->state == (uint8_t)b3v_thermalBurning;
		bool unburned = node->state == (uint8_t)b3v_thermalIdle || node->state == (uint8_t)b3v_thermalHeating;
		bool extinguish = ( pending & THERMAL_PENDING_EXTINGUISH ) != 0u;
		bool ignite = ( pending & THERMAL_PENDING_IGNITE ) != 0u;

		// Extinguish wins over forced ignition and over all exposure of the step.
		if ( extinguish && ( burning || node->state == (uint8_t)b3v_thermalHeating ) )
		{
			Extinguish( node, thermal->def.extinguishWetness );
			event = EventCode( b3v_thermalEventExtinguished );
		}
		else if ( extinguish && unburned )
		{
			// An idle node has nothing to put out, so it reports no event and gains no new wetness.
			Relax( node, thermal->def.coolingRate, timeStep );
		}
		else if ( ignite && unburned )
		{
			Ignite( node, b3Vec3_zero );
			node->flags |= (uint8_t)B3V_NODE_FORCED_IGNITE;
			event = EventCode( b3v_thermalEventIgnited );
		}
		else if ( unburned )
		{
			event = AccumulateHeat( thermal, i, timeStep, anyBurning );
		}
		else if ( burning )
		{
			event = AdvanceBurn( thermal, i, timeStep );
		}
	}

	thermal->transition[i] = event;
}

// Step

static void SnapshotTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	ThermalStepContext* context = (ThermalStepContext*)taskContext;
	b3vThermal* thermal = context->thermal;
	uint8_t hasBurning = 0u;

	for ( int32_t j = startIndex; j < endIndex; ++j )
	{
		uint8_t state = thermal->nodes[j].state;
		b3Vec3 wind = b3Vec3_zero;
		if ( state == (uint8_t)b3v_thermalBurning )
		{
			hasBurning = 1u;
			if ( thermal->def.turbulence != NULL )
			{
				wind = b3vTurbulence_SampleWind( thermal->def.turbulence,
												 b3Add( thermal->nodes[j].position, context->windOffset ) );
			}
		}
		thermal->prevState[j] = state;
		thermal->windAtNode[j] = wind;
	}

	if ( hasBurning != 0u && workerIndex >= 0 && workerIndex < B3V_MAX_WORKERS )
	{
		context->workerHasBurning[workerIndex] = 1u;
	}
}

static void UpdateTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const ThermalStepContext* context = (const ThermalStepContext*)taskContext;

	for ( int32_t i = startIndex; i < endIndex; ++i )
	{
		UpdateNode( context->thermal, i, context->timeStep, context->anyBurning );
	}
}

static void CollectEvents( b3vThermal* thermal )
{
	for ( int32_t i = 0; i < thermal->nodeCount; ++i )
	{
		if ( thermal->transition[i] == 0u )
		{
			continue;
		}

		if ( thermal->eventCount == thermal->def.eventCapacity )
		{
			thermal->droppedEvents += 1;
			continue;
		}

		b3vThermalEvent* event = thermal->events + thermal->eventCount;
		memset( event, 0, sizeof( *event ) );
		event->nodeIndex = i;
		event->type = (uint8_t)( thermal->transition[i] - 1u );
		event->time = thermal->time;
		event->position = thermal->nodes[i].position;
		thermal->eventCount += 1;
	}
}

// appendEvents keeps the events of earlier steps, so a caller running several fixed steps per frame
// reports every transition of the frame (b3vSystem_Step).
static void ThermalStep( b3vThermal* thermal, float timeStep, bool appendEvents )
{
	if ( IsNonNegative( timeStep ) == false )
	{
		b3vLog( "b3vThermal_Step: invalid time step" );
		return;
	}

	uint64_t ticks = b3GetTicks();
	thermal->time += timeStep;
	if ( appendEvents == false )
	{
		thermal->eventCount = 0;
		thermal->droppedEvents = 0;
	}

	if ( thermal->linksDirty )
	{
		b3vThermal_RebuildLinks( thermal );
	}

	ApplyHeatSources( thermal, timeStep );

	ThermalStepContext context = { 0 };
	context.thermal = thermal;
	context.windOffset = b3Vec3_zero;
	context.timeStep = timeStep;
	if ( thermal->def.turbulence != NULL )
	{
		context.windOffset = b3SubPos( thermal->def.anchor, b3vTurbulence_GetAnchor( thermal->def.turbulence ) );
	}

	// Two separate loops: every snapshot entry is written before any node is updated, so fire advances
	// at most one link per step and results do not depend on task partitioning.
	b3vRunParallelFor( &thermal->def.taskSystem, SnapshotTask, thermal->nodeCount, THERMAL_MIN_RANGE, &context );
	for ( int32_t w = 0; w < B3V_MAX_WORKERS; ++w )
	{
		if ( context.workerHasBurning[w] != 0u )
		{
			context.anyBurning = true;
			break;
		}
	}
	b3vRunParallelFor( &thermal->def.taskSystem, UpdateTask, thermal->nodeCount, THERMAL_MIN_RANGE, &context );

	CollectEvents( thermal );

	memset( thermal->sourceInput, 0, (size_t)thermal->nodeCount * sizeof( float ) );
	memset( thermal->transition, 0, (size_t)thermal->nodeCount * sizeof( uint8_t ) );

	thermal->stepMilliseconds = b3GetMilliseconds( ticks );
}

void b3vThermal_Step( b3vThermal* thermal, float timeStep )
{
	ThermalStep( thermal, timeStep, false );
}

void b3vThermal_StepAppendEvents( b3vThermal* thermal, float timeStep )
{
	ThermalStep( thermal, timeStep, true );
}

void b3vThermal_ClearEvents( b3vThermal* thermal )
{
	thermal->eventCount = 0;
	thermal->droppedEvents = 0;
}

// Queries

b3vThermalEvents b3vThermal_GetEvents( const b3vThermal* thermal )
{
	b3vThermalEvents events;
	events.events = thermal->events;
	events.count = thermal->eventCount;
	events.droppedCount = thermal->droppedEvents;
	return events;
}

const b3vThermalNode* b3vThermal_GetNodes( const b3vThermal* thermal, int32_t* count )
{
	if ( count != NULL )
	{
		*count = thermal->nodeCount;
	}
	return thermal->nodes;
}

b3vThermalNode b3vThermal_GetNode( const b3vThermal* thermal, int32_t nodeIndex )
{
	if ( IsValidIndex( thermal, nodeIndex ) == false )
	{
		b3vThermalNode empty;
		memset( &empty, 0, sizeof( empty ) );
		return empty;
	}
	return thermal->nodes[nodeIndex];
}

int32_t b3vThermal_GetLinks( const b3vThermal* thermal, int32_t nodeIndex, int32_t* neighbors, int32_t capacity )
{
	if ( IsValidIndex( thermal, nodeIndex ) == false )
	{
		return 0;
	}

	int32_t start = thermal->linkStart[nodeIndex];
	int32_t count = thermal->linkStart[nodeIndex + 1] - start;
	int32_t copied = neighbors != NULL ? b3vClampInt( capacity, 0, count ) : 0;
	if ( copied > 0 )
	{
		memcpy( neighbors, thermal->linkTargets + start, (size_t)copied * sizeof( int32_t ) );
	}
	return count;
}

int32_t b3vThermal_QuerySphere( const b3vThermal* thermal, b3Vec3 localCenter, float radius, int32_t* indices,
								int32_t capacity )
{
	int32_t total = 0;
	for ( int32_t i = 0; i < thermal->nodeCount; ++i )
	{
		if ( NodeOverlapsSphere( thermal->nodes + i, localCenter, radius ) )
		{
			if ( indices != NULL && total < capacity )
			{
				indices[total] = i;
			}
			total += 1;
		}
	}
	return total;
}

b3vThermalBufferView b3vThermal_GetBufferView( const b3vThermal* thermal )
{
	b3vThermalBufferView view;
	view.nodes = thermal->nodes;
	view.nodeCount = thermal->nodeCount;
	view.linkStart = thermal->linkStart;
	view.linkTargets = thermal->linkTargets;
	view.linkCount = thermal->linkCount;
	return view;
}

b3vThermalStats b3vThermal_GetStats( const b3vThermal* thermal )
{
	int32_t stateCounts[4] = { 0, 0, 0, 0 };
	for ( int32_t i = 0; i < thermal->nodeCount; ++i )
	{
		stateCounts[thermal->nodes[i].state & 3u] += 1;
	}

	b3vThermalStats stats;
	stats.nodeCount = thermal->nodeCount;
	stats.linkCount = thermal->linkCount;
	stats.idleCount = stateCounts[b3v_thermalIdle];
	stats.heatingCount = stateCounts[b3v_thermalHeating];
	stats.burningCount = stateCounts[b3v_thermalBurning];
	stats.burnedOutCount = stateCounts[b3v_thermalBurnedOut];
	stats.eventCount = thermal->eventCount;
	stats.droppedEvents = thermal->droppedEvents;
	stats.stepMilliseconds = thermal->stepMilliseconds;
	stats.byteCount = thermal->byteCount;
	return stats;
}

b3Pos b3vThermal_GetAnchor( const b3vThermal* thermal )
{
	return thermal->def.anchor;
}

// Debug draw

static uint32_t NodeColor( const b3vThermalNode* node )
{
	if ( ( node->flags & B3V_NODE_NONFLAMMABLE ) != 0u )
	{
		return THERMAL_COLOR_NONFLAMMABLE;
	}

	switch ( (b3vThermalState)node->state )
	{
		case b3v_thermalHeating:
			return THERMAL_COLOR_HEATING;
		case b3v_thermalBurning:
			return THERMAL_COLOR_BURNING;
		case b3v_thermalBurnedOut:
			return THERMAL_COLOR_BURNED_OUT;
		case b3v_thermalIdle:
		default:
			return THERMAL_COLOR_IDLE;
	}
}

static bool HasLink( const b3vThermal* thermal, int32_t from, int32_t to )
{
	for ( int32_t k = thermal->linkStart[from]; k < thermal->linkStart[from + 1]; ++k )
	{
		if ( thermal->linkTargets[k] == to )
		{
			return true;
		}
	}
	return false;
}

void b3vThermal_Draw( const b3vThermal* thermal, const b3vDebugDraw* draw )
{
	if ( thermal == NULL || draw == NULL )
	{
		return;
	}

	b3Pos anchor = thermal->def.anchor;
	b3Vec3 center = b3vToLocal( anchor, draw->cullCenter );
	int32_t budget = draw->maxPrimitives;

	if ( ( draw->flags & B3V_DRAW_THERMAL_NODES ) != 0u )
	{
		for ( int32_t i = 0; i < thermal->nodeCount && budget > 0; ++i )
		{
			const b3vThermalNode* node = thermal->nodes + i;
			if ( NodeOverlapsSphere( node, center, draw->cullRadius ) == false )
			{
				continue;
			}

			b3Pos position = b3vToWorld( anchor, node->position );
			if ( draw->drawPointFcn != NULL )
			{
				draw->drawPointFcn( position, THERMAL_POINT_SIZE, NodeColor( node ), draw->context );
				budget -= 1;
			}

			if ( node->state == (uint8_t)b3v_thermalBurning && draw->drawArrowFcn != NULL && budget > 0 )
			{
				b3Vec3 flame = b3MulSV( 2.0f * node->radius, b3Add( thermal->def.upAxis, node->flameTilt ) );
				draw->drawArrowFcn( position, b3vToWorld( anchor, b3Add( node->position, flame ) ),
									THERMAL_COLOR_BURNING, draw->context );
				budget -= 1;
			}
		}
	}

	if ( ( draw->flags & B3V_DRAW_THERMAL_LINKS ) != 0u && draw->drawSegmentFcn != NULL )
	{
		for ( int32_t i = 0; i < thermal->nodeCount && budget > 0; ++i )
		{
			for ( int32_t k = thermal->linkStart[i]; k < thermal->linkStart[i + 1] && budget > 0; ++k )
			{
				int32_t j = thermal->linkTargets[k];

				// A mutual pair is drawn once, from its lower index.
				if ( j < i && HasLink( thermal, j, i ) )
				{
					continue;
				}

				if ( NodeOverlapsSphere( thermal->nodes + i, center, draw->cullRadius ) == false &&
					 NodeOverlapsSphere( thermal->nodes + j, center, draw->cullRadius ) == false )
				{
					continue;
				}

				draw->drawSegmentFcn( b3vToWorld( anchor, thermal->nodes[i].position ),
									  b3vToWorld( anchor, thermal->nodes[j].position ), THERMAL_COLOR_LINK,
									  draw->context );
				budget -= 1;
			}
		}
	}
}
