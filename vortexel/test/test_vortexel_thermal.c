// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_thermal.h"

#if defined( B3V_PHYSICS_HEADER ) || defined( B3V_BRIDGE_HEADER ) || defined( B3V_SYSTEM_HEADER )
#error "vortexel_thermal.h must not pull a higher module"
#endif

#include "vortexel_internal.h"
#include "vortexel_test_helpers.h"
#include "vortexel_test_macros.h"

#include <stdlib.h>
#include <string.h>

int VortexelThermalTest( void );

#define TEST_DT ( 1.0f / 60.0f )

// Fixtures

static b3vThermalNodeDef MakeNodeDef( float x, float y, float z )
{
	b3vThermalNodeDef def = b3vDefaultThermalNodeDef();
	b3Vec3 p = { x, y, z };
	def.position = b3vVec3ToPos( p );
	return def;
}

static int32_t AddNode( b3vThermal* thermal, float x, float y, float z )
{
	b3vThermalNodeDef def = MakeNodeDef( x, y, z );
	return b3vThermal_AddNodes( thermal, &def, 1 );
}

static bool AddSource( b3vThermal* thermal, b3vHeatSourceType type, b3Vec3 center, float radius, float rate,
					   float lifetime )
{
	b3vHeatSourceDef def;
	def.type = type;
	def.position = b3vVec3ToPos( center );
	def.radius = radius;
	def.rate = rate;
	def.lifetime = lifetime;
	return b3vThermal_AddHeatSource( thermal, &def );
}

static void StepMany( b3vThermal* thermal, int32_t stepCount )
{
	for ( int32_t i = 0; i < stepCount; ++i )
	{
		b3vThermal_Step( thermal, TEST_DT );
	}
}

static bool IsZeroVector( b3Vec3 v )
{
	return v.x == 0.0f && v.y == 0.0f && v.z == 0.0f;
}

static bool HasSingleEvent( const b3vThermal* thermal, int32_t nodeIndex, b3vThermalEventType type )
{
	b3vThermalEvents events = b3vThermal_GetEvents( thermal );
	return events.count == 1 && events.events[0].nodeIndex == nodeIndex && events.events[0].type == (uint8_t)type;
}

// Records the step at which each node first ignited. Untouched entries keep their value.
static void RecordIgnitions( const b3vThermal* thermal, int32_t step, int32_t* ignitionStep )
{
	b3vThermalEvents events = b3vThermal_GetEvents( thermal );
	for ( int32_t i = 0; i < events.count; ++i )
	{
		if ( events.events[i].type == (uint8_t)b3v_thermalEventIgnited &&
			 ignitionStep[events.events[i].nodeIndex] == 0 )
		{
			ignitionStep[events.events[i].nodeIndex] = step;
		}
	}
}

// H1

static int Layouts( void )
{
	VENSURE( sizeof( b3vThermalNode ) == 64 );
	VENSURE( offsetof( b3vThermalNode, position ) == 0 );
	VENSURE( offsetof( b3vThermalNode, radius ) == 12 );
	VENSURE( offsetof( b3vThermalNode, igniteTime ) == 16 );
	VENSURE( offsetof( b3vThermalNode, burnDuration ) == 20 );
	VENSURE( offsetof( b3vThermalNode, heatAccum ) == 24 );
	VENSURE( offsetof( b3vThermalNode, burnElapsed ) == 28 );
	VENSURE( offsetof( b3vThermalNode, incomingDir ) == 32 );
	VENSURE( offsetof( b3vThermalNode, burnProgress ) == 44 );
	VENSURE( offsetof( b3vThermalNode, flameTilt ) == 48 );
	VENSURE( offsetof( b3vThermalNode, state ) == 60 );
	VENSURE( offsetof( b3vThermalNode, flags ) == 61 );
	VENSURE( offsetof( b3vThermalNode, padding ) == 62 );

	VENSURE( sizeof( b3vThermalEvent ) == 24 );
	VENSURE( offsetof( b3vThermalEvent, nodeIndex ) == 0 );
	VENSURE( offsetof( b3vThermalEvent, type ) == 4 );
	VENSURE( offsetof( b3vThermalEvent, time ) == 8 );
	VENSURE( offsetof( b3vThermalEvent, position ) == 12 );

	VENSURE( sizeof( b3vHeatSource ) == 32 );
	VENSURE( offsetof( b3vHeatSource, position ) == 0 );
	VENSURE( offsetof( b3vHeatSource, radius ) == 12 );
	VENSURE( offsetof( b3vHeatSource, rate ) == 16 );
	VENSURE( offsetof( b3vHeatSource, remaining ) == 20 );
	VENSURE( offsetof( b3vHeatSource, type ) == 24 );
	VENSURE( offsetof( b3vHeatSource, padding ) == 28 );

	b3vThermalDef def = b3vDefaultThermalDef();
	VENSURE( def.turbulence == NULL );
	VENSURE( def.nodeCapacity == 32768 );
	VENSURE( def.maxLinksPerNode == 12 );
	VENSURE( def.linkDistanceScale == 1.25f );
	VENSURE( def.coolingRate == 0.5f );
	VENSURE( def.spreadRate == 1.0f );
	VENSURE( def.windSpreadScale == 0.25f );
	VENSURE( def.minWindFactor == 0.25f );
	VENSURE( def.maxWindFactor == 4.0f );
	VENSURE( def.upSlopeBoost == 1.0f );
	VENSURE( def.windTiltScale == 0.15f );
	VENSURE( def.maxFlameTilt == 1.0f );
	VENSURE( def.extinguishWetness == 1.0f );
	VENSURE( def.upAxis.x == 0.0f && def.upAxis.y == 1.0f && def.upAxis.z == 0.0f );
	VENSURE( def.heatSourceCapacity == 256 );
	VENSURE( def.eventCapacity == 4096 );
	VENSURE( def.nodeBucketCount == 16384 );
	VENSURE( def.internalValue == B3V_SECRET_COOKIE );

	b3vThermalNodeDef nodeDef = b3vDefaultThermalNodeDef();
	VENSURE( nodeDef.radius == 0.5f );
	VENSURE( nodeDef.igniteTime == 2.0f );
	VENSURE( nodeDef.burnDuration == 5.0f );
	VENSURE( nodeDef.flammable );

	return 0;
}

// H2

static int StateMachine( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	VENSURE( AddNode( thermal, 0.0f, 0.0f, 0.0f ) == 0 );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalIdle );
	VENSURE( AddSource( thermal, b3v_heatRise, b3Vec3_zero, 0.1f, 1.0f, 100.0f ) );

	int32_t ignitedStep = 0;
	int32_t burnedStep = 0;
	int32_t eventTotal = 0;
	float lastProgress = 0.0f;

	for ( int32_t step = 1; step <= 600; ++step )
	{
		b3vThermal_Step( thermal, TEST_DT );

		b3vThermalEvents events = b3vThermal_GetEvents( thermal );
		eventTotal += events.count;
		for ( int32_t i = 0; i < events.count; ++i )
		{
			const b3vThermalEvent* event = events.events + i;
			VENSURE( event->nodeIndex == 0 );
			VENSURE_SMALL( event->time - (float)step * TEST_DT, 1.0e-3f );
			VENSURE( IsZeroVector( event->position ) );
			if ( event->type == (uint8_t)b3v_thermalEventIgnited )
			{
				VENSURE( ignitedStep == 0 && burnedStep == 0 );
				ignitedStep = step;
				VENSURE( b3vThermal_GetNode( thermal, 0 ).burnProgress == 0.0f );
			}
			else
			{
				VENSURE( event->type == (uint8_t)b3v_thermalEventBurnedOut );
				VENSURE( ignitedStep > 0 && burnedStep == 0 );
				burnedStep = step;
			}
		}

		b3vThermalNode node = b3vThermal_GetNode( thermal, 0 );
		VENSURE( node.burnProgress >= lastProgress );
		VENSURE( node.burnProgress <= 1.0f );
		lastProgress = node.burnProgress;

		if ( ignitedStep == 0 )
		{
			VENSURE( node.state == b3v_thermalHeating );
			VENSURE( node.burnProgress == 0.0f );
		}
		else if ( burnedStep == 0 )
		{
			VENSURE( node.state == b3v_thermalBurning );
		}
		else
		{
			VENSURE( node.state == b3v_thermalBurnedOut );
		}
	}

	VENSURE( 119 <= ignitedStep && ignitedStep <= 121 );
	VENSURE( 299 <= burnedStep - ignitedStep && burnedStep - ignitedStep <= 301 );
	VENSURE( eventTotal == 2 );
	VENSURE( lastProgress == 1.0f );

	b3vThermalStats stats = b3vThermal_GetStats( thermal );
	VENSURE( stats.nodeCount == 1 );
	VENSURE( stats.burnedOutCount == 1 );
	VENSURE( stats.idleCount == 0 && stats.heatingCount == 0 && stats.burningCount == 0 );

	b3vThermal_Destroy( thermal );
	return 0;
}

// H3

static int Cooling( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	AddNode( thermal, 0.0f, 0.0f, 0.0f );
	VENSURE( AddSource( thermal, b3v_heatRise, b3Vec3_zero, 0.1f, 1.0f, 1.0f ) );

	float peak = 0.0f;
	float accum = 0.0f;
	int32_t step = 0;
	while ( step < 70 )
	{
		b3vThermal_Step( thermal, TEST_DT );
		step += 1;
		accum = b3vThermal_GetNode( thermal, 0 ).heatAccum;
		if ( accum <= peak )
		{
			break;
		}
		peak = accum;
	}

	VENSURE( step < 70 );
	VENSURE_SMALL( peak - 1.0f, 1.5f * TEST_DT );
	VENSURE_SMALL( peak - accum - def.coolingRate * TEST_DT, 1.0e-5f );

	int32_t decaySteps = 1;
	while ( accum > 0.0f && decaySteps < 200 )
	{
		VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalHeating );
		float previous = accum;
		b3vThermal_Step( thermal, TEST_DT );
		VENSURE( b3vThermal_GetEvents( thermal ).count == 0 );
		accum = b3vThermal_GetNode( thermal, 0 ).heatAccum;
		VENSURE( accum >= 0.0f );
		if ( accum > 0.0f )
		{
			VENSURE_SMALL( previous - accum - def.coolingRate * TEST_DT, 1.0e-5f );
		}
		decaySteps += 1;
	}

	VENSURE( accum == 0.0f );
	VENSURE( 117 <= decaySteps && decaySteps <= 124 );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalIdle );

	b3vThermal_Destroy( thermal );
	return 0;
}

// H4

static int ForcedIgniteAndExtinguish( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	AddNode( thermal, 0.0f, 0.0f, 0.0f );
	b3vThermalNodeDef stone = MakeNodeDef( 0.75f, 0.0f, 0.0f );
	stone.flammable = false;
	VENSURE( b3vThermal_AddNodes( thermal, &stone, 1 ) == 1 );

	VENSURE( AddSource( thermal, b3v_heatForcedIgnite, b3Vec3_zero, 1.0f, 0.0f, 0.0f ) );
	b3vThermal_Step( thermal, TEST_DT );

	b3vThermalNode node = b3vThermal_GetNode( thermal, 0 );
	VENSURE( node.state == b3v_thermalBurning );
	VENSURE( IsZeroVector( node.incomingDir ) );
	VENSURE( node.burnElapsed == 0.0f );
	VENSURE( ( node.flags & B3V_NODE_FORCED_IGNITE ) != 0 );
	VENSURE( HasSingleEvent( thermal, 0, b3v_thermalEventIgnited ) );
	VENSURE( b3vThermal_GetNode( thermal, 1 ).state == b3v_thermalIdle );
	VENSURE( ( b3vThermal_GetNode( thermal, 1 ).flags & B3V_NODE_NONFLAMMABLE ) != 0 );

	// The single step source is gone, so the node keeps burning on its own.
	StepMany( thermal, 10 );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalBurning );
	VENSURE( b3vThermal_GetNode( thermal, 1 ).heatAccum == 0.0f );

	VENSURE( AddSource( thermal, b3v_heatForcedExtinguish, b3Vec3_zero, 1.0f, 0.0f, 0.0f ) );
	b3vThermal_Step( thermal, TEST_DT );

	node = b3vThermal_GetNode( thermal, 0 );
	VENSURE( node.state == b3v_thermalIdle );
	VENSURE( node.heatAccum == -node.igniteTime );
	VENSURE( node.burnElapsed == 0.0f && node.burnProgress == 0.0f );
	VENSURE( IsZeroVector( node.flameTilt ) );
	VENSURE( ( node.flags & B3V_NODE_EXTINGUISHED ) != 0 );
	VENSURE( ( node.flags & B3V_NODE_FORCED_IGNITE ) == 0 );
	VENSURE( HasSingleEvent( thermal, 0, b3v_thermalEventExtinguished ) );

	// A wet node dries toward zero without input.
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE_SMALL( b3vThermal_GetNode( thermal, 0 ).heatAccum - ( -2.0f + def.coolingRate * TEST_DT ), 1.0e-5f );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalIdle );
	StepMany( thermal, 300 );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).heatAccum == 0.0f );

	// Re-ignition right after extinguishing needs twice the ignite time.
	b3vThermal_IgniteNode( thermal, 0 );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalBurning );
	b3vThermal_ExtinguishNode( thermal, 0 );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).heatAccum == -2.0f );
	VENSURE( AddSource( thermal, b3v_heatRise, b3Vec3_zero, 0.1f, 1.0f, 100.0f ) );

	int32_t ignitedStep = 0;
	for ( int32_t step = 1; step <= 300 && ignitedStep == 0; ++step )
	{
		b3vThermal_Step( thermal, TEST_DT );
		if ( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalBurning )
		{
			ignitedStep = step;
		}
	}
	VENSURE( 239 <= ignitedStep && ignitedStep <= 241 );
	VENSURE( ( b3vThermal_GetNode( thermal, 0 ).flags & B3V_NODE_EXTINGUISHED ) == 0 );

	b3vThermal_Destroy( thermal );
	return 0;
}

static int ForcedPrecedenceAndReset( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	b3vThermalNodeDef quick = MakeNodeDef( 0.0f, 0.0f, 0.0f );
	quick.burnDuration = 0.1f;
	VENSURE( b3vThermal_AddNodes( thermal, &quick, 1 ) == 0 );

	// Extinguish wins over ignite: the idle node stays idle and reports no event.
	b3vThermal_IgniteNode( thermal, 0 );
	b3vThermal_ExtinguishNode( thermal, 0 );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalIdle );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).heatAccum == 0.0f );
	VENSURE( b3vThermal_GetEvents( thermal ).count == 0 );

	// Pending requests last for one step only.
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalIdle );

	// A heating node accepts a forced extinguish.
	VENSURE( AddSource( thermal, b3v_heatRise, b3Vec3_zero, 0.1f, 1.0f, 0.0f ) );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalHeating );
	VENSURE( AddSource( thermal, b3v_heatForcedIgnite, b3Vec3_zero, 0.1f, 0.0f, 0.0f ) );
	VENSURE( AddSource( thermal, b3v_heatForcedExtinguish, b3Vec3_zero, 0.1f, 0.0f, 0.0f ) );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalIdle );
	VENSURE( HasSingleEvent( thermal, 0, b3v_thermalEventExtinguished ) );

	// Burn out, then ignition requests are ignored until the node is reset.
	b3vThermal_IgniteNode( thermal, 0 );
	StepMany( thermal, 20 );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalBurnedOut );
	b3vThermal_IgniteNode( thermal, 0 );
	b3vThermal_ExtinguishNode( thermal, 0 );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalBurnedOut );
	VENSURE( b3vThermal_GetEvents( thermal ).count == 0 );

	b3vThermal_ResetNode( thermal, 0 );
	b3vThermalNode node = b3vThermal_GetNode( thermal, 0 );
	VENSURE( node.state == b3v_thermalIdle );
	VENSURE( node.heatAccum == 0.0f && node.burnElapsed == 0.0f && node.burnProgress == 0.0f );
	VENSURE( IsZeroVector( node.incomingDir ) && IsZeroVector( node.flameTilt ) );
	VENSURE( node.flags == 0 );

	b3vThermal_IgniteNode( thermal, 0 );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).state == b3v_thermalBurning );

	// Out of range indices are ignored.
	b3vThermal_IgniteNode( thermal, -1 );
	b3vThermal_IgniteNode( thermal, 1 );
	b3vThermal_ExtinguishNode( thermal, 1 );
	b3vThermal_ResetNode( thermal, 1 );
	VENSURE( b3vThermal_GetNode( thermal, 1 ).radius == 0.0f );

	b3vThermal_Destroy( thermal );
	return 0;
}

// Requests an extinguish of the node at the origin, directly or through a heat source.
static void QueueExtinguish( b3vThermal* thermal, bool fromSource )
{
	if ( fromSource )
	{
		AddSource( thermal, b3v_heatForcedExtinguish, b3Vec3_zero, 0.1f, 0.0f, 0.0f );
	}
	else
	{
		b3vThermal_ExtinguishNode( thermal, 0 );
	}
}

static int IsUntouchedIdle( const b3vThermal* thermal )
{
	b3vThermalNode node = b3vThermal_GetNode( thermal, 0 );
	VENSURE( node.state == b3v_thermalIdle );
	VENSURE( node.heatAccum == 0.0f );
	VENSURE( node.flags == 0 );
	VENSURE( b3vThermal_GetEvents( thermal ).count == 0 );
	return 0;
}

static int ExtinguishOverridesExposure( bool fromSource )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	// One step of any exposure used here is enough to ignite the target.
	b3vThermalNodeDef target = MakeNodeDef( 0.0f, 0.0f, 0.0f );
	target.igniteTime = 0.01f;
	VENSURE( b3vThermal_AddNodes( thermal, &target, 1 ) == 0 );
	VENSURE( AddNode( thermal, 1.0f, 0.0f, 0.0f ) == 1 );

	// Heat source against extinguish.
	VENSURE( AddSource( thermal, b3v_heatRise, b3Vec3_zero, 0.1f, 1000.0f, 0.0f ) );
	QueueExtinguish( thermal, fromSource );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( IsUntouchedIdle( thermal ) == 0 );

	// Heat source and both kinds of forced ignition against extinguish.
	VENSURE( AddSource( thermal, b3v_heatRise, b3Vec3_zero, 0.1f, 1000.0f, 0.0f ) );
	VENSURE( AddSource( thermal, b3v_heatForcedIgnite, b3Vec3_zero, 0.1f, 0.0f, 0.0f ) );
	b3vThermal_IgniteNode( thermal, 0 );
	QueueExtinguish( thermal, fromSource );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( IsUntouchedIdle( thermal ) == 0 );

	// Burning neighbor against extinguish.
	b3vThermal_IgniteNode( thermal, 1 );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 1 ).state == b3v_thermalBurning );
	QueueExtinguish( thermal, fromSource );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( IsUntouchedIdle( thermal ) == 0 );
	VENSURE( b3vThermal_GetNode( thermal, 1 ).state == b3v_thermalBurning );

	// The request lasts one step, after which the same neighbor ignites the target.
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( HasSingleEvent( thermal, 0, b3v_thermalEventIgnited ) );

	// A wet idle node keeps drying but gains no exposure.
	QueueExtinguish( thermal, fromSource );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetNode( thermal, 0 ).heatAccum == -target.igniteTime );
	VENSURE( AddSource( thermal, b3v_heatRise, b3Vec3_zero, 0.1f, 1000.0f, 0.0f ) );
	QueueExtinguish( thermal, fromSource );
	b3vThermal_Step( thermal, TEST_DT );
	b3vThermalNode node = b3vThermal_GetNode( thermal, 0 );
	VENSURE( node.state == b3v_thermalIdle );
	VENSURE_SMALL( node.heatAccum - ( -target.igniteTime + def.coolingRate * TEST_DT ), 1.0e-6f );
	VENSURE( b3vThermal_GetEvents( thermal ).count == 0 );

	b3vThermal_Destroy( thermal );
	return 0;
}

static int ForcedSources( void )
{
	VENSURE( ForcedIgniteAndExtinguish() == 0 );
	VENSURE( ForcedPrecedenceAndReset() == 0 );
	VENSURE( ExtinguishOverridesExposure( false ) == 0 );
	VENSURE( ExtinguishOverridesExposure( true ) == 0 );
	return 0;
}

// H5

static int LinkLattice( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );

	for ( int32_t z = 0; z < 5; ++z )
	{
		for ( int32_t y = 0; y < 5; ++y )
		{
			for ( int32_t x = 0; x < 5; ++x )
			{
				AddNode( thermal, (float)x, (float)y, (float)z );
			}
		}
	}

	int32_t raisedA = AddNode( thermal, 20.0f, 0.0f, 0.0f );
	int32_t raisedB = AddNode( thermal, 21.0f, 0.5f, 0.0f );
	int32_t farA = AddNode( thermal, 30.0f, 0.0f, 0.0f );
	int32_t farB = AddNode( thermal, 32.0f, 0.0f, 0.0f );
	b3vThermal_RebuildLinks( thermal );

	int32_t links[16];
	for ( int32_t z = 0; z < 5; ++z )
	{
		for ( int32_t y = 0; y < 5; ++y )
		{
			for ( int32_t x = 0; x < 5; ++x )
			{
				int32_t index = x + 5 * ( y + 5 * z );
				int32_t expected = ( x > 0 ) + ( x < 4 ) + ( y > 0 ) + ( y < 4 ) + ( z > 0 ) + ( z < 4 );
				int32_t count = b3vThermal_GetLinks( thermal, index, links, 16 );
				VENSURE( count == expected );
				// Equal distances order by index.
				for ( int32_t k = 1; k < count; ++k )
				{
					VENSURE( links[k - 1] < links[k] );
				}
			}
		}
	}

	VENSURE( b3vThermal_GetLinks( thermal, raisedA, links, 16 ) == 1 && links[0] == raisedB );
	VENSURE( b3vThermal_GetLinks( thermal, raisedB, links, 16 ) == 1 && links[0] == raisedA );
	VENSURE( b3vThermal_GetLinks( thermal, farA, links, 16 ) == 0 );
	VENSURE( b3vThermal_GetLinks( thermal, farB, links, 16 ) == 0 );

	// The link count is reported even when the output is too small.
	links[1] = -7;
	VENSURE( b3vThermal_GetLinks( thermal, 62, links, 1 ) == 6 );
	VENSURE( links[1] == -7 );
	VENSURE( b3vThermal_GetLinks( thermal, 62, NULL, 0 ) == 6 );

	b3vThermalBufferView view = b3vThermal_GetBufferView( thermal );
	VENSURE( view.nodeCount == 129 );
	VENSURE( view.linkStart[0] == 0 );
	VENSURE( view.linkStart[view.nodeCount] == view.linkCount );
	VENSURE( view.linkCount == b3vThermal_GetStats( thermal ).linkCount );
	for ( int32_t i = 0; i < view.nodeCount; ++i )
	{
		int32_t count = b3vThermal_GetLinks( thermal, i, links, 16 );
		VENSURE( count == view.linkStart[i + 1] - view.linkStart[i] );
		VENSURE( memcmp( links, view.linkTargets + view.linkStart[i], (size_t)count * sizeof( int32_t ) ) == 0 );
	}

	// New nodes have no links until the next step rebuilds the graph.
	int32_t late = AddNode( thermal, 22.0f, 0.5f, 0.0f );
	VENSURE( b3vThermal_GetLinks( thermal, late, links, 16 ) == 0 );
	VENSURE( b3vThermal_GetLinks( thermal, raisedB, links, 16 ) == 1 );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetLinks( thermal, late, links, 16 ) == 1 && links[0] == raisedB );
	VENSURE( b3vThermal_GetLinks( thermal, raisedB, links, 16 ) == 2 );
	VENSURE( links[0] == late && links[1] == raisedA );

	b3vThermal_Clear( thermal );
	view = b3vThermal_GetBufferView( thermal );
	VENSURE( view.nodeCount == 0 && view.linkCount == 0 );
	VENSURE( AddNode( thermal, 0.0f, 0.0f, 0.0f ) == 0 );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetLinks( thermal, 0, links, 16 ) == 0 );

	b3vThermal_Destroy( thermal );
	return 0;
}

static int LinkCap( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	def.nodeCapacity = 7;
	def.maxLinksPerNode = 3;
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );

	AddNode( thermal, 0.0f, 0.0f, 0.0f );
	AddNode( thermal, 0.9f, 0.0f, 0.0f );
	int32_t nearest = AddNode( thermal, -0.5f, 0.0f, 0.0f );
	AddNode( thermal, 0.0f, 1.0f, 0.0f );
	int32_t third = AddNode( thermal, 0.0f, -0.7f, 0.0f );
	int32_t second = AddNode( thermal, 0.0f, 0.0f, 0.6f );

	// Capacity is all or nothing.
	b3vThermalNodeDef pair[2] = { MakeNodeDef( 0.0f, 0.0f, -0.8f ), MakeNodeDef( 5.0f, 0.0f, 0.0f ) };
	VENSURE( b3vThermal_AddNodes( thermal, pair, 2 ) == -1 );
	VENSURE( b3vThermal_GetStats( thermal ).nodeCount == 6 );

	// An invalid definition rejects the whole batch.
	pair[1].radius = -1.0f;
	VENSURE( b3vThermal_AddNodes( thermal, pair, 2 ) == -1 );
	pair[0].burnDuration = 0.0f;
	VENSURE( b3vThermal_AddNodes( thermal, pair, 1 ) == -1 );
	VENSURE( b3vThermal_GetStats( thermal ).nodeCount == 6 );

	VENSURE( AddNode( thermal, 0.0f, 0.0f, -0.8f ) == 6 );
	b3vThermal_RebuildLinks( thermal );

	int32_t links[8];
	VENSURE( b3vThermal_GetLinks( thermal, 0, links, 8 ) == 3 );
	VENSURE( links[0] == nearest && links[1] == second && links[2] == third );

	b3vThermal_Destroy( thermal );
	return 0;
}

typedef struct LinkCandidate
{
	float distanceSquared;
	int32_t index;
} LinkCandidate;

static int CompareCandidates( const void* a, const void* b )
{
	const LinkCandidate* ca = (const LinkCandidate*)a;
	const LinkCandidate* cb = (const LinkCandidate*)b;
	if ( ca->distanceSquared != cb->distanceSquared )
	{
		return ca->distanceSquared < cb->distanceSquared ? -1 : 1;
	}
	return ca->index - cb->index;
}

#define RANDOM_NODE_COUNT 400

static void AddRandomNodes( b3vThermal* thermal, b3vRandom* random )
{
	for ( int32_t i = 0; i < RANDOM_NODE_COUNT; ++i )
	{
		float x = b3vRandomRange( random, -5.0f, 5.0f );
		float y = b3vRandomRange( random, -3.0f, 3.0f );
		float z = b3vRandomRange( random, -5.0f, 5.0f );
		b3vThermalNodeDef def = MakeNodeDef( x, y, z );
		def.radius = b3vRandomRange( random, 0.2f, 0.8f );
		b3vThermal_AddNodes( thermal, &def, 1 );
	}
}

static int LinkBruteForce( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	def.taskSystem = TestShuffledTasks( 5 );
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	b3vRandom random = b3vMakeRandom( 11u, 5u );
	AddRandomNodes( thermal, &random );
	b3vThermal_RebuildLinks( thermal );

	int32_t count = 0;
	const b3vThermalNode* nodes = b3vThermal_GetNodes( thermal, &count );
	VENSURE( count == RANDOM_NODE_COUNT );

	static LinkCandidate candidates[RANDOM_NODE_COUNT];
	int32_t cappedNodes = 0;
	for ( int32_t i = 0; i < count; ++i )
	{
		int32_t candidateCount = 0;
		for ( int32_t j = 0; j < count; ++j )
		{
			float reach = ( nodes[i].radius + nodes[j].radius ) * def.linkDistanceScale;
			float distanceSquared = b3LengthSquared( b3Sub( nodes[j].position, nodes[i].position ) );
			if ( j != i && distanceSquared <= reach * reach )
			{
				candidates[candidateCount].distanceSquared = distanceSquared;
				candidates[candidateCount].index = j;
				candidateCount += 1;
			}
		}

		qsort( candidates, (size_t)candidateCount, sizeof( LinkCandidate ), CompareCandidates );
		cappedNodes += candidateCount > def.maxLinksPerNode;
		int32_t expected = b3vMinInt( candidateCount, def.maxLinksPerNode );

		int32_t links[12];
		VENSURE( b3vThermal_GetLinks( thermal, i, links, 12 ) == expected );
		for ( int32_t k = 0; k < expected; ++k )
		{
			VENSURE( links[k] == candidates[k].index );
		}
	}
	VENSURE( cappedNodes > 0 );

	b3vThermal_Destroy( thermal );
	return 0;
}

typedef struct DrawCounter
{
	int32_t segments;
	int32_t points;
	int32_t arrows;
} DrawCounter;

static void CountSegment( b3Pos p1, b3Pos p2, uint32_t color, void* context )
{
	B3V_UNUSED( p1 );
	B3V_UNUSED( p2 );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->segments += 1;
}

static void CountPoint( b3Pos p, float size, uint32_t color, void* context )
{
	B3V_UNUSED( p );
	B3V_UNUSED( size );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->points += 1;
}

static void CountArrow( b3Pos from, b3Pos to, uint32_t color, void* context )
{
	B3V_UNUSED( from );
	B3V_UNUSED( to );
	B3V_UNUSED( color );
	( (DrawCounter*)context )->arrows += 1;
}

static int DebugDraw( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	AddNode( thermal, 0.0f, 0.0f, 0.0f );
	AddNode( thermal, 1.0f, 0.0f, 0.0f );
	AddNode( thermal, 2.0f, 0.0f, 0.0f );
	AddNode( thermal, 500.0f, 0.0f, 0.0f );
	b3vThermal_IgniteNode( thermal, 0 );
	b3vThermal_Step( thermal, TEST_DT );

	DrawCounter counter = { 0, 0, 0 };
	b3vDebugDraw draw = b3vDefaultDebugDraw();
	draw.drawSegmentFcn = CountSegment;
	draw.drawPointFcn = CountPoint;
	draw.drawArrowFcn = CountArrow;
	draw.context = &counter;

	b3vThermal_Draw( thermal, &draw );
	VENSURE( counter.segments == 0 && counter.points == 0 && counter.arrows == 0 );

	// The distant node is culled, each linked pair is drawn once and burning nodes add a flame arrow.
	draw.flags = B3V_DRAW_THERMAL_NODES | B3V_DRAW_THERMAL_LINKS;
	b3vThermal_Draw( thermal, &draw );
	VENSURE( counter.points == 3 );
	VENSURE( counter.segments == 2 );
	VENSURE( counter.arrows == 1 );

	counter = (DrawCounter){ 0, 0, 0 };
	draw.maxPrimitives = 2;
	b3vThermal_Draw( thermal, &draw );
	VENSURE( counter.points + counter.segments + counter.arrows == 2 );

	draw.drawPointFcn = NULL;
	draw.drawSegmentFcn = NULL;
	draw.drawArrowFcn = NULL;
	b3vThermal_Draw( thermal, &draw );
	b3vThermal_Draw( thermal, NULL );
	b3vThermal_Draw( NULL, &draw );

	b3vThermal_Destroy( thermal );
	return 0;
}

static int LinkBuild( void )
{
	VENSURE( LinkLattice() == 0 );
	VENSURE( LinkCap() == 0 );
	VENSURE( LinkBruteForce() == 0 );
	VENSURE( DebugDraw() == 0 );
	return 0;
}

// H6

static int PropagationChain( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	for ( int32_t i = 0; i < 10; ++i )
	{
		AddNode( thermal, (float)i, 0.0f, 0.0f );
	}
	b3vThermal_IgniteNode( thermal, 0 );

	int32_t ignitionStep[10] = { 0 };
	for ( int32_t step = 1; step <= 1200; ++step )
	{
		b3vThermal_Step( thermal, TEST_DT );
		RecordIgnitions( thermal, step, ignitionStep );
	}

	VENSURE( ignitionStep[0] == 1 );
	for ( int32_t k = 1; k < 10; ++k )
	{
		int32_t delay = ignitionStep[k] - ignitionStep[k - 1];
		VENSURE( 119 <= delay && delay <= 121 );
	}
	VENSURE( 1 + 9 * 119 <= ignitionStep[9] && ignitionStep[9] <= 1 + 9 * 121 );

	VENSURE( IsZeroVector( b3vThermal_GetNode( thermal, 0 ).incomingDir ) );
	for ( int32_t k = 1; k < 10; ++k )
	{
		b3vThermalNode node = b3vThermal_GetNode( thermal, k );
		VENSURE_SMALL( node.incomingDir.x - 1.0f, 1.0e-6f );
		VENSURE_SMALL( node.incomingDir.y, 1.0e-6f );
		VENSURE_SMALL( node.incomingDir.z, 1.0e-6f );
		// Without a wind source flames never tilt.
		VENSURE( IsZeroVector( node.flameTilt ) );
	}

	b3vThermal_Destroy( thermal );
	return 0;
}

// H7

static int WindCoupling( void )
{
	b3vTurbulenceDef turbulenceDef = b3vDefaultTurbulenceDef();
	turbulenceDef.enableSimulation = false;
	turbulenceDef.globalWind = (b3Vec3){ 6.0f, 0.0f, 0.0f };
	b3vTurbulence* turbulence = b3vTurbulence_Create( &turbulenceDef );
	VENSURE( turbulence != NULL );

	b3vThermalDef def = b3vDefaultThermalDef();
	def.turbulence = turbulence;
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );

	for ( int32_t z = -10; z <= 10; ++z )
	{
		for ( int32_t x = -10; x <= 10; ++x )
		{
			AddNode( thermal, (float)x, 0.0f, (float)z );
		}
	}
	b3vThermal_IgniteNode( thermal, 10 + 21 * 10 );

	int32_t tiltedNodes = 0;
	for ( int32_t step = 1; step <= 600; ++step )
	{
		b3vTurbulence_Step( turbulence, b3Pos_zero, TEST_DT );
		b3vThermal_Step( thermal, TEST_DT );

		int32_t count = 0;
		const b3vThermalNode* nodes = b3vThermal_GetNodes( thermal, &count );
		for ( int32_t i = 0; i < count; ++i )
		{
			// A node that ignited this step receives its first tilt in the next step.
			if ( nodes[i].state == b3v_thermalBurning && nodes[i].burnElapsed > 0.0f )
			{
				VENSURE( nodes[i].flameTilt.x > 0.0f );
				VENSURE( nodes[i].flameTilt.x <= def.maxFlameTilt + 1.0e-5f );
				VENSURE_SMALL( nodes[i].flameTilt.y, 1.0e-5f );
				VENSURE_SMALL( nodes[i].flameTilt.z, 1.0e-5f );
				tiltedNodes += 1;
			}
			else
			{
				VENSURE( IsZeroVector( nodes[i].flameTilt ) );
			}
		}
	}
	VENSURE( tiltedNodes > 0 );

	int32_t count = 0;
	const b3vThermalNode* nodes = b3vThermal_GetNodes( thermal, &count );
	int32_t downwind = 0;
	int32_t upwind = 0;
	for ( int32_t i = 0; i < count; ++i )
	{
		if ( nodes[i].state == b3v_thermalBurning || nodes[i].state == b3v_thermalBurnedOut )
		{
			downwind += nodes[i].position.x > 0.5f;
			upwind += nodes[i].position.x < -0.5f;
		}
	}
	VENSURE( downwind > upwind );

	b3vThermal_Destroy( thermal );
	b3vTurbulence_Destroy( turbulence );
	return 0;
}

// H8

static int Uphill( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );

	// Columns x = -6 .. 6 on a slope of 0.5, five rows deep.
	for ( int32_t z = 0; z < 5; ++z )
	{
		for ( int32_t x = -6; x <= 6; ++x )
		{
			AddNode( thermal, (float)x, 0.5f * (float)x, (float)z );
		}
	}
	for ( int32_t z = 0; z < 5; ++z )
	{
		b3vThermal_IgniteNode( thermal, 6 + 13 * z );
	}

	int32_t ignitionStep[65] = { 0 };
	for ( int32_t step = 1; step <= 900; ++step )
	{
		b3vThermal_Step( thermal, TEST_DT );
		RecordIgnitions( thermal, step, ignitionStep );
	}

	for ( int32_t z = 0; z < 5; ++z )
	{
		for ( int32_t k = 1; k <= 6; ++k )
		{
			int32_t up = ignitionStep[6 + k + 13 * z];
			int32_t down = ignitionStep[6 - k + 13 * z];
			VENSURE( up > 0 && down > 0 );
			VENSURE( up < down );
		}
	}

	b3vThermal_Destroy( thermal );
	return 0;
}

// H9

static int EventOverflow( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	def.eventCapacity = 4;
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	for ( int32_t i = 0; i < 10; ++i )
	{
		AddNode( thermal, 3.0f * (float)i, 0.0f, 0.0f );
	}
	VENSURE( AddSource( thermal, b3v_heatForcedIgnite, b3Vec3_zero, 100.0f, 0.0f, 0.0f ) );
	b3vThermal_Step( thermal, TEST_DT );

	b3vThermalEvents events = b3vThermal_GetEvents( thermal );
	VENSURE( events.count == 4 );
	VENSURE( events.droppedCount == 6 );
	for ( int32_t i = 0; i < 4; ++i )
	{
		VENSURE( events.events[i].nodeIndex == i );
		VENSURE( events.events[i].type == (uint8_t)b3v_thermalEventIgnited );
		VENSURE( events.events[i].position.x == 3.0f * (float)i );
	}

	b3vThermalStats stats = b3vThermal_GetStats( thermal );
	VENSURE( stats.eventCount == 4 && stats.droppedEvents == 6 );
	VENSURE( stats.burningCount == 10 );

	b3vThermal_Step( thermal, TEST_DT );
	events = b3vThermal_GetEvents( thermal );
	VENSURE( events.count == 0 && events.droppedCount == 0 );

	b3vThermal_Destroy( thermal );
	return 0;
}

// H10

static int QuerySphere( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	b3vRandom random = b3vMakeRandom( 23u, 9u );
	AddRandomNodes( thermal, &random );

	int32_t count = 0;
	const b3vThermalNode* nodes = b3vThermal_GetNodes( thermal, &count );

	static int32_t found[RANDOM_NODE_COUNT];
	static int32_t expected[RANDOM_NODE_COUNT];
	int32_t totalHits = 0;
	for ( int32_t query = 0; query < 50; ++query )
	{
		b3Vec3 center = { b3vRandomRange( &random, -6.0f, 6.0f ), b3vRandomRange( &random, -4.0f, 4.0f ),
						  b3vRandomRange( &random, -6.0f, 6.0f ) };
		float radius = b3vRandomRange( &random, 0.0f, 4.0f );

		int32_t expectedCount = 0;
		for ( int32_t i = 0; i < count; ++i )
		{
			float reach = radius + nodes[i].radius;
			if ( b3LengthSquared( b3Sub( nodes[i].position, center ) ) <= reach * reach )
			{
				expected[expectedCount++] = i;
			}
		}
		totalHits += expectedCount;

		int32_t total = b3vThermal_QuerySphere( thermal, center, radius, found, RANDOM_NODE_COUNT );
		VENSURE( total == expectedCount );
		VENSURE( memcmp( found, expected, (size_t)total * sizeof( int32_t ) ) == 0 );

		int32_t limited[6] = { -1, -1, -1, -1, -1, -1 };
		VENSURE( b3vThermal_QuerySphere( thermal, center, radius, limited, 5 ) == expectedCount );
		for ( int32_t k = 0; k < 5; ++k )
		{
			VENSURE( limited[k] == ( k < expectedCount ? expected[k] : -1 ) );
		}
		VENSURE( limited[5] == -1 );
		VENSURE( b3vThermal_QuerySphere( thermal, center, radius, NULL, 0 ) == expectedCount );
	}
	VENSURE( totalHits > 0 );

	b3vThermal_Destroy( thermal );
	return 0;
}

// H11

typedef struct FailingAllocator
{
	int32_t callCount;
	// Zero-based index of the allocation call that fails.
	int32_t failIndex;
	int32_t liveCount;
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

	void* base = malloc( size + (size_t)alignment + sizeof( void* ) );
	if ( base == NULL )
	{
		return NULL;
	}

	uintptr_t mask = (uintptr_t)alignment - 1u;
	uintptr_t address = ( (uintptr_t)base + sizeof( void* ) + mask ) & ~mask;
	( (void**)address )[-1] = base;
	allocator->liveCount += 1;
	return (void*)address;
}

static void FailingFree( void* memory, size_t size, void* context )
{
	B3V_UNUSED( size );
	( (FailingAllocator*)context )->liveCount -= 1;
	free( ( (void**)memory )[-1] );
}

static int AllocationFailure( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	def.nodeCapacity = 64;

	bool created = false;
	int32_t failures = 0;
	for ( int32_t failIndex = 0; failIndex < 64 && created == false; ++failIndex )
	{
		FailingAllocator tracker = { 0, failIndex, 0 };
		b3vAllocator allocator = { FailingAlloc, FailingFree, &tracker };
		b3vSetAllocator( &allocator );

		b3vThermal* thermal = b3vThermal_Create( &def );
		if ( thermal == NULL )
		{
			failures += 1;
		}
		else
		{
			created = true;
			b3vThermal_Destroy( thermal );
		}

		VENSURE( b3vGetByteCount() == 0 );
		VENSURE( tracker.liveCount == 0 );
		b3vSetAllocator( NULL );
	}

	VENSURE( created );
	VENSURE( failures >= 10 );
	return 0;
}

static int CheckMemory( const b3vThermalDef* def )
{
	int64_t expected = b3vComputeThermalMemory( def );
	int64_t before = b3vGetByteCount();
	b3vThermal* thermal = b3vThermal_Create( def );
	VENSURE( thermal != NULL );
	VENSURE( b3vGetByteCount() - before == expected );
	VENSURE( b3vThermal_GetStats( thermal ).byteCount == expected );

	// Neither stepping nor adding nodes allocates.
	AddNode( thermal, 0.0f, 0.0f, 0.0f );
	AddSource( thermal, b3v_heatForcedIgnite, b3Vec3_zero, 1.0f, 0.0f, 0.0f );
	b3vThermal_IgniteNode( thermal, 0 );
	StepMany( thermal, 3 );
	VENSURE( b3vGetByteCount() - before == expected );

	b3vThermal_Destroy( thermal );
	VENSURE( b3vGetByteCount() == before );
	return 0;
}

static int Memory( void )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	int64_t bytes = b3vComputeThermalMemory( &def );
	VENSURE( bytes > 0 );
	VENSURE( bytes <= 5 * B3V_MIB );
	VENSURE( CheckMemory( &def ) == 0 );

	def.nodeCapacity = 101;
	def.maxLinksPerNode = 5;
	def.heatSourceCapacity = 3;
	def.eventCapacity = 7;
	def.nodeBucketCount = 64;
	VENSURE( CheckMemory( &def ) == 0 );

	def.heatSourceCapacity = 0;
	def.eventCapacity = 0;
	VENSURE( CheckMemory( &def ) == 0 );

	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );
	AddNode( thermal, 0.0f, 0.0f, 0.0f );
	VENSURE( AddSource( thermal, b3v_heatRise, b3Vec3_zero, 1.0f, 1.0f, 1.0f ) == false );
	b3vThermal_IgniteNode( thermal, 0 );
	b3vThermal_Step( thermal, TEST_DT );
	VENSURE( b3vThermal_GetEvents( thermal ).count == 0 );
	VENSURE( b3vThermal_GetEvents( thermal ).droppedCount == 1 );
	b3vThermal_Destroy( thermal );

	def = b3vDefaultThermalDef();
	def.nodeBucketCount = 100;
	VENSURE( b3vComputeThermalMemory( &def ) == -1 );
	def = b3vDefaultThermalDef();
	def.nodeCapacity = INT32_MAX;
	VENSURE( b3vComputeThermalMemory( &def ) == -1 );
	VENSURE( b3vComputeThermalMemory( NULL ) == -1 );

	VENSURE( AllocationFailure() == 0 );
	return 0;
}

// H12

#define SCENE_SIDE 40
#define SCENE_STEPS 600

typedef struct SceneResult
{
	uint32_t nodeHash;
	uint32_t linkHash;
	uint32_t eventHash;
	int32_t eventTotal;
	int32_t burnedOutCount;
} SceneResult;

static int RunScene( b3vTaskSystem taskSystem, SceneResult* result )
{
	b3vThermalDef def = b3vDefaultThermalDef();
	def.taskSystem = taskSystem;
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );

	b3vRandom random = b3vMakeRandom( 101u, 3u );
	for ( int32_t z = 0; z < SCENE_SIDE; ++z )
	{
		for ( int32_t x = 0; x < SCENE_SIDE; ++x )
		{
			float px = 0.8f * (float)x + b3vRandomRange( &random, -0.15f, 0.15f );
			float pz = 0.8f * (float)z + b3vRandomRange( &random, -0.15f, 0.15f );
			float py = 0.15f * (float)x + b3vRandomRange( &random, -0.2f, 0.2f );
			b3vThermalNodeDef nodeDef = MakeNodeDef( px, py, pz );
			nodeDef.igniteTime = b3vRandomRange( &random, 0.4f, 1.2f );
			nodeDef.burnDuration = b3vRandomRange( &random, 1.0f, 3.0f );
			nodeDef.flammable = ( x + SCENE_SIDE * z ) % 17 != 0;
			b3vThermal_AddNodes( thermal, &nodeDef, 1 );
		}
	}

	b3vThermal_IgniteNode( thermal, 1 );
	b3vThermal_IgniteNode( thermal, SCENE_SIDE * SCENE_SIDE - 2 );
	b3Vec3 corner = { 31.0f, 6.0f, 0.0f };
	b3Vec3 middle = { 12.0f, 2.0f, 12.0f };
	AddSource( thermal, b3v_heatRise, corner, 2.0f, 0.75f, 4.0f );

	SceneResult scene = { B3V_HASH_INIT, B3V_HASH_INIT, B3V_HASH_INIT, 0, 0 };
	for ( int32_t step = 1; step <= SCENE_STEPS; ++step )
	{
		if ( step == 200 )
		{
			AddSource( thermal, b3v_heatForcedExtinguish, middle, 6.0f, 0.0f, 1.0f );
		}
		if ( step == 320 )
		{
			AddSource( thermal, b3v_heatForcedIgnite, middle, 1.0f, 0.0f, 0.0f );
		}

		b3vThermal_Step( thermal, TEST_DT );

		b3vThermalEvents events = b3vThermal_GetEvents( thermal );
		scene.eventTotal += events.count;
		scene.eventHash =
			b3vHashBytes( scene.eventHash, events.events, events.count * (int32_t)sizeof( b3vThermalEvent ) );
		b3vThermalBufferView view = b3vThermal_GetBufferView( thermal );
		scene.nodeHash = b3vHashBytes( scene.nodeHash, view.nodes, view.nodeCount * (int32_t)sizeof( b3vThermalNode ) );
	}

	b3vThermalBufferView view = b3vThermal_GetBufferView( thermal );
	scene.linkHash =
		b3vHashBytes( scene.linkHash, view.linkStart, ( view.nodeCount + 1 ) * (int32_t)sizeof( int32_t ) );
	scene.linkHash = b3vHashBytes( scene.linkHash, view.linkTargets, view.linkCount * (int32_t)sizeof( int32_t ) );
	scene.burnedOutCount = b3vThermal_GetStats( thermal ).burnedOutCount;
	*result = scene;

	b3vThermal_Destroy( thermal );
	return 0;
}

static int Determinism( void )
{
	SceneResult serial;
	SceneResult shuffled;
	VENSURE( RunScene( TestSerialTasks(), &serial ) == 0 );
	VENSURE( RunScene( TestShuffledTasks( 7 ), &shuffled ) == 0 );

	VENSURE( serial.burnedOutCount > 200 );
	VENSURE( serial.eventTotal > 400 );
	VENSURE( serial.nodeHash == shuffled.nodeHash );
	VENSURE( serial.linkHash == shuffled.linkHash );
	VENSURE( serial.eventHash == shuffled.eventHash );
	VENSURE( serial.eventTotal == shuffled.eventTotal );
	return 0;
}

// H13

#define LINE_COUNT 6
#define LINE_STEPS 5

typedef struct CanonicalEvent
{
	int32_t step;
	int32_t index;
	int32_t type;
	float time;
	b3Vec3 position;
} CanonicalEvent;

typedef struct LineRun
{
	b3vThermalNode nodes[LINE_STEPS][LINE_COUNT];
	CanonicalEvent events[LINE_COUNT * LINE_STEPS];
	int32_t eventCount;
	uint32_t checksum;
} LineRun;

static bool PrecedesInSpace( b3Vec3 a, b3Vec3 b )
{
	if ( a.x != b.x )
	{
		return a.x < b.x;
	}
	if ( a.y != b.y )
	{
		return a.y < b.y;
	}
	return a.z < b.z;
}

static int RunLine( b3vTaskSystem taskSystem, bool reverse, LineRun* run )
{
	memset( run, 0, sizeof( *run ) );

	b3vThermalDef def = b3vDefaultThermalDef();
	def.spreadRate = 10.0f;
	def.taskSystem = taskSystem;
	b3vThermal* thermal = b3vThermal_Create( &def );
	VENSURE( thermal != NULL );

	for ( int32_t i = 0; i < LINE_COUNT; ++i )
	{
		b3vThermalNodeDef nodeDef = MakeNodeDef( (float)( reverse ? LINE_COUNT - 1 - i : i ), 0.0f, 0.0f );
		nodeDef.igniteTime = 1.0e-4f;
		nodeDef.burnDuration = 10.0f;
		VENSURE( b3vThermal_AddNodes( thermal, &nodeDef, 1 ) == i );
	}

	// canonical[i] is the run index of the i-th node in spatial order, rank is its inverse.
	int32_t count = 0;
	const b3vThermalNode* nodes = b3vThermal_GetNodes( thermal, &count );
	int32_t canonical[LINE_COUNT];
	int32_t rank[LINE_COUNT];
	for ( int32_t i = 0; i < LINE_COUNT; ++i )
	{
		int32_t k = i;
		while ( k > 0 && PrecedesInSpace( nodes[i].position, nodes[canonical[k - 1]].position ) )
		{
			canonical[k] = canonical[k - 1];
			--k;
		}
		canonical[k] = i;
	}
	for ( int32_t i = 0; i < LINE_COUNT; ++i )
	{
		rank[canonical[i]] = i;
	}

	b3vThermal_IgniteNode( thermal, canonical[0] );

	run->checksum = B3V_HASH_INIT;
	for ( int32_t step = 1; step <= LINE_STEPS; ++step )
	{
		b3vThermal_Step( thermal, TEST_DT );

		b3vThermalNode* records = run->nodes[step - 1];
		for ( int32_t i = 0; i < LINE_COUNT; ++i )
		{
			records[i] = b3vThermal_GetNode( thermal, canonical[i] );
			if ( i < step )
			{
				VENSURE( records[i].state == b3v_thermalBurning );
			}
			else
			{
				VENSURE( records[i].state == b3v_thermalIdle || records[i].state == b3v_thermalHeating );
			}
		}
		run->checksum = b3vHashBytes( run->checksum, records, LINE_COUNT * (int32_t)sizeof( b3vThermalNode ) );

		b3vThermalEvents events = b3vThermal_GetEvents( thermal );
		int32_t first = run->eventCount;
		for ( int32_t e = 0; e < events.count; ++e )
		{
			VENSURE( run->eventCount < B3V_ARRAY_COUNT( run->events ) );
			CanonicalEvent mapped = { step, rank[events.events[e].nodeIndex], events.events[e].type,
									  events.events[e].time, events.events[e].position };
			int32_t k = run->eventCount;
			while ( k > first && run->events[k - 1].index > mapped.index )
			{
				run->events[k] = run->events[k - 1];
				--k;
			}
			run->events[k] = mapped;
			run->eventCount += 1;
		}
	}

	run->checksum = b3vHashBytes( run->checksum, run->events, run->eventCount * (int32_t)sizeof( CanonicalEvent ) );

	b3vThermal_Destroy( thermal );
	return 0;
}

static bool SameVector( b3Vec3 a, b3Vec3 b )
{
	return a.x == b.x && a.y == b.y && a.z == b.z;
}

static int CompareRuns( const LineRun* a, const LineRun* b )
{
	for ( int32_t s = 0; s < LINE_STEPS; ++s )
	{
		for ( int32_t i = 0; i < LINE_COUNT; ++i )
		{
			const b3vThermalNode* na = &a->nodes[s][i];
			const b3vThermalNode* nb = &b->nodes[s][i];
			VENSURE( na->state == nb->state );
			VENSURE( na->heatAccum == nb->heatAccum );
			VENSURE( na->burnElapsed == nb->burnElapsed );
			VENSURE( na->burnProgress == nb->burnProgress );
			VENSURE( SameVector( na->incomingDir, nb->incomingDir ) );
			VENSURE( SameVector( na->flameTilt, nb->flameTilt ) );
			VENSURE( na->flags == nb->flags );
		}
	}

	VENSURE( a->eventCount == b->eventCount );
	VENSURE( a->checksum == b->checksum );
	return 0;
}

static int OneHopPerStep( void )
{
	static LineRun serial;
	static LineRun shuffled;
	static LineRun reversed;
	VENSURE( RunLine( TestSerialTasks(), false, &serial ) == 0 );
	VENSURE( RunLine( TestShuffledTasks( 7 ), false, &shuffled ) == 0 );
	VENSURE( RunLine( TestSerialTasks(), true, &reversed ) == 0 );

	VENSURE( serial.eventCount == LINE_STEPS );
	VENSURE( CompareRuns( &serial, &shuffled ) == 0 );
	VENSURE( CompareRuns( &serial, &reversed ) == 0 );
	return 0;
}

int VortexelThermalTest( void )
{
	VRUN_SUBTEST( Layouts );
	VRUN_SUBTEST( StateMachine );
	VRUN_SUBTEST( Cooling );
	VRUN_SUBTEST( ForcedSources );
	VRUN_SUBTEST( LinkBuild );
	VRUN_SUBTEST( PropagationChain );
	VRUN_SUBTEST( WindCoupling );
	VRUN_SUBTEST( Uphill );
	VRUN_SUBTEST( EventOverflow );
	VRUN_SUBTEST( QuerySphere );
	VRUN_SUBTEST( Memory );
	VRUN_SUBTEST( Determinism );
	VRUN_SUBTEST( OneHopPerStep );
	VENSURE( b3vGetByteCount() == 0 );

	return 0;
}
