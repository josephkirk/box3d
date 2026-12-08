// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel.h"
#include "vortexel_internal.h"

#include <math.h>
#include <string.h>

#define B3V_SYSTEM_MAX_VOXELS_PER_CELL 256

struct b3vSystem
{
	b3vSystemDef def;
	b3vBridge* bridge;
	b3vGeometry* geometry;
	b3vTurbulence* turbulence;
	b3vThermal* thermal;
	b3vPhysics* physics;
	b3vDynamicCollider* colliders;
	int32_t colliderCapacity;
	b3vMemoryBudget memory;

	// Fixed-step loop state (b3vSystemDef::fixedTimeStep).
	float accumulator;
	float droppedTime;
	int32_t lastSubStepCount;
	// Module time of the last b3vSystem_Step, summed over its fixed steps.
	float turbulenceMilliseconds;
	float thermalMilliseconds;
	float physicsMilliseconds;
};

static uint32_t ActiveModules( const b3vSystemDef* def )
{
	return def->moduleFlags & (uint32_t)b3v_moduleAll;
}

static bool HasWorld( const b3vSystemDef* def )
{
	return B3_IS_NULL( def->worldId ) == false;
}

static bool HasColliderScratch( const b3vSystemDef* def )
{
	return HasWorld( def ) && ( ActiveModules( def ) & (uint32_t)b3v_moduleGeometry ) != 0 &&
		   def->geometry.colliderCapacity > 0;
}

static void PrepareModuleDefs( b3vSystemDef* def )
{
	def->bridge.worldId = def->worldId;
	def->bridge.anchor = def->anchor;
	def->geometry.anchor = def->anchor;
	def->geometry.taskSystem = def->taskSystem;
	def->turbulence.anchor = def->anchor;
	def->turbulence.taskSystem = def->taskSystem;
	def->turbulence.geometry = NULL;
	def->thermal.anchor = def->anchor;
	def->thermal.taskSystem = def->taskSystem;
	def->thermal.turbulence = NULL;
	def->physics.anchor = def->anchor;
	def->physics.taskSystem = def->taskSystem;
	def->physics.geometry = NULL;
	def->physics.turbulence = NULL;
}

static size_t ColliderScratchBytes( const b3vSystemDef* def )
{
	return (size_t)def->geometry.colliderCapacity * sizeof( b3vDynamicCollider );
}

b3vSystemDef b3vDefaultSystemDef( void )
{
	b3vSystemDef def;
	memset( &def, 0, sizeof( def ) );
	def.anchor = b3Pos_zero;
	def.moduleFlags = (uint32_t)b3v_moduleAll;
	def.worldId = b3_nullWorldId;
	def.bridge = b3vDefaultBridgeDef();
	def.geometry = b3vDefaultGeometryDef();
	def.turbulence = b3vDefaultTurbulenceDef();
	def.thermal = b3vDefaultThermalDef();
	def.physics = b3vDefaultPhysicsDef();
	def.taskSystem = b3vDefaultTaskSystem();
	def.limits = b3vDefaultMemoryLimits();
	def.colliderGatherRadius = 48.0f;
	def.applyWindToBodies = false;
	def.windBodyRadius = 32.0f;
	def.fixedTimeStep = 1.0f / 60.0f;
	def.maxSubSteps = 8;
	def.internalValue = B3V_SECRET_COOKIE;
	return def;
}

static bool IsLatticeCompatible( const b3vSystemDef* def )
{
	float ratio = def->turbulence.cellSize / def->geometry.voxelSize;
	float rounded = floorf( ratio + 0.5f );
	return rounded >= 1.0f && rounded <= (float)B3V_SYSTEM_MAX_VOXELS_PER_CELL && fabsf( ratio - rounded ) <= 1.0e-4f;
}

b3vMemoryBudget b3vComputeSystemMemory( const b3vSystemDef* def )
{
	b3vMemoryBudget budget;
	memset( &budget, 0, sizeof( budget ) );
	if ( def == NULL || def->internalValue != B3V_SECRET_COOKIE )
	{
		budget.totalBytes = -1;
		return budget;
	}

	b3vSystemDef copy = *def;
	PrepareModuleDefs( &copy );
	uint32_t modules = ActiveModules( &copy );

	if ( ( modules & (uint32_t)b3v_moduleGeometry ) != 0 )
	{
		budget.geometryBytes = b3vComputeGeometryMemory( &copy.geometry );
	}
	if ( ( modules & (uint32_t)b3v_moduleTurbulence ) != 0 )
	{
		budget.turbulenceBytes = b3vComputeTurbulenceMemory( &copy.turbulence );
	}
	if ( ( modules & (uint32_t)b3v_moduleThermal ) != 0 )
	{
		budget.thermalBytes = b3vComputeThermalMemory( &copy.thermal );
	}
	if ( ( modules & (uint32_t)b3v_modulePhysics ) != 0 )
	{
		budget.physicsBytes = b3vComputePhysicsMemory( &copy.physics );
	}

	int64_t bridgeBytes = HasWorld( &copy ) ? b3vComputeBridgeMemory( &copy.bridge ) : 0;
	int64_t colliderBytes = 0;
	if ( HasColliderScratch( &copy ) )
	{
		size_t bytes = ColliderScratchBytes( &copy );
		colliderBytes = bytes <= (size_t)B3V_MAX_ALLOC_BYTES ? b3vAlignedSize( (int64_t)bytes ) : -1;
	}

	int64_t objectBytes = b3vAlignedSize( (int64_t)sizeof( b3vSystem ) );
	if ( budget.geometryBytes < 0 || budget.turbulenceBytes < 0 || budget.thermalBytes < 0 || budget.physicsBytes < 0 ||
		 bridgeBytes < 0 || colliderBytes < 0 )
	{
		budget.totalBytes = -1;
		return budget;
	}

	uint32_t coupled = (uint32_t)b3v_moduleGeometry | (uint32_t)b3v_moduleTurbulence;
	if ( ( modules & coupled ) == coupled && IsLatticeCompatible( &copy ) == false )
	{
		budget.totalBytes = -1;
		return budget;
	}

	budget.systemBytes = objectBytes + bridgeBytes + colliderBytes;
	budget.totalBytes =
		budget.geometryBytes + budget.turbulenceBytes + budget.thermalBytes + budget.physicsBytes + budget.systemBytes;
	return budget;
}

static bool IsWithinLimits( const b3vMemoryBudget* budget, const b3vMemoryLimits* limits )
{
	return budget->totalBytes >= 0 && budget->geometryBytes <= limits->geometryBytes &&
		   budget->turbulenceBytes <= limits->turbulenceBytes && budget->thermalBytes <= limits->thermalBytes &&
		   budget->physicsBytes <= limits->physicsBytes && budget->totalBytes < limits->totalBytes;
}

b3vSystem* b3vSystem_Create( const b3vSystemDef* def )
{
	if ( def == NULL )
	{
		return NULL;
	}

	B3V_ASSERT( def->internalValue == B3V_SECRET_COOKIE );
	if ( def->internalValue != B3V_SECRET_COOKIE )
	{
		return NULL;
	}

	if ( !( def->colliderGatherRadius >= 0.0f ) || !( def->windBodyRadius >= 0.0f ) ||
		 isfinite( def->colliderGatherRadius ) == false || isfinite( def->windBodyRadius ) == false ||
		 isfinite( def->anchor.x ) == false || isfinite( def->anchor.y ) == false ||
		 isfinite( def->anchor.z ) == false )
	{
		return NULL;
	}

	if ( !( def->fixedTimeStep >= 0.0f ) || isfinite( def->fixedTimeStep ) == false ||
		 ( def->fixedTimeStep > 0.0f && def->maxSubSteps < 1 ) )
	{
		return NULL;
	}

	b3vMemoryBudget budget = b3vComputeSystemMemory( def );
	if ( IsWithinLimits( &budget, &def->limits ) == false )
	{
		return NULL;
	}

	if ( HasWorld( def ) &&
		 (int64_t)def->geometry.maxGatherWorkPerFrame < (int64_t)def->bridge.shapeScratchCapacity + 64 )
	{
		return NULL;
	}

	b3vSystem* system = (b3vSystem*)b3vAllocZeroed( sizeof( b3vSystem ) );
	if ( system == NULL )
	{
		return NULL;
	}

	system->def = *def;
	PrepareModuleDefs( &system->def );
	system->memory = budget;
	b3vSystemDef* moduleDefs = &system->def;
	uint32_t modules = ActiveModules( moduleDefs );
	bool ok = true;

	if ( HasWorld( moduleDefs ) )
	{
		system->bridge = b3vBridge_Create( &moduleDefs->bridge );
		ok = system->bridge != NULL;
		if ( ok && moduleDefs->geometry.triangleProvider == NULL )
		{
			moduleDefs->geometry.triangleProvider = b3vBridge_ProvideTriangles;
			moduleDefs->geometry.triangleProviderContext = system->bridge;
		}
	}

	if ( ok && ( modules & (uint32_t)b3v_moduleGeometry ) != 0 )
	{
		system->geometry = b3vGeometry_Create( &moduleDefs->geometry );
		ok = system->geometry != NULL;
	}

	if ( ok && ( modules & (uint32_t)b3v_moduleTurbulence ) != 0 )
	{
		moduleDefs->turbulence.geometry = system->geometry;
		system->turbulence = b3vTurbulence_Create( &moduleDefs->turbulence );
		ok = system->turbulence != NULL;
	}

	if ( ok && ( modules & (uint32_t)b3v_moduleThermal ) != 0 )
	{
		moduleDefs->thermal.turbulence = system->turbulence;
		system->thermal = b3vThermal_Create( &moduleDefs->thermal );
		ok = system->thermal != NULL;
	}

	if ( ok && ( modules & (uint32_t)b3v_modulePhysics ) != 0 )
	{
		moduleDefs->physics.geometry = system->geometry;
		moduleDefs->physics.turbulence = system->turbulence;
		system->physics = b3vPhysics_Create( &moduleDefs->physics );
		ok = system->physics != NULL;
	}

	if ( ok && system->bridge != NULL && system->geometry != NULL && moduleDefs->geometry.colliderCapacity > 0 )
	{
		system->colliders = (b3vDynamicCollider*)b3vAllocZeroed( ColliderScratchBytes( moduleDefs ) );
		ok = system->colliders != NULL;
		system->colliderCapacity = ok ? moduleDefs->geometry.colliderCapacity : 0;
	}

	if ( ok == false )
	{
		b3vSystem_Destroy( system );
		return NULL;
	}

	return system;
}

b3vSystem* b3vSystem_CreateForWorld( b3WorldId worldId, b3Pos anchor )
{
	b3vSystemDef def = b3vDefaultSystemDef();
	def.worldId = worldId;
	def.anchor = anchor;
	return b3vSystem_Create( &def );
}

void b3vSystem_Destroy( b3vSystem* system )
{
	if ( system == NULL )
	{
		return;
	}

	if ( system->colliders != NULL )
	{
		b3vFree( system->colliders, ColliderScratchBytes( &system->def ) );
	}
	b3vPhysics_Destroy( system->physics );
	b3vThermal_Destroy( system->thermal );
	b3vTurbulence_Destroy( system->turbulence );
	b3vGeometry_Destroy( system->geometry );
	b3vBridge_Destroy( system->bridge );
	b3vFree( system, sizeof( b3vSystem ) );
}

static b3Vec3 SystemSampleWind( b3Vec3 localPosition, void* context )
{
	return b3vTurbulence_SampleWind( (const b3vTurbulence*)context, localPosition );
}

static b3AABB FocusBox( b3Vec3 center, float halfExtent )
{
	b3Vec3 extent = { halfExtent, halfExtent, halfExtent };
	b3AABB box;
	box.lowerBound = b3Sub( center, extent );
	box.upperBound = b3Add( center, extent );
	return box;
}

// Number of fixed steps to run for a frame of timeStep seconds. The remainder below one step carries
// over to the next call. Backlog beyond maxSubSteps is dropped.
static int32_t ConsumeFixedSteps( b3vSystem* system, float timeStep )
{
	if ( !( timeStep > 0.0f ) || isfinite( timeStep ) == false )
	{
		return 0;
	}

	float h = system->def.fixedTimeStep;
	system->accumulator += timeStep;

	// The tolerance lets a caller that passes exactly h every frame get exactly one step per frame
	// despite rounding in the accumulator.
	float steps = floorf( ( system->accumulator + 1.0e-4f * h ) / h );
	if ( steps > (float)system->def.maxSubSteps )
	{
		int32_t count = system->def.maxSubSteps;
		system->droppedTime += system->accumulator - (float)count * h;
		system->accumulator = 0.0f;
		return count;
	}

	system->accumulator = b3vMaxFloat( 0.0f, system->accumulator - steps * h );
	return (int32_t)steps;
}

// One step of the time-dependent modules, in dependency order.
static void StepModules( b3vSystem* system, b3Pos focus, float timeStep )
{
	if ( system->turbulence != NULL )
	{
		uint64_t ticks = b3GetTicks();
		b3vTurbulence_Step( system->turbulence, focus, timeStep );
		system->turbulenceMilliseconds += b3GetMilliseconds( ticks );
	}

	if ( system->thermal != NULL )
	{
		uint64_t ticks = b3GetTicks();
		b3vThermal_StepAppendEvents( system->thermal, timeStep );
		system->thermalMilliseconds += b3GetMilliseconds( ticks );
	}

	if ( system->physics != NULL )
	{
		uint64_t ticks = b3GetTicks();
		b3vPhysics_Step( system->physics, timeStep );
		system->physicsMilliseconds += b3GetMilliseconds( ticks );
	}
}

void b3vSystem_Step( b3vSystem* system, b3Pos focus, float timeStep )
{
	if ( system == NULL )
	{
		return;
	}

	b3Vec3 localFocus = b3vToLocal( system->def.anchor, focus );

	if ( system->bridge != NULL && system->geometry != NULL )
	{
		int32_t count =
			b3vBridge_GatherColliders( system->bridge, FocusBox( localFocus, system->def.colliderGatherRadius ),
									   system->colliders, system->colliderCapacity );
		b3vGeometry_SetColliders( system->geometry, system->colliders, b3vMinInt( count, system->colliderCapacity ) );
	}

	if ( system->geometry != NULL )
	{
		b3vGeometry_Step( system->geometry, focus );
	}

	system->turbulenceMilliseconds = 0.0f;
	system->thermalMilliseconds = 0.0f;
	system->physicsMilliseconds = 0.0f;

	// Events of this call only, gathered over all of its fixed steps.
	if ( system->thermal != NULL )
	{
		b3vThermal_ClearEvents( system->thermal );
	}

	if ( system->def.fixedTimeStep > 0.0f )
	{
		int32_t count = ConsumeFixedSteps( system, timeStep );
		for ( int32_t i = 0; i < count; ++i )
		{
			StepModules( system, focus, system->def.fixedTimeStep );
		}
		system->lastSubStepCount = count;
	}
	else
	{
		StepModules( system, focus, timeStep );
		system->lastSubStepCount = 1;
	}

	// Box3D steps once per frame, so wind forces are applied once per frame from the latest field.
	if ( timeStep > 0.0f && system->def.applyWindToBodies && system->bridge != NULL && system->turbulence != NULL )
	{
		(void)b3vBridge_ApplyWind( system->bridge, FocusBox( localFocus, system->def.windBodyRadius ), SystemSampleWind,
								   system->turbulence );
	}
}

b3vGeometry* b3vSystem_GetGeometry( b3vSystem* system )
{
	return system != NULL ? system->geometry : NULL;
}

b3vTurbulence* b3vSystem_GetTurbulence( b3vSystem* system )
{
	return system != NULL ? system->turbulence : NULL;
}

b3vThermal* b3vSystem_GetThermal( b3vSystem* system )
{
	return system != NULL ? system->thermal : NULL;
}

b3vPhysics* b3vSystem_GetPhysics( b3vSystem* system )
{
	return system != NULL ? system->physics : NULL;
}

b3vBridge* b3vSystem_GetBridge( b3vSystem* system )
{
	return system != NULL ? system->bridge : NULL;
}

b3Pos b3vSystem_GetAnchor( const b3vSystem* system )
{
	return system != NULL ? system->def.anchor : b3Pos_zero;
}

b3Vec3 b3vSystem_SampleWind( const b3vSystem* system, b3Pos position )
{
	if ( system == NULL || system->turbulence == NULL )
	{
		return b3Vec3_zero;
	}
	return b3vTurbulence_SampleWind( system->turbulence, b3vToLocal( system->def.anchor, position ) );
}

float b3vSystem_SampleDistance( const b3vSystem* system, b3Pos position )
{
	if ( system == NULL )
	{
		return 2.0f * b3vDefaultGeometryDef().voxelSize;
	}
	if ( system->geometry == NULL )
	{
		return 2.0f * system->def.geometry.voxelSize;
	}
	return b3vGeometry_SampleSdf( system->geometry, b3vToLocal( system->def.anchor, position ) );
}

b3vRayHit b3vSystem_Raycast( const b3vSystem* system, b3Pos origin, b3Vec3 translation )
{
	if ( system == NULL || system->geometry == NULL )
	{
		b3vRayHit miss;
		memset( &miss, 0, sizeof( miss ) );
		return miss;
	}
	return b3vGeometry_Raycast( system->geometry, b3vToLocal( system->def.anchor, origin ), translation );
}

b3vMemoryBudget b3vSystem_GetMemory( const b3vSystem* system )
{
	if ( system == NULL )
	{
		b3vMemoryBudget empty;
		memset( &empty, 0, sizeof( empty ) );
		return empty;
	}
	return system->memory;
}

b3vSystemStats b3vSystem_GetStats( const b3vSystem* system )
{
	b3vSystemStats stats;
	memset( &stats, 0, sizeof( stats ) );
	if ( system == NULL )
	{
		return stats;
	}

	if ( system->geometry != NULL )
	{
		stats.geometry = b3vGeometry_GetStats( system->geometry );
		stats.stepMilliseconds += stats.geometry.stepMilliseconds;
	}
	if ( system->turbulence != NULL )
	{
		stats.turbulence = b3vTurbulence_GetStats( system->turbulence );
		stats.turbulence.stepMilliseconds = system->turbulenceMilliseconds;
		stats.stepMilliseconds += stats.turbulence.stepMilliseconds;
	}
	if ( system->thermal != NULL )
	{
		stats.thermal = b3vThermal_GetStats( system->thermal );
		stats.thermal.stepMilliseconds = system->thermalMilliseconds;
		stats.stepMilliseconds += stats.thermal.stepMilliseconds;
	}
	if ( system->physics != NULL )
	{
		stats.physics = b3vPhysics_GetStats( system->physics );
		stats.physics.stepMilliseconds = system->physicsMilliseconds;
		stats.stepMilliseconds += stats.physics.stepMilliseconds;
	}
	stats.memory = system->memory;
	stats.subStepCount = system->lastSubStepCount;
	stats.accumulatedTime = system->accumulator;
	stats.droppedTime = system->droppedTime;
	return stats;
}

void b3vSystem_Draw( const b3vSystem* system, const b3vDebugDraw* draw )
{
	if ( system == NULL || draw == NULL )
	{
		return;
	}

	if ( system->geometry != NULL )
	{
		b3vGeometry_Draw( system->geometry, draw );
	}
	if ( system->turbulence != NULL )
	{
		b3vTurbulence_Draw( system->turbulence, draw );
	}
	if ( system->thermal != NULL )
	{
		b3vThermal_Draw( system->thermal, draw );
	}
	if ( system->physics != NULL )
	{
		b3vPhysics_Draw( system->physics, draw );
	}
}
