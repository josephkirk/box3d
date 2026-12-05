// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "vortexel_base.h"
#include "vortexel_types.h"
#include "vortexel_geometry.h"
#include "vortexel_turbulence.h"
#include "vortexel_thermal.h"
#include "vortexel_physics.h"
#include "vortexel_box3d_bridge.h"

#define B3V_SYSTEM_HEADER 1

#ifdef __cplusplus
extern "C" {
#endif

typedef struct b3vSystem b3vSystem;

typedef struct b3vSystemDef
{
	/// Shared anchor copied into every module definition.
	b3Pos anchor;
	/// b3vModuleFlags. Default b3v_moduleAll.
	uint32_t moduleFlags;
	/// Null world means no bridge (triangle provider stays as given in geometry).
	b3WorldId worldId;
	b3vBridgeDef bridge;
	b3vGeometryDef geometry;
	b3vTurbulenceDef turbulence;
	b3vThermalDef thermal;
	b3vPhysicsDef physics;
	/// Copied into every module definition.
	b3vTaskSystem taskSystem;
	b3vMemoryLimits limits;
	/// Half extent of the cube around the focus searched for colliders. Default 48 m.
	float colliderGatherRadius;
	/// Default false.
	bool applyWindToBodies;
	/// Half extent of the cube around the focus receiving wind. Default 32 m.
	float windBodyRadius;
	/// Fixed step for Turbulence, Thermal and Physics. b3vSystem_Step accumulates frame time and runs
	/// as many steps of this size as fit, so fire spread and wind do not depend on frame rate and every
	/// module advances the same time. A frame shorter than one step may run none. Keep it at or below
	/// turbulence.maxTimeStep. Zero disables the loop: one step of the frame time per call. Default 1/60 s.
	float fixedTimeStep;
	/// Most fixed steps per b3vSystem_Step call. Backlog beyond it is dropped so a long frame cannot
	/// cascade into ever longer frames. Default 8.
	int32_t maxSubSteps;
	int32_t internalValue;
} b3vSystemDef;

B3V_API b3vSystemDef b3vDefaultSystemDef( void );

/// Exact bytes per module for def, as b3vSystem_Create would allocate.
B3V_API b3vMemoryBudget b3vComputeSystemMemory( const b3vSystemDef* def );

/// Returns NULL when a module definition is invalid or a memory limit is exceeded.
B3V_API b3vSystem* b3vSystem_Create( const b3vSystemDef* def );

/// Click-to-Go: every module with defaults, fed by worldId.
B3V_API b3vSystem* b3vSystem_CreateForWorld( b3WorldId worldId, b3Pos anchor );

B3V_API void b3vSystem_Destroy( b3vSystem* system );

/// Call once per frame after b3World_Step with the frame time. focus is usually the camera or player.
/// Colliders, Geometry and wind on bodies update once per call; Turbulence, Thermal and Physics run
/// fixed steps (b3vSystemDef::fixedTimeStep). Thermal events cover every step of the call.
B3V_API void b3vSystem_Step( b3vSystem* system, b3Pos focus, float timeStep );

B3V_API b3vGeometry* b3vSystem_GetGeometry( b3vSystem* system );
B3V_API b3vTurbulence* b3vSystem_GetTurbulence( b3vSystem* system );
B3V_API b3vThermal* b3vSystem_GetThermal( b3vSystem* system );
B3V_API b3vPhysics* b3vSystem_GetPhysics( b3vSystem* system );
B3V_API b3vBridge* b3vSystem_GetBridge( b3vSystem* system );
B3V_API b3Pos b3vSystem_GetAnchor( const b3vSystem* system );

/// World-space convenience queries. Missing modules return zero wind and +band distance.
B3V_API b3Vec3 b3vSystem_SampleWind( const b3vSystem* system, b3Pos position );
B3V_API float b3vSystem_SampleDistance( const b3vSystem* system, b3Pos position );
B3V_API b3vRayHit b3vSystem_Raycast( const b3vSystem* system, b3Pos origin, b3Vec3 translation );

B3V_API b3vMemoryBudget b3vSystem_GetMemory( const b3vSystem* system );
B3V_API b3vSystemStats b3vSystem_GetStats( const b3vSystem* system );
B3V_API void b3vSystem_Draw( const b3vSystem* system, const b3vDebugDraw* draw );

#ifdef __cplusplus
}
#endif
