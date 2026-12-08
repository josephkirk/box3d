// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel.h"
#include "gfx/draw.h"
#include "gfx/keycodes.h"
#include "sample.h"

#include "box3d/box3d.h"

#include <atomic>
#include <condition_variable>
#include <imgui.h>
#include <math.h>
#include <mutex>
#include <stdint.h>
#include <thread>
#include <vector>

#if defined( _MSC_VER ) && ( defined( _M_X64 ) || defined( _M_IX86 ) )
#include <immintrin.h>
#endif

namespace
{
constexpr uint64_t kVesselCategory = 0x0002u;
constexpr uint32_t kMoteTag = 7u;
constexpr int kUpperStreakCount = 140;
constexpr int kLowerStreakCount = 100;
constexpr int kMoteTargetCount = 360;
constexpr int kRibbonSegments = 20;
constexpr int kSailCols = 6;
constexpr int kSailRows = 8;

float ClampFloat( float x, float lo, float hi )
{
	return x < lo ? lo : ( x > hi ? hi : x );
}

float Clamp01( float x )
{
	return ClampFloat( x, 0.0f, 1.0f );
}

float LerpFloat( float a, float b, float t )
{
	return a + t * ( b - a );
}

Vec4 HexToColor( uint32_t color )
{
	constexpr float kInv255 = 1.0f / 255.0f;
	float r = SrgbToLinear( (float)( ( color >> 16 ) & 0xFFu ) * kInv255 );
	float g = SrgbToLinear( (float)( ( color >> 8 ) & 0xFFu ) * kInv255 );
	float b = SrgbToLinear( (float)( color & 0xFFu ) * kInv255 );
	return MakeVec4( r, g, b, 1.0f );
}

Vec4 HexToColorAlpha( uint32_t color, float alpha )
{
	Vec4 c = HexToColor( color );
	c.w = alpha;
	return c;
}

Vec4 LerpColor( Vec4 a, Vec4 b, float t )
{
	return MakeVec4( a.x + t * ( b.x - a.x ), a.y + t * ( b.y - a.y ), a.z + t * ( b.z - a.z ),
					 a.w + t * ( b.w - a.w ) );
}

Vec4 SpeedColor( float t )
{
	t = Clamp01( t );
	Vec4 cyan = MakeVec4( 0.05f, 0.85f, 1.6f, 1.0f );
	Vec4 yellow = MakeVec4( 1.9f, 1.6f, 0.1f, 1.0f );
	Vec4 red = MakeVec4( 2.4f, 0.18f, 0.08f, 1.0f );
	return t < 0.5f ? LerpColor( cyan, yellow, 2.0f * t ) : LerpColor( yellow, red, 2.0f * t - 1.0f );
}

uint32_t NextRandom( uint32_t* state )
{
	uint32_t x = *state;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*state = x;
	return x;
}

float RandomRange( uint32_t* state, float lower, float upper )
{
	float t = (float)( NextRandom( state ) & 0xFFFFFFu ) / (float)0xFFFFFF;
	return lower + t * ( upper - lower );
}

void DrawRod( b3Pos a, b3Pos b, float radius, Vec4 color )
{
	b3Vec3 axis = b3SubPos( b, a );
	float length = b3Length( axis );
	if ( length < 1.0e-4f )
	{
		return;
	}

	b3Vec3 direction = b3MulSV( 1.0f / length, axis );
	b3Quat rotation = b3Dot( direction, b3Vec3_axisX ) < -0.999f
						  ? b3MakeQuatFromAxisAngle( b3Vec3_axisY, B3_PI )
						  : b3ComputeQuatBetweenUnitVectors( b3Vec3_axisX, direction );
	b3WorldTransform transform = { b3OffsetPos( a, b3MulSV( 0.5f, axis ) ), rotation };
	DrawCapsuleEx( transform, 0.5f * length, radius, color, 0.3f, 0.55f, TRANSPARENT_SHADOW_FULL );
}

void DrawWireCircle( b3Pos center, b3Vec3 normal, float radius, int segments, Vec4 color, float thickness )
{
	b3Vec3 n = b3LengthSquared( normal ) > 1.0e-6f ? b3Normalize( normal ) : b3Vec3_axisY;
	b3Vec3 ref = fabsf( n.y ) < 0.9f ? b3Vec3_axisY : b3Vec3_axisX;
	b3Vec3 tangent = b3Normalize( b3Cross( n, ref ) );
	b3Vec3 bitangent = b3Cross( n, tangent );
	b3Pos previous = b3OffsetPos( center, b3MulSV( radius, tangent ) );
	for ( int i = 1; i <= segments; ++i )
	{
		float angle = 2.0f * B3_PI * (float)i / (float)segments;
		b3Vec3 radial =
			b3Add( b3MulSV( radius * cosf( angle ), tangent ), b3MulSV( radius * sinf( angle ), bitangent ) );
		b3Pos next = b3OffsetPos( center, radial );
		DrawLineEx( previous, next, color, thickness, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
		previous = next;
	}
}

void AdapterSegment( b3Pos p1, b3Pos p2, uint32_t color, void* context )
{
	(void)context;
	DrawLineEx( p1, p2, HexToColor( color ), 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
}

void AdapterPoint( b3Pos p, float size, uint32_t color, void* context )
{
	(void)context;
	DrawPointEx( p, HexToColor( color ), size + 1.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
}

void AdapterArrow( b3Pos from, b3Pos to, uint32_t color, void* context )
{
	(void)context;
	DrawArrowEx( from, to, HexToColor( color ), 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM,
				 DEFAULT_ARROW_HEAD_FRAC );
}

void AdapterBox( b3Pos center, b3Quat rotation, b3Vec3 halfExtents, uint32_t color, void* context )
{
	(void)context;
	b3WorldTransform transform = { center, rotation };
	b3Pos corners[8];
	for ( int i = 0; i < 8; ++i )
	{
		b3Vec3 local = { ( i & 1 ) ? halfExtents.x : -halfExtents.x, ( i & 2 ) ? halfExtents.y : -halfExtents.y,
						 ( i & 4 ) ? halfExtents.z : -halfExtents.z };
		corners[i] = b3TransformWorldPoint( transform, local );
	}

	static const int edges[12][2] = { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 }, { 0, 2 }, { 1, 3 },
									  { 4, 6 }, { 5, 7 }, { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 } };
	Vec4 c = HexToColor( color );
	for ( int i = 0; i < 12; ++i )
	{
		DrawLineEx( corners[edges[i][0]], corners[edges[i][1]], c, 1.75f, OVERLAY_THICKNESS_PIXELS,
					OVERLAY_OCCLUSION_DIM );
	}
}

void AdapterSphere( b3Pos center, float radius, uint32_t color, void* context )
{
	(void)context;
	b3WorldTransform transform = { center, b3Quat_identity };
	b3Sphere sphere = { b3Vec3_zero, radius };
	DrawWireSphere( transform, &sphere, 12, HexToColor( color ) );
}

void AdapterCapsule( b3Pos p1, b3Pos p2, float radius, uint32_t color, void* context )
{
	(void)context;
	b3WorldTransform transform = { p1, b3Quat_identity };
	b3Capsule capsule = { b3Vec3_zero, b3SubPos( p2, p1 ), radius };
	DrawWireCapsule( transform, &capsule, 12, HexToColor( color ) );
}

void CpuPause()
{
#if defined( _MSC_VER ) && ( defined( _M_X64 ) || defined( _M_IX86 ) )
	_mm_pause();
#else
	std::this_thread::yield();
#endif
}

class SkyVesselTaskPool
{
public:
	SkyVesselTaskPool()
	{
		unsigned hardware = std::thread::hardware_concurrency();
		int count = hardware > 1u ? (int)hardware : 1;
		m_workerCount = count < 8 ? count : 8;
		try
		{
			m_threads.reserve( (size_t)( m_workerCount - 1 ) );
			for ( int i = 1; i < m_workerCount; ++i )
			{
				m_threads.emplace_back( [this, i] { WorkerLoop( i ); } );
			}
		}
		catch ( ... )
		{
			Shutdown();
			throw;
		}
	}

	~SkyVesselTaskPool()
	{
		Shutdown();
	}

	SkyVesselTaskPool( const SkyVesselTaskPool& ) = delete;
	SkyVesselTaskPool& operator=( const SkyVesselTaskPool& ) = delete;

	void ParallelFor( b3vTaskFcn* task, int32_t itemCount, int32_t minRange, void* taskContext )
	{
		if ( itemCount <= 0 )
		{
			return;
		}

		int32_t chunks = 4 * m_workerCount;
		int32_t range = ( itemCount + chunks - 1 ) / chunks;
		range = range > minRange ? range : minRange;
		range = range > 1 ? range : 1;
		if ( m_workerCount == 1 || itemCount <= range )
		{
			task( 0, itemCount, 0, taskContext );
			return;
		}

		m_task = task;
		m_taskContext = taskContext;
		m_itemCount = itemCount;
		m_range = range;
		m_next.store( 0, std::memory_order_relaxed );
		m_active.store( m_workerCount - 1, std::memory_order_relaxed );
		m_generation.fetch_add( 1, std::memory_order_seq_cst );
		if ( m_sleeping.load( std::memory_order_seq_cst ) > 0 )
		{
			std::lock_guard<std::mutex> lock( m_mutex );
			m_wake.notify_all();
		}

		Drain( 0 );

		for ( int spin = 0; m_active.load( std::memory_order_acquire ) > 0; ++spin )
		{
			if ( ( spin & 2047 ) == 2047 )
			{
				std::this_thread::yield();
			}
			else
			{
				CpuPause();
			}
		}
	}

	static void ParallelForFcn( b3vTaskFcn* task, int32_t itemCount, int32_t minRange, void* taskContext,
								void* schedulerContext )
	{
		static_cast<SkyVesselTaskPool*>( schedulerContext )->ParallelFor( task, itemCount, minRange, taskContext );
	}

	b3vTaskSystem MakeTaskSystem()
	{
		b3vTaskSystem taskSystem = {};
		taskSystem.parallelFor = ParallelForFcn;
		taskSystem.schedulerContext = this;
		taskSystem.workerCount = m_workerCount;
		return taskSystem;
	}

private:
	void Drain( int workerIndex )
	{
		for ( ;; )
		{
			int32_t start = m_next.fetch_add( m_range, std::memory_order_relaxed );
			if ( start >= m_itemCount )
			{
				return;
			}
			int32_t end = m_itemCount - start > m_range ? start + m_range : m_itemCount;
			m_task( start, end, workerIndex, m_taskContext );
		}
	}

	void Shutdown()
	{
		m_quit.store( true, std::memory_order_seq_cst );
		m_generation.fetch_add( 1, std::memory_order_seq_cst );
		{
			std::lock_guard<std::mutex> lock( m_mutex );
			m_wake.notify_all();
		}
		for ( std::thread& thread : m_threads )
		{
			if ( thread.joinable() )
			{
				thread.join();
			}
		}
	}

	void WorkerLoop( int workerIndex )
	{
		uint64_t seen = 0;
		for ( ;; )
		{
			uint64_t gen = m_generation.load( std::memory_order_acquire );
			if ( gen == seen )
			{
				for ( int spin = 0; spin < 4000; ++spin )
				{
					CpuPause();
					gen = m_generation.load( std::memory_order_acquire );
					if ( gen != seen || m_quit.load( std::memory_order_acquire ) )
					{
						break;
					}
				}
				if ( gen == seen && m_quit.load( std::memory_order_acquire ) == false )
				{
					m_sleeping.fetch_add( 1, std::memory_order_seq_cst );
					{
						std::unique_lock<std::mutex> lock( m_mutex );
						m_wake.wait( lock, [this, seen] {
							return m_generation.load( std::memory_order_seq_cst ) != seen ||
								   m_quit.load( std::memory_order_acquire );
						} );
					}
					m_sleeping.fetch_sub( 1, std::memory_order_relaxed );
					gen = m_generation.load( std::memory_order_acquire );
				}
			}

			if ( m_quit.load( std::memory_order_acquire ) )
			{
				return;
			}

			seen = gen;
			Drain( workerIndex );
			m_active.fetch_sub( 1, std::memory_order_release );
		}
	}

	std::vector<std::thread> m_threads;
	std::mutex m_mutex;
	std::condition_variable m_wake;
	std::atomic<int32_t> m_next{ 0 };
	std::atomic<int32_t> m_active{ 0 };
	std::atomic<int32_t> m_sleeping{ 0 };
	std::atomic<uint64_t> m_generation{ 0 };
	std::atomic<bool> m_quit{ false };
	b3vTaskFcn* m_task = nullptr;
	void* m_taskContext = nullptr;
	int32_t m_itemCount = 0;
	int32_t m_range = 1;
	int m_workerCount = 1;
};

struct SkyIslandSpec
{
	float radius;
	float angle;
	float y;
	float scale;
};

struct SkyIsland
{
	b3Pos position;
	float scale;
	b3Vec3 windDir;
	float wakeLen;
};

enum SailState
{
	kSailStall = 0,
	kSailOptimal = 1,
	kSailDrift = 2,
};

struct SkyVesselConfig
{
	float baseMassKg = 1000.0f;
	float moduleLeverZ = 2.4f;
	float comMinZ = -0.65f;
	float comMaxZ = 0.35f;
	float neutralPointZ = 0.52f;
	float airDensity = 1.225f;

	float outwardSpeed = 32.0f;
	float swirlSpeed = 12.0f;
	float lowerOutward = 0.0f;
	float lowerSwirl = 6.0f;

	float hullDragCoeff = 0.5f;
	float sailLiftCoeff = 4.0f;
	float sailDragCoeff = 0.9f;
	// The sail lift is perpendicular to the apparent wind, so its side force pushes to leeward. The keel and
	// ballast resist that side force the way a sailboat keel and ballast keel do.
	float keelGripCoeff = 3000.0f;
	float keelDragCoeff = 0.4f;
	float rightingTorque = 60000.0f;
	float rollDampingTorque = 12000.0f;

	float wingLiftCoeff = 18.0f;
	float wingBaseCl = 0.85f;
	float wingAoASlope = 2.6f;
	float tailLiftRatio = 0.25f;
	float elevatorAuthority = 0.45f;
	float rollTorque = 3800.0f;
	float rudderYawTorque = 1650.0f;
};
} // namespace

class VortexelSkyVessel : public Sample
{
public:
	explicit VortexelSkyVessel( SampleContext* context )
		: Sample( context )
	{
		m_system = nullptr;
		m_stormEmitterId = b3v_nullEmitterId;
		m_moteShape = -1;
		m_vesselBodyId = b3_nullBodyId;

		m_frontWeightKg = 100.0f;
		m_rearWeightKg = 100.0f;
		m_comZ = 0.0f;
		m_staticMargin = m_cfg.neutralPointZ;

		m_chaseCamera = true;
		m_showGizmos = true;
		m_showWakes = true;
		m_showStreaks = true;
		m_showMotes = true;
		m_useVortexelCfd = true;
		m_showWindSlice = false;
		m_showPressureSlice = false;
		m_showMaskSlice = false;
		m_drawFlags = 0u;
		m_sliceSpacing = 4.0f;
		m_sliceMaxSpeed = 42.0f;
		m_pressureScale = 2.0f;
		m_drawRadius = 60.0f;

		m_latched = true;
		m_latchSail = 1.0f;
		m_latchKeel = 1.0f;
		m_mouseSail = false;
		m_mouseKeel = false;

		m_pitchInput = 0.0f;
		m_rollInput = 0.0f;
		m_sailTension = 0.0f;
		m_keelDeploy = 0.0f;

		m_airspeed = 0.0f;
		m_radialProgress = 0.0f;
		m_altitude = 45.0f;
		m_aoaDeg = 0.0f;
		m_heelDeg = 0.0f;
		m_distToStorm = 200.0f;
		m_lastTackAngleRad = 0.78f;
		m_sailState = kSailOptimal;

		m_visWind = b3Vec3_zero;
		m_visSailLift = b3Vec3_zero;
		m_visKeelGrip = b3Vec3_zero;
		m_visWingLift = b3Vec3_zero;
		m_upperWind = b3Vec3_zero;
		m_lowerWind = b3Vec3_zero;
		m_smoothCamPos = { 208.8f, 49.2f, -8.8f };
		m_time = 0.0f;
		m_random = 0x51A7BEEFu;

		b3World_SetGravity( m_worldId, { 0.0f, -9.81f, 0.0f } );
		m_shadowSplitNear = 1.0f;
		m_shadowSplitFar = 320.0f;

		BuildWorld();
		BuildVesselBody();
		CreateVortexelSystem();
		InitWindStreaks();
		ApplyWeightCustomization();
		ResetVesselToOuterOrbit();
		WarmupVortexel();

		if ( context->restart == false )
		{
			SyncChaseCamera( 1.0f );
		}
	}

	~VortexelSkyVessel() override
	{
		b3vSystem_Destroy( m_system );
		m_system = nullptr;
	}

	void BuildWorld()
	{
		b3BodyDef coreDef = b3DefaultBodyDef();
		coreDef.name = "storm core pillar";
		coreDef.position = { 0.0f, 40.0f, 0.0f };
		b3BodyId coreId = b3CreateBody( m_worldId, &coreDef );

		b3HullData* coreHull = b3CreateCylinder( 340.0f, 8.0f, -170.0f, 16 );
		b3ShapeDef coreShape = b3DefaultShapeDef();
		coreShape.baseMaterial.customColor = b3MakeDebugColor( (b3HexColor)0x38BDF8u, b3_debugMaterialMetallic );
		b3CreateHullShape( coreId, &coreShape, coreHull );
		b3DestroyHull( coreHull );

		static const SkyIslandSpec specs[7] = {
			{ 120.0f, 0.40f, 42.0f, 16.0f }, { 155.0f, 2.10f, 52.0f, 19.0f }, { 185.0f, 4.00f, 38.0f, 18.0f },
			{ 225.0f, 0.85f, 46.0f, 22.0f }, { 265.0f, 3.10f, 56.0f, 20.0f }, { 310.0f, 5.20f, 40.0f, 25.0f },
			{ 360.0f, 1.80f, 48.0f, 22.0f },
		};

		b3ShapeDef rockDef = b3DefaultShapeDef();
		rockDef.baseMaterial.customColor = 0x334155u;

		b3ShapeDef grassDef = b3DefaultShapeDef();
		grassDef.baseMaterial.customColor = 0x2D5A4Cu;

		m_islands.clear();
		for ( const SkyIslandSpec& spec : specs )
		{
			b3Pos pos = { spec.radius * cosf( spec.angle ), spec.y, spec.radius * sinf( spec.angle ) };
			b3BodyDef islandDef = b3DefaultBodyDef();
			islandDef.name = "floating island";
			islandDef.position = pos;
			b3BodyId islandId = b3CreateBody( m_worldId, &islandDef );

			float coneHeight = spec.scale * 1.45f;
			b3HullData* rockHull = b3CreateCone( coneHeight, spec.scale * 0.08f, spec.scale, 7 );
			b3Transform rockXform = { { 0.0f, -coneHeight, 0.0f }, b3Quat_identity };
			b3CreateTransformedHullShape( islandId, &rockDef, rockHull, rockXform, { 1.0f, 1.0f, 1.0f } );
			b3DestroyHull( rockHull );

			b3HullData* plateauHull = b3CreateCone( 2.5f, spec.scale * 1.02f, spec.scale * 0.98f, 7 );
			b3CreateHullShape( islandId, &grassDef, plateauHull );
			b3DestroyHull( plateauHull );

			b3Vec3 radial = b3Normalize( { (float)pos.x, 0.0f, (float)pos.z } );
			b3Vec3 tangent = { -radial.z, 0.0f, radial.x };
			b3Vec3 windDir = b3Normalize(
				b3Add( b3MulSV( m_cfg.outwardSpeed, radial ), b3MulSV( m_cfg.swirlSpeed, tangent ) ) );

			SkyIsland island;
			island.position = pos;
			island.scale = spec.scale;
			island.windDir = windDir;
			island.wakeLen = spec.scale * 3.4f;
			m_islands.push_back( island );
		}
	}

	void BuildVesselBody()
	{
		b3BodyDef def = b3DefaultBodyDef();
		def.name = "sky vessel";
		def.type = b3_dynamicBody;
		def.position = { 200.0f, 45.0f, 0.0f };
		def.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisY, 2.35619449f );
		def.linearVelocity = { -14.0f, 0.0f, 16.0f };
		def.linearDamping = 0.04f;
		def.angularDamping = 2.2f;
		def.enableSleep = false;
		m_vesselBodyId = b3CreateBody( m_worldId, &def );

		b3Vec3 hullPoints[12];
		for ( int i = 0; i < 6; ++i )
		{
			float angle = ( 2.0f * B3_PI * (float)i ) / 6.0f;
			float c = cosf( angle );
			float s = sinf( angle );
			hullPoints[i] = { 0.75f * c, 0.435f * s, 2.75f };
			hullPoints[6 + i] = { 0.08f * c, 0.05f * s, -2.75f };
		}
		b3HullData* skiffHull = b3CreateHull( hullPoints, 12, 12 );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.density = 1.0f;
		shapeDef.updateBodyMass = false;
		shapeDef.baseMaterial.customColor = b3MakeDebugColor( (b3HexColor)0x1E293Bu, b3_debugMaterialMetallic );
		shapeDef.filter.categoryBits = kVesselCategory;
		b3CreateHullShape( m_vesselBodyId, &shapeDef, skiffHull );
		b3DestroyHull( skiffHull );
	}

	void CreateVortexelSystem()
	{
		b3vSystemDef def = b3vDefaultSystemDef();
		def.taskSystem = m_pool.MakeTaskSystem();
		def.worldId = m_worldId;
		def.anchor = b3Pos_zero;
		def.moduleFlags = b3v_moduleGeometry | b3v_moduleTurbulence | b3v_modulePhysics;
		def.applyWindToBodies = false;

		// Keep dynamic hull collider out of environmental CFD cells to avoid self-blocking sail flow.
		def.bridge.movingFilter.maskBits = ~kVesselCategory;
		def.bridge.thinCategoryBits = 0u;

		def.geometry.voxelSize = 0.5f;
		def.geometry.voxelCountX = 224;
		def.geometry.voxelCountY = 112;
		def.geometry.voxelCountZ = 224;
		def.geometry.blockCapacity = 16384;
		def.geometry.recenterBlocks = 2;

		def.turbulence.cellSize = 2.0f;
		def.turbulence.cellCountX = 64;
		def.turbulence.cellCountY = 32;
		def.turbulence.cellCountZ = 64;
		def.turbulence.recenterCells = 2;
		def.turbulence.injectionRate = 2.5f;
		def.turbulence.velocityDamping = 0.02f;
		def.turbulence.vorticityStrength = 0.35f;
		def.turbulence.fallbackAttenuation = 1.0f;
		def.turbulence.emitterCoupling = 8.0f;

		def.physics.particleCapacity = 2048;
		def.physics.gravity = b3Vec3_zero;
		def.physics.enableParticleCollision = false;
		def.physics.linearDamping = 0.0f;
		def.physics.killHeight = -200.0f;

		b3vMemoryBudget budget = b3vComputeSystemMemory( &def );
		if ( budget.totalBytes > 0 && budget.totalBytes < def.limits.totalBytes )
		{
			m_system = b3vSystem_Create( &def );
		}
		if ( m_system == nullptr )
		{
			return;
		}

		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr )
		{
			b3vWindEmitterDef stormDef = b3vDefaultWindEmitterDef();
			stormDef.position = { 0.0f, 45.0f, 0.0f };
			stormDef.shape = b3v_windCylinder;
			stormDef.radius = 48.0f;
			stormDef.halfExtents = { 48.0f, 120.0f, 48.0f };
			stormDef.axialSpeed = 8.0f;
			stormDef.radialSpeed = m_cfg.outwardSpeed;
			// Emitter cross(Y, flat) = (+qz, 0, -qx), opposite of (-radZ, 0, +radX).
			stormDef.swirlSpeed = -m_cfg.swirlSpeed;
			stormDef.turbulence = 0.35f;
			stormDef.turbulenceFrequency = 0.12f;
			stormDef.falloff = b3v_falloffSmooth;
			stormDef.innerFraction = 0.35f;
			m_stormEmitterId = b3vTurbulence_CreateEmitter( turbulence, &stormDef );
		}

		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics != nullptr )
		{
			b3vParticleShape mote = b3vMakeSphereShape( 0.06f );
			mote.windResponse = 9.0f;
			mote.restitution = 0.0f;
			m_moteShape = b3vPhysics_AddShape( physics, &mote );
		}
	}

	void WarmupVortexel()
	{
		if ( m_system == nullptr )
		{
			return;
		}

		b3Pos spawnPos = { 200.0f, 45.0f, 0.0f };
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr )
		{
			b3vTurbulence_SetGlobalWind( turbulence, ComputeOpenUpperWind( spawnPos ) );
		}

		for ( int i = 0; i < 4; ++i )
		{
			b3vSystem_Step( m_system, spawnPos, 1.0f / 60.0f );
		}
		RefreshMotes( spawnPos );
	}

	void InitWindStreaks()
	{
		b3Pos spawnPos = { 200.0f, 45.0f, 0.0f };
		m_upperStreaks.resize( kUpperStreakCount );
		m_lowerStreaks.resize( kLowerStreakCount );
		for ( b3Pos& pt : m_upperStreaks )
		{
			pt = { spawnPos.x + RandomRange( &m_random, -32.0f, 32.0f ),
				   spawnPos.y + RandomRange( &m_random, 0.8f, 12.0f ),
				   spawnPos.z + RandomRange( &m_random, -32.0f, 32.0f ) };
		}
		for ( b3Pos& pt : m_lowerStreaks )
		{
			pt = { spawnPos.x + RandomRange( &m_random, -32.0f, 32.0f ),
				   spawnPos.y + RandomRange( &m_random, -12.0f, -1.2f ),
				   spawnPos.z + RandomRange( &m_random, -32.0f, 32.0f ) };
		}
	}

	void ApplyWeightCustomization()
	{
		float totalMass = m_cfg.baseMassKg + m_frontWeightKg + m_rearWeightKg;
		float rawZ = ( -m_cfg.moduleLeverZ * m_frontWeightKg + m_cfg.moduleLeverZ * m_rearWeightKg ) / totalMass;
		m_comZ = ClampFloat( rawZ, m_cfg.comMinZ, m_cfg.comMaxZ );
		m_staticMargin = m_cfg.neutralPointZ - m_comZ;

		float scale = totalMass / 1200.0f;
		b3MassData massData = {};
		massData.mass = totalMass;
		massData.center = { 0.0f, 0.0f, m_comZ };
		massData.inertia = {
			{ 2400.0f * scale, 0.0f, 0.0f },
			{ 0.0f, 3200.0f * scale, 0.0f },
			{ 0.0f, 0.0f, 1400.0f * scale },
		};
		b3Body_SetMassData( m_vesselBodyId, massData );
	}

	void SyncStormEmitter()
	{
		if ( m_system == nullptr )
		{
			return;
		}
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence == nullptr || m_stormEmitterId.index1 == 0 )
		{
			return;
		}
		if ( b3vTurbulence_IsEmitterValid( turbulence, m_stormEmitterId ) )
		{
			b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
			def.position = { 0.0f, 45.0f, 0.0f };
			def.shape = b3v_windCylinder;
			def.radius = 48.0f;
			def.halfExtents = { 48.0f, 120.0f, 48.0f };
			def.axialSpeed = 8.0f;
			def.radialSpeed = m_cfg.outwardSpeed;
			def.swirlSpeed = -m_cfg.swirlSpeed;
			def.turbulence = 0.35f;
			def.turbulenceFrequency = 0.12f;
			def.falloff = b3v_falloffSmooth;
			def.innerFraction = 0.35f;
			b3vTurbulence_DestroyEmitter( turbulence, m_stormEmitterId );
			m_stormEmitterId = b3vTurbulence_CreateEmitter( turbulence, &def );
		}
	}

	void ResetVesselToOuterOrbit( bool keepLatched = true )
	{
		b3Pos spawnPos = { 200.0f, 45.0f, 0.0f };
		// Bow toward -x +z, about 70 degrees off the true wind on a close-hauled tack, moving along the bow.
		b3Quat spawnQuat = b3MakeQuatFromAxisAngle( b3Vec3_axisY, 2.35619449f );
		b3Vec3 spawnVel = { -14.0f, 0.0f, 16.0f };

		b3Body_SetTransform( m_vesselBodyId, spawnPos, spawnQuat );
		b3Body_SetLinearVelocity( m_vesselBodyId, spawnVel );
		b3Body_SetAngularVelocity( m_vesselBodyId, b3Vec3_zero );

		m_pitchInput = 0.0f;
		m_rollInput = 0.0f;
		m_latched = keepLatched;
		m_latchSail = keepLatched ? 1.0f : 0.0f;
		m_latchKeel = keepLatched ? 1.0f : 0.0f;
		m_sailTension = 0.0f;
		m_keelDeploy = 0.0f;
		m_lastTackAngleRad = 0.78f;
		m_smoothCamPos = { 208.8f, 49.2f, -8.8f };

		if ( m_system != nullptr )
		{
			b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
			if ( turbulence != nullptr )
			{
				b3vTurbulence_SetGlobalWind( turbulence, ComputeOpenUpperWind( spawnPos ) );
			}
		}
	}

	b3Vec3 ComputeOpenUpperWind( b3Pos pos ) const
	{
		float rx = (float)pos.x;
		float rz = (float)pos.z;
		float dist = hypotf( rx, rz );
		if ( dist < 0.1f )
		{
			return b3Vec3_zero;
		}
		float invD = 1.0f / dist;
		float radX = rx * invD;
		float radZ = rz * invD;
		float tanX = -radZ;
		float tanZ = radX;
		return { radX * m_cfg.outwardSpeed + tanX * m_cfg.swirlSpeed, 0.0f,
				 radZ * m_cfg.outwardSpeed + tanZ * m_cfg.swirlSpeed };
	}

	b3Vec3 ComputeOpenLowerWind( b3Pos pos ) const
	{
		float rx = (float)pos.x;
		float rz = (float)pos.z;
		float dist = hypotf( rx, rz );
		if ( dist < 0.1f )
		{
			return b3Vec3_zero;
		}
		float invD = 1.0f / dist;
		float radX = rx * invD;
		float radZ = rz * invD;
		float tanX = -radZ;
		float tanZ = radX;
		return { radX * m_cfg.lowerOutward + tanX * m_cfg.lowerSwirl, 0.0f,
				 radZ * m_cfg.lowerOutward + tanZ * m_cfg.lowerSwirl };
	}

	float SampleAnalyticWakeAttenuation( b3Pos pos ) const
	{
		for ( const SkyIsland& island : m_islands )
		{
			float dx = (float)( pos.x - island.position.x );
			float dy = (float)( pos.y - island.position.y );
			float dz = (float)( pos.z - island.position.z );
			if ( fabsf( dy ) < island.scale * 1.2f )
			{
				float along = dx * island.windDir.x + dz * island.windDir.z;
				if ( along > 0.0f && along < island.wakeLen )
				{
					float perpSq = ( dx * dx + dz * dz ) - along * along;
					if ( perpSq < island.scale * island.scale )
					{
						return 0.22f;
					}
				}
			}
		}
		return 1.0f;
	}

	void SampleTwoLayerWind( b3Pos pos, b3Pos sailSamplePos, b3Vec3* outUpper, b3Vec3* outLower ) const
	{
		b3Vec3 openUpper = ComputeOpenUpperWind( pos );
		b3Vec3 openLower = ComputeOpenLowerWind( pos );

		if ( m_useVortexelCfd && m_system != nullptr )
		{
			b3Vec3 cfdUpper = b3vSystem_SampleWind( m_system, sailSamplePos );
			float openLen = b3Length( openUpper );
			float cfdLen = b3Length( cfdUpper );
			float shelterFactor = openLen > 1.0f ? ClampFloat( cfdLen / openLen, 0.15f, 1.0f ) : 1.0f;
			*outUpper = cfdUpper;
			*outLower = b3MulSV( shelterFactor, openLower );
		}
		else
		{
			float atten = SampleAnalyticWakeAttenuation( pos );
			*outUpper = b3MulSV( atten, openUpper );
			*outLower = b3MulSV( atten, openLower );
		}
	}

	void StepAerodynamics( float dt )
	{
		bool wantUiMouse = ImGui::GetCurrentContext() != nullptr && ImGui::GetIO().WantCaptureMouse;
		bool wantUiKey = ImGui::GetCurrentContext() != nullptr && ImGui::GetIO().WantCaptureKeyboard;

		float kbPitch = 0.0f;
		float kbRoll = 0.0f;
		float kbSail = 0.0f;
		float kbKeel = 0.0f;
		bool dump = false;

		if ( wantUiKey == false )
		{
			kbPitch = ( IsKeyDown( KEY_S ) ? 1.0f : 0.0f ) - ( IsKeyDown( KEY_W ) ? 1.0f : 0.0f );
			kbRoll = ( IsKeyDown( KEY_D ) ? 1.0f : 0.0f ) - ( IsKeyDown( KEY_A ) ? 1.0f : 0.0f );
			kbSail = IsKeyDown( SAPP_KEYCODE_E ) ? 1.0f : 0.0f;
			kbKeel = ( IsKeyDown( KEY_LEFT_SHIFT ) || IsKeyDown( KEY_RIGHT_SHIFT ) ) ? 1.0f : 0.0f;
			dump = IsKeyDown( KEY_SPACE );
		}
		if ( wantUiMouse == false && m_chaseCamera )
		{
			if ( m_mouseSail )
			{
				kbSail = 1.0f;
			}
			if ( m_mouseKeel )
			{
				kbKeel = 1.0f;
			}
		}

		m_pitchInput += ( kbPitch - m_pitchInput ) * 0.25f;
		m_rollInput += ( kbRoll - m_rollInput ) * 0.25f;

		if ( dump )
		{
			m_sailTension = 0.0f;
			m_keelDeploy = 0.0f;
			m_latchSail = 0.0f;
			m_latchKeel = 0.0f;
		}
		else
		{
			float targetSail = kbSail > ( m_latched ? m_latchSail : 0.0f ) ? kbSail : ( m_latched ? m_latchSail : 0.0f );
			float targetKeel = kbKeel > ( m_latched ? m_latchKeel : 0.0f ) ? kbKeel : ( m_latched ? m_latchKeel : 0.0f );
			m_sailTension += ( targetSail - m_sailTension ) * 0.18f;
			m_keelDeploy += ( targetKeel - m_keelDeploy ) * 0.16f;
		}

		b3WorldTransform xform = b3Body_GetTransform( m_vesselBodyId );
		b3Pos pos = xform.p;
		b3Quat quat = xform.q;
		b3Vec3 vel = b3Body_GetLinearVelocity( m_vesselBodyId );
		b3Vec3 angVel = b3Body_GetAngularVelocity( m_vesselBodyId );

		b3Vec3 forward = b3Normalize( b3RotateVector( quat, { 0.0f, 0.0f, -1.0f } ) );
		b3Vec3 up = b3Normalize( b3RotateVector( quat, b3Vec3_axisY ) );
		b3Vec3 right = b3Normalize( b3RotateVector( quat, b3Vec3_axisX ) );

		// Sail center of effort sits just aft of the keel center of lateral resistance (z = 0): mild weather
		// helm, so the hull rounds up toward the wind instead of bearing away when the sail loads up.
		b3Pos sailWorldPos = b3TransformWorldPoint( xform, { 0.0f, 0.55f, 0.05f } );
		SampleTwoLayerWind( pos, sailWorldPos, &m_upperWind, &m_lowerWind );
		m_visWind = m_upperWind;

		b3Vec3 appWind = b3Sub( m_upperWind, vel );
		float appSpeed = b3Length( appWind );
		float qDyn = 0.5f * m_cfg.airDensity * appSpeed * appSpeed;

		// Equation 3a: Quadratic aerodynamic hull drag.
		if ( appSpeed > 0.05f )
		{
			b3Vec3 hullDrag = b3MulSV( 0.5f * m_cfg.airDensity * m_cfg.hullDragCoeff * appSpeed, appWind );
			b3Body_ApplyForce( m_vesselBodyId, hullDrag, pos, true );
		}

		// Equation 3b: Continuous sail lift and parasitic stall drag.
		m_visSailLift = b3Vec3_zero;
		if ( appSpeed > 0.1f && m_sailTension > 0.01f )
		{
			float windFwd = b3Dot( appWind, forward );
			float windRight = b3Dot( appWind, right );
			float planarSpeed = hypotf( windFwd, windRight );
			if ( planarSpeed > 0.1f )
			{
				float alpha = atan2f( windRight, -windFwd );
				m_lastTackAngleRad = alpha;
				float absAlphaDeg = fabsf( alpha ) * ( 180.0f / B3_PI );

				if ( absAlphaDeg <= 22.0f )
				{
					m_sailState = kSailStall;
				}
				else if ( absAlphaDeg >= 30.0f && absAlphaDeg <= 68.0f )
				{
					m_sailState = kSailOptimal;
				}
				else
				{
					m_sailState = kSailDrift;
				}

				float tackEff = fmaxf( 0.0f, sinf( 2.0f * fabsf( alpha ) ) );
				float signAlpha = alpha > 0.0f ? 1.0f : ( alpha < 0.0f ? -1.0f : 0.0f );
				b3Vec3 rawDir = b3Add( b3MulSV( fabsf( sinf( alpha ) ), forward ),
									   b3MulSV( signAlpha * cosf( alpha ), right ) );
				b3Vec3 liftDir = b3LengthSquared( rawDir ) > 1.0e-6f ? b3Normalize( rawDir ) : forward;

				float sailLiftMag = qDyn * m_cfg.sailLiftCoeff * tackEff * m_sailTension * 3.5f;
				b3Vec3 sailLift = b3MulSV( sailLiftMag, liftDir );

				float stallFactor = 0.25f + 0.75f * fmaxf( 0.0f, cosf( alpha ) );
				b3Vec3 appDir = b3MulSV( 1.0f / appSpeed, appWind );
				b3Vec3 sailDrag = b3MulSV( qDyn * m_cfg.sailDragCoeff * stallFactor * m_sailTension * 3.5f, appDir );

				b3Body_ApplyForce( m_vesselBodyId, b3Add( sailLift, sailDrag ), sailWorldPos, true );
				m_visSailLift = sailLift;
			}
		}
		else
		{
			m_sailState = kSailDrift;
		}

		// Equation 3c: Submerged shear-keel lateral grip and forward drag.
		m_visKeelGrip = b3Vec3_zero;
		if ( m_keelDeploy > 0.01f )
		{
			b3Vec3 keelRelVel = b3Sub( vel, m_lowerWind );
			float lateralSlip = b3Dot( keelRelVel, right );
			float forwardSlip = b3Dot( keelRelVel, forward );

			b3Vec3 keelGrip = b3MulSV( -lateralSlip * m_cfg.keelGripCoeff * m_keelDeploy, right );
			b3Vec3 keelDrag =
				b3MulSV( -forwardSlip * fabsf( forwardSlip ) * m_cfg.keelDragCoeff * m_keelDeploy, forward );

			b3Pos keelWorldPos = b3TransformWorldPoint( xform, { 0.0f, -0.25f, 0.0f } );
			b3Body_ApplyForce( m_vesselBodyId, b3Add( keelGrip, keelDrag ), keelWorldPos, true );
			m_visKeelGrip = keelGrip;
		}

		// Equation 3d: Self-righting pendulum ballast torque.
		float heelSin = ClampFloat( right.y, -1.0f, 1.0f );
		float rollRate = b3Dot( angVel, forward );
		b3Body_ApplyTorque(
			m_vesselBodyId,
			b3MulSV( heelSin * m_cfg.rightingTorque - rollRate * m_cfg.rollDampingTorque, forward ), true );

		// Equation 4 & 5: Swept wing lift + stabilizing horizontal tailplane.
		b3Vec3 relAir = b3Sub( vel, m_upperWind );
		float fwdAir = b3Dot( relAir, forward );
		float upAir = b3Dot( relAir, up );
		float wingAoA = atan2f( -upAir, fmaxf( 2.0f, fwdAir ) );
		m_aoaDeg = wingAoA * ( 180.0f / B3_PI );

		float clWing = m_cfg.wingBaseCl + m_cfg.wingAoASlope * sinf( 2.0f * ClampFloat( wingAoA, -0.5f, 0.5f ) ) * 0.5f;
		float fwdPos = fmaxf( 0.0f, fwdAir );
		float wingLiftMag = fwdPos * fwdPos * m_cfg.wingLiftCoeff * clWing;
		b3Vec3 wingLift = b3MulSV( wingLiftMag, up );
		b3Pos wingWorldPos = b3TransformWorldPoint( xform, { 0.0f, 0.12f, 0.0f } );
		b3Body_ApplyForce( m_vesselBodyId, wingLift, wingWorldPos, true );
		m_visWingLift = wingLift;

		b3Vec3 tailOffsetWorld = b3RotateVector( quat, { 0.0f, 0.16f, 2.6f } );
		b3Vec3 tailVel = b3Sub( b3Add( vel, b3Cross( angVel, tailOffsetWorld ) ), m_upperWind );
		float tailFwd = fmaxf( 3.0f, b3Dot( tailVel, forward ) );
		float tailUp = b3Dot( tailVel, up );
		float tailAoA = atan2f( -tailUp, tailFwd ) - m_pitchInput * m_cfg.elevatorAuthority;
		float tailLiftMag = tailFwd * tailFwd * ( m_cfg.wingLiftCoeff * m_cfg.tailLiftRatio ) * m_cfg.wingAoASlope *
							ClampFloat( tailAoA, -0.45f, 0.45f );
		b3Vec3 tailLift = b3MulSV( tailLiftMag, up );
		b3Body_ApplyForce( m_vesselBodyId, tailLift, b3OffsetPos( pos, tailOffsetWorld ), true );

		// Pilot roll and rudder yaw: A/D rolls and turns toward the same side. Yaw follows the pilot input, not the
		// heel, because the passive leeward heel from the sail must not steer the hull downwind.
		b3Vec3 controlTorque = b3Add( b3MulSV( m_rollInput * m_cfg.rollTorque, forward ),
									  b3MulSV( -m_rollInput * m_cfg.rudderYawTorque, up ) );
		b3Body_ApplyTorque( m_vesselBodyId, controlTorque, true );

		// Soft altitude safety floor.
		if ( pos.y < -15.0 )
		{
			b3Body_ApplyForce( m_vesselBodyId, { 0.0f, ( -15.0f - (float)pos.y ) * 900.0f, 0.0f }, pos, true );
		}
		(void)dt;
	}

	void RefreshMotes( b3Pos center )
	{
		if ( m_system == nullptr || m_moteShape < 0 )
		{
			return;
		}
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics == nullptr )
		{
			return;
		}

		int32_t count = 0;
		const b3vParticle* existing = b3vPhysics_GetParticles( physics, &count );
		int inRange = 0;
		for ( int32_t i = 0; i < count; ++i )
		{
			b3Vec3 delta = b3SubPos( b3ToPos( existing[i].position ), center );
			if ( b3LengthSquared( delta ) <= 42.0f * 42.0f )
			{
				++inRange;
			}
		}

		if ( count > 1400 && inRange < 120 )
		{
			b3vPhysics_Clear( physics );
			count = 0;
			inRange = 0;
		}

		int needed = kMoteTargetCount - inRange;
		if ( needed <= 0 )
		{
			return;
		}

		std::vector<b3vParticleDef> defs;
		defs.reserve( (size_t)needed );
		b3Vec3 initVel = ComputeOpenUpperWind( center );
		for ( int i = 0; i < needed; ++i )
		{
			b3vParticleDef pd = b3vDefaultParticleDef();
			pd.position = b3OffsetPos( center, { RandomRange( &m_random, -36.0f, 36.0f ),
												 RandomRange( &m_random, -10.0f, 14.0f ),
												 RandomRange( &m_random, -36.0f, 36.0f ) } );
			pd.linearVelocity = initVel;
			pd.scale = RandomRange( &m_random, 0.8f, 1.4f );
			pd.lifetime = RandomRange( &m_random, 2.5f, 5.5f );
			pd.shapeIndex = m_moteShape;
			pd.tag = kMoteTag;
			pd.flags = B3V_PARTICLE_NO_PARTICLE_COLLISION;
			defs.push_back( pd );
		}
		b3vPhysics_Spawn( physics, defs.data(), (int32_t)defs.size() );
	}

	void UpdateWindStreaks( std::vector<b3Pos>& streaks, b3Pos center, b3Vec3 windVec, float dt, float yMin, float yMax )
	{
		float speed = b3Length( windVec );
		b3Vec3 dir = speed > 0.05f ? b3MulSV( 1.0f / speed, windVec ) : b3Vec3_axisX;
		b3Vec3 step = b3MulSV( speed * dt, dir );
		for ( b3Pos& pt : streaks )
		{
			pt = b3OffsetPos( pt, step );
			if ( pt.x - center.x > 32.0 )
			{
				pt.x -= 64.0;
			}
			else if ( pt.x - center.x < -32.0 )
			{
				pt.x += 64.0;
			}
			if ( pt.z - center.z > 32.0 )
			{
				pt.z -= 64.0;
			}
			else if ( pt.z - center.z < -32.0 )
			{
				pt.z += 64.0;
			}
			if ( pt.y - center.y > (double)yMax )
			{
				pt.y = center.y + (double)yMin;
			}
			else if ( pt.y - center.y < (double)yMin )
			{
				pt.y = center.y + (double)yMax;
			}
		}
	}

	void UpdateTelemetryAndEffects( float dt )
	{
		b3WorldTransform xform = b3Body_GetTransform( m_vesselBodyId );
		b3Pos pos = xform.p;
		b3Quat quat = xform.q;
		b3Vec3 vel = b3Body_GetLinearVelocity( m_vesselBodyId );
		b3Vec3 right = b3Normalize( b3RotateVector( quat, b3Vec3_axisX ) );
		float heelSin = ClampFloat( right.y, -1.0f, 1.0f );

		b3Vec3 relAir = b3Sub( vel, m_upperWind );
		m_airspeed = b3Length( relAir );
		m_altitude = (float)pos.y;
		m_heelDeg = asinf( heelSin ) * ( 180.0f / B3_PI );
		m_distToStorm = hypotf( (float)pos.x, (float)pos.z );

		if ( m_distToStorm > 0.05f )
		{
			float invD = 1.0f / m_distToStorm;
			b3Vec3 radialDir = { (float)pos.x * invD, 0.0f, (float)pos.z * invD };
			m_radialProgress = -b3Dot( vel, radialDir );
		}
		else
		{
			m_radialProgress = 0.0f;
		}

		UpdateWindStreaks( m_upperStreaks, pos, m_upperWind, dt, 0.8f, 12.0f );
		UpdateWindStreaks( m_lowerStreaks, pos, m_lowerWind, dt, -12.0f, -1.2f );

		if ( m_system != nullptr )
		{
			b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
			if ( turbulence != nullptr )
			{
				b3vTurbulence_SetGlobalWind( turbulence, ComputeOpenUpperWind( pos ) );
			}
			b3vSystem_Step( m_system, pos, dt );
			RefreshMotes( pos );
		}
	}

	void SyncChaseCamera( float dt )
	{
		b3WorldTransform xform = b3Body_GetTransform( m_vesselBodyId );
		b3Pos pos = xform.p;
		b3Pos target = b3OffsetPos( pos, { 0.0f, 1.2f, 0.0f } );

		if ( m_chaseCamera )
		{
			b3Pos desiredCam = b3TransformWorldPoint( xform, { 0.0f, 4.2f, 12.5f } );
			float lerpAlpha = 1.0f - expf( -6.0f * dt );
			b3Vec3 camDelta = b3SubPos( desiredCam, m_smoothCamPos );
			m_smoothCamPos = b3OffsetPos( m_smoothCamPos, b3MulSV( lerpAlpha, camDelta ) );

			b3Vec3 offset = b3SubPos( m_smoothCamPos, target );
			float radius = b3Length( offset );
			if ( radius < 1.0f )
			{
				radius = 12.5f;
				offset = { 0.0f, 4.2f, 12.5f };
			}
			b3Vec3 dir = b3MulSV( 1.0f / radius, offset );
			float pitch = asinf( ClampFloat( dir.y, -0.995f, 0.995f ) );
			float yaw = atan2f( dir.x, dir.z );

			m_camera->SetTarget( target );
			m_camera->SetOrbit( yaw, pitch, radius );
			SetDrawOrigin( m_camera->DrawOrigin() );
		}
	}

	void Step() override
	{
		bool willStep = ( m_context->pause == false || m_context->singleStep > 0 ) && m_context->hertz > 0.0f;
		float dt = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;

		if ( willStep )
		{
			m_time += dt;
			StepAerodynamics( dt );
		}

		Sample::Step();

		if ( m_didStep && dt > 0.0f )
		{
			UpdateTelemetryAndEffects( dt );
		}

		if ( m_chaseCamera )
		{
			SyncChaseCamera( m_didStep ? dt : 0.0f );
		}

		DrawTextLine( "%s | %s (%+.1f m/s) | Airspeed %.1f m/s | Alt %.1f m | Margin %+.2f m",
					  m_useVortexelCfd ? "Vortexel CFD" : "Analytic Ref",
					  m_radialProgress >= 0.5f ? "TACKING INWARD" : "DRIFTING OUTWARD", (double)m_radialProgress,
					  (double)m_airspeed, (double)m_altitude, (double)m_staticMargin );
		DrawTextLine( "Sail %3d%% (%s) | Keel %3d%% | Radius %.0f m | W/S Pitch A/D Bank E Sail Shift Keel Space Dump",
					  (int)( m_sailTension * 100.0f + 0.5f ),
					  m_sailState == kSailOptimal ? "OPTIMAL TACK"
												  : ( m_sailState == kSailStall ? "HEAD-ON STALL" : "DRIFT/SLACK" ),
					  (int)( m_keelDeploy * 100.0f + 0.5f ), (double)m_distToStorm );
	}

	void RenderStormWorld() const
	{
		// Inner core and outer glow rings at (0, 40, 0).
		b3WorldTransform coreXform = { { 0.0f, 40.0f, 0.0f }, b3Quat_identity };
		DrawCapsuleEx( coreXform, 165.0f, 4.5f, MakeVec4( 0.85f, 1.4f, 1.9f, 0.7f ), 0.0f, 0.2f,
					   TRANSPARENT_SHADOW_NONE );

		for ( int i = 0; i < 8; ++i )
		{
			float radius = 26.0f + (float)i * 10.0f;
			float y = -40.0f + (float)i * 28.0f;
			Vec4 ringColor =
				( i % 2 == 0 ) ? MakeVec4( 0.22f, 0.78f, 1.15f, 0.40f ) : MakeVec4( 0.52f, 0.56f, 1.10f, 0.38f );
			DrawWireCircle( { 0.0f, y, 0.0f }, b3Vec3_axisY, radius, 48, ringColor, 2.0f );
		}

		for ( const SkyIsland& island : m_islands )
		{
			b3Pos beaconPos = b3OffsetPos( island.position, { 0.0f, 4.0f, 0.0f } );
			DrawSphereEx( { beaconPos, b3Quat_identity }, 1.1f, MakeVec4( 2.2f, 1.6f, 0.25f, 1.0f ), 0.0f, 0.2f,
						  TRANSPARENT_SHADOW_NONE );

			if ( m_showWakes )
			{
				b3Pos start = island.position;
				b3Pos end = b3OffsetPos( start, b3MulSV( island.wakeLen, island.windDir ) );
				Vec4 wakeColor = MakeVec4( 0.22f, 0.75f, 0.98f, 0.35f );
				DrawArrowEx( start, end, wakeColor, 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM, 0.14f );
				DrawWireCircle( end, island.windDir, island.scale * 0.85f, 20, wakeColor, 1.5f );
			}
		}
	}

	void RenderVesselVisuals() const
	{
		b3WorldTransform xform = b3Body_GetTransform( m_vesselBodyId );
		b3Quat q = xform.q;

		Vec4 brass = HexToColor( 0xC89B4Bu );
		Vec4 steel = HexToColor( 0x64748Bu );
		Vec4 wingComp = HexToColor( 0x26354Du );
		Vec4 canopy = MakeVec4( 0.28f, 1.1f, 1.85f, 0.78f );
		Vec4 keelDark = HexToColor( 0x0F172Au );
		Vec4 keelGlow = MakeVec4( 0.25f, 1.65f, 1.95f, 1.0f );
		Vec4 ballast = HexToColor( 0x272C35u );
		Vec4 crate = HexToColor( 0x8C5A32u );

		// Bow sprit (-Z).
		b3Pos spritTip = b3TransformWorldPoint( xform, { 0.0f, 0.08f, -3.55f } );
		b3Pos spritRoot = b3TransformWorldPoint( xform, { 0.0f, 0.08f, -2.45f } );
		DrawRod( spritRoot, spritTip, 0.055f, brass );

		// Canopy dome.
		b3Pos canopyPos = b3TransformWorldPoint( xform, { 0.0f, 0.36f, 0.55f } );
		DrawSphereEx( { canopyPos, q }, 0.34f, canopy, 0.1f, 0.15f, TRANSPARENT_SHADOW_NONE );

		// Swept high-aspect wings + brass leading spars.
		for ( int s = -1; s <= 1; s += 2 )
		{
			float side = (float)s;
			b3Quat sweepRot = b3MulQuat(
				q, b3MulQuat( b3MakeQuatFromAxisAngle( b3Vec3_axisY, side * -0.18f ),
							  b3MakeQuatFromAxisAngle( b3Vec3_axisZ, side * 0.06f ) ) );
			b3Pos wingPos = b3TransformWorldPoint( xform, { side * 2.4f, 0.12f, 0.15f } );
			DrawCubeEx( { wingPos, sweepRot }, { 4.2f, 0.08f, 0.85f }, wingComp, 0.50f, 0.38f,
						TRANSPARENT_SHADOW_FULL );

			b3Pos sparPos = b3TransformWorldPoint( xform, { side * 2.4f, 0.13f, -0.22f } );
			DrawCubeEx( { sparPos, sweepRot }, { 4.2f, 0.09f, 0.12f }, brass, 0.85f, 0.30f, TRANSPARENT_SHADOW_FULL );
		}

		// Horizontal tailplane and vertical fin (z = +2.55).
		b3Pos hTailPos = b3TransformWorldPoint( xform, { 0.0f, 0.16f, 2.55f } );
		DrawCubeEx( { hTailPos, q }, { 2.3f, 0.06f, 0.55f }, wingComp, 0.50f, 0.38f, TRANSPARENT_SHADOW_FULL );

		b3Pos vTailPos = b3TransformWorldPoint( xform, { 0.0f, 0.52f, 2.55f } );
		DrawCubeEx( { vTailPos, q }, { 0.06f, 0.85f, 0.65f }, brass, 0.85f, 0.30f, TRANSPARENT_SHADOW_FULL );

		// Dynamic front ballast & rear cargo meshes scaled with weight sliders.
		if ( m_frontWeightKg > 5.0f )
		{
			float fScale = 0.2f + ( m_frontWeightKg / 500.0f ) * 1.1f;
			b3Pos fPos = b3TransformWorldPoint( xform, { 0.0f, 0.15f, -2.05f } );
			DrawCubeEx( { fPos, q }, { 0.58f * fScale, 0.32f * fScale, 0.85f * fScale }, ballast, 0.75f, 0.55f,
						TRANSPARENT_SHADOW_FULL );
		}
		if ( m_rearWeightKg > 5.0f )
		{
			float rScale = 0.2f + ( m_rearWeightKg / 500.0f ) * 1.1f;
			b3Pos rPos = b3TransformWorldPoint( xform, { 0.0f, 0.38f, 1.75f } );
			DrawCubeEx( { rPos, q }, { 0.65f * rScale, 0.38f * rScale, 0.85f * rScale }, crate, 0.0f, 0.65f,
						TRANSPARENT_SHADOW_FULL );
		}

		// Mast and animated wing-sail.
		float tackYaw = ClampFloat( m_lastTackAngleRad * 0.32f, -0.5f, 0.5f );
		b3Quat sailRot = b3MulQuat( q, b3MakeQuatFromAxisAngle( b3Vec3_axisY, tackYaw ) );
		b3WorldTransform sailBase = { b3TransformWorldPoint( xform, { 0.0f, 0.35f, -0.30f } ), sailRot };

		b3Vec3 mastPts[4] = {
			{ 0.0f, 0.0f, 0.0f },
			{ 0.0f, 1.4f, 0.1f },
			{ 0.0f, 2.8f, 0.3f },
			{ 0.0f, 4.2f, 0.6f },
		};
		for ( int i = 0; i < 3; ++i )
		{
			DrawRod( b3TransformWorldPoint( sailBase, mastPts[i] ), b3TransformWorldPoint( sailBase, mastPts[i + 1] ),
					 0.055f, steel );
		}

		bool isStall = m_sailState == kSailStall;
		bool isOptimal = m_sailState == kSailOptimal;
		float camber = isStall ? 0.08f : ( 0.10f + m_sailTension * 0.55f );
		float luffAmp = isStall ? ( 0.30f + 0.15f * m_sailTension ) : ( 1.0f - m_sailTension ) * 0.14f;
		float luffFreq = isStall ? 24.0f : 8.0f;

		Vec4 sailColor = isOptimal ? MakeVec4( 0.90f, 1.05f + 0.45f * m_sailTension, 1.25f + 0.55f * m_sailTension,
											   0.92f )
								   : ( isStall ? HexToColorAlpha( 0xFCA5A5u, 0.85f )
											   : HexToColorAlpha( 0xE2E8F0u, 0.85f ) );

		b3Vec3 grid[kSailRows + 1][kSailCols + 1];
		for ( int j = 0; j <= kSailRows; ++j )
		{
			float v = (float)j / (float)kSailRows;
			float mastZ = 0.6f * v * v;
			float chord = LerpFloat( 2.4f, 0.35f, powf( v, 0.85f ) );
			float y = 0.35f + v * 3.9f;
			for ( int i = 0; i <= kSailCols; ++i )
			{
				float u = (float)i / (float)kSailCols;
				float x = sinf( powf( u, 0.75f ) * B3_PI ) * sinf( v * B3_PI * 0.88f + 0.12f ) * camber;
				x += sinf( u * 10.0f - m_time * luffFreq + v * 4.0f ) * powf( u, 1.35f ) * luffAmp;
				grid[j][i] = { x, y, mastZ + u * chord };
			}
		}

		for ( int j = 0; j < kSailRows; ++j )
		{
			for ( int i = 0; i < kSailCols; ++i )
			{
				b3Vec3 center =
					b3MulSV( 0.25f, b3Add( b3Add( grid[j][i], grid[j][i + 1] ),
										   b3Add( grid[j + 1][i], grid[j + 1][i + 1] ) ) );
				b3Vec3 across = b3MulSV( 0.5f, b3Add( b3Sub( grid[j][i + 1], grid[j][i] ),
													  b3Sub( grid[j + 1][i + 1], grid[j + 1][i] ) ) );
				b3Vec3 down = b3MulSV( 0.5f, b3Add( b3Sub( grid[j + 1][i], grid[j][i] ),
													b3Sub( grid[j + 1][i + 1], grid[j][i + 1] ) ) );
				float acrossLen = b3Length( across );
				if ( acrossLen < 1.0e-4f )
				{
					continue;
				}
				b3Vec3 ex = b3MulSV( 1.0f / acrossLen, across );
				b3Vec3 normal = b3Cross( ex, down );
				float normalLen = b3Length( normal );
				if ( normalLen < 1.0e-5f )
				{
					continue;
				}
				b3Vec3 ey = b3MulSV( 1.0f / normalLen, normal );
				b3Vec3 ez = b3Cross( ex, ey );
				float downLen = fabsf( b3Dot( down, ez ) );
				b3Matrix3 basis = { ex, ey, ez };
				b3Quat panelRot = b3MulQuat( sailRot, b3MakeQuatFromMatrix( &basis ) );
				b3Pos panelPos = b3TransformWorldPoint( sailBase, center );
				DrawCubeEx( { panelPos, panelRot }, { 1.05f * acrossLen, 0.03f, 1.05f * downLen }, sailColor, 0.0f,
							0.55f, TRANSPARENT_SHADOW_FULL );
			}
		}

		// Telescoping shear-keel and vapor ribbon.
		float keelScaleY = LerpFloat( 0.12f, 1.0f, m_keelDeploy );
		float bladeHeight = 3.0f * keelScaleY;
		b3Pos keelCenter = b3TransformWorldPoint( xform, { 0.0f, -0.35f - 0.5f * bladeHeight, 0.20f } );
		DrawCubeEx( { keelCenter, q }, { 0.08f, bladeHeight, 0.75f }, keelDark, 0.82f, 0.25f, TRANSPARENT_SHADOW_FULL );

		float glowHeight = 2.5f * keelScaleY;
		b3Pos keelGlowPos = b3TransformWorldPoint( xform, { 0.0f, -0.35f - 1.6f * keelScaleY, 0.05f } );
		DrawCubeEx( { keelGlowPos, q }, { 0.11f, glowHeight, 0.10f }, keelGlow, 0.2f, 0.2f, TRANSPARENT_SHADOW_NONE );

		if ( m_keelDeploy > 0.15f )
		{
			b3Pos tipWorld = b3TransformWorldPoint( xform, { 0.0f, -0.35f - 3.0f * keelScaleY, 0.20f } );
			b3Vec3 vel = b3Body_GetLinearVelocity( m_vesselBodyId );
			b3Vec3 flow = b3Sub( m_lowerWind, vel );
			float flowLen = b3Length( flow );
			b3Vec3 flowDir = flowLen > 0.05f ? b3MulSV( 1.0f / flowLen, flow ) : b3RotateVector( q, { 0.0f, 0.0f, 1.0f } );
			b3Vec3 sideVec = b3Cross( b3Vec3_axisY, flowDir );
			float sideLen = b3Length( sideVec );
			b3Vec3 sideDir = sideLen > 1.0e-5f ? b3MulSV( 1.0f / sideLen, sideVec ) : b3Vec3_axisX;

			float alpha = 0.45f * m_keelDeploy;
			Vec4 ribbonColor = MakeVec4( 0.15f, 1.4f, 1.7f, alpha );
			b3Pos prevL = b3OffsetPos( tipWorld, b3MulSV( 0.28f, sideDir ) );
			b3Pos prevR = b3OffsetPos( tipWorld, b3MulSV( -0.28f, sideDir ) );
			for ( int i = 1; i <= kRibbonSegments; ++i )
			{
				float t = (float)i / (float)kRibbonSegments;
				float halfW = ( 1.0f - t ) * 0.28f;
				b3Pos center = b3OffsetPos( tipWorld, b3MulSV( t * 5.0f, flowDir ) );
				b3Pos curL = b3OffsetPos( center, b3MulSV( halfW, sideDir ) );
				b3Pos curR = b3OffsetPos( center, b3MulSV( -halfW, sideDir ) );
				DrawLineEx( prevL, curL, ribbonColor, 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
				DrawLineEx( prevR, curR, ribbonColor, 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
				if ( ( i % 3 ) == 0 )
				{
					DrawLineEx( curL, curR, ribbonColor, 1.5f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
				}
				prevL = curL;
				prevR = curR;
			}
		}

		// Local aerodynamic reference markers and force vectors.
		if ( m_showGizmos )
		{
			b3Pos comWorld = b3TransformWorldPoint( xform, { 0.0f, 0.15f, m_comZ } );
			DrawSphereEx( { comWorld, q }, 0.24f, MakeVec4( 2.2f, 0.85f, 0.05f, 0.95f ), 0.0f, 0.3f,
						  TRANSPARENT_SHADOW_NONE );

			b3Pos copWorld = b3TransformWorldPoint( xform, { 0.0f, 0.12f, 0.0f } );
			b3Vec3 shipUp = b3Normalize( b3RotateVector( q, b3Vec3_axisY ) );
			DrawWireCircle( copWorld, shipUp, 0.50f, 24, MakeVec4( 0.2f, 2.0f, 0.6f, 0.95f ), 2.5f );

			b3Pos npWorld = b3TransformWorldPoint( xform, { 0.0f, 0.15f, m_cfg.neutralPointZ } );
			DrawSphereEx( { npWorld, q }, 0.18f, MakeVec4( 1.9f, 0.45f, 2.1f, 0.95f ), 0.0f, 0.3f,
						  TRANSPARENT_SHADOW_NONE );

			auto drawForceArrow = []( b3Pos origin, b3Vec3 vec, float scale, Vec4 color ) {
				float len = b3MinFloat( 6.0f, b3Length( vec ) * scale );
				if ( len > 0.25f )
				{
					b3Vec3 dir = b3Normalize( vec );
					b3Pos tip = b3OffsetPos( origin, b3MulSV( len, dir ) );
					DrawArrowEx( origin, tip, color, 2.8f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM, 0.22f );
				}
			};

			drawForceArrow( b3OffsetPos( xform.p, { 0.0f, 4.8f, 0.0f } ), m_visWind, 0.12f,
							MakeVec4( 0.3f, 1.5f, 2.2f, 1.0f ) );
			drawForceArrow( b3OffsetPos( xform.p, { 0.0f, 2.0f, 0.0f } ), m_visSailLift, 0.00045f,
							MakeVec4( 0.3f, 2.0f, 0.9f, 1.0f ) );
			drawForceArrow( b3OffsetPos( xform.p, { 0.0f, -1.8f, 0.0f } ), m_visKeelGrip, 0.00045f,
							MakeVec4( 1.1f, 0.75f, 2.2f, 1.0f ) );
			drawForceArrow( b3OffsetPos( xform.p, { 0.0f, 0.4f, 0.0f } ), m_visWingLift, 0.00025f,
							MakeVec4( 2.2f, 1.7f, 0.25f, 1.0f ) );
		}
	}

	void RenderWindStreaksAndMotes() const
	{
		if ( m_showStreaks )
		{
			float uSpeed = b3Length( m_upperWind );
			b3Vec3 uDir = uSpeed > 0.05f ? b3MulSV( 1.0f / uSpeed, m_upperWind ) : b3Vec3_axisX;
			Vec4 upperColor = MakeVec4( 0.28f, 1.15f, 1.85f, 0.55f );
			for ( b3Pos pt : m_upperStreaks )
			{
				b3Pos tail = b3OffsetPos( pt, b3MulSV( -3.2f, uDir ) );
				DrawLineEx( pt, tail, upperColor, 1.6f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
			}

			float lSpeed = b3Length( m_lowerWind );
			b3Vec3 lDir = lSpeed > 0.05f ? b3MulSV( 1.0f / lSpeed, m_lowerWind ) : b3Vec3_axisX;
			Vec4 lowerColor = MakeVec4( 0.22f, 0.50f, 1.45f, 0.45f );
			for ( b3Pos pt : m_lowerStreaks )
			{
				b3Pos tail = b3OffsetPos( pt, b3MulSV( -1.5f, lDir ) );
				DrawLineEx( pt, tail, lowerColor, 1.4f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
			}
		}

		if ( m_showMotes && m_system != nullptr )
		{
			b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
			if ( physics != nullptr )
			{
				b3vPhysicsBufferView view = b3vPhysics_GetBufferView( physics );
				b3Pos anchor = b3vSystem_GetAnchor( m_system );
				for ( int32_t i = 0; i < view.particleCount; ++i )
				{
					b3Pos worldPos = b3vToWorld( anchor, view.particles[i].position );
					float speed = b3Length( view.particles[i].linearVelocity );
					Vec4 color = speed > 10.0f ? MakeVec4( 0.8f, 1.6f, 2.2f, 0.85f )
											   : MakeVec4( 0.4f, 0.8f, 1.4f, 0.65f );
					DrawPointEx( worldPos, color, 4.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
				}
			}
		}
	}

	void RenderVortexelLayers()
	{
		if ( m_system == nullptr )
		{
			return;
		}

		b3WorldTransform xform = b3Body_GetTransform( m_vesselBodyId );
		if ( m_drawFlags != 0u )
		{
			b3vDebugDraw draw = b3vDefaultDebugDraw();
			draw.drawSegmentFcn = AdapterSegment;
			draw.drawPointFcn = AdapterPoint;
			draw.drawArrowFcn = AdapterArrow;
			draw.drawBoxFcn = AdapterBox;
			draw.drawSphereFcn = AdapterSphere;
			draw.drawCapsuleFcn = AdapterCapsule;
			draw.cullCenter = xform.p;
			draw.cullRadius = m_drawRadius;
			draw.flags = m_drawFlags;
			draw.maxPrimitives = 30000;
			b3vSystem_Draw( m_system, &draw );
		}

		if ( m_showWindSlice || m_showPressureSlice || m_showMaskSlice )
		{
			b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
			if ( turbulence == nullptr )
			{
				return;
			}
			float spacing = m_sliceSpacing;
			int half = (int)( m_drawRadius / spacing );
			if ( half > 16 )
			{
				half = 16;
			}
			float ox = spacing * floorf( (float)xform.p.x / spacing ) + 0.5f * spacing;
			float oz = spacing * floorf( (float)xform.p.z / spacing ) + 0.5f * spacing;
			float ySlice = (float)xform.p.y + 1.5f;
			b3Pos anchor = b3vSystem_GetAnchor( m_system );

			m_sliceWorld.clear();
			m_sliceLocals.clear();
			for ( int i = -half; i <= half; ++i )
			{
				for ( int j = -half; j <= half; ++j )
				{
					if ( i * i + j * j > half * half )
					{
						continue;
					}
					b3Pos wp = { ox + spacing * (float)i, ySlice, oz + spacing * (float)j };
					m_sliceWorld.push_back( wp );
					m_sliceLocals.push_back( b3vToLocal( anchor, wp ) );
				}
			}

			int32_t count = (int32_t)m_sliceLocals.size();
			if ( count > 0 )
			{
				m_sliceWinds.resize( (size_t)count );
				b3vTurbulence_SampleWindBatch( turbulence, m_sliceLocals.data(), m_sliceWinds.data(), count );

				float maxPressure = 0.0f;
				float pressureScale = m_pressureScale > 1.0e-4f ? m_pressureScale : 1.0e-4f;
				for ( int32_t idx = 0; idx < count; ++idx )
				{
					b3Pos wp = m_sliceWorld[(size_t)idx];
					if ( m_showWindSlice )
					{
						b3Vec3 w = m_sliceWinds[(size_t)idx];
						float speed = b3Length( w );
						if ( speed > 0.25f )
						{
							float t = speed / ( m_sliceMaxSpeed > 1.0f ? m_sliceMaxSpeed : 1.0f );
							float len = spacing * 0.85f * ClampFloat( t, 0.2f, 1.0f );
							b3Pos tip = b3OffsetPos( wp, b3MulSV( len / speed, w ) );
							DrawArrowEx( wp, tip, SpeedColor( t ), 2.0f, OVERLAY_THICKNESS_PIXELS,
										 OVERLAY_OCCLUSION_DIM, 0.30f );
						}
					}
					if ( m_showPressureSlice )
					{
						float p = b3vTurbulence_SamplePressure( turbulence, m_sliceLocals[(size_t)idx] );
						float mag = fabsf( p );
						maxPressure = mag > maxPressure ? mag : maxPressure;
						float alpha = Clamp01( mag / pressureScale );
						if ( alpha > 0.05f )
						{
							Vec4 col = HexToColorAlpha( p > 0.0f ? 0xFF2020u : 0x20FF40u, 0.25f + 0.75f * alpha );
							DrawPointEx( wp, col, 6.0f * ( 0.4f + alpha ), OVERLAY_THICKNESS_PIXELS,
										 OVERLAY_OCCLUSION_DIM );
						}
					}
					if ( m_showMaskSlice )
					{
						float mask = Clamp01( b3vTurbulence_SampleInjectionWeight( turbulence, m_sliceLocals[(size_t)idx] ) );
						Vec4 col = LerpColor( MakeVec4( 0.15f, 0.05f, 0.45f, 0.85f ),
											  MakeVec4( 1.2f, 1.7f, 2.0f, 0.85f ), mask );
						DrawPointEx( b3OffsetPos( wp, { 0.0f, 0.1f, 0.0f } ), col, 4.5f, OVERLAY_THICKNESS_PIXELS,
									 OVERLAY_OCCLUSION_DIM );
					}
				}
				if ( m_showPressureSlice )
				{
					float decayed = 0.97f * m_pressureScale;
					m_pressureScale = maxPressure > decayed ? maxPressure : decayed;
				}
			}
		}
	}

	void Render() override
	{
		m_camera->SetDrawDistance( 650.0f );
		Sample::Render();
		RenderStormWorld();
		RenderVesselVisuals();
		RenderWindStreaksAndMotes();
		RenderVortexelLayers();
	}

	void Keyboard( int key, int action, int modifiers ) override
	{
		(void)modifiers;
		if ( action != ACTION_PRESS )
		{
			return;
		}
		if ( key == KEY_T )
		{
			m_chaseCamera = !m_chaseCamera;
		}
		else if ( key == KEY_L )
		{
			m_latched = !m_latched;
		}
		else if ( key == KEY_G )
		{
			m_showGizmos = !m_showGizmos;
		}
	}

	void MouseDown( b3Vec2 p, int button, int modifiers ) override
	{
		if ( m_chaseCamera && modifiers == 0 )
		{
			if ( button == MOUSE_LEFT )
			{
				m_mouseSail = true;
				return;
			}
			if ( button == MOUSE_RIGHT )
			{
				m_mouseKeel = true;
				return;
			}
		}
		Sample::MouseDown( p, button, modifiers );
	}

	void MouseUp( b3Vec2 p, int button ) override
	{
		if ( button == MOUSE_LEFT )
		{
			m_mouseSail = false;
		}
		if ( button == MOUSE_RIGHT )
		{
			m_mouseKeel = false;
		}
		Sample::MouseUp( p, button );
	}

	float InfoPanelWidthEm() const override
	{
		return 28.0f;
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	bool DrawControls() override
	{
		ImGui::PushID( "SkyVessel" );

		if ( m_radialProgress >= 0.5f )
		{
			ImGui::TextColored( ImVec4( 0.25f, 0.92f, 0.55f, 1.0f ), "TACKING INWARD (%+.1f m/s)",
								(double)m_radialProgress );
		}
		else
		{
			ImGui::TextColored( ImVec4( 0.96f, 0.35f, 0.35f, 1.0f ), "DRIFTING OUTWARD (%.1f m/s)",
								(double)m_radialProgress );
		}

		ImGui::Text( "Airspeed %.1f m/s | Alt %.1f m | Margin %+.2f m", (double)m_airspeed, (double)m_altitude,
					 (double)m_staticMargin );
		ImGui::Text( "Wing AoA %.1f deg | Heel %.1f deg | Radius %.0f m", (double)m_aoaDeg, (double)m_heelDeg,
					 (double)m_distToStorm );
		ImGui::ProgressBar( m_sailTension, ImVec2( -1.0f, 0.0f ), "Sail Tension" );
		ImGui::ProgressBar( m_keelDeploy, ImVec2( -1.0f, 0.0f ), "Shear-Keel Deploy" );

		if ( ImGui::BeginTable( "##sailActions", 2, ImGuiTableFlags_SizingStretchSame ) )
		{
			ImGui::TableNextColumn();
			ImGui::Checkbox( "Latch Sail/Keel (L)", &m_latched );
			ImGui::TableNextColumn();
			if ( ImGui::Button( "Dump (Space)", ImVec2( -FLT_MIN, 0.0f ) ) )
			{
				m_latched = false;
				m_latchSail = 0.0f;
				m_latchKeel = 0.0f;
				m_sailTension = 0.0f;
				m_keelDeploy = 0.0f;
			}
			ImGui::EndTable();
		}

		if ( m_latched )
		{
			ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
			ImGui::SliderFloat( "Latched Sail", &m_latchSail, 0.0f, 1.0f, "%.2f" );
			ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
			ImGui::SliderFloat( "Latched Keel", &m_latchKeel, 0.0f, 1.0f, "%.2f" );
		}

		if ( ImGui::Button( "Reset to Outer Orbit (R)", ImVec2( -FLT_MIN, 0.0f ) ) )
		{
			ResetVesselToOuterOrbit( m_latched );
		}

		ImGui::SeparatorText( "Ballast and Wind" );
		bool comChanged = false;
		ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
		comChanged = ImGui::SliderFloat( "Front Weight (-Z)", &m_frontWeightKg, 0.0f, 500.0f, "%.0f kg" ) || comChanged;
		ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
		comChanged = ImGui::SliderFloat( "Rear Weight (+Z)", &m_rearWeightKg, 0.0f, 500.0f, "%.0f kg" ) || comChanged;
		if ( comChanged )
		{
			ApplyWeightCustomization();
		}
		ImGui::Text( "CoM Z: %+.2f m (%s)", (double)m_comZ,
					 m_comZ < -0.05f ? "NOSE-HEAVY" : ( m_comZ > 0.05f ? "TAIL-HEAVY" : "BALANCED" ) );

		bool windChanged = false;
		ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
		windChanged =
			ImGui::SliderFloat( "Upper Outward", &m_cfg.outwardSpeed, 10.0f, 50.0f, "%.0f m/s" ) || windChanged;
		ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
		windChanged = ImGui::SliderFloat( "Upper Swirl", &m_cfg.swirlSpeed, 0.0f, 40.0f, "%.0f m/s" ) || windChanged;
		if ( windChanged )
		{
			SyncStormEmitter();
			m_sliceMaxSpeed = fmaxf( 12.0f, hypotf( m_cfg.outwardSpeed, m_cfg.swirlSpeed ) * 1.25f );
		}
		ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
		ImGui::SliderFloat( "Wing Lift Coeff", &m_cfg.wingLiftCoeff, 8.0f, 30.0f, "%.1f" );

		ImGui::SeparatorText( "Vortexel and Layers" );
		ImGui::Checkbox( "Use Vortexel CFD Wind", &m_useVortexelCfd );
		if ( ImGui::BeginTable( "##layers", 2, ImGuiTableFlags_SizingStretchSame ) )
		{
			ImGui::TableNextColumn();
			ImGui::Checkbox( "Camera Follow (T)", &m_chaseCamera );
			ImGui::TableNextColumn();
			ImGui::Checkbox( "3D Gizmos (G)", &m_showGizmos );
			ImGui::TableNextColumn();
			ImGui::Checkbox( "Island Wakes", &m_showWakes );
			ImGui::TableNextColumn();
			ImGui::Checkbox( "Shear Streaks", &m_showStreaks );
			ImGui::TableNextColumn();
			ImGui::Checkbox( "CFD Motes", &m_showMotes );
			ImGui::TableNextColumn();
			ImGui::Checkbox( "Wind Slice", &m_showWindSlice );
			ImGui::TableNextColumn();
			ImGui::Checkbox( "Pressure Slice", &m_showPressureSlice );
			ImGui::TableNextColumn();
			ImGui::Checkbox( "Injection Mask", &m_showMaskSlice );

			auto drawFlag = [this]( const char* label, uint32_t flag ) {
				ImGui::TableNextColumn();
				bool v = ( m_drawFlags & flag ) != 0u;
				if ( ImGui::Checkbox( label, &v ) )
				{
					m_drawFlags = v ? ( m_drawFlags | flag ) : ( m_drawFlags & ~flag );
				}
			};
			drawFlag( "SDF Blocks", B3V_DRAW_GEOMETRY_BLOCKS );
			drawFlag( "Emitters", B3V_DRAW_EMITTERS );
			ImGui::EndTable();
		}

		if ( m_system != nullptr )
		{
			b3vSystemStats stats = b3vSystem_GetStats( m_system );
			ImGui::Text( "CFD %.2f ms (Geom %.2f Turb %.2f) | Mem %.1f MiB", (double)stats.stepMilliseconds,
						 (double)stats.geometry.stepMilliseconds, (double)stats.turbulence.stepMilliseconds,
						 (double)stats.memory.totalBytes / 1048576.0 );
		}

		ImGui::PopID();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new VortexelSkyVessel( context );
	}

private:
	SkyVesselTaskPool m_pool;
	SkyVesselConfig m_cfg;
	b3vSystem* m_system;
	b3vWindEmitterId m_stormEmitterId;
	int32_t m_moteShape;
	b3BodyId m_vesselBodyId;
	std::vector<SkyIsland> m_islands;
	std::vector<b3Pos> m_upperStreaks;
	std::vector<b3Pos> m_lowerStreaks;
	std::vector<b3Pos> m_sliceWorld;
	std::vector<b3Vec3> m_sliceLocals;
	std::vector<b3Vec3> m_sliceWinds;

	float m_frontWeightKg;
	float m_rearWeightKg;
	float m_comZ;
	float m_staticMargin;

	bool m_chaseCamera;
	bool m_showGizmos;
	bool m_showWakes;
	bool m_showStreaks;
	bool m_showMotes;
	bool m_useVortexelCfd;
	bool m_showWindSlice;
	bool m_showPressureSlice;
	bool m_showMaskSlice;
	uint32_t m_drawFlags;
	float m_sliceSpacing;
	float m_sliceMaxSpeed;
	float m_pressureScale;
	float m_drawRadius;

	bool m_latched;
	float m_latchSail;
	float m_latchKeel;
	bool m_mouseSail;
	bool m_mouseKeel;

	float m_pitchInput;
	float m_rollInput;
	float m_sailTension;
	float m_keelDeploy;

	float m_airspeed;
	float m_radialProgress;
	float m_altitude;
	float m_aoaDeg;
	float m_heelDeg;
	float m_distToStorm;
	float m_lastTackAngleRad;
	SailState m_sailState;

	b3Vec3 m_visWind;
	b3Vec3 m_visSailLift;
	b3Vec3 m_visKeelGrip;
	b3Vec3 m_visWingLift;
	b3Vec3 m_upperWind;
	b3Vec3 m_lowerWind;
	b3Pos m_smoothCamPos;
	float m_time;
	uint32_t m_random;
};

static int sampleVortexelSkyVessel = RegisterSample( "Vortexel", "Sky Vessel", VortexelSkyVessel::Create );
