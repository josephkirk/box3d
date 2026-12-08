// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "storm_sailer_air.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <math.h>
#include <mutex>
#include <thread>
#include <vector>

#if defined( _MSC_VER ) && ( defined( _M_X64 ) || defined( _M_IX86 ) )
#include <immintrin.h>
#endif

namespace storm
{
namespace
{
void CpuPause()
{
#if defined( _MSC_VER ) && ( defined( _M_X64 ) || defined( _M_IX86 ) )
	_mm_pause();
#else
	std::this_thread::yield();
#endif
}
} // namespace

// A small worker pool for the Vortexel tasks (the same pool as the Sky Vessel sample).
class AirTaskPool
{
public:
	AirTaskPool()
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

	~AirTaskPool()
	{
		Shutdown();
	}

	AirTaskPool( const AirTaskPool& ) = delete;
	AirTaskPool& operator=( const AirTaskPool& ) = delete;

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
		static_cast<AirTaskPool*>( schedulerContext )->ParallelFor( task, itemCount, minRange, taskContext );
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

namespace
{
constexpr float kTowerVolumeRadius = 0.5f; // updraft radius as a share of the tower core
constexpr float kTowerUpdraft = 10.0f;	   // m/s up the core of a tornado at full speed
constexpr float kTowerInflow = 3.0f;	   // m/s in toward the core near the sea
constexpr float kJump = 300.0f;			   // a focus jump longer than this rebuilds the window
constexpr int kWarmupSteps = 45;
constexpr float kAirStep = 1.0f / 30.0f; // the local air steps at 30 Hz

b3Pos World( float x, float y, float h )
{
	return { x, h, -y };
}

void AddCone( b3BodyId body, const b3ShapeDef* def, float baseY, float height, float rBottom, float rTop, int slices,
			  float ox = 0.0f, float oz = 0.0f )
{
	b3HullData* hull = b3CreateCone( height, rBottom, rTop, slices );
	b3CreateTransformedHullShape( body, def, hull, { { ox, baseY, oz }, b3Quat_identity }, { 1.0f, 1.0f, 1.0f } );
	b3DestroyHull( hull );
}
} // namespace

float IslandRadius( int dockIndex )
{
	return 25.0f * ( 22.0f + (float)( dockIndex % 3 ) * 3.0f );
}

LocalAir::LocalAir() = default;

LocalAir::~LocalAir()
{
	Destroy();
}

// The islands, masts and locks at real scale. Their plan matches the view: an island of radius a in the view is an
// island of radius 25 a here, and its five hills sit where the view draws its pines.
void LocalAir::BuildScenery( b3WorldId worldId )
{
	b3ShapeDef rock = b3DefaultShapeDef();
	for ( int n = 0; n < kIsleCount + kMidCount; ++n )
	{
		const Dock& isle = m_storm->docks[n];
		float R = IslandRadius( n ), a = R / 25.0f;
		b3BodyDef def = b3DefaultBodyDef();
		def.name = "island";
		def.position = World( isle.x, isle.y, 0.0f );
		b3BodyId body = b3CreateBody( worldId, &def );
		m_bodies.push_back( body );

		// A plateau 8 m down in the Cloud Sea with a cliff 30 m tall, and a cone of rock that hangs below it. The
		// vessel flies 28 m over the plateau, so the keel clears it.
		b3HullData* plateau = b3CreateCylinder( 30.0f, R, -38.0f, 16 );
		b3CreateHullShape( body, &rock, plateau );
		b3DestroyHull( plateau );
		AddCone( body, &rock, -298.0f, 260.0f, 0.06f * R, 0.93f * R, 16 );

		// Hills: 10, 16 and 22 m over the plateau. Their tops reach the keel, not the hull.
		for ( int k = 0; k < 5; ++k )
		{
			float ta = (float)k * 1.3f + (float)n;
			float tr = 25.0f * a * ( 0.25f + 0.4f * (float)( ( k * 37 + n * 11 ) % 10 ) / 10.0f );
			float h = 10.0f + 6.0f * (float)( k % 3 );
			AddCone( body, &rock, -8.0f, h, 70.0f, 8.0f, 8, cosf( ta ) * tr, sinf( ta ) * tr );
		}
	}

	for ( const Tower& t : m_storm->towers )
	{
		float s = t.kind == kRing1 ? 1.5f : 1.0f;
		b3BodyDef def = b3DefaultBodyDef();
		def.name = "tower mast";
		def.position = World( t.x, t.y, 0.0f );
		b3BodyId body = b3CreateBody( worldId, &def );
		m_bodies.push_back( body );
		AddCone( body, &rock, -30.0f, 40.0f * s, 45.0f * s, 30.0f * s, 10 );
		AddCone( body, &rock, 10.0f * s, 70.0f * s, 20.0f * s, 8.0f * s, 8 );
	}

	for ( int k = 0; k < kLockCount; ++k )
	{
		const Dock& q = m_storm->docks[kLockBegin + k];
		b3BodyDef def = b3DefaultBodyDef();
		def.name = "lock";
		def.position = World( q.x, q.y, 0.0f );
		def.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisY, q.th );
		b3BodyId body = b3CreateBody( worldId, &def );
		m_bodies.push_back( body );
		b3BoxHull deck = b3MakeOffsetBoxHull( 0.5f * kLockLen + 175.0f, 3.0f, 60.0f, { -0.5f * kLockLen, 0.0f, 0.0f } );
		b3CreateHullShape( body, &rock, &deck.base );
		AddCone( body, &rock, 3.0f, 40.0f, 20.0f, 8.0f, 8 );
	}
}

// The storm field: the storm model sampled at the cell centres, one layer high, handed to Vortexel as its atmosphere.
void LocalAir::SampleField()
{
	auto start = std::chrono::steady_clock::now();
	int n = kFieldCells;
	m_field.resize( (size_t)n * n );
	float x0 = -0.5f * kFieldCell * (float)n;
	for ( int k = 0; k < n; ++k )
	{
		for ( int i = 0; i < n; ++i )
		{
			float x = x0 + ( (float)i + 0.5f ) * kFieldCell, z = x0 + ( (float)k + 0.5f ) * kFieldCell;
			WindSample o;
			m_storm->WindAt( x, -z, &o );
			m_field[(size_t)i + (size_t)n * k] = { o.ux, 0.0f, -o.uy };
		}
	}
	b3vAtmosphereGrid grid;
	grid.velocity = m_field.data();
	grid.countX = n;
	grid.countY = 1;
	grid.countZ = n;
	grid.origin = { x0 + 0.5f * kFieldCell, 0.0f, x0 + 0.5f * kFieldCell };
	grid.cellSize = kFieldCell;
	b3vTurbulence_SetAtmosphereGrid( b3vSystem_GetTurbulence( m_system ), &grid );
	float ms = 1.0e-3f *
			   (float)std::chrono::duration_cast<std::chrono::microseconds>( std::chrono::steady_clock::now() - start )
				   .count();
	fieldMs += ( ms - fieldMs ) * 0.2f;
}

void LocalAir::StepField( float dt )
{
	if ( m_system == nullptr )
	{
		return;
	}
	m_fieldAge += dt;
	if ( m_fieldAge >= 1.0f )
	{
		m_fieldAge = 0.0f;
		SampleField();
	}
}

bool LocalAir::Create( b3WorldId worldId, const Storm* storm )
{
	Destroy();
	m_storm = storm;
	BuildScenery( worldId );

	m_pool = std::make_unique<AirTaskPool>();

	b3vSystemDef def = b3vDefaultSystemDef();
	def.taskSystem = m_pool->MakeTaskSystem();
	def.worldId = worldId;
	def.anchor = b3Pos_zero;
	def.moduleFlags = b3v_moduleGeometry | b3v_moduleTurbulence;
	def.applyWindToBodies = false;
	def.colliderGatherRadius = kHalfWidth + 24.0f;
	def.fixedTimeStep = kAirStep;
	def.maxSubSteps = 2;

	def.geometry.voxelSize = 4.0f;
	def.geometry.voxelCountX = 126;
	def.geometry.voxelCountY = 49;
	def.geometry.voxelCountZ = 126;
	def.geometry.blockCapacity = ( 126 / 7 ) * ( 49 / 7 ) * ( 126 / 7 ); // every block of the window
	def.geometry.recenterBlocks = 2;

	def.turbulence.cellSize = kCell;
	def.turbulence.cellCountX = (int32_t)( 2.0f * kHalfWidth / kCell );
	def.turbulence.cellCountY = (int32_t)( 2.0f * kHalfHeight / kCell );
	def.turbulence.cellCountZ = (int32_t)( 2.0f * kHalfWidth / kCell );
	def.turbulence.recenterCells = 2;
	def.turbulence.injectionRate = 1.0f;
	def.turbulence.velocityDamping = 0.02f;
	def.turbulence.vorticityStrength = 0.35f;
	def.turbulence.fallbackAttenuation = 1.0f;
	def.turbulence.fallbackOcclusionStrength = 0.0f;
	def.turbulence.emitterCoupling = 4.0f;
	def.turbulence.emitterCellSize = 128.0f;

	b3vMemoryBudget budget = b3vComputeSystemMemory( &def );
	if ( budget.totalBytes > 0 && budget.totalBytes < def.limits.totalBytes )
	{
		m_system = b3vSystem_Create( &def );
	}
	if ( m_system == nullptr )
	{
		Destroy();
		return false;
	}

	// Wind volumes: the updraft and the inflow of each tornado tower.
	b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
	for ( const Tower& t : m_storm->towers )
	{
		b3vWindEmitterDef e = b3vDefaultWindEmitterDef();
		e.position = World( t.x, t.y, 60.0f );
		e.shape = b3v_windCylinder;
		e.radius = kTowerVolumeRadius * t.a;
		e.halfExtents = { e.radius, 140.0f, e.radius };
		e.axialSpeed = kTowerUpdraft;
		e.radialSpeed = -kTowerInflow;
		e.swirlSpeed = 0.0f; // the swirl is in the storm wind
		e.turbulence = 0.25f;
		e.turbulenceFrequency = 0.02f;
		e.falloff = b3v_falloffSmooth;
		e.innerFraction = 0.35f;
		e.intensity = fabsf( t.s );
		m_towerEmitters.push_back( b3vTurbulence_CreateEmitter( turbulence, &e ) );
	}
	b3vTurbulence_EnableSimulation( turbulence, false );
	simulating = false;

	SampleField();
	return true;
}

void LocalAir::Destroy()
{
	if ( m_system != nullptr )
	{
		b3vSystem_Destroy( m_system );
		m_system = nullptr;
	}
	m_pool.reset();
	m_towerEmitters.clear();
	for ( b3BodyId body : m_bodies )
	{
		if ( b3Body_IsValid( body ) )
		{
			b3DestroyBody( body );
		}
	}
	m_bodies.clear();
	m_hasFocus = false;
	m_needWarmup = false;
	simulating = false;
	m_field.clear();
	m_fieldAge = 0.0f;
}

void LocalAir::RequestWarmup()
{
	m_needWarmup = true;
}

void LocalAir::UpdateEmitters()
{
	b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
	for ( size_t i = 0; i < m_towerEmitters.size(); ++i )
	{
		b3vTurbulence_SetEmitterIntensity( turbulence, m_towerEmitters[i], fabsf( m_storm->towers[i].s ) );
	}
}

void LocalAir::Step( float x, float y, float alt, float dt )
{
	if ( m_system == nullptr )
	{
		return;
	}
	auto start = std::chrono::steady_clock::now();
	b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );

	UpdateEmitters();

	// The grid runs only where it has something to flow round.
	float near = 1.0e9f;
	for ( int n = 0; n < kIsleCount + kMidCount; ++n )
	{
		const Dock& d = m_storm->docks[n];
		near = fminf( near, hypotf( x - d.x, y - d.y ) - IslandRadius( n ) );
	}
	for ( int k = 0; k < kLockCount; ++k )
	{
		const Dock& d = m_storm->docks[kLockBegin + k];
		near = fminf( near, hypotf( x - d.x, y - d.y ) - kLockLen );
	}
	for ( const Tower& t : m_storm->towers )
	{
		near = fminf( near, hypotf( x - t.x, y - t.y ) - kTowerVolumeRadius * t.a );
	}
	nearSolid = near;
	bool want = near < kHalfWidth + 120.0f;
	if ( want != simulating )
	{
		b3vTurbulence_EnableSimulation( turbulence, want );
		simulating = want;
	}

	b3Pos focus = World( x, y, alt );
	bool jump = m_hasFocus == false || hypotf( x - focusX, y - focusY ) > kJump;
	focusX = x;
	focusY = y;
	focusH = alt;
	m_hasFocus = true;
	if ( jump )
	{
		// The warm-up waits for the first step in which the grid runs.
		m_needWarmup = true;
	}
	if ( m_needWarmup && simulating )
	{
		// A new place: build the distance field of the window and let the air settle round it.
		m_needWarmup = false;
		for ( int i = 0; i < kWarmupSteps; ++i )
		{
			b3vSystem_Step( m_system, focus, kAirStep );
		}
		++warmups;
	}
	b3vSystem_Step( m_system, focus, dt );
	b3vSystemStats stats = b3vSystem_GetStats( m_system );
	geometryMs += ( stats.geometry.stepMilliseconds - geometryMs ) * 0.05f;
	turbulenceMs += ( stats.turbulence.stepMilliseconds - turbulenceMs ) * 0.05f;
	solidCells = stats.turbulence.solidCells;

	float ms = 1.0e-3f *
			   (float)std::chrono::duration_cast<std::chrono::microseconds>( std::chrono::steady_clock::now() - start )
				   .count();
	stepMs += ( ms - stepMs ) * 0.05f;
}

void LocalAir::Wind( float x, float y, float h, float* wx, float* wy, float* wz ) const
{
	if ( m_system == nullptr )
	{
		*wx = *wy = *wz = 0.0f;
		return;
	}
	b3Vec3 w = b3vSystem_SampleWind( m_system, World( x, y, h ) );
	*wx = w.x;
	*wy = -w.z;
	*wz = w.y;
}

void LocalAir::Deviation( float x, float y, float h, float* dx, float* dy, float* dz ) const
{
	if ( m_system == nullptr || m_hasFocus == false )
	{
		*dx = *dy = *dz = 0.0f;
		return;
	}
	b3Pos p = World( x, y, h );
	b3Vec3 w = b3vSystem_SampleWind( m_system, p );
	// Less the storm field, which the vessel takes from the storm model itself.
	b3Vec3 base = b3vTurbulence_SampleAtmosphere( b3vSystem_GetTurbulence( m_system ), b3vPosToVec3( p ) );
	*dx = w.x - base.x;
	*dy = -( w.z - base.z );
	*dz = w.y - base.y;
}

float LocalAir::Distance( float x, float y, float h ) const
{
	if ( m_system == nullptr || m_hasFocus == false )
	{
		return 1.0e9f;
	}
	return b3vSystem_SampleDistance( m_system, World( x, y, h ) );
}
} // namespace storm
