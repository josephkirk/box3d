// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel.h"
#include "gfx/draw.h"
#include "gfx/keycodes.h"
#include "implot.h"
#include "sample.h"

#include "box3d/box3d.h"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <float.h>
#include <imgui.h>
#include <math.h>
#include <mutex>
#include <stdint.h>
#include <stdio.h>
#include <thread>
#include <vector>

#if defined( _MSC_VER ) && ( defined( _M_X64 ) || defined( _M_IX86 ) )
#include <immintrin.h>
#endif

constexpr uint64_t kThinCategory = 0x0004u;
constexpr uint64_t kDefaultCategory = 0x0001u;

constexpr uint32_t kTagNone = 0u;
constexpr uint32_t kTagLeaf = 1u;
constexpr uint32_t kTagEmber = 2u;
constexpr uint32_t kTagRain = 3u;
constexpr uint32_t kTagDebris = 4u;
constexpr uint32_t kTagPebble = 5u;
constexpr uint32_t kTagRock = 6u;
constexpr uint32_t kTagMote = 7u;

constexpr int kMaxParticleDraws = 12000;
constexpr int kMaxThermalDraws = 14000;
constexpr int kMaxSliceHalfCount = 30;
constexpr int kMaxShapeExtents = 64;

enum VortexelBodyKind
{
	kBodyCrate = 0,
	kBodyPlank = 1,
	kBodySphere = 2,
	kBodyBarrel = 3,
	kBodySmallCrate = 4,
	kBodyKindCount = 5,
};

struct VortexelDrawContext
{
	bool slice = false;
	float sliceY = 0.0f;
	float sliceHalfThickness = 0.5f;
};

struct VortexelShapes
{
	int32_t leaf = -1;
	int32_t ember = -1;
	int32_t rain = -1;
	int32_t mote = -1;
	int32_t pebble = -1;
	int32_t rock = -1;
	int32_t chip = -1;
	int32_t debris[4] = { -1, -1, -1, -1 };
};

static Vec4 HexToColor( uint32_t color )
{
	float k = 1.0f / 255.0f;
	float r = SrgbToLinear( (float)( ( color >> 16 ) & 0xFFu ) * k );
	float g = SrgbToLinear( (float)( ( color >> 8 ) & 0xFFu ) * k );
	float b = SrgbToLinear( (float)( color & 0xFFu ) * k );
	return MakeVec4( r, g, b, 1.0f );
}

static Vec4 HexToColorAlpha( uint32_t color, float alpha )
{
	Vec4 c = HexToColor( color );
	c.w = alpha;
	return c;
}

static float Clamp01( float x )
{
	return x < 0.0f ? 0.0f : ( x > 1.0f ? 1.0f : x );
}

static Vec4 ScaleColor( Vec4 c, float s )
{
	return MakeVec4( c.x * s, c.y * s, c.z * s, c.w );
}

static Vec4 LerpColor( Vec4 a, Vec4 b, float t )
{
	return MakeVec4( a.x + t * ( b.x - a.x ), a.y + t * ( b.y - a.y ), a.z + t * ( b.z - a.z ),
					 a.w + t * ( b.w - a.w ) );
}

static Vec4 SpeedColor( float t )
{
	t = Clamp01( t );
	Vec4 cyan = MakeVec4( 0.05f, 0.85f, 1.6f, 1.0f );
	Vec4 yellow = MakeVec4( 1.9f, 1.6f, 0.1f, 1.0f );
	Vec4 red = MakeVec4( 2.4f, 0.18f, 0.08f, 1.0f );
	return t < 0.5f ? LerpColor( cyan, yellow, 2.0f * t ) : LerpColor( yellow, red, 2.0f * t - 1.0f );
}

static uint32_t HashIndex( uint32_t x )
{
	x ^= x >> 16;
	x *= 0x7FEB352Du;
	x ^= x >> 15;
	x *= 0x846CA68Bu;
	x ^= x >> 16;
	return x;
}

static float Hash01( uint32_t x )
{
	return (float)( HashIndex( x ) & 0xFFFFFFu ) / (float)0xFFFFFF;
}

static bool InSlice( const VortexelDrawContext* context, b3Pos p )
{
	if ( context == nullptr || context->slice == false )
	{
		return true;
	}
	float y = (float)p.y;
	return fabsf( y - context->sliceY ) <= context->sliceHalfThickness;
}

static void AdapterSegment( b3Pos p1, b3Pos p2, uint32_t color, void* context )
{
	if ( InSlice( static_cast<const VortexelDrawContext*>( context ), p1 ) )
	{
		DrawLineEx( p1, p2, HexToColor( color ), 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
	}
}

static void AdapterPoint( b3Pos p, float size, uint32_t color, void* context )
{
	if ( InSlice( static_cast<const VortexelDrawContext*>( context ), p ) )
	{
		DrawPointEx( p, HexToColor( color ), size + 1.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
	}
}

static void AdapterArrow( b3Pos from, b3Pos to, uint32_t color, void* context )
{
	if ( InSlice( static_cast<const VortexelDrawContext*>( context ), from ) )
	{
		DrawArrowEx( from, to, HexToColor( color ), 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM,
					 DEFAULT_ARROW_HEAD_FRAC );
	}
}

static void AdapterBox( b3Pos center, b3Quat rotation, b3Vec3 halfExtents, uint32_t color, void* context )
{
	if ( InSlice( static_cast<const VortexelDrawContext*>( context ), center ) == false )
	{
		return;
	}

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

static void AdapterSphere( b3Pos center, float radius, uint32_t color, void* context )
{
	if ( InSlice( static_cast<const VortexelDrawContext*>( context ), center ) == false )
	{
		return;
	}

	b3WorldTransform transform = { center, b3Quat_identity };
	b3Sphere sphere = { b3Vec3_zero, radius };
	DrawWireSphere( transform, &sphere, 12, HexToColor( color ) );
}

static void AdapterCapsule( b3Pos p1, b3Pos p2, float radius, uint32_t color, void* context )
{
	if ( InSlice( static_cast<const VortexelDrawContext*>( context ), p1 ) == false )
	{
		return;
	}

	b3WorldTransform transform = { p1, b3Quat_identity };
	b3Capsule capsule = { b3Vec3_zero, b3SubPos( p2, p1 ), radius };
	DrawWireCapsule( transform, &capsule, 12, HexToColor( color ) );
}

static b3vDebugDraw MakeDebugDraw( VortexelDrawContext* context, b3Pos cullCenter, float cullRadius, uint32_t flags )
{
	b3vDebugDraw draw = b3vDefaultDebugDraw();
	draw.drawSegmentFcn = AdapterSegment;
	draw.drawPointFcn = AdapterPoint;
	draw.drawArrowFcn = AdapterArrow;
	draw.drawBoxFcn = AdapterBox;
	draw.drawSphereFcn = AdapterSphere;
	draw.drawCapsuleFcn = AdapterCapsule;
	draw.context = context;
	draw.cullCenter = cullCenter;
	draw.cullRadius = cullRadius;
	draw.flags = flags;
	return draw;
}

static void DrawFlame( b3Pos base, b3Vec3 tilt, float height, float width )
{
	b3Vec3 axis = b3Normalize( b3Add( b3Vec3_axisY, tilt ) );
	b3Pos p1 = b3OffsetPos( base, b3MulSV( 0.42f * height, axis ) );
	b3Pos p2 = b3OffsetPos( base, b3MulSV( 0.78f * height, axis ) );
	b3Pos tip = b3OffsetPos( base, b3MulSV( height, axis ) );
	DrawLineEx( base, p1, MakeVec4( 3.4f, 0.8f, 0.06f, 1.0f ), width, OVERLAY_THICKNESS_WORLD, OVERLAY_OCCLUSION_HIDE );
	DrawLineEx( p1, p2, MakeVec4( 4.4f, 2.1f, 0.25f, 1.0f ), 0.7f * width, OVERLAY_THICKNESS_WORLD,
				OVERLAY_OCCLUSION_HIDE );
	DrawArrowEx( p2, tip, MakeVec4( 5.5f, 4.4f, 1.9f, 1.0f ), 0.4f * width, OVERLAY_THICKNESS_WORLD,
				 OVERLAY_OCCLUSION_HIDE, 0.35f );
	DrawPointEx( tip, MakeVec4( 7.0f, 6.0f, 3.2f, 1.0f ), 0.55f * width, OVERLAY_THICKNESS_WORLD,
				 OVERLAY_OCCLUSION_HIDE );
}

static uint32_t NextRandom( uint32_t* state )
{
	uint32_t x = *state;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*state = x;
	return x;
}

static float RandomRange( uint32_t* state, float lower, float upper )
{
	float t = (float)( NextRandom( state ) & 0xFFFFFFu ) / (float)0xFFFFFF;
	return lower + t * ( upper - lower );
}

static b3Quat RandomRotation( uint32_t* state )
{
	b3Vec3 axis = { RandomRange( state, -1.0f, 1.0f ), RandomRange( state, -1.0f, 1.0f ),
					RandomRange( state, -1.0f, 1.0f ) };
	if ( b3LengthSquared( axis ) < 1.0e-4f )
	{
		axis = b3Vec3_axisY;
	}
	return b3MakeQuatFromAxisAngle( b3Normalize( axis ), RandomRange( state, 0.0f, 2.0f * B3_PI ) );
}

static b3Quat RandomYaw( uint32_t* state )
{
	return b3MakeQuatFromAxisAngle( b3Vec3_axisY, RandomRange( state, 0.0f, 2.0f * B3_PI ) );
}

static b3BodyId CreateStaticBody( b3WorldId worldId, b3Pos position )
{
	b3BodyDef bodyDef = b3DefaultBodyDef();
	bodyDef.position = position;
	return b3CreateBody( worldId, &bodyDef );
}

static void AddBox( b3BodyId bodyId, b3Vec3 halfExtents, b3Vec3 offset, const b3ShapeDef* shapeDef )
{
	b3BoxHull hull = b3MakeOffsetBoxHull( halfExtents.x, halfExtents.y, halfExtents.z, offset );
	b3CreateHullShape( bodyId, shapeDef, &hull.base );
}

static void AddRotatedBox( b3BodyId bodyId, b3Vec3 halfExtents, b3Vec3 offset, float yaw, const b3ShapeDef* shapeDef )
{
	b3Transform transform = { offset, b3MakeQuatFromAxisAngle( b3Vec3_axisY, yaw ) };
	b3BoxHull hull = b3MakeTransformedBoxHull( halfExtents.x, halfExtents.y, halfExtents.z, transform );
	b3CreateHullShape( bodyId, shapeDef, &hull.base );
}

static b3AABB LocalCube( b3Vec3 center, float halfExtent )
{
	b3Vec3 extent = { halfExtent, halfExtent, halfExtent };
	b3AABB box;
	box.lowerBound = b3Sub( center, extent );
	box.upperBound = b3Add( center, extent );
	return box;
}

static const char* ThermalStateName( uint8_t state )
{
	switch ( (b3vThermalState)state )
	{
		case b3v_thermalIdle:
			return "grass idle";
		case b3v_thermalHeating:
			return "grass heating";
		case b3v_thermalBurning:
			return "grass BURNING";
		case b3v_thermalBurnedOut:
			return "grass burned out";
		default:
			return "grass";
	}
}

static void CpuPause()
{
#if defined( _MSC_VER ) && ( defined( _M_X64 ) || defined( _M_IX86 ) )
	_mm_pause();
#else
	std::this_thread::yield();
#endif
}

class VortexelTaskPool
{
public:
	VortexelTaskPool()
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

	~VortexelTaskPool()
	{
		Shutdown();
	}

	VortexelTaskPool( const VortexelTaskPool& ) = delete;
	VortexelTaskPool& operator=( const VortexelTaskPool& ) = delete;

	int WorkerCount() const
	{
		return m_workerCount;
	}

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
		static_cast<VortexelTaskPool*>( schedulerContext )->ParallelFor( task, itemCount, minRange, taskContext );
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

constexpr int kClothCols = 10;
constexpr int kClothRows = 7;
constexpr int kClothCount = kClothCols * kClothRows;
constexpr int kClothIterations = 4;
constexpr int kClothMaxColliders = 24;
constexpr float kClothThickness = 0.07f;

enum SampleClothPin
{
	kClothPinHoist = 0,
	kClothPinTop = 1,
};

struct SampleClothDef
{
	b3Vec3 top = { 0.0f, 3.0f, 0.0f };
	b3Vec3 fly = { 1.0f, 0.0f, 0.0f };
	float width = 3.0f;
	float height = 2.0f;
	float taper = 0.0f;
	float supportY = 0.0f;
	int pin = kClothPinHoist;
	uint32_t primary = 0xB0102Au;
	uint32_t secondary = 0xF2B21Bu;
	uint32_t trim = 0x1C2A6Bu;
};

struct SampleClothLink
{
	int a;
	int b;
	float rest;
};

static void DrawRod( b3Pos a, b3Pos b, float radius, Vec4 color )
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

class SampleCloth
{
public:
	void Init( const SampleClothDef& def )
	{
		m_def = def;
		b3Vec3 fly = { def.fly.x, 0.0f, def.fly.z };
		m_fly = b3LengthSquared( fly ) > 1.0e-6f ? b3Normalize( fly ) : b3Vec3_axisX;
		float dx = def.width / (float)( kClothCols - 1 );
		for ( int j = 0; j < kClothRows; ++j )
		{
			for ( int i = 0; i < kClothCols; ++i )
			{
				float u = (float)i / (float)( kClothCols - 1 );
				float columnHeight = def.height * ( 1.0f - def.taper * u );
				float columnTop = def.top.y - 0.5f * ( def.height - columnHeight );
				b3Vec3 p = b3MulAdd( def.top, dx * (float)i, m_fly );
				p.y = columnTop - columnHeight * (float)j / (float)( kClothRows - 1 );
				int k = j * kClothCols + i;
				m_rest[k] = p;
				bool pinned = def.pin == kClothPinHoist ? i == 0 : j == 0;
				m_invMass[k] = pinned ? 0.0f : 1.0f;
			}
		}

		m_links.clear();
		for ( int j = 0; j < kClothRows; ++j )
		{
			for ( int i = 0; i < kClothCols; ++i )
			{
				int k = j * kClothCols + i;
				if ( i + 1 < kClothCols )
				{
					AddLink( k, k + 1 );
				}
				if ( j + 1 < kClothRows )
				{
					AddLink( k, k + kClothCols );
				}
				if ( i + 1 < kClothCols && j + 1 < kClothRows )
				{
					AddLink( k, k + kClothCols + 1 );
					AddLink( k + 1, k + kClothCols );
				}
			}
		}
		Reset();
	}

	static bool IsFiniteVec3( b3Vec3 v )
	{
		return isfinite( v.x ) && isfinite( v.y ) && isfinite( v.z );
	}

	void Reset()
	{
		for ( int k = 0; k < kClothCount; ++k )
		{
			m_position[k] = m_rest[k];
			m_previous[k] = m_rest[k];
			m_wind[k] = b3Vec3_zero;
		}
		m_time = 0.0f;
		m_colliderCount = 0;
		m_colliders = nullptr;
	}

	void Step( float timeStep, const b3vTurbulence* turbulence, const b3vGeometry* geometry )
	{
		if ( !isfinite( timeStep ) || timeStep <= 0.0f )
		{
			return;
		}

		if ( turbulence != nullptr )
		{
			b3vTurbulence_SampleWindBatch( turbulence, m_position, m_wind, kClothCount );
			for ( int k = 0; k < kClothCount; ++k )
			{
				if ( !IsFiniteVec3( m_wind[k] ) )
				{
					m_wind[k] = b3Vec3_zero;
				}
			}
		}
		else
		{
			for ( int k = 0; k < kClothCount; ++k )
			{
				m_wind[k] = b3Vec3_zero;
			}
		}

		GatherColliders( geometry );

		float clampedStep = timeStep < ( 1.0f / 15.0f ) ? timeStep : ( 1.0f / 15.0f );
		int substeps = (int)ceilf( clampedStep * 120.0f );
		substeps = substeps < 1 ? 1 : ( substeps > 8 ? 8 : substeps );
		float h = clampedStep / (float)substeps;
		for ( int s = 0; s < substeps; ++s )
		{
			Integrate( h );
			for ( int iteration = 0; iteration < kClothIterations; ++iteration )
			{
				SolveLinks();
			}
			Collide( geometry );
			m_time += h;
		}

		for ( int k = 0; k < kClothCount; ++k )
		{
			if ( !IsFiniteVec3( m_position[k] ) || !IsFiniteVec3( m_previous[k] ) )
			{
				Reset();
				break;
			}
		}
	}

	void Render( b3Pos anchor ) const
	{
		Vec4 primary = HexToColor( m_def.primary );
		Vec4 secondary = HexToColor( m_def.secondary );
		Vec4 trim = HexToColor( m_def.trim );
		Vec4 wood = HexToColor( 0x5A4632u );
		Vec4 brass = HexToColor( 0xD8B24Au );

		if ( m_def.pin == kClothPinHoist )
		{
			b3Vec3 hoist = m_rest[0];
			b3Pos top = b3vToWorld( anchor, { hoist.x, hoist.y + 0.3f, hoist.z } );
			b3Pos base = b3vToWorld( anchor, { hoist.x, m_def.supportY, hoist.z } );
			DrawRod( base, top, 0.06f, wood );
			DrawSphereEx( { top, b3Quat_identity }, 0.1f, brass, 0.9f, 0.3f, TRANSPARENT_SHADOW_FULL );
		}
		else
		{
			b3Vec3 left = b3MulSub( m_rest[0], 0.2f, m_fly );
			b3Vec3 right = b3MulAdd( m_rest[kClothCols - 1], 0.2f, m_fly );
			left.y += 0.04f;
			right.y += 0.04f;
			DrawRod( b3vToWorld( anchor, left ), b3vToWorld( anchor, right ), 0.045f, wood );
			b3Vec3 ends[2] = { left, right };
			for ( b3Vec3 end : ends )
			{
				b3Pos support = b3vToWorld( anchor, { end.x, m_def.supportY, end.z } );
				if ( m_def.supportY < end.y )
				{
					b3Pos cap = b3vToWorld( anchor, { end.x, end.y + 0.25f, end.z } );
					DrawRod( support, cap, 0.08f, wood );
					DrawSphereEx( { cap, b3Quat_identity }, 0.11f, brass, 0.9f, 0.3f, TRANSPARENT_SHADOW_FULL );
				}
				else
				{
					DrawLineEx( b3vToWorld( anchor, end ), support, wood, 0.02f, OVERLAY_THICKNESS_WORLD,
								OVERLAY_OCCLUSION_HIDE );
				}
			}
		}

		for ( int j = 0; j < kClothRows - 1; ++j )
		{
			for ( int i = 0; i < kClothCols - 1; ++i )
			{
				int k00 = j * kClothCols + i;
				int k10 = k00 + 1;
				int k01 = k00 + kClothCols;
				int k11 = k01 + 1;
				b3Vec3 across = b3MulSV( 0.5f, b3Add( b3Sub( m_position[k10], m_position[k00] ),
													  b3Sub( m_position[k11], m_position[k01] ) ) );
				b3Vec3 down = b3MulSV( 0.5f, b3Add( b3Sub( m_position[k01], m_position[k00] ),
													b3Sub( m_position[k11], m_position[k10] ) ) );
				float acrossLength = b3Length( across );
				if ( acrossLength < 1.0e-4f )
				{
					continue;
				}

				b3Vec3 ex = b3MulSV( 1.0f / acrossLength, across );
				b3Vec3 normal = b3Cross( ex, down );
				float normalLength = b3Length( normal );
				if ( normalLength < 1.0e-5f )
				{
					continue;
				}

				b3Vec3 ey = b3MulSV( 1.0f / normalLength, normal );
				b3Vec3 ez = b3Cross( ex, ey );
				float downLength = fabsf( b3Dot( down, ez ) );
				b3Matrix3 basis = { ex, ey, ez };
				b3Quat rotation = b3MakeQuatFromMatrix( &basis );
				b3Vec3 center = b3MulSV( 0.25f, b3Add( b3Add( m_position[k00], m_position[k10] ),
													   b3Add( m_position[k01], m_position[k11] ) ) );

				int band = ( j * 3 ) / ( kClothRows - 1 );
				Vec4 color = band == 1 ? secondary : primary;
				bool heading = m_def.pin == kClothPinHoist ? i == 0 : j == 0;
				if ( heading )
				{
					color = trim;
				}

				b3WorldTransform transform = { b3vToWorld( anchor, center ), rotation };
				b3Vec3 scale = { 1.06f * acrossLength, 0.035f, 1.06f * downLength };
				DrawCubeEx( transform, scale, color, 0.0f, 0.85f, TRANSPARENT_SHADOW_FULL );
			}
		}

		for ( int i = 0; i + 1 < kClothCols; ++i )
		{
			int top = i;
			int bottom = ( kClothRows - 1 ) * kClothCols + i;
			DrawEdge( anchor, top, top + 1, trim );
			DrawEdge( anchor, bottom, bottom + 1, trim );
		}
		for ( int j = 0; j + 1 < kClothRows; ++j )
		{
			int hoist = j * kClothCols;
			int fly = hoist + kClothCols - 1;
			DrawEdge( anchor, hoist, hoist + kClothCols, trim );
			DrawEdge( anchor, fly, fly + kClothCols, trim );
		}
	}

private:
	void AddLink( int a, int b )
	{
		SampleClothLink link = { a, b, b3Length( b3Sub( m_rest[b], m_rest[a] ) ) };
		m_links.push_back( link );
	}

	void DrawEdge( b3Pos anchor, int a, int b, Vec4 color ) const
	{
		DrawLineEx( b3vToWorld( anchor, m_position[a] ), b3vToWorld( anchor, m_position[b] ), color, 0.03f,
					OVERLAY_THICKNESS_WORLD, OVERLAY_OCCLUSION_HIDE );
	}

	void GatherColliders( const b3vGeometry* geometry )
	{
		m_colliderCount = 0;
		m_colliders = nullptr;
		if ( geometry == nullptr )
		{
			return;
		}

		int32_t total = 0;
		const b3vDynamicCollider* colliders = b3vGeometry_GetColliders( geometry, &total );
		if ( colliders == nullptr || total <= 0 )
		{
			return;
		}

		b3Vec3 lower = m_position[0];
		b3Vec3 upper = m_position[0];
		for ( int k = 1; k < kClothCount; ++k )
		{
			lower = b3Min( lower, m_position[k] );
			upper = b3Max( upper, m_position[k] );
		}
		b3Vec3 margin = { 0.5f, 0.5f, 0.5f };
		b3AABB bounds = { b3Sub( lower, margin ), b3Add( upper, margin ) };

		int32_t found = b3vGeometry_QueryCollidersInAABB( geometry, bounds, m_colliderIndices, kClothMaxColliders );
		found = found < kClothMaxColliders ? found : kClothMaxColliders;
		int count = 0;
		for ( int32_t n = 0; n < found; ++n )
		{
			int32_t index = m_colliderIndices[n];
			if ( index >= 0 && index < total )
			{
				m_colliderIndices[count] = index;
				count += 1;
			}
		}
		m_colliderCount = count;
		m_colliders = colliders;
	}

	void ApplyTriangle( int a, int b, int c, int column, int row, float invH, b3Vec3* accel, float* weight ) const
	{
		b3Vec3 pa = m_position[a];
		b3Vec3 pb = m_position[b];
		b3Vec3 pc = m_position[c];
		b3Vec3 cross = b3Cross( b3Sub( pb, pa ), b3Sub( pc, pa ) );
		float twiceArea = b3Length( cross );
		if ( twiceArea < 1.0e-6f )
		{
			return;
		}

		b3Vec3 normal = b3MulSV( 1.0f / twiceArea, cross );
		b3Vec3 travel = b3Add( b3Add( b3Sub( pa, m_previous[a] ), b3Sub( pb, m_previous[b] ) ), b3Sub( pc, m_previous[c] ) );
		b3Vec3 velocity = b3MulSV( invH / 3.0f, travel );
		b3Vec3 wind = b3MulSV( 1.0f / 3.0f, b3Add( b3Add( m_wind[a], m_wind[b] ), m_wind[c] ) );
		b3Vec3 relative = b3Sub( wind, velocity );
		float normalSpeed = b3Dot( relative, normal );
		float gain = 4.0f + 0.5f * fabsf( normalSpeed );
		float maxGain = 0.9f * invH;
		gain = gain < maxGain ? gain : maxGain;

		b3Vec3 tangent = b3MulSub( relative, normalSpeed, normal );
		float tangentSpeed = b3Length( tangent );
		bool hoist = m_def.pin == kClothPinHoist;
		float along = hoist ? (float)column : (float)row;
		float across = hoist ? (float)row : (float)column;
		float span = hoist ? (float)( kClothCols - 1 ) : (float)( kClothRows - 1 );
		float u = ( along + 0.5f ) / span;
		float wave = sinf( 2.6f * along + 1.3f * across - m_time * ( 5.0f + 0.8f * tangentSpeed ) );
		float flutter = 0.9f * tangentSpeed * u * wave;
		b3Vec3 force = b3Add( b3MulSV( gain * normalSpeed + flutter, normal ), b3MulSV( 0.15f, tangent ) );

		int corners[3] = { a, b, c };
		for ( int corner : corners )
		{
			accel[corner] = b3Add( accel[corner], force );
			weight[corner] += 1.0f;
		}
	}

	void Integrate( float h )
	{
		b3Vec3 accel[kClothCount];
		float weight[kClothCount];
		for ( int k = 0; k < kClothCount; ++k )
		{
			accel[k] = b3Vec3_zero;
			weight[k] = 0.0f;
		}

		float invH = 1.0f / h;
		for ( int j = 0; j < kClothRows - 1; ++j )
		{
			for ( int i = 0; i < kClothCols - 1; ++i )
			{
				int k00 = j * kClothCols + i;
				int k10 = k00 + 1;
				int k01 = k00 + kClothCols;
				int k11 = k01 + 1;
				ApplyTriangle( k00, k10, k01, i, j, invH, accel, weight );
				ApplyTriangle( k10, k11, k01, i, j, invH, accel, weight );
			}
		}

		float loss = 0.6f * h < 0.5f ? 0.6f * h : 0.5f;
		float damping = 1.0f - loss;
		b3Vec3 gravity = { 0.0f, -9.8f, 0.0f };
		for ( int k = 0; k < kClothCount; ++k )
		{
			if ( m_invMass[k] == 0.0f )
			{
				m_previous[k] = m_position[k];
				continue;
			}

			b3Vec3 a = gravity;
			if ( weight[k] > 0.0f )
			{
				a = b3MulAdd( a, 1.0f / weight[k], accel[k] );
			}
			if ( !IsFiniteVec3( a ) )
			{
				a = gravity;
			}
			b3Vec3 displacement = b3MulSV( damping, b3Sub( m_position[k], m_previous[k] ) );
			b3Vec3 nextPos = b3MulAdd( b3Add( m_position[k], displacement ), h * h, a );
			if ( !IsFiniteVec3( nextPos ) )
			{
				m_position[k] = m_rest[k];
				m_previous[k] = m_rest[k];
			}
			else
			{
				m_previous[k] = m_position[k];
				m_position[k] = nextPos;
			}
		}
	}

	void SolveLinks()
	{
		for ( const SampleClothLink& link : m_links )
		{
			float wa = m_invMass[link.a];
			float wb = m_invMass[link.b];
			float w = wa + wb;
			if ( w <= 0.0f )
			{
				continue;
			}

			b3Vec3 delta = b3Sub( m_position[link.b], m_position[link.a] );
			float length = b3Length( delta );
			if ( length < 1.0e-6f )
			{
				continue;
			}

			float correction = ( length - link.rest ) / ( length * w );
			m_position[link.a] = b3MulAdd( m_position[link.a], correction * wa, delta );
			m_position[link.b] = b3MulSub( m_position[link.b], correction * wb, delta );
		}
	}

	void Collide( const b3vGeometry* geometry )
	{
		for ( int k = 0; k < kClothCount; ++k )
		{
			if ( m_invMass[k] == 0.0f )
			{
				continue;
			}

			b3Vec3 p = m_position[k];
			if ( geometry != nullptr )
			{
				float distance = b3vGeometry_SampleSdf( geometry, p );
				if ( distance < kClothThickness )
				{
					const float e = 0.12f;
					b3Vec3 gradient = {
						b3vGeometry_SampleSdf( geometry, { p.x + e, p.y, p.z } ) -
							b3vGeometry_SampleSdf( geometry, { p.x - e, p.y, p.z } ),
						b3vGeometry_SampleSdf( geometry, { p.x, p.y + e, p.z } ) -
							b3vGeometry_SampleSdf( geometry, { p.x, p.y - e, p.z } ),
						b3vGeometry_SampleSdf( geometry, { p.x, p.y, p.z + e } ) -
							b3vGeometry_SampleSdf( geometry, { p.x, p.y, p.z - e } ) };
					float length = b3Length( gradient );
					if ( length > 1.0e-5f )
					{
						p = b3MulAdd( p, ( kClothThickness - distance ) / length, gradient );
					}
				}
			}

			for ( int n = 0; n < m_colliderCount; ++n )
			{
				b3Vec3 normal = b3Vec3_zero;
				float distance = b3vColliderSignedDistance( &m_colliders[m_colliderIndices[n]], p, &normal );
				if ( distance < kClothThickness && b3LengthSquared( normal ) > 0.5f )
				{
					p = b3MulAdd( p, kClothThickness - distance, normal );
				}
			}
			m_position[k] = p;
		}
	}

	SampleClothDef m_def;
	b3Vec3 m_fly = b3Vec3_axisX;
	b3Vec3 m_rest[kClothCount] = {};
	b3Vec3 m_position[kClothCount] = {};
	b3Vec3 m_previous[kClothCount] = {};
	b3Vec3 m_wind[kClothCount] = {};
	float m_invMass[kClothCount] = {};
	std::vector<SampleClothLink> m_links;
	int32_t m_colliderIndices[kClothMaxColliders] = {};
	int m_colliderCount = 0;
	const b3vDynamicCollider* m_colliders = nullptr;
	float m_time = 0.0f;
};

constexpr int kSmokeNx = 24;
constexpr int kSmokeNy = 14;
constexpr int kSmokeNz = 24;
constexpr int kSmokeCells = kSmokeNx * kSmokeNy * kSmokeNz;
constexpr float kSmokeCellSize = 1.25f;
constexpr int kMaxSmokeDraws = 640;

class SampleSmokeField
{
public:
	SampleSmokeField()
		: m_density( kSmokeCells, 0.0f )
		, m_heat( kSmokeCells, 0.0f )
		, m_nextDensity( kSmokeCells, 0.0f )
		, m_nextHeat( kSmokeCells, 0.0f )
	{
	}

	void Clear()
	{
		m_density.assign( kSmokeCells, 0.0f );
		m_heat.assign( kSmokeCells, 0.0f );
		m_activeCells = 0;
	}

	void SetOrigin( b3Vec3 origin )
	{
		m_origin = origin;
		Clear();
	}

	void FollowCenter( b3Vec3 center, float floorDepth )
	{
		float cs = kSmokeCellSize;
		b3Vec3 desired = { center.x - 0.5f * cs * (float)kSmokeNx, center.y - floorDepth,
						   center.z - 0.5f * cs * (float)kSmokeNz };
		int di = (int)floorf( ( desired.x - m_origin.x ) / cs + 0.5f );
		int dj = (int)floorf( ( desired.y - m_origin.y ) / cs + 0.5f );
		int dk = (int)floorf( ( desired.z - m_origin.z ) / cs + 0.5f );
		if ( di * di < 4 && dj * dj < 4 && dk * dk < 4 )
		{
			return;
		}
		Shift( di, dj, dk );
	}

	void Inject( b3Vec3 p, float density, float heat )
	{
		int i = (int)floorf( ( p.x - m_origin.x ) / kSmokeCellSize );
		int j = (int)floorf( ( p.y - m_origin.y ) / kSmokeCellSize );
		int k = (int)floorf( ( p.z - m_origin.z ) / kSmokeCellSize );
		if ( InRange( i, j, k ) == false )
		{
			return;
		}

		int c = Index( i, j, k );
		float d = m_density[c] + density;
		float h = m_heat[c] + heat;
		m_density[c] = d < 6.0f ? d : 6.0f;
		m_heat[c] = h < 1.5f ? h : 1.5f;
	}

	struct SmokeStepContext
	{
		SampleSmokeField* self;
		const b3vTurbulence* turbulence;
		const b3vGeometry* geometry;
		float dt;
		float densityDecay;
		float heatDecay;
		float invCellSize;
		int loX;
		int hiX;
		int loY;
		int hiY;
		int loZ;
		int workerActive[16];
	};

	static void StepSliceTask( int32_t startSlice, int32_t endSlice, int32_t workerIndex, void* taskContext )
	{
		SmokeStepContext* ctx = static_cast<SmokeStepContext*>( taskContext );
		SampleSmokeField* self = ctx->self;
		int active = 0;
		float invCell = ctx->invCellSize;
		float dt = ctx->dt;
		float dDecay = ctx->densityDecay;
		float hDecay = ctx->heatDecay;
		b3Vec3 origin = self->m_origin;
		float buoyancy = self->m_buoyancy;

		for ( int s = startSlice; s < endSlice; ++s )
		{
			int k = ctx->loZ + s;
			for ( int j = ctx->loY; j <= ctx->hiY; ++j )
			{
				for ( int i = ctx->loX; i <= ctx->hiX; ++i )
				{
					b3Vec3 center = self->CellCenter( i, j, k );
					if ( ctx->geometry != nullptr && b3vGeometry_IsOccludedAt( ctx->geometry, center ) )
					{
						continue;
					}

					int c = Index( i, j, k );
					b3Vec3 velocity = ctx->turbulence != nullptr ? b3vTurbulence_SampleWind( ctx->turbulence, center ) : b3Vec3_zero;
					velocity.y += 0.35f + buoyancy * self->m_heat[c];
					b3Vec3 back = b3MulSub( center, dt, velocity );
					float gx = ( back.x - origin.x ) * invCell - 0.5f;
					float gy = ( back.y - origin.y ) * invCell - 0.5f;
					float gz = ( back.z - origin.z ) * invCell - 0.5f;
					float d = self->SampleField( self->m_density, gx, gy, gz ) * dDecay;
					if ( d < 1.0e-4f )
					{
						continue;
					}

					self->m_nextDensity[c] = d;
					self->m_nextHeat[c] = self->SampleField( self->m_heat, gx, gy, gz ) * hDecay;
					if ( d > 0.04f )
					{
						active += 1;
					}
				}
			}
		}

		if ( workerIndex >= 0 && workerIndex < 16 )
		{
			ctx->workerActive[workerIndex] += active;
		}
	}

	void Step( float dt, const b3vTurbulence* turbulence, const b3vGeometry* geometry, VortexelTaskPool* pool = nullptr )
	{
		if ( !isfinite( dt ) || dt <= 0.0f )
		{
			return;
		}
		dt = dt < ( 1.0f / 15.0f ) ? dt : ( 1.0f / 15.0f );

		int lo[3] = { kSmokeNx, kSmokeNy, kSmokeNz };
		int hi[3] = { -1, -1, -1 };
		for ( int k = 0; k < kSmokeNz; ++k )
		{
			for ( int j = 0; j < kSmokeNy; ++j )
			{
				for ( int i = 0; i < kSmokeNx; ++i )
				{
					if ( m_density[Index( i, j, k )] > 1.0e-3f )
					{
						int cell[3] = { i, j, k };
						for ( int axis = 0; axis < 3; ++axis )
						{
							lo[axis] = cell[axis] < lo[axis] ? cell[axis] : lo[axis];
							hi[axis] = cell[axis] > hi[axis] ? cell[axis] : hi[axis];
						}
					}
				}
			}
		}

		m_nextDensity.assign( kSmokeCells, 0.0f );
		m_nextHeat.assign( kSmokeCells, 0.0f );
		m_activeCells = 0;
		if ( hi[0] >= 0 )
		{
			float invCell = 1.0f / kSmokeCellSize;
			int pad = 1 + (int)( 20.0f * dt * invCell );
			int count[3] = { kSmokeNx, kSmokeNy, kSmokeNz };
			for ( int axis = 0; axis < 3; ++axis )
			{
				lo[axis] = lo[axis] - pad > 0 ? lo[axis] - pad : 0;
				hi[axis] = hi[axis] + pad < count[axis] - 1 ? hi[axis] + pad : count[axis] - 1;
			}

			SmokeStepContext ctx = {};
			ctx.self = this;
			ctx.turbulence = turbulence;
			ctx.geometry = geometry;
			ctx.dt = dt;
			ctx.densityDecay = expf( -0.22f * dt );
			ctx.heatDecay = expf( -2.2f * dt );
			ctx.invCellSize = invCell;
			ctx.loX = lo[0];
			ctx.hiX = hi[0];
			ctx.loY = lo[1];
			ctx.hiY = hi[1];
			ctx.loZ = lo[2];

			int sliceCount = hi[2] - lo[2] + 1;
			if ( pool != nullptr && pool->WorkerCount() > 1 && sliceCount >= 4 )
			{
				pool->ParallelFor( StepSliceTask, sliceCount, 1, &ctx );
			}
			else
			{
				StepSliceTask( 0, sliceCount, 0, &ctx );
			}
			for ( int w = 0; w < 16; ++w )
			{
				m_activeCells += ctx.workerActive[w];
			}
		}

		m_density.swap( m_nextDensity );
		m_heat.swap( m_nextHeat );
	}

	void Render( b3Pos anchor, b3Vec3 focus, float radius ) const
	{
		if ( m_activeCells <= 0 )
		{
			return;
		}

		int stride = ( m_activeCells + kMaxSmokeDraws - 1 ) / kMaxSmokeDraws;
		stride = stride > 1 ? stride : 1;
		float grow = 1.0f + 0.15f * (float)( stride - 1 );
		grow = grow < 1.5f ? grow : 1.5f;
		float radiusSquared = radius * radius;
		Vec4 light = MakeVec4( 0.62f, 0.6f, 0.57f, 1.0f );
		Vec4 charcoal = MakeVec4( 0.07f, 0.065f, 0.06f, 1.0f );
		Vec4 glow = MakeVec4( 2.6f, 0.95f, 0.22f, 1.0f );

		int drawn = 0;
		for ( int k = 0; k < kSmokeNz && drawn < kMaxSmokeDraws; ++k )
		{
			for ( int j = 0; j < kSmokeNy && drawn < kMaxSmokeDraws; ++j )
			{
				for ( int i = 0; i < kSmokeNx && drawn < kMaxSmokeDraws; ++i )
				{
					int c = Index( i, j, k );
					float d = m_density[c];
					if ( d <= 0.04f )
					{
						continue;
					}

					uint32_t hash = HashIndex( (uint32_t)c );
					if ( hash % (uint32_t)stride != 0u )
					{
						continue;
					}

					b3Vec3 center = CellCenter( i, j, k );
					if ( b3DistanceSquared( center, focus ) > radiusSquared )
					{
						continue;
					}

					b3Vec3 jitter = { 0.35f * kSmokeCellSize * ( Hash01( hash ) - 0.5f ),
									  0.35f * kSmokeCellSize * ( Hash01( hash ^ 0x9E3779B9u ) - 0.5f ),
									  0.35f * kSmokeCellSize * ( Hash01( hash ^ 0x85EBCA6Bu ) - 0.5f ) };
					float t = Clamp01( d / 1.6f );
					float hot = Clamp01( 1.6f * m_heat[c] - 0.25f );
					float aloft = (float)j / (float)( kSmokeNy - 1 );
					Vec4 smoke = LerpColor( light, charcoal, Clamp01( 0.45f * t + 0.55f * aloft ) );
					Vec4 color = LerpColor( smoke, glow, 0.8f * hot );
					float alpha = 0.14f + 0.42f * t + 0.1f * hot;
					color.w = alpha < 0.65f ? alpha : 0.65f;
					float sphereRadius = kSmokeCellSize * ( 0.36f + 0.3f * t ) * ( 1.0f - 0.25f * hot ) * grow;
					b3WorldTransform transform = { b3vToWorld( anchor, b3Add( center, jitter ) ), b3Quat_identity };
					DrawSphereEx( transform, sphereRadius, color, 0.0f, 1.0f, TRANSPARENT_SHADOW_NONE );
					drawn += 1;
				}
			}
		}
	}

	int ActiveCells() const
	{
		return m_activeCells;
	}

private:
	static bool InRange( int i, int j, int k )
	{
		return i >= 0 && i < kSmokeNx && j >= 0 && j < kSmokeNy && k >= 0 && k < kSmokeNz;
	}

	static int Index( int i, int j, int k )
	{
		return ( k * kSmokeNy + j ) * kSmokeNx + i;
	}

	b3Vec3 CellCenter( int i, int j, int k ) const
	{
		return { m_origin.x + kSmokeCellSize * ( (float)i + 0.5f ), m_origin.y + kSmokeCellSize * ( (float)j + 0.5f ),
				 m_origin.z + kSmokeCellSize * ( (float)k + 0.5f ) };
	}

	float SampleField( const std::vector<float>& field, float gx, float gy, float gz ) const
	{
		if ( !isfinite( gx ) || !isfinite( gy ) || !isfinite( gz ) )
		{
			return 0.0f;
		}
		float maxX = (float)( kSmokeNx - 1 );
		float maxY = (float)( kSmokeNy - 1 );
		float maxZ = (float)( kSmokeNz - 1 );
		gx = gx < 0.0f ? 0.0f : ( gx > maxX ? maxX : gx );
		gy = gy < 0.0f ? 0.0f : ( gy > maxY ? maxY : gy );
		gz = gz < 0.0f ? 0.0f : ( gz > maxZ ? maxZ : gz );
		int i0 = (int)floorf( gx );
		int j0 = (int)floorf( gy );
		int k0 = (int)floorf( gz );
		int i1 = i0 + 1 < kSmokeNx ? i0 + 1 : kSmokeNx - 1;
		int j1 = j0 + 1 < kSmokeNy ? j0 + 1 : kSmokeNy - 1;
		int k1 = k0 + 1 < kSmokeNz ? k0 + 1 : kSmokeNz - 1;
		float fx = gx - (float)i0;
		float fy = gy - (float)j0;
		float fz = gz - (float)k0;
		int xs[2] = { i0, i1 };
		int ys[2] = { j0, j1 };
		int zs[2] = { k0, k1 };
		float wx[2] = { 1.0f - fx, fx };
		float wy[2] = { 1.0f - fy, fy };
		float wz[2] = { 1.0f - fz, fz };
		float sum = 0.0f;
		for ( int corner = 0; corner < 8; ++corner )
		{
			int ox = corner & 1;
			int oy = ( corner >> 1 ) & 1;
			int oz = ( corner >> 2 ) & 1;
			float w = wx[ox] * wy[oy] * wz[oz];
			sum += w * field[Index( xs[ox], ys[oy], zs[oz] )];
		}
		return sum;
	}

	void Shift( int di, int dj, int dk )
	{
		m_nextDensity.assign( kSmokeCells, 0.0f );
		m_nextHeat.assign( kSmokeCells, 0.0f );
		for ( int k = 0; k < kSmokeNz; ++k )
		{
			for ( int j = 0; j < kSmokeNy; ++j )
			{
				for ( int i = 0; i < kSmokeNx; ++i )
				{
					int si = i + di;
					int sj = j + dj;
					int sk = k + dk;
					if ( InRange( si, sj, sk ) )
					{
						m_nextDensity[Index( i, j, k )] = m_density[Index( si, sj, sk )];
						m_nextHeat[Index( i, j, k )] = m_heat[Index( si, sj, sk )];
					}
				}
			}
		}
		m_density.swap( m_nextDensity );
		m_heat.swap( m_nextHeat );
		m_origin = b3Add( m_origin, { kSmokeCellSize * (float)di, kSmokeCellSize * (float)dj,
									  kSmokeCellSize * (float)dk } );
	}

	b3Vec3 m_origin = { 0.0f, 0.0f, 0.0f };
	std::vector<float> m_density;
	std::vector<float> m_heat;
	std::vector<float> m_nextDensity;
	std::vector<float> m_nextHeat;
	float m_buoyancy = 3.5f;
	int m_activeCells = 0;
};

class VortexelSample : public Sample
{
public:
	explicit VortexelSample( SampleContext* context )
		: Sample( context )
	{
		m_system = nullptr;
		m_budget = {};
		m_drawFlags = 0;
		m_sliceFlags = 0;
		m_drawRadius = 40.0f;
		m_cursorValid = false;
		m_cursorPoint = b3Pos_zero;
		m_cursorNormal = b3Vec3_axisY;
		m_probeValid = false;
		m_probePoint = b3Pos_zero;
		m_probeNormal = b3Vec3_axisY;
		m_probeDistance = 0.0f;
		m_random = 0x9E3779B9u;
		ResetFrameHistory();
	}

	~VortexelSample() override
	{
		DestroySystem();
	}

	void DestroySystem()
	{
		b3vSystem_Destroy( m_system );
		m_system = nullptr;
		m_shapes = VortexelShapes();
		ResetFrameHistory();
	}

	void CreateSystem( const b3vSystemDef& def )
	{
		ResetFrameHistory();
		m_budget = b3vComputeSystemMemory( &def );
		b3vMemoryLimits limits = def.limits;
		bool withinLimits = m_budget.totalBytes >= 0 && m_budget.geometryBytes <= limits.geometryBytes &&
							m_budget.turbulenceBytes <= limits.turbulenceBytes &&
							m_budget.thermalBytes <= limits.thermalBytes &&
							m_budget.physicsBytes <= limits.physicsBytes && m_budget.totalBytes < limits.totalBytes;
		m_system = withinLimits ? b3vSystem_Create( &def ) : nullptr;
		m_particleCapacity = def.physics.particleCapacity;
		AddCommonShapes();
	}

	b3vSystemDef MakeSystemDef( b3WorldId worldId )
	{
		b3vSystemDef def = b3vDefaultSystemDef();
		def.taskSystem = m_pool.MakeTaskSystem();
		def.worldId = worldId;
		def.anchor = b3Pos_zero;
		def.bridge.thinCategoryBits = 0;
		return def;
	}

	void AddCommonShapes()
	{
		m_shapes = VortexelShapes();
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics == nullptr )
		{
			return;
		}

		b3vParticleShape leaf = b3vMakeLeafQuadShape( 0.11f, 0.17f, 0.01f );

		b3vParticleShape ember = b3vMakeSphereShape( 0.03f );
		ember.windResponse = 7.0f;
		ember.friction = 0.4f;
		ember.restitution = 0.1f;

		b3vParticleShape rain = b3vMakeSphereShape( 0.035f );
		rain.windResponse = 0.4f;
		rain.friction = 0.1f;
		rain.restitution = 0.3f;

		b3vParticleShape mote = b3vMakeSphereShape( 0.025f );
		mote.windResponse = 9.0f;
		mote.restitution = 0.2f;

		b3vParticleShape pebble = b3vMakeRockShape( 0.09f, 11u );
		b3vParticleShape rock = b3vMakeRockShape( 0.22f, 7u );

		b3vParticleShape chip = b3vMakeBoxShape( { 0.12f, 0.035f, 0.09f } );
		chip.windResponse = 0.8f;
		chip.friction = 0.3f;

		b3vParticleShape tetra = b3vMakeTetraShape( 0.22f );
		b3vParticleShape box = b3vMakeBoxShape( { 0.18f, 0.1f, 0.09f } );
		b3vParticleShape prism = b3vMakeTriPrismShape( 0.18f, 0.1f );
		b3vParticleShape octa = b3vMakeOctahedronShape( 0.16f );

		m_shapes.leaf = b3vPhysics_AddShape( physics, &leaf );
		m_shapes.ember = b3vPhysics_AddShape( physics, &ember );
		m_shapes.rain = b3vPhysics_AddShape( physics, &rain );
		m_shapes.mote = b3vPhysics_AddShape( physics, &mote );
		m_shapes.pebble = b3vPhysics_AddShape( physics, &pebble );
		m_shapes.rock = b3vPhysics_AddShape( physics, &rock );
		m_shapes.chip = b3vPhysics_AddShape( physics, &chip );
		m_shapes.debris[0] = b3vPhysics_AddShape( physics, &tetra );
		m_shapes.debris[1] = b3vPhysics_AddShape( physics, &box );
		m_shapes.debris[2] = b3vPhysics_AddShape( physics, &prism );
		m_shapes.debris[3] = b3vPhysics_AddShape( physics, &octa );
	}

	float SystemTimeStep() const
	{
		return m_didStep && m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
	}

	virtual void PreSystemStep( float timeStep )
	{
		(void)timeStep;
	}

	virtual void PostSystemStep( float timeStep )
	{
		(void)timeStep;
	}

	void Step() override
	{
		Sample::Step();
		UpdateCursor();
		float timeStep = SystemTimeStep();
		if ( timeStep > 0.0f && m_system != nullptr )
		{
			m_time += timeStep;
			uint64_t preTicks = b3GetTicks();
			PreSystemStep( timeStep );
			float preMs = b3GetMilliseconds( preTicks );

			uint64_t sysTicks = b3GetTicks();
			b3vSystem_Step( m_system, m_camera->m_pivot, timeStep );
			float sysMs = b3GetMilliseconds( sysTicks );

			uint64_t postTicks = b3GetTicks();
			CountThermalEvents();
			PostSystemStep( timeStep );
			float postMs = b3GetMilliseconds( postTicks );

			b3vSystemStats stats = b3vSystem_GetStats( m_system );
			PushStepTiming( sysMs, preMs + postMs, stats );
		}
	}

	void CountThermalEvents()
	{
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( thermal == nullptr )
		{
			return;
		}

		b3vThermalEvents events = b3vThermal_GetEvents( thermal );
		m_lastEventCount = events.count;
		for ( int32_t i = 0; i < events.count; ++i )
		{
			switch ( (b3vThermalEventType)events.events[i].type )
			{
				case b3v_thermalEventIgnited:
					m_ignited += 1;
					break;
				case b3v_thermalEventBurnedOut:
					m_burnedOut += 1;
					break;
				case b3v_thermalEventExtinguished:
					m_extinguished += 1;
					break;
				default:
					break;
			}
		}
	}

	void Render() override
	{
		Sample::Render();
		if ( m_system == nullptr )
		{
			return;
		}

		uint64_t renderTicks = b3GetTicks();
		if ( m_drawFlags != 0u )
		{
			VortexelDrawContext full;
			b3vDebugDraw draw = MakeDebugDraw( &full, m_camera->m_pivot, m_drawRadius, m_drawFlags );
			b3vSystem_Draw( m_system, &draw );
		}

		if ( m_sliceFlags != 0u )
		{
			VortexelDrawContext slice;
			slice.slice = true;
			slice.sliceY = m_sliceHeight;
			slice.sliceHalfThickness = m_sliceHalfThickness;
			b3vDebugDraw sliceDraw = MakeDebugDraw( &slice, m_camera->m_pivot, m_drawRadius, m_sliceFlags );
			sliceDraw.maxPrimitives = 60000;
			b3vSystem_Draw( m_system, &sliceDraw );
		}

		if ( m_showThermal )
		{
			RenderThermal();
		}

		if ( m_showParticles )
		{
			RenderParticles();
		}

		if ( m_showWindSlice )
		{
			RenderWindSlice();
		}

		if ( m_showPressureSlice || m_showMaskSlice )
		{
			RenderScalarSlices();
		}

		RenderProbe();
		RenderExtras();
		RenderCursorTool();
		AttachRenderTiming( b3GetMilliseconds( renderTicks ) );
	}

	virtual void RenderExtras()
	{
	}

	void RenderParticles()
	{
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics == nullptr )
		{
			return;
		}

		b3vPhysicsBufferView view = b3vPhysics_GetBufferView( physics );
		if ( view.particles == nullptr || view.particleCount <= 0 )
		{
			return;
		}

		b3Vec3 extents[kMaxShapeExtents];
		int shapeCount = view.shapeCount < kMaxShapeExtents ? view.shapeCount : kMaxShapeExtents;
		for ( int s = 0; s < shapeCount; ++s )
		{
			const b3vParticleShape& shape = view.shapes[s];
			b3Vec3 extent = b3Vec3_zero;
			for ( int v = 0; v < shape.vertexCount; ++v )
			{
				extent = b3Max( extent, b3Abs( shape.vertices[v] ) );
			}
			if ( shape.vertexCount == 0 )
			{
				extent = { shape.circumRadius, shape.circumRadius, shape.circumRadius };
			}
			extents[s] = extent;
		}

		b3Pos anchor = b3vSystem_GetAnchor( m_system );
		b3Vec3 focus = ToLocal( m_camera->m_pivot );
		float radiusSquared = m_drawRadius * m_drawRadius;
		static const uint32_t leafColors[4] = { 0xE0A82Eu, 0xD9622Bu, 0x7A8A2Eu, 0xB8452Au };
		static const uint32_t debrisColors[3] = { 0x8B5A2Bu, 0x8E8C86u, 0xA0522Du };
		Vec4 warm = MakeVec4( 2.4f, 1.8f, 0.35f, 1.0f );

		int drawn = 0;
		for ( int32_t i = 0; i < view.particleCount && drawn < kMaxParticleDraws; ++i )
		{
			const b3vParticle& particle = view.particles[i];
			if ( b3LengthSquared( b3Sub( particle.position, focus ) ) > radiusSquared )
			{
				continue;
			}

			int shapeIndex = (int)particle.shapeIndex;
			if ( shapeIndex >= shapeCount )
			{
				continue;
			}

			const b3vParticleShape& shape = view.shapes[shapeIndex];
			uint32_t tag = view.tags != nullptr ? view.tags[i] : kTagNone;
			if ( tag == kTagNone )
			{
				if ( shape.type == (uint32_t)b3v_particleLeafQuad )
				{
					tag = kTagLeaf;
				}
				else if ( shape.type == (uint32_t)b3v_particleRock )
				{
					tag = kTagRock;
				}
				else if ( shape.type == (uint32_t)b3v_particleSphere )
				{
					tag = kTagMote;
				}
				else
				{
					tag = kTagDebris;
				}
			}

			b3Pos position = b3vToWorld( anchor, particle.position );
			b3WorldTransform transform = { position, particle.rotation };
			b3Vec3 extent = b3MulSV( particle.scale, extents[shapeIndex] );
			bool resting = ( particle.flags & B3V_PARTICLE_RESTING ) != 0u;
			bool woken = ( particle.flags & B3V_PARTICLE_WOKEN ) != 0u;
			float speed = b3Length( particle.linearVelocity );
			uint32_t hash = HashIndex( (uint32_t)i * 2654435761u + (uint32_t)shapeIndex );
			drawn += 1;

			if ( tag == kTagLeaf )
			{
				Vec4 base = HexToColor( leafColors[hash & 3u] );
				float glow = woken ? 1.0f : Clamp01( 0.35f * speed );
				Vec4 color = LerpColor( base, warm, resting ? 0.0f : 0.65f * glow );
				b3Vec3 scale = { 2.0f * extent.x, 0.018f, 2.0f * extent.z };
				DrawCubeEx( transform, scale, color, DEFAULT_METALLIC, 0.8f, TRANSPARENT_SHADOW_NONE );
			}
			else if ( tag == kTagEmber )
			{
				float life = view.lifetimes != nullptr ? view.lifetimes[i] : 1.0f;
				float f = Clamp01( life / 1.2f );
				Vec4 color = MakeVec4( 0.6f + 6.0f * f, 0.12f + 2.4f * f, 0.02f + 0.4f * f, 1.0f );
				float radius = ( 0.025f + 0.03f * f ) * particle.scale;
				DrawSphereEx( transform, radius, color, DEFAULT_METALLIC, 1.0f, TRANSPARENT_SHADOW_NONE );
			}
			else if ( tag == kTagRain )
			{
				if ( speed > 0.5f )
				{
					float streak = speed * 0.045f < 0.6f ? speed * 0.045f : 0.6f;
					b3Pos tail = b3OffsetPos( position, b3MulSV( -streak / speed, particle.linearVelocity ) );
					DrawLineEx( position, tail, MakeVec4( 0.35f, 1.1f, 1.9f, 0.9f ), 2.0f, OVERLAY_THICKNESS_PIXELS,
								OVERLAY_OCCLUSION_HIDE );
				}
				DrawSphereEx( transform, 0.035f * particle.scale, HexToColor( 0x66CCFFu ), DEFAULT_METALLIC, 0.15f,
							  TRANSPARENT_SHADOW_NONE );
			}
			else if ( tag == kTagMote )
			{
				Vec4 color = speed > 4.0f ? MakeVec4( 1.6f, 1.9f, 2.2f, 0.9f ) : MakeVec4( 0.9f, 1.3f, 1.6f, 0.8f );
				DrawPointEx( position, color, 5.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_HIDE );
			}
			else if ( tag == kTagPebble || tag == kTagRock )
			{
				Vec4 color = HexToColor( tag == kTagRock ? 0x6B6258u : 0x9A8F80u );
				if ( resting == false && speed > 0.3f )
				{
					color = LerpColor( color, HexToColor( 0xFFD27Au ), 0.55f );
				}
				float radius = 1.1f * shape.inRadius * particle.scale;
				DrawSphereEx( transform, radius, color, DEFAULT_METALLIC, 0.9f, TRANSPARENT_SHADOW_NONE );
			}
			else
			{
				Vec4 color = HexToColor( debrisColors[hash % 3u] );
				if ( resting == false && speed > 0.3f )
				{
					color = ScaleColor( color, 1.6f );
				}
				b3Vec3 scale = { 2.0f * extent.x, 2.0f * extent.y, 2.0f * extent.z };
				DrawCubeEx( transform, scale, color, DEFAULT_METALLIC, DEFAULT_ROUGHNESS, TRANSPARENT_SHADOW_NONE );
			}
		}
	}

	void RenderThermal()
	{
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( thermal == nullptr )
		{
			return;
		}

		b3vThermalBufferView view = b3vThermal_GetBufferView( thermal );
		if ( view.nodes == nullptr || view.nodeCount <= 0 )
		{
			return;
		}

		b3Pos anchor = b3vSystem_GetAnchor( m_system );
		b3Vec3 focus = ToLocal( m_camera->m_pivot );
		float radiusSquared = m_drawRadius * m_drawRadius;
		Vec4 charcoal = MakeVec4( 0.035f, 0.03f, 0.028f, 1.0f );
		int drawn = 0;
		for ( int32_t i = 0; i < view.nodeCount && drawn < kMaxThermalDraws; ++i )
		{
			const b3vThermalNode& node = view.nodes[i];
			if ( b3LengthSquared( b3Sub( node.position, focus ) ) > radiusSquared )
			{
				continue;
			}

			uint32_t index = (uint32_t)i;
			float h0 = Hash01( index );
			float h1 = Hash01( index ^ 0xA511E9B3u );
			float h2 = Hash01( index ^ 0x63D83595u );
			b3Pos center = b3vToWorld( anchor, node.position );
			b3Pos bottom = b3OffsetPos( center, { 0.0f, -0.2f, 0.0f } );
			b3Vec3 bladeTip = { 0.16f * ( h1 - 0.5f ), 0.32f + 0.3f * h0, 0.16f * ( h2 - 0.5f ) };
			b3Pos top = b3OffsetPos( bottom, bladeTip );

			switch ( (b3vThermalState)node.state )
			{
				case b3v_thermalIdle:
				{
					if ( m_showGrass )
					{
						Vec4 green = MakeVec4( 0.05f + 0.07f * h0, 0.32f + 0.22f * h1, 0.03f + 0.04f * h2, 1.0f );
						DrawLineEx( bottom, top, green, 0.07f, OVERLAY_THICKNESS_WORLD, OVERLAY_OCCLUSION_HIDE );
						drawn += 1;
					}
					break;
				}

				case b3v_thermalHeating:
				{
					float t = node.igniteTime > 0.0f ? Clamp01( node.heatAccum / node.igniteTime ) : 0.0f;
					Vec4 amber =
						LerpColor( MakeVec4( 0.55f, 0.42f, 0.05f, 1.0f ), MakeVec4( 3.2f, 1.3f, 0.15f, 1.0f ), t );
					DrawLineEx( bottom, top, amber, 0.085f, OVERLAY_THICKNESS_WORLD, OVERLAY_OCCLUSION_HIDE );
					if ( t > 0.4f )
					{
						DrawPointEx( top, ScaleColor( amber, 1.2f ), 0.08f + 0.14f * t, OVERLAY_THICKNESS_WORLD,
									 OVERLAY_OCCLUSION_HIDE );
					}
					drawn += 1;
					break;
				}

				case b3v_thermalBurning:
				{
					float life = sinf( B3_PI * Clamp01( node.burnProgress ) );
					float flicker =
						0.78f + 0.22f * sinf( 13.0f * m_time + 6.28f * h0 ) * cosf( 7.0f * m_time + 3.0f * h1 );
					float height = ( 0.55f + 0.85f * ( life > 0.35f ? life : 0.35f ) ) * flicker;
					DrawFlame( bottom, node.flameTilt, height, 0.2f );
					drawn += 1;
					break;
				}

				case b3v_thermalBurnedOut:
				{
					b3Pos stub = b3OffsetPos( bottom, { 0.0f, 0.1f, 0.0f } );
					DrawLineEx( bottom, stub, charcoal, 0.14f, OVERLAY_THICKNESS_WORLD, OVERLAY_OCCLUSION_HIDE );
					drawn += 1;
					break;
				}

				default:
					break;
			}
		}
	}

	void SliceGrid( float* originX, float* originZ, int* halfCount ) const
	{
		float spacing = m_sliceSpacing;
		int half = (int)( m_drawRadius / spacing );
		*halfCount = half < kMaxSliceHalfCount ? half : kMaxSliceHalfCount;
		*originX = spacing * floorf( (float)m_camera->m_pivot.x / spacing ) + 0.5f * spacing;
		*originZ = spacing * floorf( (float)m_camera->m_pivot.z / spacing ) + 0.5f * spacing;
	}

	void RenderWindSlice()
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence == nullptr )
		{
			return;
		}

		float originX, originZ;
		int half;
		SliceGrid( &originX, &originZ, &half );
		float spacing = m_sliceSpacing;
		float maxSpeed = m_sliceMaxSpeed > 0.5f ? m_sliceMaxSpeed : 0.5f;
		b3Pos anchor = b3vSystem_GetAnchor( m_system );

		m_sliceWorld.clear();
		m_sliceLocals.clear();
		int halfSquared = half * half;
		for ( int i = -half; i <= half; ++i )
		{
			for ( int j = -half; j <= half; ++j )
			{
				if ( i * i + j * j > halfSquared )
				{
					continue;
				}

				b3Pos p = { originX + spacing * (float)i, m_sliceHeight, originZ + spacing * (float)j };
				m_sliceWorld.push_back( p );
				m_sliceLocals.push_back( b3vToLocal( anchor, p ) );
			}
		}

		int32_t count = (int32_t)m_sliceLocals.size();
		if ( count <= 0 )
		{
			return;
		}

		m_sliceWinds.resize( (size_t)count );
		b3vTurbulence_SampleWindBatch( turbulence, m_sliceLocals.data(), m_sliceWinds.data(), count );

		for ( int32_t idx = 0; idx < count; ++idx )
		{
			b3Vec3 wind = m_sliceWinds[idx];
			float speed = b3Length( wind );
			if ( speed < 0.05f )
			{
				continue;
			}

			b3Pos p = m_sliceWorld[idx];
			float t = speed / maxSpeed;
			float length = spacing * 0.9f * ( t < 0.2f ? 0.2f : ( t > 1.0f ? 1.0f : t ) );
			b3Pos tip = b3OffsetPos( p, b3MulSV( length / speed, wind ) );
			DrawArrowEx( p, tip, SpeedColor( t ), 2.5f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM, 0.3f );
		}
	}

	void RenderScalarSlices()
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence == nullptr )
		{
			return;
		}

		float originX, originZ;
		int half;
		SliceGrid( &originX, &originZ, &half );
		float spacing = m_sliceSpacing;
		float maxPressure = 0.0f;
		float pressureScale = m_pressureScale > 1.0e-4f ? m_pressureScale : 1.0e-4f;
		for ( int i = -half; i <= half; ++i )
		{
			for ( int j = -half; j <= half; ++j )
			{
				if ( i * i + j * j > half * half )
				{
					continue;
				}

				b3Pos p = { originX + spacing * (float)i, m_sliceHeight, originZ + spacing * (float)j };
				b3Vec3 local = ToLocal( p );
				if ( m_showPressureSlice )
				{
					float pressure = b3vTurbulence_SamplePressure( turbulence, local );
					float magnitude = fabsf( pressure );
					maxPressure = magnitude > maxPressure ? magnitude : maxPressure;
					float alpha = Clamp01( magnitude / pressureScale );
					if ( alpha > 0.04f )
					{
						Vec4 color = HexToColorAlpha( pressure > 0.0f ? 0xFF2020u : 0x20FF40u, 0.25f + 0.75f * alpha );
						DrawPointEx( p, ScaleColor( color, 1.0f + alpha ), 0.25f + 0.45f * alpha * spacing,
									 OVERLAY_THICKNESS_WORLD, OVERLAY_OCCLUSION_DIM );
					}
				}

				if ( m_showMaskSlice )
				{
					float weight = Clamp01( b3vTurbulence_SampleInjectionWeight( turbulence, local ) );
					Vec4 color = LerpColor( MakeVec4( 0.15f, 0.05f, 0.45f, 0.85f ), MakeVec4( 1.2f, 1.7f, 2.0f, 0.85f ),
											weight );
					b3Pos q = b3OffsetPos( p, { 0.0f, 0.06f, 0.0f } );
					DrawPointEx( q, color, 0.18f * spacing, OVERLAY_THICKNESS_WORLD, OVERLAY_OCCLUSION_DIM );
				}
			}
		}

		if ( m_showPressureSlice )
		{
			float decayed = 0.97f * m_pressureScale;
			m_pressureScale = maxPressure > decayed ? maxPressure : decayed;
		}
	}

	void RenderProbe()
	{
		if ( m_probeValid == false )
		{
			return;
		}

		DrawPointEx( m_probePoint, MakeVec4( 3.0f, 2.6f, 0.2f, 1.0f ), 12.0f, OVERLAY_THICKNESS_PIXELS,
					 OVERLAY_OCCLUSION_DIM );
		DrawArrowEx( m_probePoint, b3OffsetPos( m_probePoint, b3MulSV( 1.5f, m_probeNormal ) ),
					 MakeVec4( 0.2f, 2.2f, 2.4f, 1.0f ), 3.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM, 0.25f );
		DrawString3D( b3OffsetPos( m_probePoint, b3MulSV( 1.8f, m_probeNormal ) ), MakeVec4( 1.0f, 1.0f, 0.6f, 1.0f ),
					  "SDF hit %.1f m  voxel normal (%.0f, %.0f, %.0f)", (double)m_probeDistance,
					  (double)m_probeNormal.x, (double)m_probeNormal.y, (double)m_probeNormal.z );
	}

	void RenderCursorTool()
	{
		if ( m_showCursor == false || m_cursorValid == false )
		{
			return;
		}

		b3Vec3 n = m_cursorNormal;
		b3Vec3 reference = fabsf( n.y ) < 0.9f ? b3Vec3_axisY : b3Vec3_axisX;
		b3Vec3 t = b3Normalize( b3Cross( n, reference ) );
		b3Vec3 b = b3Cross( n, t );
		b3Pos center = b3OffsetPos( m_cursorPoint, b3MulSV( 0.06f, n ) );
		Vec4 ringColor = MakeVec4( 1.6f, 1.4f, 0.4f, 0.9f );
		constexpr int segments = 40;
		b3Pos previous = b3OffsetPos( center, b3MulSV( m_toolRadius, t ) );
		for ( int k = 1; k <= segments; ++k )
		{
			float angle = 2.0f * B3_PI * (float)k / (float)segments;
			b3Vec3 offset =
				b3Add( b3MulSV( m_toolRadius * cosf( angle ), t ), b3MulSV( m_toolRadius * sinf( angle ), b ) );
			b3Pos next = b3OffsetPos( center, offset );
			DrawLineEx( previous, next, ringColor, 2.5f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
			previous = next;
		}
		DrawPointEx( center, ringColor, 7.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );

		b3Pos airPoint = b3OffsetPos( m_cursorPoint, { 0.0f, 0.5f, 0.0f } );
		float windSpeed = b3Length( b3vSystem_SampleWind( m_system, airPoint ) );
		float distance = b3vSystem_SampleDistance( m_system, m_cursorPoint );
		const char* toolName = m_toolCount > 0 && m_tool >= 0 && m_tool < m_toolCount ? m_toolNames[m_tool] : "Cursor";
		const char* grass = "";
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( thermal != nullptr )
		{
			int32_t index = -1;
			int32_t found = b3vThermal_QuerySphere( thermal, ToLocal( m_cursorPoint ), 0.6f, &index, 1 );
			if ( found > 0 && index >= 0 )
			{
				grass = ThermalStateName( b3vThermal_GetNode( thermal, index ).state );
			}
		}

		b3Pos label = b3OffsetPos( m_cursorPoint, b3Add( b3MulSV( 0.4f, n ), { 0.0f, 0.9f, 0.0f } ) );
		DrawString3D( label, MakeVec4( 1.0f, 1.0f, 1.0f, 1.0f ), "%s | wind %.1f m/s | sdf %.2f m %s%s", toolName,
					  (double)windSpeed, (double)distance, grass[0] != 0 ? "| " : "", grass );
	}

	bool CastWorld( b3Vec2 p, b3Pos* point, b3Vec3* normal ) const
	{
		PickRay ray = m_camera->BuildPickRay( p.x, p.y );
		b3RayResult result = b3World_CastRayClosest( m_worldId, ray.origin, ray.translation, b3DefaultQueryFilter() );
		if ( result.hit )
		{
			*point = result.point;
			*normal = result.normal;
			return true;
		}

		if ( m_system == nullptr )
		{
			return false;
		}

		b3vRayHit hit = b3vSystem_Raycast( m_system, ray.origin, ray.translation );
		if ( hit.hit )
		{
			*point = b3vToWorld( b3vSystem_GetAnchor( m_system ), hit.point );
			*normal = hit.normal;
			return true;
		}
		return false;
	}

	void RunSdfProbe( b3Vec2 p )
	{
		PickRay ray = m_camera->BuildPickRay( p.x, p.y );
		b3vRayHit hit = b3vSystem_Raycast( m_system, ray.origin, ray.translation );
		m_probeValid = hit.hit;
		if ( hit.hit )
		{
			m_probePoint = b3vToWorld( b3vSystem_GetAnchor( m_system ), hit.point );
			m_probeNormal = hit.normal;
			m_probeDistance = hit.fraction * b3Length( ray.translation );
		}
	}

	void UpdateCursor()
	{
		if ( ImGui::GetCurrentContext() != nullptr && ImGui::GetIO().WantCaptureMouse )
		{
			return;
		}

		b3Vec2 p = { m_context->mouseX, m_context->mouseY };
		b3Pos point;
		b3Vec3 normal;
		if ( CastWorld( p, &point, &normal ) )
		{
			m_cursorValid = true;
			m_cursorPoint = point;
			m_cursorNormal = normal;
		}
	}

	b3Pos CursorOrPivot() const
	{
		return m_cursorValid ? m_cursorPoint : m_camera->m_pivot;
	}

	b3Vec3 ToLocal( b3Pos p ) const
	{
		return b3vToLocal( b3vSystem_GetAnchor( m_system ), p );
	}

	virtual bool ApplyTool( b3Vec2 screen, b3Pos point, b3Vec3 normal )
	{
		(void)screen;
		(void)point;
		(void)normal;
		return false;
	}

	void MouseDown( b3Vec2 p, int button, int modifiers ) override
	{
		if ( button == MOUSE_LEFT && modifiers == 0 && m_system != nullptr )
		{
			b3Pos point;
			b3Vec3 normal;
			if ( CastWorld( p, &point, &normal ) && ApplyTool( p, point, normal ) )
			{
				return;
			}
		}

		Sample::MouseDown( p, button, modifiers );
	}

	int32_t ParticleCount() const
	{
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		return physics != nullptr ? b3vPhysics_GetBufferView( physics ).particleCount : 0;
	}

	int32_t SpawnParticles( const std::vector<b3vParticleDef>& defs, int32_t reserve )
	{
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics == nullptr || defs.empty() )
		{
			return 0;
		}

		int32_t room = m_particleCapacity - reserve - ParticleCount();
		if ( room <= 0 )
		{
			return 0;
		}

		int32_t count = (int32_t)defs.size() < room ? (int32_t)defs.size() : room;
		return b3vPhysics_Spawn( physics, defs.data(), count );
	}

	b3vParticleDef MakeParticle( b3Pos position, int32_t shapeIndex, uint32_t tag )
	{
		b3vParticleDef def = b3vDefaultParticleDef();
		def.position = position;
		def.rotation = RandomRotation( &m_random );
		def.shapeIndex = shapeIndex;
		def.tag = tag;
		return def;
	}

	void SpawnLeavesAround( b3Pos center, float radius, float minHeight, float maxHeight, int count, float lifetime )
	{
		if ( m_shapes.leaf < 0 )
		{
			return;
		}

		std::vector<b3vParticleDef> defs;
		defs.reserve( (size_t)count );
		for ( int i = 0; i < count; ++i )
		{
			b3Vec3 offset = { RandomRange( &m_random, -radius, radius ), RandomRange( &m_random, minHeight, maxHeight ),
							  RandomRange( &m_random, -radius, radius ) };
			b3vParticleDef def = MakeParticle( b3OffsetPos( center, offset ), m_shapes.leaf, kTagLeaf );
			def.rotation = RandomYaw( &m_random );
			def.scale = RandomRange( &m_random, 0.8f, 1.25f );
			def.lifetime = lifetime;
			defs.push_back( def );
		}
		(void)SpawnParticles( defs, 200 );
	}

	void SpawnDebrisBurst( b3Pos center, int count, float outwardSpeed )
	{
		if ( m_shapes.debris[0] < 0 )
		{
			return;
		}

		std::vector<b3vParticleDef> defs;
		defs.reserve( (size_t)count );
		for ( int i = 0; i < count; ++i )
		{
			b3Vec3 direction = { RandomRange( &m_random, -1.0f, 1.0f ), RandomRange( &m_random, 0.2f, 1.0f ),
								 RandomRange( &m_random, -1.0f, 1.0f ) };
			direction = b3Normalize( direction );
			int32_t shape = m_shapes.debris[i % 4];
			uint32_t tag = kTagDebris;
			if ( i % 7 == 3 && m_shapes.rock >= 0 )
			{
				shape = m_shapes.rock;
				tag = kTagRock;
			}
			else if ( i % 5 == 1 && m_shapes.pebble >= 0 )
			{
				shape = m_shapes.pebble;
				tag = kTagPebble;
			}
			b3vParticleDef def = MakeParticle(
				b3OffsetPos( center, b3MulSV( RandomRange( &m_random, 0.6f, 2.0f ), direction ) ), shape, tag );
			def.linearVelocity = b3MulSV( outwardSpeed * RandomRange( &m_random, 0.5f, 1.0f ), direction );
			def.angularVelocity = { RandomRange( &m_random, -6.0f, 6.0f ), RandomRange( &m_random, -6.0f, 6.0f ),
									RandomRange( &m_random, -6.0f, 6.0f ) };
			defs.push_back( def );
		}
		(void)SpawnParticles( defs, 200 );
	}

	void SpawnRain( b3Pos center, float halfWidth, float height, int count )
	{
		if ( m_shapes.rain < 0 || count <= 0 )
		{
			return;
		}

		std::vector<b3vParticleDef> defs;
		defs.reserve( (size_t)count );
		for ( int i = 0; i < count; ++i )
		{
			b3Vec3 offset = { RandomRange( &m_random, -halfWidth, halfWidth ),
							  height + RandomRange( &m_random, 0.0f, 2.0f ),
							  RandomRange( &m_random, -halfWidth, halfWidth ) };
			b3vParticleDef def = MakeParticle( b3OffsetPos( center, offset ), m_shapes.rain, kTagRain );
			def.rotation = b3Quat_identity;
			def.linearVelocity = { RandomRange( &m_random, -0.3f, 0.3f ), -6.5f,
								   RandomRange( &m_random, -0.3f, 0.3f ) };
			def.lifetime = 3.2f;
			def.flags = B3V_PARTICLE_NO_PARTICLE_COLLISION;
			defs.push_back( def );
		}
		(void)SpawnParticles( defs, 400 );
	}

	void SpawnEmber( b3Pos position, b3Vec3 drift, std::vector<b3vParticleDef>* defs )
	{
		b3vParticleDef def = MakeParticle( position, m_shapes.ember, kTagEmber );
		b3Vec3 velocity = { RandomRange( &m_random, -0.6f, 0.6f ), RandomRange( &m_random, 2.0f, 3.8f ),
							RandomRange( &m_random, -0.6f, 0.6f ) };
		def.linearVelocity = b3Add( velocity, drift );
		def.lifetime = RandomRange( &m_random, 1.1f, 2.4f );
		def.scale = RandomRange( &m_random, 0.7f, 1.3f );
		def.flags = B3V_PARTICLE_NO_PARTICLE_COLLISION;
		defs->push_back( def );
	}

	void GatherBurning()
	{
		m_burning.clear();
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( thermal == nullptr )
		{
			return;
		}

		b3vThermalBufferView view = b3vThermal_GetBufferView( thermal );
		for ( int32_t i = 0; i < view.nodeCount; ++i )
		{
			if ( view.nodes[i].state == (uint8_t)b3v_thermalBurning )
			{
				m_burning.push_back( i );
			}
		}
	}

	void EmitFireEmbers( int maxPerStep )
	{
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( thermal == nullptr || m_shapes.ember < 0 || m_burning.empty() )
		{
			return;
		}

		b3vThermalBufferView view = b3vThermal_GetBufferView( thermal );
		b3Pos anchor = b3vSystem_GetAnchor( m_system );
		int burning = (int)m_burning.size();
		int count = burning / 4 + 1;
		count = count < maxPerStep ? count : maxPerStep;
		std::vector<b3vParticleDef> defs;
		defs.reserve( (size_t)count );
		for ( int k = 0; k < count; ++k )
		{
			int32_t index = m_burning[NextRandom( &m_random ) % (uint32_t)burning];
			const b3vThermalNode& node = view.nodes[index];
			b3Vec3 lift = { 0.0f, RandomRange( &m_random, 0.4f, 0.9f ), 0.0f };
			SpawnEmber( b3vToWorld( anchor, b3Add( node.position, lift ) ), b3MulSV( 2.5f, node.flameTilt ), &defs );
		}
		(void)SpawnParticles( defs, 600 );
	}

	void UpdatePlumes( float timeStep )
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( m_updraft == false || turbulence == nullptr || thermal == nullptr || m_burning.empty() )
		{
			return;
		}

		m_plumeTimer -= timeStep;
		if ( m_plumeTimer > 0.0f )
		{
			return;
		}
		m_plumeTimer = 0.35f;

		b3vThermalBufferView view = b3vThermal_GetBufferView( thermal );
		b3Pos anchor = b3vSystem_GetAnchor( m_system );
		constexpr int maxPlumes = 6;
		b3Vec3 centers[maxPlumes];
		int plumeCount = 0;
		size_t stride = m_burning.size() / 256 + 1;
		for ( size_t k = 0; k < m_burning.size() && plumeCount < maxPlumes; k += stride )
		{
			b3Vec3 p = view.nodes[m_burning[k]].position;
			bool separate = true;
			for ( int c = 0; c < plumeCount; ++c )
			{
				if ( b3DistanceSquared( p, centers[c] ) < 36.0f )
				{
					separate = false;
					break;
				}
			}
			if ( separate )
			{
				centers[plumeCount] = p;
				plumeCount += 1;
			}
		}

		for ( int c = 0; c < plumeCount; ++c )
		{
			b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
			def.shape = b3v_windCylinder;
			def.position = b3vToWorld( anchor, b3Add( centers[c], { 0.0f, 2.5f, 0.0f } ) );
			def.rotation = b3Quat_identity;
			def.radius = 2.4f;
			def.halfExtents = { 2.4f, 2.8f, 2.4f };
			def.axialSpeed = 7.0f;
			def.radialSpeed = -1.2f;
			def.swirlSpeed = 1.5f;
			def.lifetime = 0.45f;
			(void)b3vTurbulence_CreateEmitter( turbulence, &def );
		}
		m_plumeCount = plumeCount;
	}

	void InjectBurningSmoke( SampleSmokeField* smoke, float timeStep )
	{
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( thermal == nullptr || m_burning.empty() )
		{
			return;
		}

		b3vThermalBufferView view = b3vThermal_GetBufferView( thermal );
		for ( int32_t index : m_burning )
		{
			if ( index < 0 || index >= view.nodeCount )
			{
				continue;
			}
			b3Vec3 p = b3Add( view.nodes[index].position, { 0.0f, 0.6f, 0.0f } );
			smoke->Inject( p, 1.6f * timeStep, 0.9f * timeStep );
		}
	}

	void StepSmoke( SampleSmokeField* smoke, float timeStep )
	{
		smoke->Step( timeStep, b3vSystem_GetTurbulence( m_system ), b3vSystem_GetGeometry( m_system ), &m_pool );
	}

	void AddHeatSource( b3vHeatSourceType type, b3Pos position, float radius, float rate, float lifetime )
	{
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( thermal == nullptr )
		{
			return;
		}

		b3vHeatSourceDef def = {};
		def.type = type;
		def.position = position;
		def.radius = radius;
		def.rate = rate;
		def.lifetime = lifetime;
		(void)b3vThermal_AddHeatSource( thermal, &def );
	}

	void CreateBlast( b3Pos center, float radius, float speed, float lifetime )
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr )
		{
			b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
			def.shape = b3v_windSphere;
			def.position = center;
			def.radius = radius;
			def.radialSpeed = speed;
			def.lifetime = lifetime;
			(void)b3vTurbulence_CreateEmitter( turbulence, &def );
		}

		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics != nullptr )
		{
			b3vPhysics_ApplyRadialImpulse( physics, ToLocal( center ), radius, 0.4f * speed );
		}
	}

	b3BodyId CreateLightBody( int kind, b3Pos position, float density, float friction )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = position;
		bodyDef.rotation = RandomYaw( &m_random );
		bodyDef.linearDamping = 0.05f;
		bodyDef.angularDamping = 0.1f;
		b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.filter.categoryBits = kDefaultCategory;
		shapeDef.density = density;
		shapeDef.baseMaterial.friction = friction;

		if ( kind == kBodyPlank )
		{
			b3BoxHull hull = b3MakeBoxHull( 0.06f, 0.9f, 0.45f );
			b3CreateHullShape( bodyId, &shapeDef, &hull.base );
		}
		else if ( kind == kBodySphere )
		{
			b3Sphere sphere = { b3Vec3_zero, 0.38f };
			b3CreateSphereShape( bodyId, &shapeDef, &sphere );
		}
		else if ( kind == kBodyBarrel )
		{
			b3Capsule capsule = { { 0.0f, -0.3f, 0.0f }, { 0.0f, 0.3f, 0.0f }, 0.32f };
			b3CreateCapsuleShape( bodyId, &shapeDef, &capsule );
		}
		else if ( kind == kBodySmallCrate )
		{
			b3BoxHull hull = b3MakeBoxHull( 0.28f, 0.28f, 0.28f );
			b3CreateHullShape( bodyId, &shapeDef, &hull.base );
		}
		else
		{
			b3BoxHull hull = b3MakeBoxHull( 0.4f, 0.4f, 0.4f );
			b3CreateHullShape( bodyId, &shapeDef, &hull.base );
		}
		return bodyId;
	}

	void TrackSpawnedBody( b3BodyId bodyId, size_t cap )
	{
		m_spawnedBodies.push_back( bodyId );
		if ( m_spawnedBodies.size() > cap )
		{
			if ( b3Body_IsValid( m_spawnedBodies.front() ) )
			{
				b3DestroyBody( m_spawnedBodies.front() );
			}
			m_spawnedBodies.erase( m_spawnedBodies.begin() );
		}
	}

	void ApplyGlobalWind()
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr )
		{
			b3vTurbulence_SetGlobalWind( turbulence, GlobalWindVector() );
		}
	}

	b3Vec3 WindDirection() const
	{
		float radians = m_windAngle * ( B3_PI / 180.0f );
		return { cosf( radians ), 0.0f, sinf( radians ) };
	}

	b3Vec3 GlobalWindVector() const
	{
		return b3MulSV( m_windSpeed, WindDirection() );
	}

	bool DrawWindControls( float maxSpeed )
	{
		ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
		bool changed = ImGui::SliderFloat( "Wind speed", &m_windSpeed, 0.0f, maxSpeed, "%.1f m/s" );
		ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
		changed = ImGui::SliderFloat( "Wind direction", &m_windAngle, -180.0f, 180.0f, "%.0f deg" ) || changed;
		if ( changed )
		{
			ApplyGlobalWind();
			m_sliceMaxSpeed = 1.6f * m_windSpeed > 4.0f ? 1.6f * m_windSpeed : 4.0f;
		}
		return changed;
	}

	float InfoPanelWidthEm() const override
	{
		return 28.0f;
	}

	static bool BeginGrid( const char* id )
	{
		return ImGui::BeginTable( id, 2, ImGuiTableFlags_SizingStretchSame );
	}

	static bool GridButton( const char* label )
	{
		ImGui::TableNextColumn();
		return ImGui::Button( label, ImVec2( -FLT_MIN, 0.0f ) );
	}

	static bool GridCheckbox( const char* label, bool* value )
	{
		ImGui::TableNextColumn();
		return ImGui::Checkbox( label, value );
	}

	static void SliderRow( const char* label, float* value, float lower, float upper, const char* format )
	{
		ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
		ImGui::SliderFloat( label, value, lower, upper, format );
	}

	static void SliderRowInt( const char* label, int* value, int lower, int upper )
	{
		ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
		ImGui::SliderInt( label, value, lower, upper );
	}

	void DrawToolSelector()
	{
		if ( m_toolCount <= 0 )
		{
			return;
		}

		ImGui::SeparatorText( "Click tool" );
		ImGui::TextDisabled( "Left click applies; Shift/Ctrl+drag grabs" );
		ImGui::PushID( "ClickTools" );
		if ( BeginGrid( "##tools" ) )
		{
			for ( int i = 0; i < m_toolCount; ++i )
			{
				ImGui::TableNextColumn();
				ImGui::RadioButton( m_toolNames[i], &m_tool, i );
			}
			ImGui::EndTable();
		}
		SliderRow( "Tool radius", &m_toolRadius, 0.5f, 12.0f, "%.1f m" );
		ImGui::PopID();
	}

	void DrawFlagToggle( const char* label, uint32_t flag )
	{
		ImGui::TableNextColumn();
		bool value = ( m_drawFlags & flag ) != 0u;
		if ( ImGui::Checkbox( label, &value ) )
		{
			m_drawFlags = value ? ( m_drawFlags | flag ) : ( m_drawFlags & ~flag );
		}
	}

	void DrawSliceToggle( const char* label, uint32_t flag )
	{
		ImGui::TableNextColumn();
		bool value = ( m_sliceFlags & flag ) != 0u;
		if ( ImGui::Checkbox( label, &value ) )
		{
			m_sliceFlags = value ? ( m_sliceFlags | flag ) : ( m_sliceFlags & ~flag );
		}
	}

	virtual void DrawLayerExtras()
	{
	}

	void DrawLayerControls( float minSlice, float maxSlice )
	{
		ImGui::SeparatorText( "Layers" );
		ImGui::PushID( "Layers" );
		if ( BeginGrid( "##layers" ) )
		{
			GridCheckbox( "Particles", &m_showParticles );
			GridCheckbox( "Fire and grass", &m_showThermal );
			GridCheckbox( "Idle tufts", &m_showGrass );
			GridCheckbox( "Cursor readout", &m_showCursor );
			GridCheckbox( "Wind slice", &m_showWindSlice );
			GridCheckbox( "Pressure slice", &m_showPressureSlice );
			GridCheckbox( "Dual-mask slice", &m_showMaskSlice );
			DrawFlagToggle( "SDF blocks", B3V_DRAW_GEOMETRY_BLOCKS );
			DrawFlagToggle( "Colliders", B3V_DRAW_COLLIDERS );
			DrawFlagToggle( "Emitters", B3V_DRAW_EMITTERS );
			DrawFlagToggle( "Indoor volumes", B3V_DRAW_INDOOR_VOLUMES );
			DrawLayerExtras();
			ImGui::EndTable();
		}
		SliderRow( "Slice height", &m_sliceHeight, minSlice, maxSlice, "%.2f m" );
		SliderRow( "Slice spacing", &m_sliceSpacing, 0.5f, 3.0f, "%.1f m" );
		SliderRow( "Draw radius", &m_drawRadius, 8.0f, 80.0f, "%.0f m" );
		ImGui::PopID();
	}

	static constexpr int kFrameHistory = 256;

	void ResetFrameHistory()
	{
		m_frameCount = 0;
		m_hasPendingRender = false;
		m_lastRenderMs = 0.0f;
		m_lastNonRenderMs = 0.0f;
		for ( int i = 0; i < kFrameHistory; ++i )
		{
			m_frameAxis[i] = (float)i;
		}
	}

	static void AppendSeries( float* buffer, int count, float value )
	{
		if ( count >= kFrameHistory )
		{
			memmove( buffer, buffer + 1, (size_t)( kFrameHistory - 1 ) * sizeof( float ) );
			buffer[kFrameHistory - 1] = value;
		}
		else
		{
			buffer[count] = value;
		}
	}

	void PushStepTiming( float systemWallMs, float sampleSimMs, const b3vSystemStats& stats )
	{
		float geom = stats.geometry.stepMilliseconds;
		float turb = stats.turbulence.stepMilliseconds;
		float therm = stats.thermal.stepMilliseconds;
		float phys = stats.physics.stepMilliseconds;
		float bridge = systemWallMs - ( geom + turb + therm + phys );
		if ( bridge < 0.0f )
		{
			bridge = 0.0f;
		}

		float nonRender = systemWallMs + sampleSimMs;
		float total = nonRender + m_lastRenderMs;
		AppendSeries( m_frameTotal, m_frameCount, total );
		AppendSeries( m_frameGeom, m_frameCount, geom );
		AppendSeries( m_frameTurb, m_frameCount, turb );
		AppendSeries( m_frameTherm, m_frameCount, therm );
		AppendSeries( m_framePhys, m_frameCount, phys );
		AppendSeries( m_frameBridge, m_frameCount, bridge );
		AppendSeries( m_frameSampleSim, m_frameCount, sampleSimMs );
		AppendSeries( m_frameRender, m_frameCount, m_lastRenderMs );
		if ( m_frameCount < kFrameHistory )
		{
			m_frameCount += 1;
		}
		m_lastNonRenderMs = nonRender;
		m_hasPendingRender = true;
	}

	void AttachRenderTiming( float renderMs )
	{
		m_lastRenderMs = renderMs;
		if ( m_hasPendingRender && m_frameCount > 0 )
		{
			int idx = m_frameCount - 1;
			m_frameRender[idx] = renderMs;
			m_frameTotal[idx] = m_lastNonRenderMs + renderMs;
			m_hasPendingRender = false;
		}
	}

	static void ComputeSeriesStats( const float* data, int count, float* outAvg, float* outP95, float* outMax )
	{
		if ( count <= 0 )
		{
			*outAvg = 0.0f;
			*outP95 = 0.0f;
			*outMax = 0.0f;
			return;
		}

		float sorted[kFrameHistory];
		double sum = 0.0;
		float peak = 0.0f;
		for ( int i = 0; i < count; ++i )
		{
			float v = data[i];
			sorted[i] = v;
			sum += (double)v;
			peak = v > peak ? v : peak;
		}
		std::sort( sorted, sorted + count );
		int p95Index = (int)( 0.95f * (float)( count - 1 ) );
		*outAvg = (float)( sum / (double)count );
		*outP95 = sorted[p95Index];
		*outMax = peak;
	}

	void DrawFrameTimeRow( const char* label, const float* series ) const
	{
		float cur = m_frameCount > 0 ? series[m_frameCount - 1] : 0.0f;
		double sum = 0.0;
		for ( int i = 0; i < m_frameCount; ++i )
		{
			sum += (double)series[i];
		}
		float avg = m_frameCount > 0 ? (float)( sum / (double)m_frameCount ) : 0.0f;
		ImGui::TableNextRow();
		ImGui::TableNextColumn();
		ImGui::TextUnformatted( label );
		ImGui::TableNextColumn();
		ImGui::Text( "%.2f", (double)cur );
		ImGui::TableNextColumn();
		ImGui::Text( "%.2f", (double)avg );
	}

	void DrawMetricsTab() override
	{
		ImGui::PushID( "VortexelMetrics" );
		if ( ImGui::BeginTabItem( "Vortexel Frame Time" ) )
		{
			float avgTotal = 0.0f;
			float p95Total = 0.0f;
			float maxTotal = 0.0f;
			ComputeSeriesStats( m_frameTotal, m_frameCount, &avgTotal, &p95Total, &maxTotal );

			float avgTurb = 0.0f;
			float avgPhys = 0.0f;
			float avgTherm = 0.0f;
			float avgGeom = 0.0f;
			float avgSample = 0.0f;
			float avgRender = 0.0f;
			if ( m_frameCount > 0 )
			{
				for ( int i = 0; i < m_frameCount; ++i )
				{
					avgTurb += m_frameTurb[i];
					avgPhys += m_framePhys[i];
					avgTherm += m_frameTherm[i];
					avgGeom += m_frameGeom[i];
					avgSample += m_frameSampleSim[i];
					avgRender += m_frameRender[i];
				}
				float invN = 1.0f / (float)m_frameCount;
				avgTurb *= invN;
				avgPhys *= invN;
				avgTherm *= invN;
				avgGeom *= invN;
				avgSample *= invN;
				avgRender *= invN;
			}

			ImGui::Text( "Total avg %.2f ms  p95 %.2f ms  max %.2f ms | Turb %.2f  Phys %.2f  Therm %.2f  Geom %.2f  Sample %.2f  Render %.2f",
						 (double)avgTotal, (double)p95Total, (double)maxTotal, (double)avgTurb, (double)avgPhys,
						 (double)avgTherm, (double)avgGeom, (double)avgSample, (double)avgRender );

			ImPlot::PushStyleVar( ImPlotStyleVar_MinorAlpha, 1.0f );
			ImPlot::PushStyleColor( ImPlotCol_AxisGrid, IM_COL32( 255, 255, 255, 15 ) );

			ImVec2 plotSize = ImGui::GetContentRegionAvail();
			if ( ImPlot::BeginPlot( "VortexelFramePlot", plotSize, ImPlotFlags_NoTitle ) )
			{
				float yMax = maxTotal > 4.0f ? maxTotal * 1.1f : 4.4f;
				ImPlot::SetupAxes( nullptr, "ms" );
				ImPlot::SetupAxisLimits( ImAxis_X1, 0.0, (double)( kFrameHistory - 1 ), ImPlotCond_Always );
				ImPlot::SetupAxisLimits( ImAxis_Y1, 0.0, (double)yMax, ImPlotCond_Always );
				if ( m_frameCount > 0 )
				{
					ImPlot::SetNextLineStyle( ImVec4( 1.0f, 1.0f, 1.0f, 1.0f ), 1.8f );
					ImPlot::PlotLine( "total", m_frameAxis, m_frameTotal, m_frameCount );
					ImPlot::SetNextLineStyle( ImVec4( 0.25f, 0.85f, 1.0f, 1.0f ) );
					ImPlot::PlotLine( "turbulence", m_frameAxis, m_frameTurb, m_frameCount );
					ImPlot::SetNextLineStyle( ImVec4( 0.95f, 0.65f, 0.2f, 1.0f ) );
					ImPlot::PlotLine( "physics", m_frameAxis, m_framePhys, m_frameCount );
					ImPlot::SetNextLineStyle( ImVec4( 1.0f, 0.35f, 0.25f, 1.0f ) );
					ImPlot::PlotLine( "thermal", m_frameAxis, m_frameTherm, m_frameCount );
					ImPlot::SetNextLineStyle( ImVec4( 0.45f, 0.95f, 0.45f, 1.0f ) );
					ImPlot::PlotLine( "geometry", m_frameAxis, m_frameGeom, m_frameCount );
					ImPlot::SetNextLineStyle( ImVec4( 0.85f, 0.45f, 1.0f, 1.0f ) );
					ImPlot::PlotLine( "cloth/smoke", m_frameAxis, m_frameSampleSim, m_frameCount );
					ImPlot::SetNextLineStyle( ImVec4( 0.6f, 0.7f, 0.9f, 1.0f ) );
					ImPlot::PlotLine( "render", m_frameAxis, m_frameRender, m_frameCount );
				}
				ImPlot::EndPlot();
			}

			ImPlot::PopStyleColor();
			ImPlot::PopStyleVar();
			ImGui::EndTabItem();
		}
		ImGui::PopID();
	}

	void DrawSystemStats()
	{
		if ( m_system == nullptr )
		{
			ImGui::PushStyleColor( ImGuiCol_Text, ImVec4( 1.0f, 0.3f, 0.3f, 1.0f ) );
			ImGui::TextWrapped( "b3vSystem creation failed (%.1f MiB requested)",
								(double)m_budget.totalBytes / (double)B3V_MIB );
			ImGui::PopStyleColor();
			return;
		}

		b3vSystemStats stats = b3vSystem_GetStats( m_system );
		double mib = 1.0 / (double)B3V_MIB;
		ImGui::SeparatorText( "Vortexel" );
		ImGui::TextWrapped( "Step %.2f ms, memory %.1f MiB", (double)stats.stepMilliseconds,
							(double)stats.memory.totalBytes * mib );
		ImGui::TextWrapped( "Geometry %.1f, wind %.1f, thermal %.1f, physics %.1f MiB",
							(double)stats.memory.geometryBytes * mib, (double)stats.memory.turbulenceBytes * mib,
							(double)stats.memory.thermalBytes * mib, (double)stats.memory.physicsBytes * mib );
		ImGui::TextWrapped( "Blocks %d / %d, queued %d, colliders %d", stats.geometry.allocatedBlocks,
							stats.geometry.blockCapacity, stats.geometry.queuedRegions, stats.geometry.colliderCount );
		ImGui::TextWrapped( "Wind cells %d (solid %d), max %.1f m/s, residual %.2e", stats.turbulence.cellCount,
							stats.turbulence.solidCells, (double)stats.turbulence.maxSpeed,
							(double)stats.turbulence.divergenceResidual );
		ImGui::TextWrapped( "Thermal nodes %d, burning %d, burned out %d", stats.thermal.nodeCount,
							stats.thermal.burningCount, stats.thermal.burnedOutCount );
		ImGui::TextWrapped( "Particles %d / %d, resting %d, wake-ups %d", stats.physics.particleCount,
							m_particleCapacity, stats.physics.restingCount, stats.physics.wakeUps );

		ImGui::PushID( "FrameTime" );
		ImGui::SeparatorText( "Frametime" );
		float avgTotal = 0.0f;
		float p95Total = 0.0f;
		float maxTotal = 0.0f;
		ComputeSeriesStats( m_frameTotal, m_frameCount, &avgTotal, &p95Total, &maxTotal );
		float curTotal = m_frameCount > 0 ? m_frameTotal[m_frameCount - 1] : 0.0f;
		ImVec4 budgetColor = avgTotal < 4.0f ? ImVec4( 0.4f, 0.95f, 0.45f, 1.0f )
											 : ( avgTotal < 8.0f ? ImVec4( 1.0f, 0.85f, 0.3f, 1.0f )
																 : ImVec4( 1.0f, 0.35f, 0.35f, 1.0f ) );
		ImGui::PushStyleColor( ImGuiCol_Text, budgetColor );
		ImGui::TextWrapped( "Total %.2f ms (avg %.2f, p95 %.2f, max %.2f)", (double)curTotal, (double)avgTotal,
							(double)p95Total, (double)maxTotal );
		ImGui::PopStyleColor();

		float plotScale = maxTotal > 4.0f ? maxTotal * 1.15f : 4.0f;
		ImGui::PlotLines( "##total_ms", m_frameTotal, m_frameCount > 0 ? m_frameCount : 1, 0, nullptr, 0.0f, plotScale,
						  ImVec2( -1.0f, 42.0f ) );

		if ( ImGui::BeginTable( "##stages", 3, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg ) )
		{
			ImGui::TableSetupColumn( "Stage", ImGuiTableColumnFlags_WidthStretch );
			ImGui::TableSetupColumn( "Cur", ImGuiTableColumnFlags_WidthFixed, 3.6f * ImGui::GetFontSize() );
			ImGui::TableSetupColumn( "Avg", ImGuiTableColumnFlags_WidthFixed, 3.6f * ImGui::GetFontSize() );
			ImGui::TableHeadersRow();
			DrawFrameTimeRow( "Turbulence", m_frameTurb );
			DrawFrameTimeRow( "Physics", m_framePhys );
			DrawFrameTimeRow( "Thermal", m_frameTherm );
			DrawFrameTimeRow( "Geometry", m_frameGeom );
			DrawFrameTimeRow( "Bridge", m_frameBridge );
			DrawFrameTimeRow( "Cloth/Smoke", m_frameSampleSim );
			DrawFrameTimeRow( "Render", m_frameRender );
			ImGui::EndTable();
		}

		if ( ImGui::Button( m_context->showMetrics ? "Hide Metrics Drawer (M)" : "Open Metrics Drawer (M)",
							ImVec2( -1.0f, 0.0f ) ) )
		{
			m_context->showMetrics = !m_context->showMetrics;
		}
		ImGui::PopID();
	}

	VortexelTaskPool m_pool;
	b3vSystem* m_system;
	b3vMemoryBudget m_budget;
	VortexelShapes m_shapes;
	uint32_t m_drawFlags;
	uint32_t m_sliceFlags;
	float m_drawRadius;
	float m_sliceHeight = 1.0f;
	float m_sliceHalfThickness = 0.5f;
	float m_sliceSpacing = 1.5f;
	float m_sliceMaxSpeed = 12.0f;
	float m_pressureScale = 1.0f;
	bool m_showParticles = true;
	bool m_showThermal = true;
	bool m_showGrass = true;
	bool m_showWindSlice = false;
	bool m_showPressureSlice = false;
	bool m_showMaskSlice = false;
	bool m_showCursor = true;
	bool m_cursorValid;
	b3Pos m_cursorPoint;
	b3Vec3 m_cursorNormal;
	bool m_probeValid;
	b3Pos m_probePoint;
	b3Vec3 m_probeNormal;
	float m_probeDistance;
	const char* const* m_toolNames = nullptr;
	int m_toolCount = 0;
	int m_tool = 0;
	float m_toolRadius = 3.0f;
	float m_time = 0.0f;
	float m_windSpeed = 0.0f;
	float m_windAngle = 0.0f;
	uint32_t m_random;
	int32_t m_particleCapacity = 0;
	std::vector<int32_t> m_burning;
	std::vector<b3BodyId> m_spawnedBodies;
	bool m_updraft = false;
	float m_plumeTimer = 0.0f;
	int m_plumeCount = 0;
	int m_ignited = 0;
	int m_burnedOut = 0;
	int m_extinguished = 0;
	int m_lastEventCount = 0;
	std::vector<b3Pos> m_sliceWorld;
	std::vector<b3Vec3> m_sliceLocals;
	std::vector<b3Vec3> m_sliceWinds;
	float m_frameAxis[kFrameHistory] = {};
	float m_frameTotal[kFrameHistory] = {};
	float m_frameGeom[kFrameHistory] = {};
	float m_frameTurb[kFrameHistory] = {};
	float m_frameTherm[kFrameHistory] = {};
	float m_framePhys[kFrameHistory] = {};
	float m_frameBridge[kFrameHistory] = {};
	float m_frameSampleSim[kFrameHistory] = {};
	float m_frameRender[kFrameHistory] = {};
	int m_frameCount = 0;
	float m_lastRenderMs = 0.0f;
	float m_lastNonRenderMs = 0.0f;
	bool m_hasPendingRender = false;
};

static const char* const kGeometryTools[] = { "Raycast Probe", "Build Brush", "Debris Burst", "Grab Bodies" };

class VortexelGeometrySdf : public VortexelSample
{
public:
	static constexpr float kPavilionX = 2.0f;
	static constexpr float kPavilionZ = 9.0f;
	static constexpr float kRoofY = 3.25f;
	static constexpr float kRoofHalf = 3.0f;

	explicit VortexelGeometrySdf( SampleContext* context )
		: VortexelSample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 35.0f, 28.0f, 40.0f, { 2.0f, 1.0f, 5.0f } );
		}

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.filter.categoryBits = kDefaultCategory;

		m_heightField = b3CreateWave( 81, 81, { 1.0f, 2.0f, 1.0f }, 0.03f, 0.025f, false );
		b3BodyId groundId = CreateStaticBody( m_worldId, { -40.0f, -2.0f, -40.0f } );
		b3CreateHeightFieldShape( groundId, &shapeDef, m_heightField );

		b3BodyId cityId = CreateStaticBody( m_worldId, b3Pos_zero );
		AddBox( cityId, { 2.0f, 4.0f, 2.0f }, { -8.0f, 3.0f, -6.0f }, &shapeDef );
		AddBox( cityId, { 3.0f, 2.5f, 2.0f }, { -2.0f, 1.5f, -9.0f }, &shapeDef );
		AddBox( cityId, { 1.5f, 6.0f, 1.5f }, { 6.0f, 5.0f, -7.0f }, &shapeDef );
		AddBox( cityId, { 2.5f, 3.0f, 3.5f }, { 10.0f, 2.0f, 2.0f }, &shapeDef );

		b3BodyId pavilionId = CreateStaticBody( m_worldId, b3Pos_zero );
		float post = kRoofHalf - 0.25f;
		for ( int i = 0; i < 4; ++i )
		{
			float x = kPavilionX + ( ( i & 1 ) ? post : -post );
			float z = kPavilionZ + ( ( i & 2 ) ? post : -post );
			AddBox( pavilionId, { 0.12f, 3.6f, 0.12f }, { x, kRoofY - 3.6f, z }, &shapeDef );
		}

		b3ShapeDef thinDef = shapeDef;
		thinDef.filter.categoryBits = kThinCategory;
		AddBox( pavilionId, { kRoofHalf, 0.05f, kRoofHalf }, { kPavilionX, kRoofY, kPavilionZ }, &thinDef );

		m_torus = b3CreateTorusMesh( 32, 16, 3.0f, 0.75f );
		b3BodyId torusId = CreateStaticBody( m_worldId, { -8.0f, 3.0f, 6.0f } );
		b3CreateMeshShape( torusId, &shapeDef, m_torus, b3Vec3_one );

		m_thinRoof = true;
		m_rain = true;
		m_rainRate = 14;
		m_manualBuild = false;
		m_buildHalfExtent = 8.0f;
		m_roofHeld = 0;
		m_roofLeaked = 0;
		BuildSystem();

		m_drawFlags = B3V_DRAW_GEOMETRY_BLOCKS | B3V_DRAW_COLLIDERS | B3V_DRAW_BUILD_QUEUE;
		m_sliceHeight = 1.0f;
		m_sliceHalfThickness = 0.13f;
		m_drawRadius = 40.0f;
		m_showThermal = false;
		m_toolNames = kGeometryTools;
		m_toolCount = (int)( sizeof( kGeometryTools ) / sizeof( kGeometryTools[0] ) );
		m_toolRadius = m_buildHalfExtent;
	}

	~VortexelGeometrySdf() override
	{
		DestroySystem();
		b3DestroyMesh( m_torus );
		b3DestroyHeightField( m_heightField );
	}

	void BuildSystem()
	{
		DestroySystem();
		b3vSystemDef def = MakeSystemDef( m_worldId );
		def.bridge.thinCategoryBits = m_thinRoof ? kThinCategory : 0u;
		CreateSystem( def );

		b3vGeometry* geometry = b3vSystem_GetGeometry( m_system );
		if ( geometry != nullptr && m_manualBuild )
		{
			b3vGeometry_EnableAutoBuild( geometry, false );
		}
		m_probeValid = false;
	}

	bool ApplyTool( b3Vec2 screen, b3Pos point, b3Vec3 normal ) override
	{
		(void)normal;
		if ( m_tool == 0 )
		{
			RunSdfProbe( screen );
			return true;
		}

		if ( m_tool == 1 )
		{
			b3vGeometry* geometry = b3vSystem_GetGeometry( m_system );
			if ( geometry != nullptr )
			{
				m_buildHalfExtent = m_toolRadius;
				b3vGeometry_RequestBuild( geometry, LocalCube( ToLocal( point ), m_buildHalfExtent ) );
			}
			return true;
		}

		if ( m_tool == 2 )
		{
			SpawnDebrisBurst( b3OffsetPos( point, { 0.0f, 3.0f, 0.0f } ), 150, 5.0f );
			return true;
		}

		return false;
	}

	void PostSystemStep( float timeStep ) override
	{
		(void)timeStep;
		if ( m_rain )
		{
			b3Pos center = { kPavilionX, 0.0f, kPavilionZ };
			SpawnRain( center, kRoofHalf - 0.3f, kRoofY + 7.0f, m_rainRate );
		}

		m_roofHeld = 0;
		m_roofLeaked = 0;
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics == nullptr )
		{
			return;
		}

		b3vPhysicsBufferView view = b3vPhysics_GetBufferView( physics );
		b3Vec3 roof = ToLocal( { kPavilionX, kRoofY, kPavilionZ } );
		for ( int32_t i = 0; i < view.particleCount; ++i )
		{
			if ( view.tags[i] != kTagRain )
			{
				continue;
			}

			b3Vec3 p = view.particles[i].position;
			if ( fabsf( p.x - roof.x ) > kRoofHalf - 0.1f || fabsf( p.z - roof.z ) > kRoofHalf - 0.1f )
			{
				continue;
			}

			if ( p.y > roof.y - 0.05f && p.y < roof.y + 0.6f )
			{
				m_roofHeld += 1;
			}
			else if ( p.y < roof.y - 0.3f && p.y > roof.y - 2.5f )
			{
				m_roofLeaked += 1;
			}
		}
	}

	void RenderExtras() override
	{
		if ( m_tool == 1 && m_cursorValid )
		{
			b3Vec3 extent = { m_toolRadius, m_toolRadius, m_toolRadius };
			b3Pos lower = b3OffsetPos( m_cursorPoint, b3Neg( extent ) );
			b3Pos upper = b3OffsetPos( m_cursorPoint, extent );
			DrawAabbEx( { (float)lower.x, (float)lower.y, (float)lower.z },
						{ (float)upper.x, (float)upper.y, (float)upper.z }, MakeVec4( 0.4f, 1.8f, 0.4f, 1.0f ), 2.0f,
						OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
		}

		b3Pos label = { kPavilionX, kRoofY + 1.2f, kPavilionZ };
		Vec4 color = m_thinRoof ? MakeVec4( 0.4f, 2.0f, 0.6f, 1.0f ) : MakeVec4( 2.2f, 0.5f, 0.3f, 1.0f );
		DrawString3D( label, color, "0.1 m roof: %s | on roof %d | falling through %d",
					  m_thinRoof ? "THIN_STATIC collider" : "0.5 m SDF only", m_roofHeld, m_roofLeaked );
	}

	bool DrawControls() override
	{
		ImGui::TextWrapped( "Thin roof rain test (RE:2026 slides 42-45)" );
		ImGui::PushID( "GeometrySdf" );
		if ( BeginGrid( "##roof" ) )
		{
			if ( GridCheckbox( "Thin-roof collider", &m_thinRoof ) )
			{
				BuildSystem();
			}
			GridCheckbox( "Live rain", &m_rain );
			ImGui::EndTable();
		}
		SliderRowInt( "Drops per step", &m_rainRate, 1, 40 );
		ImGui::TextWrapped( "Rain on roof %d, falling through %d", m_roofHeld, m_roofLeaked );

		b3vGeometry* geometry = b3vSystem_GetGeometry( m_system );
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		ImGui::SeparatorText( "SDF build" );
		if ( BeginGrid( "##build" ) )
		{
			ImGui::TableNextColumn();
			if ( geometry != nullptr && ImGui::Checkbox( "Manual build", &m_manualBuild ) )
			{
				b3vGeometry_EnableAutoBuild( geometry, m_manualBuild == false );
			}
			if ( GridButton( "Build at cursor" ) && geometry != nullptr )
			{
				b3vGeometry_RequestBuild( geometry, LocalCube( ToLocal( CursorOrPivot() ), m_toolRadius ) );
			}
			if ( GridButton( "Clear SDF" ) && geometry != nullptr )
			{
				b3vGeometry_Clear( geometry );
			}
			if ( GridButton( "Debris burst" ) && m_system != nullptr )
			{
				SpawnDebrisBurst( b3OffsetPos( CursorOrPivot(), { 0.0f, 3.0f, 0.0f } ), 150, 5.0f );
			}
			if ( GridButton( "Clear particles" ) && physics != nullptr )
			{
				b3vPhysics_Clear( physics );
			}
			ImGui::EndTable();
		}
		if ( geometry != nullptr )
		{
			ImGui::Text( "Build complete: %s", b3vGeometry_IsBuildComplete( geometry ) ? "yes" : "no" );
		}
		ImGui::PopID();

		DrawToolSelector();
		DrawLayerControls( -4.0f, 14.0f );

		if ( m_probeValid )
		{
			ImGui::TextWrapped( "Probe (%.2f, %.2f, %.2f) normal (%.0f, %.0f, %.0f)", (double)m_probePoint.x,
								(double)m_probePoint.y, (double)m_probePoint.z, (double)m_probeNormal.x,
								(double)m_probeNormal.y, (double)m_probeNormal.z );
		}

		DrawSystemStats();
		return true;
	}

	void DrawLayerExtras() override
	{
		DrawFlagToggle( "SDF surface", B3V_DRAW_SDF_SURFACE );
		DrawSliceToggle( "Occlusion slice", B3V_DRAW_OCCLUSION );
		DrawFlagToggle( "Build queue", B3V_DRAW_BUILD_QUEUE );
	}

	static Sample* Create( SampleContext* context )
	{
		return new VortexelGeometrySdf( context );
	}

	b3HeightFieldData* m_heightField;
	b3MeshData* m_torus;
	bool m_thinRoof;
	bool m_rain;
	int m_rainRate;
	bool m_manualBuild;
	float m_buildHalfExtent;
	int m_roofHeld;
	int m_roofLeaked;
};

static int sampleVortexelGeometrySdf = RegisterSample( "Vortexel", "Geometry SDF", VortexelGeometrySdf::Create );

static const char* const kWindTunnelTools[] = { "Wind Blast",	 "Crate + Leaves", "Cone Fan",
												"Cylinder Vortex", "Box Calm Zone",	 "Grab Bodies" };

struct VortexelBodySpot
{
	int kind;
	float x;
	float z;
};

class VortexelWindTunnel : public VortexelSample
{
public:
	explicit VortexelWindTunnel( SampleContext* context )
		: VortexelSample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 20.0f, 35.0f, 50.0f, { 0.0f, 2.0f, 0.0f } );
		}

		AddGroundBox( 60.0f );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.filter.categoryBits = kDefaultCategory;

		b3BodyId cliffId = CreateStaticBody( m_worldId, b3Pos_zero );
		AddBox( cliffId, { 30.0f, 6.0f, 2.0f }, { 0.0f, 6.0f, -9.0f }, &shapeDef );
		AddBox( cliffId, { 30.0f, 6.0f, 2.0f }, { 0.0f, 6.0f, 9.0f }, &shapeDef );
		AddBox( cliffId, { 4.0f, 2.0f, 1.5f }, { -12.0f, 2.0f, -5.5f }, &shapeDef );
		AddBox( cliffId, { 3.0f, 3.0f, 1.5f }, { 4.0f, 3.0f, 5.5f }, &shapeDef );

		b3Vec3 house = { 12.0f, 0.0f, -2.0f };
		b3BodyId houseId = CreateStaticBody( m_worldId, { house.x, house.y, house.z } );
		AddBox( houseId, { 3.0f, 1.5f, 0.15f }, { 0.0f, 1.5f, -3.0f }, &shapeDef );
		AddBox( houseId, { 3.0f, 1.5f, 0.15f }, { 0.0f, 1.5f, 3.0f }, &shapeDef );
		AddBox( houseId, { 0.15f, 1.5f, 3.0f }, { 3.0f, 1.5f, 0.0f }, &shapeDef );
		AddBox( houseId, { 0.15f, 1.5f, 1.0f }, { -3.0f, 1.5f, -2.0f }, &shapeDef );
		AddBox( houseId, { 0.15f, 1.5f, 1.0f }, { -3.0f, 1.5f, 2.0f }, &shapeDef );
		AddBox( houseId, { 3.2f, 0.15f, 3.2f }, { 0.0f, 3.1f, 0.0f }, &shapeDef );

		AddBox( cliffId, { 0.3f, 0.35f, 7.0f }, { 29.0f, 0.35f, 0.0f }, &shapeDef );

		b3BodyDef paddleDef = b3DefaultBodyDef();
		paddleDef.type = b3_kinematicBody;
		paddleDef.position = { -4.0f, 2.0f, 0.0f };
		paddleDef.angularVelocity = { 0.0f, 1.2f, 0.0f };
		m_paddleId = b3CreateBody( m_worldId, &paddleDef );
		b3BoxHull paddle = b3MakeBoxHull( 4.0f, 1.5f, 0.2f );
		b3CreateHullShape( m_paddleId, &shapeDef, &paddle.base );

		static const VortexelBodySpot spots[18] = {
			{ kBodyCrate, -22.0f, -3.0f },	   { kBodyPlank, -22.0f, 3.0f },   { kBodySphere, -19.0f, 0.0f },
			{ kBodyCrate, -17.0f, 4.5f },	   { kBodyBarrel, -14.0f, -1.5f }, { kBodyPlank, -11.0f, 2.0f },
			{ kBodySphere, -10.0f, 3.5f },	   { kBodyCrate, 2.0f, -3.0f },	   { kBodyPlank, 3.0f, 0.0f },
			{ kBodySphere, 6.0f, -6.0f },	   { kBodyBarrel, 8.0f, 3.0f },	   { kBodyCrate, -24.0f, 6.0f },
			{ kBodySmallCrate, 10.5f, -3.8f }, { kBodyCrate, 13.5f, -3.8f },   { kBodyPlank, 13.5f, -0.2f },
			{ kBodySphere, 11.5f, -1.5f },	   { kBodyBarrel, 14.0f, -2.2f },  { kBodySmallCrate, 12.0f, 0.0f },
		};
		static const float lift[kBodyKindCount] = { 0.41f, 0.91f, 0.39f, 0.63f, 0.29f };
		for ( int i = 0; i < 18; ++i )
		{
			float t = (float)( i % 6 ) / 5.0f;
			float density = 0.45f + 0.35f * t;
			float friction = 0.25f + 0.1f * (float)( ( i * 7 ) % 5 ) / 4.0f;
			const VortexelBodySpot& spot = spots[i];
			m_bodies.push_back( CreateLightBody( spot.kind, { spot.x, lift[spot.kind], spot.z }, density, friction ) );
		}

		m_windSpeed = 8.0f;
		m_windAngle = 0.0f;
		b3vSystemDef def = MakeSystemDef( m_worldId );
		def.applyWindToBodies = true;
		def.windBodyRadius = 34.0f;
		def.turbulence.globalWind = GlobalWindVector();
		def.bridge.windDrag = 0.5f;
		def.bridge.wakeOnWind = true;
		def.bridge.windMaxSpeed = 14.0f;
		CreateSystem( def );

		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr )
		{
			b3vIndoorVolumeDef indoor = {};
			indoor.center = { house.x, house.y + 1.5f, house.z };
			indoor.rotation = b3Quat_identity;
			indoor.halfExtents = { 2.8f, 1.4f, 2.8f };
			indoor.blendDistance = 0.5f;
			b3vTurbulence_SetIndoorVolumes( turbulence, &indoor, 1 );
		}

		m_simulation = true;
		m_tracers = true;
		m_tracerRate = 8;
		m_fan = b3v_nullEmitterId;
		m_vortex = b3v_nullEmitterId;
		m_calm = b3v_nullEmitterId;
		m_drawFlags = B3V_DRAW_EMITTERS | B3V_DRAW_INDOOR_VOLUMES;
		m_showWindSlice = true;
		m_showThermal = false;
		m_sliceHeight = 1.5f;
		m_sliceSpacing = 1.5f;
		m_sliceMaxSpeed = 14.0f;
		m_drawRadius = 40.0f;
		m_toolNames = kWindTunnelTools;
		m_toolCount = (int)( sizeof( kWindTunnelTools ) / sizeof( kWindTunnelTools[0] ) );
		m_toolRadius = 6.0f;

		m_cloth = true;
		SampleClothDef canyon;
		canyon.top = { 2.0f, 5.0f, 1.0f };
		canyon.fly = { 1.0f, 0.0f, 0.0f };
		canyon.width = 3.0f;
		canyon.height = 2.0f;
		canyon.supportY = 0.0f;
		canyon.pin = kClothPinHoist;
		canyon.primary = 0xB0102Au;
		canyon.secondary = 0xF2B21Bu;
		canyon.trim = 0x1C2A6Bu;
		m_canyonBanner.Init( canyon );

		SampleClothDef indoorBanner;
		indoorBanner.top = { house.x + 0.5f, 2.55f, house.z - 0.9f };
		indoorBanner.fly = { 0.0f, 0.0f, 1.0f };
		indoorBanner.width = 1.8f;
		indoorBanner.height = 1.4f;
		indoorBanner.supportY = 2.95f;
		indoorBanner.pin = kClothPinTop;
		indoorBanner.primary = 0x0F8B8Du;
		indoorBanner.secondary = 0x7FD4C9u;
		indoorBanner.trim = 0xF2B21Bu;
		m_indoorBanner.Init( indoorBanner );
	}

	~VortexelWindTunnel() override
	{
		DestroySystem();
	}

	void ToggleEmitter( b3vWindEmitterId* id, const b3vWindEmitterDef& def )
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence == nullptr )
		{
			return;
		}

		if ( b3vTurbulence_IsEmitterValid( turbulence, *id ) )
		{
			b3vTurbulence_DestroyEmitter( turbulence, *id );
			*id = b3v_nullEmitterId;
			return;
		}

		*id = b3vTurbulence_CreateEmitter( turbulence, &def );
	}

	b3vWindEmitterDef FanDef( b3Pos position ) const
	{
		b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
		def.shape = b3v_windCone;
		def.position = position;
		float radians = m_windAngle * ( B3_PI / 180.0f );
		b3Quat yaw = b3MakeQuatFromAxisAngle( b3Vec3_axisY, -radians );
		def.rotation = b3MulQuat( yaw, b3MakeQuatFromAxisAngle( b3Vec3_axisZ, -0.5f * B3_PI ) );
		def.radius = 5.0f;
		def.halfExtents = { 5.0f, 18.0f, 5.0f };
		def.axialSpeed = 14.0f;
		def.radialSpeed = 0.0f;
		return def;
	}

	static b3vWindEmitterDef VortexDef( b3Pos position )
	{
		b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
		def.shape = b3v_windCylinder;
		def.position = position;
		def.radius = 5.0f;
		def.halfExtents = { 5.0f, 4.0f, 5.0f };
		def.axialSpeed = 3.0f;
		def.radialSpeed = -2.0f;
		def.swirlSpeed = 10.0f;
		return def;
	}

	static b3vWindEmitterDef CalmDef( b3Pos position, float radius )
	{
		b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
		def.shape = b3v_windBox;
		def.position = position;
		def.halfExtents = { radius, 3.0f, radius };
		def.radialSpeed = 0.0f;
		def.flags = B3V_EMITTER_ACTIVE | B3V_EMITTER_CALM_ZONE;
		return def;
	}

	void ClearPresets()
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence == nullptr )
		{
			return;
		}

		b3vWindEmitterId* ids[3] = { &m_fan, &m_vortex, &m_calm };
		for ( b3vWindEmitterId* id : ids )
		{
			if ( b3vTurbulence_IsEmitterValid( turbulence, *id ) )
			{
				b3vTurbulence_DestroyEmitter( turbulence, *id );
			}
			*id = b3v_nullEmitterId;
		}
	}

	void SpawnCrateAndLeaves( b3Pos point )
	{
		int kind = (int)( NextRandom( &m_random ) % (uint32_t)kBodyKindCount );
		b3BodyId bodyId =
			CreateLightBody( kind, b3OffsetPos( point, { 0.0f, 3.0f, 0.0f } ), RandomRange( &m_random, 0.45f, 0.8f ),
							 RandomRange( &m_random, 0.25f, 0.35f ) );
		TrackSpawnedBody( bodyId, 24 );
		SpawnLeavesAround( point, 2.0f, 1.0f, 3.5f, 60, 12.0f );
	}

	bool ApplyTool( b3Vec2 screen, b3Pos point, b3Vec3 normal ) override
	{
		(void)screen;
		b3Pos lifted = b3OffsetPos( point, b3MulSV( 0.5f, normal ) );
		switch ( m_tool )
		{
			case 0:
				CreateBlast( lifted, m_toolRadius, 18.0f, 1.0f );
				return true;
			case 1:
				SpawnCrateAndLeaves( point );
				return true;
			case 2:
				ToggleEmitter( &m_fan, FanDef( b3OffsetPos( lifted, { 0.0f, 1.5f, 0.0f } ) ) );
				return true;
			case 3:
				ToggleEmitter( &m_vortex, VortexDef( b3OffsetPos( lifted, { 0.0f, 3.5f, 0.0f } ) ) );
				return true;
			case 4:
				ToggleEmitter( &m_calm, CalmDef( b3OffsetPos( lifted, { 0.0f, 2.5f, 0.0f } ), m_toolRadius ) );
				return true;
			default:
				return false;
		}
	}

	void PostSystemStep( float timeStep ) override
	{
		if ( m_cloth )
		{
			b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
			b3vGeometry* geometry = b3vSystem_GetGeometry( m_system );
			m_canyonBanner.Step( timeStep, turbulence, geometry );
			m_indoorBanner.Step( timeStep, turbulence, geometry );
		}
		SpawnTracers();
	}

	void SpawnTracers()
	{
		if ( m_tracers == false || m_shapes.mote < 0 || m_shapes.leaf < 0 )
		{
			return;
		}

		b3Vec3 direction = WindDirection();
		b3Vec3 side = { -direction.z, 0.0f, direction.x };
		b3Vec3 wind = GlobalWindVector();
		std::vector<b3vParticleDef> defs;
		defs.reserve( (size_t)m_tracerRate );
		for ( int i = 0; i < m_tracerRate; ++i )
		{
			bool leaf = i % 4 == 3;
			b3Vec3 offset =
				b3Add( b3MulSV( -27.0f, direction ), b3MulSV( RandomRange( &m_random, -7.0f, 7.0f ), side ) );
			offset.y = RandomRange( &m_random, 0.4f, leaf ? 4.0f : 6.5f );
			b3vParticleDef def = MakeParticle( { offset.x, offset.y, offset.z }, leaf ? m_shapes.leaf : m_shapes.mote,
											   leaf ? kTagLeaf : kTagMote );
			def.linearVelocity = wind;
			def.lifetime = leaf ? 10.0f : 7.0f;
			def.flags = leaf ? 0u : B3V_PARTICLE_NO_PARTICLE_COLLISION;
			defs.push_back( def );
		}
		(void)SpawnParticles( defs, 1200 );
	}

	void RenderExtras() override
	{
		b3Vec3 wind = GlobalWindVector();
		b3Pos inlet = b3OffsetPos( b3Pos_zero, b3Add( b3MulSV( -27.0f, WindDirection() ), { 0.0f, 7.5f, 0.0f } ) );
		DrawString3D( inlet, MakeVec4( 0.6f, 1.6f, 2.0f, 1.0f ), "tracer inlet %.1f m/s", (double)b3Length( wind ) );
		DrawString3D( { 12.0f, 3.8f, -2.0f }, MakeVec4( 0.4f, 2.0f, 0.6f, 1.0f ), "indoor volume: calm" );
		if ( m_cloth )
		{
			b3Pos anchor = b3vSystem_GetAnchor( m_system );
			m_canyonBanner.Render( anchor );
			m_indoorBanner.Render( anchor );
		}
	}

	bool DrawControls() override
	{
		DrawWindControls( 20.0f );

		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		ImGui::PushID( "WindTunnel" );
		if ( BeginGrid( "##flow" ) )
		{
			ImGui::TableNextColumn();
			if ( turbulence != nullptr && ImGui::Checkbox( "Grid simulation", &m_simulation ) )
			{
				b3vTurbulence_EnableSimulation( turbulence, m_simulation );
			}
			GridCheckbox( "Flow tracers", &m_tracers );
			if ( GridCheckbox( "Cloth banners", &m_cloth ) && m_cloth )
			{
				m_canyonBanner.Reset();
				m_indoorBanner.Reset();
			}
			ImGui::EndTable();
		}
		SliderRowInt( "Tracers per step", &m_tracerRate, 1, 24 );
		ImGui::PopID();

		ImGui::SeparatorText( "Emitter presets" );
		ImGui::PushID( "Presets" );
		if ( BeginGrid( "##presets" ) )
		{
			if ( GridButton( "Cone Fan" ) )
			{
				ToggleEmitter( &m_fan, FanDef( b3OffsetPos( b3Pos_zero, b3Add( b3MulSV( -24.0f, WindDirection() ),
																			   { 0.0f, 2.0f, 0.0f } ) ) ) );
			}
			if ( GridButton( "Cylinder Vortex" ) )
			{
				ToggleEmitter( &m_vortex, VortexDef( { 0.0f, 4.0f, 0.0f } ) );
			}
			if ( GridButton( "Box Calm Zone" ) )
			{
				ToggleEmitter( &m_calm, CalmDef( { -10.0f, 2.0f, 0.0f }, 4.5f ) );
			}
			if ( GridButton( "Clear" ) )
			{
				ClearPresets();
			}
			ImGui::EndTable();
		}
		ImGui::PopID();

		DrawToolSelector();
		DrawLayerControls( 0.0f, 12.0f );

		if ( m_system != nullptr )
		{
			b3Vec3 wind = b3vSystem_SampleWind( m_system, b3OffsetPos( CursorOrPivot(), { 0.0f, 0.5f, 0.0f } ) );
			ImGui::TextWrapped( "Wind at cursor (%.1f, %.1f, %.1f)", (double)wind.x, (double)wind.y, (double)wind.z );
			ImGui::TextWrapped( "Dynamic bodies %d + spawned %d", (int)m_bodies.size(), (int)m_spawnedBodies.size() );
		}

		DrawSystemStats();
		return true;
	}

	void DrawLayerExtras() override
	{
		DrawSliceToggle( "Injection mask", B3V_DRAW_INJECTION_MASK );
	}

	static Sample* Create( SampleContext* context )
	{
		return new VortexelWindTunnel( context );
	}

	b3BodyId m_paddleId;
	std::vector<b3BodyId> m_bodies;
	b3vWindEmitterId m_fan;
	b3vWindEmitterId m_vortex;
	b3vWindEmitterId m_calm;
	bool m_simulation;
	bool m_tracers;
	int m_tracerRate;
	bool m_cloth;
	SampleCloth m_canyonBanner;
	SampleCloth m_indoorBanner;
};

static int sampleVortexelWindTunnel = RegisterSample( "Vortexel", "Wind Tunnel", VortexelWindTunnel::Create );

static const char* const kGrassFireTools[] = { "Ignite",		"Extinguish",	   "Wind Gust",
											   "Sword Sweep", "Leaves + Debris", "Grab Bodies" };

class VortexelGrassFire : public VortexelSample
{
public:
	static constexpr int kGridCount = 141;
	static constexpr float kSpacing = 0.8f;
	static constexpr float kHalfSize = 0.5f * kSpacing * (float)( kGridCount - 1 );

	static float TerrainHeight( float x, float z )
	{
		return 2.0f * sinf( 0.09f * x ) * cosf( 0.07f * z ) + 1.2f * sinf( 0.045f * ( x + z ) );
	}

	explicit VortexelGrassFire( SampleContext* context )
		: VortexelSample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 30.0f, 35.0f, 50.0f, { -2.0f, 2.0f, 0.0f } );
		}

		std::vector<float> heights( (size_t)kGridCount * (size_t)kGridCount );
		std::vector<uint8_t> materials( (size_t)( kGridCount - 1 ) * (size_t)( kGridCount - 1 ), 0 );
		for ( int i = 0; i < kGridCount; ++i )
		{
			for ( int j = 0; j < kGridCount; ++j )
			{
				float x = -kHalfSize + kSpacing * (float)j;
				float z = -kHalfSize + kSpacing * (float)i;
				heights[(size_t)i * (size_t)kGridCount + (size_t)j] = TerrainHeight( x, z );
			}
		}

		b3HeightFieldDef fieldDef = {};
		fieldDef.heights = heights.data();
		fieldDef.materialIndices = materials.data();
		fieldDef.scale = { kSpacing, 1.0f, kSpacing };
		fieldDef.countX = kGridCount;
		fieldDef.countZ = kGridCount;
		fieldDef.globalMinimumHeight = -8.0f;
		fieldDef.globalMaximumHeight = 8.0f;
		fieldDef.clockwiseWinding = false;
		m_heightField = b3CreateHeightField( &fieldDef );

		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.filter.categoryBits = kDefaultCategory;
		b3BodyId groundId = CreateStaticBody( m_worldId, { -kHalfSize, 0.0f, -kHalfSize } );
		b3CreateHeightFieldShape( groundId, &shapeDef, m_heightField );

		for ( int i = 0; i < 24; ++i )
		{
			b3Vec3 points[12];
			float radius = RandomRange( &m_random, 0.6f, 1.4f );
			for ( int k = 0; k < 12; ++k )
			{
				b3Vec3 d = { RandomRange( &m_random, -1.0f, 1.0f ), RandomRange( &m_random, -0.6f, 1.0f ),
							 RandomRange( &m_random, -1.0f, 1.0f ) };
				points[k] = b3MulSV( radius, b3Normalize( d ) );
			}

			b3HullData* rock = b3CreateHull( points, 12, 12 );
			if ( rock == nullptr )
			{
				continue;
			}
			m_rocks.push_back( rock );

			float x = RandomRange( &m_random, -45.0f, 45.0f );
			float z = RandomRange( &m_random, -45.0f, 45.0f );
			b3BodyId rockId = CreateStaticBody( m_worldId, { x, TerrainHeight( x, z ), z } );
			b3CreateHullShape( rockId, &shapeDef, rock );
		}

		m_swordPivot = { 12.0f, TerrainHeight( 12.0f, 10.0f ) + 0.35f, 10.0f };
		b3BodyDef swordDef = b3DefaultBodyDef();
		swordDef.type = b3_kinematicBody;
		swordDef.position = m_swordPivot;
		m_swordId = b3CreateBody( m_worldId, &swordDef );
		b3Capsule blade = { { 0.6f, 0.0f, 0.0f }, { 3.6f, 0.0f, 0.0f }, 0.2f };
		b3CreateCapsuleShape( m_swordId, &shapeDef, &blade );
		m_swordTime = 0.0f;

		m_windSpeed = 3.0f;
		m_windAngle = 0.0f;
		b3vSystemDef def = MakeSystemDef( m_worldId );
		def.turbulence.globalWind = GlobalWindVector();
		def.physics.wakeWindThreshold = 4.5f;
		CreateSystem( def );

		m_nodeCount = 0;
		m_embers = true;
		m_emberRate = 24;
		m_updraft = true;
		m_drawFlags = 0;
		m_sliceHeight = 2.0f;
		m_sliceSpacing = 2.0f;
		m_sliceMaxSpeed = 6.0f;
		m_drawRadius = 45.0f;
		m_toolNames = kGrassFireTools;
		m_toolCount = (int)( sizeof( kGrassFireTools ) / sizeof( kGrassFireTools[0] ) );
		m_toolRadius = 1.5f;

		m_smokeOn = true;
		m_smoke.SetOrigin( { -6.0f - 0.5f * kSmokeCellSize * (float)kSmokeNx, -4.0f,
							 -0.5f * kSmokeCellSize * (float)kSmokeNz } );

		PopulateNodes();
		SpawnPebbles();
		SpawnRestingLeaves( 1200 );
		AddHeatSource( b3v_heatForcedIgnite, { -6.0f, TerrainHeight( -6.0f, 0.0f ) + 0.2f, 0.0f }, 2.2f, 1.0f, 0.25f );
	}

	~VortexelGrassFire() override
	{
		DestroySystem();
		for ( b3HullData* rock : m_rocks )
		{
			b3DestroyHull( rock );
		}
		b3DestroyHeightField( m_heightField );
	}

	void PopulateNodes()
	{
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( thermal == nullptr )
		{
			return;
		}

		int count = ( kGridCount - 1 ) * ( kGridCount - 1 );
		std::vector<b3vThermalNodeDef> nodes( (size_t)count );
		for ( int i = 0; i < kGridCount - 1; ++i )
		{
			for ( int j = 0; j < kGridCount - 1; ++j )
			{
				float x = -kHalfSize + kSpacing * ( (float)j + 0.5f );
				float z = -kHalfSize + kSpacing * ( (float)i + 0.5f );
				b3vThermalNodeDef node = b3vDefaultThermalNodeDef();
				node.position = { x, TerrainHeight( x, z ) + 0.2f, z };
				node.radius = 0.5f;
				node.igniteTime = 1.5f;
				node.burnDuration = 6.0f;
				nodes[(size_t)( i * ( kGridCount - 1 ) + j )] = node;
			}
		}

		if ( b3vThermal_AddNodes( thermal, nodes.data(), count ) >= 0 )
		{
			m_nodeCount = count;
		}
	}

	void SpawnPebbles()
	{
		if ( m_shapes.pebble < 0 )
		{
			return;
		}

		std::vector<b3vParticleDef> defs( 160 );
		for ( b3vParticleDef& def : defs )
		{
			float angle = RandomRange( &m_random, 0.0f, 2.0f * B3_PI );
			float radius = RandomRange( &m_random, 1.0f, 3.8f );
			float x = (float)m_swordPivot.x + radius * cosf( angle );
			float z = (float)m_swordPivot.z + radius * sinf( angle );
			def = MakeParticle( { x, TerrainHeight( x, z ) + 0.25f, z }, m_shapes.pebble, kTagPebble );
		}
		(void)SpawnParticles( defs, 0 );
	}

	void SpawnRestingLeaves( int count )
	{
		if ( m_shapes.leaf < 0 )
		{
			return;
		}

		std::vector<b3vParticleDef> defs;
		defs.reserve( (size_t)count );
		for ( int i = 0; i < count; ++i )
		{
			float x = RandomRange( &m_random, -0.9f * kHalfSize, 0.9f * kHalfSize );
			float z = RandomRange( &m_random, -0.9f * kHalfSize, 0.9f * kHalfSize );
			b3vParticleDef def =
				MakeParticle( { x, TerrainHeight( x, z ) + 0.12f, z }, i % 5 == 4 ? m_shapes.chip : m_shapes.leaf,
							  i % 5 == 4 ? kTagDebris : kTagLeaf );
			def.rotation = RandomYaw( &m_random );
			def.scale = RandomRange( &m_random, 0.8f, 1.3f );
			defs.push_back( def );
		}
		(void)SpawnParticles( defs, 0 );
	}

	void SpawnDebris( b3Pos center )
	{
		if ( m_shapes.debris[0] < 0 )
		{
			return;
		}

		std::vector<b3vParticleDef> defs( 500 );
		for ( size_t i = 0; i < defs.size(); ++i )
		{
			b3Vec3 offset = { RandomRange( &m_random, -5.0f, 5.0f ), RandomRange( &m_random, 4.0f, 10.0f ),
							  RandomRange( &m_random, -5.0f, 5.0f ) };
			defs[i] = MakeParticle( b3OffsetPos( center, offset ), m_shapes.debris[i % 4], kTagDebris );
			defs[i].angularVelocity = { RandomRange( &m_random, -4.0f, 4.0f ), RandomRange( &m_random, -4.0f, 4.0f ),
										RandomRange( &m_random, -4.0f, 4.0f ) };
		}
		(void)SpawnParticles( defs, 400 );
	}

	void SpawnLeaves( b3Pos center )
	{
		if ( m_shapes.leaf < 0 )
		{
			return;
		}

		std::vector<b3vParticleDef> defs( 300 );
		for ( size_t i = 0; i < defs.size(); ++i )
		{
			float x = (float)center.x + RandomRange( &m_random, -6.0f, 6.0f );
			float z = (float)center.z + RandomRange( &m_random, -6.0f, 6.0f );
			bool chip = i % 6 == 5;
			defs[i] = MakeParticle( { x, TerrainHeight( x, z ) + RandomRange( &m_random, 0.3f, 1.5f ), z },
									chip ? m_shapes.chip : m_shapes.leaf, chip ? kTagDebris : kTagLeaf );
			defs[i].rotation = RandomYaw( &m_random );
		}
		(void)SpawnParticles( defs, 400 );
	}

	void StartSwordSweep()
	{
		m_swordTime = 0.85f;
	}

	void SweepAt( b3Pos point )
	{
		m_swordPivot = { point.x, point.y + 0.35f, point.z };
		b3Body_SetTransform( m_swordId, m_swordPivot, b3Quat_identity );
		StartSwordSweep();
	}

	bool ApplyTool( b3Vec2 screen, b3Pos point, b3Vec3 normal ) override
	{
		(void)screen;
		switch ( m_tool )
		{
			case 0:
				AddHeatSource( b3v_heatForcedIgnite, point, m_toolRadius, 1.0f, 0.25f );
				return true;
			case 1:
				AddHeatSource( b3v_heatForcedExtinguish, point, m_toolRadius, 1.0f, 0.25f );
				return true;
			case 2:
				CreateBlast( b3OffsetPos( point, b3MulSV( 0.5f, normal ) ), 2.0f * m_toolRadius + 2.0f, 16.0f, 1.0f );
				return true;
			case 3:
				SweepAt( point );
				return true;
			case 4:
				SpawnLeaves( point );
				SpawnDebrisBurst( b3OffsetPos( point, { 0.0f, 2.5f, 0.0f } ), 60, 3.0f );
				return true;
			default:
				return false;
		}
	}

	void Keyboard( int key, int action, int modifiers ) override
	{
		if ( action != ACTION_PRESS || modifiers != 0 )
		{
			return;
		}

		if ( key == (int)SAPP_KEYCODE_E )
		{
			AddHeatSource( b3v_heatForcedExtinguish, CursorOrPivot(), 4.0f, 1.0f, 0.25f );
		}
		else if ( key == KEY_B )
		{
			SpawnDebris( CursorOrPivot() );
		}
		else if ( key == KEY_L )
		{
			SpawnLeaves( CursorOrPivot() );
		}
		else if ( key == KEY_S )
		{
			StartSwordSweep();
		}
	}

	void PreSystemStep( float timeStep ) override
	{
		if ( m_swordTime > 0.0f && timeStep > 0.0f )
		{
			m_swordTime -= timeStep;
			b3Body_SetAngularVelocity( m_swordId, { 0.0f, m_swordTime > 0.0f ? 8.0f : 0.0f, 0.0f } );
		}
	}

	void PostSystemStep( float timeStep ) override
	{
		GatherBurning();
		if ( m_embers )
		{
			EmitFireEmbers( m_emberRate );
		}
		UpdatePlumes( timeStep );

		if ( m_smokeOn )
		{
			m_smoke.FollowCenter( ToLocal( m_camera->m_pivot ), 4.0f );
			InjectBurningSmoke( &m_smoke, timeStep );
			StepSmoke( &m_smoke, timeStep );
		}
	}

	void RenderExtras() override
	{
		if ( m_smokeOn )
		{
			m_smoke.Render( b3vSystem_GetAnchor( m_system ), ToLocal( m_camera->m_pivot ), m_drawRadius );
		}
	}

	bool DrawControls() override
	{
		ImGui::TextWrapped( "Keys: B debris, L leaves, S sword, E extinguish at cursor" );
		DrawWindControls( 15.0f );

		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		ImGui::PushID( "GrassFire" );
		ImGui::SeparatorText( "Actions at cursor" );
		if ( BeginGrid( "##actions" ) )
		{
			if ( GridButton( "Ignite" ) )
			{
				AddHeatSource( b3v_heatForcedIgnite, CursorOrPivot(), 1.5f, 1.0f, 0.25f );
			}
			if ( GridButton( "Extinguish (E)" ) )
			{
				AddHeatSource( b3v_heatForcedExtinguish, CursorOrPivot(), 4.0f, 1.0f, 0.25f );
			}
			if ( GridButton( "Wind gust" ) )
			{
				CreateBlast( b3OffsetPos( CursorOrPivot(), { 0.0f, 0.5f, 0.0f } ), 6.0f, 16.0f, 1.0f );
			}
			if ( GridButton( "Debris (B)" ) )
			{
				SpawnDebris( CursorOrPivot() );
			}
			if ( GridButton( "Leaves (L)" ) )
			{
				SpawnLeaves( CursorOrPivot() );
			}
			if ( GridButton( "Sword (S)" ) )
			{
				StartSwordSweep();
			}
			if ( GridButton( "Regrow grass" ) && thermal != nullptr )
			{
				for ( int i = 0; i < m_nodeCount; ++i )
				{
					b3vThermal_ResetNode( thermal, i );
				}
			}
			if ( GridButton( "Reset particles" ) && physics != nullptr )
			{
				b3vPhysics_Clear( physics );
				SpawnPebbles();
				SpawnRestingLeaves( 1200 );
			}
			ImGui::EndTable();
		}

		ImGui::SeparatorText( "Fire effects" );
		if ( BeginGrid( "##effects" ) )
		{
			GridCheckbox( "Fire embers", &m_embers );
			GridCheckbox( "Updraft plumes", &m_updraft );
			if ( GridCheckbox( "Smoke fluid", &m_smokeOn ) )
			{
				m_smoke.Clear();
			}
			ImGui::TableNextColumn();
			ImGui::Text( "%d plumes", m_updraft ? m_plumeCount : 0 );
			ImGui::EndTable();
		}
		SliderRowInt( "Embers per step", &m_emberRate, 1, 64 );
		ImGui::PopID();

		DrawToolSelector();
		DrawLayerControls( -4.0f, 10.0f );

		ImGui::TextWrapped( "Thermal events this step %d, burning nodes %d", m_lastEventCount, (int)m_burning.size() );
		ImGui::TextWrapped( "Ignited %d, burned out %d, extinguished %d", m_ignited, m_burnedOut, m_extinguished );
		ImGui::TextWrapped( "Grass nodes %d, smoke cells %d", m_nodeCount, m_smokeOn ? m_smoke.ActiveCells() : 0 );

		DrawSystemStats();
		return true;
	}

	void DrawLayerExtras() override
	{
		DrawFlagToggle( "Thermal nodes", B3V_DRAW_THERMAL_NODES );
		DrawFlagToggle( "Thermal links", B3V_DRAW_THERMAL_LINKS );
		DrawFlagToggle( "Particle contacts", B3V_DRAW_PARTICLE_CONTACTS );
	}

	static Sample* Create( SampleContext* context )
	{
		return new VortexelGrassFire( context );
	}

	b3HeightFieldData* m_heightField;
	std::vector<b3HullData*> m_rocks;
	b3BodyId m_swordId;
	b3Pos m_swordPivot;
	float m_swordTime;
	int m_nodeCount;
	bool m_embers;
	int m_emberRate;
	bool m_smokeOn;
	SampleSmokeField m_smoke;
};

static int sampleVortexelGrassFire = RegisterSample( "Vortexel", "Grass Fire and Debris", VortexelGrassFire::Create );

static const char* const kCourtyardTools[] = { "Fireball",	  "Wind Gust",	 "Water Douse", "Crate + Debris",
											   "Drop Leaves", "SDF Raycast", "Grab Bodies" };

class VortexelCourtyard : public VortexelSample
{
public:
	static constexpr float kHutX = 7.0f;
	static constexpr float kHutZ = -7.0f;
	static constexpr float kHutHalf = 2.7f;
	static constexpr float kHutHeight = 2.6f;
	static constexpr float kCampX = -18.5f;
	static constexpr float kCampZ = -6.5f;

	explicit VortexelCourtyard( SampleContext* context )
		: VortexelSample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 25.0f, 38.0f, 42.0f, { -3.0f, 1.0f, -2.0f } );
		}

		b3ShapeDef stoneDef = b3DefaultShapeDef();
		stoneDef.filter.categoryBits = kDefaultCategory;
		stoneDef.baseMaterial.friction = 0.7f;

		b3BodyId floorId = CreateStaticBody( m_worldId, b3Pos_zero );
		AddBox( floorId, { 32.0f, 0.5f, 32.0f }, { 0.0f, -0.5f, 0.0f }, &stoneDef );
		AddBox( floorId, { 0.3f, 0.4f, 32.0f }, { 31.7f, 0.4f, 0.0f }, &stoneDef );
		AddBox( floorId, { 0.3f, 0.4f, 32.0f }, { -31.7f, 0.4f, 0.0f }, &stoneDef );
		AddBox( floorId, { 32.0f, 0.4f, 0.3f }, { 0.0f, 0.4f, 31.7f }, &stoneDef );
		AddBox( floorId, { 32.0f, 0.4f, 0.3f }, { 0.0f, 0.4f, -31.7f }, &stoneDef );

		b3BodyId wallId = CreateStaticBody( m_worldId, b3Pos_zero );
		AddBox( wallId, { 0.45f, 1.6f, 6.0f }, { -8.0f, 1.6f, -3.5f }, &stoneDef );
		AddBox( wallId, { 0.45f, 1.6f, 5.5f }, { -3.0f, 1.6f, 4.5f }, &stoneDef );

		b3BodyId hutId = CreateStaticBody( m_worldId, b3Pos_zero );
		float wallHalfHeight = 0.5f * kHutHeight;
		AddBox( hutId, { 0.12f, wallHalfHeight, kHutHalf }, { kHutX - kHutHalf, wallHalfHeight, kHutZ }, &stoneDef );
		AddBox( hutId, { kHutHalf, wallHalfHeight, 0.12f }, { kHutX, wallHalfHeight, kHutZ - kHutHalf }, &stoneDef );
		AddBox( hutId, { kHutHalf, wallHalfHeight, 0.12f }, { kHutX, wallHalfHeight, kHutZ + kHutHalf }, &stoneDef );
		AddBox( hutId, { 0.12f, wallHalfHeight + 1.2f, 0.12f },
				{ kHutX + kHutHalf, wallHalfHeight + 1.2f, kHutZ - kHutHalf }, &stoneDef );
		AddBox( hutId, { 0.12f, wallHalfHeight + 1.2f, 0.12f },
				{ kHutX + kHutHalf, wallHalfHeight + 1.2f, kHutZ + kHutHalf }, &stoneDef );

		b3ShapeDef thinDef = stoneDef;
		thinDef.filter.categoryBits = kThinCategory;
		AddBox( hutId, { kHutHalf + 0.4f, 0.06f, kHutHalf + 0.4f }, { kHutX, kHutHeight + 0.08f, kHutZ }, &thinDef );
		AddBox( hutId, { 1.1f, 0.05f, 1.1f }, { kHutX + kHutHalf, kHutHeight + 2.45f, kHutZ - kHutHalf + 1.0f },
				&thinDef );

		b3BodyId campId = CreateStaticBody( m_worldId, { kCampX, 0.0f, kCampZ } );
		AddRotatedBox( campId, { 0.55f, 0.09f, 0.1f }, { 0.0f, 0.09f, 0.0f }, 0.6f, &stoneDef );
		AddRotatedBox( campId, { 0.55f, 0.09f, 0.1f }, { 0.0f, 0.2f, 0.0f }, -0.6f, &stoneDef );

		b3BodyId poleId = CreateStaticBody( m_worldId, b3Pos_zero );
		AddBox( poleId, { 0.15f, 2.0f, 0.15f }, { 12.0f, 2.0f, 6.0f }, &stoneDef );
		b3BodyDef rotorDef = b3DefaultBodyDef();
		rotorDef.type = b3_kinematicBody;
		rotorDef.position = { 11.6f, 3.9f, 6.0f };
		rotorDef.angularVelocity = { 1.6f, 0.0f, 0.0f };
		m_rotorId = b3CreateBody( m_worldId, &rotorDef );
		b3BoxHull bladeA = b3MakeBoxHull( 0.08f, 2.0f, 0.25f );
		b3BoxHull bladeB = b3MakeBoxHull( 0.08f, 0.25f, 2.0f );
		b3CreateHullShape( m_rotorId, &stoneDef, &bladeA.base );
		b3CreateHullShape( m_rotorId, &stoneDef, &bladeB.base );
		m_rotorSpeed = 1.6f;

		static const VortexelBodySpot spots[] = {
			{ kBodyCrate, 0.0f, 12.5f },	  { kBodyBarrel, 2.0f, 8.0f },	{ kBodyCrate, 5.0f, 13.5f },
			{ kBodyPlank, 1.5f, 0.0f },		  { kBodySphere, 8.0f, 0.0f },	{ kBodyCrate, 10.0f, -1.0f },
			{ kBodyCrate, -1.6f, 5.0f },	  { kBodyBarrel, -1.6f, 7.5f }, { kBodyCrate, -12.0f, 0.0f },
			{ kBodyCrate, 6.0f, -8.0f },	  { kBodyBarrel, 8.0f, -6.0f }, { kBodyPlank, 6.2f, -5.3f },
			{ kBodySmallCrate, 8.2f, -8.3f },
		};
		static const float lift[kBodyKindCount] = { 0.41f, 0.91f, 0.39f, 0.63f, 0.29f };
		int spotCount = (int)( sizeof( spots ) / sizeof( spots[0] ) );
		for ( int i = 0; i < spotCount; ++i )
		{
			const VortexelBodySpot& spot = spots[i];
			float density = 0.5f + 0.3f * (float)( i % 4 ) / 3.0f;
			m_bodies.push_back( CreateLightBody( spot.kind, { spot.x, lift[spot.kind], spot.z }, density, 0.35f ) );
		}

		m_windSpeed = 6.0f;
		m_windAngle = 0.0f;
		b3vSystemDef def = MakeSystemDef( m_worldId );
		def.bridge.thinCategoryBits = kThinCategory;
		def.applyWindToBodies = true;
		def.windBodyRadius = 30.0f;
		def.bridge.windDrag = 0.6f;
		def.bridge.wakeOnWind = true;
		def.bridge.windMaxSpeed = 12.0f;
		def.turbulence.globalWind = GlobalWindVector();
		CreateSystem( def );

		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr )
		{
			b3vIndoorVolumeDef indoor = {};
			indoor.center = { kHutX, 0.5f * kHutHeight, kHutZ };
			indoor.rotation = b3Quat_identity;
			indoor.halfExtents = { kHutHalf - 0.3f, 0.5f * kHutHeight, kHutHalf - 0.3f };
			indoor.blendDistance = 0.5f;
			b3vTurbulence_SetIndoorVolumes( turbulence, &indoor, 1 );
		}

		m_nodeCount = 0;
		m_campfire = true;
		m_campTimer = 0.0f;
		m_rain = true;
		m_rainRate = 8;
		m_embers = true;
		m_updraft = true;
		m_drawFlags = B3V_DRAW_INDOOR_VOLUMES | B3V_DRAW_EMITTERS;
		m_showWindSlice = true;
		m_sliceHeight = 0.8f;
		m_sliceSpacing = 1.5f;
		m_sliceMaxSpeed = 8.0f;
		m_drawRadius = 36.0f;
		m_toolNames = kCourtyardTools;
		m_toolCount = (int)( sizeof( kCourtyardTools ) / sizeof( kCourtyardTools[0] ) );
		m_toolRadius = 2.5f;

		m_clothOn = true;
		SampleClothDef gate;
		gate.top = { 16.0f, 4.2f, 4.5f };
		gate.fly = { 0.0f, 0.0f, 1.0f };
		gate.width = 3.0f;
		gate.height = 2.6f;
		gate.supportY = 0.0f;
		gate.pin = kClothPinTop;
		gate.primary = 0x1F4FB8u;
		gate.secondary = 0xF2B21Bu;
		gate.trim = 0xB0102Au;
		m_gateBanner.Init( gate );

		SampleClothDef pennant;
		pennant.top = { kHutX - 1.4f, kHutHeight + 1.9f, kHutZ + 1.2f };
		pennant.fly = { 1.0f, 0.0f, 0.0f };
		pennant.width = 1.6f;
		pennant.height = 0.9f;
		pennant.taper = 0.75f;
		pennant.supportY = kHutHeight + 0.14f;
		pennant.pin = kClothPinHoist;
		pennant.primary = 0xC8102Eu;
		pennant.secondary = 0xF2B21Bu;
		pennant.trim = 0x1C2A6Bu;
		m_pennant.Init( pennant );

		m_smokeOn = true;
		m_smoke.SetOrigin( { -22.0f, -0.5f, -19.0f } );

		PopulateGrass();
		SpawnLeafDrifts();
	}

	~VortexelCourtyard() override
	{
		DestroySystem();
	}

	void PopulateGrass()
	{
		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		if ( thermal == nullptr )
		{
			return;
		}

		std::vector<b3vThermalNodeDef> nodes;
		float spacing = 0.6f;
		for ( float z = -13.0f; z <= -1.5f; z += spacing )
		{
			for ( float x = -17.5f; x <= 3.5f; x += spacing )
			{
				if ( fabsf( x + 8.0f ) < 0.75f && z > -9.8f )
				{
					continue;
				}

				float jx = RandomRange( &m_random, -0.12f, 0.12f );
				float jz = RandomRange( &m_random, -0.12f, 0.12f );
				b3vThermalNodeDef node = b3vDefaultThermalNodeDef();
				node.position = { x + jx, 0.2f, z + jz };
				node.radius = 0.4f;
				node.igniteTime = 1.2f;
				node.burnDuration = 5.0f;
				nodes.push_back( node );
			}
		}

		if ( b3vThermal_AddNodes( thermal, nodes.data(), (int32_t)nodes.size() ) >= 0 )
		{
			m_nodeCount = (int)nodes.size();
		}
	}

	void SpawnLeafDrifts()
	{
		if ( m_shapes.leaf < 0 )
		{
			return;
		}

		std::vector<b3vParticleDef> defs;
		struct Drift
		{
			float x;
			float zLow;
			float zHigh;
		};
		static const Drift drifts[4] = {
			{ -6.8f, -9.0f, 2.0f }, { -9.4f, -9.0f, 2.0f }, { -1.8f, -0.5f, 9.5f }, { -4.4f, -0.5f, 9.5f } };
		for ( const Drift& drift : drifts )
		{
			for ( int i = 0; i < 120; ++i )
			{
				float x = drift.x + RandomRange( &m_random, -0.8f, 0.8f );
				float z = RandomRange( &m_random, drift.zLow, drift.zHigh );
				b3vParticleDef def =
					MakeParticle( { x, RandomRange( &m_random, 0.05f, 0.25f ), z }, m_shapes.leaf, kTagLeaf );
				def.rotation = RandomYaw( &m_random );
				def.scale = RandomRange( &m_random, 0.8f, 1.3f );
				defs.push_back( def );
			}
		}
		(void)SpawnParticles( defs, 0 );
	}

	void DropCrateAndDebris( b3Pos point )
	{
		int kind = (int)( NextRandom( &m_random ) % (uint32_t)kBodyKindCount );
		b3BodyId bodyId = CreateLightBody( kind, b3OffsetPos( point, { 0.0f, 4.0f, 0.0f } ), 0.6f, 0.35f );
		TrackSpawnedBody( bodyId, 24 );
		SpawnDebrisBurst( b3OffsetPos( point, { 0.0f, 3.0f, 0.0f } ), 40, 2.5f );
	}

	void Fireball( b3Pos point, b3Vec3 normal )
	{
		b3Pos center = b3OffsetPos( point, b3MulSV( 0.3f, normal ) );
		AddHeatSource( b3v_heatForcedIgnite, center, m_toolRadius, 1.0f, 0.25f );
		AddHeatSource( b3v_heatRise, center, m_toolRadius + 1.5f, 2.0f, 1.0f );
		CreateBlast( center, m_toolRadius + 2.0f, 9.0f, 0.5f );
		if ( m_shapes.ember >= 0 )
		{
			std::vector<b3vParticleDef> defs;
			defs.reserve( 60 );
			for ( int i = 0; i < 60; ++i )
			{
				b3Vec3 burst = { RandomRange( &m_random, -3.0f, 3.0f ), RandomRange( &m_random, 0.0f, 3.0f ),
								 RandomRange( &m_random, -3.0f, 3.0f ) };
				SpawnEmber( center, burst, &defs );
			}
			(void)SpawnParticles( defs, 300 );
		}
	}

	void WaterExtinguish( b3Pos point )
	{
		AddHeatSource( b3v_heatForcedExtinguish, point, m_toolRadius + 0.5f, 1.0f, 0.25f );
		SpawnRain( point, m_toolRadius, 2.5f, 90 );
	}

	bool ApplyTool( b3Vec2 screen, b3Pos point, b3Vec3 normal ) override
	{
		switch ( m_tool )
		{
			case 0:
				Fireball( point, normal );
				return true;
			case 1:
				CreateBlast( b3OffsetPos( point, b3MulSV( 0.5f, normal ) ), 2.0f * m_toolRadius + 2.0f, 18.0f, 1.0f );
				return true;
			case 2:
				WaterExtinguish( point );
				return true;
			case 3:
				DropCrateAndDebris( point );
				return true;
			case 4:
				SpawnLeavesAround( point, m_toolRadius, 1.5f, 4.0f, 200, 0.0f );
				return true;
			case 5:
				RunSdfProbe( screen );
				return true;
			default:
				return false;
		}
	}

	void PreSystemStep( float timeStep ) override
	{
		b3Body_SetAngularVelocity( m_rotorId, { m_rotorSpeed, 0.0f, 0.0f } );
		if ( m_campfire == false )
		{
			return;
		}

		m_campTimer -= timeStep;
		if ( m_campTimer <= 0.0f )
		{
			m_campTimer = 0.2f;
			AddHeatSource( b3v_heatRise, { kCampX, 0.3f, kCampZ }, 2.0f, 1.2f, 0.25f );
		}
	}

	void PostSystemStep( float timeStep ) override
	{
		GatherBurning();
		if ( m_embers )
		{
			EmitFireEmbers( 16 );
			if ( m_campfire && m_shapes.ember >= 0 )
			{
				std::vector<b3vParticleDef> defs;
				b3Vec3 drift = b3MulSV( 0.4f, GlobalWindVector() );
				for ( int i = 0; i < 3; ++i )
				{
					SpawnEmber( { kCampX + RandomRange( &m_random, -0.3f, 0.3f ), 0.6f,
								  kCampZ + RandomRange( &m_random, -0.3f, 0.3f ) },
								drift, &defs );
				}
				(void)SpawnParticles( defs, 600 );
			}
		}

		UpdatePlumes( timeStep );

		if ( m_clothOn )
		{
			b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
			b3vGeometry* geometry = b3vSystem_GetGeometry( m_system );
			m_gateBanner.Step( timeStep, turbulence, geometry );
			m_pennant.Step( timeStep, turbulence, geometry );
		}

		if ( m_smokeOn )
		{
			InjectBurningSmoke( &m_smoke, timeStep );
			if ( m_campfire )
			{
				m_smoke.Inject( { kCampX, 0.9f, kCampZ }, 3.0f * timeStep, 1.2f * timeStep );
			}
			StepSmoke( &m_smoke, timeStep );
		}

		if ( m_rain )
		{
			SpawnRain( { kHutX, 0.0f, kHutZ }, kHutHalf + 1.5f, kHutHeight + 6.0f, m_rainRate );
		}
	}

	void RenderExtras() override
	{
		if ( m_campfire && m_showThermal )
		{
			b3Pos base = { kCampX, 0.15f, kCampZ };
			b3Vec3 wind = b3vSystem_SampleWind( m_system, b3OffsetPos( base, { 0.0f, 0.8f, 0.0f } ) );
			b3Vec3 tilt = b3MulSV( 0.12f, wind );
			for ( int k = 0; k < 6; ++k )
			{
				float angle = 1.047f * (float)k + 0.3f * sinf( 3.0f * m_time + (float)k );
				b3Pos p = b3OffsetPos( base, { 0.25f * cosf( angle ), 0.0f, 0.25f * sinf( angle ) } );
				float flicker = 0.8f + 0.2f * sinf( 11.0f * m_time + 1.9f * (float)k );
				DrawFlame( p, tilt, ( 0.9f + 0.25f * (float)( k % 3 ) ) * flicker, 0.24f );
			}
		}

		DrawString3D( { kHutX, kHutHeight + 0.6f, kHutZ }, MakeVec4( 0.4f, 2.0f, 0.6f, 1.0f ),
					  "thin roof + indoor volume" );
		DrawString3D( { kCampX, 1.8f, kCampZ }, MakeVec4( 2.4f, 1.2f, 0.3f, 1.0f ), "campfire %s",
					  m_campfire ? "lit" : "out" );

		b3Pos anchor = b3vSystem_GetAnchor( m_system );
		if ( m_clothOn )
		{
			m_gateBanner.Render( anchor );
			m_pennant.Render( anchor );
		}
		if ( m_smokeOn )
		{
			m_smoke.Render( anchor, ToLocal( m_camera->m_pivot ), m_drawRadius );
		}
	}

	bool DrawControls() override
	{
		ImGui::TextWrapped( "Courtyard: wind, fire, rain, cloth, smoke, leaves and bodies at once" );
		DrawWindControls( 15.0f );

		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		ImGui::PushID( "Courtyard" );
		if ( BeginGrid( "##effects" ) )
		{
			GridCheckbox( "Campfire lit", &m_campfire );
			GridCheckbox( "Embers", &m_embers );
			GridCheckbox( "Updraft plumes", &m_updraft );
			GridCheckbox( "Rain on roof", &m_rain );
			if ( GridCheckbox( "Cloth banners", &m_clothOn ) && m_clothOn )
			{
				m_gateBanner.Reset();
				m_pennant.Reset();
			}
			if ( GridCheckbox( "Smoke fluid", &m_smokeOn ) )
			{
				m_smoke.Clear();
			}
			ImGui::EndTable();
		}
		SliderRowInt( "Rain drops", &m_rainRate, 1, 30 );
		SliderRow( "Windmill speed", &m_rotorSpeed, -4.0f, 4.0f, "%.1f rad/s" );
		if ( BeginGrid( "##resets" ) )
		{
			if ( GridButton( "Regrow grass" ) && thermal != nullptr )
			{
				for ( int i = 0; i < m_nodeCount; ++i )
				{
					b3vThermal_ResetNode( thermal, i );
				}
			}
			if ( GridButton( "Reset leaves" ) && physics != nullptr )
			{
				b3vPhysics_Clear( physics );
				SpawnLeafDrifts();
			}
			ImGui::EndTable();
		}
		ImGui::PopID();

		DrawToolSelector();
		DrawLayerControls( 0.0f, 6.0f );

		ImGui::TextWrapped( "Grass nodes %d, burning %d, smoke cells %d", m_nodeCount, (int)m_burning.size(),
							m_smokeOn ? m_smoke.ActiveCells() : 0 );
		ImGui::TextWrapped( "Ignited %d, burned out %d, extinguished %d", m_ignited, m_burnedOut, m_extinguished );
		ImGui::TextWrapped( "Dynamic bodies %d + spawned %d", (int)m_bodies.size(), (int)m_spawnedBodies.size() );
		DrawSystemStats();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new VortexelCourtyard( context );
	}

	b3BodyId m_rotorId;
	float m_rotorSpeed;
	std::vector<b3BodyId> m_bodies;
	int m_nodeCount;
	bool m_campfire;
	float m_campTimer;
	bool m_rain;
	int m_rainRate;
	bool m_embers;
	bool m_clothOn;
	bool m_smokeOn;
	SampleCloth m_gateBanner;
	SampleCloth m_pennant;
	SampleSmokeField m_smoke;
};

static int sampleVortexelCourtyard = RegisterSample( "Vortexel", "Vortexel Courtyard", VortexelCourtyard::Create );
