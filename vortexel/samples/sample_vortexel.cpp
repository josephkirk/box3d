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
#include <stdio.h>
#include <thread>
#include <vector>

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

		{
			std::lock_guard<std::mutex> lock( m_mutex );
			m_task = task;
			m_taskContext = taskContext;
			m_itemCount = itemCount;
			m_range = range;
			m_next.store( 0 );
			m_active = m_workerCount - 1;
			m_generation += 1;
		}
		m_wake.notify_all();

		Drain( 0 );

		std::unique_lock<std::mutex> lock( m_mutex );
		m_done.wait( lock, [this] { return m_active == 0; } );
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
			int32_t start = m_next.fetch_add( m_range );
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
		{
			std::lock_guard<std::mutex> lock( m_mutex );
			m_quit = true;
			m_generation += 1;
		}
		m_wake.notify_all();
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
			{
				std::unique_lock<std::mutex> lock( m_mutex );
				m_wake.wait( lock, [this, seen] { return m_generation != seen; } );
				seen = m_generation;
				if ( m_quit )
				{
					return;
				}
			}

			Drain( workerIndex );

			bool last = false;
			{
				std::lock_guard<std::mutex> lock( m_mutex );
				m_active -= 1;
				last = m_active == 0;
			}
			if ( last )
			{
				m_done.notify_one();
			}
		}
	}

	std::vector<std::thread> m_threads;
	std::mutex m_mutex;
	std::condition_variable m_wake;
	std::condition_variable m_done;
	std::atomic<int32_t> m_next{ 0 };
	b3vTaskFcn* m_task = nullptr;
	void* m_taskContext = nullptr;
	int32_t m_itemCount = 0;
	int32_t m_range = 1;
	int m_active = 0;
	int m_workerCount = 1;
	uint64_t m_generation = 0;
	bool m_quit = false;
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
	}

	void CreateSystem( const b3vSystemDef& def )
	{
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
			PreSystemStep( timeStep );
			b3vSystem_Step( m_system, m_camera->m_pivot, timeStep );
			CountThermalEvents();
			PostSystemStep( timeStep );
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
		float originX, originZ;
		int half;
		SliceGrid( &originX, &originZ, &half );
		float spacing = m_sliceSpacing;
		float maxSpeed = m_sliceMaxSpeed > 0.5f ? m_sliceMaxSpeed : 0.5f;
		for ( int i = -half; i <= half; ++i )
		{
			for ( int j = -half; j <= half; ++j )
			{
				if ( i * i + j * j > half * half )
				{
					continue;
				}

				b3Pos p = { originX + spacing * (float)i, m_sliceHeight, originZ + spacing * (float)j };
				b3Vec3 wind = b3vSystem_SampleWind( m_system, p );
				float speed = b3Length( wind );
				if ( speed < 0.05f )
				{
					continue;
				}

				float t = speed / maxSpeed;
				float length = spacing * 0.9f * ( t < 0.2f ? 0.2f : ( t > 1.0f ? 1.0f : t ) );
				b3Pos tip = b3OffsetPos( p, b3MulSV( length / speed, wind ) );
				DrawArrowEx( p, tip, SpeedColor( t ), 2.5f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM, 0.3f );
			}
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
		bool changed = ImGui::SliderFloat( "Wind speed", &m_windSpeed, 0.0f, maxSpeed, "%.1f m/s" );
		changed = ImGui::SliderFloat( "Wind direction", &m_windAngle, -180.0f, 180.0f, "%.0f deg" ) || changed;
		if ( changed )
		{
			ApplyGlobalWind();
			m_sliceMaxSpeed = 1.6f * m_windSpeed > 4.0f ? 1.6f * m_windSpeed : 4.0f;
		}
		return changed;
	}

	void DrawToolSelector()
	{
		if ( m_toolCount <= 0 )
		{
			return;
		}

		ImGui::SeparatorText( "Click tool (left click; Shift/Ctrl+drag grabs bodies)" );
		for ( int i = 0; i < m_toolCount; ++i )
		{
			if ( i % 2 == 1 )
			{
				ImGui::SameLine( 0.0f, 12.0f );
			}
			ImGui::RadioButton( m_toolNames[i], &m_tool, i );
		}
		ImGui::SliderFloat( "Tool radius", &m_toolRadius, 0.5f, 12.0f, "%.1f m" );
	}

	void DrawFlagToggle( const char* label, uint32_t flag )
	{
		bool value = ( m_drawFlags & flag ) != 0u;
		if ( ImGui::Checkbox( label, &value ) )
		{
			m_drawFlags = value ? ( m_drawFlags | flag ) : ( m_drawFlags & ~flag );
		}
	}

	void DrawSliceToggle( const char* label, uint32_t flag )
	{
		bool value = ( m_sliceFlags & flag ) != 0u;
		if ( ImGui::Checkbox( label, &value ) )
		{
			m_sliceFlags = value ? ( m_sliceFlags | flag ) : ( m_sliceFlags & ~flag );
		}
	}

	void DrawLayerControls( float minSlice, float maxSlice )
	{
		ImGui::SeparatorText( "Layers" );
		ImGui::Checkbox( "Shaded particles", &m_showParticles );
		ImGui::SameLine();
		ImGui::Checkbox( "Fire and grass", &m_showThermal );
		ImGui::SameLine();
		ImGui::Checkbox( "Idle tufts", &m_showGrass );
		ImGui::Checkbox( "Wind slice", &m_showWindSlice );
		ImGui::SameLine();
		ImGui::Checkbox( "Pressure slice", &m_showPressureSlice );
		ImGui::SameLine();
		ImGui::Checkbox( "Dual-mask slice", &m_showMaskSlice );
		ImGui::SliderFloat( "Slice height", &m_sliceHeight, minSlice, maxSlice, "%.2f m" );
		ImGui::SliderFloat( "Slice spacing", &m_sliceSpacing, 0.5f, 3.0f, "%.1f m" );
		DrawFlagToggle( "SDF blocks", B3V_DRAW_GEOMETRY_BLOCKS );
		ImGui::SameLine();
		DrawFlagToggle( "Colliders", B3V_DRAW_COLLIDERS );
		ImGui::SameLine();
		DrawFlagToggle( "Emitters", B3V_DRAW_EMITTERS );
		ImGui::SameLine();
		DrawFlagToggle( "Indoor volumes", B3V_DRAW_INDOOR_VOLUMES );
		ImGui::Checkbox( "Cursor ring and readout", &m_showCursor );
		ImGui::SliderFloat( "Draw radius", &m_drawRadius, 8.0f, 80.0f, "%.0f m" );
	}

	void DrawSystemStats()
	{
		if ( m_system == nullptr )
		{
			ImGui::TextColored( ImVec4( 1.0f, 0.3f, 0.3f, 1.0f ), "b3vSystem creation failed (%.1f MiB requested)",
								(double)m_budget.totalBytes / (double)B3V_MIB );
			return;
		}

		b3vSystemStats stats = b3vSystem_GetStats( m_system );
		double mib = 1.0 / (double)B3V_MIB;
		ImGui::SeparatorText( "Vortexel" );
		ImGui::Text( "Step %.2f ms, memory %.1f MiB", (double)stats.stepMilliseconds,
					 (double)stats.memory.totalBytes * mib );
		ImGui::Text( "Geometry %.1f  Turbulence %.1f  Thermal %.1f  Physics %.1f MiB",
					 (double)stats.memory.geometryBytes * mib, (double)stats.memory.turbulenceBytes * mib,
					 (double)stats.memory.thermalBytes * mib, (double)stats.memory.physicsBytes * mib );
		ImGui::Text( "Blocks %d / %d, queued regions %d, colliders %d", stats.geometry.allocatedBlocks,
					 stats.geometry.blockCapacity, stats.geometry.queuedRegions, stats.geometry.colliderCount );
		ImGui::Text( "Wind cells %d (solid %d), max speed %.1f m/s, residual %.2e", stats.turbulence.cellCount,
					 stats.turbulence.solidCells, (double)stats.turbulence.maxSpeed,
					 (double)stats.turbulence.divergenceResidual );
		ImGui::Text( "Thermal nodes %d, burning %d, burned out %d", stats.thermal.nodeCount, stats.thermal.burningCount,
					 stats.thermal.burnedOutCount );
		ImGui::Text( "Particles %d / %d, resting %d, wake-ups %d", stats.physics.particleCount, m_particleCapacity,
					 stats.physics.restingCount, stats.physics.wakeUps );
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
};

static const char* const kGeometryTools[] = { "Raycast Probe", "Manual Build Brush", "Spawn Debris Burst",
											  "Grab Bodies" };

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
		ImGui::TextUnformatted( "Thin roof rain test (RE:2026 slides 42-45)" );
		if ( ImGui::Checkbox( "Thin-Roof Collider (Hole Prevention)", &m_thinRoof ) )
		{
			BuildSystem();
		}
		ImGui::Checkbox( "Live rain stream", &m_rain );
		ImGui::SameLine();
		ImGui::SetNextItemWidth( 120.0f );
		ImGui::SliderInt( "Drops per step", &m_rainRate, 1, 40 );
		ImGui::Text( "Rain on roof %d, falling through below roof %d", m_roofHeld, m_roofLeaked );

		DrawToolSelector();

		b3vGeometry* geometry = b3vSystem_GetGeometry( m_system );
		if ( geometry != nullptr )
		{
			if ( ImGui::Checkbox( "Manual build (auto build off)", &m_manualBuild ) )
			{
				b3vGeometry_EnableAutoBuild( geometry, m_manualBuild == false );
			}
			if ( ImGui::Button( "Build Around Cursor" ) )
			{
				b3vGeometry_RequestBuild( geometry, LocalCube( ToLocal( CursorOrPivot() ), m_toolRadius ) );
			}
			ImGui::SameLine();
			if ( ImGui::Button( "Clear SDF" ) )
			{
				b3vGeometry_Clear( geometry );
			}
			ImGui::SameLine();
			if ( ImGui::Button( "Debris Burst" ) )
			{
				SpawnDebrisBurst( b3OffsetPos( CursorOrPivot(), { 0.0f, 3.0f, 0.0f } ), 150, 5.0f );
			}
			ImGui::Text( "Build complete: %s", b3vGeometry_IsBuildComplete( geometry ) ? "yes" : "no" );
		}

		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( ImGui::Button( "Clear particles" ) && physics != nullptr )
		{
			b3vPhysics_Clear( physics );
		}

		DrawLayerControls( -4.0f, 14.0f );
		DrawFlagToggle( "SDF surface points", B3V_DRAW_SDF_SURFACE );
		ImGui::SameLine();
		DrawSliceToggle( "Occlusion slice", B3V_DRAW_OCCLUSION );
		ImGui::SameLine();
		DrawFlagToggle( "Build queue", B3V_DRAW_BUILD_QUEUE );

		if ( m_probeValid )
		{
			ImGui::Text( "Probe (%.2f, %.2f, %.2f) normal (%.0f, %.0f, %.0f)", (double)m_probePoint.x,
						 (double)m_probePoint.y, (double)m_probePoint.z, (double)m_probeNormal.x,
						 (double)m_probeNormal.y, (double)m_probeNormal.z );
		}

		DrawSystemStats();
		return true;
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

static const char* const kWindTunnelTools[] = { "Wind Blast (1 s)",		  "Spawn Crate & Leaves", "Toggle Cone Fan",
												"Toggle Cylinder Vortex", "Box Calm Zone",		  "Grab Bodies" };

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
		(void)timeStep;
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
	}

	bool DrawControls() override
	{
		DrawWindControls( 20.0f );

		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr && ImGui::Checkbox( "Simulation (off = fallback)", &m_simulation ) )
		{
			b3vTurbulence_EnableSimulation( turbulence, m_simulation );
		}

		ImGui::Checkbox( "Flow tracers", &m_tracers );
		ImGui::SameLine();
		ImGui::SetNextItemWidth( 120.0f );
		ImGui::SliderInt( "Per step", &m_tracerRate, 1, 24 );

		if ( ImGui::Button( "Cone Fan" ) )
		{
			ToggleEmitter( &m_fan, FanDef( b3OffsetPos( b3Pos_zero, b3Add( b3MulSV( -24.0f, WindDirection() ),
																		   { 0.0f, 2.0f, 0.0f } ) ) ) );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Cylinder Vortex" ) )
		{
			ToggleEmitter( &m_vortex, VortexDef( { 0.0f, 4.0f, 0.0f } ) );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Box Calm Zone" ) )
		{
			ToggleEmitter( &m_calm, CalmDef( { -10.0f, 2.0f, 0.0f }, 4.5f ) );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Clear" ) )
		{
			ClearPresets();
		}

		DrawToolSelector();
		DrawLayerControls( 0.0f, 12.0f );
		DrawSliceToggle( "Engine injection mask", B3V_DRAW_INJECTION_MASK );

		if ( m_system != nullptr )
		{
			b3Vec3 wind = b3vSystem_SampleWind( m_system, b3OffsetPos( CursorOrPivot(), { 0.0f, 0.5f, 0.0f } ) );
			ImGui::Text( "Wind at cursor (%.1f, %.1f, %.1f)", (double)wind.x, (double)wind.y, (double)wind.z );
			ImGui::Text( "Dynamic bodies %d + spawned %d", (int)m_bodies.size(), (int)m_spawnedBodies.size() );
		}

		DrawSystemStats();
		return true;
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
};

static int sampleVortexelWindTunnel = RegisterSample( "Vortexel", "Wind Tunnel", VortexelWindTunnel::Create );

static const char* const kGrassFireTools[] = {
	"Ignite", "Extinguish", "Wind Gust", "Sword Sweep at Cursor", "Spawn Leaves & Debris", "Grab Bodies" };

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
	}

	bool DrawControls() override
	{
		ImGui::TextUnformatted( "Keys: B debris  L leaves  S sword  E extinguish at cursor" );
		DrawWindControls( 15.0f );

		if ( ImGui::Button( "Ignite at cursor" ) )
		{
			AddHeatSource( b3v_heatForcedIgnite, CursorOrPivot(), 1.5f, 1.0f, 0.25f );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Extinguish (E)" ) )
		{
			AddHeatSource( b3v_heatForcedExtinguish, CursorOrPivot(), 4.0f, 1.0f, 0.25f );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Wind gust" ) )
		{
			CreateBlast( b3OffsetPos( CursorOrPivot(), { 0.0f, 0.5f, 0.0f } ), 6.0f, 16.0f, 1.0f );
		}

		if ( ImGui::Button( "Debris (B)" ) )
		{
			SpawnDebris( CursorOrPivot() );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Leaves (L)" ) )
		{
			SpawnLeaves( CursorOrPivot() );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Sword (S)" ) )
		{
			StartSwordSweep();
		}

		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( ImGui::Button( "Regrow grass" ) && thermal != nullptr )
		{
			for ( int i = 0; i < m_nodeCount; ++i )
			{
				b3vThermal_ResetNode( thermal, i );
			}
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Reset particles" ) && physics != nullptr )
		{
			b3vPhysics_Clear( physics );
			SpawnPebbles();
			SpawnRestingLeaves( 1200 );
		}

		ImGui::Checkbox( "Fire embers", &m_embers );
		ImGui::SameLine();
		ImGui::SetNextItemWidth( 120.0f );
		ImGui::SliderInt( "Max per step", &m_emberRate, 1, 64 );
		ImGui::Checkbox( "Thermal Updraft Plumes", &m_updraft );
		ImGui::SameLine();
		ImGui::Text( "(%d active)", m_updraft ? m_plumeCount : 0 );

		DrawToolSelector();
		DrawLayerControls( -4.0f, 10.0f );
		DrawFlagToggle( "Engine thermal nodes", B3V_DRAW_THERMAL_NODES );
		ImGui::SameLine();
		DrawFlagToggle( "Thermal links", B3V_DRAW_THERMAL_LINKS );
		ImGui::SameLine();
		DrawFlagToggle( "Particle contacts", B3V_DRAW_PARTICLE_CONTACTS );

		ImGui::Text( "Thermal events this step %d, burning nodes %d", m_lastEventCount, (int)m_burning.size() );
		ImGui::Text( "Ignited %d, burned out %d, extinguished %d", m_ignited, m_burnedOut, m_extinguished );
		ImGui::Text( "Grass nodes %d", m_nodeCount );

		DrawSystemStats();
		return true;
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
};

static int sampleVortexelGrassFire = RegisterSample( "Vortexel", "Grass Fire and Debris", VortexelGrassFire::Create );

static const char* const kCourtyardTools[] = { "Fireball",	  "Wind Gust",	 "Water Extinguish", "Drop Crate + Debris",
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
	}

	bool DrawControls() override
	{
		ImGui::TextUnformatted( "Courtyard: wind, fire, rain, leaves and bodies at once" );
		DrawWindControls( 15.0f );

		ImGui::Checkbox( "Campfire lit", &m_campfire );
		ImGui::SameLine();
		ImGui::Checkbox( "Embers", &m_embers );
		ImGui::SameLine();
		ImGui::Checkbox( "Updraft plumes", &m_updraft );
		ImGui::Checkbox( "Rain on the thin roof", &m_rain );
		ImGui::SameLine();
		ImGui::SetNextItemWidth( 120.0f );
		ImGui::SliderInt( "Drops", &m_rainRate, 1, 30 );
		ImGui::SliderFloat( "Windmill speed", &m_rotorSpeed, -4.0f, 4.0f, "%.1f rad/s" );

		b3vThermal* thermal = b3vSystem_GetThermal( m_system );
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( ImGui::Button( "Regrow grass" ) && thermal != nullptr )
		{
			for ( int i = 0; i < m_nodeCount; ++i )
			{
				b3vThermal_ResetNode( thermal, i );
			}
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Reset leaves" ) && physics != nullptr )
		{
			b3vPhysics_Clear( physics );
			SpawnLeafDrifts();
		}

		DrawToolSelector();
		DrawLayerControls( 0.0f, 6.0f );

		ImGui::Text( "Grass nodes %d, burning %d | ignited %d, burned out %d, extinguished %d", m_nodeCount,
					 (int)m_burning.size(), m_ignited, m_burnedOut, m_extinguished );
		ImGui::Text( "Dynamic bodies %d + spawned %d", (int)m_bodies.size(), (int)m_spawnedBodies.size() );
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
};

static int sampleVortexelCourtyard = RegisterSample( "Vortexel", "Vortexel Courtyard", VortexelCourtyard::Create );
