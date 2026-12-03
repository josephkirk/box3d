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

constexpr uint64_t kThinCategory = 0x0004u;
constexpr uint64_t kDefaultCategory = 0x0001u;

struct VortexelDrawContext
{
	bool slice = false;
	float sliceY = 0.0f;
	float sliceHalfThickness = 0.5f;
};

static Vec4 HexToColor( uint32_t color )
{
	float k = 1.0f / 255.0f;
	float r = SrgbToLinear( (float)( ( color >> 16 ) & 0xFFu ) * k );
	float g = SrgbToLinear( (float)( ( color >> 8 ) & 0xFFu ) * k );
	float b = SrgbToLinear( (float)( color & 0xFFu ) * k );
	return MakeVec4( r, g, b, 1.0f );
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
		DrawLine( p1, p2, HexToColor( color ) );
	}
}

static void AdapterPoint( b3Pos p, float size, uint32_t color, void* context )
{
	if ( InSlice( static_cast<const VortexelDrawContext*>( context ), p ) )
	{
		DrawPoint( p, size, HexToColor( color ) );
	}
}

static void AdapterArrow( b3Pos from, b3Pos to, uint32_t color, void* context )
{
	if ( InSlice( static_cast<const VortexelDrawContext*>( context ), from ) )
	{
		DrawArrow( from, to, HexToColor( color ) );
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
		DrawLine( corners[edges[i][0]], corners[edges[i][1]], c );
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

static b3AABB LocalCube( b3Vec3 center, float halfExtent )
{
	b3Vec3 extent = { halfExtent, halfExtent, halfExtent };
	b3AABB box;
	box.lowerBound = b3Sub( center, extent );
	box.upperBound = b3Add( center, extent );
	return box;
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
		m_drawRadius = 40.0f;
		m_sliceFlags = 0;
		m_cursorValid = false;
		m_cursorPoint = b3Pos_zero;
		m_cursorNormal = b3Vec3_axisY;
	}

	~VortexelSample() override
	{
		DestroySystem();
	}

	void DestroySystem()
	{
		b3vSystem_Destroy( m_system );
		m_system = nullptr;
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
		if ( timeStep > 0.0f )
		{
			PreSystemStep( timeStep );
			b3vSystem_Step( m_system, m_camera->m_pivot, timeStep );
			PostSystemStep( timeStep );
		}
	}

	void Render() override
	{
		Sample::Render();
		if ( m_system == nullptr )
		{
			return;
		}

		VortexelDrawContext full;
		b3vDebugDraw draw = MakeDebugDraw( &full, m_camera->m_pivot, m_drawRadius, m_drawFlags );
		b3vSystem_Draw( m_system, &draw );

		if ( m_sliceFlags != 0 )
		{
			VortexelDrawContext slice;
			slice.slice = true;
			slice.sliceY = m_sliceHeight;
			slice.sliceHalfThickness = m_sliceHalfThickness;
			b3vDebugDraw sliceDraw = MakeDebugDraw( &slice, m_camera->m_pivot, m_drawRadius, m_sliceFlags );
			sliceDraw.maxPrimitives = 200000;
			b3vSystem_Draw( m_system, &sliceDraw );
		}

		RenderExtras();
	}

	virtual void RenderExtras()
	{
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

		b3vRayHit hit = b3vSystem_Raycast( m_system, ray.origin, ray.translation );
		if ( hit.hit )
		{
			*point = b3vToWorld( b3vSystem_GetAnchor( m_system ), hit.point );
			*normal = hit.normal;
			return true;
		}
		return false;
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
		ImGui::Separator();
		ImGui::Text( "Vortexel step %.2f ms, memory %.1f MiB", (double)stats.stepMilliseconds,
					 (double)stats.memory.totalBytes * mib );
		ImGui::Text( "Geometry %.1f  Turbulence %.1f  Thermal %.1f  Physics %.1f MiB",
					 (double)stats.memory.geometryBytes * mib, (double)stats.memory.turbulenceBytes * mib,
					 (double)stats.memory.thermalBytes * mib, (double)stats.memory.physicsBytes * mib );
		ImGui::Text( "Blocks %d / %d, queued regions %d", stats.geometry.allocatedBlocks, stats.geometry.blockCapacity,
					 stats.geometry.queuedRegions );
		ImGui::Text( "Regions %d, triangles %d per frame, colliders %d", stats.geometry.regionsProcessed,
					 stats.geometry.trianglesProcessed, stats.geometry.colliderCount );
		ImGui::Text( "Wind cells %d (solid %d), max speed %.1f m/s, residual %.2e", stats.turbulence.cellCount,
					 stats.turbulence.solidCells, (double)stats.turbulence.maxSpeed,
					 (double)stats.turbulence.divergenceResidual );
		ImGui::Text( "Thermal nodes %d, burning %d, burned out %d", stats.thermal.nodeCount, stats.thermal.burningCount,
					 stats.thermal.burnedOutCount );
		ImGui::Text( "Particles %d, resting %d, wake-ups %d", stats.physics.particleCount, stats.physics.restingCount,
					 stats.physics.wakeUps );
	}

	VortexelTaskPool m_pool;
	b3vSystem* m_system;
	b3vMemoryBudget m_budget;
	uint32_t m_drawFlags;
	uint32_t m_sliceFlags;
	float m_drawRadius;
	float m_sliceHeight = 1.0f;
	float m_sliceHalfThickness = 0.5f;
	bool m_cursorValid;
	b3Pos m_cursorPoint;
	b3Vec3 m_cursorNormal;
};

class VortexelGeometrySdf : public VortexelSample
{
public:
	explicit VortexelGeometrySdf( SampleContext* context )
		: VortexelSample( context )
	{
		if ( m_context->restart == false )
		{
			m_camera->SetView( 30.0f, 30.0f, 45.0f, { 0.0f, 2.0f, 0.0f } );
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
		AddBox( cityId, { 2.5f, 3.0f, 3.5f }, { 9.0f, 2.0f, 4.0f }, &shapeDef );

		b3ShapeDef thinDef = shapeDef;
		thinDef.filter.categoryBits = kThinCategory;
		AddBox( cityId, { 3.5f, 0.05f, 4.0f }, { 9.0f, 5.3f, 4.0f }, &thinDef );

		m_torus = b3CreateTorusMesh( 32, 16, 3.0f, 0.75f );
		b3BodyId torusId = CreateStaticBody( m_worldId, { -6.0f, 3.0f, 7.0f } );
		b3CreateMeshShape( torusId, &shapeDef, m_torus, b3Vec3_one );

		b3vSystemDef def = MakeSystemDef( m_worldId );
		def.bridge.thinCategoryBits = kThinCategory;
		CreateSystem( def );

		m_drawFlags = B3V_DRAW_GEOMETRY_BLOCKS | B3V_DRAW_COLLIDERS | B3V_DRAW_BUILD_QUEUE;
		m_sliceHeight = 1.0f;
		m_sliceHalfThickness = 0.13f;
		m_manualBuild = false;
		m_hitValid = false;
		m_hitPoint = b3Pos_zero;
		m_hitNormal = b3Vec3_axisY;
		m_buildHalfExtent = 8.0f;
	}

	~VortexelGeometrySdf() override
	{
		DestroySystem();
		b3DestroyMesh( m_torus );
		b3DestroyHeightField( m_heightField );
	}

	void MouseDown( b3Vec2 p, int button, int modifiers ) override
	{
		if ( button == MOUSE_LEFT && modifiers == 0 && m_system != nullptr )
		{
			PickRay ray = m_camera->BuildPickRay( p.x, p.y );
			b3vRayHit hit = b3vSystem_Raycast( m_system, ray.origin, ray.translation );
			m_hitValid = hit.hit;
			if ( hit.hit )
			{
				m_hitPoint = b3vToWorld( b3vSystem_GetAnchor( m_system ), hit.point );
				m_hitNormal = hit.normal;
			}
		}

		Sample::MouseDown( p, button, modifiers );
	}

	void RenderExtras() override
	{
		if ( m_hitValid )
		{
			DrawPoint( m_hitPoint, 10.0f, HexToColor( 0xFFFF00u ) );
			DrawArrow( m_hitPoint, b3OffsetPos( m_hitPoint, b3MulSV( 1.5f, m_hitNormal ) ), HexToColor( 0x00FFFFu ) );
		}

		if ( m_manualBuild && m_cursorValid )
		{
			b3Vec3 extent = { m_buildHalfExtent, m_buildHalfExtent, m_buildHalfExtent };
			b3Pos lower = b3OffsetPos( m_cursorPoint, b3Neg( extent ) );
			b3Pos upper = b3OffsetPos( m_cursorPoint, extent );
			DrawAabb( { (float)lower.x, (float)lower.y, (float)lower.z },
					  { (float)upper.x, (float)upper.y, (float)upper.z }, HexToColor( 0x80FF80u ) );
		}
	}

	bool DrawControls() override
	{
		ImGui::TextUnformatted( "Click: raycast the occlusion grid" );
		DrawFlagToggle( "Blocks", B3V_DRAW_GEOMETRY_BLOCKS );
		DrawFlagToggle( "SDF surface points", B3V_DRAW_SDF_SURFACE );
		DrawSliceToggle( "Occlusion slice", B3V_DRAW_OCCLUSION );
		ImGui::SliderFloat( "Slice height", &m_sliceHeight, -4.0f, 14.0f, "%.2f m" );
		DrawFlagToggle( "Colliders", B3V_DRAW_COLLIDERS );
		DrawFlagToggle( "Build queue", B3V_DRAW_BUILD_QUEUE );
		ImGui::SliderFloat( "Draw radius", &m_drawRadius, 8.0f, 80.0f, "%.0f m" );

		b3vGeometry* geometry = b3vSystem_GetGeometry( m_system );
		if ( geometry != nullptr )
		{
			if ( ImGui::Checkbox( "Manual build", &m_manualBuild ) )
			{
				b3vGeometry_EnableAutoBuild( geometry, m_manualBuild == false );
			}

			ImGui::SliderFloat( "Build half extent", &m_buildHalfExtent, 2.0f, 24.0f, "%.0f m" );
			if ( ImGui::Button( "Build Around Cursor" ) )
			{
				b3vGeometry_RequestBuild( geometry, LocalCube( ToLocal( CursorOrPivot() ), m_buildHalfExtent ) );
			}
			ImGui::SameLine();
			if ( ImGui::Button( "Clear" ) )
			{
				b3vGeometry_Clear( geometry );
			}

			ImGui::Text( "Build complete: %s", b3vGeometry_IsBuildComplete( geometry ) ? "yes" : "no" );
		}

		if ( m_hitValid )
		{
			ImGui::Text( "Hit (%.2f, %.2f, %.2f) normal (%.0f, %.0f, %.0f)", (double)m_hitPoint.x, (double)m_hitPoint.y,
						 (double)m_hitPoint.z, (double)m_hitNormal.x, (double)m_hitNormal.y, (double)m_hitNormal.z );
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
	bool m_manualBuild;
	bool m_hitValid;
	b3Pos m_hitPoint;
	b3Vec3 m_hitNormal;
	float m_buildHalfExtent;
};

static int sampleVortexelGeometrySdf = RegisterSample( "Vortexel", "Geometry SDF", VortexelGeometrySdf::Create );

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

		b3BodyDef paddleDef = b3DefaultBodyDef();
		paddleDef.type = b3_kinematicBody;
		paddleDef.position = { -4.0f, 2.0f, 0.0f };
		paddleDef.angularVelocity = { 0.0f, 1.2f, 0.0f };
		m_paddleId = b3CreateBody( m_worldId, &paddleDef );
		b3BoxHull paddle = b3MakeBoxHull( 4.0f, 1.5f, 0.2f );
		b3CreateHullShape( m_paddleId, &shapeDef, &paddle.base );

		b3ShapeDef boxDef = shapeDef;
		boxDef.density = 4.0f;
		b3BoxHull crate = b3MakeBoxHull( 0.4f, 0.4f, 0.4f );
		for ( int i = 0; i < 12; ++i )
		{
			b3BodyDef bodyDef = b3DefaultBodyDef();
			bodyDef.type = b3_dynamicBody;
			bodyDef.position = { -20.0f + 3.0f * (float)i, 0.5f, ( i % 2 == 0 ) ? -2.0f : 2.0f };
			b3BodyId bodyId = b3CreateBody( m_worldId, &bodyDef );
			b3CreateHullShape( bodyId, &boxDef, &crate.base );
		}

		b3vSystemDef def = MakeSystemDef( m_worldId );
		def.applyWindToBodies = true;
		def.windBodyRadius = 32.0f;
		def.turbulence.globalWind = { 8.0f, 0.0f, 0.0f };
		def.bridge.windDrag = 1.0f;
		def.bridge.windMaxSpeed = 20.0f;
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

		m_windAngle = 0.0f;
		m_windSpeed = 8.0f;
		m_simulation = true;
		m_drawFlags = B3V_DRAW_EMITTERS | B3V_DRAW_INDOOR_VOLUMES | B3V_DRAW_COLLIDERS;
		m_sliceFlags = B3V_DRAW_WIND_FIELD;
		m_sliceHeight = 1.5f;
		m_sliceHalfThickness = 0.5f;
		m_preset = b3v_nullEmitterId;
	}

	~VortexelWindTunnel() override
	{
		DestroySystem();
	}

	void ApplyGlobalWind()
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr )
		{
			float radians = m_windAngle * ( B3_PI / 180.0f );
			b3Vec3 wind = { m_windSpeed * cosf( radians ), 0.0f, m_windSpeed * sinf( radians ) };
			b3vTurbulence_SetGlobalWind( turbulence, wind );
		}
	}

	void SetPreset( int preset )
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence == nullptr )
		{
			return;
		}

		if ( b3vTurbulence_IsEmitterValid( turbulence, m_preset ) )
		{
			b3vTurbulence_DestroyEmitter( turbulence, m_preset );
		}
		m_preset = b3v_nullEmitterId;

		b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
		if ( preset == 0 )
		{
			def.shape = b3v_windCone;
			def.position = { -24.0f, 2.0f, 0.0f };
			def.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, -0.5f * B3_PI );
			def.radius = 5.0f;
			def.halfExtents = { 5.0f, 18.0f, 5.0f };
			def.axialSpeed = 14.0f;
			def.radialSpeed = 0.0f;
		}
		else if ( preset == 1 )
		{
			def.shape = b3v_windCylinder;
			def.position = { 0.0f, 4.0f, 0.0f };
			def.radius = 5.0f;
			def.halfExtents = { 5.0f, 4.0f, 5.0f };
			def.axialSpeed = 3.0f;
			def.radialSpeed = -2.0f;
			def.swirlSpeed = 10.0f;
		}
		else if ( preset == 2 )
		{
			def.shape = b3v_windBox;
			def.position = { -10.0f, 2.0f, 0.0f };
			def.halfExtents = { 4.0f, 3.0f, 5.0f };
			def.radialSpeed = 0.0f;
			def.flags = B3V_EMITTER_ACTIVE | B3V_EMITTER_CALM_ZONE;
		}
		else
		{
			return;
		}

		m_preset = b3vTurbulence_CreateEmitter( turbulence, &def );
	}

	void MouseDown( b3Vec2 p, int button, int modifiers ) override
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( button == MOUSE_LEFT && modifiers == 0 && turbulence != nullptr )
		{
			b3Pos point;
			b3Vec3 normal;
			if ( CastWorld( p, &point, &normal ) )
			{
				b3vWindEmitterDef def = b3vDefaultWindEmitterDef();
				def.shape = b3v_windSphere;
				def.position = b3OffsetPos( point, b3MulSV( 0.5f, normal ) );
				def.radius = 6.0f;
				def.radialSpeed = 18.0f;
				def.lifetime = 1.0f;
				(void)b3vTurbulence_CreateEmitter( turbulence, &def );
				return;
			}
		}

		Sample::MouseDown( p, button, modifiers );
	}

	bool DrawControls() override
	{
		ImGui::TextUnformatted( "Click: 1 s sphere blast emitter" );
		bool changed = ImGui::SliderFloat( "Wind direction", &m_windAngle, -180.0f, 180.0f, "%.0f deg" );
		changed = ImGui::SliderFloat( "Wind speed", &m_windSpeed, 0.0f, 20.0f, "%.1f m/s" ) || changed;
		if ( changed )
		{
			ApplyGlobalWind();
		}

		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr && ImGui::Checkbox( "Simulation (off = fallback)", &m_simulation ) )
		{
			b3vTurbulence_EnableSimulation( turbulence, m_simulation );
		}

		if ( ImGui::Button( "Cone Fan" ) )
		{
			SetPreset( 0 );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Cylinder Vortex" ) )
		{
			SetPreset( 1 );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Box Calm Zone" ) )
		{
			SetPreset( 2 );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "None" ) )
		{
			SetPreset( -1 );
		}

		DrawSliceToggle( "Wind arrows on slice", B3V_DRAW_WIND_FIELD );
		DrawSliceToggle( "Pressure (red +, green -)", B3V_DRAW_PRESSURE );
		DrawSliceToggle( "Injection mask", B3V_DRAW_INJECTION_MASK );
		ImGui::SliderFloat( "Slice height", &m_sliceHeight, 0.0f, 12.0f, "%.1f m" );
		DrawFlagToggle( "Emitters", B3V_DRAW_EMITTERS );
		DrawFlagToggle( "Indoor volumes", B3V_DRAW_INDOOR_VOLUMES );
		DrawFlagToggle( "Colliders", B3V_DRAW_COLLIDERS );
		ImGui::SliderFloat( "Draw radius", &m_drawRadius, 8.0f, 60.0f, "%.0f m" );

		if ( m_system != nullptr )
		{
			b3Vec3 wind = b3vSystem_SampleWind( m_system, CursorOrPivot() );
			ImGui::Text( "Wind at cursor (%.1f, %.1f, %.1f)", (double)wind.x, (double)wind.y, (double)wind.z );
		}

		DrawSystemStats();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new VortexelWindTunnel( context );
	}

	b3BodyId m_paddleId;
	b3vWindEmitterId m_preset;
	float m_windAngle;
	float m_windSpeed;
	bool m_simulation;
};

static int sampleVortexelWindTunnel = RegisterSample( "Vortexel", "Wind Tunnel", VortexelWindTunnel::Create );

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
			m_camera->SetView( 30.0f, 35.0f, 60.0f, { 0.0f, 3.0f, 0.0f } );
		}

		m_random = 0x9E3779B9u;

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

		b3vSystemDef def = MakeSystemDef( m_worldId );
		def.turbulence.globalWind = { 3.0f, 0.0f, 0.0f };
		CreateSystem( def );

		m_windSpeed = 3.0f;
		m_windAngle = 0.0f;
		m_nodeCount = 0;
		m_ignited = 0;
		m_burnedOut = 0;
		m_extinguished = 0;
		m_lastEventCount = 0;
		m_drawFlags = B3V_DRAW_THERMAL_NODES | B3V_DRAW_PARTICLES | B3V_DRAW_COLLIDERS;
		m_sliceFlags = 0;
		m_sliceHeight = 2.0f;
		m_drawRadius = 45.0f;

		PopulateNodes();
		AddParticleShapes();
		SpawnPebbles();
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

	void AddParticleShapes()
	{
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		m_debrisShapes[0] = m_debrisShapes[1] = m_debrisShapes[2] = m_debrisShapes[3] = -1;
		m_leafShape = -1;
		m_pebbleShape = -1;
		if ( physics == nullptr )
		{
			return;
		}

		b3vParticleShape tetra = b3vMakeTetraShape( 0.25f );
		b3vParticleShape box = b3vMakeBoxShape( { 0.2f, 0.12f, 0.1f } );
		b3vParticleShape rock = b3vMakeRockShape( 0.22f, 7u );
		b3vParticleShape prism = b3vMakeTriPrismShape( 0.2f, 0.12f );
		b3vParticleShape leaf = b3vMakeLeafQuadShape( 0.12f, 0.2f, 0.01f );
		b3vParticleShape pebble = b3vMakeRockShape( 0.09f, 11u );
		m_debrisShapes[0] = b3vPhysics_AddShape( physics, &tetra );
		m_debrisShapes[1] = b3vPhysics_AddShape( physics, &box );
		m_debrisShapes[2] = b3vPhysics_AddShape( physics, &rock );
		m_debrisShapes[3] = b3vPhysics_AddShape( physics, &prism );
		m_leafShape = b3vPhysics_AddShape( physics, &leaf );
		m_pebbleShape = b3vPhysics_AddShape( physics, &pebble );
	}

	void SpawnPebbles()
	{
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics == nullptr || m_pebbleShape < 0 )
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
			def = b3vDefaultParticleDef();
			def.position = { x, TerrainHeight( x, z ) + 0.25f, z };
			def.rotation = RandomRotation( &m_random );
			def.shapeIndex = m_pebbleShape;
		}
		(void)b3vPhysics_Spawn( physics, defs.data(), (int32_t)defs.size() );
	}

	void SpawnDebris()
	{
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics == nullptr || m_debrisShapes[0] < 0 )
		{
			return;
		}

		b3Pos center = CursorOrPivot();
		std::vector<b3vParticleDef> defs( 500 );
		for ( size_t i = 0; i < defs.size(); ++i )
		{
			b3vParticleDef& def = defs[i];
			def = b3vDefaultParticleDef();
			b3Vec3 offset = { RandomRange( &m_random, -5.0f, 5.0f ), RandomRange( &m_random, 4.0f, 10.0f ),
							  RandomRange( &m_random, -5.0f, 5.0f ) };
			def.position = b3OffsetPos( center, offset );
			def.rotation = RandomRotation( &m_random );
			def.angularVelocity = { RandomRange( &m_random, -4.0f, 4.0f ), RandomRange( &m_random, -4.0f, 4.0f ),
									RandomRange( &m_random, -4.0f, 4.0f ) };
			def.shapeIndex = m_debrisShapes[i % 4];
		}
		(void)b3vPhysics_Spawn( physics, defs.data(), (int32_t)defs.size() );
	}

	void SpawnLeaves()
	{
		b3vPhysics* physics = b3vSystem_GetPhysics( m_system );
		if ( physics == nullptr || m_leafShape < 0 )
		{
			return;
		}

		b3Pos center = CursorOrPivot();
		std::vector<b3vParticleDef> defs( 300 );
		for ( b3vParticleDef& def : defs )
		{
			float x = (float)center.x + RandomRange( &m_random, -6.0f, 6.0f );
			float z = (float)center.z + RandomRange( &m_random, -6.0f, 6.0f );
			def = b3vDefaultParticleDef();
			def.position = { x, TerrainHeight( x, z ) + RandomRange( &m_random, 0.3f, 1.5f ), z };
			def.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisY, RandomRange( &m_random, 0.0f, 2.0f * B3_PI ) );
			def.shapeIndex = m_leafShape;
		}
		(void)b3vPhysics_Spawn( physics, defs.data(), (int32_t)defs.size() );
	}

	void AddHeatSource( b3vHeatSourceType type, b3Pos position, float radius )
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
		def.rate = 1.0f;
		def.lifetime = 0.25f;
		(void)b3vThermal_AddHeatSource( thermal, &def );
	}

	void StartSwordSweep()
	{
		m_swordTime = 0.85f;
	}

	void ApplyGlobalWind()
	{
		b3vTurbulence* turbulence = b3vSystem_GetTurbulence( m_system );
		if ( turbulence != nullptr )
		{
			float radians = m_windAngle * ( B3_PI / 180.0f );
			b3vTurbulence_SetGlobalWind( turbulence,
										 { m_windSpeed * cosf( radians ), 0.0f, m_windSpeed * sinf( radians ) } );
		}
	}

	void MouseDown( b3Vec2 p, int button, int modifiers ) override
	{
		if ( button == MOUSE_LEFT && modifiers == 0 )
		{
			b3Pos point;
			b3Vec3 normal;
			if ( CastWorld( p, &point, &normal ) )
			{
				AddHeatSource( b3v_heatForcedIgnite, point, 1.5f );
				return;
			}
		}

		Sample::MouseDown( p, button, modifiers );
	}

	void Keyboard( int key, int action, int modifiers ) override
	{
		if ( action != ACTION_PRESS || modifiers != 0 )
		{
			return;
		}

		if ( key == (int)SAPP_KEYCODE_E )
		{
			AddHeatSource( b3v_heatForcedExtinguish, CursorOrPivot(), 4.0f );
		}
		else if ( key == KEY_B )
		{
			SpawnDebris();
		}
		else if ( key == KEY_L )
		{
			SpawnLeaves();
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
		(void)timeStep;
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

	void RenderExtras() override
	{
		if ( m_cursorValid )
		{
			DrawPoint( m_cursorPoint, 6.0f, HexToColor( 0xFFFFFFu ) );
		}
	}

	bool DrawControls() override
	{
		ImGui::TextUnformatted( "Click: ignite   E: extinguish at cursor" );
		ImGui::TextUnformatted( "B: 500 debris   L: 300 leaves   S: sword sweep" );
		bool changed = ImGui::SliderFloat( "Wind speed", &m_windSpeed, 0.0f, 15.0f, "%.1f m/s" );
		changed = ImGui::SliderFloat( "Wind direction", &m_windAngle, -180.0f, 180.0f, "%.0f deg" ) || changed;
		if ( changed )
		{
			ApplyGlobalWind();
		}

		if ( ImGui::Button( "Ignite at cursor" ) )
		{
			AddHeatSource( b3v_heatForcedIgnite, CursorOrPivot(), 1.5f );
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Extinguish (E)" ) )
		{
			AddHeatSource( b3v_heatForcedExtinguish, CursorOrPivot(), 4.0f );
		}

		if ( ImGui::Button( "Debris (B)" ) )
		{
			SpawnDebris();
		}
		ImGui::SameLine();
		if ( ImGui::Button( "Leaves (L)" ) )
		{
			SpawnLeaves();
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
		if ( ImGui::Button( "Clear particles" ) && physics != nullptr )
		{
			b3vPhysics_Clear( physics );
			SpawnPebbles();
		}

		DrawFlagToggle( "Thermal nodes and flame tilt", B3V_DRAW_THERMAL_NODES );
		DrawFlagToggle( "Thermal links", B3V_DRAW_THERMAL_LINKS );
		DrawFlagToggle( "Particles", B3V_DRAW_PARTICLES );
		DrawFlagToggle( "Particle contacts", B3V_DRAW_PARTICLE_CONTACTS );
		DrawFlagToggle( "Colliders", B3V_DRAW_COLLIDERS );
		DrawSliceToggle( "Wind arrows on slice", B3V_DRAW_WIND_FIELD );
		ImGui::SliderFloat( "Slice height", &m_sliceHeight, -4.0f, 10.0f, "%.1f m" );
		ImGui::SliderFloat( "Draw radius", &m_drawRadius, 8.0f, 80.0f, "%.0f m" );

		ImGui::Text( "Thermal events this step %d", m_lastEventCount );
		ImGui::Text( "Ignited %d, burned out %d, extinguished %d", m_ignited, m_burnedOut, m_extinguished );
		ImGui::Text( "Grass nodes %d", m_nodeCount );

		DrawSystemStats();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new VortexelGrassFire( context );
	}

	uint32_t m_random;
	b3HeightFieldData* m_heightField;
	std::vector<b3HullData*> m_rocks;
	b3BodyId m_swordId;
	b3Pos m_swordPivot;
	float m_swordTime;
	float m_windSpeed;
	float m_windAngle;
	int32_t m_debrisShapes[4];
	int32_t m_leafShape;
	int32_t m_pebbleShape;
	int m_nodeCount;
	int m_ignited;
	int m_burnedOut;
	int m_extinguished;
	int m_lastEventCount;
};

static int sampleVortexelGrassFire = RegisterSample( "Vortexel", "Grass Fire and Debris", VortexelGrassFire::Create );
