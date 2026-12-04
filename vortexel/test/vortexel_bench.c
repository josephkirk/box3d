// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel.h"
#include "vortexel_test_helpers.h"

#include "box3d/base.h"
#include "box3d/math_functions.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined( _WIN32 )
#define WIN32_LEAN_AND_MEAN
#if defined( _MSC_VER )
#pragma warning( push, 0 )
#endif
#include <windows.h>
#if defined( _MSC_VER )
#pragma warning( pop )
#endif
#else
#include <pthread.h>
#endif

#define BENCH_MAX_WORKERS 8

typedef struct BenchPool
{
	int32_t workerCount;
	volatile int64_t nextIndex;
	volatile int64_t activeWorkers;
	volatile int64_t sleeping;
	volatile int64_t generation;
	volatile int64_t quit;
	b3vTaskFcn* task;
	void* taskContext;
	int32_t itemCount;
	int32_t range;
#if defined( _WIN32 )
	HANDLE threads[BENCH_MAX_WORKERS - 1];
	CRITICAL_SECTION mutex;
	CONDITION_VARIABLE wake;
	CONDITION_VARIABLE done;
#else
	pthread_t threads[BENCH_MAX_WORKERS - 1];
	pthread_mutex_t mutex;
	pthread_cond_t wake;
	pthread_cond_t done;
#endif
} BenchPool;

static void BenchDrain( BenchPool* pool, int32_t workerIndex )
{
	for ( ;; )
	{
#if defined( _WIN32 )
		int64_t start = InterlockedExchangeAdd64( &pool->nextIndex, (int64_t)pool->range );
#else
		int64_t start = __atomic_fetch_add( &pool->nextIndex, (int64_t)pool->range, __ATOMIC_RELAXED );
#endif
		if ( start >= (int64_t)pool->itemCount )
		{
			return;
		}
		int32_t s = (int32_t)start;
		int32_t remain = pool->itemCount - s;
		int32_t end = remain > pool->range ? s + pool->range : pool->itemCount;
		pool->task( s, end, workerIndex, pool->taskContext );
	}
}

typedef struct BenchWorkerArg
{
	BenchPool* pool;
	int32_t workerIndex;
} BenchWorkerArg;

static BenchWorkerArg s_workerArgs[BENCH_MAX_WORKERS];

#if defined( _WIN32 )
static DWORD WINAPI BenchWorkerMain( LPVOID raw )
#else
static void* BenchWorkerMain( void* raw )
#endif
{
	BenchWorkerArg* arg = (BenchWorkerArg*)raw;
	BenchPool* pool = arg->pool;
	int32_t workerIndex = arg->workerIndex;
	int64_t seen = 0;

	for ( ;; )
	{
#if defined( _WIN32 )
		int64_t gen = InterlockedOr64( &pool->generation, 0 );
		if ( gen == seen )
		{
			for ( int32_t spin = 0; spin < 4000; ++spin )
			{
				YieldProcessor();
				gen = InterlockedOr64( &pool->generation, 0 );
				if ( gen != seen || InterlockedOr64( &pool->quit, 0 ) != 0 )
				{
					break;
				}
			}
			if ( gen == seen && InterlockedOr64( &pool->quit, 0 ) == 0 )
			{
				InterlockedIncrement64( &pool->sleeping );
				EnterCriticalSection( &pool->mutex );
				while ( InterlockedOr64( &pool->generation, 0 ) == seen && InterlockedOr64( &pool->quit, 0 ) == 0 )
				{
					SleepConditionVariableCS( &pool->wake, &pool->mutex, INFINITE );
				}
				LeaveCriticalSection( &pool->mutex );
				InterlockedDecrement64( &pool->sleeping );
				gen = InterlockedOr64( &pool->generation, 0 );
			}
		}
		if ( InterlockedOr64( &pool->quit, 0 ) != 0 )
		{
			return 0;
		}
		seen = gen;
		BenchDrain( pool, workerIndex );
		InterlockedDecrement64( &pool->activeWorkers );
#else
		pthread_mutex_lock( &pool->mutex );
		while ( pool->generation == seen )
		{
			pthread_cond_wait( &pool->wake, &pool->mutex );
		}
		seen = pool->generation;
		int64_t quit = pool->quit;
		pthread_mutex_unlock( &pool->mutex );

		if ( quit != 0 )
		{
			return NULL;
		}

		BenchDrain( pool, workerIndex );

		pthread_mutex_lock( &pool->mutex );
		pool->activeWorkers -= 1;
		int notify = pool->activeWorkers == 0;
		pthread_mutex_unlock( &pool->mutex );
		if ( notify )
		{
			pthread_cond_signal( &pool->done );
		}
#endif
	}
}

static void BenchParallelFor( b3vTaskFcn* task, int32_t itemCount, int32_t minRange, void* taskContext,
							  void* schedulerContext )
{
	BenchPool* pool = (BenchPool*)schedulerContext;
	if ( itemCount <= 0 )
	{
		return;
	}

	int32_t chunks = 4 * pool->workerCount;
	int32_t range = ( itemCount + chunks - 1 ) / chunks;
	if ( range < minRange )
	{
		range = minRange;
	}
	if ( range < 1 )
	{
		range = 1;
	}
	if ( pool->workerCount <= 1 || itemCount <= range )
	{
		task( 0, itemCount, 0, taskContext );
		return;
	}

#if defined( _WIN32 )
	pool->task = task;
	pool->taskContext = taskContext;
	pool->itemCount = itemCount;
	pool->range = range;
	InterlockedExchange64( &pool->nextIndex, 0 );
	InterlockedExchange64( &pool->activeWorkers, (int64_t)( pool->workerCount - 1 ) );
	InterlockedIncrement64( &pool->generation );
	if ( InterlockedOr64( &pool->sleeping, 0 ) > 0 )
	{
		EnterCriticalSection( &pool->mutex );
		WakeAllConditionVariable( &pool->wake );
		LeaveCriticalSection( &pool->mutex );
	}

	BenchDrain( pool, 0 );

	for ( int32_t spin = 0; InterlockedOr64( &pool->activeWorkers, 0 ) > 0; ++spin )
	{
		if ( ( spin & 2047 ) == 2047 )
		{
			SwitchToThread();
		}
		else
		{
			YieldProcessor();
		}
	}
#else
	pthread_mutex_lock( &pool->mutex );
	pool->task = task;
	pool->taskContext = taskContext;
	pool->itemCount = itemCount;
	pool->range = range;
	pool->nextIndex = 0;
	pool->activeWorkers = pool->workerCount - 1;
	pool->generation += 1;
	pthread_mutex_unlock( &pool->mutex );
	pthread_cond_broadcast( &pool->wake );

	BenchDrain( pool, 0 );

	pthread_mutex_lock( &pool->mutex );
	while ( pool->activeWorkers > 0 )
	{
		pthread_cond_wait( &pool->done, &pool->mutex );
	}
	pthread_mutex_unlock( &pool->mutex );
#endif
}

static b3vTaskSystem BenchCreatePool( BenchPool* pool, int32_t workerCount )
{
	memset( pool, 0, sizeof( *pool ) );
	if ( workerCount < 1 )
	{
		workerCount = 1;
	}
	if ( workerCount > BENCH_MAX_WORKERS )
	{
		workerCount = BENCH_MAX_WORKERS;
	}
	pool->workerCount = workerCount;

#if defined( _WIN32 )
	InitializeCriticalSection( &pool->mutex );
	InitializeConditionVariable( &pool->wake );
	InitializeConditionVariable( &pool->done );
	for ( int32_t i = 1; i < workerCount; ++i )
	{
		s_workerArgs[i].pool = pool;
		s_workerArgs[i].workerIndex = i;
		pool->threads[i - 1] = CreateThread( NULL, 0, BenchWorkerMain, &s_workerArgs[i], 0, NULL );
	}
#else
	pthread_mutex_init( &pool->mutex, NULL );
	pthread_cond_init( &pool->wake, NULL );
	pthread_cond_init( &pool->done, NULL );
	for ( int32_t i = 1; i < workerCount; ++i )
	{
		s_workerArgs[i].pool = pool;
		s_workerArgs[i].workerIndex = i;
		pthread_create( &pool->threads[i - 1], NULL, BenchWorkerMain, &s_workerArgs[i] );
	}
#endif

	b3vTaskSystem ts = b3vDefaultTaskSystem();
	ts.parallelFor = BenchParallelFor;
	ts.schedulerContext = pool;
	ts.workerCount = workerCount;
	return ts;
}

static void BenchDestroyPool( BenchPool* pool )
{
#if defined( _WIN32 )
	InterlockedExchange64( &pool->quit, 1 );
	InterlockedIncrement64( &pool->generation );
	EnterCriticalSection( &pool->mutex );
	WakeAllConditionVariable( &pool->wake );
	LeaveCriticalSection( &pool->mutex );
	for ( int32_t i = 1; i < pool->workerCount; ++i )
	{
		if ( pool->threads[i - 1] != NULL )
		{
			WaitForSingleObject( pool->threads[i - 1], INFINITE );
			CloseHandle( pool->threads[i - 1] );
		}
	}
	DeleteCriticalSection( &pool->mutex );
#else
	pthread_mutex_lock( &pool->mutex );
	pool->quit = 1;
	pool->generation += 1;
	pthread_mutex_unlock( &pool->mutex );
	pthread_cond_broadcast( &pool->wake );
	for ( int32_t i = 1; i < pool->workerCount; ++i )
	{
		pthread_join( pool->threads[i - 1], NULL );
	}
	pthread_mutex_destroy( &pool->mutex );
	pthread_cond_destroy( &pool->wake );
	pthread_cond_destroy( &pool->done );
#endif
}

static int CompareFloats( const void* a, const void* b )
{
	float fa = *(const float*)a;
	float fb = *(const float*)b;
	return ( fa > fb ) - ( fa < fb );
}

static float ComputeMedian( const float* samples, int32_t count )
{
	float sorted[256];
	int32_t n = count < 256 ? count : 256;
	memcpy( sorted, samples, (size_t)n * sizeof( float ) );
	qsort( sorted, (size_t)n, sizeof( float ), CompareFloats );
	return sorted[n / 2];
}

typedef struct BenchSceneProviderCtx
{
	TestPlaneContext ground;
	TestWallContext wall;
} BenchSceneProviderCtx;

static int32_t BenchSceneProvider( b3AABB localBounds, b3vTriangleCursor* cursor, b3vTriangle* triangles, int32_t capacity,
								   void* raw )
{
	BenchSceneProviderCtx* ctx = (BenchSceneProviderCtx*)raw;
	if ( cursor->sourceRevision == 0u )
	{
		cursor->sourceRevision = 1u;
		cursor->state[0] = 0u;
	}

	b3vTriangleCursor planeCursor = *cursor;
	int32_t n0 = 0;
	if ( cursor->state[1] == 0u )
	{
		n0 = TestPlaneProvider( localBounds, &planeCursor, triangles, capacity, &ctx->ground );
		cursor->workSpent = planeCursor.workSpent;
		if ( planeCursor.done == false )
		{
			cursor->state[0] = planeCursor.state[0];
			cursor->done = false;
			return n0;
		}
		cursor->state[1] = 1u;
		cursor->state[0] = 0u;
	}

	b3vTriangleCursor wallCursor;
	memset( &wallCursor, 0, sizeof( wallCursor ) );
	wallCursor.state[0] = cursor->state[0];
	wallCursor.sourceRevision = ctx->wall.revision;
	wallCursor.workBudget = cursor->workBudget - cursor->workSpent;
	int32_t n1 = TestWallProvider( localBounds, &wallCursor, triangles + n0, capacity - n0, &ctx->wall );
	cursor->workSpent += wallCursor.workSpent;
	cursor->state[0] = wallCursor.state[0];
	cursor->done = wallCursor.done;
	return n0 + n1;
}

static void RunTurbulenceBench( const char* label, b3vTaskSystem ts )
{
	BenchSceneProviderCtx scene;
	scene.ground = TestMakePlaneContext( ( b3Vec3 ){ 0.0f, 1.0f, 0.0f }, 0.0f );
	scene.wall = TestMakeWallContext( ( b3Vec3 ){ 0.0f, 4.0f, 0.0f }, ( b3Vec3 ){ 1.0f, 0.0f, 0.0f }, 8.0f, 4.0f );

	b3vGeometryDef gdef = b3vDefaultGeometryDef();
	gdef.voxelCountX = 112;
	gdef.voxelCountY = 56;
	gdef.voxelCountZ = 112;
	gdef.blockCapacity = 2048;
	gdef.triangleProvider = BenchSceneProvider;
	gdef.triangleProviderContext = &scene;
	gdef.taskSystem = ts;
	b3vGeometry* geom = TestBuildGeometry( &gdef, 400 );
	if ( geom == NULL )
	{
		printf( "TURB [%s]: geom build failed\n", label );
		return;
	}

	b3vDynamicCollider colliders[2];
	memset( colliders, 0, sizeof( colliders ) );
	colliders[0].center = ( b3Vec3 ){ 0.0f, 3.0f, 10.0f };
	colliders[0].type = b3v_colliderBox;
	colliders[0].rotation = b3Quat_identity;
	colliders[0].halfExtents = ( b3Vec3 ){ 0.4f, 1.8f, 2.2f };
	colliders[0].flags = B3V_COLLIDER_DEFAULT_FLAGS;
	colliders[0].angularVelocity = ( b3Vec3 ){ 0.0f, 2.5f, 0.0f };
	colliders[1].center = ( b3Vec3 ){ -8.0f, 2.0f, -6.0f };
	colliders[1].type = b3v_colliderSphere;
	colliders[1].rotation = b3Quat_identity;
	colliders[1].halfExtents = ( b3Vec3 ){ 1.2f, 1.2f, 1.2f };
	colliders[1].flags = B3V_COLLIDER_DEFAULT_FLAGS;
	b3vGeometry_SetColliders( geom, colliders, 2 );

	b3vTurbulenceDef tdef = b3vDefaultTurbulenceDef();
	tdef.geometry = geom;
	tdef.globalWind = ( b3Vec3 ){ 8.0f, 0.0f, 0.0f };
	tdef.taskSystem = ts;
	b3vTurbulence* turb = b3vTurbulence_Create( &tdef );

	b3vIndoorVolumeDef indoor;
	memset( &indoor, 0, sizeof( indoor ) );
	indoor.center = ( b3Pos ){ -12.0, 2.5, 12.0 };
	indoor.rotation = b3Quat_identity;
	indoor.halfExtents = ( b3Vec3 ){ 4.0f, 2.5f, 4.0f };
	indoor.blendDistance = 1.0f;
	b3vTurbulence_SetIndoorVolumes( turb, &indoor, 1 );

	b3vWindEmitterDef edef = b3vDefaultWindEmitterDef();
	edef.shape = b3v_windCone;
	edef.position = ( b3Pos ){ 10.0, 2.0, -8.0 };
	edef.radius = 6.0f;
	edef.halfExtents = ( b3Vec3 ){ 1.0f, 12.0f, 1.0f };
	edef.axialSpeed = 12.0f;
	b3vTurbulence_CreateEmitter( turb, &edef );

	edef = b3vDefaultWindEmitterDef();
	edef.shape = b3v_windCylinder;
	edef.position = ( b3Pos ){ -10.0, 3.0, -10.0 };
	edef.radius = 6.0f;
	edef.halfExtents = ( b3Vec3 ){ 1.0f, 4.0f, 1.0f };
	edef.swirlSpeed = 8.0f;
	b3vTurbulence_CreateEmitter( turb, &edef );

	edef = b3vDefaultWindEmitterDef();
	edef.shape = b3v_windBox;
	edef.position = ( b3Pos ){ -12.0, 2.5, 12.0 };
	edef.halfExtents = ( b3Vec3 ){ 4.0f, 2.5f, 4.0f };
	edef.axialSpeed = 0.0f;
	edef.radialSpeed = 0.0f;
	edef.innerFraction = 1.0f;
	edef.flags = B3V_EMITTER_ACTIVE | B3V_EMITTER_CALM_ZONE | B3V_EMITTER_ANALYTIC_ONLY;
	b3vTurbulence_CreateEmitter( turb, &edef );

	for ( int32_t i = 0; i < 20; ++i )
	{
		b3vTurbulence_Step( turb, b3Pos_zero, 1.0f / 60.0f );
	}

	float times[120];
	double totalMs = 0.0;
	for ( int32_t i = 0; i < 120; ++i )
	{
		uint64_t t0 = b3GetTicks();
		b3vTurbulence_Step( turb, b3Pos_zero, 1.0f / 60.0f );
		float ms = b3GetMilliseconds( t0 );
		times[i] = ms;
		totalMs += (double)ms;
	}

	b3vTurbulenceStats stats = b3vTurbulence_GetStats( turb );
	float leeward = b3Length( b3vTurbulence_SampleWind( turb, ( b3Vec3 ){ 3.0f, 2.0f, 0.0f } ) );
	float open = b3Length( b3vTurbulence_SampleWind( turb, ( b3Vec3 ){ 0.0f, 2.0f, 18.0f } ) );
	float indoorSpd = b3Length( b3vTurbulence_SampleWind( turb, ( b3Vec3 ){ -12.0f, 2.0f, 12.0f } ) );
	float shelterRatio = open > 1.0e-4f ? leeward / open : 0.0f;

	printf( "TURB [%s]: avg=%.3f ms med=%.3f ms | mem=%lld B | divInit=%.3e divRes=%.3e | open=%.3f lee=%.3f ratio=%.3f indoor=%.4f solid=%d\n",
			label, totalMs / 120.0, (double)ComputeMedian( times, 120 ), (long long)stats.byteCount,
			(double)stats.divergenceInitial, (double)stats.divergenceResidual, (double)open, (double)leeward,
			(double)shelterRatio, (double)indoorSpd, stats.solidCells );

	b3Vec3* pts = (b3Vec3*)malloc( 10000u * sizeof( b3Vec3 ) );
	b3Vec3* out = (b3Vec3*)malloc( 10000u * sizeof( b3Vec3 ) );
	for ( int32_t i = 0; i < 10000; ++i )
	{
		uint32_t h0 = (uint32_t)( i * 747796405u + 2891336453u );
		uint32_t h1 = ( h0 ^ ( h0 >> 16 ) ) * 2246822519u;
		uint32_t h2 = ( h1 ^ ( h1 >> 13 ) ) * 3266489917u;
		pts[i].x = -31.0f + 62.0f * ( (float)( h0 & 0xFFFFu ) / 65535.0f );
		pts[i].y = 0.5f + 30.0f * ( (float)( h1 & 0xFFFFu ) / 65535.0f );
		pts[i].z = -31.0f + 62.0f * ( (float)( h2 & 0xFFFFu ) / 65535.0f );
	}
	uint64_t s0 = b3GetTicks();
	for ( int32_t r = 0; r < 60; ++r )
	{
		b3vTurbulence_SampleWindBatch( turb, pts, out, 10000 );
	}
	float sampleMs = b3GetMilliseconds( s0 ) / 60.0f;
	double meanSpd = 0.0;
	for ( int32_t i = 0; i < 10000; ++i )
	{
		meanSpd += (double)b3Length( out[i] );
	}
	printf( "SAMPLE_10K [%s]: avg=%.3f ms | meanSpeed=%.4f m/s\n", label, (double)sampleMs, meanSpd / 10000.0 );

	free( out );
	free( pts );
	b3vTurbulence_Destroy( turb );
	b3vGeometry_Destroy( geom );
}

static void RunPhysicsBench( const char* label, b3vTaskSystem ts )
{
	TestPlaneContext plane = TestMakePlaneContext( ( b3Vec3 ){ 0.0f, 1.0f, 0.0f }, 0.0f );
	b3vGeometryDef gdef = b3vDefaultGeometryDef();
	gdef.voxelCountX = 84;
	gdef.voxelCountY = 42;
	gdef.voxelCountZ = 84;
	gdef.blockCapacity = 864;
	gdef.triangleProvider = TestPlaneProvider;
	gdef.triangleProviderContext = &plane;
	gdef.taskSystem = ts;
	b3vGeometry* geom = TestBuildGeometry( &gdef, 400 );
	if ( geom == NULL )
	{
		printf( "PHYS_10K [%s]: geom build failed\n", label );
		return;
	}

	b3vDynamicCollider col;
	memset( &col, 0, sizeof( col ) );
	col.center = ( b3Vec3 ){ 0.0f, 0.8f, 0.0f };
	col.type = b3v_colliderBox;
	col.rotation = b3Quat_identity;
	col.halfExtents = ( b3Vec3 ){ 0.5f, 0.5f, 2.0f };
	col.flags = B3V_COLLIDER_DEFAULT_FLAGS;
	col.angularVelocity = ( b3Vec3 ){ 0.0f, 3.0f, 0.0f };
	b3vGeometry_SetColliders( geom, &col, 1 );

	b3vTurbulenceDef tdef = b3vDefaultTurbulenceDef();
	tdef.enableSimulation = false;
	tdef.globalWind = ( b3Vec3 ){ 6.0f, 0.0f, 0.0f };
	tdef.geometry = geom;
	b3vTurbulence* turb = b3vTurbulence_Create( &tdef );

	b3vPhysicsDef pdef = b3vDefaultPhysicsDef();
	pdef.geometry = geom;
	pdef.turbulence = turb;
	pdef.particleCapacity = 10000;
	pdef.taskSystem = ts;
	b3vPhysics* phys = b3vPhysics_Create( &pdef );

	b3vParticleShape rock = b3vMakeRockShape( 0.16f, 7u );
	b3vParticleShape leaf = b3vMakeLeafQuadShape( 0.12f, 0.18f, 0.01f );
	int32_t sRock = b3vPhysics_AddShape( phys, &rock );
	int32_t sLeaf = b3vPhysics_AddShape( phys, &leaf );

	for ( int32_t i = 0; i < 10000; ++i )
	{
		b3vParticleDef pd = b3vDefaultParticleDef();
		int32_t gx = ( i % 100 ) - 50;
		int32_t gz = ( i / 100 ) - 50;
		bool high = ( i & 1 ) != 0;
		pd.position = ( b3Pos ){ 0.18f * (float)gx, high ? 0.55f + 0.02f * (float)( i % 50 ) : 0.16f, 0.18f * (float)gz };
		pd.shapeIndex = high ? sLeaf : sRock;
		pd.scale = 1.0f;
		b3vPhysics_Spawn( phys, &pd, 1 );
	}

	for ( int32_t i = 0; i < 90; ++i )
	{
		b3vPhysics_Step( phys, 1.0f / 60.0f );
	}

	float times[80];
	double totalMs = 0.0;
	for ( int32_t i = 0; i < 80; ++i )
	{
		uint64_t t0 = b3GetTicks();
		b3vPhysics_Step( phys, 1.0f / 60.0f );
		float ms = b3GetMilliseconds( t0 );
		times[i] = ms;
		totalMs += (double)ms;
	}

	b3vPhysicsStats stats = b3vPhysics_GetStats( phys );
	b3vPhysicsBufferView view = b3vPhysics_GetBufferView( phys );
	float minY = 1.0e9f;
	double sumY = 0.0;
	for ( int32_t i = 0; i < view.particleCount; ++i )
	{
		float y = view.particles[i].position.y;
		if ( y < minY )
		{
			minY = y;
		}
		sumY += (double)y;
	}

	printf( "PHYS_10K [%s]: avg=%.3f ms med=%.3f ms | mem=%lld B | resting=%d terrain=%d pcontacts=%d minY=%.4f meanY=%.4f\n",
			label, totalMs / 80.0, (double)ComputeMedian( times, 80 ), (long long)stats.byteCount, stats.restingCount,
			stats.terrainContacts, stats.particleContacts, (double)minY,
			view.particleCount > 0 ? sumY / (double)view.particleCount : 0.0 );

	b3vPhysics_Destroy( phys );
	b3vTurbulence_Destroy( turb );
	b3vGeometry_Destroy( geom );
}

static void RunThermalBench( b3vTaskSystem ts )
{
	b3vTurbulenceDef tdef = b3vDefaultTurbulenceDef();
	tdef.enableSimulation = false;
	tdef.globalWind = ( b3Vec3 ){ 8.0f, 0.0f, 0.0f };
	b3vTurbulence* turb = b3vTurbulence_Create( &tdef );

	b3vThermalDef hdef = b3vDefaultThermalDef();
	hdef.turbulence = turb;
	hdef.nodeCapacity = 20000;
	hdef.taskSystem = ts;
	b3vThermal* thermal = b3vThermal_Create( &hdef );

	b3vThermalNodeDef* nodes = (b3vThermalNodeDef*)malloc( 19600u * sizeof( b3vThermalNodeDef ) );
	for ( int32_t z = 0; z < 140; ++z )
	{
		for ( int32_t x = 0; x < 140; ++x )
		{
			b3vThermalNodeDef n = b3vDefaultThermalNodeDef();
			n.position = ( b3Pos ){ ( (float)x - 69.5f ) * 0.8f, 0.25f, ( (float)z - 69.5f ) * 0.8f };
			n.radius = 0.72f;
			nodes[z * 140 + x] = n;
		}
	}
	b3vThermal_AddNodes( thermal, nodes, 19600 );
	free( nodes );
	b3vThermal_RebuildLinks( thermal );
	b3vThermal_IgniteNode( thermal, 70 * 140 + 70 );
	b3vThermal_IgniteNode( thermal, 70 * 140 + 71 );

	for ( int32_t i = 0; i < 60; ++i )
	{
		b3vThermal_Step( thermal, 1.0f / 60.0f );
	}

	float times[80];
	double totalMs = 0.0;
	for ( int32_t i = 0; i < 80; ++i )
	{
		uint64_t t0 = b3GetTicks();
		b3vThermal_Step( thermal, 1.0f / 60.0f );
		float ms = b3GetMilliseconds( t0 );
		times[i] = ms;
		totalMs += (double)ms;
	}

	b3vThermalStats stats = b3vThermal_GetStats( thermal );
	b3vThermalBufferView view = b3vThermal_GetBufferView( thermal );
	float maxDownX = -1.0e9f;
	float minUpX = 1.0e9f;
	for ( int32_t i = 0; i < view.nodeCount; ++i )
	{
		if ( view.nodes[i].state == (uint8_t)b3v_thermalBurning ||
			 view.nodes[i].state == (uint8_t)b3v_thermalBurnedOut )
		{
			float x = view.nodes[i].position.x;
			if ( x > maxDownX )
			{
				maxDownX = x;
			}
			if ( x < minUpX )
			{
				minUpX = x;
			}
		}
	}

	printf( "THERMAL_19K [8t]: avg=%.3f ms med=%.3f ms | mem=%lld B | burning=%d burnedOut=%d downX=%.2f upX=%.2f\n",
			totalMs / 80.0, (double)ComputeMedian( times, 80 ), (long long)stats.byteCount, stats.burningCount,
			stats.burnedOutCount, (double)maxDownX, (double)minUpX );

	b3vThermal_Destroy( thermal );
	b3vTurbulence_Destroy( turb );
}

static void RunGeometryBench( b3vTaskSystem ts )
{
	TestManyTriangleContext many = TestMakeManyTriangleContext( 24 );
	b3vGeometryDef gdef = b3vDefaultGeometryDef();
	gdef.voxelCountX = 112;
	gdef.voxelCountY = 56;
	gdef.voxelCountZ = 112;
	gdef.blockCapacity = 2048;
	gdef.triangleProvider = TestManyTriangleProvider;
	gdef.triangleProviderContext = &many;
	gdef.taskSystem = ts;
	b3vGeometry* geom = b3vGeometry_Create( &gdef );
	if ( geom == NULL )
	{
		printf( "GEOM_BUILD [8t]: geom create failed\n" );
		return;
	}

	uint64_t t0 = b3GetTicks();
	int32_t steps = TestStepGeometryUntilComplete( geom, b3Pos_zero, 500 );
	float totalMs = b3GetMilliseconds( t0 );
	b3vGeometryStats stats = b3vGeometry_GetStats( geom );
	float sdf = b3vGeometry_SampleSdf( geom, ( b3Vec3 ){ 0.0f, 0.5f, 0.0f } );

	printf( "GEOM_BUILD [8t]: total=%.3f ms | steps=%d | blocks=%d | sdf@0.5=%.4f\n", (double)totalMs, steps,
			stats.allocatedBlocks, (double)sdf );

	b3vGeometry_Destroy( geom );
}

int main( void )
{
	BenchPool pool8;
	b3vTaskSystem ts8 = BenchCreatePool( &pool8, 8 );
	b3vTaskSystem ts1 = b3vDefaultTaskSystem();

	RunTurbulenceBench( "1t", ts1 );
	RunTurbulenceBench( "8t", ts8 );
	RunPhysicsBench( "1t", ts1 );
	RunPhysicsBench( "8t", ts8 );
	RunThermalBench( ts8 );
	RunGeometryBench( ts8 );

	BenchDestroyPool( &pool8 );
	return b3vGetByteCount() == 0 ? 0 : 1;
}
