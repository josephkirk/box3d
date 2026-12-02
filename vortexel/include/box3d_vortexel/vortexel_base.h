// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include "box3d/base.h"
#include "box3d/math_functions.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define B3V_BASE_HEADER 1

#define B3V_VERSION_MAJOR 0
#define B3V_VERSION_MINOR 1
#define B3V_VERSION_REVISION 0

// clang-format off
#if !defined( BOX3D_VORTEXEL_EXPORT )
	#if defined( _WIN32 ) && defined( box3d_vortexel_EXPORTS )
		#define BOX3D_VORTEXEL_EXPORT __declspec( dllexport )
	#elif defined( _WIN32 ) && defined( BOX3D_VORTEXEL_DLL )
		#define BOX3D_VORTEXEL_EXPORT __declspec( dllimport )
	#elif defined( box3d_vortexel_EXPORTS )
		#define BOX3D_VORTEXEL_EXPORT __attribute__( ( visibility( "default" ) ) )
	#else
		#define BOX3D_VORTEXEL_EXPORT
	#endif
#endif

/// Public function decoration. Linkage is handled by the extern "C" block in each header.
#define B3V_API BOX3D_VORTEXEL_EXPORT

#if defined( __cplusplus )
	#define B3V_INLINE inline
	#define B3V_LITERAL( T ) T
	#define B3V_STATIC_ASSERT( condition, message ) static_assert( condition, message )
#else
	#define B3V_INLINE static inline
	#define B3V_LITERAL( T ) ( T )
	#define B3V_STATIC_ASSERT( condition, message ) _Static_assert( condition, message )
#endif
// clang-format on

/// Assertion routed through the Box3D assert handler.
#define B3V_ASSERT( condition ) B3_ASSERT( condition )

/// Default alignment of every Vortexel allocation.
#define B3V_ALIGNMENT 32

/// Upper bound on worker indices passed to task callbacks.
#define B3V_MAX_WORKERS 64

#ifdef __cplusplus
extern "C" {
#endif

/// Allocation hook. Must return memory aligned to at least alignment (power of two).
typedef void* b3vAllocFcn( size_t size, int32_t alignment, void* context );

/// Release hook. Receives the size passed to the matching allocation.
typedef void b3vFreeFcn( void* memory, size_t size, void* context );

/// Optional custom allocator. Set before creating any Vortexel object.
typedef struct b3vAllocator
{
	b3vAllocFcn* allocFcn;
	b3vFreeFcn* freeFcn;
	void* context;
} b3vAllocator;

/// Install a custom allocator. NULL restores the built-in aligned allocator.
B3V_API void b3vSetAllocator( const b3vAllocator* allocator );

/// Bytes currently allocated by Vortexel.
B3V_API int64_t b3vGetByteCount( void );

/// Log hook used for validation warnings.
typedef void b3vLogFcn( const char* message );

/// Install a log hook. NULL disables logging.
B3V_API void b3vSetLogFcn( b3vLogFcn* logFcn );

/// Processes items [startIndex, endIndex). workerIndex is in [0, workerCount).
typedef void b3vTaskFcn( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext );

/// Push model: schedule task over itemCount items split in ranges of at least minRange.
/// Returns an opaque handle for b3vFinishTaskFcn, or NULL when the work already ran inline.
typedef void* b3vEnqueueTaskFcn( b3vTaskFcn* task, int32_t itemCount, int32_t minRange, void* taskContext,
								 void* schedulerContext );

/// Blocks until the task returned by b3vEnqueueTaskFcn completes.
typedef void b3vFinishTaskFcn( void* taskHandle, void* schedulerContext );

/// Blocking parallel loop. Returns after every item has been processed.
typedef void b3vParallelForFcn( b3vTaskFcn* task, int32_t itemCount, int32_t minRange, void* taskContext,
								void* schedulerContext );

/// Task system adapter. All NULL means serial execution on the calling thread.
/// Preference order: parallelFor, then enqueueTask + finishTask, then serial.
typedef struct b3vTaskSystem
{
	b3vParallelForFcn* parallelFor;
	b3vEnqueueTaskFcn* enqueueTask;
	b3vFinishTaskFcn* finishTask;
	void* schedulerContext;
	/// Number of distinct workerIndex values, in [1, B3V_MAX_WORKERS].
	int32_t workerCount;
} b3vTaskSystem;

/// Serial task system (all NULL, one worker).
B3V_API b3vTaskSystem b3vDefaultTaskSystem( void );

/// Library version.
B3V_API b3Version b3vGetVersion( void );

/// FNV-1a 32-bit offset basis.
#define B3V_HASH_INIT 0x811C9DC5u

/// FNV-1a over bytes (prime 16777619). Used for determinism checksums.
B3V_API uint32_t b3vHashBytes( uint32_t hash, const void* data, int32_t byteCount );

/// Integer avalanche hash (lowbias32).
B3V_INLINE uint32_t b3vHashU32( uint32_t x )
{
	x ^= x >> 16;
	x *= 0x7FEB352Du;
	x ^= x >> 15;
	x *= 0x846CA68Bu;
	x ^= x >> 16;
	return x;
}

B3V_INLINE uint32_t b3vHashCombine( uint32_t seed, uint32_t value )
{
	return b3vHashU32( seed ^ ( value + 0x9E3779B9u + ( seed << 6 ) + ( seed >> 2 ) ) );
}

B3V_INLINE uint32_t b3vHash3i( int32_t x, int32_t y, int32_t z )
{
	uint32_t h = b3vHashU32( (uint32_t)x );
	h = b3vHashCombine( h, (uint32_t)y );
	return b3vHashCombine( h, (uint32_t)z );
}

/// PCG32 generator. Deterministic across platforms.
typedef struct b3vRandom
{
	uint64_t state;
	uint64_t increment;
} b3vRandom;

B3V_INLINE uint32_t b3vRandomU32( b3vRandom* random )
{
	uint64_t old = random->state;
	random->state = old * 6364136223846793005ull + random->increment;
	uint32_t xorShifted = (uint32_t)( ( ( old >> 18u ) ^ old ) >> 27u );
	uint32_t rotation = (uint32_t)( old >> 59u );
	return ( xorShifted >> rotation ) | ( xorShifted << ( ( 32u - rotation ) & 31u ) );
}

/// Standard PCG32 seeding: stream selects one of 2^63 sequences.
B3V_INLINE b3vRandom b3vMakeRandom( uint64_t seed, uint64_t stream )
{
	b3vRandom random;
	random.state = 0u;
	random.increment = ( stream << 1u ) | 1u;
	(void)b3vRandomU32( &random );
	random.state += seed;
	(void)b3vRandomU32( &random );
	return random;
}

/// Uniform float in [0, 1) with 24 bits of precision.
B3V_INLINE float b3vRandomFloat( b3vRandom* random )
{
	return (float)( b3vRandomU32( random ) >> 8 ) * ( 1.0f / 16777216.0f );
}

B3V_INLINE float b3vRandomRange( b3vRandom* random, float lower, float upper )
{
	return lower + ( upper - lower ) * b3vRandomFloat( random );
}

B3V_INLINE float b3vMinFloat( float a, float b )
{
	return a < b ? a : b;
}

B3V_INLINE float b3vMaxFloat( float a, float b )
{
	return a > b ? a : b;
}

B3V_INLINE float b3vClampFloat( float x, float lower, float upper )
{
	return x < lower ? lower : ( x > upper ? upper : x );
}

B3V_INLINE float b3vSaturate( float x )
{
	return b3vClampFloat( x, 0.0f, 1.0f );
}

B3V_INLINE float b3vLerpFloat( float a, float b, float t )
{
	return a + t * ( b - a );
}

/// Cubic Hermite step. A degenerate range acts as a hard threshold at edge0.
B3V_INLINE float b3vSmoothstep( float edge0, float edge1, float x )
{
	if ( edge1 <= edge0 )
	{
		return x < edge0 ? 0.0f : 1.0f;
	}
	float t = b3vSaturate( ( x - edge0 ) / ( edge1 - edge0 ) );
	return t * t * ( 3.0f - 2.0f * t );
}

B3V_INLINE int32_t b3vMinInt( int32_t a, int32_t b )
{
	return a < b ? a : b;
}

B3V_INLINE int32_t b3vMaxInt( int32_t a, int32_t b )
{
	return a > b ? a : b;
}

B3V_INLINE int32_t b3vClampInt( int32_t x, int32_t lower, int32_t upper )
{
	return x < lower ? lower : ( x > upper ? upper : x );
}

B3V_INLINE int32_t b3vFloorToInt( float x )
{
	return (int32_t)floorf( x );
}

/// Floor division for signed integers. b must be positive.
B3V_INLINE int32_t b3vFloorDiv( int32_t a, int32_t b )
{
	int32_t q = a / b;
	int32_t r = a % b;
	return r < 0 ? q - 1 : q;
}

/// Modulo with a result in [0, b). b must be positive.
B3V_INLINE int32_t b3vFloorMod( int32_t a, int32_t b )
{
	int32_t r = a % b;
	return r < 0 ? r + b : r;
}

/// World position to anchor space (double subtraction, then float).
B3V_INLINE b3Vec3 b3vToLocal( b3Pos anchor, b3Pos position )
{
	return b3SubPos( position, anchor );
}

/// Anchor space to world position.
B3V_INLINE b3Pos b3vToWorld( b3Pos anchor, b3Vec3 localPosition )
{
	return b3OffsetPos( anchor, localPosition );
}

/// Explicit b3Pos to b3Vec3 conversion (lossy in double precision mode).
B3V_INLINE b3Vec3 b3vPosToVec3( b3Pos position )
{
	return b3ToVec3( position );
}

/// Explicit b3Vec3 to b3Pos conversion.
B3V_INLINE b3Pos b3vVec3ToPos( b3Vec3 vector )
{
	return b3ToPos( vector );
}

/// Conservative float world box around an anchor-space box.
B3V_INLINE b3AABB b3vLocalToWorldAABB( b3Pos anchor, b3AABB localBox )
{
	b3AABB box;
	box.lowerBound.x = b3RoundDownFloat( (double)anchor.x + (double)localBox.lowerBound.x );
	box.lowerBound.y = b3RoundDownFloat( (double)anchor.y + (double)localBox.lowerBound.y );
	box.lowerBound.z = b3RoundDownFloat( (double)anchor.z + (double)localBox.lowerBound.z );
	box.upperBound.x = b3RoundUpFloat( (double)anchor.x + (double)localBox.upperBound.x );
	box.upperBound.y = b3RoundUpFloat( (double)anchor.y + (double)localBox.upperBound.y );
	box.upperBound.z = b3RoundUpFloat( (double)anchor.z + (double)localBox.upperBound.z );
	return box;
}

/// Anchor-space box around a float world box (corners converted individually).
B3V_INLINE b3AABB b3vWorldToLocalAABB( b3Pos anchor, b3AABB worldBox )
{
	b3AABB box;
	box.lowerBound = b3SubPos( b3ToPos( worldBox.lowerBound ), anchor );
	box.upperBound = b3SubPos( b3ToPos( worldBox.upperBound ), anchor );
	return box;
}

#ifdef __cplusplus
}
#endif
