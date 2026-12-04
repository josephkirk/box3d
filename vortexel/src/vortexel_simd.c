// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "vortexel_simd.h"
#include "vortexel_internal.h"

#include <math.h>
#include <string.h>

#if !defined( BOX3D_DISABLE_SIMD )
#if defined( __x86_64__ ) || defined( _M_X64 ) || defined( __SSE2__ )
#define B3V_HAS_X86_SIMD 1
#elif defined( _M_IX86_FP )
#if _M_IX86_FP >= 2
#define B3V_HAS_X86_SIMD 1
#endif
#elif defined( __aarch64__ ) || defined( _M_ARM64 )
#define B3V_HAS_NEON_SIMD 1
#endif
#endif

#if defined( B3V_HAS_X86_SIMD )
#if defined( _MSC_VER )
#pragma warning( push, 0 )
#include <immintrin.h>
#include <intrin.h>
#pragma warning( pop )
#else
#include <emmintrin.h>
#endif
#elif defined( B3V_HAS_NEON_SIMD )
#include <arm_neon.h>
#endif

#if defined( B3V_HAS_X86_SIMD )
static __m128i UnpackBytes4ToI32( uint32_t packed )
{
	__m128i zero = _mm_setzero_si128();
	__m128i bytes = _mm_cvtsi32_si128( (int32_t)packed );
	return _mm_unpacklo_epi16( _mm_unpacklo_epi8( bytes, zero ), zero );
}

#if !defined( _MSC_VER )
static bool QueryCpuidAvx2( void )
{
#if defined( __GNUC__ ) || defined( __clang__ )
	return __builtin_cpu_supports( "avx2" ) != 0;
#else
	return false;
#endif
}
#endif
#endif

bool b3vSimdHasAvx2( void )
{
#if defined( B3V_HAS_X86_SIMD )
	if ( b3vSimdAvx2Compiled() == false )
	{
		return false;
	}
#if defined( _MSC_VER )
	static volatile long s_cached = -1;
	long cached = _InterlockedCompareExchange( &s_cached, -1, -1 );
	if ( cached >= 0 )
	{
		return cached != 0;
	}
	bool ok = false;
	int info[4] = { 0, 0, 0, 0 };
	__cpuid( info, 0 );
	if ( info[0] >= 7 )
	{
		__cpuid( info, 1 );
		bool osxsave = ( info[2] & ( 1 << 27 ) ) != 0;
		bool avx = ( info[2] & ( 1 << 28 ) ) != 0;
		if ( osxsave && avx && ( _xgetbv( 0 ) & 0x6u ) == 0x6u )
		{
			__cpuidex( info, 7, 0 );
			ok = ( info[1] & ( 1 << 5 ) ) != 0;
		}
	}
	_InterlockedExchange( &s_cached, ok ? 1L : 0L );
	return ok;
#else
	static int32_t s_cached = -1;
	int32_t cached = __atomic_load_n( &s_cached, __ATOMIC_RELAXED );
	if ( cached >= 0 )
	{
		return cached != 0;
	}
	bool ok = QueryCpuidAvx2();
	__atomic_store_n( &s_cached, ok ? 1 : 0, __ATOMIC_RELAXED );
	return ok;
#endif
#else
	return false;
#endif
}

static void MaskWeightScalar( uint8_t* cellFlags, float* injectionWeight, const uint8_t* staticFlags,
							  const float* staticBaseWeight, const float* pressure, int32_t start, int32_t count,
							  float invScale, float lowMask, float highMask, uint8_t solidFlag )
{
	for ( int32_t i = start; i < count; ++i )
	{
		uint8_t f = staticFlags[i];
		cellFlags[i] = f;
		if ( ( f & solidFlag ) != 0u )
		{
			injectionWeight[i] = 0.0f;
		}
		else
		{
			float p = fabsf( pressure[i] ) * invScale;
			float pressureMask = 1.0f - b3vSmoothstep( lowMask, highMask, p );
			injectionWeight[i] = staticBaseWeight[i] * pressureMask;
		}
	}
}

void b3vSimdMaskWeightRow( uint8_t* cellFlags, float* injectionWeight, const uint8_t* staticFlags,
						   const float* staticBaseWeight, const float* pressure, int32_t count, float invScale,
						   float lowMask, float highMask, uint8_t solidFlag )
{
#if defined( B3V_HAS_X86_SIMD )
	if ( b3vSimdHasAvx2() && count >= 8 && highMask > lowMask )
	{
		b3vSimdMaskWeightRowAvx2( cellFlags, injectionWeight, staticFlags, staticBaseWeight, pressure, count, invScale,
								  lowMask, highMask, solidFlag );
		return;
	}
	memcpy( cellFlags, staticFlags, (size_t)count );
	if ( highMask <= lowMask || count < 4 )
	{
		MaskWeightScalar( cellFlags, injectionWeight, staticFlags, staticBaseWeight, pressure, 0, count, invScale,
						  lowMask, highMask, solidFlag );
		return;
	}
	const __m128 absMask = _mm_castsi128_ps( _mm_set1_epi32( 0x7FFFFFFF ) );
	const __m128 vInvScale = _mm_set1_ps( invScale );
	const __m128 vLow = _mm_set1_ps( lowMask );
	const __m128 vSpan = _mm_set1_ps( highMask - lowMask );
	const __m128 vZero = _mm_setzero_ps();
	const __m128 vOne = _mm_set1_ps( 1.0f );
	const __m128 vThree = _mm_set1_ps( 3.0f );
	const __m128 vTwo = _mm_set1_ps( 2.0f );
	const uint32_t maskBroadcast = (uint32_t)solidFlag * 0x01010101u;
	int32_t i = 0;
	for ( ; i + 4 <= count; i += 4 )
	{
		uint32_t packed;
		memcpy( &packed, staticFlags + i, sizeof( packed ) );
		__m128 p = _mm_and_ps( _mm_loadu_ps( pressure + i ), absMask );
		p = _mm_mul_ps( p, vInvScale );
		__m128 t = _mm_div_ps( _mm_sub_ps( p, vLow ), vSpan );
		t = _mm_min_ps( _mm_max_ps( t, vZero ), vOne );
		__m128 smooth = _mm_mul_ps( _mm_mul_ps( t, t ), _mm_sub_ps( vThree, _mm_mul_ps( vTwo, t ) ) );
		__m128 w = _mm_mul_ps( _mm_loadu_ps( staticBaseWeight + i ), _mm_sub_ps( vOne, smooth ) );
		if ( ( packed & maskBroadcast ) != 0u )
		{
			__m128i b32 = UnpackBytes4ToI32( packed );
			__m128i solidMask =
				_mm_cmpeq_epi32( _mm_and_si128( b32, _mm_set1_epi32( solidFlag ) ), _mm_setzero_si128() );
			w = _mm_and_ps( w, _mm_castsi128_ps( solidMask ) );
		}
		_mm_storeu_ps( injectionWeight + i, w );
	}
	MaskWeightScalar( cellFlags, injectionWeight, staticFlags, staticBaseWeight, pressure, i, count, invScale,
					  lowMask, highMask, solidFlag );
#elif defined( B3V_HAS_NEON_SIMD )
	memcpy( cellFlags, staticFlags, (size_t)count );
	if ( highMask <= lowMask || count < 4 )
	{
		MaskWeightScalar( cellFlags, injectionWeight, staticFlags, staticBaseWeight, pressure, 0, count, invScale,
						  lowMask, highMask, solidFlag );
		return;
	}
	float invSpan = 1.0f / ( highMask - lowMask );
	float32x4_t vInvScale = vdupq_n_f32( invScale );
	float32x4_t vLow = vdupq_n_f32( lowMask );
	float32x4_t vInvSpan = vdupq_n_f32( invSpan );
	float32x4_t vZero = vdupq_n_f32( 0.0f );
	float32x4_t vOne = vdupq_n_f32( 1.0f );
	float32x4_t vThree = vdupq_n_f32( 3.0f );
	float32x4_t vTwo = vdupq_n_f32( 2.0f );
	int32_t i = 0;
	for ( ; i + 4 <= count; i += 4 )
	{
		float32x4_t p = vmulq_f32( vabsq_f32( vld1q_f32( pressure + i ) ), vInvScale );
		float32x4_t t = vmulq_f32( vsubq_f32( p, vLow ), vInvSpan );
		t = vminq_f32( vmaxq_f32( t, vZero ), vOne );
		float32x4_t smooth = vmulq_f32( vmulq_f32( t, t ), vsubq_f32( vThree, vmulq_f32( vTwo, t ) ) );
		float32x4_t w = vmulq_f32( vld1q_f32( staticBaseWeight + i ), vsubq_f32( vOne, smooth ) );
		uint32x4_t mask = { ( staticFlags[i + 0] & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
							( staticFlags[i + 1] & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
							( staticFlags[i + 2] & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
							( staticFlags[i + 3] & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u };
		w = vreinterpretq_f32_u32( vandq_u32( vreinterpretq_u32_f32( w ), mask ) );
		vst1q_f32( injectionWeight + i, w );
	}
	MaskWeightScalar( cellFlags, injectionWeight, staticFlags, staticBaseWeight, pressure, i, count, invScale,
					  lowMask, highMask, solidFlag );
#else
	MaskWeightScalar( cellFlags, injectionWeight, staticFlags, staticBaseWeight, pressure, 0, count, invScale,
					  lowMask, highMask, solidFlag );
#endif
}

static void DivergenceScalar( float* div, const float* fx, const float* fy, const float* fz, const uint8_t* flags,
							  int32_t start, int32_t count, int32_t fyStride, int32_t fzStride, float invH,
							  uint8_t solidFlag )
{
	for ( int32_t x = start; x < count; ++x )
	{
		if ( ( flags[x] & solidFlag ) != 0u )
		{
			div[x] = 0.0f;
		}
		else
		{
			float dx = fx[x + 1] - fx[x];
			float dy = fy[x + fyStride] - fy[x];
			float dz = fz[x + fzStride] - fz[x];
			div[x] = ( dx + dy + dz ) * invH;
		}
	}
}

void b3vSimdDivergenceRow( float* div, const float* fx, const float* fy, const float* fz, const uint8_t* flags,
						   int32_t count, int32_t fyStride, int32_t fzStride, float invH, uint8_t solidFlag )
{
#if defined( B3V_HAS_X86_SIMD )
	if ( b3vSimdHasAvx2() && count >= 8 )
	{
		b3vSimdDivergenceRowAvx2( div, fx, fy, fz, flags, count, fyStride, fzStride, invH, solidFlag );
		return;
	}
	const __m128 vInvH = _mm_set1_ps( invH );
	const uint32_t maskBroadcast = (uint32_t)solidFlag * 0x01010101u;
	int32_t x = 0;
	for ( ; x + 4 <= count; x += 4 )
	{
		uint32_t packed;
		memcpy( &packed, flags + x, sizeof( packed ) );
		__m128 dx = _mm_sub_ps( _mm_loadu_ps( fx + x + 1 ), _mm_loadu_ps( fx + x ) );
		__m128 dy = _mm_sub_ps( _mm_loadu_ps( fy + x + fyStride ), _mm_loadu_ps( fy + x ) );
		__m128 dz = _mm_sub_ps( _mm_loadu_ps( fz + x + fzStride ), _mm_loadu_ps( fz + x ) );
		__m128 d = _mm_mul_ps( _mm_add_ps( _mm_add_ps( dx, dy ), dz ), vInvH );
		if ( ( packed & maskBroadcast ) != 0u )
		{
			__m128i b32 = UnpackBytes4ToI32( packed );
			__m128i keep = _mm_cmpeq_epi32( _mm_and_si128( b32, _mm_set1_epi32( solidFlag ) ), _mm_setzero_si128() );
			d = _mm_and_ps( d, _mm_castsi128_ps( keep ) );
		}
		_mm_storeu_ps( div + x, d );
	}
	DivergenceScalar( div, fx, fy, fz, flags, x, count, fyStride, fzStride, invH, solidFlag );
#elif defined( B3V_HAS_NEON_SIMD )
	float32x4_t vInvH = vdupq_n_f32( invH );
	int32_t x = 0;
	for ( ; x + 4 <= count; x += 4 )
	{
		float32x4_t dx = vsubq_f32( vld1q_f32( fx + x + 1 ), vld1q_f32( fx + x ) );
		float32x4_t dy = vsubq_f32( vld1q_f32( fy + x + fyStride ), vld1q_f32( fy + x ) );
		float32x4_t dz = vsubq_f32( vld1q_f32( fz + x + fzStride ), vld1q_f32( fz + x ) );
		float32x4_t d = vmulq_f32( vaddq_f32( vaddq_f32( dx, dy ), dz ), vInvH );
		uint32x4_t keep = { ( flags[x + 0] & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
							( flags[x + 1] & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
							( flags[x + 2] & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
							( flags[x + 3] & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u };
		d = vreinterpretq_f32_u32( vandq_u32( vreinterpretq_u32_f32( d ), keep ) );
		vst1q_f32( div + x, d );
	}
	DivergenceScalar( div, fx, fy, fz, flags, x, count, fyStride, fzStride, invH, solidFlag );
#else
	DivergenceScalar( div, fx, fy, fz, flags, 0, count, fyStride, fzStride, invH, solidFlag );
#endif
}

static void GradientXScalar( float* fx, const float* p, const uint8_t* flags, int32_t start, int32_t interiorCount,
							 float invH, uint8_t solidFlag )
{
	for ( int32_t x = start; x < interiorCount; ++x )
	{
		if ( ( ( flags[x - 1] | flags[x] ) & solidFlag ) == 0u )
		{
			fx[x] -= ( p[x] - p[x - 1] ) * invH;
		}
	}
}

void b3vSimdGradientRowX( float* fx, const float* p, const uint8_t* flags, int32_t interiorCount, float invH,
						  uint8_t solidFlag )
{
#if defined( B3V_HAS_X86_SIMD )
	if ( b3vSimdHasAvx2() && interiorCount >= 8 )
	{
		b3vSimdGradientRowXAvx2( fx, p, flags, interiorCount, invH, solidFlag );
		return;
	}
	const __m128 vInvH = _mm_set1_ps( invH );
	const uint32_t maskBroadcast = (uint32_t)solidFlag * 0x01010101u;
	int32_t x = 0;
	for ( ; x + 4 <= interiorCount; x += 4 )
	{
		uint32_t f0, f1;
		memcpy( &f0, flags + x - 1, sizeof( f0 ) );
		memcpy( &f1, flags + x, sizeof( f1 ) );
		uint32_t anySolid = ( f0 | f1 ) & maskBroadcast;
		if ( anySolid == maskBroadcast )
		{
			continue;
		}
		__m128 oldF = _mm_loadu_ps( fx + x );
		__m128 diff = _mm_sub_ps( _mm_loadu_ps( p + x ), _mm_loadu_ps( p + x - 1 ) );
		__m128 newF = _mm_sub_ps( oldF, _mm_mul_ps( diff, vInvH ) );
		if ( anySolid != 0u )
		{
			__m128i b32 = UnpackBytes4ToI32( f0 | f1 );
			__m128i keepMask =
				_mm_cmpeq_epi32( _mm_and_si128( b32, _mm_set1_epi32( solidFlag ) ), _mm_setzero_si128() );
			newF = _mm_or_ps( _mm_and_ps( _mm_castsi128_ps( keepMask ), newF ),
							  _mm_andnot_ps( _mm_castsi128_ps( keepMask ), oldF ) );
		}
		_mm_storeu_ps( fx + x, newF );
	}
	GradientXScalar( fx, p, flags, x, interiorCount, invH, solidFlag );
#elif defined( B3V_HAS_NEON_SIMD )
	float32x4_t vInvH = vdupq_n_f32( invH );
	int32_t x = 0;
	for ( ; x + 4 <= interiorCount; x += 4 )
	{
		float32x4_t oldF = vld1q_f32( fx + x );
		float32x4_t diff = vsubq_f32( vld1q_f32( p + x ), vld1q_f32( p + x - 1 ) );
		float32x4_t newF = vsubq_f32( oldF, vmulq_f32( diff, vInvH ) );
		uint32x4_t keepMask = { ( ( flags[x - 1] | flags[x + 0] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flags[x + 0] | flags[x + 1] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flags[x + 1] | flags[x + 2] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flags[x + 2] | flags[x + 3] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u };
		newF = vbslq_f32( keepMask, newF, oldF );
		vst1q_f32( fx + x, newF );
	}
	GradientXScalar( fx, p, flags, x, interiorCount, invH, solidFlag );
#else
	GradientXScalar( fx, p, flags, 0, interiorCount, invH, solidFlag );
#endif
}

static void GradientStrideScalar( float* f, const float* pLo, const float* pHi, const uint8_t* flagsLo,
								  const uint8_t* flagsHi, int32_t start, int32_t count, float invH, uint8_t solidFlag )
{
	for ( int32_t x = start; x < count; ++x )
	{
		if ( ( ( flagsLo[x] | flagsHi[x] ) & solidFlag ) == 0u )
		{
			f[x] -= ( pHi[x] - pLo[x] ) * invH;
		}
	}
}

void b3vSimdGradientRowStride( float* f, const float* pLo, const float* pHi, const uint8_t* flagsLo,
							   const uint8_t* flagsHi, int32_t count, float invH, uint8_t solidFlag )
{
#if defined( B3V_HAS_X86_SIMD )
	if ( b3vSimdHasAvx2() && count >= 8 )
	{
		b3vSimdGradientRowStrideAvx2( f, pLo, pHi, flagsLo, flagsHi, count, invH, solidFlag );
		return;
	}
	const __m128 vInvH = _mm_set1_ps( invH );
	const uint32_t maskBroadcast = (uint32_t)solidFlag * 0x01010101u;
	int32_t x = 0;
	for ( ; x + 4 <= count; x += 4 )
	{
		uint32_t f0, f1;
		memcpy( &f0, flagsLo + x, sizeof( f0 ) );
		memcpy( &f1, flagsHi + x, sizeof( f1 ) );
		uint32_t anySolid = ( f0 | f1 ) & maskBroadcast;
		if ( anySolid == maskBroadcast )
		{
			continue;
		}
		__m128 oldF = _mm_loadu_ps( f + x );
		__m128 diff = _mm_sub_ps( _mm_loadu_ps( pHi + x ), _mm_loadu_ps( pLo + x ) );
		__m128 newF = _mm_sub_ps( oldF, _mm_mul_ps( diff, vInvH ) );
		if ( anySolid != 0u )
		{
			__m128i b32 = UnpackBytes4ToI32( f0 | f1 );
			__m128i keepMask =
				_mm_cmpeq_epi32( _mm_and_si128( b32, _mm_set1_epi32( solidFlag ) ), _mm_setzero_si128() );
			newF = _mm_or_ps( _mm_and_ps( _mm_castsi128_ps( keepMask ), newF ),
							  _mm_andnot_ps( _mm_castsi128_ps( keepMask ), oldF ) );
		}
		_mm_storeu_ps( f + x, newF );
	}
	GradientStrideScalar( f, pLo, pHi, flagsLo, flagsHi, x, count, invH, solidFlag );
#elif defined( B3V_HAS_NEON_SIMD )
	float32x4_t vInvH = vdupq_n_f32( invH );
	int32_t x = 0;
	for ( ; x + 4 <= count; x += 4 )
	{
		float32x4_t oldF = vld1q_f32( f + x );
		float32x4_t diff = vsubq_f32( vld1q_f32( pHi + x ), vld1q_f32( pLo + x ) );
		float32x4_t newF = vsubq_f32( oldF, vmulq_f32( diff, vInvH ) );
		uint32x4_t keepMask = { ( ( flagsLo[x + 0] | flagsHi[x + 0] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flagsLo[x + 1] | flagsHi[x + 1] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flagsLo[x + 2] | flagsHi[x + 2] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flagsLo[x + 3] | flagsHi[x + 3] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u };
		newF = vbslq_f32( keepMask, newF, oldF );
		vst1q_f32( f + x, newF );
	}
	GradientStrideScalar( f, pLo, pHi, flagsLo, flagsHi, x, count, invH, solidFlag );
#else
	GradientStrideScalar( f, pLo, pHi, flagsLo, flagsHi, 0, count, invH, solidFlag );
#endif
}

void b3vSimdDampInteriorRow( float* f, const uint8_t* flagsLo, const uint8_t* flagsHi, int32_t count, float factor,
							 uint8_t solidFlag )
{
#if defined( B3V_HAS_X86_SIMD )
	if ( b3vSimdHasAvx2() && count >= 8 )
	{
		b3vSimdDampInteriorRowAvx2( f, flagsLo, flagsHi, count, factor, solidFlag );
		return;
	}
	const __m128 vFactor = _mm_set1_ps( factor );
	const uint32_t maskBroadcast = (uint32_t)solidFlag * 0x01010101u;
	int32_t x = 0;
	for ( ; x + 4 <= count; x += 4 )
	{
		uint32_t f0, f1;
		memcpy( &f0, flagsLo + x, sizeof( f0 ) );
		memcpy( &f1, flagsHi + x, sizeof( f1 ) );
		if ( ( ( f0 | f1 ) & maskBroadcast ) == 0u )
		{
			_mm_storeu_ps( f + x, _mm_mul_ps( _mm_loadu_ps( f + x ), vFactor ) );
		}
		else
		{
			for ( int32_t lane = 0; lane < 4; ++lane )
			{
				if ( ( ( flagsLo[x + lane] | flagsHi[x + lane] ) & solidFlag ) == 0u )
				{
					f[x + lane] *= factor;
				}
			}
		}
	}
	for ( ; x < count; ++x )
	{
		if ( ( ( flagsLo[x] | flagsHi[x] ) & solidFlag ) == 0u )
		{
			f[x] *= factor;
		}
	}
#elif defined( B3V_HAS_NEON_SIMD )
	float32x4_t vFactor = vdupq_n_f32( factor );
	int32_t x = 0;
	for ( ; x + 4 <= count; x += 4 )
	{
		float32x4_t oldF = vld1q_f32( f + x );
		float32x4_t newF = vmulq_f32( oldF, vFactor );
		uint32x4_t keepMask = { ( ( flagsLo[x + 0] | flagsHi[x + 0] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flagsLo[x + 1] | flagsHi[x + 1] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flagsLo[x + 2] | flagsHi[x + 2] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flagsLo[x + 3] | flagsHi[x + 3] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u };
		vst1q_f32( f + x, vbslq_f32( keepMask, newF, oldF ) );
	}
	for ( ; x < count; ++x )
	{
		if ( ( ( flagsLo[x] | flagsHi[x] ) & solidFlag ) == 0u )
		{
			f[x] *= factor;
		}
	}
#else
	for ( int32_t x = 0; x < count; ++x )
	{
		if ( ( ( flagsLo[x] | flagsHi[x] ) & solidFlag ) == 0u )
		{
			f[x] *= factor;
		}
	}
#endif
}

static void GlobalWindInteriorScalar( float* f, const float* weightsLo, const float* weightsHi, const uint8_t* flagsLo,
									  const uint8_t* flagsHi, int32_t start, int32_t count, float target, float rateDt,
									  uint8_t solidFlag )
{
	for ( int32_t x = start; x < count; ++x )
	{
		if ( ( ( flagsLo[x] | flagsHi[x] ) & solidFlag ) == 0u )
		{
			float weight = 0.5f * ( weightsLo[x] + weightsHi[x] );
			float alpha = b3vSaturate( rateDt * weight );
			f[x] += alpha * ( target - f[x] );
		}
	}
}

void b3vSimdGlobalWindInteriorRow( float* f, const float* weightsLo, const float* weightsHi, const uint8_t* flagsLo,
								   const uint8_t* flagsHi, int32_t count, float target, float rateDt, uint8_t solidFlag )
{
#if defined( B3V_HAS_X86_SIMD )
	if ( b3vSimdHasAvx2() && count >= 8 )
	{
		b3vSimdGlobalWindInteriorRowAvx2( f, weightsLo, weightsHi, flagsLo, flagsHi, count, target, rateDt, solidFlag );
		return;
	}
	const __m128 vHalf = _mm_set1_ps( 0.5f );
	const __m128 vRateDt = _mm_set1_ps( rateDt );
	const __m128 vTarget = _mm_set1_ps( target );
	const __m128 vZero = _mm_setzero_ps();
	const __m128 vOne = _mm_set1_ps( 1.0f );
	const uint32_t maskBroadcast = (uint32_t)solidFlag * 0x01010101u;
	int32_t x = 0;
	for ( ; x + 4 <= count; x += 4 )
	{
		uint32_t f0, f1;
		memcpy( &f0, flagsLo + x, sizeof( f0 ) );
		memcpy( &f1, flagsHi + x, sizeof( f1 ) );
		uint32_t anySolid = ( f0 | f1 ) & maskBroadcast;
		if ( anySolid == maskBroadcast )
		{
			continue;
		}
		__m128 w = _mm_mul_ps( vHalf, _mm_add_ps( _mm_loadu_ps( weightsLo + x ), _mm_loadu_ps( weightsHi + x ) ) );
		__m128 alpha = _mm_min_ps( _mm_max_ps( _mm_mul_ps( vRateDt, w ), vZero ), vOne );
		__m128 oldF = _mm_loadu_ps( f + x );
		__m128 newF = _mm_add_ps( oldF, _mm_mul_ps( alpha, _mm_sub_ps( vTarget, oldF ) ) );
		if ( anySolid != 0u )
		{
			__m128i b32 = UnpackBytes4ToI32( f0 | f1 );
			__m128i keepMask =
				_mm_cmpeq_epi32( _mm_and_si128( b32, _mm_set1_epi32( solidFlag ) ), _mm_setzero_si128() );
			newF = _mm_or_ps( _mm_and_ps( _mm_castsi128_ps( keepMask ), newF ),
							  _mm_andnot_ps( _mm_castsi128_ps( keepMask ), oldF ) );
		}
		_mm_storeu_ps( f + x, newF );
	}
	GlobalWindInteriorScalar( f, weightsLo, weightsHi, flagsLo, flagsHi, x, count, target, rateDt, solidFlag );
#elif defined( B3V_HAS_NEON_SIMD )
	float32x4_t vHalf = vdupq_n_f32( 0.5f );
	float32x4_t vRateDt = vdupq_n_f32( rateDt );
	float32x4_t vTarget = vdupq_n_f32( target );
	float32x4_t vZero = vdupq_n_f32( 0.0f );
	float32x4_t vOne = vdupq_n_f32( 1.0f );
	int32_t x = 0;
	for ( ; x + 4 <= count; x += 4 )
	{
		float32x4_t w = vmulq_f32( vHalf, vaddq_f32( vld1q_f32( weightsLo + x ), vld1q_f32( weightsHi + x ) ) );
		float32x4_t alpha = vminq_f32( vmaxq_f32( vmulq_f32( vRateDt, w ), vZero ), vOne );
		float32x4_t oldF = vld1q_f32( f + x );
		float32x4_t newF = vaddq_f32( oldF, vmulq_f32( alpha, vsubq_f32( vTarget, oldF ) ) );
		uint32x4_t keepMask = { ( ( flagsLo[x + 0] | flagsHi[x + 0] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flagsLo[x + 1] | flagsHi[x + 1] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flagsLo[x + 2] | flagsHi[x + 2] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u,
								( ( flagsLo[x + 3] | flagsHi[x + 3] ) & solidFlag ) == 0u ? 0xFFFFFFFFu : 0u };
		vst1q_f32( f + x, vbslq_f32( keepMask, newF, oldF ) );
	}
	GlobalWindInteriorScalar( f, weightsLo, weightsHi, flagsLo, flagsHi, x, count, target, rateDt, solidFlag );
#else
	GlobalWindInteriorScalar( f, weightsLo, weightsHi, flagsLo, flagsHi, 0, count, target, rateDt, solidFlag );
#endif
}

int32_t b3vSimdRelaxRowRedBlack( float* pressure, const float* div, const uint8_t* flags, int32_t rowBase, int32_t xStart,
								 int32_t innerLimit, int32_t nx, int32_t sz, float h2, float relax, uint8_t solidFlag )
{
#if defined( B3V_HAS_X86_SIMD )
	if ( b3vSimdHasAvx2() && xStart + 15 < innerLimit )
	{
		return b3vSimdRelaxRowRedBlackAvx2( pressure, div, flags, rowBase, xStart, innerLimit, nx, sz, h2, relax,
											solidFlag );
	}
#else
	B3V_UNUSED( pressure );
	B3V_UNUSED( div );
	B3V_UNUSED( flags );
	B3V_UNUSED( rowBase );
	B3V_UNUSED( innerLimit );
	B3V_UNUSED( nx );
	B3V_UNUSED( sz );
	B3V_UNUSED( h2 );
	B3V_UNUSED( relax );
	B3V_UNUSED( solidFlag );
#endif
	return xStart;
}
