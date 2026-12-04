// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "vortexel_simd.h"
#include "vortexel_internal.h"

#if !defined( BOX3D_DISABLE_SIMD ) && defined( __AVX2__ )

#if defined( _MSC_VER )
#pragma warning( push, 0 )
#include <immintrin.h>
#pragma warning( pop )
#else
#include <immintrin.h>
#endif

#include <math.h>
#include <string.h>

bool b3vSimdAvx2Compiled( void )
{
	return true;
}

static __m256 LoadEven8( const float* ptr )
{
	__m256 u0 = _mm256_loadu_ps( ptr );
	__m256 u1 = _mm256_loadu_ps( ptr + 8 );
	__m256 shuf = _mm256_shuffle_ps( u0, u1, 0x88 );
	return _mm256_castpd_ps( _mm256_permute4x64_pd( _mm256_castps_pd( shuf ), 0xD8 ) );
}

static __m256 LoadOdd8( const float* ptr )
{
	__m256 u0 = _mm256_loadu_ps( ptr );
	__m256 u1 = _mm256_loadu_ps( ptr + 8 );
	__m256 shuf = _mm256_shuffle_ps( u0, u1, 0xDD );
	return _mm256_castpd_ps( _mm256_permute4x64_pd( _mm256_castps_pd( shuf ), 0xD8 ) );
}

void b3vSimdMaskWeightRowAvx2( uint8_t* cellFlags, float* injectionWeight, const uint8_t* staticFlags,
							   const float* staticBaseWeight, const float* pressure, int32_t count, float invScale,
							   float lowMask, float highMask, uint8_t solidFlag )
{
	memcpy( cellFlags, staticFlags, (size_t)count );
	const __m256 absMask = _mm256_castsi256_ps( _mm256_set1_epi32( 0x7FFFFFFF ) );
	const __m256 vInvScale = _mm256_set1_ps( invScale );
	const __m256 vLow = _mm256_set1_ps( lowMask );
	const __m256 vSpan = _mm256_set1_ps( highMask - lowMask );
	const __m256 vZero = _mm256_setzero_ps();
	const __m256 vOne = _mm256_set1_ps( 1.0f );
	const __m256 vThree = _mm256_set1_ps( 3.0f );
	const __m256 vTwo = _mm256_set1_ps( 2.0f );
	const __m256i vSolid = _mm256_set1_epi32( solidFlag );
	const uint64_t mask64 = (uint64_t)solidFlag * 0x0101010101010101ull;
	int32_t i = 0;

	for ( ; i + 8 <= count; i += 8 )
	{
		uint64_t packed;
		memcpy( &packed, staticFlags + i, sizeof( packed ) );
		__m256 p = _mm256_and_ps( _mm256_loadu_ps( pressure + i ), absMask );
		p = _mm256_mul_ps( p, vInvScale );
		__m256 t = _mm256_div_ps( _mm256_sub_ps( p, vLow ), vSpan );
		t = _mm256_min_ps( _mm256_max_ps( t, vZero ), vOne );
		__m256 smooth = _mm256_mul_ps( _mm256_mul_ps( t, t ), _mm256_sub_ps( vThree, _mm256_mul_ps( vTwo, t ) ) );
		__m256 w = _mm256_mul_ps( _mm256_loadu_ps( staticBaseWeight + i ), _mm256_sub_ps( vOne, smooth ) );
		if ( ( packed & mask64 ) != 0ull )
		{
			__m128i b = _mm_cvtsi64_si128( (int64_t)packed );
			__m256i b32 = _mm256_cvtepu8_epi32( b );
			__m256i keep = _mm256_cmpeq_epi32( _mm256_and_si256( b32, vSolid ), _mm256_setzero_si256() );
			w = _mm256_and_ps( w, _mm256_castsi256_ps( keep ) );
		}
		_mm256_storeu_ps( injectionWeight + i, w );
	}

	for ( ; i < count; ++i )
	{
		if ( ( staticFlags[i] & solidFlag ) != 0u )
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

void b3vSimdDivergenceRowAvx2( float* div, const float* fx, const float* fy, const float* fz, const uint8_t* flags,
							   int32_t count, int32_t fyStride, int32_t fzStride, float invH, uint8_t solidFlag )
{
	const __m256 vInvH = _mm256_set1_ps( invH );
	const __m256i vSolid = _mm256_set1_epi32( solidFlag );
	const uint64_t mask64 = (uint64_t)solidFlag * 0x0101010101010101ull;
	int32_t x = 0;

	for ( ; x + 8 <= count; x += 8 )
	{
		uint64_t packed;
		memcpy( &packed, flags + x, sizeof( packed ) );
		__m256 dx = _mm256_sub_ps( _mm256_loadu_ps( fx + x + 1 ), _mm256_loadu_ps( fx + x ) );
		__m256 dy = _mm256_sub_ps( _mm256_loadu_ps( fy + x + fyStride ), _mm256_loadu_ps( fy + x ) );
		__m256 dz = _mm256_sub_ps( _mm256_loadu_ps( fz + x + fzStride ), _mm256_loadu_ps( fz + x ) );
		__m256 d = _mm256_mul_ps( _mm256_add_ps( _mm256_add_ps( dx, dy ), dz ), vInvH );
		if ( ( packed & mask64 ) != 0ull )
		{
			__m128i b = _mm_cvtsi64_si128( (int64_t)packed );
			__m256i b32 = _mm256_cvtepu8_epi32( b );
			__m256i keep = _mm256_cmpeq_epi32( _mm256_and_si256( b32, vSolid ), _mm256_setzero_si256() );
			d = _mm256_and_ps( d, _mm256_castsi256_ps( keep ) );
		}
		_mm256_storeu_ps( div + x, d );
	}

	for ( ; x < count; ++x )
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

void b3vSimdGradientRowXAvx2( float* fx, const float* p, const uint8_t* flags, int32_t interiorCount, float invH,
							  uint8_t solidFlag )
{
	const __m256 vInvH = _mm256_set1_ps( invH );
	const __m256i vSolid = _mm256_set1_epi32( solidFlag );
	const uint64_t mask64 = (uint64_t)solidFlag * 0x0101010101010101ull;
	int32_t x = 0;

	for ( ; x + 8 <= interiorCount; x += 8 )
	{
		uint64_t f0, f1;
		memcpy( &f0, flags + x - 1, sizeof( f0 ) );
		memcpy( &f1, flags + x, sizeof( f1 ) );
		uint64_t anySolid = ( f0 | f1 ) & mask64;
		if ( anySolid == mask64 )
		{
			continue;
		}
		__m256 oldF = _mm256_loadu_ps( fx + x );
		__m256 diff = _mm256_sub_ps( _mm256_loadu_ps( p + x ), _mm256_loadu_ps( p + x - 1 ) );
		__m256 newF = _mm256_sub_ps( oldF, _mm256_mul_ps( diff, vInvH ) );
		if ( anySolid != 0ull )
		{
			__m128i b = _mm_cvtsi64_si128( (int64_t)( f0 | f1 ) );
			__m256i b32 = _mm256_cvtepu8_epi32( b );
			__m256i keep = _mm256_cmpeq_epi32( _mm256_and_si256( b32, vSolid ), _mm256_setzero_si256() );
			newF = _mm256_blendv_ps( oldF, newF, _mm256_castsi256_ps( keep ) );
		}
		_mm256_storeu_ps( fx + x, newF );
	}

	for ( ; x < interiorCount; ++x )
	{
		if ( ( ( flags[x - 1] | flags[x] ) & solidFlag ) == 0u )
		{
			fx[x] -= ( p[x] - p[x - 1] ) * invH;
		}
	}
}

void b3vSimdGradientRowStrideAvx2( float* f, const float* pLo, const float* pHi, const uint8_t* flagsLo,
								   const uint8_t* flagsHi, int32_t count, float invH, uint8_t solidFlag )
{
	const __m256 vInvH = _mm256_set1_ps( invH );
	const __m256i vSolid = _mm256_set1_epi32( solidFlag );
	const uint64_t mask64 = (uint64_t)solidFlag * 0x0101010101010101ull;
	int32_t x = 0;

	for ( ; x + 8 <= count; x += 8 )
	{
		uint64_t f0, f1;
		memcpy( &f0, flagsLo + x, sizeof( f0 ) );
		memcpy( &f1, flagsHi + x, sizeof( f1 ) );
		uint64_t anySolid = ( f0 | f1 ) & mask64;
		if ( anySolid == mask64 )
		{
			continue;
		}
		__m256 oldF = _mm256_loadu_ps( f + x );
		__m256 diff = _mm256_sub_ps( _mm256_loadu_ps( pHi + x ), _mm256_loadu_ps( pLo + x ) );
		__m256 newF = _mm256_sub_ps( oldF, _mm256_mul_ps( diff, vInvH ) );
		if ( anySolid != 0ull )
		{
			__m128i b = _mm_cvtsi64_si128( (int64_t)( f0 | f1 ) );
			__m256i b32 = _mm256_cvtepu8_epi32( b );
			__m256i keep = _mm256_cmpeq_epi32( _mm256_and_si256( b32, vSolid ), _mm256_setzero_si256() );
			newF = _mm256_blendv_ps( oldF, newF, _mm256_castsi256_ps( keep ) );
		}
		_mm256_storeu_ps( f + x, newF );
	}

	for ( ; x < count; ++x )
	{
		if ( ( ( flagsLo[x] | flagsHi[x] ) & solidFlag ) == 0u )
		{
			f[x] -= ( pHi[x] - pLo[x] ) * invH;
		}
	}
}

void b3vSimdDampInteriorRowAvx2( float* f, const uint8_t* flagsLo, const uint8_t* flagsHi, int32_t count, float factor,
								 uint8_t solidFlag )
{
	const __m256 vFactor = _mm256_set1_ps( factor );
	const uint64_t mask64 = (uint64_t)solidFlag * 0x0101010101010101ull;
	int32_t x = 0;

	for ( ; x + 8 <= count; x += 8 )
	{
		uint64_t f0, f1;
		memcpy( &f0, flagsLo + x, sizeof( f0 ) );
		memcpy( &f1, flagsHi + x, sizeof( f1 ) );
		if ( ( ( f0 | f1 ) & mask64 ) == 0ull )
		{
			_mm256_storeu_ps( f + x, _mm256_mul_ps( _mm256_loadu_ps( f + x ), vFactor ) );
		}
		else
		{
			for ( int32_t lane = 0; lane < 8; ++lane )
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
}

void b3vSimdGlobalWindInteriorRowAvx2( float* f, const float* weightsLo, const float* weightsHi, const uint8_t* flagsLo,
									   const uint8_t* flagsHi, int32_t count, float target, float rateDt,
									   uint8_t solidFlag )
{
	const __m256 vHalf = _mm256_set1_ps( 0.5f );
	const __m256 vRateDt = _mm256_set1_ps( rateDt );
	const __m256 vTarget = _mm256_set1_ps( target );
	const __m256 vZero = _mm256_setzero_ps();
	const __m256 vOne = _mm256_set1_ps( 1.0f );
	const __m256i vSolid = _mm256_set1_epi32( solidFlag );
	const uint64_t mask64 = (uint64_t)solidFlag * 0x0101010101010101ull;
	int32_t x = 0;

	for ( ; x + 8 <= count; x += 8 )
	{
		uint64_t f0, f1;
		memcpy( &f0, flagsLo + x, sizeof( f0 ) );
		memcpy( &f1, flagsHi + x, sizeof( f1 ) );
		uint64_t anySolid = ( f0 | f1 ) & mask64;
		if ( anySolid == mask64 )
		{
			continue;
		}
		__m256 w =
			_mm256_mul_ps( vHalf, _mm256_add_ps( _mm256_loadu_ps( weightsLo + x ), _mm256_loadu_ps( weightsHi + x ) ) );
		__m256 alpha = _mm256_min_ps( _mm256_max_ps( _mm256_mul_ps( vRateDt, w ), vZero ), vOne );
		__m256 oldF = _mm256_loadu_ps( f + x );
		__m256 newF = _mm256_add_ps( oldF, _mm256_mul_ps( alpha, _mm256_sub_ps( vTarget, oldF ) ) );
		if ( anySolid != 0ull )
		{
			__m128i b = _mm_cvtsi64_si128( (int64_t)( f0 | f1 ) );
			__m256i b32 = _mm256_cvtepu8_epi32( b );
			__m256i keep = _mm256_cmpeq_epi32( _mm256_and_si256( b32, vSolid ), _mm256_setzero_si256() );
			newF = _mm256_blendv_ps( oldF, newF, _mm256_castsi256_ps( keep ) );
		}
		_mm256_storeu_ps( f + x, newF );
	}

	for ( ; x < count; ++x )
	{
		if ( ( ( flagsLo[x] | flagsHi[x] ) & solidFlag ) == 0u )
		{
			float weight = 0.5f * ( weightsLo[x] + weightsHi[x] );
			float alpha = b3vSaturate( rateDt * weight );
			f[x] += alpha * ( target - f[x] );
		}
	}
}

int32_t b3vSimdRelaxRowRedBlackAvx2( float* pressure, const float* div, const uint8_t* flags, int32_t rowBase,
									 int32_t xStart, int32_t innerLimit, int32_t nx, int32_t sz, float h2, float relax,
									 uint8_t solidFlag )
{
	const __m128i solidVec = _mm_set1_epi8( (char)solidFlag );
	const __m256 vH2 = _mm256_set1_ps( h2 );
	const __m256 vSix = _mm256_set1_ps( 6.0f );
	const __m256 vRelax = _mm256_set1_ps( relax );
	const __m256i shiftPerm = _mm256_setr_epi32( 0, 0, 1, 2, 3, 4, 5, 6 );
	int32_t x = xStart;

	for ( ; x + 15 < innerLimit; x += 16 )
	{
		int32_t c = rowBase + x;
		__m128i fCenter = _mm_loadu_si128( (const __m128i*)( flags + c ) );
		__m128i fLeft = _mm_loadu_si128( (const __m128i*)( flags + c - 1 ) );
		__m128i fRight = _mm_loadu_si128( (const __m128i*)( flags + c + 1 ) );
		__m128i fDown = _mm_loadu_si128( (const __m128i*)( flags + c - nx ) );
		__m128i fUp = _mm_loadu_si128( (const __m128i*)( flags + c + nx ) );
		__m128i fBack = _mm_loadu_si128( (const __m128i*)( flags + c - sz ) );
		__m128i fFront = _mm_loadu_si128( (const __m128i*)( flags + c + sz ) );
		__m128i fAny = _mm_or_si128( _mm_or_si128( _mm_or_si128( fCenter, fLeft ), _mm_or_si128( fRight, fDown ) ),
									 _mm_or_si128( _mm_or_si128( fUp, fBack ), fFront ) );
		if ( _mm_testz_si128( fAny, solidVec ) == 0 )
		{
			return x;
		}

		__m256 pu0 = _mm256_loadu_ps( pressure + c );
		__m256 pu1 = _mm256_loadu_ps( pressure + c + 8 );
		__m256 pCenter = _mm256_castpd_ps(
			_mm256_permute4x64_pd( _mm256_castps_pd( _mm256_shuffle_ps( pu0, pu1, 0x88 ) ), 0xD8 ) );
		__m256 pRight = _mm256_castpd_ps(
			_mm256_permute4x64_pd( _mm256_castps_pd( _mm256_shuffle_ps( pu0, pu1, 0xDD ) ), 0xD8 ) );
		__m256 pLeft = _mm256_blend_ps( _mm256_permutevar8x32_ps( pRight, shiftPerm ),
										_mm256_broadcast_ss( pressure + c - 1 ), 0x01 );

		__m256 pDown = LoadEven8( pressure + c - nx );
		__m256 pUp = LoadEven8( pressure + c + nx );
		__m256 pBack = LoadEven8( pressure + c - sz );
		__m256 pFront = LoadEven8( pressure + c + sz );
		__m256 d = LoadEven8( div + c );

		__m256 sum = _mm256_add_ps(
			_mm256_add_ps( _mm256_add_ps( _mm256_add_ps( pLeft, pRight ), pDown ), pUp ),
			_mm256_add_ps( pBack, pFront ) );
		__m256 target = _mm256_div_ps( _mm256_sub_ps( sum, _mm256_mul_ps( vH2, d ) ), vSix );
		__m256 pNew = _mm256_add_ps( pCenter, _mm256_mul_ps( vRelax, _mm256_sub_ps( target, pCenter ) ) );

		__m256 pe = _mm256_castpd_ps( _mm256_permute4x64_pd( _mm256_castps_pd( pNew ), 0xD8 ) );
		__m256 po = _mm256_castpd_ps( _mm256_permute4x64_pd( _mm256_castps_pd( pRight ), 0xD8 ) );
		_mm256_storeu_ps( pressure + c, _mm256_unpacklo_ps( pe, po ) );
		_mm256_storeu_ps( pressure + c + 8, _mm256_unpackhi_ps( pe, po ) );
	}

	return x;
}

#else

bool b3vSimdAvx2Compiled( void )
{
	return false;
}

void b3vSimdMaskWeightRowAvx2( uint8_t* cellFlags, float* injectionWeight, const uint8_t* staticFlags,
							   const float* staticBaseWeight, const float* pressure, int32_t count, float invScale,
							   float lowMask, float highMask, uint8_t solidFlag )
{
	B3V_UNUSED( cellFlags );
	B3V_UNUSED( injectionWeight );
	B3V_UNUSED( staticFlags );
	B3V_UNUSED( staticBaseWeight );
	B3V_UNUSED( pressure );
	B3V_UNUSED( count );
	B3V_UNUSED( invScale );
	B3V_UNUSED( lowMask );
	B3V_UNUSED( highMask );
	B3V_UNUSED( solidFlag );
}

void b3vSimdDivergenceRowAvx2( float* div, const float* fx, const float* fy, const float* fz, const uint8_t* flags,
							   int32_t count, int32_t fyStride, int32_t fzStride, float invH, uint8_t solidFlag )
{
	B3V_UNUSED( div );
	B3V_UNUSED( fx );
	B3V_UNUSED( fy );
	B3V_UNUSED( fz );
	B3V_UNUSED( flags );
	B3V_UNUSED( count );
	B3V_UNUSED( fyStride );
	B3V_UNUSED( fzStride );
	B3V_UNUSED( invH );
	B3V_UNUSED( solidFlag );
}

void b3vSimdGradientRowXAvx2( float* fx, const float* p, const uint8_t* flags, int32_t interiorCount, float invH,
							  uint8_t solidFlag )
{
	B3V_UNUSED( fx );
	B3V_UNUSED( p );
	B3V_UNUSED( flags );
	B3V_UNUSED( interiorCount );
	B3V_UNUSED( invH );
	B3V_UNUSED( solidFlag );
}

void b3vSimdGradientRowStrideAvx2( float* f, const float* pLo, const float* pHi, const uint8_t* flagsLo,
								   const uint8_t* flagsHi, int32_t count, float invH, uint8_t solidFlag )
{
	B3V_UNUSED( f );
	B3V_UNUSED( pLo );
	B3V_UNUSED( pHi );
	B3V_UNUSED( flagsLo );
	B3V_UNUSED( flagsHi );
	B3V_UNUSED( count );
	B3V_UNUSED( invH );
	B3V_UNUSED( solidFlag );
}

void b3vSimdDampInteriorRowAvx2( float* f, const uint8_t* flagsLo, const uint8_t* flagsHi, int32_t count, float factor,
								 uint8_t solidFlag )
{
	B3V_UNUSED( f );
	B3V_UNUSED( flagsLo );
	B3V_UNUSED( flagsHi );
	B3V_UNUSED( count );
	B3V_UNUSED( factor );
	B3V_UNUSED( solidFlag );
}

void b3vSimdGlobalWindInteriorRowAvx2( float* f, const float* weightsLo, const float* weightsHi, const uint8_t* flagsLo,
									   const uint8_t* flagsHi, int32_t count, float target, float rateDt,
									   uint8_t solidFlag )
{
	B3V_UNUSED( f );
	B3V_UNUSED( weightsLo );
	B3V_UNUSED( weightsHi );
	B3V_UNUSED( flagsLo );
	B3V_UNUSED( flagsHi );
	B3V_UNUSED( count );
	B3V_UNUSED( target );
	B3V_UNUSED( rateDt );
	B3V_UNUSED( solidFlag );
}

int32_t b3vSimdRelaxRowRedBlackAvx2( float* pressure, const float* div, const uint8_t* flags, int32_t rowBase,
									 int32_t xStart, int32_t innerLimit, int32_t nx, int32_t sz, float h2, float relax,
									 uint8_t solidFlag )
{
	B3V_UNUSED( pressure );
	B3V_UNUSED( div );
	B3V_UNUSED( flags );
	B3V_UNUSED( rowBase );
	B3V_UNUSED( xStart );
	B3V_UNUSED( innerLimit );
	B3V_UNUSED( nx );
	B3V_UNUSED( sz );
	B3V_UNUSED( h2 );
	B3V_UNUSED( relax );
	B3V_UNUSED( solidFlag );
	return xStart;
}

#endif
