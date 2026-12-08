// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "storm_sailer_sim.h"

#include "storm_sailer_air.h"

#include <math.h>
#include <string.h>

namespace storm
{
namespace
{
// Outward part of the wind: the Tree gives no more than 25 m/s.
constexpr float kOutShare = 25.0f / 43.0116f;
constexpr float kOutMax = 25.0f;

// Fluid grid: staggered, semi-Lagrangian advection, pressure projection.
constexpr int kN = 128;
constexpr float kL = 16500.0f;
constexpr float kH = 2.0f * kL / kN;
constexpr float kFdt = 3.0f;
constexpr int kNU = ( kN + 1 ) * kN;
constexpr int kNV = kN * ( kN + 1 );
constexpr float kRelax = 120.0f;	  // the wind goes to its new state in about this many seconds
constexpr float kTauCore = 9.0f;  // near a tornado core the tower holds the wind at once

// Eddies of the wild towers.
constexpr float kEddyAmp = 0.4f, kEddyHalf = 35.0f, kEddyLife = 300.0f, kEddyCore = 420.0f, kEddyCut = 2600.0f;

// Turbulence from the flow itself (Rayleigh rule).
constexpr float kShearKappa = 0.1f, kShearPeriod = 24.0f, kShearReach = 1500.0f, kShearTol = 40000.0f;
constexpr float kShearDr = 750.0f, kShearR0 = 3000.0f;
constexpr int kShearN = 15;

constexpr float kSet2 = 0.45f, kSet1 = 0.15f, kEye1 = 9.0f, kLockIn = 150.0f, kMidR = 8300.0f;
constexpr float kIsleR[16] = { 12000, 13300, 12500, 13800, 12300, 13500, 12700, 14000,
							   12400, 13600, 12600, 13900, 12200, 13200, 12400, 13400 };

float BaseW( float r )
{
	if ( r <= kRt )
		return 60.0f;
	if ( r <= kR1 )
		return 60.0f + ( 49.5f - 60.0f ) * ( r - kRt ) / ( kR1 - kRt );
	if ( r <= kR2 )
		return 49.5f + ( 38.0f - 49.5f ) * ( r - kR1 ) / ( kR2 - kR1 );
	if ( r <= kRkm )
		return 38.0f + ( 29.0f - 38.0f ) * ( r - kR2 ) / ( kRkm - kR2 );
	return 29.0f;
}

float RimFade( float r )
{
	return r <= kRkm ? 1.0f : fmaxf( 0.0f, 1.0f - ( r - kRkm ) / 600.0f );
}

float Outflow( float r )
{
	return fminf( kOutMax, kOutShare * BaseW( r ) ) * r / ( r + 375.0f );
}

// Lamb-Oseen vortex: a solid core, 1/r outside.
void VortexVel( float vx, float vy, float G, float a, float x, float y, float* ox, float* oy )
{
	float dx = x - vx, dy = y - vy, r2 = dx * dx + dy * dy;
	if ( r2 < 1.0f )
	{
		*ox = 0.0f;
		*oy = 0.0f;
		return;
	}
	float k = G * ( 1.0f - expf( -r2 / ( a * a ) ) ) / r2;
	*ox = -dy * k;
	*oy = dx * k;
}

constexpr float kTreeG = -198000.0f;
constexpr float kTreeA = 2250.0f;
} // namespace

float Wrap( float a )
{
	a = fmodf( a, kTau );
	return a < 0.0f ? a + kTau : a;
}

float AngleDiff( float a, float b )
{
	float d = Wrap( a - b );
	return d > kPi ? d - kTau : d;
}

Storm::Storm()
{
	for ( int k = 0; k < 8; ++k )
	{
		float th = (float)k * kTau / 8.0f;
		towers.push_back( { kRing1, k, kR1, th, kR1 * cosf( th ), kR1 * sinf( th ), 54888.0f, 525.0f, 1.0f, 1.0f, true,
							true, false, 0.0f, 1.0f } );
	}
	for ( int k = 0; k < 16; ++k )
	{
		float th = Deg( 11.25f ) + (float)k * kTau / 16.0f;
		towers.push_back( { kRing2, k, kR2, th, kR2 * cosf( th ), kR2 * sinf( th ), -34131.0f, 400.0f, 1.0f, 1.0f, true,
							false, false, 0.0f, 1.0f } );
	}

	// 16 islands in the outer zone, each on the ray between two outer towers. Each holds the control seat of the
	// tower on its clockwise side, and one key fragment.
	for ( int k = 0; k < 16; ++k )
	{
		float th = Deg( 202.5f - 22.5f * (float)k ), r = kIsleR[k];
		docks.push_back( { kDockIsle, false, (char)( 'A' + k ), k, r, th, r * cosf( th ), r * sinf( th ), false, true,
						   8 + ( 24 - k ) % 16, -1 } );
	}
	// 8 islands in the middle zone. Middle island j holds the seat of the inner towers in front of it.
	for ( int k = 0; k < 8; ++k )
	{
		float th = Deg( 9.0f + 45.0f * (float)k ), r = kMidR;
		docks.push_back(
			{ kDockIsle, true, (char)( 'a' + k ), k, r, th, r * cosf( th ), r * sinf( th ), false, false, -1, -1 } );
	}
	// Locks on ring 1: a long float beside an inner tower. The lock hauls the vessel through the calm of the ring.
	for ( int k = 0; k < 8; ++k )
	{
		int t = ( k + 1 ) % 8;
		float th = towers[t].th + Deg( kEye1 ), r = kR1 - kLockIn;
		docks.push_back(
			{ kDockLock, false, (char)( '1' + k ), k, r, th, r * cosf( th ), r * sinf( th ), false, false, -1, t } );
	}

	m_u.assign( kNU, 0.0f );
	m_u0 = m_bu = m_tu = m_fu = m_au = m_eu = m_u;
	m_v.assign( kNV, 0.0f );
	m_v0 = m_bv = m_tv = m_fv = m_av = m_ev = m_v;
	m_q.assign( kN * kN, 0.0f );
	m_src.assign( kN * kN, 0.0f );
	m_shearD.assign( 16 * kShearN, 0.0f );
	m_shearC.assign( 16 * ( kShearN + 1 ), 0.0f );
}

float Storm::Random()
{
	m_seed = m_seed * 1664525u + 1013904223u;
	return (float)( (double)m_seed / 4294967296.0 );
}

float Storm::LayerHeight( float W ) const
{
	float dU = ( 1.0f - spec.slow ) * W;
	float dr = ( spec.densRatio - 1.0f ) / ( ( spec.densRatio + 1.0f ) * 0.5f );
	return 0.25f * dU * dU / ( 9.81f * dr );
}

float Storm::DepthFrac( float W, float depth ) const
{
	return Clamp( depth / fmaxf( LayerHeight( W ), 1.0e-6f ), 0.0f, 1.0f );
}

float Storm::SampleU( const float* A, float x, float y ) const
{
	float gx = ( x + kL ) / kH, gy = ( y + kL ) / kH - 0.5f;
	gx = Clamp( gx, 0.0f, (float)kN );
	gy = Clamp( gy, 0.0f, (float)( kN - 1 ) );
	int i = (int)gx < kN - 1 ? (int)gx : kN - 1;
	int j = (int)gy < kN - 2 ? (int)gy : kN - 2;
	float fx = gx - (float)i, fy = gy - (float)j;
	int k = j * ( kN + 1 ) + i;
	return ( A[k] * ( 1.0f - fx ) + A[k + 1] * fx ) * ( 1.0f - fy ) +
		   ( A[k + kN + 1] * ( 1.0f - fx ) + A[k + kN + 2] * fx ) * fy;
}

float Storm::SampleV( const float* A, float x, float y ) const
{
	float gx = ( x + kL ) / kH - 0.5f, gy = ( y + kL ) / kH;
	gx = Clamp( gx, 0.0f, (float)( kN - 1 ) );
	gy = Clamp( gy, 0.0f, (float)kN );
	int i = (int)gx < kN - 2 ? (int)gx : kN - 2;
	int j = (int)gy < kN - 1 ? (int)gy : kN - 1;
	float fx = gx - (float)i, fy = gy - (float)j;
	int k = j * kN + i;
	return ( A[k] * ( 1.0f - fx ) + A[k + 1] * fx ) * ( 1.0f - fy ) + ( A[k + kN] * ( 1.0f - fx ) + A[k + kN + 1] * fx ) * fy;
}

void Storm::AdvectFrom( const float* AU, const float* AV )
{
	for ( int j = 0; j < kN; ++j )
	{
		for ( int i = 0; i <= kN; ++i )
		{
			float x = -kL + (float)i * kH, y = -kL + ( (float)j + 0.5f ) * kH;
			int k = j * ( kN + 1 ) + i;
			float u = AU[k], v = SampleV( AV, x, y );
			m_tu[k] = SampleU( AU, x - u * kFdt, y - v * kFdt );
		}
	}
	for ( int j = 0; j <= kN; ++j )
	{
		for ( int i = 0; i < kN; ++i )
		{
			float x = -kL + ( (float)i + 0.5f ) * kH, y = -kL + (float)j * kH;
			int k = j * kN + i;
			float v = AV[k], u = SampleU( AU, x, y );
			m_tv[k] = SampleV( AV, x - u * kFdt, y - v * kFdt );
		}
	}
}

void Storm::Project( int iters )
{
	const float om = 1.7f;
	float* U = m_u.data();
	float* V = m_v.data();
	float* Q = m_q.data();
	for ( int it = 0; it < iters; ++it )
	{
		for ( int j = 0; j < kN; ++j )
		{
			for ( int i = 0; i < kN; ++i )
			{
				int k = j * kN + i;
				float d = ( U[j * ( kN + 1 ) + i + 1] - U[j * ( kN + 1 ) + i] + V[( j + 1 ) * kN + i] - V[k] ) - m_src[k];
				int n = 0;
				float s = 0.0f;
				if ( i > 0 )
				{
					n++;
					s += Q[k - 1];
				}
				if ( i < kN - 1 )
				{
					n++;
					s += Q[k + 1];
				}
				if ( j > 0 )
				{
					n++;
					s += Q[k - kN];
				}
				if ( j < kN - 1 )
				{
					n++;
					s += Q[k + kN];
				}
				Q[k] += om * ( ( s - d ) / (float)n - Q[k] );
			}
		}
	}
	for ( int j = 0; j < kN; ++j )
	{
		for ( int i = 1; i < kN; ++i )
		{
			U[j * ( kN + 1 ) + i] -= Q[j * kN + i] - Q[j * kN + i - 1];
		}
	}
	for ( int j = 1; j < kN; ++j )
	{
		for ( int i = 0; i < kN; ++i )
		{
			V[j * kN + i] -= Q[j * kN + i] - Q[( j - 1 ) * kN + i];
		}
	}
}

float Storm::PinRate( float x, float y ) const
{
	float a = kFdt / kRelax, b = kFdt / kTauCore;
	float m = expf( -( x * x + y * y ) / ( 3300.0f * 3300.0f ) );
	for ( const Tower& t : towers )
	{
		float d2 = ( x - t.x ) * ( x - t.x ) + ( y - t.y ) * ( y - t.y );
		m = fmaxf( m, expf( -d2 / ( 9.0f * t.a * t.a ) ) );
	}
	return a + ( b - a ) * m;
}

void Storm::Build()
{
	int count = (int)towers.size();
	m_towerU.assign( (size_t)count * kNU, 0.0f );
	m_towerV.assign( (size_t)count * kNV, 0.0f );
	float ox, oy;
	for ( int j = 0; j < kN; ++j )
	{
		for ( int i = 0; i <= kN; ++i )
		{
			int k = j * ( kN + 1 ) + i;
			float x = -kL + (float)i * kH, y = -kL + ( (float)j + 0.5f ) * kH, r = hypotf( x, y );
			float f = ( i == 0 || i == kN ) ? 0.0f : RimFade( r );
			float w = Outflow( r );
			VortexVel( 0.0f, 0.0f, kTreeG, kTreeA, x, y, &ox, &oy );
			m_bu[k] = f * ( w * x / ( r > 0.0f ? r : 1.0f ) + ox );
			m_au[k] = PinRate( x, y );
			for ( int n = 0; n < count; ++n )
			{
				const Tower& t = towers[n];
				VortexVel( t.x, t.y, t.G, t.a, x, y, &ox, &oy );
				m_towerU[(size_t)n * kNU + k] = f * ox;
			}
		}
	}
	for ( int j = 0; j <= kN; ++j )
	{
		for ( int i = 0; i < kN; ++i )
		{
			int k = j * kN + i;
			float x = -kL + ( (float)i + 0.5f ) * kH, y = -kL + (float)j * kH, r = hypotf( x, y );
			float f = ( j == 0 || j == kN ) ? 0.0f : RimFade( r );
			float w = Outflow( r );
			VortexVel( 0.0f, 0.0f, kTreeG, kTreeA, x, y, &ox, &oy );
			m_bv[k] = f * ( w * y / ( r > 0.0f ? r : 1.0f ) + oy );
			m_av[k] = PinRate( x, y );
			for ( int n = 0; n < count; ++n )
			{
				const Tower& t = towers[n];
				VortexVel( t.x, t.y, t.G, t.a, x, y, &ox, &oy );
				m_towerV[(size_t)n * kNV + k] = f * oy;
			}
		}
	}
	m_built = true;
}

// Target wind for the present state of the towers, and the drive force that holds it.
void Storm::Target()
{
	m_u0 = m_bu;
	m_v0 = m_bv;
	int count = (int)towers.size();
	for ( int n = 0; n < count; ++n )
	{
		float s = towers[n].s;
		if ( s == 0.0f )
		{
			continue;
		}
		const float* U = m_towerU.data() + (size_t)n * kNU;
		const float* V = m_towerV.data() + (size_t)n * kNV;
		for ( int k = 0; k < kNU; ++k )
		{
			m_u0[k] += s * U[k];
		}
		for ( int k = 0; k < kNV; ++k )
		{
			m_v0[k] += s * V[k];
		}
	}
	for ( int j = 0; j < kN; ++j )
	{
		for ( int i = 0; i < kN; ++i )
		{
			int a = j * ( kN + 1 ) + i, b = j * kN + i;
			m_src[b] = m_u0[a + 1] - m_u0[a] + m_v0[b + kN] - m_v0[b];
		}
	}
	AdvectFrom( m_u0.data(), m_v0.data() );
	for ( int k = 0; k < kNU; ++k )
	{
		m_fu[k] = ( m_u0[k] - m_tu[k] ) / kFdt;
	}
	for ( int k = 0; k < kNV; ++k )
	{
		m_fv[k] = ( m_v0[k] - m_tv[k] ) / kFdt;
	}
}

void Storm::FluidInit()
{
	if ( m_built == false )
	{
		Build();
	}
	Target();
	m_u = m_u0;
	m_v = m_v0;
	memset( m_q.data(), 0, m_q.size() * sizeof( float ) );
	m_fluidAcc = 0.0f;
}

void Storm::FluidStep()
{
	AdvectFrom( m_u.data(), m_v.data() );
	for ( int j = 0; j < kN; ++j )
	{
		for ( int i = 1; i < kN; ++i )
		{
			int k = j * ( kN + 1 ) + i;
			m_u[k] = ( 1.0f - m_au[k] ) * ( m_tu[k] + kFdt * m_fu[k] ) + m_au[k] * m_u0[k];
		}
	}
	for ( int j = 1; j < kN; ++j )
	{
		for ( int i = 0; i < kN; ++i )
		{
			int k = j * kN + i;
			m_v[k] = ( 1.0f - m_av[k] ) * ( m_tv[k] + kFdt * m_fv[k] ) + m_av[k] * m_v0[k];
		}
	}
	Project( 24 );
}

// A wild tower surges. Circulation is conserved, so each surge sheds an eddy of the opposite sense (Kelvin). The
// eddies go with the wind and fade. A tower that a key has set is steady and sheds none.
void Storm::StepEddies( float dt )
{
	for ( Tower& t : towers )
	{
		if ( t.wild == false || t.calm || fabsf( t.s ) < 0.05f )
		{
			continue;
		}
		if ( t.phSet == false )
		{
			t.ph = kEddyHalf * Random();
			t.sgn = Random() < 0.5f ? 1.0f : -1.0f;
			t.phSet = true;
		}
		t.ph -= dt;
		if ( t.ph <= 0.0f )
		{
			t.ph = kEddyHalf * ( 0.6f + 0.8f * Random() );
			t.sgn = -t.sgn;
			float r = t.r + 2.0f * t.a + 300.0f * Random();
			float a = t.th + ( Random() - 0.5f ) * 0.06f;
			float G = t.sgn * kEddyAmp * fabsf( t.G * t.s ) * ( 0.6f + 0.8f * Random() );
			eddies.push_back( { r * cosf( a ), r * sinf( a ), G, 0.0f, 0.0f, false } );
		}
	}
	StepShear( dt );

	memset( m_eu.data(), 0, m_eu.size() * sizeof( float ) );
	memset( m_ev.data(), 0, m_ev.size() * sizeof( float ) );
	const float c2 = kEddyCut * kEddyCut, a2 = kEddyCore * kEddyCore;
	size_t m = 0;
	for ( size_t n = 0; n < eddies.size(); ++n )
	{
		Eddy e = eddies[n];
		e.age += dt;
		e.x += SampleU( m_u.data(), e.x, e.y ) * dt;
		e.y += SampleV( m_v.data(), e.x, e.y ) * dt;
		float r = hypotf( e.x, e.y );
		if ( e.age > kEddyLife || r > kRkm + 400.0f || r < kRtree || ( e.rmax > 0.0f && r > e.rmax ) )
		{
			continue;
		}
		eddies[m++] = e;
		float g = e.G * ( 1.0f - e.age / kEddyLife );
		int i0 = (int)fmaxf( 1.0f, floorf( ( e.x - kEddyCut + kL ) / kH ) );
		int i1 = (int)fminf( (float)( kN - 1 ), ceilf( ( e.x + kEddyCut + kL ) / kH ) );
		int j0 = (int)fmaxf( 1.0f, floorf( ( e.y - kEddyCut + kL ) / kH ) );
		int j1 = (int)fminf( (float)( kN - 1 ), ceilf( ( e.y + kEddyCut + kL ) / kH ) );
		for ( int j = j0; j < j1; ++j )
		{
			for ( int i = i0; i <= i1; ++i )
			{
				float x = -kL + (float)i * kH, y = -kL + ( (float)j + 0.5f ) * kH;
				float dx = x - e.x, dy = y - e.y, d2 = dx * dx + dy * dy;
				if ( d2 < c2 )
				{
					float w = 1.0f - d2 / c2;
					m_eu[j * ( kN + 1 ) + i] += -dy * g * w * w / ( d2 + a2 );
				}
			}
		}
		for ( int j = j0; j <= j1; ++j )
		{
			for ( int i = i0; i < i1; ++i )
			{
				float x = -kL + ( (float)i + 0.5f ) * kH, y = -kL + (float)j * kH;
				float dx = x - e.x, dy = y - e.y, d2 = dx * dx + dy * dy;
				if ( d2 < c2 )
				{
					float w = 1.0f - d2 / c2;
					m_ev[j * kN + i] += dx * g * w * w / ( d2 + a2 );
				}
			}
		}
	}
	eddies.resize( m );
}

// Take the circulation C = r x swirl speed along a ray. Where C squared gets smaller outward, the air is
// centrifugally unstable: fast air inside throws itself outward and the layer turns over. This is so where a zone
// meets a zone that turns the other way. The model measures C in 16 sectors and makes eddies in each unstable
// interval. Their strength follows the lost circulation.
void Storm::ShearProfile()
{
	for ( int s = 0; s < 16; ++s )
	{
		for ( int j = 0; j <= kShearN; ++j )
		{
			float r = kShearR0 + (float)j * kShearDr, sum = 0.0f;
			for ( int k = 0; k < 7; ++k )
			{
				float a = Deg( 22.5f * (float)s + (float)( k - 3 ) * 3.2f );
				float x = r * cosf( a ), y = r * sinf( a );
				sum += -SampleU( m_u.data(), x, y ) * sinf( a ) + SampleV( m_v.data(), x, y ) * cosf( a );
			}
			m_shearC[s * ( kShearN + 1 ) + j] = r * sum / 7.0f;
		}
	}
	for ( int s = 0; s < 16; ++s )
	{
		for ( int j = 0; j < kShearN; ++j )
		{
			float c0 = m_shearC[s * ( kShearN + 1 ) + j], c1 = m_shearC[s * ( kShearN + 1 ) + j + 1];
			float D = c0 * c1 < 0.0f ? c0 * c0 : c0 * c0 - c1 * c1;
			m_shearD[s * kShearN + j] = D > kShearTol * kShearTol ? D : 0.0f;
		}
	}
}

void Storm::StepShear( float dt )
{
	m_shearT -= dt;
	if ( m_shearT <= 0.0f || m_shearReady == false )
	{
		m_shearT = 12.0f;
		ShearProfile();
		m_shearReady = true;
	}
	for ( int s = 0; s < 16; ++s )
	{
		for ( int j = 0; j < kShearN; ++j )
		{
			float D = m_shearD[s * kShearN + j];
			if ( D == 0.0f || Random() > dt / kShearPeriod )
			{
				continue;
			}
			float r = kShearR0 + ( (float)j + Random() ) * kShearDr - fminf( 3000.0f, -logf( 1.0f - Random() ) * kShearReach );
			if ( r < kRtree + 300.0f )
			{
				continue;
			}
			float a = Deg( 22.5f * (float)s + ( Random() - 0.5f ) * 22.5f );
			float g = kShearKappa * sqrtf( D ) * ( 0.6f + 0.8f * Random() ) * ( Random() < 0.5f ? 1.0f : -1.0f );
			eddies.push_back(
				{ r * cosf( a ), r * sinf( a ), g, 0.0f, kShearR0 + (float)( j + 1 ) * kShearDr + 400.0f, true } );
		}
	}
}

void Storm::FluidAdvance( float dt )
{
	m_fluidAcc += dt;
	int n = 0;
	while ( m_fluidAcc >= kFdt && n < 4 )
	{
		m_fluidAcc -= kFdt;
		n++;
		if ( towersMoving )
		{
			Target();
		}
		FluidStep();
		StepEddies( kFdt );
	}
	if ( m_fluidAcc > kFdt * 4.0f )
	{
		m_fluidAcc = 0.0f;
	}
}

void Storm::Step( float dt )
{
	bool moving = false;
	float rate = dt / kTowerTime;
	for ( Tower& t : towers )
	{
		if ( t.s != t.sw )
		{
			moving = true;
			float d = t.sw - t.s;
			t.s = fabsf( d ) <= rate ? t.sw : t.s + ( d > 0.0f ? rate : -rate );
		}
	}
	towersMoving = moving;
	FluidAdvance( dt );
	time += dt;
}

void Storm::Reset( uint32_t seed )
{
	m_seed = seed;
	for ( Tower& t : towers )
	{
		t.s = 1.0f;
		t.sw = 1.0f;
		t.wild = true;
		t.phSet = false;
	}
	for ( Dock& d : docks )
	{
		d.ctl = false;
		d.frag = d.kind == kDockIsle && d.mid == false;
	}
	eddies.clear();
	memset( m_eu.data(), 0, m_eu.size() * sizeof( float ) );
	memset( m_ev.data(), 0, m_ev.size() * sizeof( float ) );
	m_shearReady = false;
	m_shearT = 0.0f;
	towersMoving = false;
	time = 0.0f;
	FluidInit();
}

void Storm::WindAt( float x, float y, WindSample* o ) const
{
	float ux = 0.0f, uy = 0.0f;
	if ( fabsf( x ) < kL - kH && fabsf( y ) < kL - kH )
	{
		ux = SampleU( m_u.data(), x, y ) + SampleU( m_eu.data(), x, y );
		uy = SampleV( m_v.data(), x, y ) + SampleV( m_ev.data(), x, y );
	}
	float W = hypotf( ux, uy );
	o->W = W;
	o->ux = ux;
	o->uy = uy;
	o->f = DepthFrac( W, spec.reach );
	float k = 1.0f - ( 1.0f - spec.slow ) * o->f;
	o->lx = ux * k;
	o->ly = uy * k;
}

// Climb class of a place for the 1,000 kg vessel with 16 m reach. The limit wind grows with the angle g between the
// wind and the outward direction: 30 m/s straight against the wind, 45 m/s when the wind is 60 degrees off.
int Storm::ClimbBand( float x, float y, const WindSample& o ) const
{
	if ( o.W < 15.0f )
	{
		return 3;
	}
	float r = hypotf( x, y );
	r = r > 0.0f ? r : 1.0f;
	float g = acosf( Clamp( ( o.ux * x + o.uy * y ) / ( r * o.W ), -1.0f, 1.0f ) ) * 180.0f / kPi;
	float w0 = 30.0f + fminf( g, 100.0f ) / 4.0f;
	return o.W > w0 ? 2 : ( o.W > w0 - 5.0f ? 1 : 0 );
}

void Storm::SetTower( int index, float sw )
{
	towers[index].sw = Clamp( sw, -1.0f, 1.0f );
	towers[index].wild = false;
}

void Storm::Brake( int dockIndex )
{
	Dock& q = docks[dockIndex];
	q.ctl = true;
	float lv = q.mid ? kSet2 : kSet1;
	for ( int k = q.mid ? 1 : 0; k <= 2; ++k )
	{
		int t = ( q.i + k ) % 8;
		SetTower( t, fminf( towers[t].sw, lv ) );
	}
}

float Storm::SpinOuter() const
{
	float n = 0.0f;
	for ( const Tower& t : towers )
	{
		if ( t.kind == kRing2 )
		{
			n += t.sw;
		}
	}
	return n;
}

void Storm::AllOuterOff()
{
	for ( int i = 0; i < (int)towers.size(); ++i )
	{
		if ( towers[i].kind == kRing2 )
		{
			SetTower( i, 0.0f );
		}
	}
}

// The sail is a wing on a sheet. Below 15 degrees of wind on the sail it flaps and gives nothing. From 28 to 35
// degrees it gives full force. Above 35 degrees it stalls. The automatic sheet holds 31.5 degrees when it can.
float SheetOpt( float b )
{
	return Clamp( b - 31.5f, 0.0f, 75.0f );
}

void ComputeFoils( const Storm& storm, const FoilState& s, FoilResult* out )
{
	const VesselSpec& p = storm.spec;
	WindSample o;
	storm.WindAt( s.x, s.y, &o );
	float hx = cosf( s.head ), hy = sinf( s.head ), Fx = 0.0f, Fy = 0.0f;
	float sink = fmaxf( 0.0f, s.sink );

	// The storm wind slows with depth in the mixed layer: the keel is in slower, denser air than the sail.
	float fs = storm.DepthFrac( o.W, sink );
	float ks = 1.0f - ( 1.0f - p.slow ) * fs;
	float sx = o.ux * ks + s.local.sx, sy = o.uy * ks + s.local.sy;
	float fk = storm.DepthFrac( o.W, sink + p.hullDepth + ( p.reach - p.hullDepth ) * s.kd );
	float kl = 1.0f - ( 1.0f - p.slow ) * fk, klx = o.ux * kl + s.local.kx, kly = o.uy * kl + s.local.ky;
	float fh = storm.DepthFrac( o.W, sink + p.hullDepth );
	float kh = 1.0f - ( 1.0f - p.slow ) * fh, whx = o.ux * kh + s.local.hx, why = o.uy * kh + s.local.hy;

	// Sail. Its lift is perpendicular to the apparent wind.
	float ax = sx - s.vx, ay = sy - s.vy, an = hypotf( ax, ay );
	an = an > 1.0e-9f ? an : 1.0e-9f;
	float ux = ax / an, uy = ay / an;
	float b = acosf( Clamp( -( hx * ux + hy * uy ), -1.0f, 1.0f ) ) * 180.0f / kPi; // apparent wind angle off the bow
	float al = b - ( s.man ? s.sheet : SheetOpt( b ) );
	float trim = al <= 15.0f ? 0.0f
							 : ( al < 28.0f ? ( al - 15.0f ) / 13.0f : ( al <= 35.0f ? 1.0f : fmaxf( 0.0f, 1.0f - ( al - 35.0f ) / 40.0f ) ) );
	float CL = p.sailCl * trim;
	float CD = p.sailCd0 + p.sailK * CL * CL + ( al > 35.0f ? 1.2f * ( al - 35.0f ) / 70.0f : 0.0f );
	float q = 0.5f * p.rho * p.sailArea * s.sail * an * an;
	float nx = -uy, ny = ux;
	if ( nx * hx + ny * hy < 0.0f )
	{
		nx = -nx;
		ny = -ny;
	}
	float Fsx = q * ( CL * nx + CD * ux ), Fsy = q * ( CL * ny + CD * uy );
	Fx += Fsx;
	Fy += Fsy;

	// Keel blade, deep in the layer.
	float rx = s.vx - klx, ry = s.vy - kly, vr = hypotf( rx, ry ), slipA = 0.0f;
	bool kstall = false;
	if ( s.keel * s.kd > 0.0f && vr > 1.0e-6f )
	{
		float fwd = rx * hx + ry * hy, lat = -rx * hy + ry * hx, alpha = atan2f( lat, fabsf( fwd ) );
		float as = p.keelClMax / p.keelClAlpha, CLk, CDk;
		if ( fabsf( alpha ) <= as )
		{
			CLk = p.keelClAlpha * fabsf( alpha );
			CDk = p.keelCd0 + p.keelK * CLk * CLk;
		}
		else
		{
			CLk = p.keelClMax * sinf( 2.0f * fabsf( alpha ) ) / sinf( 2.0f * as );
			CDk = p.keelCd0 + p.keelK * p.keelClMax * p.keelClMax + 1.2f * sinf( alpha ) * sinf( alpha );
			kstall = true;
		}
		float qk = 0.5f * p.rho * ( 1.0f + ( p.densRatio - 1.0f ) * fk ) * p.keelArea * s.keel * s.kd * vr * vr;
		float dx = rx / vr, dy = ry / vr, lx = -dy, ly = dx;
		if ( ( lx * -hy + ly * hx ) * lat > 0.0f )
		{
			lx = -lx;
			ly = -ly;
		}
		Fx += qk * ( CLk * lx - CDk * dx );
		Fy += qk * ( CLk * ly - CDk * dy );
		slipA = fabsf( alpha );
	}

	// Hull drag, at hull level.
	float hwx = whx - s.vx, hwy = why - s.vy, hn = hypotf( hwx, hwy );
	Fx += 0.5f * p.rho * p.hullCdA * hn * hwx;
	Fy += 0.5f * p.rho * p.hullCdA * hn * hwy;

	float vf = -( hwx * hx + hwy * hy );
	float qw = vf > 0.0f ? 0.5f * p.rho * p.wingArea * vf * vf : 0.0f;

	out->Fx = Fx;
	out->Fy = Fy;
	out->vf = vf;
	out->qw = qw;
	out->LW = qw * p.wingClMax / ( p.mass * 9.81f );
	out->W = o.W;
	out->f = fk;
	out->slip = slipA;
	out->th = b;
	out->aoa = al;
	out->trim = trim;
	out->kstall = kstall;
	out->side = hypotf( Fsx, Fsy );
}

// The point-mass model of the autopilot. The wing holds flight level while the trim has the travel for it. Past
// that the vessel sinks until the angle of the air flow makes up the lift, and past the stall it falls.
void PointStep( const Storm& storm, PointVessel* v, float dt, const LocalAir* air )
{
	const VesselSpec& p = storm.spec;
	const float level = Vessel::kFlightLevel;
	FoilState s = { v->x, v->y, v->vx, v->vy, v->head, v->sail, v->keel, v->kd, v->sheet, v->man, level - v->z };
	// The query holds over the whole storm: the window where it runs, the storm field and the volumes elsewhere.
	if ( air != nullptr )
	{
		float dx, dy;
		air->Deviation( v->x, v->y, v->z, &dx, &dy, &s.local.up );
		s.local.sx = s.local.hx = s.local.kx = dx;
		s.local.sy = s.local.hy = s.local.ky = dy;
	}
	FoilResult r;
	ComputeFoils( storm, s, &r );
	float hx = cosf( v->head ), hy = sinf( v->head );
	float weight = p.mass * 9.81f;
	float clNeed = r.qw > 0.0f ? weight / r.qw : 9.0e9f;
	float CLw = fminf( p.wingClStall, clNeed );
	float Dw = r.qw * ( p.wingCd0 + CLw * CLw / ( kPi * p.wingE * p.wingAspect ) );
	float Fx = r.Fx - Dw * hx, Fy = r.Fy - Dw * hy;
	v->vx += Fx / p.mass * dt;
	v->vy += Fy / p.mass * dt;
	v->x += v->vx * dt;
	v->y += v->vy * dt;
	v->LW = r.LW;
	v->W = r.W;
	v->f = r.f;
	v->slip = r.slip;
	v->th = r.th;
	v->aoa = r.aoa;
	v->trim = r.trim;
	v->kstall = r.kstall;
	v->side = r.side;

	float clAlpha = 2.0f * kPi * p.wingAspect / ( p.wingAspect + 2.0f );
	float dz;
	if ( v->grace > 0.0f )
	{
		dz = level - v->z; // the dock tow line holds the vessel up
		v->grace -= dt;
	}
	else if ( clNeed <= p.wingClMax )
	{
		dz = fminf( 0.5f * ( level - v->z ), 4.0f );
	}
	else if ( clNeed < p.wingClStall )
	{
		dz = -fmaxf( r.vf, 0.0f ) * tanf( ( clNeed - p.wingClMax ) / clAlpha );
	}
	else
	{
		dz = -10.0f;
	}
	if ( v->grace <= 0.0f )
	{
		dz += s.local.up; // the wing flies in the air: it rises and sinks with it
	}
	v->z = fminf( level, v->z + dz * dt );
	v->H = Clamp( v->z / level, 0.0f, 1.0f );
}

namespace
{
// Map point (x, y) at altitude h to the y-up world.
b3Pos WorldPoint( float x, float y, float h )
{
	return { x, h, -y };
}

// The body forward axis is -z. Heading h (counter-clockwise on the map, from east) is a turn of h - pi/2 about +y.
b3Quat HeadingQuat( float head )
{
	return b3MakeQuatFromAxisAngle( b3Vec3_axisY, head - 0.5f * kPi );
}

constexpr float kIxx = 15000.0f, kIyy = 20000.0f, kIzz = 15000.0f;
} // namespace

void Vessel::Create( b3WorldId worldId, Storm* s )
{
	storm = s;
	b3BodyDef def = b3DefaultBodyDef();
	def.name = "storm sailer";
	def.type = b3_dynamicBody;
	def.enableSleep = false;
	def.gravityScale = 0.0f;
	bodyId = b3CreateBody( worldId, &def );

	b3MassData massData = {};
	massData.mass = storm->spec.mass;
	massData.center = b3Vec3_zero;
	massData.inertia = { { kIxx, 0.0f, 0.0f }, { 0.0f, kIyy, 0.0f }, { 0.0f, 0.0f, kIzz } };
	b3Body_SetMassData( bodyId, massData );
}

float Vessel::X() const
{
	return (float)b3Body_GetPosition( bodyId ).x;
}

float Vessel::Y() const
{
	return -(float)b3Body_GetPosition( bodyId ).z;
}

float Vessel::Altitude() const
{
	return (float)b3Body_GetPosition( bodyId ).y;
}

float Vessel::Speed() const
{
	return b3Length( b3Body_GetLinearVelocity( bodyId ) );
}

float Vessel::Heading() const
{
	b3Vec3 fwd = b3RotateVector( b3Body_GetRotation( bodyId ), { 0.0f, 0.0f, -1.0f } );
	return atan2f( -fwd.z, fwd.x );
}

void Vessel::SetLevel( ControlLevel lvl )
{
	level = lvl;
	man = lvl == kHard;
	kd = 1.0f;
	sail = 1.0f;
	keel = 1.0f;
	if ( man )
	{
		sheet = SheetOpt( foil.th > 0.0f ? foil.th : 60.0f );
	}
}

void Vessel::ToDock( int dockIndex )
{
	const Dock& d = storm->docks[dockIndex];
	state = kDocked;
	dock = dockIndex;
	kdLimit = 1.0f;
	last = dockIndex;
	away = false;
	H = 1.0f;
	cmdHead = atan2f( -d.y, -d.x );
	b3Body_SetTransform( bodyId, WorldPoint( d.x, d.y, kFlightLevel ), HeadingQuat( cmdHead ) );
	b3Body_SetLinearVelocity( bodyId, b3Vec3_zero );
	b3Body_SetAngularVelocity( bodyId, b3Vec3_zero );
	b3Body_SetGravityScale( bodyId, 0.0f );
	WindSample o;
	storm->WindAt( d.x, d.y, &o );
	foil = FoilResult();
	foil.W = o.W;
	foil.f = o.f;
	foil.LW = 1.0f;
	gain = 0.0f;
}

void Vessel::CastOff()
{
	if ( state != kDocked )
	{
		return;
	}
	const Dock& d = storm->docks[dock];
	float x = d.x, y = d.y;
	if ( d.kind == kDockLock && d.ctl )
	{
		// A lock hauls the vessel through only after the inner towers are set.
		float k = ( d.r - kLockLen ) / d.r;
		x *= k;
		y *= k;
	}
	state = kFly;
	dock = -1;
	kdLimit = 1.0f;
	away = false;
	grace = 25.0f;
	apHas = false;
	apTimer = 0.0f;
	WindSample o;
	storm->WindAt( x, y, &o );
	b3Body_SetTransform( bodyId, WorldPoint( x, y, kFlightLevel ), HeadingQuat( cmdHead ) );
	b3Body_SetLinearVelocity( bodyId, { o.lx, 0.0f, -o.ly } );
	b3Body_SetAngularVelocity( bodyId, b3Vec3_zero );
	b3Body_SetGravityScale( bodyId, 1.0f );
}

void Vessel::PreStep( float dt )
{
	if ( state != kFly )
	{
		// Moored, lost or home: the body waits.
		b3Body_SetLinearVelocity( bodyId, b3Vec3_zero );
		b3Body_SetAngularVelocity( bodyId, b3Vec3_zero );
		return;
	}

	const VesselSpec& p = storm->spec;
	b3WorldTransform xf = b3Body_GetTransform( bodyId );
	b3Vec3 vel = b3Body_GetLinearVelocity( bodyId );
	b3Vec3 omega = b3Body_GetAngularVelocity( bodyId );
	float x = (float)xf.p.x, y = -(float)xf.p.z, alt = (float)xf.p.y;
	float vx = vel.x, vy = -vel.z, vUp = vel.y;
	float head = Heading();
	float hx = cosf( head ), hy = sinf( head );
	float sink = kFlightLevel - alt; // the sail is at the top of the mixed layer at flight level

	// The local air at each foil: the sail over the hull, the keel below it on its line. Where rock comes within
	// 5 m of the keel, the winch takes the line in.
	local = LocalWind();
	float keelDrop = p.reach - p.hullDepth;
	if ( air != nullptr )
	{
		float clearance = air->Distance( x, y, alt - keelDrop * KeelDepth() );
		if ( clearance < 5.0f )
		{
			kdLimit = fmaxf( 0.0f, kdLimit - 0.8f * dt );
		}
		else if ( clearance > 7.0f )
		{
			kdLimit = fminf( 1.0f, kdLimit + 0.3f * dt );
		}
		float dz;
		air->Deviation( x, y, alt + p.hullDepth, &local.sx, &local.sy, &dz );
		air->Deviation( x, y, alt, &local.hx, &local.hy, &local.up );
		air->Deviation( x, y, alt - keelDrop * KeelDepth(), &local.kx, &local.ky, &dz );
	}
	else
	{
		kdLimit = 1.0f; // without the local air there is no rock for the winch to avoid
	}
	FoilState s = { x, y, vx, vy, head, sail, keel, KeelDepth(), sheet, man, sink, local };
	ComputeFoils( *storm, s, &foil );

	// Wing at hull level, in the vertical plane of the hull. A trim tab sets the wing incidence within its travel
	// to hold flight level. The angle of attack is the incidence plus the angle of the air flow, so a sinking
	// vessel meets the air from below and gains lift up to the stall. An updraft does the same: the flow angle is
	// taken against the air, not the ground.
	float weight = p.mass * 9.81f;
	float vf = foil.vf;
	float wingFwd = 0.0f, wingUp = 0.0f;
	float clAlpha = 2.0f * kPi * p.wingAspect / ( p.wingAspect + 2.0f );
	wingCl = 0.0f;
	if ( vf > 0.5f )
	{
		float wUp = vUp - local.up; // vertical speed through the air
		float spd2 = vf * vf + wUp * wUp, spd = sqrtf( spd2 );
		float q = 0.5f * p.rho * p.wingArea * spd2;
		float gamma = atan2f( -wUp, vf );
		float want = p.mass * ( 9.81f + 0.6f * ( kFlightLevel - alt ) - 1.2f * vUp );
		float inc = Clamp( fmaxf( want, 0.0f ) / q / clAlpha - gamma, -0.1f, p.wingClMax / clAlpha );
		float alpha = inc + gamma;
		float CL = clAlpha * alpha, CDx = 0.0f;
		float alphaStall = p.wingClStall / clAlpha;
		if ( fabsf( alpha ) > alphaStall )
		{
			// Past the stall the wing turns into a flat plate.
			float sgn = alpha > 0.0f ? 1.0f : -1.0f;
			float blend = Clamp( ( fabsf( alpha ) - alphaStall ) / 0.2f, 0.0f, 1.0f );
			float plate = 1.98f * sinf( alpha ) * cosf( alpha );
			CL = sgn * p.wingClStall * ( 1.0f - blend ) + plate * blend;
			CDx = 1.98f * sinf( alpha ) * sinf( alpha ) * blend;
		}
		float CD = p.wingCd0 + CL * CL / ( kPi * p.wingE * p.wingAspect ) + CDx;
		// Lift is perpendicular to the flow (-vf, -wUp), drag is along it.
		wingFwd = q * ( CL * -wUp - CD * vf ) / spd;
		wingUp = q * ( CL * vf - CD * wUp ) / spd;
		wingCl = CL;
	}
	else
	{
		float wUp = vUp - local.up;
		wingUp = -0.5f * p.rho * p.wingArea * 1.2f * wUp * fabsf( wUp );
	}

	// For the first 25 s after cast-off the dock tow line holds the vessel up while it builds speed. It pulls only up.
	float tow = 0.0f;
	if ( grace > 0.0f )
	{
		float hold = p.mass * ( 9.81f + 1.0f * ( kFlightLevel - alt ) - 2.0f * vUp ) - wingUp;
		tow = Clamp( hold, 0.0f, 1.5f * weight );
		grace -= dt;
	}

	float Fx = foil.Fx + wingFwd * hx, Fy = foil.Fy + wingFwd * hy;
	b3Body_ApplyForceToCenter( bodyId, { Fx, wingUp + tow, -Fy }, true );

	// Helm: a rudder turns the hull to the commanded heading. A stabilizer holds the hull level: the kite and the
	// paravane pull through the centre of mass, so they make no heeling moment.
	float yawErr = AngleDiff( cmdHead, head );
	float yawAcc = Clamp( 9.0f * yawErr + 6.0f * ( cmdRate - omega.y ), -3.0f, 3.0f );
	b3Vec3 up = b3RotateVector( xf.q, b3Vec3_axisY );
	b3Vec3 tilt = b3Cross( up, b3Vec3_axisY );
	b3Vec3 omegaTilt = { omega.x, 0.0f, omega.z };
	b3Vec3 levelAcc = b3Sub( b3MulSV( 20.0f, tilt ), b3MulSV( 9.0f, omegaTilt ) );
	b3Vec3 torque = { kIxx * levelAcc.x, kIyy * yawAcc, kIzz * levelAcc.z };
	b3Body_ApplyTorque( bodyId, torque, true );

	H = Clamp( alt / kFlightLevel, 0.0f, 1.0f );
}

void Vessel::PostStep( float dt )
{
	if ( state != kFly )
	{
		return;
	}
	t += dt;
	b3Pos pos = b3Body_GetPosition( bodyId );
	b3Vec3 vel = b3Body_GetLinearVelocity( bodyId );
	float x = (float)pos.x, y = -(float)pos.z, alt = (float)pos.y;
	float r = hypotf( x, y );
	gain = r > 0.0f ? -( vel.x * x - vel.z * y ) / r : 0.0f;
	H = Clamp( alt / kFlightLevel, 0.0f, 1.0f );

	if ( r > kRkm + 450.0f || alt <= 0.0f || r < kRtree )
	{
		state = r < kRtree ? kWon : kLost;
		cause = r > kRkm + 450.0f ? 'r' : ( alt <= 0.0f ? 's' : ' ' );
		b3Body_SetGravityScale( bodyId, 0.0f );
		b3Body_SetLinearVelocity( bodyId, b3Vec3_zero );
		b3Body_SetAngularVelocity( bodyId, b3Vec3_zero );
		return;
	}
	const Dock& lastDock = storm->docks[last];
	if ( away == false && hypotf( x - lastDock.x, y - lastDock.y ) > 900.0f )
	{
		away = true;
	}
	if ( only != -1 )
	{
		for ( int i = 0; i < (int)storm->docks.size(); ++i )
		{
			const Dock& d = storm->docks[i];
			if ( only >= 0 && i != only )
			{
				continue;
			}
			// A middle island gives no mooring while the outer ring still has spin.
			if ( d.mid && storm->SpinOuter() > 0.0f )
			{
				continue;
			}
			if ( ( i != last || away ) && hypotf( x - d.x, y - d.y ) < 450.0f )
			{
				ToDock( i );
				return;
			}
		}
	}
	trailAcc += dt;
	if ( trailAcc >= 4.0f )
	{
		trailAcc = 0.0f;
		trail.push_back( x );
		trail.push_back( y );
		if ( trail.size() > 1600 )
		{
			trail.erase( trail.begin(), trail.begin() + 2 );
		}
	}
}

void Vessel::Steer( float tx, float ty, float keepR, float dt )
{
	static const float offsets[12] = { 45, 60, 70, 85, 100, 125, -45, -60, -70, -85, -100, -125 };
	apTimer -= dt;
	if ( apTimer > 0.0f && apHas )
	{
		cmdHead = apHead;
		return;
	}
	float x = X(), y = Y();
	b3Vec3 vel = b3Body_GetLinearVelocity( bodyId );
	WindSample wq;
	storm->WindAt( x, y, &wq );
	float up = atan2f( -wq.uy, -wq.ux ), d0 = hypotf( tx - x, ty - y ), best = -1.0e9f, bh = up + Deg( 60.0f );
	for ( float off : offsets )
	{
		PointVessel s = {};
		s.x = x;
		s.y = y;
		s.vx = vel.x;
		s.vy = -vel.z;
		s.head = up + Deg( off );
		s.z = Altitude();
		s.grace = grace;
		s.sail = 1.0f;
		s.keel = 1.0f;
		s.kd = 1.0f;
		s.sheet = 30.0f;
		s.man = false;
		s.H = H;
		for ( int k = 0; k < 40; ++k )
		{
			PointStep( *storm, &s, 0.3f, air );
		}
		float prog = d0 - hypotf( tx - s.x, ty - s.y );
		float score = prog + 900.0f * fminf( 0.0f, s.H - 0.55f ) + 60.0f * ( s.H - H );
		if ( keepR > 0.0f )
		{
			score -= 0.8f * fmaxf( 0.0f, fabsf( hypotf( s.x, s.y ) - keepR ) - 500.0f );
		}
		if ( hypotf( s.x, s.y ) > kRkm - 375.0f )
		{
			score -= 500.0f;
		}
		score -= 40.0f * fmaxf( 0.0f, s.W - 39.0f );
		if ( apHas == false || fabsf( AngleDiff( s.head, apHead ) ) < 0.01f )
		{
			score += 25.0f; // do not change tack for a small gain
		}
		if ( score > best )
		{
			best = score;
			bh = s.head;
		}
	}
	apHead = bh;
	apHas = true;
	apTimer = 1.5f;
	cmdHead = bh;
	sail = 1.0f;
	keel = 1.0f;
	kd = 1.0f;
	man = false;
}

bool Game::Collect( Storm& storm, int dockIndex )
{
	Dock& d = storm.docks[dockIndex];
	if ( d.kind != kDockIsle || d.frag == false )
	{
		return false;
	}
	d.frag = false;
	frags++;
	if ( frags >= 2 )
	{
		frags -= 2;
		keys++;
	}
	return true;
}

bool Game::UseKey( Storm& storm, int towerIndex, float sw )
{
	if ( storm.towers[towerIndex].wild )
	{
		if ( keys < 1 )
		{
			return false;
		}
		keys--;
	}
	storm.SetTower( towerIndex, sw );
	return true;
}

bool Game::UseInner( Storm& storm, int dockIndex )
{
	if ( storm.docks[dockIndex].ctl )
	{
		return false;
	}
	storm.Brake( dockIndex );
	return true;
}

namespace
{
constexpr int kPlanStart = 13;	// island N
constexpr int kPlanHops[1] = { 14 }; // one hop in the wild wind of the start: island N to island O
constexpr int kPlanHopCount = 1;
constexpr float kSlope = 90.0f, kSlopeMax = 2850.0f, kWaitMidSeat = 240.0f;
} // namespace

void Watch::Start( Storm* s, Vessel* vessel, uint32_t seed )
{
	storm = s;
	v = vessel;
	storm->Reset( seed );
	game = Game();
	stage = kStageKeys;
	hop = 0;
	wait = 3.0f;
	done = false;
	hold = 0.0f;
	lost = 0;
	goal = -1;
	mid = -1;
	towersOff = false;
	t = 0.0f;
	v->trail.clear();
	v->SetLevel( kMedium );
	v->ToDock( kIsleBegin + kPlanStart );
	game.Collect( *storm, kIsleBegin + kPlanStart );
}

bool Watch::Waiting() const
{
	return v->state == kDocked && wait > 10.0f;
}

int Watch::TargetDock() const
{
	switch ( stage )
	{
		case kStageKeys:
			return kIsleBegin + kPlanHops[hop < kPlanHopCount ? hop : kPlanHopCount - 1];
		case kStageIn:
			return goal;
		case kStageMidSeat:
		case kStageDeep:
			return mid >= 0 ? kLockBegin + storm->docks[mid].i : -1;
		default:
			return -2;
	}
}

void Watch::Step( float dt )
{
	t += dt;
	storm->Step( dt );
	v->cmdRate = 0.0f;

	if ( v->state == kLost )
	{
		hold += dt;
		if ( hold > 6.0f )
		{
			v->ToDock( v->last );
			hold = 0.0f;
			lost++;
			wait = 2.0f;
			if ( stage == kStageIn )
			{
				goal = -1;
			}
		}
		v->PreStep( dt );
		return;
	}
	if ( v->state == kWon )
	{
		done = true;
		v->PreStep( dt );
		return;
	}
	if ( v->state == kDocked )
	{
		int d = v->dock;
		const Dock& dk = storm->docks[d];
		if ( stage == kStageKeys && d == goal )
		{
			goal = -1;
			hop++;
			game.Collect( *storm, d );
			if ( hop >= kPlanHopCount )
			{
				// The demo goes to the end of the outer-zone work: all 16 keys are used and the outer towers go off.
				storm->AllOuterOff();
				towersOff = true;
				wait = kWait + 60.0f;
			}
			else
			{
				towersOff = false;
				wait = 6.0f;
			}
		}
		else if ( stage == kStageIn && dk.mid )
		{
			game.UseInner( *storm, d );
			mid = d;
			stage = kStageMidSeat;
			wait = kWaitMidSeat;
		}
		else if ( stage == kStageDeep && dk.kind == kDockLock )
		{
			game.UseInner( *storm, d );
			stage = kStageFormIn;
			wait = kWait;
		}
		wait -= dt;
		if ( wait > 0.0f )
		{
			v->PreStep( dt );
			return;
		}
		if ( stage == kStageKeys && hop >= kPlanHopCount )
		{
			stage = kStageIn;
		}
		else if ( stage == kStageMidSeat )
		{
			stage = kStageDeep;
		}
		else if ( stage == kStageFormIn )
		{
			stage = kStageInner;
		}
		v->CastOff();
		v->PreStep( dt );
		return;
	}

	float x = v->X(), y = v->Y(), r = hypotf( x, y ), an = atan2f( y, x );
	if ( stage == kStageKeys )
	{
		// Start state: the outer zone turns clockwise and the towers are wild. Come down to the next island on a slope.
		goal = kIsleBegin + kPlanHops[hop];
		const Dock& q = storm->docks[goal];
		const Dock& l = storm->docks[v->last];
		float rem = Wrap( an - q.th ) * 180.0f / kPi;
		v->only = goal;
		float keep = 0.0f;
		if ( rem > 3.0f && rem < 180.0f )
		{
			keep = l.r > q.r ? q.r + fminf( kSlopeMax, kSlope * rem ) : q.r - fminf( 1200.0f, 55.0f * rem );
		}
		v->Steer( q.x, q.y, keep, dt );
	}
	else if ( stage == kStageIn )
	{
		// The outer zone now turns counter-clockwise, with the middle zone: sail in, and take the next middle island
		// downwind.
		if ( goal < 0 && r < 9800.0f )
		{
			for ( int k = 0; k < kMidCount; ++k )
			{
				float a = Wrap( storm->docks[kMidBegin + k].th - an ) * 180.0f / kPi;
				if ( a > 20.0f && a < 65.0f )
				{
					goal = kMidBegin + k;
				}
			}
		}
		if ( goal >= 0 )
		{
			const Dock& q = storm->docks[goal];
			v->only = goal;
			float rem = Wrap( q.th - an ) * 180.0f / kPi;
			v->Steer( q.x, q.y, rem > 3.0f && rem < 180.0f ? q.r + fminf( 2500.0f, 55.0f * rem ) : 0.0f, dt );
		}
		else
		{
			v->only = -1;
			v->Steer( 0.0f, 0.0f, fmaxf( 9300.0f, r - 600.0f ), dt );
		}
	}
	else if ( stage == kStageDeep )
	{
		// With the counter-clockwise wind to the ring-1 lock.
		goal = kLockBegin + storm->docks[mid].i;
		v->only = goal;
		v->Steer( storm->docks[goal].x, storm->docks[goal].y, 0.0f, dt );
	}
	else
	{
		// With the clockwise wind to the Tree.
		v->only = -1;
		v->Steer( 0.0f, 0.0f, 0.0f, dt );
	}
	v->PreStep( dt );
}

} // namespace storm
