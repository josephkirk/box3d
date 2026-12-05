// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

// Storm Sailer: a sailing vessel crosses a 15 km storm to the World Tree at its centre.
//
// Watch mode: an autopilot plays the whole route. It takes two key fragments in the wild outer zone, waits while the
// outer towers go off, sails in to a middle island, sets the inner towers, takes a lock through ring 1 and sails to
// the Tree. Fly mode: the same storm, with the helm, the sail and the keel at one of three control levels.
//
// The wind runs through Vortexel (see storm_sailer_air.h), as a prototype of the wind system of the game in
// Designs/Tech/WindSimulation.md: the storm model is the world control and gives the base wind, each tornado tower is a
// Vortexel wind volume with its updraft, and a Vortexel CFD grid moves with the vessel and lets the air flow round
// the islands, the masts and the locks. The vessel queries the wind at its sail, its hull and its keel.
//
// Two box3d worlds: the vessel, the islands, the masts and the locks are at real scale in a world of their own, which
// Vortexel reads. The view draws the storm at 1:25, the scale of the design demo, so the whole storm fits in the
// camera range: 15 km of storm is 600 m on screen, and the vessel, the islands and the towers are drawn much larger
// than scale so that they can be seen.

#include "storm_sailer_air.h"
#include "storm_sailer_sim.h"

#include "gfx/draw.h"
#include "gfx/keycodes.h"
#include "sample.h"

#include "box3d/box3d.h"

#include <imgui.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <vector>

namespace
{
using namespace storm;

constexpr float kSc = 600.0f / kRkm; // display metres for each storm metre
constexpr float kMapR = kRkm * 1.08f;
constexpr int kBandN = 88;
constexpr int kStreakCount = 1100;
constexpr int kTrailMax = 800;
constexpr int kSpeeds[4] = { 3, 6, 12, 24 };
constexpr int kAirSpeedCap = 4;

// Display point for a map point (x, y) at a display height.
b3Pos P3( float x, float y, float lift )
{
	return { x * kSc, lift, -y * kSc };
}

Vec4 Rgb( uint32_t color, float alpha = 1.0f )
{
	constexpr float kInv255 = 1.0f / 255.0f;
	float r = SrgbToLinear( (float)( ( color >> 16 ) & 0xFFu ) * kInv255 );
	float g = SrgbToLinear( (float)( ( color >> 8 ) & 0xFFu ) * kInv255 );
	float b = SrgbToLinear( (float)( color & 0xFFu ) * kInv255 );
	return MakeVec4( r, g, b, alpha );
}

Vec4 Brighten( Vec4 c, float k )
{
	return MakeVec4( c.x * k, c.y * k, c.z * k, c.w );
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
	b3Quat rotation = b3Dot( direction, b3Vec3_axisX ) < -0.999f ? b3MakeQuatFromAxisAngle( b3Vec3_axisY, B3_PI )
																 : b3ComputeQuatBetweenUnitVectors( b3Vec3_axisX, direction );
	b3WorldTransform transform = { b3OffsetPos( a, b3MulSV( 0.5f, axis ) ), rotation };
	DrawCapsuleEx( transform, 0.5f * length, radius, color, 0.0f, 0.6f, TRANSPARENT_SHADOW_NONE );
}

void DrawRing( b3Pos center, float radius, int segments, Vec4 color, float thickness )
{
	b3Pos previous = b3OffsetPos( center, { radius, 0.0f, 0.0f } );
	for ( int i = 1; i <= segments; ++i )
	{
		float angle = kTau * (float)i / (float)segments;
		b3Pos next = b3OffsetPos( center, { radius * cosf( angle ), 0.0f, radius * sinf( angle ) } );
		DrawLineEx( previous, next, color, thickness, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
		previous = next;
	}
}

// A tornado column: strands that wind round the axis and turn with the tower.
void DrawFunnel( b3Pos base, float rLow, float rTop, float height, float turns, float sense, float phase, int strands,
				 Vec4 color )
{
	constexpr int kSegments = 16;
	for ( int j = 0; j < strands; ++j )
	{
		b3Pos previous = base;
		for ( int i = 0; i <= kSegments; ++i )
		{
			float t = (float)i / (float)kSegments;
			float r = rLow + ( rTop - rLow ) * t;
			float a = phase + kTau * (float)j / (float)strands + sense * turns * kTau * t;
			b3Pos p = b3OffsetPos( base, { r * cosf( a ), t * height, r * sinf( a ) } );
			if ( i > 0 )
			{
				DrawLineEx( previous, p, color, 1.5f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
			}
			previous = p;
		}
	}
}

const char* EfClass( float W )
{
	return W < 29.0f ? "light" : ( W < 38.0f ? "EF0" : ( W < 49.5f ? "EF1" : ( W < 61.0f ? "EF2" : "EF3+" ) ) );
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

float Random01( uint32_t* state )
{
	return (float)( NextRandom( state ) & 0xFFFFFFu ) / (float)0xFFFFFF;
}

enum Mode
{
	kWatchMode = 0,
	kFlyMode = 1,
};

enum Pill
{
	kPillIdle = 0,
	kPillGood,
	kPillBad,
	kPillPlain,
};
} // namespace

class VortexelStormSailer : public Sample
{
public:
	explicit VortexelStormSailer( SampleContext* context )
		: Sample( context )
	{
		b3World_SetGravity( m_worldId, { 0.0f, -9.81f, 0.0f } );
		m_shadowSplitNear = 2.0f;
		m_shadowSplitFar = 1600.0f;
		m_camera->SetClip( 0.5f, 9000.0f );

		m_random = 0x5EED1234u;
		BuildScenery();

		b3WorldDef worldDef = b3DefaultWorldDef();
		worldDef.gravity = { 0.0f, -9.81f, 0.0f };
		m_simWorldId = b3CreateWorld( &worldDef );
		m_vessel.Create( m_simWorldId, &m_storm );
		if ( m_air.Create( m_simWorldId, &m_storm ) )
		{
			m_vessel.air = &m_air;
		}
		m_isleHeight.resize( m_storm.docks.size(), 0.0f );
		for ( size_t i = 0; i < m_storm.docks.size(); ++i )
		{
			m_isleHeight[i] = 22.0f + (float)( i % 3 ) * 3.0f;
		}
		m_towerPhase.assign( m_storm.towers.size(), 0.0f );
		m_bandColors.resize( kBandN * kBandN );
		m_streakX.resize( kStreakCount );
		m_streakY.resize( kStreakCount );
		m_streakH.resize( kStreakCount );
		m_streakL.resize( kStreakCount );

		SetMode( kWatchMode );
		if ( context->restart == false )
		{
			UpdateCamera( 1.0f, true );
		}
	}

	~VortexelStormSailer() override
	{
		m_vessel.air = nullptr;
		m_air.Destroy();
		b3DestroyWorld( m_simWorldId );
		m_camera->SetClip( 0.1f, Camera::kViewDistance );
	}

	// Scenery: static bodies in the display frame. The vessel body has no shapes, so it never touches them.
	void BuildScenery()
	{
		b3ShapeDef bark = b3DefaultShapeDef();
		bark.baseMaterial.customColor = 0x4A3A2Eu;
		b3ShapeDef leaf = b3DefaultShapeDef();
		leaf.baseMaterial.customColor = 0x4F8A57u;
		b3ShapeDef leafDark = b3DefaultShapeDef();
		leafDark.baseMaterial.customColor = 0x3C7450u;
		b3ShapeDef rock = b3DefaultShapeDef();
		rock.baseMaterial.customColor = 0x6B6257u;
		b3ShapeDef grass = b3DefaultShapeDef();
		grass.baseMaterial.customColor = 0x7F9A55u;
		b3ShapeDef pine = b3DefaultShapeDef();
		pine.baseMaterial.customColor = 0x3F6A48u;
		b3ShapeDef hut = b3DefaultShapeDef();
		hut.baseMaterial.customColor = 0xC9B08Au;
		b3ShapeDef stone = b3DefaultShapeDef();
		stone.baseMaterial.customColor = 0x3A4652u;

		// The World Tree: trunk, roots in the Cloud Sea, limbs and canopy.
		{
			b3BodyDef def = b3DefaultBodyDef();
			def.name = "world tree";
			b3BodyId tree = b3CreateBody( m_worldId, &def );
			b3HullData* trunk = b3CreateCone( 300.0f, 30.0f, 11.0f, 9 );
			b3CreateTransformedHullShape( tree, &bark, trunk, { { 0.0f, -40.0f, 0.0f }, b3Quat_identity }, { 1.0f, 1.0f, 1.0f } );
			b3DestroyHull( trunk );
			for ( int k = 0; k < 7; ++k )
			{
				float a = (float)k / 7.0f * kTau;
				b3Capsule root = { { cosf( a ) * 16.0f, 40.0f, sinf( a ) * 16.0f }, { cosf( a ) * 62.0f, -25.0f, sinf( a ) * 62.0f }, 4.5f };
				b3CreateCapsuleShape( tree, &bark, &root );
			}
			for ( int k = 0; k < 11; ++k )
			{
				float b = (float)k / 11.0f * kTau, rr = ( k % 2 ) ? 58.0f : 34.0f, s = 30.0f + (float)( k * 7 % 5 ) * 5.0f;
				b3Capsule limb = { { 0.0f, 236.0f, 0.0f }, { cosf( b ) * rr, 240.0f, sinf( b ) * rr }, 3.0f };
				b3CreateCapsuleShape( tree, &bark, &limb );
				b3Sphere blob = { { cosf( b ) * rr, 250.0f + (float)( k % 4 ) * 9.0f, sinf( b ) * rr }, 0.72f * s };
				b3CreateSphereShape( tree, ( k % 3 ) ? &leaf : &leafDark, &blob );
			}
			b3Sphere crown = { { 0.0f, 276.0f, 0.0f }, 40.0f };
			b3CreateSphereShape( tree, &leaf, &crown );
		}

		// Islands: a grass plateau on an upturned cone of rock, with pines and a hut.
		for ( size_t n = 0; n < (size_t)( kIsleCount + kMidCount ); ++n )
		{
			const Dock& isle = m_storm.docks[n];
			float a = 22.0f + (float)( n % 3 ) * 3.0f;
			b3BodyDef def = b3DefaultBodyDef();
			def.name = "island";
			def.position = P3( isle.x, isle.y, a * 1.3f );
			b3BodyId body = b3CreateBody( m_worldId, &def );

			b3HullData* plateau = b3CreateCylinder( a * 0.18f, a, -a * 0.09f, 11 );
			b3CreateHullShape( body, &grass, plateau );
			b3DestroyHull( plateau );
			b3HullData* cone = b3CreateCone( a * 1.5f, a * 0.06f, a * 0.93f, 11 );
			b3CreateTransformedHullShape( body, &rock, cone, { { 0.0f, -a * 0.09f - a * 1.5f, 0.0f }, b3Quat_identity },
										  { 1.0f, 1.0f, 1.0f } );
			b3DestroyHull( cone );
			for ( int k = 0; k < 5; ++k )
			{
				float ta = (float)k * 1.3f + (float)n, tr = a * ( 0.25f + 0.4f * (float)( ( k * 37 + (int)n * 11 ) % 10 ) / 10.0f );
				float h = 6.0f + (float)( k % 3 ) * 2.5f;
				b3HullData* tree = b3CreateCone( h, 2.4f, 0.15f, 5 );
				b3CreateTransformedHullShape( body, &pine, tree,
											  { { cosf( ta ) * tr, a * 0.09f, sinf( ta ) * tr }, b3Quat_identity },
											  { 1.0f, 1.0f, 1.0f } );
				b3DestroyHull( tree );
			}
			b3BoxHull hutHull = b3MakeOffsetBoxHull( 2.5f, 1.8f, 2.0f, { 0.0f, a * 0.09f + 1.8f, 0.0f } );
			b3CreateHullShape( body, &hut, &hutHull.base );
		}

		// Tower floats and masts. The tornado columns are drawn: they turn.
		for ( const Tower& t : m_storm.towers )
		{
			float s = t.kind == kRing1 ? 1.5f : 1.0f;
			b3BodyDef def = b3DefaultBodyDef();
			def.name = "wind tower";
			def.position = P3( t.x, t.y, 0.0f );
			b3BodyId body = b3CreateBody( m_worldId, &def );
			b3HullData* base = b3CreateCone( 5.0f * s, 6.0f * s, 9.0f * s, 8 );
			b3CreateHullShape( body, &stone, base );
			b3DestroyHull( base );
			b3HullData* mast = b3CreateCone( 26.0f * s, 3.4f * s, 1.6f * s, 7 );
			b3CreateHullShape( body, &stone, mast );
			b3DestroyHull( mast );
		}

		// Locks: a long float across the calm of ring 1, along the ray to the Tree.
		for ( int k = 0; k < kLockCount; ++k )
		{
			const Dock& q = m_storm.docks[kLockBegin + k];
			float len = kLockLen * kSc;
			b3BodyDef def = b3DefaultBodyDef();
			def.name = "lock";
			def.position = P3( q.x, q.y, 0.0f );
			def.rotation = b3MakeQuatFromAxisAngle( b3Vec3_axisY, q.th );
			b3BodyId body = b3CreateBody( m_worldId, &def );
			b3BoxHull deck = b3MakeOffsetBoxHull( 0.5f * ( len + 14.0f ), 1.1f, 3.5f, { -0.5f * len, 2.0f, 0.0f } );
			b3CreateHullShape( body, &stone, &deck.base );
			b3HullData* post = b3CreateCone( 30.0f, 2.2f, 1.2f, 6 );
			b3CreateHullShape( body, &stone, post );
			b3DestroyHull( post );
		}
	}

	void SetMode( Mode mode )
	{
		m_mode = mode;
		m_camInit = false;
		m_bandT = 9.0f;
		m_doneT = 0.0f;
		m_flyHold = 0.0f;
		m_seen = -1;
		if ( mode == kWatchMode )
		{
			m_speedIndex = 3;
			m_vessel.only = -2;
			m_watch.Start( &m_storm, &m_vessel, NextRandom( &m_random ) | 1u );
		}
		else
		{
			m_speedIndex = 1;
			m_storm.Reset( NextRandom( &m_random ) | 1u );
			m_flyGame = Game();
			m_vessel.trail.clear();
			m_vessel.only = -2;
			m_vessel.ToDock( kIsleBegin + 13 );
			m_vessel.SetLevel( m_level );
			m_course = m_vessel.cmdHead;
		}
		for ( int i = 0; i < kStreakCount; ++i )
		{
			SeedStreak( i );
			m_streakL[i] = Random01( &m_random );
		}
		PaintBands();
	}

	void SetLevel( ControlLevel level )
	{
		m_level = level;
		m_vessel.SetLevel( level );
		m_course = m_vessel.cmdHead;
	}

	// Space in Fly mode: moor, use the inner keys, cast off, or go back.
	void Act()
	{
		Vessel& v = m_vessel;
		if ( v.state == kDocked )
		{
			const Dock& d = m_storm.docks[v.dock];
			if ( ( d.kind == kDockLock || d.mid ) && d.ctl == false )
			{
				m_flyGame.UseInner( m_storm, v.dock );
			}
			else
			{
				v.CastOff();
				m_course = v.cmdHead;
			}
		}
		else if ( v.state == kWon )
		{
			SetMode( kFlyMode );
		}
		else
		{
			v.ToDock( v.last );
		}
	}

	// The tower button at an outer island: a key sets the seat tower, and a set tower cycles full, half, off, reversed.
	void TowerAction()
	{
		Vessel& v = m_vessel;
		if ( v.state != kDocked )
		{
			return;
		}
		const Dock& d = m_storm.docks[v.dock];
		if ( d.kind != kDockIsle || d.mid )
		{
			return;
		}
		const Tower& t = m_storm.towers[d.seat];
		if ( t.wild )
		{
			if ( m_flyGame.keys > 0 )
			{
				m_flyGame.UseKey( m_storm, d.seat, 1.0f );
			}
			else
			{
				m_storm.AllOuterOff();
			}
		}
		else
		{
			float sw = t.sw >= 1.0f ? 0.5f : ( t.sw > 0.0f ? 0.0f : ( t.sw == 0.0f ? -1.0f : 1.0f ) );
			m_storm.SetTower( d.seat, sw );
		}
	}

	void SeedStreak( int i )
	{
		float r = kRtree + sqrtf( Random01( &m_random ) ) * ( kRkm * 1.02f - kRtree ), a = Random01( &m_random ) * kTau;
		m_streakX[i] = r * cosf( a );
		m_streakY[i] = r * sinf( a );
		m_streakH[i] = 2.5f + Random01( &m_random ) * 9.0f;
		m_streakL[i] = 0.0f;
	}

	void StepStreaks( float stormDt, float realDt )
	{
		for ( int i = 0; i < kStreakCount; ++i )
		{
			WindSample o;
			m_storm.WindAt( m_streakX[i], m_streakY[i], &o );
			m_streakX[i] += o.ux * stormDt;
			m_streakY[i] += o.uy * stormDt;
			m_streakL[i] += realDt * 0.22f;
			float r = hypotf( m_streakX[i], m_streakY[i] );
			if ( m_streakL[i] > 1.0f || r > kRkm * 1.04f || r < kRtree * 0.8f )
			{
				SeedStreak( i );
			}
		}
	}

	// The Cloud Sea, painted with the climb bands: open air, skill band, closed air and calm.
	void PaintBands()
	{
		for ( int j = 0; j < kBandN; ++j )
		{
			for ( int i = 0; i < kBandN; ++i )
			{
				float x = ( ( (float)i + 0.5f ) / kBandN * 2.0f - 1.0f ) * kMapR;
				float y = -( ( (float)j + 0.5f ) / kBandN * 2.0f - 1.0f ) * kMapR;
				float r = hypotf( x, y );
				uint32_t c;
				if ( r > kRkm )
				{
					c = 0x182028u;
				}
				else if ( r < kRtree )
				{
					c = 0x3A6042u;
				}
				else
				{
					WindSample o;
					m_storm.WindAt( x, y, &o );
					int band = m_storm.ClimbBand( x, y, o );
					static const uint32_t bandColor[4] = { 0x3E6C7Au, 0x966C28u, 0x762A24u, 0x465260u };
					c = bandColor[band];
				}
				m_bandColors[j * kBandN + i] = c;
			}
		}
	}

	void ReadTurn()
	{
		m_turn = 0.0f;
		if ( m_mode != kFlyMode )
		{
			return;
		}
		if ( ImGui::GetCurrentContext() != nullptr && ImGui::GetIO().WantCaptureKeyboard )
		{
			return;
		}
		bool left = IsKeyDown( KEY_A ) || IsKeyDown( SAPP_KEYCODE_LEFT );
		bool right = IsKeyDown( KEY_D ) || IsKeyDown( SAPP_KEYCODE_RIGHT );
		m_turn = ( left ? 1.0f : 0.0f ) - ( right ? 1.0f : 0.0f );
	}

	void PreWorld( float dt )
	{
		if ( m_mode == kWatchMode )
		{
			m_watch.Step( dt );
			return;
		}
		m_storm.Step( dt );
		if ( m_level == kEasy && m_vessel.state == kFly )
		{
			// Easy: the pilot gives a course. The autopilot sails the best heading for it and keeps the height.
			m_vessel.cmdRate = 0.0f;
			m_vessel.Steer( m_vessel.X() + 6000.0f * cosf( m_course ), m_vessel.Y() + 6000.0f * sinf( m_course ), 0.0f, dt );
		}
		m_vessel.PreStep( dt );
	}

	void PostWorld( float dt )
	{
		m_vessel.PostStep( dt );
		if ( m_useAir )
		{
			// The storm moves on, moored or flying.
			m_air.StepField( dt );
		}
		if ( m_vessel.state == kFly && m_useAir )
		{
			m_air.Step( m_vessel.X(), m_vessel.Y(), m_vessel.Altitude(), dt );
		}
		if ( m_mode == kFlyMode )
		{
			if ( m_vessel.state == kDocked && m_seen != m_vessel.dock )
			{
				m_seen = m_vessel.dock;
				m_flyGame.Collect( m_storm, m_vessel.dock );
			}
			else if ( m_vessel.state != kDocked )
			{
				m_seen = -1;
			}
		}
	}

	void Step() override
	{
		float dt = m_context->hertz > 0.0f ? 1.0f / m_context->hertz : 0.0f;
		bool willStep = ( m_context->pause == false || m_context->singleStep > 0 ) && dt > 0.0f;

		ReadTurn();
		if ( m_mode == kFlyMode && m_vessel.state == kFly && willStep )
		{
			// The helm turns in real time at every time scale.
			if ( m_level == kEasy )
			{
				m_course += m_turn * dt * 0.95f;
				if ( m_turn != 0.0f )
				{
					m_vessel.apTimer = 0.0f;
				}
			}
			else
			{
				m_vessel.cmdHead += m_turn * dt * 0.95f;
				m_vessel.cmdRate = m_turn * 0.95f;
			}
		}

		int scale = kSpeeds[m_speedIndex] * ( m_mode == kWatchMode && m_watch.Waiting() ? 3 : 1 );
		// While the CFD grid runs, time goes no faster than x4: each step of the grid costs a few milliseconds.
		m_airSlow = m_useAir && m_air.simulating && m_vessel.state == kFly && scale > kAirSpeedCap;
		if ( m_airSlow )
		{
			scale = kAirSpeedCap;
		}
		int steps = willStep ? scale : 0;
		float stormDt = 0.0f;
		for ( int k = 0; k < steps; ++k )
		{
			PreWorld( dt );
			b3World_Step( m_simWorldId, dt, m_context->subStepCount );
			PostWorld( dt );
			stormDt += dt;
		}
		Sample::Step();

		FrameUpdate( dt, stormDt, willStep );
		DrawHud();
	}

	void FrameUpdate( float realDt, float stormDt, bool stepped )
	{
		if ( stepped )
		{
			m_clock += realDt;
			if ( m_mode == kWatchMode && m_watch.done )
			{
				m_doneT += realDt;
				if ( m_doneT > 9.0f )
				{
					SetMode( kWatchMode );
				}
			}
			if ( m_mode == kFlyMode && m_vessel.state == kLost )
			{
				m_flyHold += realDt;
				if ( m_flyHold > 3.5f )
				{
					m_vessel.ToDock( m_vessel.last );
					m_flyHold = 0.0f;
				}
			}
			m_bandT += realDt;
			if ( m_bandT > 0.5f )
			{
				m_bandT = 0.0f;
				PaintBands();
			}
			StepStreaks( stormDt, realDt );
			for ( size_t i = 0; i < m_storm.towers.size(); ++i )
			{
				const Tower& t = m_storm.towers[i];
				float wob = t.wild ? 1.0f + 0.5f * sinf( m_clock * 2.1f + (float)i * 1.7f ) : 1.0f;
				float sense = t.G > 0.0f ? 1.0f : -1.0f;
				m_towerPhase[i] += realDt * ( t.kind == kRing1 ? 2.2f : 3.0f ) * sense * t.s * wob;
			}
			m_treePhase -= realDt * 0.5f;
		}

		// Bank toward the commanded heading.
		float want = m_vessel.state == kFly ? Clamp( 0.6f * AngleDiff( m_vessel.cmdHead, m_vessel.Heading() ), -0.45f, 0.45f ) : 0.0f;
		m_bank += ( want - m_bank ) * fminf( 1.0f, realDt * 4.0f );
		UpdateCamera( realDt, false );
	}

	b3Pos ShipDisplayPos() const
	{
		const Vessel& v = m_vessel;
		float x = v.X(), y = v.Y();
		b3Pos p = P3( x, y, 10.0f + v.H * 22.0f );
		if ( v.state == kDocked )
		{
			float dr = hypotf( x, y );
			dr = dr > 0.0f ? dr : 1.0f;
			float off = m_storm.docks[v.dock].kind == kDockIsle ? 34.0f : 20.0f;
			p.x += x / dr * off;
			p.z -= y / dr * off;
		}
		return p;
	}

	void UpdateCamera( float dt, bool snap )
	{
		b3Pos look, want;
		if ( m_chase )
		{
			float head = m_vessel.Heading();
			m_camHead += AngleDiff( head, m_camHead ) * ( snap || m_camInit == false ? 1.0f : fminf( 1.0f, dt * 2.5f ) );
			float a = m_camHead + kPi, d = 105.0f, pitch = 0.36f;
			b3Pos ship = ShipDisplayPos();
			look = b3OffsetPos( ship, { 0.0f, 5.0f, 0.0f } );
			want = b3OffsetPos( look, { cosf( a ) * cosf( pitch ) * d, sinf( pitch ) * d, -sinf( a ) * cosf( pitch ) * d } );
		}
		else
		{
			if ( m_camInit )
			{
				return; // the overview camera is free: Alt + drag to orbit, scroll to zoom
			}
			float od = 980.0f, oyaw = 0.9f, opitch = 0.75f;
			look = { 0.0f, 20.0f, 0.0f };
			want = { cosf( oyaw ) * cosf( opitch ) * od, 20.0f + sinf( opitch ) * od, sinf( oyaw ) * cosf( opitch ) * od };
		}
		float k = ( snap || m_camInit == false ) ? 1.0f : 1.0f - expf( -dt * 4.5f );
		m_camInit = true;
		m_camPos = b3OffsetPos( m_camPos, b3MulSV( k, b3SubPos( want, m_camPos ) ) );

		b3Vec3 offset = b3SubPos( m_camPos, look );
		float radius = b3Length( offset );
		if ( radius < 1.0f )
		{
			return;
		}
		b3Vec3 dir = b3MulSV( 1.0f / radius, offset );
		m_camera->SetTarget( look );
		m_camera->SetOrbit( atan2f( dir.x, dir.z ), asinf( Clamp( dir.y, -0.995f, 0.995f ) ), radius );
		SetDrawOrigin( m_camera->DrawOrigin() );
	}

	const char* DockName( int index, char* buffer, int size ) const
	{
		const Dock& d = m_storm.docks[index];
		if ( d.kind == kDockIsle )
		{
			snprintf( buffer, size, "%s %c", d.mid ? "middle island" : "island", d.id );
		}
		else
		{
			snprintf( buffer, size, "ring-1 lock %d", d.i + 1 );
		}
		return buffer;
	}

	// Status pill and message, as in the design demo.
	Pill Status( char* pill, int pillSize, char* msg, int msgSize ) const
	{
		const Vessel& v = m_vessel;
		char name[32];
		float spin = m_storm.SpinOuter();
		if ( m_mode == kWatchMode )
		{
			const Watch& W = m_watch;
			if ( W.done )
			{
				snprintf( pill, pillSize, "World Tree" );
				snprintf( msg, msgSize, "It reached the first branches of the World Tree after %.0f minutes of storm time.", W.t / 60.0f );
				return kPillGood;
			}
			if ( v.state == kLost )
			{
				snprintf( pill, pillSize, "Lost" );
				snprintf( msg, msgSize, "%s",
						  v.cause == 'r' ? "The vessel went past the rim. It starts again from the last dock."
										 : "The vessel lost its height and sank into the Cloud Sea. It starts again from the last dock." );
				return kPillBad;
			}
			if ( W.stage == kStageKeys && v.state == kDocked )
			{
				const Dock& d = m_storm.docks[v.dock];
				if ( W.towersOff )
				{
					snprintf( pill, pillSize, "Towers off" );
					snprintf( msg, msgSize,
							  "Island %c. The demo now goes to the end of the outer-zone work: all 16 keys are used and all 16 "
							  "outer towers go off. The outer zone slows, stops, and then turns counter-clockwise, with the "
							  "middle zone. Then the gusts of the middle zone stop. %.0f more minutes.",
							  d.id, fmaxf( 0.0f, W.wait / 60.0f ) );
					return kPillGood;
				}
				snprintf( pill, pillSize, "Island %c", d.id );
				snprintf( msg, msgSize,
						  "Island %c. One key fragment found. Two fragments make a key, and one key sets one outer tower.", d.id );
				return kPillIdle;
			}
			if ( W.stage == kStageKeys )
			{
				snprintf( pill, pillSize, "Start state" );
				snprintf( msg, msgSize,
						  "Start state. The outer zone turns clockwise and the middle zone turns counter-clockwise. Where "
						  "they meet, the air turns over, so the middle zone is full of strong gusts (the rings on the sea). "
						  "The wild outer towers add gusts here too." );
				return kPillBad;
			}
			if ( W.stage == kStageIn && v.state == kDocked )
			{
				snprintf( pill, pillSize, "Calm" );
				snprintf( msg, msgSize, "The outer zone now turns the same way as the middle zone. The fence is gone, and the middle zone is calm." );
				return kPillGood;
			}
			if ( W.stage == kStageIn )
			{
				snprintf( pill, pillSize, "Way in" );
				snprintf( msg, msgSize, "No fence, no calm line, no strong gusts. The vessel sails in with the counter-clockwise wind to an island of the middle zone." );
				return kPillGood;
			}
			if ( W.stage == kStageMidSeat )
			{
				snprintf( pill, pillSize, "Inner keys" );
				snprintf( msg, msgSize,
						  "Middle island %c. Near ring 1 the wind is still too strong. The inner keys set two inner towers to "
						  "45%% speed. %.0f more minutes for the wind to settle.",
						  W.mid >= 0 ? m_storm.docks[W.mid].id : '?', fmaxf( 0.0f, W.wait / 60.0f ) );
				return kPillGood;
			}
			if ( W.stage == kStageDeep )
			{
				snprintf( pill, pillSize, "Middle zone" );
				snprintf( msg, msgSize, "The vessel sails with the counter-clockwise wind, across the slowed sector, to a lock on ring 1." );
				return kPillPlain;
			}
			if ( W.stage == kStageFormIn )
			{
				snprintf( pill, pillSize, "Inner keys" );
				snprintf( msg, msgSize,
						  "Moored at %s. Three inner towers go to 15%% speed. The lock hauls the vessel through the calm of "
						  "ring 1. %.0f more minutes for the wind to settle.",
						  v.state == kDocked ? DockName( v.dock, name, sizeof( name ) ) : "the lock", fmaxf( 0.0f, W.wait / 60.0f ) );
				return kPillGood;
			}
			snprintf( pill, pillSize, "Inner zone" );
			snprintf( msg, msgSize, "Last leg. The storm column of the Tree turns clockwise. The vessel sails with it to the first branches. This zone still has gusts." );
			return kPillPlain;
		}

		if ( v.state == kWon )
		{
			snprintf( pill, pillSize, "World Tree" );
			snprintf( msg, msgSize, "The vessel reached the first branches of the World Tree." );
			return kPillGood;
		}
		if ( v.state == kLost )
		{
			snprintf( pill, pillSize, "Lost" );
			snprintf( msg, msgSize, "%s",
					  v.cause == 'r' ? "Past the rim there is no wind and no lift. Back to the last dock."
									 : "The height is gone. The vessel sank into the Cloud Sea. Back to the last dock." );
			return kPillBad;
		}
		if ( v.state == kDocked )
		{
			const Dock& d = m_storm.docks[v.dock];
			snprintf( pill, pillSize, "Docked" );
			if ( d.mid )
			{
				snprintf( msg, msgSize, "%s",
						  d.ctl ? "Two inner towers are at 45% speed. Wait about 4 minutes of storm time, then cast off and "
								  "sail counter-clockwise to the lock on ring 1."
								: "Use the inner keys: two inner towers go to 45% speed. Then the way to ring 1 opens in this sector." );
			}
			else if ( d.kind == kDockIsle )
			{
				const Tower& seat = m_storm.towers[d.seat];
				if ( seat.wild && m_flyGame.keys > 0 )
				{
					snprintf( msg, msgSize, "Island %c. A key is ready. Use it at the control seat to set outer tower %d.", d.id, seat.i + 1 );
				}
				else if ( seat.wild )
				{
					snprintf( msg, msgSize,
							  "Island %c. Fragments: %d of 2. The middle zone is calm only when the net spin of the outer ring "
							  "is 0 or less (now %.1f). The demo button turns all 16 outer towers off.",
							  d.id, m_flyGame.frags, spin );
				}
				else
				{
					snprintf( msg, msgSize, "Island %c. Outer tower %d has its key. Change its speed or its direction. Net spin of the outer ring: %.1f.",
							  d.id, seat.i + 1, spin );
				}
			}
			else if ( d.ctl == false )
			{
				snprintf( msg, msgSize, "Moored at %s. Use the inner keys: three inner towers go to 15%% speed. The wind between ring 1 and the Tree then falls in this sector.",
						  DockName( v.dock, name, sizeof( name ) ) );
			}
			else
			{
				snprintf( msg, msgSize, "The wind needs 5 minutes of storm time to settle. Then cast off: the lock releases the vessel 900 m nearer to the Tree." );
			}
			return kPillIdle;
		}

		WindSample o;
		m_storm.WindAt( v.X(), v.Y(), &o );
		int band = m_storm.ClimbBand( v.X(), v.Y(), o );
		const char* zone = ( v.X() * o.uy - v.Y() * o.ux ) < 0.0f ? "clockwise" : "counter-clockwise";
		if ( v.H < 0.3f )
		{
			snprintf( pill, pillSize, "Low height" );
			snprintf( msg, msgSize, "Low height. Turn to sail across the wind, in the %s direction, to get speed and lift.", zone );
			return kPillBad;
		}
		if ( band == 3 )
		{
			snprintf( pill, pillSize, "Calm eye" );
			snprintf( msg, msgSize, "Calm air beside a tornado. The vessel has no drive here. Keep the speed and find the lock." );
			return kPillBad;
		}
		if ( band == 2 )
		{
			snprintf( pill, pillSize, "Closed air" );
			snprintf( msg, msgSize, "Closed air: the wind is too strong for the keel. Get back to open air before the height is gone." );
			return kPillBad;
		}
		if ( band == 1 )
		{
			snprintf( pill, pillSize, "Skill band" );
			snprintf( msg, msgSize, "Skill band. Distance comes only with the wind well to the side. This zone turns %s.", zone );
			return kPillPlain;
		}
		snprintf( pill, pillSize, "Open air" );
		snprintf( msg, msgSize, "Open air. This zone turns %s. Sail with that turn and point 30 to 50 degrees inside it to gain distance.", zone );
		return kPillGood;
	}

	void DrawHud()
	{
		const Vessel& v = m_vessel;
		char pill[48], msg[512];
		Status( pill, sizeof( pill ), msg, sizeof( msg ) );
		const Game& G = m_mode == kWatchMode ? m_watch.game : m_flyGame;
		DrawTextLine( "%s | %s | Time x%d%s | %s view", m_mode == kWatchMode ? "Watch" : "Fly", pill,
					  m_airSlow ? kAirSpeedCap : kSpeeds[m_speedIndex], m_airSlow ? " (local air)" : "",
					  m_chase ? "chase" : "overview" );
		DrawTextLine( "Wind %.0f %s | Grip %d%% | Height %d%% | Tree %.1f km | Keys %d + %d/2 | Outer spin %.1f", v.foil.W,
					  EfClass( v.foil.W ), (int)( v.foil.f * 100.0f + 0.5f ), (int)( v.H * 100.0f + 0.5f ),
					  hypotf( v.X(), v.Y() ) / 1000.0f, G.keys, G.frags, m_storm.SpinOuter() );
		if ( v.state == kFly )
		{
			DrawTextLine( "Lift/weight %.2f | Gain %+.0f m/s | Airspeed %.1f m/s | Altitude %.1f m | Wing CL %.2f", v.foil.LW,
						  v.gain, v.foil.vf, v.Altitude(), v.wingCl );
			if ( m_useAir && m_air.Valid() )
			{
				DrawTextLine( "Local air (Vortexel): %s | Updraft %+.1f m/s | Sail %+.1f m/s | Keel line %d%% | "
							  "Step %.1f ms",
							  m_air.simulating ? "CFD grid" : "storm field", v.local.up, LocalAlong( v.local.sx, v.local.sy ),
							  (int)( v.KeelDepth() * 100.0f + 0.5f ),
							  m_air.stepMs );
			}
		}
		if ( m_mode == kFlyMode )
		{
			DrawTextLine( "%s", m_level == kEasy ? "Easy: A/D or arrows turn the course. The autopilot sails it. Space action."
											: ( m_level == kMedium ? "Medium: A/D or arrows turn the vessel, W sail, S keel, Space action."
																  : "Hard: A/D rudder, Q/E sheet, Z/X keel, Space action." ) );
		}
	}

	// What the local air adds along the heading of the vessel: positive is a push forward.
	float LocalAlong( float dx, float dy ) const
	{
		float h = m_vessel.Heading();
		return dx * cosf( h ) + dy * sinf( h );
	}

	void Render() override
	{
		m_camera->SetDrawDistance( 4000.0f );
		Sample::Render();
		DrawAirWindow();
		DrawSea();
		DrawTreeAndTowers();
		DrawIslandsAndLocks();
		DrawEddies();
		DrawStreaks();
		DrawVessel();
	}

	void DrawSea()
	{
		float cell = 2.0f * kMapR / kBandN * kSc;
		for ( int j = 0; j < kBandN; ++j )
		{
			for ( int i = 0; i < kBandN; ++i )
			{
				float x = ( ( (float)i + 0.5f ) / kBandN * 2.0f - 1.0f ) * kMapR;
				float y = -( ( (float)j + 0.5f ) / kBandN * 2.0f - 1.0f ) * kMapR;
				if ( hypotf( x, y ) > kMapR )
				{
					continue;
				}
				b3WorldTransform xf = { P3( x, y, -0.3f ), b3Quat_identity };
				DrawCubeEx( xf, { cell, 0.6f, cell }, Rgb( m_bandColors[j * kBandN + i] ), 0.0f, 0.95f, TRANSPARENT_SHADOW_NONE );
			}
		}
		DrawCubeEx( { { 0.0f, -1.5f, 0.0f }, b3Quat_identity }, { 9000.0f, 1.0f, 9000.0f }, Rgb( 0x18222Bu ), 0.0f, 1.0f,
					TRANSPARENT_SHADOW_NONE );
		DrawRing( { 0.0f, 1.5f, 0.0f }, kR1 * kSc, 160, Rgb( 0xE6EEF1u, 0.5f ), 1.5f );
		DrawRing( { 0.0f, 1.5f, 0.0f }, kR2 * kSc, 160, Rgb( 0xE6EEF1u, 0.5f ), 1.5f );
		DrawRing( { 0.0f, 1.5f, 0.0f }, kRkm * kSc, 192, Rgb( 0xFF7A5Cu, 0.9f ), 3.0f );
	}

	void DrawTreeAndTowers()
	{
		// The storm column of the Tree: about 100 km high, clockwise.
		DrawFunnel( { 0.0f, 0.0f, 0.0f }, kRtree * kSc * 0.92f, kRtree * kSc * 1.25f, 2600.0f, 4.0f, -1.0f, m_treePhase, 14,
					Rgb( 0xFFB27Au, 0.22f ) );
		float pulse = 1.1f + 0.3f * sinf( m_clock * 2.3f );
		b3Quat spin = b3MakeQuatFromAxisAngle( b3Vec3_axisY, m_clock * 0.8f );
		DrawSphereEx( { { 0.0f, 190.0f, 0.0f }, spin }, 8.0f, Brighten( Rgb( 0x7FE3D4u ), 2.0f * pulse ), 0.0f, 0.2f, TRANSPARENT_SHADOW_NONE );
		DrawSphereEx( { { 0.0f, 190.0f, 0.0f }, spin }, 20.0f, Rgb( 0x7FE3D4u, 0.18f ), 0.0f, 0.2f, TRANSPARENT_SHADOW_NONE );

		for ( size_t i = 0; i < m_storm.towers.size(); ++i )
		{
			const Tower& t = m_storm.towers[i];
			bool big = t.kind == kRing1;
			float s = big ? 1.5f : 1.0f, sense = t.G > 0.0f ? 1.0f : -1.0f;
			b3Pos base = P3( t.x, t.y, 0.0f );
			// Clockwise tornadoes are warm, counter-clockwise are cool. A tower that a key has set has a calm ring.
			float alpha = ( 0.07f + 0.27f * fabsf( t.s ) ) * ( t.wild ? 0.75f + 0.25f * sinf( m_clock * 3.3f + (float)i ) : 1.0f );
			Vec4 color = Rgb( big ? 0x8FD0FFu : 0xFFB27Au, fminf( 1.0f, 2.2f * alpha ) );
			DrawFunnel( b3OffsetPos( base, { 0.0f, 26.0f * s, 0.0f } ), big ? 8.0f : 6.0f, big ? 30.0f : 20.0f, big ? 330.0f : 230.0f,
						3.0f, sense, m_towerPhase[i], 5, color );
			DrawRing( b3OffsetPos( base, { 0.0f, 26.0f * s, 0.0f } ), 11.0f * s, 20, t.wild ? Rgb( 0xE6EEF1u ) : Brighten( Rgb( 0x7FE3D4u ), 1.6f ), 3.0f );
		}
	}

	void DrawIslandsAndLocks()
	{
		const Vessel& v = m_vessel;
		Vec4 tether = Rgb( 0xC8B89Au, 0.8f );
		for ( int n = 0; n < kIsleCount + kMidCount; ++n )
		{
			const Dock& isle = m_storm.docks[n];
			float a = m_isleHeight[n];
			b3Pos top = P3( isle.x, isle.y, a * 1.3f );
			if ( isle.frag )
			{
				b3Quat q = b3MakeQuatFromAxisAngle( b3Vec3_axisY, m_clock * 1.6f );
				DrawSphereEx( { b3OffsetPos( top, { 0.0f, a * 0.09f + 17.0f, 0.0f } ), q }, 4.5f, Brighten( Rgb( 0xF2B441u ), 2.0f ), 0.0f,
							  0.3f, TRANSPARENT_SHADOW_NONE );
			}
			bool near = m_chase && hypotf( v.X() - isle.x, v.Y() - isle.y ) < 1100.0f;
			if ( near == false )
			{
				DrawString3D( b3OffsetPos( top, { 0.0f, 28.0f, 0.0f } ), Rgb( 0xE6EEF1u ), "%c", isle.id );
			}
			// Tether to the Tree, tied off to one side as the spokes of a bicycle wheel are.
			float th = isle.th - 1.0f;
			b3Pos p0 = { cosf( th ) * 20.0f, 150.0f, -sinf( th ) * 20.0f };
			b3Pos mid = { 0.5f * ( p0.x + top.x ), 0.5f * ( p0.y + top.y ) - 40.0f, 0.5f * ( p0.z + top.z ) };
			b3Pos previous = p0;
			for ( int k = 1; k <= 12; ++k )
			{
				float t = (float)k / 12.0f, u = 1.0f - t;
				b3Pos p = { u * u * p0.x + 2.0f * u * t * mid.x + t * t * top.x, u * u * p0.y + 2.0f * u * t * mid.y + t * t * top.y,
							u * u * p0.z + 2.0f * u * t * mid.z + t * t * top.z };
				DrawLineEx( previous, p, tether, 1.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
				previous = p;
			}
		}
		for ( int k = 0; k < kLockCount; ++k )
		{
			const Dock& q = m_storm.docks[kLockBegin + k];
			b3Quat spin = b3MakeQuatFromAxisAngle( b3Vec3_axisY, m_clock * ( q.ctl ? 3.0f : 0.6f ) );
			DrawSphereEx( { P3( q.x, q.y, 33.0f ), spin }, 4.2f, q.ctl ? Brighten( Rgb( 0x7FE3D4u ), 2.0f ) : Rgb( 0xE6EEF1u ), 0.0f,
						  0.3f, TRANSPARENT_SHADOW_NONE );
		}

		// Beacon on the target.
		float tx = 0.0f, ty = 0.0f;
		if ( Target( &tx, &ty ) )
		{
			b3Quat upright = b3MakeQuatFromAxisAngle( b3Vec3_axisZ, 0.5f * kPi );
			DrawCapsuleEx( { P3( tx, ty, 170.0f ), upright }, 160.0f, 1.4f, Rgb( 0xF2B441u, 0.4f + 0.2f * sinf( m_clock * 4.0f ) ),
						   0.0f, 0.3f, TRANSPARENT_SHADOW_NONE );
		}
	}

	bool Target( float* x, float* y ) const
	{
		if ( m_mode == kFlyMode )
		{
			if ( m_level == kEasy && m_vessel.state == kFly )
			{
				*x = m_vessel.X() + 2500.0f * cosf( m_course );
				*y = m_vessel.Y() + 2500.0f * sinf( m_course );
				return true;
			}
			return false;
		}
		int d = m_watch.TargetDock();
		if ( d == -1 )
		{
			return false;
		}
		if ( d == -2 )
		{
			*x = 0.0f;
			*y = 0.0f;
			return true;
		}
		*x = m_storm.docks[d].x;
		*y = m_storm.docks[d].y;
		return true;
	}

	// The eddies on the sea: warm rings turn clockwise, cool rings counter-clockwise.
	void DrawEddies()
	{
		int count = (int)m_storm.eddies.size();
		count = count < 480 ? count : 480;
		for ( int i = 0; i < count; ++i )
		{
			const Eddy& e = m_storm.eddies[i];
			float f = 0.9f * ( 1.0f - e.age / 300.0f );
			Vec4 c = e.G > 0.0f ? MakeVec4( 0.56f * f, 0.82f * f, f, 0.85f ) : MakeVec4( f, 0.7f * f, 0.48f * f, 0.85f );
			DrawRing( P3( e.x, e.y, 5.0f ), 9.0f, 10, Brighten( c, 1.6f ), 1.5f );
		}
	}

	// Wind streaks moved by the real wind field: long and smooth with grip, short and broken without.
	void DrawStreaks()
	{
		static const float lineColor[4][3] = { { 0.55f, 0.95f, 1.0f }, { 1.0f, 0.78f, 0.30f }, { 1.0f, 0.52f, 0.42f }, { 0.58f, 0.64f, 0.70f } };
		static const float lineLen[4] = { 18.0f, 12.0f, 7.0f, 20.0f };
		for ( int i = 0; i < kStreakCount; ++i )
		{
			float hx = m_streakX[i], hy = m_streakY[i];
			WindSample o;
			m_storm.WindAt( hx, hy, &o );
			int band = m_storm.ClimbBand( hx, hy, o );
			float f = sinf( kPi * Clamp( m_streakL[i], 0.0f, 1.0f ) ) * ( band == 0 ? 0.75f : ( band == 3 ? 0.5f : 0.95f ) );
			if ( band == 2 )
			{
				float s = ( Random01( &m_random ) - 0.5f ) * 220.0f / fmaxf( o.W, 1.0f );
				hx += -o.uy * s;
				hy += o.ux * s;
			}
			float tl = lineLen[band];
			float tx = hx - o.ux * tl, ty = hy - o.uy * tl;
			Vec4 c = MakeVec4( lineColor[band][0] * 1.4f, lineColor[band][1] * 1.4f, lineColor[band][2] * 1.4f, f );
			DrawLineEx( P3( hx, hy, m_streakH[i] ), P3( tx, ty, m_streakH[i] ), c, 1.5f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
		}
	}

	// The vessel: hull and outrigger, a fixed wing, a kite sail above and a paravane keel below, each on a line to
	// one point just above the hull.
	void DrawVessel()
	{
		const Vessel& v = m_vessel;
		if ( v.state == kLost && v.cause == 's' )
		{
			return;
		}
		b3Pos ship = ShipDisplayPos();
		b3Quat q = b3MulQuat( b3MakeQuatFromAxisAngle( b3Vec3_axisY, v.Heading() - 0.5f * kPi ),
							  b3MakeQuatFromAxisAngle( b3Vec3_axisZ, m_bank ) );
		b3WorldTransform xf = { ship, q };
		auto at = [&]( b3Vec3 local ) { return b3TransformWorldPoint( xf, local ); };
		b3Quat alongBow = b3MulQuat( q, b3MakeQuatFromAxisAngle( b3Vec3_axisY, 0.5f * kPi ) );

		Vec4 wood = Rgb( 0x8A5A36u ), line = Rgb( 0xE6EEF1u, 0.8f );
		DrawCapsuleEx( { ship, alongBow }, 6.5f, 1.5f, wood, 0.0f, 0.7f, TRANSPARENT_SHADOW_FULL );
		DrawCapsuleEx( { at( { -6.0f, -0.2f, 0.0f } ), alongBow }, 4.2f, 0.8f, wood, 0.0f, 0.7f, TRANSPARENT_SHADOW_FULL );
		for ( float z : { -2.6f, 2.6f } )
		{
			DrawCubeEx( { at( { -3.0f, 0.5f, z } ), q }, { 6.0f, 0.35f, 0.4f }, wood, 0.0f, 0.7f, TRANSPARENT_SHADOW_FULL );
		}
		DrawCubeEx( { at( { 0.0f, 0.9f, 0.5f } ), q }, { 19.0f, 0.25f, 3.2f }, Rgb( 0xD9C9A8u ), 0.0f, 0.6f, TRANSPARENT_SHADOW_FULL );

		// Kite sail: pale when it flaps, red when it stalls.
		float aoa = v.foil.aoa;
		Vec4 sailColor = v.state != kFly ? Rgb( 0xF2B441u ) : ( aoa <= 15.0f ? Rgb( 0xE6E1CFu ) : ( aoa > 35.0f ? Rgb( 0xFF7A5Cu ) : Rgb( 0xF2B441u ) ) );
		float sailScale = v.sail > 0.0f ? 1.0f : 0.45f;
		DrawRod( at( { 0.0f, 2.0f, 0.0f } ), at( { 0.0f, 2.0f + 15.0f * sailScale, 0.0f } ), 0.12f, line );
		b3Quat kite = b3MulQuat( q, b3MakeQuatFromAxisAngle( b3Vec3_axisX, 0.22f ) );
		DrawCubeEx( { at( { 0.0f, 2.0f + 16.0f * sailScale, 0.0f } ), kite }, { 6.4f * sailScale, 0.2f, 9.0f * sailScale }, sailColor,
					0.0f, 0.5f, TRANSPARENT_SHADOW_FULL );

		if ( v.keel > 0.0f )
		{
			float depth = 0.4f + 0.6f * v.KeelDepth();
			DrawRod( at( { 0.0f, -0.5f, 0.0f } ), at( { 0.0f, -10.5f * depth, 0.0f } ), 0.12f, line );
			DrawCubeEx( { at( { 0.0f, -14.0f * depth, 0.0f } ), q }, { 0.3f, 7.0f, 3.2f }, Rgb( 0x2B3440u ), 0.2f, 0.5f, TRANSPARENT_SHADOW_FULL );
			if ( v.state == kFly && v.foil.f > 0.45f )
			{
				// The keel ribbon: solid with grip, gone without.
				b3Vec3 back = b3RotateVector( q, { 0.0f, 0.0f, 26.0f } );
				b3Pos tip = at( { 0.0f, -14.0f * depth, 0.0f } );
				DrawLineEx( tip, b3OffsetPos( tip, back ), Rgb( 0x7FE3D4u, 0.8f ), 2.5f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
			}
		}

		// Trail.
		const std::vector<float>& t = v.trail;
		int n = (int)t.size() / 2;
		int first = n > kTrailMax ? n - kTrailMax : 0;
		Vec4 trailColor = Brighten( Rgb( 0xF2B441u, 0.95f ), 1.4f );
		for ( int i = first + 1; i < n; ++i )
		{
			DrawLineEx( P3( t[2 * i - 2], t[2 * i - 1], 9.0f ), P3( t[2 * i], t[2 * i + 1], 9.0f ), trailColor, 2.0f,
						OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
		}
		if ( n > 0 )
		{
			b3Pos endPoint = { ship.x, 9.0f, ship.z };
			DrawLineEx( P3( t[2 * n - 2], t[2 * n - 1], 9.0f ), endPoint, trailColor, 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
		}
	}

	// The CFD window round the vessel in the view: its outline, and the local wind at hull level. Warm arrows rise,
	// cool arrows sink.
	void DrawAirWindow()
	{
		const Vessel& v = m_vessel;
		if ( m_useAir == false || m_air.Valid() == false || v.state != kFly )
		{
			return;
		}
		b3Pos ship = ShipDisplayPos();
		float lift = ship.y - 3.0f, x0 = v.X(), y0 = v.Y(), half = LocalAir::kHalfWidth;
		Vec4 edge = m_air.simulating ? Rgb( 0x7FE3D4u, 0.9f ) : Rgb( 0x8796A5u, 0.35f );
		b3Pos c[4] = { P3( x0 - half, y0 - half, lift ), P3( x0 + half, y0 - half, lift ),
					   P3( x0 + half, y0 + half, lift ), P3( x0 - half, y0 + half, lift ) };
		for ( int i = 0; i < 4; ++i )
		{
			DrawLineEx( c[i], c[( i + 1 ) % 4], edge, 1.5f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
		}
		if ( m_air.simulating == false )
		{
			return;
		}
		constexpr int kArrows = 9;
		float alt = v.Altitude();
		for ( int j = 0; j < kArrows; ++j )
		{
			for ( int i = 0; i < kArrows; ++i )
			{
				float x = x0 + ( ( (float)i + 0.5f ) / kArrows * 2.0f - 1.0f ) * half;
				float y = y0 + ( ( (float)j + 0.5f ) / kArrows * 2.0f - 1.0f ) * half;
				if ( m_air.Distance( x, y, alt ) < 0.0f )
				{
					continue;
				}
				WindSample o;
				m_storm.WindAt( x, y, &o );
				float dx, dy, dz;
				m_air.Deviation( x, y, alt, &dx, &dy, &dz );
				float wx = o.ux + dx, wy = o.uy + dy;
				float k = Clamp( dz / 6.0f, -1.0f, 1.0f );
				Vec4 color = k >= 0.0f ? MakeVec4( 0.6f + 0.4f * k, 0.6f - 0.05f * k, 0.6f - 0.4f * k, 0.9f )
									   : MakeVec4( 0.6f + 0.35f * k, 0.6f + 0.1f * k, 0.6f - 0.4f * k, 0.9f );
				b3Pos a = P3( x, y, lift );
				b3Pos b = P3( x + wx * 4.0f, y + wy * 4.0f, lift + dz * 0.4f );
				DrawLineEx( a, b, Brighten( color, 1.4f ), 2.0f, OVERLAY_THICKNESS_PIXELS, OVERLAY_OCCLUSION_DIM );
			}
		}
	}

	// A slice of the CFD window in the panel: top view at hull level, or a side view along the heading. The colour is
	// the vertical wind, the arrows are what the local air adds to the storm wind, and dark cells are rock.
	void DrawAirSlice()
	{
		const Vessel& v = m_vessel;
		bool side = m_slice == 1;
		constexpr int kN = 32;
		int rows = side ? 13 : kN;
		float width = 15.0f * ImGui::GetFontSize(), cell = width / kN, height = cell * (float)rows;
		ImVec2 p0 = ImGui::GetCursorScreenPos();
		ImDrawList* dl = ImGui::GetWindowDrawList();
		float half = LocalAir::kHalfWidth, x0 = v.X(), y0 = v.Y(), alt = v.Altitude(), head = v.Heading();
		float hx = cosf( head ), hy = sinf( head );
		float vertical = LocalAir::kHalfHeight;

		auto point = [&]( int i, int j, float* x, float* y, float* h ) {
			float u = ( ( (float)i + 0.5f ) / kN * 2.0f - 1.0f ) * half;
			if ( side )
			{
				*x = x0 + u * hx;
				*y = y0 + u * hy;
				*h = alt + ( 1.0f - ( (float)j + 0.5f ) / (float)rows * 2.0f ) * vertical;
			}
			else
			{
				*x = x0 + u;
				*y = y0 + ( 1.0f - ( (float)j + 0.5f ) / (float)rows * 2.0f ) * half;
				*h = alt;
			}
		};

		for ( int j = 0; j < rows; ++j )
		{
			for ( int i = 0; i < kN; ++i )
			{
				float x, y, h;
				point( i, j, &x, &y, &h );
				ImVec2 a = ImVec2( p0.x + (float)i * cell, p0.y + (float)j * cell );
				ImU32 fill;
				if ( m_air.Distance( x, y, h ) < 0.0f )
				{
					fill = IM_COL32( 92, 80, 66, 255 );
				}
				else
				{
					float dx, dy, dz;
					m_air.Deviation( x, y, h, &dx, &dy, &dz );
					float k = Clamp( dz / 6.0f, -1.0f, 1.0f ), t = fabsf( k );
					int r = (int)( 34.0f + t * ( k > 0.0f ? 221.0f : 36.0f ) );
					int g = (int)( 46.0f + t * ( k > 0.0f ? 104.0f : 94.0f ) );
					int b = (int)( 58.0f + t * ( k > 0.0f ? 2.0f : 197.0f ) );
					fill = IM_COL32( r, g, b, 255 );
				}
				dl->AddRectFilled( a, ImVec2( a.x + cell + 0.5f, a.y + cell + 0.5f ), fill );
			}
		}
		for ( int j = 1; j < rows; j += 2 )
		{
			for ( int i = 1; i < kN; i += 2 )
			{
				float x, y, h;
				point( i, j, &x, &y, &h );
				if ( m_air.Distance( x, y, h ) < 0.0f )
				{
					continue;
				}
				float dx, dy, dz;
				m_air.Deviation( x, y, h, &dx, &dy, &dz );
				float px = side ? dx * hx + dy * hy : dx, py = side ? dz : dy;
				float scale = 2.0f * cell / 10.0f; // 10 m/s spans two cells
				ImVec2 a = ImVec2( p0.x + ( (float)i + 0.5f ) * cell, p0.y + ( (float)j + 0.5f ) * cell );
				ImVec2 b = ImVec2( a.x + px * scale, a.y - py * scale );
				dl->AddLine( a, b, IM_COL32( 230, 238, 241, 220 ), 1.5f );
				dl->AddCircleFilled( b, 1.8f, IM_COL32( 230, 238, 241, 220 ) );
			}
		}
		ImVec2 c = ImVec2( p0.x + 0.5f * width, p0.y + 0.5f * height );
		if ( side )
		{
			dl->AddLine( ImVec2( p0.x, c.y ), ImVec2( p0.x + width, c.y ), IM_COL32( 242, 180, 65, 120 ), 1.0f );
			dl->AddTriangleFilled( ImVec2( c.x + 7.0f, c.y ), ImVec2( c.x - 5.0f, c.y - 4.0f ),
								   ImVec2( c.x - 5.0f, c.y + 4.0f ), IM_COL32( 242, 180, 65, 255 ) );
		}
		else
		{
			auto rot = [&]( float fx, float fy ) {
				return ImVec2( c.x + fx * hx - fy * hy, c.y - ( fx * hy + fy * hx ) );
			};
			dl->AddTriangleFilled( rot( 8.0f, 0.0f ), rot( -5.0f, 4.5f ), rot( -5.0f, -4.5f ),
								   IM_COL32( 242, 180, 65, 255 ) );
		}
		dl->AddRect( p0, ImVec2( p0.x + width, p0.y + height ), IM_COL32( 14, 24, 32, 255 ) );
		ImGui::Dummy( ImVec2( width, height ) );
	}

	void DrawAirPanel()
	{
		ImGui::SeparatorText( "Local air (Vortexel)" );
		if ( m_air.Valid() == false )
		{
			ImGui::TextWrapped( "Vortexel could not start. The vessel flies in the storm wind alone." );
			return;
		}
		if ( ImGui::Checkbox( "Use the local air", &m_useAir ) )
		{
			m_vessel.air = m_useAir ? &m_air : nullptr;
			if ( m_useAir )
			{
				m_air.RequestWarmup();
			}
			m_vessel.local = LocalWind();
		}
		const Vessel& v = m_vessel;
		if ( m_useAir == false )
		{
			ImGui::TextWrapped( "Off: the vessel flies in the storm wind alone, as in the design demo." );
			return;
		}
		ImGui::Text( "Storm field %dx%d cells of %.0f m, sampled each second in %.1f ms", LocalAir::kFieldCells,
					 LocalAir::kFieldCells, LocalAir::kFieldCell, m_air.fieldMs );
		if ( v.state != kFly )
		{
			ImGui::TextWrapped( "The window sleeps while the vessel is moored. It wakes at cast-off." );
			return;
		}
		if ( m_air.nearSolid < 0.0f )
		{
			ImGui::Text( "%s | Over an island or a volume", m_air.simulating ? "CFD grid running" : "Grid asleep" );
		}
		else
		{
			ImGui::Text( "%s | Nearest island, mast or volume %.0f m",
						 m_air.simulating ? "CFD grid running" : "Grid asleep", m_air.nearSolid );
		}
		ImGui::Text( "Updraft %+.1f m/s | Sail %+.1f m/s | Keel line %d%%", v.local.up,
					 LocalAlong( v.local.sx, v.local.sy ), (int)( v.KeelDepth() * 100.0f + 0.5f ) );
		ImGui::Text( "Step %.2f ms (distance field %.2f, flow %.2f)", m_air.stepMs, m_air.geometryMs,
					 m_air.turbulenceMs );
		if ( m_airSlow )
		{
			ImGui::TextColored( ImVec4( 0.95f, 0.71f, 0.25f, 1.0f ), "Time held at x%d while the grid runs",
								kAirSpeedCap );
		}
		ImGui::RadioButton( "Top, hull level", &m_slice, 0 );
		ImGui::SameLine();
		ImGui::RadioButton( "Side, along the heading", &m_slice, 1 );
		if ( m_air.simulating )
		{
			DrawAirSlice();
			ImGui::TextColored( ImVec4( 1.0f, 0.59f, 0.24f, 1.0f ), "Updraft" );
			ImGui::SameLine();
			ImGui::TextColored( ImVec4( 0.27f, 0.55f, 1.0f, 1.0f ), "Downdraft" );
			ImGui::SameLine();
			ImGui::TextColored( ImVec4( 0.62f, 0.55f, 0.47f, 1.0f ), "Rock" );
			ImGui::SameLine();
			ImGui::TextUnformatted( "Arrows: local change" );
		}
	}

	void Keyboard( int key, int action, int modifiers ) override
	{
		(void)modifiers;
		if ( action != ACTION_PRESS )
		{
			return;
		}
		if ( key == KEY_V )
		{
			m_chase = !m_chase;
			m_camInit = false;
			return;
		}
		if ( m_mode != kFlyMode )
		{
			return;
		}
		Vessel& v = m_vessel;
		if ( key == KEY_SPACE )
		{
			Act();
		}
		else if ( m_level == kMedium && key == KEY_W )
		{
			v.sail = v.sail > 0.0f ? 0.0f : 1.0f;
		}
		else if ( m_level == kMedium && key == KEY_S )
		{
			v.keel = v.keel > 0.0f ? 0.0f : 1.0f;
		}
		else if ( m_level == kHard && ( key == KEY_Q || key == SAPP_KEYCODE_E ) )
		{
			v.sheet = Clamp( v.sheet + ( key == KEY_Q ? -3.0f : 3.0f ), 0.0f, 75.0f );
		}
		else if ( m_level == kHard && ( key == SAPP_KEYCODE_Z || key == SAPP_KEYCODE_X ) )
		{
			v.kd = Clamp( v.kd + ( key == SAPP_KEYCODE_Z ? -0.1f : 0.1f ), 0.0f, 1.0f );
		}
	}

	float InfoPanelWidthEm() const override
	{
		return 30.0f;
	}

	bool HasSolverControls() const override
	{
		return false;
	}

	void DrawMinimap()
	{
		float size = 15.0f * ImGui::GetFontSize();
		ImVec2 p0 = ImGui::GetCursorScreenPos();
		ImDrawList* dl = ImGui::GetWindowDrawList();
		float C = 0.5f * size, k = C / kMapR;
		ImVec2 c = ImVec2( p0.x + C, p0.y + C );
		auto X = [&]( float x ) { return c.x + x * k; };
		auto Y = [&]( float y ) { return c.y - y * k; };
		auto col = []( uint32_t rgb, int a = 255 ) {
			return IM_COL32( ( rgb >> 16 ) & 0xFF, ( rgb >> 8 ) & 0xFF, rgb & 0xFF, a );
		};

		dl->AddCircleFilled( c, C, col( 0x0E1820u ), 64 );
		float cell = size / kBandN;
		for ( int j = 0; j < kBandN; ++j )
		{
			for ( int i = 0; i < kBandN; ++i )
			{
				float x = ( ( (float)i + 0.5f ) / kBandN * 2.0f - 1.0f ) * kMapR;
				float y = -( ( (float)j + 0.5f ) / kBandN * 2.0f - 1.0f ) * kMapR;
				if ( hypotf( x, y ) > kMapR )
				{
					continue;
				}
				ImVec2 a = ImVec2( p0.x + (float)i * cell, p0.y + (float)j * cell );
				dl->AddRectFilled( a, ImVec2( a.x + cell + 0.5f, a.y + cell + 0.5f ), col( m_bandColors[j * kBandN + i] ) );
			}
		}
		dl->AddCircle( c, kR1 * k, col( 0x0E1820u, 140 ), 64, 1.5f );
		dl->AddCircle( c, kR2 * k, col( 0x0E1820u, 140 ), 64, 1.5f );
		dl->AddCircle( c, kRkm * k, col( 0xFF7A5Cu ), 64, 2.5f );
		for ( const Tower& t : m_storm.towers )
		{
			bool big = t.kind == kRing1;
			float r = ( big ? 4.5f : 3.4f ) * ( 0.55f + 0.45f * fabsf( t.s ) );
			uint32_t fill = t.wild ? ( big ? 0x8FD0FFu : 0xFFB27Au ) : 0x7FE3D4u;
			dl->AddCircleFilled( ImVec2( X( t.x ), Y( t.y ) ), r, col( fill ), 12 );
			dl->AddCircle( ImVec2( X( t.x ), Y( t.y ) ), r, t.s < 0.0f ? col( 0xFFFFFFu ) : col( 0x0E1820u ), 12, t.s < 0.0f ? 2.0f : 1.0f );
		}
		for ( int i = 0; i < kLockCount; ++i )
		{
			const Dock& q = m_storm.docks[kLockBegin + i];
			ImVec2 m = ImVec2( X( q.x ), Y( q.y ) );
			dl->AddQuadFilled( ImVec2( m.x, m.y - 4.5f ), ImVec2( m.x + 4.5f, m.y ), ImVec2( m.x, m.y + 4.5f ), ImVec2( m.x - 4.5f, m.y ),
							   q.ctl ? col( 0x7FE3D4u ) : col( 0xE6EEF1u ) );
		}
		for ( int i = 0; i < kIsleCount + kMidCount; ++i )
		{
			const Dock& d = m_storm.docks[i];
			ImVec2 m = ImVec2( X( d.x ), Y( d.y ) );
			dl->AddRectFilled( ImVec2( m.x - 3.5f, m.y - 3.5f ), ImVec2( m.x + 3.5f, m.y + 3.5f ), d.frag ? col( 0xF2B441u ) : col( 0xE6EEF1u ) );
		}
		dl->AddCircleFilled( c, 7.0f, col( 0x2F5D3Au ), 16 );
		float tx, ty;
		if ( Target( &tx, &ty ) )
		{
			dl->AddCircle( ImVec2( X( tx ), Y( ty ) ), 10.0f + 2.0f * sinf( m_clock * 4.0f ), col( 0xF2B441u ), 20, 2.5f );
		}
		const Vessel& v = m_vessel;
		if ( v.state != kLost )
		{
			float h = v.Heading(), ch = cosf( h ), sh = sinf( h );
			ImVec2 m = ImVec2( X( v.X() ), Y( v.Y() ) );
			auto rot = [&]( float fx, float fy ) { return ImVec2( m.x + fx * ch - fy * sh, m.y - ( fx * sh + fy * ch ) ); };
			dl->AddTriangleFilled( rot( 13.0f, 0.0f ), rot( -8.0f, 7.0f ), rot( -8.0f, -7.0f ), col( 0xF2B441u ) );
			dl->AddTriangle( rot( 13.0f, 0.0f ), rot( -8.0f, 7.0f ), rot( -8.0f, -7.0f ), col( 0x0E1820u ), 2.0f );
		}
		ImGui::Dummy( ImVec2( size, size ) );
	}

	bool DrawControls() override
	{
		ImGui::PushID( "StormSailer" );
		Vessel& v = m_vessel;

		int mode = (int)m_mode;
		ImGui::RadioButton( "Watch", &mode, kWatchMode );
		ImGui::SameLine();
		ImGui::RadioButton( "Fly", &mode, kFlyMode );
		if ( mode != (int)m_mode )
		{
			SetMode( (Mode)mode );
		}
		ImGui::SameLine();
		ImGui::SetNextItemWidth( 7.5f * ImGui::GetFontSize() );
		const char* speedNames[4] = { "Time x3", "Time x6", "Time x12", "Time x24" };
		ImGui::Combo( "##speed", &m_speedIndex, speedNames, 4 );
		ImGui::SameLine();
		if ( ImGui::Button( m_chase ? "View: chase (V)" : "View: overview (V)" ) )
		{
			m_chase = !m_chase;
			m_camInit = false;
		}

		char pill[48], msg[512];
		Pill kind = Status( pill, sizeof( pill ), msg, sizeof( msg ) );
		ImVec4 pillColor = kind == kPillGood ? ImVec4( 0.50f, 0.89f, 0.83f, 1.0f )
											 : ( kind == kPillBad ? ImVec4( 1.0f, 0.48f, 0.36f, 1.0f )
																  : ( kind == kPillIdle ? ImVec4( 0.62f, 0.70f, 0.73f, 1.0f ) : ImVec4( 0.95f, 0.71f, 0.25f, 1.0f ) ) );
		ImGui::TextColored( pillColor, "[ %s ]", pill );
		ImGui::TextWrapped( "%s", msg );

		const Game& G = m_mode == kWatchMode ? m_watch.game : m_flyGame;
		ImGui::Text( "Wind %.0f %s | Grip %d%% | Tree %.1f km", v.foil.W, EfClass( v.foil.W ), (int)( v.foil.f * 100.0f + 0.5f ),
					 hypotf( v.X(), v.Y() ) / 1000.0f );
		if ( v.state == kFly )
		{
			ImGui::Text( "Lift/weight %.2f | Gain %+.0f m/s | Airspeed %.0f m/s", v.foil.LW, v.gain, v.foil.vf );
		}
		ImGui::Text( "Keys %d + %d/2 | Outer spin %.1f of 16", G.keys, G.frags, m_storm.SpinOuter() );
		ImGui::ProgressBar( v.H, ImVec2( -1.0f, 0.0f ), "Height, 20 m band" );

		if ( m_mode == kFlyMode )
		{
			ImGui::SeparatorText( "Helm" );
			int level = (int)m_level;
			const char* levelNames[3] = { "Control: easy", "Control: medium", "Control: hard" };
			ImGui::SetNextItemWidth( 10.0f * ImGui::GetFontSize() );
			if ( ImGui::Combo( "##level", &level, levelNames, 3 ) )
			{
				SetLevel( (ControlLevel)level );
			}
			if ( v.state == kFly )
			{
				float ao = v.foil.aoa;
				const char* force = ao <= 15.0f ? "FLAPS" : ( ao < 28.0f ? "part force" : ( ao <= 35.0f ? "full force" : "STALL" ) );
				if ( m_level == kEasy )
				{
					ImGui::Text( "Autopilot: course %.0f deg, sheet and keel automatic", Wrap( m_course ) * 180.0f / kPi );
				}
				else if ( m_level == kMedium )
				{
					ImGui::Text( "Sheet automatic: wind on the sail %.0f deg (%s)", ao, force );
				}
				else
				{
					ImGui::Text( "Wind on the sail %.0f deg: %s | leeway %.0f deg%s", ao, force, v.foil.slip * 180.0f / kPi,
								 v.foil.kstall ? " KEEL STALL" : "" );
				}
			}
			if ( m_level == kMedium )
			{
				bool sail = v.sail > 0.0f, keel = v.keel > 0.0f;
				if ( ImGui::Checkbox( "Sail tight (W)", &sail ) )
				{
					v.sail = sail ? 1.0f : 0.0f;
				}
				ImGui::SameLine();
				if ( ImGui::Checkbox( "Keel out (S)", &keel ) )
				{
					v.keel = keel ? 1.0f : 0.0f;
				}
			}
			else if ( m_level == kHard )
			{
				ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
				ImGui::SliderFloat( "Sheet (Q/E)", &v.sheet, 0.0f, 75.0f, "%.0f deg" );
				float keelPct = v.kd * 100.0f;
				ImGui::SetNextItemWidth( 12.0f * ImGui::GetFontSize() );
				if ( ImGui::SliderFloat( "Keel depth (Z/X)", &keelPct, 0.0f, 100.0f, "%.0f%%" ) )
				{
					v.kd = keelPct / 100.0f;
				}
			}

			const char* label = "Return to last dock";
			if ( v.state == kDocked )
			{
				const Dock& d = m_storm.docks[v.dock];
				label = ( d.kind == kDockLock || d.mid ) && d.ctl == false ? "Use the inner keys" : "Cast off";
			}
			else if ( v.state == kWon )
			{
				label = "Start again";
			}
			char actLabel[64];
			snprintf( actLabel, sizeof( actLabel ), "%s (Space)", label );
			if ( ImGui::Button( actLabel, ImVec2( -FLT_MIN, 0.0f ) ) )
			{
				Act();
			}
			if ( v.state == kDocked )
			{
				const Dock& d = m_storm.docks[v.dock];
				if ( d.kind == kDockIsle && d.mid == false )
				{
					const Tower& seat = m_storm.towers[d.seat];
					char towerLabel[64] = "";
					if ( seat.wild )
					{
						if ( m_flyGame.keys > 0 )
						{
							snprintf( towerLabel, sizeof( towerLabel ), "Use key on tower %d", seat.i + 1 );
						}
						else if ( m_storm.SpinOuter() > 0.0f )
						{
							snprintf( towerLabel, sizeof( towerLabel ), "Demo: all 16 towers off" );
						}
					}
					else
					{
						snprintf( towerLabel, sizeof( towerLabel ), "Tower %d: %s", seat.i + 1,
								  seat.sw >= 1.0f ? "full" : ( seat.sw > 0.0f ? "half" : ( seat.sw == 0.0f ? "off" : "reversed" ) ) );
					}
					if ( towerLabel[0] != 0 && ImGui::Button( towerLabel, ImVec2( -FLT_MIN, 0.0f ) ) )
					{
						TowerAction();
					}
				}
			}
		}

		DrawAirPanel();

		ImGui::SeparatorText( "Map" );
		DrawMinimap();
		ImGui::TextColored( ImVec4( 0.55f, 0.95f, 1.0f, 1.0f ), "Open air" );
		ImGui::SameLine();
		ImGui::TextColored( ImVec4( 1.0f, 0.78f, 0.30f, 1.0f ), "Skill band" );
		ImGui::SameLine();
		ImGui::TextColored( ImVec4( 1.0f, 0.36f, 0.28f, 1.0f ), "Closed" );
		ImGui::SameLine();
		ImGui::TextColored( ImVec4( 0.58f, 0.64f, 0.70f, 1.0f ), "Calm eye" );
		ImGui::TextColored( ImVec4( 0.50f, 0.89f, 0.83f, 1.0f ), "Steady tower" );
		ImGui::SameLine();
		ImGui::TextColored( ImVec4( 0.95f, 0.71f, 0.25f, 1.0f ), "Key fragment" );

		ImGui::PopID();
		return true;
	}

	static Sample* Create( SampleContext* context )
	{
		return new VortexelStormSailer( context );
	}

private:
	Storm m_storm;
	b3WorldId m_simWorldId = b3_nullWorldId;
	LocalAir m_air;
	bool m_useAir = true;
	bool m_airSlow = false;
	int m_slice = 0;
	Vessel m_vessel;
	Watch m_watch;
	Game m_flyGame;
	Mode m_mode = kWatchMode;
	ControlLevel m_level = kMedium;
	int m_speedIndex = 3;
	bool m_chase = true;
	bool m_camInit = false;
	float m_camHead = 0.0f;
	b3Pos m_camPos = { 0.0f, 400.0f, 900.0f };
	float m_turn = 0.0f;
	float m_bank = 0.0f;
	float m_course = 0.0f;
	int m_seen = -1;
	float m_flyHold = 0.0f;
	float m_doneT = 0.0f;
	float m_bandT = 0.0f;
	float m_clock = 0.0f;
	float m_treePhase = 0.0f;
	uint32_t m_random = 1u;
	std::vector<float> m_isleHeight;
	std::vector<float> m_towerPhase;
	std::vector<uint32_t> m_bandColors;
	std::vector<float> m_streakX, m_streakY, m_streakH, m_streakL;
};

static int sampleVortexelStormSailer = RegisterSample( "Vortexel", "Storm Sailer", VortexelStormSailer::Create );
