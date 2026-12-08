// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

// Storm Sailer: the simulation core of the sample, with no drawing and no UI, so a headless test can run it.
//
// The storm is 15 km in radius. The World Tree at the centre turns clockwise, 8 inner tornado towers turn
// counter-clockwise and 16 outer towers turn clockwise. A 2D fluid model on a 128 x 128 staggered grid carries the
// wind from one tower state to the next, and wild towers and centrifugally unstable shear shed eddies into it.
//
// The plane of the storm uses map coordinates (x east, y north). The box3d world is y-up, so a map point (x, y) at
// altitude h is the world point (x, h, -y).
//
// The vessel is a box3d rigid body at real scale. A kite sail above and a paravane keel below hang on lines from one
// point at the centre of mass, so their forces make no heeling moment. The wing at hull level carries the weight.
// Every foil force is 0.5 * density * area * coefficient(angle) * speed^2, taken relative to the air at that foil.

#pragma once

#include "box3d/box3d.h"

#include <stdint.h>
#include <vector>

namespace storm
{
constexpr float kTau = 6.28318531f;
constexpr float kPi = 3.14159265f;
constexpr float kRkm = 15000.0f;	 // storm radius: each of the three zones is 5 km wide
constexpr float kR1 = kRkm / 3.0f;	 // ring of the inner towers
constexpr float kR2 = 2.0f * kRkm / 3.0f; // ring of the outer towers
constexpr float kRt = 750.0f;
constexpr float kRtree = 2250.0f; // the first branches of the World Tree: the goal
constexpr float kLockLen = 900.0f;
constexpr float kTowerTime = 90.0f; // a tower needs 90 s for each unit of change
constexpr float kWait = 300.0f;		// the wind is steady about 5 minutes after a tower change

inline float Clamp( float x, float a, float b )
{
	return x < a ? a : ( x > b ? b : x );
}

inline float Deg( float d )
{
	return d * kPi / 180.0f;
}

float Wrap( float a );
float AngleDiff( float a, float b );

// Vessel specification: three real foils.
struct VesselSpec
{
	float mass = 1000.0f;
	float rho = 1.2f;
	float densRatio = 2.0f; // density of the Cloud Sea air over the open air
	float slow = 0.25f;		// speed of the Cloud Sea air as a share of the storm wind
	float reach = 16.0f;	// sail centre to keel centre (m)
	float hullDepth = 5.5f; // sail centre to hull (m)
	float sailArea = 8.0f, sailCl = 1.3f, sailCd0 = 0.06f, sailK = 0.10f;
	float keelArea = 13.0f, keelClAlpha = 5.0f, keelClMax = 1.1f, keelCd0 = 0.015f, keelK = 0.02f;
	float wingArea = 22.0f, wingAspect = 8.9f, wingClMax = 1.4f, wingCd0 = 0.02f, wingE = 0.8f;
	float hullCdA = 0.6f;
	float wingClStall = 2.2f; // with the slotted flap, the wing stalls past this lift coefficient
};

struct WindSample
{
	float W = 0.0f;	 // speed of the storm wind
	float ux = 0.0f; // storm wind at the top of the mixed layer
	float uy = 0.0f;
	float f = 1.0f;	 // depth fraction of the keel in the mixed layer
	float lx = 0.0f; // wind at the keel
	float ly = 0.0f;
};

enum TowerKind
{
	kRing1 = 0,
	kRing2 = 1,
};

struct Tower
{
	TowerKind kind;
	int i;
	float r, th, x, y;
	float G; // circulation / 2 pi in m2/s. Clockwise is negative
	float a; // core radius (m)
	float s; // speed setting: 1 full, 0 off, -1 reversed
	float sw; // target speed setting
	bool wild;
	bool calm;
	bool phSet;
	float ph;
	float sgn;
};

enum DockKind
{
	kDockIsle = 0,
	kDockLock = 1,
};

struct Dock
{
	DockKind kind;
	bool mid;
	char id;
	int i;
	float r, th, x, y;
	bool ctl;
	bool frag;
	int seat;  // tower index of the control seat of an outer island
	int tower; // tower index beside a lock
};

struct Eddy
{
	float x, y, G, age, rmax;
	bool shear;
};

// Dock index ranges in Storm::docks.
constexpr int kIsleBegin = 0;
constexpr int kIsleCount = 16;
constexpr int kMidBegin = 16;
constexpr int kMidCount = 8;
constexpr int kLockBegin = 24;
constexpr int kLockCount = 8;

class Storm
{
public:
	Storm();

	void Reset( uint32_t seed );
	void Step( float dt ); // towers, fluid, eddies

	void WindAt( float x, float y, WindSample* out ) const;
	// 0 open, 1 skill, 2 closed, 3 calm
	int ClimbBand( float x, float y, const WindSample& o ) const;
	// Thickness of the mixed layer (Richardson rule) and the depth fraction of a point in it.
	float LayerHeight( float W ) const;
	float DepthFrac( float W, float depth ) const;

	void SetTower( int index, float sw );
	void Brake( int dockIndex );
	float SpinOuter() const;
	void AllOuterOff();

	float Random();

	VesselSpec spec;
	std::vector<Tower> towers; // 8 inner (ring 1), then 16 outer (ring 2)
	std::vector<Dock> docks;   // 16 outer islands, 8 middle islands, 8 locks
	std::vector<Eddy> eddies;
	bool towersMoving = false;
	float time = 0.0f;

private:
	float SampleU( const float* A, float x, float y ) const;
	float SampleV( const float* A, float x, float y ) const;
	void AdvectFrom( const float* AU, const float* AV );
	void Project( int iters );
	float PinRate( float x, float y ) const;
	void Build();
	void Target();
	void FluidInit();
	void FluidStep();
	void FluidAdvance( float dt );
	void StepEddies( float dt );
	void ShearProfile();
	void StepShear( float dt );

	std::vector<float> m_u, m_v, m_u0, m_v0, m_bu, m_bv, m_tu, m_tv, m_fu, m_fv, m_q, m_src, m_au, m_av, m_eu, m_ev;
	std::vector<float> m_towerU, m_towerV; // wind of each tower at full strength
	std::vector<float> m_shearD, m_shearC;
	float m_shearT = 0.0f;
	bool m_shearReady = false;
	float m_fluidAcc = 0.0f;
	uint32_t m_seed = 12345u;
	bool m_built = false;
};

// Point-mass vessel for the autopilot: it predicts where each heading leads. It uses the horizontal foils of the
// body, and a quasi-static sink from the lift the wing lacks.
struct PointVessel
{
	float x, y, vx, vy, head, z, grace;
	float sail, keel, kd, sheet;
	bool man;
	float LW, W, f, slip, th, aoa, trim, side;
	bool kstall;
	float H;
};

// What the local air (storm_sailer_air.h) adds to the storm wind at each foil, on the map plane (east, north), and
// up at the wing. Zero where the local air is quiet, and in the predictions of the autopilot.
struct LocalWind
{
	float sx = 0.0f, sy = 0.0f; // at the sail
	float hx = 0.0f, hy = 0.0f; // at the hull
	float kx = 0.0f, ky = 0.0f; // at the keel
	float up = 0.0f;			// vertical wind at the wing
};

struct FoilState
{
	float x, y, vx, vy, head;
	float sail, keel, kd, sheet;
	bool man;
	float sink; // depth of the sail below the top of the mixed layer (m)
	LocalWind local = {};
};

struct FoilResult
{
	float Fx = 0.0f, Fy = 0.0f; // horizontal force of the sail, the keel and the hull, on the map plane
	float vf = 0.0f;			// forward airspeed at the hull
	float qw = 0.0f;			// dynamic pressure on the wing
	float LW = 0.0f;			// wing lift at its trim limit over the weight
	float W = 0.0f, f = 1.0f, slip = 0.0f, th = 0.0f, aoa = 0.0f, trim = 0.0f, side = 0.0f;
	bool kstall = false;
};

class LocalAir;

float SheetOpt( float b );
void ComputeFoils( const Storm& storm, const FoilState& s, FoilResult* out );
// With the local air, a point inside its CFD window feels what the local air adds there, and rises or sinks with it.
void PointStep( const Storm& storm, PointVessel* v, float dt, const LocalAir* air = nullptr );

enum VesselState
{
	kDocked = 0,
	kFly = 1,
	kLost = 2,
	kWon = 3,
};

enum ControlLevel
{
	kEasy = 0,
	kMedium = 1,
	kHard = 2,
};

// The vessel as a box3d body. The body has no shapes: it flies alone through the storm.
class Vessel
{
public:
	void Create( b3WorldId worldId, Storm* storm );
	void ToDock( int dockIndex );
	void CastOff();
	void SetLevel( ControlLevel level );

	void PreStep( float dt );  // forces and torques before the world step
	void PostStep( float dt ); // docks, rim, sea and goal after the world step

	// Autopilot: try each heading for a short time ahead, take the one that gets nearest without losing height.
	void Steer( float tx, float ty, float keepR, float dt );

	float X() const;
	float Y() const;
	float Altitude() const;
	float Speed() const;
	float Heading() const;

	Storm* storm = nullptr;
	const LocalAir* air = nullptr; // the local air at the foils, or null for the storm wind alone
	LocalWind local;
	b3BodyId bodyId = b3_nullBodyId;
	VesselState state = kDocked;
	int dock = -1;
	int last = -1;
	int only = -2; // dock the autopilot is bound for: -1 none, -2 any
	bool away = false;
	char cause = ' '; // 'r' rim, 's' sea
	float grace = 0.0f;
	float H = 1.0f;
	float cmdHead = 0.0f;
	float cmdRate = 0.0f; // turn rate of the commanded heading, fed forward to the helm
	float apHead = 0.0f;
	bool apHas = false;
	float apTimer = 0.0f;
	float sail = 1.0f, keel = 1.0f, kd = 1.0f, sheet = 30.0f;
	float kdLimit = 1.0f; // the winch shortens the keel line where rock is near the keel
	float KeelDepth() const
	{
		return kd < kdLimit ? kd : kdLimit;
	}
	bool man = false;
	ControlLevel level = kMedium;
	FoilResult foil;
	float gain = 0.0f;
	float wingCl = 0.0f;
	float t = 0.0f;
	std::vector<float> trail;
	float trailAcc = 0.0f;

	// Flight level: the hull holds 20 m over the Cloud Sea, the sail is then at the top of the mixed layer.
	static constexpr float kFlightLevel = 20.0f;
};

struct Game
{
	int frags = 0;
	int keys = 0;
	bool Collect( Storm& storm, int dockIndex );
	bool UseKey( Storm& storm, int towerIndex, float sw );
	bool UseInner( Storm& storm, int dockIndex );
};

enum WatchStage
{
	kStageKeys = 0,
	kStageIn,
	kStageMidSeat,
	kStageDeep,
	kStageFormIn,
	kStageInner,
};

// The pilot of the Watch mode: it plays the whole route from an outer island to the World Tree.
struct Watch
{
	void Start( Storm* storm, Vessel* vessel, uint32_t seed );
	void Step( float dt );
	bool Waiting() const;
	int TargetDock() const; // -1 none, -2 the Tree

	Storm* storm = nullptr;
	Vessel* v = nullptr;
	Game game;
	WatchStage stage = kStageKeys;
	int hop = 0;
	float wait = 3.0f;
	bool done = false;
	float hold = 0.0f;
	int lost = 0;
	int goal = -1;
	int mid = -1;
	bool towersOff = false;
	float t = 0.0f;
};

} // namespace storm
