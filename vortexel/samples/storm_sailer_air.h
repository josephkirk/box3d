// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

// Storm Sailer: the local air around the vessel, run by Vortexel. It is a prototype of the wind system of the game
// (Designs/Tech/WindSimulation.md), with the same three layers:
//
// 1. World control: the storm model (storm_sailer_sim.h) gives the base wind of the whole 15 km storm: the World Tree
//    vortex, the towers, their eddies and the shear between the zones.
// 2. Wind volumes: each tornado tower has a Vortexel cylinder emitter with its updraft and its inflow. Its strength
//    follows the speed setting of the tower.
// 3. Local flow: a Vortexel CFD grid of 480 x 192 x 480 m moves with the vessel. The islands, the tower masts and the
//    locks are box3d static shapes at real scale, and Vortexel builds a distance field from them. The air flows round
//    them: it rises up the windward cliff of an island and leaves a wind shadow behind a hill.
//
// One query covers the whole storm, the way Vortexel covers the whole area of a game: it simulates the air only near
// the focus, and everywhere else evaluates the atmosphere and the wind volumes, blended at the edge of the grid. The
// storm model, sampled on a 256 m grid once a second, is the gridded atmosphere of Vortexel: the target of the
// injection inside the window, the inflow at its edges and the wind outside it. Far from all solids and volumes the
// window sleeps, and the query is the storm field alone.
//
// The vessel takes the storm wind from the storm model itself and adds the deviation: the Vortexel wind less the
// storm field.

#pragma once

#include "box3d_vortexel/vortexel.h"
#include "storm_sailer_sim.h"

#include <memory>
#include <vector>

namespace storm
{
class AirTaskPool;

// Real radius of island n (0 to 23): 550, 625 or 700 m.
float IslandRadius( int dockIndex );

class LocalAir
{
public:
	LocalAir();
	~LocalAir();
	LocalAir( const LocalAir& ) = delete;
	LocalAir& operator=( const LocalAir& ) = delete;

	// Builds the real-scale islands, masts and locks in the world of the vessel, then the Vortexel system on it.
	bool Create( b3WorldId worldId, const Storm* storm );
	void Destroy();

	// Asks for the warm-up at the next step in which the grid runs. Call it when the air is switched on again after
	// it was off, since the focus is stale then.
	void RequestWarmup();

	// Call after the world step while the vessel flies. A jump of the focus (cast-off, a reset) rebuilds the window.
	void Step( float x, float y, float alt, float dt );

	// What the local air adds to the storm wind at a map point and altitude (east, north, up).
	void Deviation( float x, float y, float h, float* dx, float* dy, float* dz ) const;

	// Full local wind at a map point and altitude (east, north, up), and the signed distance to the nearest solid.
	void Wind( float x, float y, float h, float* wx, float* wy, float* wz ) const;
	float Distance( float x, float y, float h ) const;

	bool Valid() const
	{
		return m_system != nullptr;
	}

	// Samples the storm field for Vortexel once a second of storm time. Call every frame, moored or flying.
	void StepField( float dt );

	// The storm field: 132 x 132 cells of 256 m, 34 km across.
	static constexpr float kFieldCell = 256.0f;
	static constexpr int kFieldCells = 132;

	// Half width and half height of the CFD window, and its cell size.
	static constexpr float kHalfWidth = 240.0f;
	static constexpr float kHalfHeight = 96.0f;
	static constexpr float kCell = 8.0f;

	bool simulating = false;  // the CFD grid runs (a solid or a wind volume is near)
	float nearSolid = 1.0e9f; // distance from the focus to the edge of the nearest island, mast or tower volume
	float focusX = 0.0f, focusY = 0.0f, focusH = 0.0f;
	float stepMs = 0.0f; // smoothed cost of one step, and of its two modules
	float geometryMs = 0.0f;
	float turbulenceMs = 0.0f;
	int solidCells = 0;
	int warmups = 0;
	float fieldMs = 0.0f; // cost of one sampling of the storm field

private:
	void BuildScenery( b3WorldId worldId );
	void UpdateEmitters();
	void SampleField();

	const Storm* m_storm = nullptr;
	b3vSystem* m_system = nullptr;
	std::vector<b3Vec3> m_field; // the storm field on the cell centres, the atmosphere of Vortexel
	float m_fieldAge = 0.0f;
	std::unique_ptr<AirTaskPool> m_pool;
	std::vector<b3vWindEmitterId> m_towerEmitters;
	std::vector<b3BodyId> m_bodies;
	bool m_hasFocus = false;
	bool m_needWarmup = false;
};
} // namespace storm
