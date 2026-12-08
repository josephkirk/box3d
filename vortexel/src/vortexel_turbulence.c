// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_geometry.h"
#include "box3d_vortexel/vortexel_turbulence.h"
#include "vortexel_internal.h"
#include "vortexel_simd.h"

#include <float.h>
#include <string.h>

// Emitter registry interface, implemented in vortexel_wind_emitter.c. The prototypes there must stay identical.
typedef struct b3vEmitterRegistry b3vEmitterRegistry;

int64_t b3vEmitterRegistry_ComputeMemory( const b3vTurbulenceDef* def );
b3vEmitterRegistry* b3vEmitterRegistry_Create( const b3vTurbulenceDef* def );
void b3vEmitterRegistry_Destroy( b3vEmitterRegistry* registry );
b3vWindEmitterId b3vEmitterRegistry_Add( b3vEmitterRegistry* registry, const b3vWindEmitter* emitter, float lifetime );
void b3vEmitterRegistry_Remove( b3vEmitterRegistry* registry, b3vWindEmitterId id );
const b3vWindEmitter* b3vEmitterRegistry_Find( const b3vEmitterRegistry* registry, b3vWindEmitterId id );
void b3vEmitterRegistry_Replace( b3vEmitterRegistry* registry, b3vWindEmitterId id, const b3vWindEmitter* emitter );
void b3vEmitterRegistry_Update( b3vEmitterRegistry* registry, float timeStep );
b3Vec3 b3vEmitterRegistry_Evaluate( const b3vEmitterRegistry* registry, b3Vec3 localPosition, float time, float rangeScale,
									uint32_t requiredFlags, const b3AABB* presentBounds, bool occluded, float* calm );
void b3vEmitterRegistry_Inject( const b3vEmitterRegistry* registry, float* const faces[3], const uint8_t* cellFlags,
								const int32_t cellCounts[3], const int32_t originCell[3], float cellSize, float time,
								float couplingStep );
void b3vEmitterRegistry_FillView( const b3vEmitterRegistry* registry, b3vTurbulenceBufferView* view );
int32_t b3vEmitterRegistry_GetActiveCount( const b3vEmitterRegistry* registry );
int32_t b3vEmitterRegistry_GetAnalyticOnlyCount( const b3vEmitterRegistry* registry );

#define B3V_MIN_CELL_COUNT 4
#define B3V_MAX_CELL_COUNT 256
#define B3V_MAX_VOXELS_PER_CELL 256
#define B3V_INDOOR_MAX_CELLS 64
#define B3V_CELL_COLLIDER_CANDIDATES 64
// Cell coordinates stay far inside the int32_t range, which keeps all index arithmetic defined.
#define B3V_MAX_FOCUS_CELL 100000000.0f
#define B3V_CELL_MIN_RANGE 256
#define B3V_FACE_MIN_RANGE 512

struct b3vTurbulence
{
	b3vTurbulenceDef def;
	b3vEmitterRegistry* registry;

	b3vIndoorVolume* indoorVolumes;
	b3AABB* indoorBounds;
	b3vSpatialHash indoorHash;
	int32_t indoorCount;

	int32_t cells[3];
	int32_t cellCount;
	int32_t faceDims[3][3];
	int32_t faceCounts[3];

	// Staggered MAC faces and the same sized scratch (advection target and recentering buffer).
	float* faces[3];
	float* scratch[3];

	b3Vec3* velocity;
	float* pressure;
	float* divergence;
	b3Vec3* vorticity;
	float* vorticityMagnitude;
	float* injectionWeight;
	b3Vec3* solidVelocity;
	uint8_t* cellFlags;
	uint8_t* occlusion;
	uint8_t* staticFlags;
	float* staticBaseWeight;

	int32_t coarseCells[3];
	int32_t coarseCellCount;
	uint8_t* coarseFlags;
	float* coarseRhs;
	float* coarsePressure;

	// Absolute cell coordinate of cell (0, 0, 0).
	int32_t origin[3];
	int32_t cachedOrigin[3];
	uint64_t indoorRevision;
	uint64_t cachedGeomRev;
	uint64_t cachedIndoorRev;
	const b3vGeometry* cachedGeometry;
	int32_t occlusionPerCell;
	float time;
	int64_t byteCount;
	b3vAtmosphereGrid atmosphere;
	bool hasAtmosphere;
	bool allocated;
	bool enabled;
	bool hasOrigin;
	bool hasStaticMask;
	bool hadWindColliders;

	b3vTurbulenceStats stats;
};

typedef struct PassContext
{
	b3vTurbulence* turbulence;
	int32_t axis;
	int32_t color;
	int32_t shift[3];
	float timeStep;
	float factor;
	float invCellSize;
	float invMaskWindSpeed;
	const b3vDynamicCollider* colliders;
	int32_t colliderCount;
	bool hasWindColliders;
	bool clearSolidVelocity;
	b3Vec3 windColliderMin;
	b3Vec3 windColliderMax;
	bool hasIndoor;
	b3Vec3 indoorMin;
	b3Vec3 indoorMax;
} PassContext;

// Definition, memory and lifetime

b3vTurbulenceDef b3vDefaultTurbulenceDef( void )
{
	b3vTurbulenceDef def;
	memset( &def, 0, sizeof( def ) );
	def.anchor = b3Pos_zero;
	def.geometry = NULL;
	def.enableSimulation = true;
	def.cellSize = 1.0f;
	def.cellCountX = 64;
	def.cellCountY = 32;
	def.cellCountZ = 64;
	def.recenterCells = 4;
	def.pressureIterations = 20;
	def.pressureRelaxation = 1.0f;
	def.vorticityStrength = 0.35f;
	def.velocityDamping = 0.05f;
	def.maxTimeStep = 1.0f / 30.0f;
	def.solidThreshold = 0.5f;
	def.injectionRate = 1.5f;
	def.complexityLow = 0.01f;
	def.complexityHigh = 0.06f;
	def.pressureMaskLow = 0.1f;
	def.pressureMaskHigh = 0.5f;
	def.minMaskWindSpeed = 0.5f;
	def.blendCells = 4;
	def.fallbackAttenuation = 0.85f;
	def.fallbackRangeScale = 1.15f;
	def.fallbackOcclusionStrength = 0.7f;
	def.emitterCoupling = 8.0f;
	def.globalWind = b3Vec3_zero;
	def.emitterCapacity = 1024;
	def.emitterBucketCount = 4096;
	def.emitterEntryCapacity = 16384;
	def.emitterCellSize = 8.0f;
	def.maxCellsPerEmitter = 64;
	def.indoorVolumeCapacity = 256;
	def.indoorBucketCount = 1024;
	def.indoorEntryCapacity = 4096;
	def.indoorCellSize = 8.0f;
	def.noiseSeed = 0x5EED1234u;
	def.taskSystem = b3vDefaultTaskSystem();
	def.internalValue = B3V_SECRET_COOKIE;
	return def;
}

static bool IsPositiveFinite( float x )
{
	return isfinite( x ) && x > 0.0f;
}

// Voxels per cell edge, or 0 when the cell size is not an integer multiple of the voxel size.
static int32_t VoxelsPerCell( const b3vTurbulenceDef* def )
{
	float ratio = def->cellSize / b3vGeometry_GetVoxelSize( def->geometry );
	float rounded = floorf( ratio + 0.5f );
	if ( !( rounded >= 1.0f && rounded <= (float)B3V_MAX_VOXELS_PER_CELL ) || !( fabsf( ratio - rounded ) <= 1.0e-4f ) )
	{
		return 0;
	}
	return (int32_t)rounded;
}

static int32_t OcclusionPerCell( const b3vTurbulenceDef* def )
{
	float subH = b3vGeometry_GetOcclusionVoxelSize( def->geometry );
	return b3vMaxInt( 1, (int32_t)lroundf( def->cellSize / subH ) );
}

static bool IsValidCellCount( int32_t count )
{
	return count >= B3V_MIN_CELL_COUNT && count <= B3V_MAX_CELL_COUNT;
}

static bool IsValidDef( const b3vTurbulenceDef* def )
{
	if ( def == NULL || IsPositiveFinite( def->cellSize ) == false )
	{
		return false;
	}

	if ( IsValidCellCount( def->cellCountX ) == false || IsValidCellCount( def->cellCountY ) == false ||
		 IsValidCellCount( def->cellCountZ ) == false )
	{
		return false;
	}

	if ( def->geometry != NULL )
	{
		// Cells and voxels share one lattice only when both modules use the same anchor.
		b3Vec3 offset = b3SubPos( def->anchor, b3vGeometry_GetAnchor( def->geometry ) );
		if ( VoxelsPerCell( def ) == 0 || offset.x != 0.0f || offset.y != 0.0f || offset.z != 0.0f )
		{
			return false;
		}
	}

	if ( def->recenterCells < 1 || def->pressureIterations < 0 || def->blendCells < 0 )
	{
		return false;
	}

	if ( !( def->pressureRelaxation >= 1.0f && def->pressureRelaxation <= 1.9f ) )
	{
		return false;
	}

	if ( IsPositiveFinite( def->maxTimeStep ) == false || IsPositiveFinite( def->solidThreshold ) == false ||
		 IsPositiveFinite( def->minMaskWindSpeed ) == false )
	{
		return false;
	}

	if ( def->emitterCapacity < 0 || def->indoorVolumeCapacity < 0 || IsPositiveFinite( def->emitterCellSize ) == false ||
		 IsPositiveFinite( def->indoorCellSize ) == false )
	{
		return false;
	}

	return b3vSpatialHash_ComputeMemory( def->emitterBucketCount, def->emitterEntryCapacity, def->emitterCapacity,
										 def->maxCellsPerEmitter ) >= 0 &&
		   b3vSpatialHash_ComputeMemory( def->indoorBucketCount, def->indoorEntryCapacity, def->indoorVolumeCapacity,
										 B3V_INDOOR_MAX_CELLS ) >= 0;
}

static int64_t ArrayBytes( int64_t count, size_t elementSize )
{
	return b3vAlignedSize( count * (int64_t)elementSize );
}

static bool HasCoarseLevel( const b3vTurbulenceDef* def )
{
	return def->enableSimulation && def->cellCountX >= 8 && def->cellCountY >= 8 && def->cellCountZ >= 8 &&
		   ( def->cellCountX & 1 ) == 0 && ( def->cellCountY & 1 ) == 0 && ( def->cellCountZ & 1 ) == 0;
}

int64_t b3vComputeTurbulenceMemory( const b3vTurbulenceDef* def )
{
	if ( IsValidDef( def ) == false )
	{
		return -1;
	}

	int64_t total = ArrayBytes( 1, sizeof( b3vTurbulence ) );
	total += b3vEmitterRegistry_ComputeMemory( def );
	total += ArrayBytes( def->indoorVolumeCapacity, sizeof( b3vIndoorVolume ) );
	total += ArrayBytes( def->indoorVolumeCapacity, sizeof( b3AABB ) );
	total += b3vSpatialHash_ComputeMemory( def->indoorBucketCount, def->indoorEntryCapacity, def->indoorVolumeCapacity,
										   B3V_INDOOR_MAX_CELLS );

	if ( def->enableSimulation )
	{
		int64_t nx = def->cellCountX;
		int64_t ny = def->cellCountY;
		int64_t nz = def->cellCountZ;
		int64_t cellCount = nx * ny * nz;

		// Each face array and its scratch.
		total += 2 * ArrayBytes( ( nx + 1 ) * ny * nz, sizeof( float ) );
		total += 2 * ArrayBytes( nx * ( ny + 1 ) * nz, sizeof( float ) );
		total += 2 * ArrayBytes( nx * ny * ( nz + 1 ), sizeof( float ) );

		// velocity, vorticity, solidVelocity
		total += 3 * ArrayBytes( cellCount, sizeof( b3Vec3 ) );
		// pressure, divergence, vorticityMagnitude, injectionWeight, staticBaseWeight
		total += 5 * ArrayBytes( cellCount, sizeof( float ) );
		// cellFlags, occlusion, staticFlags
		total += 3 * ArrayBytes( cellCount, sizeof( uint8_t ) );

		if ( HasCoarseLevel( def ) )
		{
			int64_t coarseCount = ( nx >> 1 ) * ( ny >> 1 ) * ( nz >> 1 );
			total += 2 * ArrayBytes( coarseCount, sizeof( float ) );
			total += ArrayBytes( coarseCount, sizeof( uint8_t ) );
		}
	}

	return total;
}

static bool AllocateGrid( b3vTurbulence* t )
{
	size_t cellCount = (size_t)t->cellCount;
	bool complete = true;

	for ( int32_t a = 0; a < 3; ++a )
	{
		size_t faceCount = (size_t)t->faceCounts[a];
		t->faces[a] = (float*)b3vAllocZeroed( faceCount * sizeof( float ) );
		t->scratch[a] = (float*)b3vAllocZeroed( faceCount * sizeof( float ) );
		complete = complete && t->faces[a] != NULL && t->scratch[a] != NULL;
	}

	t->velocity = (b3Vec3*)b3vAllocZeroed( cellCount * sizeof( b3Vec3 ) );
	t->pressure = (float*)b3vAllocZeroed( cellCount * sizeof( float ) );
	t->divergence = (float*)b3vAllocZeroed( cellCount * sizeof( float ) );
	t->vorticity = (b3Vec3*)b3vAllocZeroed( cellCount * sizeof( b3Vec3 ) );
	t->vorticityMagnitude = (float*)b3vAllocZeroed( cellCount * sizeof( float ) );
	t->injectionWeight = (float*)b3vAllocZeroed( cellCount * sizeof( float ) );
	t->solidVelocity = (b3Vec3*)b3vAllocZeroed( cellCount * sizeof( b3Vec3 ) );
	t->cellFlags = (uint8_t*)b3vAllocZeroed( cellCount * sizeof( uint8_t ) );
	t->occlusion = (uint8_t*)b3vAllocZeroed( cellCount * sizeof( uint8_t ) );
	t->staticFlags = (uint8_t*)b3vAllocZeroed( cellCount * sizeof( uint8_t ) );
	t->staticBaseWeight = (float*)b3vAllocZeroed( cellCount * sizeof( float ) );

	bool coarseOk = true;
	if ( HasCoarseLevel( &t->def ) )
	{
		t->coarseCells[0] = t->cells[0] >> 1;
		t->coarseCells[1] = t->cells[1] >> 1;
		t->coarseCells[2] = t->cells[2] >> 1;
		t->coarseCellCount = t->coarseCells[0] * t->coarseCells[1] * t->coarseCells[2];
		size_t cc = (size_t)t->coarseCellCount;
		t->coarseFlags = (uint8_t*)b3vAllocZeroed( cc * sizeof( uint8_t ) );
		t->coarseRhs = (float*)b3vAllocZeroed( cc * sizeof( float ) );
		t->coarsePressure = (float*)b3vAllocZeroed( cc * sizeof( float ) );
		coarseOk = t->coarseFlags != NULL && t->coarseRhs != NULL && t->coarsePressure != NULL;
	}

	return complete && coarseOk && t->velocity != NULL && t->pressure != NULL && t->divergence != NULL &&
		   t->vorticity != NULL && t->vorticityMagnitude != NULL && t->injectionWeight != NULL &&
		   t->solidVelocity != NULL && t->cellFlags != NULL && t->occlusion != NULL && t->staticFlags != NULL &&
		   t->staticBaseWeight != NULL;
}

b3vTurbulence* b3vTurbulence_Create( const b3vTurbulenceDef* def )
{
	B3V_ASSERT( def != NULL && def->internalValue == B3V_SECRET_COOKIE );
	bool valid = IsValidDef( def );
	B3V_ASSERT( valid );
	if ( valid == false )
	{
		return NULL;
	}

	b3vTurbulence* t = (b3vTurbulence*)b3vAllocZeroed( sizeof( b3vTurbulence ) );
	if ( t == NULL )
	{
		return NULL;
	}

	t->def = *def;
	(void)b3vSimdHasAvx2();
	t->byteCount = b3vComputeTurbulenceMemory( def );
	t->occlusionPerCell = def->geometry != NULL ? OcclusionPerCell( def ) : 0;
	t->cells[0] = def->cellCountX;
	t->cells[1] = def->cellCountY;
	t->cells[2] = def->cellCountZ;
	t->cellCount = def->cellCountX * def->cellCountY * def->cellCountZ;
	for ( int32_t a = 0; a < 3; ++a )
	{
		for ( int32_t b = 0; b < 3; ++b )
		{
			t->faceDims[a][b] = t->cells[b] + ( a == b ? 1 : 0 );
		}
		t->faceCounts[a] = t->faceDims[a][0] * t->faceDims[a][1] * t->faceDims[a][2];
	}
	t->allocated = def->enableSimulation;
	t->enabled = def->enableSimulation;

	int32_t indoorCapacity = def->indoorVolumeCapacity;
	t->indoorVolumes = (b3vIndoorVolume*)b3vAllocZeroed( (size_t)indoorCapacity * sizeof( b3vIndoorVolume ) );
	t->indoorBounds = (b3AABB*)b3vAllocZeroed( (size_t)indoorCapacity * sizeof( b3AABB ) );
	bool complete = indoorCapacity == 0 || ( t->indoorVolumes != NULL && t->indoorBounds != NULL );

	complete = complete && b3vSpatialHash_Create( &t->indoorHash, def->indoorCellSize, def->indoorBucketCount,
												  def->indoorEntryCapacity, indoorCapacity, B3V_INDOOR_MAX_CELLS );

	if ( complete )
	{
		t->registry = b3vEmitterRegistry_Create( def );
		complete = t->registry != NULL;
	}

	if ( complete && t->allocated )
	{
		complete = AllocateGrid( t );
	}

	if ( complete == false )
	{
		b3vTurbulence_Destroy( t );
		return NULL;
	}

	return t;
}

void b3vTurbulence_Destroy( b3vTurbulence* turbulence )
{
	if ( turbulence == NULL )
	{
		return;
	}

	b3vTurbulence* t = turbulence;
	size_t cellCount = (size_t)t->cellCount;

	for ( int32_t a = 0; a < 3; ++a )
	{
		size_t faceCount = (size_t)t->faceCounts[a];
		b3vFree( t->faces[a], faceCount * sizeof( float ) );
		b3vFree( t->scratch[a], faceCount * sizeof( float ) );
	}

	b3vFree( t->velocity, cellCount * sizeof( b3Vec3 ) );
	b3vFree( t->pressure, cellCount * sizeof( float ) );
	b3vFree( t->divergence, cellCount * sizeof( float ) );
	b3vFree( t->vorticity, cellCount * sizeof( b3Vec3 ) );
	b3vFree( t->vorticityMagnitude, cellCount * sizeof( float ) );
	b3vFree( t->injectionWeight, cellCount * sizeof( float ) );
	b3vFree( t->solidVelocity, cellCount * sizeof( b3Vec3 ) );
	b3vFree( t->cellFlags, cellCount * sizeof( uint8_t ) );
	b3vFree( t->occlusion, cellCount * sizeof( uint8_t ) );
	b3vFree( t->staticFlags, cellCount * sizeof( uint8_t ) );
	b3vFree( t->staticBaseWeight, cellCount * sizeof( float ) );
	size_t coarseCount = (size_t)t->coarseCellCount;
	b3vFree( t->coarseFlags, coarseCount * sizeof( uint8_t ) );
	b3vFree( t->coarseRhs, coarseCount * sizeof( float ) );
	b3vFree( t->coarsePressure, coarseCount * sizeof( float ) );

	b3vEmitterRegistry_Destroy( t->registry );
	b3vSpatialHash_Destroy( &t->indoorHash );
	b3vFree( t->indoorVolumes, (size_t)t->def.indoorVolumeCapacity * sizeof( b3vIndoorVolume ) );
	b3vFree( t->indoorBounds, (size_t)t->def.indoorVolumeCapacity * sizeof( b3AABB ) );
	b3vFree( t, sizeof( b3vTurbulence ) );
}

// Grid indexing

static int32_t CellIndex( const b3vTurbulence* t, int32_t x, int32_t y, int32_t z )
{
	return x + t->cells[0] * ( y + t->cells[1] * z );
}

static void CellCoords( const b3vTurbulence* t, int32_t cell, int32_t index[3] )
{
	index[0] = cell % t->cells[0];
	index[1] = ( cell / t->cells[0] ) % t->cells[1];
	index[2] = cell / ( t->cells[0] * t->cells[1] );
}

static int32_t FaceIndex( const b3vTurbulence* t, int32_t axis, const int32_t index[3] )
{
	return index[0] + t->faceDims[axis][0] * ( index[1] + t->faceDims[axis][1] * index[2] );
}

static void FaceCoords( const b3vTurbulence* t, int32_t axis, int32_t face, int32_t index[3] )
{
	int32_t dimX = t->faceDims[axis][0];
	int32_t dimY = t->faceDims[axis][1];
	index[0] = face % dimX;
	index[1] = ( face / dimX ) % dimY;
	index[2] = face / ( dimX * dimY );
}

static void CellStrides( const b3vTurbulence* t, int32_t stride[3] )
{
	stride[0] = 1;
	stride[1] = t->cells[0];
	stride[2] = t->cells[0] * t->cells[1];
}

// Cells on both sides of a face. -1 marks a side outside the grid.
static void FaceCells( const b3vTurbulence* t, int32_t axis, const int32_t index[3], int32_t* lo, int32_t* hi )
{
	int32_t stride[3];
	CellStrides( t, stride );
	int32_t cell = CellIndex( t, index[0], index[1], index[2] );
	*lo = index[axis] > 0 ? cell - stride[axis] : -1;
	*hi = index[axis] < t->cells[axis] ? cell : -1;
}

static bool IsSolidCell( const b3vTurbulence* t, int32_t cell )
{
	return cell >= 0 && ( t->cellFlags[cell] & B3V_CELL_SOLID ) != 0u;
}

static float Component( b3Vec3 v, int32_t axis )
{
	return axis == 0 ? v.x : ( axis == 1 ? v.y : v.z );
}

static float SolidFaceVelocity( const b3vTurbulence* t, int32_t axis, int32_t lo, int32_t hi )
{
	bool loSolid = IsSolidCell( t, lo );
	bool hiSolid = IsSolidCell( t, hi );
	if ( loSolid && hiSolid )
	{
		return 0.5f * ( Component( t->solidVelocity[lo], axis ) + Component( t->solidVelocity[hi], axis ) );
	}
	return Component( t->solidVelocity[loSolid ? lo : hi], axis );
}

// Grid coordinates count cells from the origin. This converts them to anchor space.
static b3Vec3 GridToLocal( const b3vTurbulence* t, b3Vec3 g )
{
	float h = t->def.cellSize;
	b3Vec3 p = { ( (float)t->origin[0] + g.x ) * h, ( (float)t->origin[1] + g.y ) * h, ( (float)t->origin[2] + g.z ) * h };
	return p;
}

static b3Vec3 LocalToGrid( const b3vTurbulence* t, b3Vec3 p )
{
	float h = t->def.cellSize;
	b3Vec3 g = { p.x / h - (float)t->origin[0], p.y / h - (float)t->origin[1], p.z / h - (float)t->origin[2] };
	return g;
}

static b3Vec3 FaceGridPosition( int32_t axis, const int32_t index[3] )
{
	b3Vec3 g = { (float)index[0] + ( axis == 0 ? 0.0f : 0.5f ), (float)index[1] + ( axis == 1 ? 0.0f : 0.5f ),
				 (float)index[2] + ( axis == 2 ? 0.0f : 0.5f ) };
	return g;
}

static b3Vec3 CellCenter( const b3vTurbulence* t, const int32_t index[3] )
{
	b3Vec3 g = { (float)index[0] + 0.5f, (float)index[1] + 0.5f, (float)index[2] + 0.5f };
	return GridToLocal( t, g );
}

// Indoor volumes

typedef struct IndoorQuery
{
	const b3vTurbulence* turbulence;
	b3Vec3 position;
	float weight;
} IndoorQuery;

static bool VisitIndoorVolume( int32_t item, void* context )
{
	IndoorQuery* query = (IndoorQuery*)context;
	if ( item >= query->turbulence->indoorCount )
	{
		return true;
	}

	const b3vIndoorVolume* volume = query->turbulence->indoorVolumes + item;
	b3Vec3 q = b3InvRotateVector( volume->rotation, b3Sub( query->position, volume->center ) );
	b3Vec3 a = b3Sub( b3Abs( q ), volume->halfExtents );
	float outside = b3Length( b3Max( a, b3Vec3_zero ) );
	float distance = outside > 0.0f ? outside : b3vMaxFloat( a.x, b3vMaxFloat( a.y, a.z ) );
	float weight = 1.0f - b3vSmoothstep( 0.0f, volume->blendDistance, distance );
	query->weight = b3vMaxFloat( query->weight, weight );
	return true;
}

static float IndoorWeight( const b3vTurbulence* t, b3Vec3 p )
{
	if ( t->indoorCount == 0 )
	{
		return 0.0f;
	}

	IndoorQuery query = { t, p, 0.0f };
	b3vSpatialHash_QueryPoint( &t->indoorHash, p, VisitIndoorVolume, &query );
	return query.weight;
}

float b3vTurbulence_GetIndoorWeight( const b3vTurbulence* turbulence, b3Vec3 localPosition )
{
	return IndoorWeight( turbulence, localPosition );
}

void b3vTurbulence_SetIndoorVolumes( b3vTurbulence* turbulence, const b3vIndoorVolumeDef* volumes, int32_t count )
{
	b3vTurbulence* t = turbulence;
	count = volumes != NULL ? b3vClampInt( count, 0, t->def.indoorVolumeCapacity ) : 0;

	for ( int32_t i = 0; i < count; ++i )
	{
		b3vIndoorVolume* volume = t->indoorVolumes + i;
		volume->center = b3vToLocal( t->def.anchor, volumes[i].center );
		volume->blendDistance = b3vMaxFloat( volumes[i].blendDistance, 0.0f );
		volume->rotation = b3NormalizeQuat( volumes[i].rotation );
		volume->halfExtents = volumes[i].halfExtents;
		volume->flags = 0u;

		b3Vec3 half = b3Abs( volume->halfExtents );
		b3Vec3 extents = b3MulSV( half.x, b3Abs( b3RotateVector( volume->rotation, b3Vec3_axisX ) ) );
		extents = b3MulAdd( extents, half.y, b3Abs( b3RotateVector( volume->rotation, b3Vec3_axisY ) ) );
		extents = b3MulAdd( extents, half.z, b3Abs( b3RotateVector( volume->rotation, b3Vec3_axisZ ) ) );

		// The blend band belongs to the bounds. The margin absorbs rounding.
		float margin = volume->blendDistance + 1.0e-3f;
		extents.x += margin;
		extents.y += margin;
		extents.z += margin;

		t->indoorBounds[i].lowerBound = b3Sub( volume->center, extents );
		t->indoorBounds[i].upperBound = b3Add( volume->center, extents );
	}

	t->indoorCount = count;
	t->indoorRevision += 1;
	b3vSpatialHash_BuildBoxes( &t->indoorHash, t->indoorBounds, NULL, count );
}

// Analytic wind

static float ComplexityMask( const b3vTurbulence* t, b3Vec3 p )
{
	if ( t->def.geometry == NULL )
	{
		return 1.0f;
	}

	float complexity = b3vGeometry_GetTerrainComplexity( t->def.geometry, p );
	return 1.0f - b3vSmoothstep( t->def.complexityLow, t->def.complexityHigh, complexity );
}

static bool IsOccludedPosition( const b3vTurbulence* t, b3Vec3 p )
{
	return t->def.geometry != NULL && b3vGeometry_IsOccludedAt( t->def.geometry, p );
}

// Trilinear sample of a gridded atmosphere, clamped at its edges.
static b3Vec3 SampleAtmosphereGrid( const b3vAtmosphereGrid* g, b3Vec3 p )
{
	float inv = 1.0f / g->cellSize;
	float q[3] = { ( p.x - g->origin.x ) * inv, ( p.y - g->origin.y ) * inv, ( p.z - g->origin.z ) * inv };
	int32_t counts[3] = { g->countX, g->countY, g->countZ };
	int32_t i0[3], i1[3];
	float s[3];
	for ( int32_t a = 0; a < 3; ++a )
	{
		float c = q[a];
		float hi = (float)( counts[a] - 1 );
		c = c > 0.0f ? ( c < hi ? c : hi ) : 0.0f;
		int32_t i = (int32_t)c;
		i0[a] = i;
		i1[a] = i + 1 < counts[a] ? i + 1 : i;
		s[a] = c - (float)i;
	}
	b3Vec3 result = b3Vec3_zero;
	for ( int32_t k = 0; k < 8; ++k )
	{
		int32_t x = ( k & 1 ) ? i1[0] : i0[0];
		int32_t y = ( k & 2 ) ? i1[1] : i0[1];
		int32_t z = ( k & 4 ) ? i1[2] : i0[2];
		float w = ( ( k & 1 ) ? s[0] : 1.0f - s[0] ) * ( ( k & 2 ) ? s[1] : 1.0f - s[1] ) *
				  ( ( k & 4 ) ? s[2] : 1.0f - s[2] );
		if ( w > 0.0f )
		{
			result = b3MulAdd( result, w, g->velocity[x + counts[0] * ( y + counts[1] * z )] );
		}
	}
	return result;
}

// Atmospheric wind: the global wind plus the gridded atmosphere.
static b3Vec3 Atmosphere( const b3vTurbulence* t, b3Vec3 p )
{
	if ( t->hasAtmosphere == false )
	{
		return t->def.globalWind;
	}
	return b3Add( t->def.globalWind, SampleAtmosphereGrid( &t->atmosphere, p ) );
}

// Fallback wind of Section 10.8: attenuated atmosphere under the occlusion masks, plus emitters.
static b3Vec3 FallbackWind( const b3vTurbulence* t, b3Vec3 p )
{
	bool occluded = IsOccludedPosition( t, p );

	b3Vec3 atmosphere = b3MulSV( t->def.fallbackAttenuation * ( 1.0f - IndoorWeight( t, p ) ), Atmosphere( t, p ) );
	if ( occluded )
	{
		atmosphere = b3Vec3_zero;
	}
	else if ( t->def.geometry != NULL )
	{
		atmosphere = b3MulSV( b3vLerpFloat( 1.0f, ComplexityMask( t, p ), t->def.fallbackOcclusionStrength ), atmosphere );
	}

	float calm = 1.0f;
	b3Vec3 emitters =
		b3vEmitterRegistry_Evaluate( t->registry, p, t->time, t->def.fallbackRangeScale, 0u, NULL, occluded, &calm );
	return b3MulAdd( emitters, calm, atmosphere );
}

// Inflow of the grid domain boundary (Section 10.11): unattenuated atmosphere under the indoor weight and the
// calm zones. The emitters that the grid already carries are left out.
static b3Vec3 BoundaryWind( const b3vTurbulence* t, b3Vec3 p, const b3AABB* gridBounds )
{
	b3Vec3 atmosphere = b3MulSV( 1.0f - IndoorWeight( t, p ), Atmosphere( t, p ) );

	float calm = 1.0f;
	b3Vec3 emitters = b3vEmitterRegistry_Evaluate( t->registry, p, t->time, t->def.fallbackRangeScale, 0u, gridBounds,
												   IsOccludedPosition( t, p ), &calm );
	return b3MulAdd( emitters, calm, atmosphere );
}

// Recentering

static void RunCellPass( b3vTurbulence* t, b3vTaskFcn* task, PassContext* context )
{
	b3vRunParallelFor( &t->def.taskSystem, task, t->cellCount, B3V_CELL_MIN_RANGE, context );
}

static void RunCellRowPass( b3vTurbulence* t, b3vTaskFcn* task, PassContext* context )
{
	int32_t rows = t->cells[1] * t->cells[2];
	int32_t minRange = b3vMaxInt( 8, b3vMinInt( 64, rows / 16 ) );
	b3vRunParallelFor( &t->def.taskSystem, task, rows, minRange, context );
}

static void RunFacePass( b3vTurbulence* t, b3vTaskFcn* task, PassContext* context )
{
	for ( int32_t a = 0; a < 3; ++a )
	{
		context->axis = a;
		b3vRunParallelFor( &t->def.taskSystem, task, t->faceCounts[a], B3V_FACE_MIN_RANGE, context );
	}
}

static void RunFaceRowPass( b3vTurbulence* t, b3vTaskFcn* task, PassContext* context )
{
	for ( int32_t a = 0; a < 3; ++a )
	{
		context->axis = a;
		int32_t rows = t->faceDims[a][1] * t->faceDims[a][2];
		int32_t minRange = b3vMaxInt( 8, b3vMinInt( 64, rows / 16 ) );
		b3vRunParallelFor( &t->def.taskSystem, task, rows, minRange, context );
	}
}

static void SwapFaces( b3vTurbulence* t )
{
	for ( int32_t a = 0; a < 3; ++a )
	{
		float* temp = t->faces[a];
		t->faces[a] = t->scratch[a];
		t->scratch[a] = temp;
	}
}

static b3Vec3 FaceAverage( const b3vTurbulence* t, const int32_t index[3] )
{
	float average[3];
	for ( int32_t a = 0; a < 3; ++a )
	{
		int32_t upper[3] = { index[0], index[1], index[2] };
		upper[a] += 1;
		average[a] = 0.5f * ( t->faces[a][FaceIndex( t, a, index )] + t->faces[a][FaceIndex( t, a, upper )] );
	}
	b3Vec3 v = { average[0], average[1], average[2] };
	return v;
}

static void AverageVelocityTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	b3vTurbulence* t = ( (PassContext*)taskContext )->turbulence;
	for ( int32_t c = startIndex; c < endIndex; ++c )
	{
		int32_t index[3];
		CellCoords( t, c, index );
		t->velocity[c] = FaceAverage( t, index );
	}
}

static void InitializeFaceTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	PassContext* context = (PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t axis = context->axis;

	for ( int32_t f = startIndex; f < endIndex; ++f )
	{
		int32_t index[3];
		FaceCoords( t, axis, f, index );
		b3Vec3 p = GridToLocal( t, FaceGridPosition( axis, index ) );
		t->faces[axis][f] = Component( FallbackWind( t, p ), axis );
	}
}

// The origin already holds the new value. Previous data sits at the new index plus the shift.
static void ShiftFaceTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	PassContext* context = (PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t axis = context->axis;

	for ( int32_t f = startIndex; f < endIndex; ++f )
	{
		int32_t index[3];
		FaceCoords( t, axis, f, index );

		int32_t previous[3];
		bool inside = true;
		for ( int32_t i = 0; i < 3; ++i )
		{
			previous[i] = index[i] + context->shift[i];
			inside = inside && previous[i] >= 0 && previous[i] < t->faceDims[axis][i];
		}

		if ( inside )
		{
			t->scratch[axis][f] = t->faces[axis][FaceIndex( t, axis, previous )];
		}
		else
		{
			b3Vec3 p = GridToLocal( t, FaceGridPosition( axis, index ) );
			t->scratch[axis][f] = Component( FallbackWind( t, p ), axis );
		}
	}
}

static void ShiftPressureTask( int32_t startIndex, int32_t endIndex, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	PassContext* context = (PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;

	for ( int32_t c = startIndex; c < endIndex; ++c )
	{
		int32_t index[3];
		CellCoords( t, c, index );

		int32_t previous[3];
		bool inside = true;
		for ( int32_t i = 0; i < 3; ++i )
		{
			previous[i] = index[i] + context->shift[i];
			inside = inside && previous[i] >= 0 && previous[i] < t->cells[i];
		}

		t->divergence[c] = inside ? t->pressure[CellIndex( t, previous[0], previous[1], previous[2] )] : 0.0f;
	}
}

static void Recenter( b3vTurbulence* t, b3Pos focus )
{
	b3Vec3 local = b3vToLocal( t->def.anchor, focus );
	int32_t focusCell[3];
	int32_t desired[3];
	for ( int32_t i = 0; i < 3; ++i )
	{
		float cell = floorf( Component( local, i ) / t->def.cellSize );
		if ( !( cell >= -B3V_MAX_FOCUS_CELL && cell <= B3V_MAX_FOCUS_CELL ) )
		{
			cell = cell > 0.0f ? B3V_MAX_FOCUS_CELL : ( cell < 0.0f ? -B3V_MAX_FOCUS_CELL : 0.0f );
		}
		focusCell[i] = (int32_t)cell;
		desired[i] = focusCell[i] - t->cells[i] / 2;
	}

	PassContext context = { 0 };
	context.turbulence = t;

	if ( t->hasOrigin == false )
	{
		memcpy( t->origin, desired, sizeof( desired ) );
		memset( t->cellFlags, 0, (size_t)t->cellCount * sizeof( uint8_t ) );
		memset( t->solidVelocity, 0, (size_t)t->cellCount * sizeof( b3Vec3 ) );
		memset( t->pressure, 0, (size_t)t->cellCount * sizeof( float ) );
		RunFacePass( t, InitializeFaceTask, &context );
		RunCellPass( t, AverageVelocityTask, &context );
		t->hasOrigin = true;
		t->hasStaticMask = false;
		return;
	}

	bool drifted = false;
	for ( int32_t i = 0; i < 3; ++i )
	{
		int32_t drift = focusCell[i] - ( t->origin[i] + t->cells[i] / 2 );
		drifted = drifted || drift >= t->def.recenterCells || drift <= -t->def.recenterCells;
	}

	if ( drifted == false )
	{
		return;
	}

	for ( int32_t i = 0; i < 3; ++i )
	{
		context.shift[i] = desired[i] - t->origin[i];
		t->origin[i] = desired[i];
	}

	RunFacePass( t, ShiftFaceTask, &context );
	SwapFaces( t );

	RunCellPass( t, ShiftPressureTask, &context );
	float* temp = t->pressure;
	t->pressure = t->divergence;
	t->divergence = temp;

	RunCellPass( t, AverageVelocityTask, &context );
	t->hasStaticMask = false;
}

// Masks, solids and injection

static void StaticMaskTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const PassContext* context = (const PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	const b3vGeometry* geometry = t->def.geometry;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t k = t->occlusionPerCell;
	float h = t->def.cellSize;
	float invSubVol = k > 0 ? 1.0f / (float)( k * k * k ) : 0.0f;
	float threshold = t->def.solidThreshold;
	float invVoxelSize = geometry != NULL ? 1.0f / b3vGeometry_GetVoxelSize( geometry ) : 0.0f;
	int32_t ox = t->origin[0];
	int32_t oy = t->origin[1];
	int32_t oz = t->origin[2];
	bool hasIndoor = context->hasIndoor;
	b3Vec3 indMin = context->indoorMin;
	b3Vec3 indMax = context->indoorMax;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % ny;
		int32_t z = r / ny;
		int32_t c = r * nx;
		uint8_t yzBoundary = ( y == 0 || y == ny - 1 || z == 0 || z == nz - 1 ) ? B3V_CELL_BOUNDARY : 0u;
		float py = ( (float)( oy + y ) + 0.5f ) * h;
		float pz = ( (float)( oz + z ) + 0.5f ) * h;
		int32_t ky = ( oy + y ) * k;
		int32_t kz = ( oz + z ) * k;
		bool rowInIndoor = hasIndoor && py >= indMin.y && py <= indMax.y && pz >= indMin.z && pz <= indMax.z;
		int32_t lastBx = INT32_MIN;
		float lastTerrainMask = 1.0f;

		for ( int32_t x = 0; x < nx; ++x, ++c )
		{
			b3Vec3 center = { ( (float)( ox + x ) + 0.5f ) * h, py, pz };
			float occupied = 0.0f;
			bool solid = false;
			uint8_t flags = yzBoundary;
			if ( x == 0 || x == nx - 1 )
			{
				flags |= B3V_CELL_BOUNDARY;
			}
			if ( geometry != NULL )
			{
				int32_t count = b3vGeometry_TestCellOcclusion( geometry, ( ox + x ) * k, ky, kz, k, threshold, &solid );
				occupied = (float)count * invSubVol;
			}
			float indoor = ( rowInIndoor && center.x >= indMin.x && center.x <= indMax.x ) ? IndoorWeight( t, center ) : 0.0f;
			if ( solid )
			{
				flags |= B3V_CELL_SOLID;
			}
			if ( indoor >= 0.5f )
			{
				flags |= B3V_CELL_INDOOR;
			}
			t->occlusion[c] = (uint8_t)( b3vSaturate( occupied ) * 255.0f + 0.5f );
			t->staticFlags[c] = flags;
			if ( solid )
			{
				t->staticBaseWeight[c] = 0.0f;
			}
			else if ( geometry != NULL )
			{
				float gx = center.x * invVoxelSize;
				float terrainMask;
				if ( fabsf( gx ) < 1.0e8f )
				{
					int32_t bx = b3vFloorDiv( (int32_t)floorf( gx ), 7 );
					if ( bx != lastBx )
					{
						lastBx = bx;
						lastTerrainMask = ComplexityMask( t, center );
					}
					terrainMask = lastTerrainMask;
				}
				else
				{
					terrainMask = ComplexityMask( t, center );
				}
				t->staticBaseWeight[c] = terrainMask * ( 1.0f - indoor );
			}
			else
			{
				t->staticBaseWeight[c] = 1.0f - indoor;
			}
		}
	}
}

static void MaskTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const PassContext* context = (const PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	const b3vGeometry* geometry = t->def.geometry;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	float h = t->def.cellSize;
	float invScale = context->invMaskWindSpeed;
	float lowMask = t->def.pressureMaskLow;
	float highMask = t->def.pressureMaskHigh;
	int32_t ox = t->origin[0];
	int32_t oy = t->origin[1];
	int32_t oz = t->origin[2];

	bool hasWindColliders = context->hasWindColliders && geometry != NULL;
	bool clearSolidVelocity = context->clearSolidVelocity;
	b3Vec3 colMin = context->windColliderMin;
	b3Vec3 colMax = context->windColliderMax;
	int32_t colliderCount = context->colliderCount;
	const b3vDynamicCollider* colliders = context->colliders;
	int32_t colX0 = 0;
	int32_t colX1 = -1;
	if ( hasWindColliders )
	{
		colX0 = b3vMaxInt( 0, (int32_t)floorf( colMin.x * context->invCellSize - 0.5f ) - ox - 1 );
		colX1 = b3vMinInt( nx - 1, (int32_t)ceilf( colMax.x * context->invCellSize - 0.5f ) - ox + 1 );
	}

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t c = r * nx;
		b3vSimdMaskWeightRow( t->cellFlags + c, t->injectionWeight + c, t->staticFlags + c, t->staticBaseWeight + c,
							  t->pressure + c, nx, invScale, lowMask, highMask, B3V_CELL_SOLID );
		if ( clearSolidVelocity )
		{
			memset( t->solidVelocity + c, 0, (size_t)nx * sizeof( b3Vec3 ) );
		}
		if ( hasWindColliders && colX0 <= colX1 )
		{
			int32_t y = r % ny;
			int32_t z = r / ny;
			float py = ( (float)( oy + y ) + 0.5f ) * h;
			float pz = ( (float)( oz + z ) + 0.5f ) * h;
			if ( py >= colMin.y && py <= colMax.y && pz >= colMin.z && pz <= colMax.z )
			{
				for ( int32_t x = colX0; x <= colX1; ++x )
				{
					b3Vec3 center = { ( (float)( ox + x ) + 0.5f ) * h, py, pz };
					if ( center.x < colMin.x || center.x > colMax.x )
					{
						continue;
					}
					int32_t candidates[B3V_CELL_COLLIDER_CANDIDATES];
					int32_t total =
						b3vGeometry_QueryCollidersAtPoint( geometry, center, candidates, B3V_CELL_COLLIDER_CANDIDATES );
					bool overflow = total > B3V_CELL_COLLIDER_CANDIDATES;
					int32_t scanCount = overflow ? colliderCount : total;
					for ( int32_t i = 0; i < scanCount; ++i )
					{
						const b3vDynamicCollider* collider = colliders + ( overflow ? i : candidates[i] );
						if ( ( collider->flags & B3V_COLLIDER_OCCLUDES_WIND ) == 0u )
						{
							continue;
						}
						b3Vec3 normal;
						if ( b3vColliderSignedDistance( collider, center, &normal ) <= 0.0f )
						{
							int32_t idx = c + x;
							t->cellFlags[idx] |= B3V_CELL_SOLID | B3V_CELL_COLLIDER;
							t->solidVelocity[idx] = b3vColliderPointVelocity( collider, center );
							t->injectionWeight[idx] = 0.0f;
							break;
						}
					}
				}
			}
		}
	}
}

// Relaxation toward a gridded atmosphere: the same rule as GlobalWindTask with a target sampled at each face.
static void AtmosphereGridRows( b3vTurbulence* t, int32_t axis, float rateDt, int32_t startRow, int32_t endRow )
{
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t dimX = t->faceDims[axis][0];
	int32_t dimY = t->faceDims[axis][1];
	float* faces = t->faces[axis];
	const uint8_t* flags = t->cellFlags;
	const float* weights = t->injectionWeight;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % dimY;
		int32_t z = r / dimY;
		for ( int32_t x = 0; x < dimX; ++x )
		{
			int32_t index[3] = { x, y, z };
			int32_t a = index[axis];
			int32_t hiIndex[3] = { x, y, z };
			int32_t loIndex[3] = { x, y, z };
			loIndex[axis] = a - 1;
			int32_t lo = a > 0 ? loIndex[0] + nx * ( loIndex[1] + ny * loIndex[2] ) : -1;
			int32_t hi = a < t->cells[axis] ? hiIndex[0] + nx * ( hiIndex[1] + ny * hiIndex[2] ) : -1;
			if ( ( lo >= 0 && ( flags[lo] & B3V_CELL_SOLID ) != 0u ) ||
				 ( hi >= 0 && ( flags[hi] & B3V_CELL_SOLID ) != 0u ) )
			{
				continue;
			}
			float weight =
				lo >= 0 && hi >= 0 ? 0.5f * ( weights[lo] + weights[hi] ) : ( lo < 0 ? weights[hi] : weights[lo] );
			float alpha = b3vSaturate( rateDt * weight );
			b3Vec3 p = GridToLocal( t, FaceGridPosition( axis, index ) );
			float target = Component( Atmosphere( t, p ), axis );
			int32_t f = r * dimX + x;
			faces[f] += alpha * ( target - faces[f] );
		}
	}
}

static void GlobalWindTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	PassContext* context = (PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t axis = context->axis;
	if ( t->hasAtmosphere )
	{
		AtmosphereGridRows( t, axis, t->def.injectionRate * context->timeStep, startRow, endRow );
		return;
	}
	float target = Component( t->def.globalWind, axis );
	float rateDt = t->def.injectionRate * context->timeStep;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t sz = nx * ny;
	int32_t dimX = t->faceDims[axis][0];
	int32_t dimY = t->faceDims[axis][1];
	int32_t stride = axis == 0 ? 1 : ( axis == 1 ? nx : sz );
	float* faces = t->faces[axis];
	const uint8_t* flags = t->cellFlags;
	const float* weights = t->injectionWeight;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % dimY;
		int32_t z = r / dimY;
		int32_t f = r * dimX;
		int32_t c = nx * ( y + ny * z );
		int32_t axisCoord = axis == 0 ? 0 : ( axis == 1 ? y : z );

		if ( axis > 0 && axisCoord > 0 && axisCoord < t->cells[axis] )
		{
			b3vSimdGlobalWindInteriorRow( faces + f, weights + c - stride, weights + c, flags + c - stride, flags + c,
										  dimX, target, rateDt, B3V_CELL_SOLID );
		}
		else if ( axis == 0 )
		{
			if ( ( flags[c] & B3V_CELL_SOLID ) == 0u )
			{
				float alpha = b3vSaturate( rateDt * weights[c] );
				faces[f] += alpha * ( target - faces[f] );
			}
			if ( dimX > 2 )
			{
				b3vSimdGlobalWindInteriorRow( faces + f + 1, weights + c, weights + c + 1, flags + c, flags + c + 1,
											  dimX - 2, target, rateDt, B3V_CELL_SOLID );
			}
			int32_t xLast = dimX - 1;
			int32_t cLast = c + xLast - 1;
			if ( ( flags[cLast] & B3V_CELL_SOLID ) == 0u )
			{
				float alpha = b3vSaturate( rateDt * weights[cLast] );
				faces[f + xLast] += alpha * ( target - faces[f + xLast] );
			}
		}
		else
		{
			for ( int32_t x = 0; x < dimX; ++x, ++f, ++c )
			{
				int32_t lo = axisCoord > 0 ? c - stride : -1;
				int32_t hi = axisCoord < t->cells[axis] ? c : -1;
				if ( ( lo >= 0 && ( flags[lo] & B3V_CELL_SOLID ) != 0u ) ||
					 ( hi >= 0 && ( flags[hi] & B3V_CELL_SOLID ) != 0u ) )
				{
					continue;
				}
				float weight = lo < 0 ? weights[hi] : weights[lo];
				float alpha = b3vSaturate( rateDt * weight );
				faces[f] += alpha * ( target - faces[f] );
			}
		}
	}
}

// Advection

// Interpolation that returns the endpoints bit exactly.
static float ExactLerp( float a, float b, float s )
{
	if ( s <= 0.0f )
	{
		return a;
	}
	return s >= 1.0f ? b : a + s * ( b - a );
}

static float Trilinear( const float v[8], const float s[3] )
{
	float x00 = ExactLerp( v[0], v[1], s[0] );
	float x10 = ExactLerp( v[2], v[3], s[0] );
	float x01 = ExactLerp( v[4], v[5], s[0] );
	float x11 = ExactLerp( v[6], v[7], s[0] );
	return ExactLerp( ExactLerp( x00, x10, s[1] ), ExactLerp( x01, x11, s[1] ), s[2] );
}

// Trilinear sample on the face lattice of one axis at grid coordinates g. false outside the lattice.
static bool SampleLattice( const b3vTurbulence* t, int32_t axis, b3Vec3 g, float* value )
{
	float cx = g.x - ( axis == 0 ? 0.0f : 0.5f );
	float cy = g.y - ( axis == 1 ? 0.0f : 0.5f );
	float cz = g.z - ( axis == 2 ? 0.0f : 0.5f );
	int32_t dimX = t->faceDims[axis][0];
	int32_t dimY = t->faceDims[axis][1];
	int32_t dimZ = t->faceDims[axis][2];

	if ( !( cx >= 0.0f && cx <= (float)( dimX - 1 ) ) || !( cy >= 0.0f && cy <= (float)( dimY - 1 ) ) ||
		 !( cz >= 0.0f && cz <= (float)( dimZ - 1 ) ) )
	{
		return false;
	}

	int32_t bx = b3vMinInt( (int32_t)cx, dimX - 2 );
	int32_t by = b3vMinInt( (int32_t)cy, dimY - 2 );
	int32_t bz = b3vMinInt( (int32_t)cz, dimZ - 2 );
	float fraction[3] = { cx - (float)bx, cy - (float)by, cz - (float)bz };

	int32_t sy = dimX;
	int32_t sz = dimX * dimY;
	const float* p = t->faces[axis] + ( bx + sy * by + sz * bz );
	float v[8] = { p[0], p[1], p[sy], p[sy + 1], p[sz], p[sz + 1], p[sz + sy], p[sz + sy + 1] };

	*value = Trilinear( v, fraction );
	return true;
}

static float SampleFaceComponent( const b3vTurbulence* t, int32_t axis, b3Vec3 g )
{
	float value;
	if ( SampleLattice( t, axis, g, &value ) )
	{
		return value;
	}
	return Component( FallbackWind( t, GridToLocal( t, g ) ), axis );
}

static b3Vec3 SampleMac( const b3vTurbulence* t, b3Vec3 g )
{
	float value[3];
	bool inside[3];
	for ( int32_t a = 0; a < 3; ++a )
	{
		inside[a] = SampleLattice( t, a, g, value + a );
	}

	// The fallback is shared by every component that leaves its lattice.
	if ( inside[0] == false || inside[1] == false || inside[2] == false )
	{
		b3Vec3 fallback = FallbackWind( t, GridToLocal( t, g ) );
		for ( int32_t a = 0; a < 3; ++a )
		{
			if ( inside[a] == false )
			{
				value[a] = Component( fallback, a );
			}
		}
	}

	b3Vec3 v = { value[0], value[1], value[2] };
	return v;
}

B3V_INLINE float SampleLatticeFast( const float* data, int32_t sy, int32_t sz, float cx, float cy, float cz )
{
	int32_t bx = (int32_t)cx;
	int32_t by = (int32_t)cy;
	int32_t bz = (int32_t)cz;
	float fx = cx - (float)bx;
	float fy = cy - (float)by;
	float fz = cz - (float)bz;
	const float* p = data + ( bx + sy * by + sz * bz );
	const float* py = p + sy;
	const float* pz = p + sz;
	const float* pzy = pz + sy;
	float x00 = p[0] + fx * ( p[1] - p[0] );
	float x10 = py[0] + fx * ( py[1] - py[0] );
	float x01 = pz[0] + fx * ( pz[1] - pz[0] );
	float x11 = pzy[0] + fx * ( pzy[1] - pzy[0] );
	float y0 = x00 + fy * ( x10 - x00 );
	float y1 = x01 + fy * ( x11 - x01 );
	return y0 + fz * ( y1 - y0 );
}

static void AdvectTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	PassContext* context = (PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t axis = context->axis;
	float scale = context->timeStep * context->invCellSize;
	float halfScale = 0.5f * scale;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t sz = nx * ny;
	int32_t dimX = t->faceDims[axis][0];
	int32_t dimY = t->faceDims[axis][1];
	int32_t dimZ = t->faceDims[axis][2];
	int32_t fxDimX = t->faceDims[0][0];
	int32_t fxDimY = t->faceDims[0][1];
	int32_t fxSz = fxDimX * fxDimY;
	int32_t fyDimX = t->faceDims[1][0];
	int32_t fyDimY = t->faceDims[1][1];
	int32_t fySz = fyDimX * fyDimY;
	int32_t fzDimX = t->faceDims[2][0];
	int32_t fzDimY = t->faceDims[2][1];
	int32_t fzSz = fzDimX * fzDimY;
	int32_t axisDimX = t->faceDims[axis][0];
	int32_t axisSz = axisDimX * t->faceDims[axis][1];
	int32_t stride = axis == 0 ? 1 : ( axis == 1 ? nx : sz );
	float offX = axis == 0 ? 0.0f : 0.5f;
	float offY = axis == 1 ? 0.0f : 0.5f;
	float offZ = axis == 2 ? 0.0f : 0.5f;
	float* scratch = t->scratch[axis];
	const float* faces = t->faces[axis];
	const float* facesX = t->faces[0];
	const float* facesY = t->faces[1];
	const float* facesZ = t->faces[2];
	const uint8_t* flags = t->cellFlags;
	float maxSafeX = (float)nx - 1.5f;
	float maxSafeY = (float)ny - 1.5f;
	float maxSafeZ = (float)nz - 1.5f;
	float fLimX = (float)( dimX - 1 );
	float fLimY = (float)( dimY - 1 );
	float fLimZ = (float)( dimZ - 1 );

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % dimY;
		int32_t z = r / dimY;
		int32_t f = r * dimX;
		int32_t c = nx * ( y + ny * z );
		int32_t axisCoord = axis == 0 ? 0 : ( axis == 1 ? y : z );
		float gy = (float)y + offY;
		float gz = (float)z + offZ;
		bool interiorYZ = y > 0 && y < dimY - 1 && z > 0 && z < dimZ - 1;
		bool axisInterior = axis == 0 ? interiorYZ : ( interiorYZ && axisCoord > 0 && axisCoord < t->cells[axis] );

		for ( int32_t x = 0; x < dimX; ++x, ++f, ++c )
		{
			int32_t coord = axis == 0 ? x : axisCoord;
			int32_t lo = coord > 0 ? c - stride : -1;
			int32_t hi = coord < t->cells[axis] ? c : -1;
			if ( ( lo >= 0 && ( flags[lo] & B3V_CELL_SOLID ) != 0u ) ||
				 ( hi >= 0 && ( flags[hi] & B3V_CELL_SOLID ) != 0u ) )
			{
				scratch[f] = SolidFaceVelocity( t, axis, lo, hi );
				continue;
			}

			float gx = (float)x + offX;
			b3Vec3 g = { gx, gy, gz };
			b3Vec3 u0;
			if ( axisInterior && x > 0 && x < dimX - 1 )
			{
				if ( axis == 0 )
				{
					const float* py = facesY + ( x - 1 ) + fyDimX * y + fySz * z;
					const float* pz = facesZ + ( x - 1 ) + fzDimX * y + fzSz * z;
					u0.x = facesX[f];
					u0.y = 0.5f * ( 0.5f * ( py[0] + py[1] ) + 0.5f * ( py[fyDimX] + py[fyDimX + 1] ) );
					u0.z = 0.5f * ( 0.5f * ( pz[0] + pz[1] ) + 0.5f * ( pz[fzSz] + pz[fzSz + 1] ) );
				}
				else if ( axis == 1 )
				{
					const float* px = facesX + x + fxDimX * ( y - 1 ) + fxSz * z;
					const float* pz = facesZ + x + fzDimX * ( y - 1 ) + fzSz * z;
					u0.x = 0.5f * ( 0.5f * ( px[0] + px[1] ) + 0.5f * ( px[fxDimX] + px[fxDimX + 1] ) );
					u0.y = facesY[f];
					u0.z = 0.5f * ( 0.5f * ( pz[0] + pz[fzDimX] ) + 0.5f * ( pz[fzSz] + pz[fzSz + fzDimX] ) );
				}
				else
				{
					const float* px = facesX + x + fxDimX * y + fxSz * ( z - 1 );
					const float* py = facesY + x + fyDimX * y + fySz * ( z - 1 );
					u0.x = 0.5f * ( 0.5f * ( px[0] + px[1] ) + 0.5f * ( px[fxSz] + px[fxSz + 1] ) );
					u0.y = 0.5f * ( 0.5f * ( py[0] + py[fyDimX] ) + 0.5f * ( py[fySz] + py[fySz + fyDimX] ) );
					u0.z = facesZ[f];
				}
			}
			else
			{
				float val[3];
				bool inside[3];
				for ( int32_t a = 0; a < 3; ++a )
				{
					if ( a == axis )
					{
						val[a] = faces[f];
						inside[a] = true;
					}
					else
					{
						inside[a] = SampleLattice( t, a, g, val + a );
					}
				}
				if ( inside[0] == false || inside[1] == false || inside[2] == false )
				{
					b3Vec3 fallback = FallbackWind( t, GridToLocal( t, g ) );
					for ( int32_t a = 0; a < 3; ++a )
					{
						if ( inside[a] == false )
						{
							val[a] = Component( fallback, a );
						}
					}
				}
				u0.x = val[0];
				u0.y = val[1];
				u0.z = val[2];
			}

			b3Vec3 g1 = { gx - halfScale * u0.x, gy - halfScale * u0.y, gz - halfScale * u0.z };
			b3Vec3 um;
			if ( g1.x >= 0.5f && g1.x < maxSafeX && g1.y >= 0.5f && g1.y < maxSafeY && g1.z >= 0.5f && g1.z < maxSafeZ )
			{
				um.x = SampleLatticeFast( facesX, fxDimX, fxSz, g1.x, g1.y - 0.5f, g1.z - 0.5f );
				um.y = SampleLatticeFast( facesY, fyDimX, fySz, g1.x - 0.5f, g1.y, g1.z - 0.5f );
				um.z = SampleLatticeFast( facesZ, fzDimX, fzSz, g1.x - 0.5f, g1.y - 0.5f, g1.z );
			}
			else
			{
				um = SampleMac( t, g1 );
			}

			b3Vec3 g2 = { gx - scale * um.x, gy - scale * um.y, gz - scale * um.z };
			float cx = g2.x - offX;
			float cy = g2.y - offY;
			float cz = g2.z - offZ;
			if ( cx >= 0.0f && cx < fLimX && cy >= 0.0f && cy < fLimY && cz >= 0.0f && cz < fLimZ )
			{
				scratch[f] = SampleLatticeFast( faces, axisDimX, axisSz, cx, cy, cz );
			}
			else
			{
				scratch[f] = SampleFaceComponent( t, axis, g2 );
			}
		}
	}
}

// Vorticity confinement, damping and boundary conditions

// Cell across one side of a cell, or -1 outside the grid. direction is -1 or +1.
static int32_t NeighborCell( const b3vTurbulence* t, int32_t cell, const int32_t index[3], int32_t axis, int32_t direction )
{
	int32_t next = index[axis] + direction;
	if ( next < 0 || next >= t->cells[axis] )
	{
		return -1;
	}
	int32_t stride[3];
	CellStrides( t, stride );
	return cell + direction * stride[axis];
}

static void CellVelocityTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	b3vTurbulence* t = ( (PassContext*)taskContext )->turbulence;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t fxDimX = t->faceDims[0][0];
	int32_t fxDimY = t->faceDims[0][1];
	int32_t fyDimX = t->faceDims[1][0];
	int32_t fyDimY = t->faceDims[1][1];
	int32_t fzDimX = t->faceDims[2][0];
	int32_t fzDimY = t->faceDims[2][1];
	const float* facesX = t->faces[0];
	const float* facesY = t->faces[1];
	const float* facesZ = t->faces[2];
	const uint8_t* flags = t->cellFlags;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % ny;
		int32_t z = r / ny;
		int32_t c = r * nx;
		int32_t fx = fxDimX * ( y + fxDimY * z );
		int32_t fy = fyDimX * ( y + fyDimY * z );
		int32_t fz = fzDimX * ( y + fzDimY * z );

		for ( int32_t x = 0; x < nx; ++x, ++c, ++fx, ++fy, ++fz )
		{
			if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
			{
				t->velocity[c] = t->solidVelocity[c];
			}
			else
			{
				b3Vec3 v = { 0.5f * ( facesX[fx] + facesX[fx + 1] ),
							 0.5f * ( facesY[fy] + facesY[fy + fyDimX] ),
							 0.5f * ( facesZ[fz] + facesZ[fz + fzDimX * fzDimY] ) };
				t->velocity[c] = v;
			}
		}
	}
}

static void CurlTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const PassContext* context = (const PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	float inverse = 0.5f * context->invCellSize;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t sz = nx * ny;
	const b3Vec3* velocity = t->velocity;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % ny;
		int32_t z = r / ny;
		int32_t c = r * nx;
		int32_t ym = y > 0 ? -nx : 0;
		int32_t yp = y + 1 < ny ? nx : 0;
		int32_t zm = z > 0 ? -sz : 0;
		int32_t zp = z + 1 < nz ? sz : 0;

		if ( nx >= 2 )
		{
			b3Vec3 dx0 = b3MulSV( inverse, b3Sub( velocity[c + 1], velocity[c] ) );
			b3Vec3 dy0 = b3MulSV( inverse, b3Sub( velocity[c + yp], velocity[c + ym] ) );
			b3Vec3 dz0 = b3MulSV( inverse, b3Sub( velocity[c + zp], velocity[c + zm] ) );
			b3Vec3 curl0 = { dy0.z - dz0.y, dz0.x - dx0.z, dx0.y - dy0.x };
			t->vorticity[c] = curl0;
			t->vorticityMagnitude[c] = b3Length( curl0 );
		}
		for ( int32_t x = 1; x < nx - 1; ++x )
		{
			int32_t i = c + x;
			b3Vec3 dx = b3MulSV( inverse, b3Sub( velocity[i + 1], velocity[i - 1] ) );
			b3Vec3 dy = b3MulSV( inverse, b3Sub( velocity[i + yp], velocity[i + ym] ) );
			b3Vec3 dz = b3MulSV( inverse, b3Sub( velocity[i + zp], velocity[i + zm] ) );
			b3Vec3 curl = { dy.z - dz.y, dz.x - dx.z, dx.y - dy.x };
			t->vorticity[i] = curl;
			t->vorticityMagnitude[i] = b3Length( curl );
		}
		if ( nx >= 2 )
		{
			int32_t i = c + nx - 1;
			b3Vec3 dx = b3MulSV( inverse, b3Sub( velocity[i], velocity[i - 1] ) );
			b3Vec3 dy = b3MulSV( inverse, b3Sub( velocity[i + yp], velocity[i + ym] ) );
			b3Vec3 dz = b3MulSV( inverse, b3Sub( velocity[i + zp], velocity[i + zm] ) );
			b3Vec3 curl = { dy.z - dz.y, dz.x - dx.z, dx.y - dy.x };
			t->vorticity[i] = curl;
			t->vorticityMagnitude[i] = b3Length( curl );
		}
	}
}

static void ConfinementForceTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const PassContext* context = (const PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	float inverse = 0.5f * context->invCellSize;
	float scale = t->def.vorticityStrength * t->def.cellSize;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t sz = nx * ny;
	const uint8_t* flags = t->cellFlags;
	const float* mag = t->vorticityMagnitude;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % ny;
		int32_t z = r / ny;
		int32_t c = r * nx;
		int32_t ym = y > 0 ? -nx : 0;
		int32_t yp = y + 1 < ny ? nx : 0;
		int32_t zm = z > 0 ? -sz : 0;
		int32_t zp = z + 1 < nz ? sz : 0;

		for ( int32_t x = 0; x < nx; ++x, ++c )
		{
			if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
			{
				t->velocity[c] = b3Vec3_zero;
				continue;
			}

			int32_t xm = x > 0 ? -1 : 0;
			int32_t xp = x + 1 < nx ? 1 : 0;
			b3Vec3 eta = { inverse * ( mag[c + xp] - mag[c + xm] ),
						   inverse * ( mag[c + yp] - mag[c + ym] ),
						   inverse * ( mag[c + zp] - mag[c + zm] ) };
			b3Vec3 n = b3MulSV( 1.0f / ( b3Length( eta ) + 1.0e-6f ), eta );
			t->velocity[c] = b3MulSV( scale, b3Cross( n, t->vorticity[c] ) );
		}
	}
}

static void ApplyForceTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	PassContext* context = (PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t axis = context->axis;
	float halfDt = 0.5f * context->timeStep;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t sz = nx * ny;
	int32_t dimX = t->faceDims[axis][0];
	int32_t dimY = t->faceDims[axis][1];
	int32_t stride = axis == 0 ? 1 : ( axis == 1 ? nx : sz );
	float* faces = t->faces[axis];
	const uint8_t* flags = t->cellFlags;
	const b3Vec3* velocity = t->velocity;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % dimY;
		int32_t z = r / dimY;
		int32_t f = r * dimX;
		int32_t c = nx * ( y + ny * z );
		int32_t axisCoord = axis == 0 ? 0 : ( axis == 1 ? y : z );

		for ( int32_t x = 0; x < dimX; ++x, ++f, ++c )
		{
			int32_t coord = axis == 0 ? x : axisCoord;
			int32_t lo = coord > 0 ? c - stride : -1;
			int32_t hi = coord < t->cells[axis] ? c : -1;
			if ( ( lo >= 0 && ( flags[lo] & B3V_CELL_SOLID ) != 0u ) ||
				 ( hi >= 0 && ( flags[hi] & B3V_CELL_SOLID ) != 0u ) )
			{
				continue;
			}

			float low = Component( velocity[lo >= 0 ? lo : hi], axis );
			float high = Component( velocity[hi >= 0 ? hi : lo], axis );
			faces[f] += halfDt * ( low + high );
		}
	}
}

static b3AABB GridBounds( const b3vTurbulence* t )
{
	b3Vec3 upper = { (float)t->cells[0], (float)t->cells[1], (float)t->cells[2] };
	b3AABB box = { GridToLocal( t, b3Vec3_zero ), GridToLocal( t, upper ) };
	return box;
}

static void DampAndBoundaryTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	PassContext* context = (PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t axis = context->axis;
	float factor = context->factor;
	b3AABB bounds = GridBounds( t );
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t sz = nx * ny;
	int32_t dimX = t->faceDims[axis][0];
	int32_t dimY = t->faceDims[axis][1];
	int32_t stride = axis == 0 ? 1 : ( axis == 1 ? nx : sz );
	float offX = axis == 0 ? 0.0f : 0.5f;
	float offY = axis == 1 ? 0.0f : 0.5f;
	float offZ = axis == 2 ? 0.0f : 0.5f;
	float* faces = t->faces[axis];
	const uint8_t* flags = t->cellFlags;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % dimY;
		int32_t z = r / dimY;
		int32_t f = r * dimX;
		int32_t c = nx * ( y + ny * z );
		int32_t axisCoord = axis == 0 ? 0 : ( axis == 1 ? y : z );

		if ( axis > 0 && axisCoord > 0 && axisCoord < t->cells[axis] )
		{
			b3vSimdDampInteriorRow( faces + f, flags + c - stride, flags + c, dimX, factor, B3V_CELL_SOLID );
			for ( int32_t x = 0; x < dimX; ++x )
			{
				if ( ( ( flags[c + x - stride] | flags[c + x] ) & B3V_CELL_SOLID ) != 0u )
				{
					faces[f + x] = SolidFaceVelocity( t, axis, c + x - stride, c + x );
				}
			}
		}
		else if ( axis == 0 )
		{
			if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
			{
				faces[f] = SolidFaceVelocity( t, 0, -1, c );
			}
			else
			{
				b3Vec3 g = { 0.0f, (float)y + 0.5f, (float)z + 0.5f };
				faces[f] = Component( BoundaryWind( t, GridToLocal( t, g ), &bounds ), 0 );
			}
			if ( dimX > 2 )
			{
				b3vSimdDampInteriorRow( faces + f + 1, flags + c, flags + c + 1, dimX - 2, factor, B3V_CELL_SOLID );
				for ( int32_t x = 1; x < dimX - 1; ++x )
				{
					if ( ( ( flags[c + x - 1] | flags[c + x] ) & B3V_CELL_SOLID ) != 0u )
					{
						faces[f + x] = SolidFaceVelocity( t, 0, c + x - 1, c + x );
					}
				}
			}
			int32_t xLast = dimX - 1;
			int32_t cLast = c + xLast - 1;
			if ( ( flags[cLast] & B3V_CELL_SOLID ) != 0u )
			{
				faces[f + xLast] = SolidFaceVelocity( t, 0, cLast, -1 );
			}
			else
			{
				b3Vec3 g = { (float)xLast, (float)y + 0.5f, (float)z + 0.5f };
				faces[f + xLast] = Component( BoundaryWind( t, GridToLocal( t, g ), &bounds ), 0 );
			}
		}
		else
		{
			for ( int32_t x = 0; x < dimX; ++x, ++f, ++c )
			{
				int32_t lo = axisCoord > 0 ? c - stride : -1;
				int32_t hi = axisCoord < t->cells[axis] ? c : -1;
				if ( ( lo >= 0 && ( flags[lo] & B3V_CELL_SOLID ) != 0u ) ||
					 ( hi >= 0 && ( flags[hi] & B3V_CELL_SOLID ) != 0u ) )
				{
					faces[f] = SolidFaceVelocity( t, axis, lo, hi );
				}
				else
				{
					b3Vec3 g = { (float)x + offX, (float)y + offY, (float)z + offZ };
					b3Vec3 p = GridToLocal( t, g );
					faces[f] = Component( BoundaryWind( t, p, &bounds ), axis );
				}
			}
		}
	}
}

// Pressure projection on the MAC faces

// Sum of neighbor pressures and number of non-solid sides. Outside neighbors count with p = 0.
static int32_t PressureStencil( const b3vTurbulence* t, int32_t cell, const int32_t index[3], float* sum )
{
	int32_t count = 0;
	float total = 0.0f;
	for ( int32_t a = 0; a < 3; ++a )
	{
		for ( int32_t direction = -1; direction <= 1; direction += 2 )
		{
			int32_t n = NeighborCell( t, cell, index, a, direction );
			if ( n < 0 )
			{
				count += 1;
			}
			else if ( IsSolidCell( t, n ) == false )
			{
				total += t->pressure[n];
				count += 1;
			}
		}
	}
	*sum = total;
	return count;
}

static bool IsEnclosedCellStrides( const uint8_t* flags, int32_t nx, int32_t ny, int32_t nz, int32_t sz, int32_t x,
									int32_t y, int32_t z, int32_t c )
{
	if ( x == 0 || x + 1 >= nx || y == 0 || y + 1 >= ny || z == 0 || z + 1 >= nz )
	{
		return false;
	}
	return ( ( flags[c - 1] & flags[c + 1] & flags[c - nx] & flags[c + nx] & flags[c - sz] & flags[c + sz] ) &
			 B3V_CELL_SOLID ) != 0u;
}

static void DivergenceTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const PassContext* context = (const PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	float invH = context->invCellSize;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t fxDimX = t->faceDims[0][0];
	int32_t fxDimY = t->faceDims[0][1];
	int32_t fyDimX = t->faceDims[1][0];
	int32_t fyDimY = t->faceDims[1][1];
	int32_t fzDimX = t->faceDims[2][0];
	int32_t fzDimY = t->faceDims[2][1];
	const float* facesX = t->faces[0];
	const float* facesY = t->faces[1];
	const float* facesZ = t->faces[2];
	const uint8_t* flags = t->cellFlags;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % ny;
		int32_t z = r / ny;
		int32_t c = r * nx;
		int32_t fx = fxDimX * ( y + fxDimY * z );
		int32_t fy = fyDimX * ( y + fyDimY * z );
		int32_t fz = fzDimX * ( y + fzDimY * z );
		b3vSimdDivergenceRow( t->divergence + c, facesX + fx, facesY + fy, facesZ + fz, flags + c, nx, fyDimX,
							  fzDimX * fzDimY, invH, B3V_CELL_SOLID );
	}
}

// Serial in index order so that the result does not depend on the task system.
static float DivergenceRms( const b3vTurbulence* t )
{
	double sum = 0.0;
	int32_t count = 0;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t sz = nx * ny;
	const uint8_t* flags = t->cellFlags;
	const float* divergence = t->divergence;
	int32_t c = 0;

	for ( int32_t z = 0; z < nz; ++z )
	{
		for ( int32_t y = 0; y < ny; ++y )
		{
			for ( int32_t x = 0; x < nx; ++x, ++c )
			{
				if ( ( flags[c] & B3V_CELL_SOLID ) == 0u &&
					 IsEnclosedCellStrides( flags, nx, ny, nz, sz, x, y, z, c ) == false )
				{
					double d = (double)divergence[c];
					sum += d * d;
					count += 1;
				}
			}
		}
	}
	return count > 0 ? (float)sqrt( sum / (double)count ) : 0.0f;
}

static void RelaxTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	PassContext* context = (PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t color = context->color;
	float h2 = t->def.cellSize * t->def.cellSize;
	float relax = t->def.pressureRelaxation;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t sz = nx * ny;
	const uint8_t* flags = t->cellFlags;
	const float* div = t->divergence;
	float* pressure = t->pressure;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % ny;
		int32_t z = r / ny;
		int32_t rowBase = r * nx;
		int32_t startX = ( ( y + z ) ^ color ) & 1;

		if ( y > 0 && y < ny - 1 && z > 0 && z < nz - 1 )
		{
			int32_t x = startX;
			if ( x == 0 )
			{
				int32_t c = rowBase;
				if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
				{
					pressure[c] = 0.0f;
				}
				else
				{
					int32_t index[3] = { 0, y, z };
					float sum;
					int32_t count = PressureStencil( t, c, index, &sum );
					float target = ( sum - h2 * div[c] ) / (float)count;
					pressure[c] += relax * ( target - pressure[c] );
				}
				x += 2;
			}

			int32_t innerLimit = nx - 1;
			while ( x < innerLimit )
			{
				if ( x + 15 < innerLimit )
				{
					int32_t nextX = b3vSimdRelaxRowRedBlack( pressure, div, flags, rowBase, x, innerLimit, nx, sz, h2,
															 relax, B3V_CELL_SOLID );
					if ( nextX > x )
					{
						x = nextX;
						continue;
					}
				}
				int32_t blockEnd = x + 16 < innerLimit ? x + 16 : innerLimit;
				for ( ; x < blockEnd; x += 2 )
				{
					int32_t c = rowBase + x;
					if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
					{
						pressure[c] = 0.0f;
						continue;
					}

					uint8_t nFlags = flags[c - 1] | flags[c + 1] | flags[c - nx] | flags[c + nx] | flags[c - sz] | flags[c + sz];
					if ( ( nFlags & B3V_CELL_SOLID ) == 0u )
					{
						float sum = ( ( ( ( pressure[c - 1] + pressure[c + 1] ) + pressure[c - nx] ) + pressure[c + nx] ) +
									  pressure[c - sz] ) +
									pressure[c + sz];
						float target = ( sum - h2 * div[c] ) / 6.0f;
						pressure[c] += relax * ( target - pressure[c] );
					}
					else
					{
						float sum = 0.0f;
						int32_t count = 0;
						if ( ( flags[c - 1] & B3V_CELL_SOLID ) == 0u )
						{
							sum += pressure[c - 1];
							count += 1;
						}
						if ( ( flags[c + 1] & B3V_CELL_SOLID ) == 0u )
						{
							sum += pressure[c + 1];
							count += 1;
						}
						if ( ( flags[c - nx] & B3V_CELL_SOLID ) == 0u )
						{
							sum += pressure[c - nx];
							count += 1;
						}
						if ( ( flags[c + nx] & B3V_CELL_SOLID ) == 0u )
						{
							sum += pressure[c + nx];
							count += 1;
						}
						if ( ( flags[c - sz] & B3V_CELL_SOLID ) == 0u )
						{
							sum += pressure[c - sz];
							count += 1;
						}
						if ( ( flags[c + sz] & B3V_CELL_SOLID ) == 0u )
						{
							sum += pressure[c + sz];
							count += 1;
						}
						if ( count == 0 )
						{
							pressure[c] = 0.0f;
						}
						else
						{
							float target = ( sum - h2 * div[c] ) / (float)count;
							pressure[c] += relax * ( target - pressure[c] );
						}
					}
				}
			}

			for ( ; x < nx; x += 2 )
			{
				int32_t c = rowBase + x;
				if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
				{
					pressure[c] = 0.0f;
					continue;
				}
				int32_t index[3] = { x, y, z };
				float sum;
				int32_t count = PressureStencil( t, c, index, &sum );
				if ( count == 0 )
				{
					pressure[c] = 0.0f;
					continue;
				}
				float target = ( sum - h2 * div[c] ) / (float)count;
				pressure[c] += relax * ( target - pressure[c] );
			}
		}
		else
		{
			for ( int32_t x = startX; x < nx; x += 2 )
			{
				int32_t c = rowBase + x;
				if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
				{
					pressure[c] = 0.0f;
					continue;
				}
				int32_t index[3] = { x, y, z };
				float sum;
				int32_t count = PressureStencil( t, c, index, &sum );
				if ( count == 0 )
				{
					pressure[c] = 0.0f;
					continue;
				}
				float target = ( sum - h2 * div[c] ) / (float)count;
				pressure[c] += relax * ( target - pressure[c] );
			}
		}
	}
}

static void GradientTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	PassContext* context = (PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t axis = context->axis;
	float invH = context->invCellSize;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t sz = nx * ny;
	int32_t dimX = t->faceDims[axis][0];
	int32_t dimY = t->faceDims[axis][1];
	int32_t stride = axis == 0 ? 1 : ( axis == 1 ? nx : sz );
	float* faces = t->faces[axis];
	const uint8_t* flags = t->cellFlags;
	const float* pressure = t->pressure;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % dimY;
		int32_t z = r / dimY;
		int32_t f = r * dimX;
		int32_t c = nx * ( y + ny * z );
		int32_t axisCoord = axis == 0 ? 0 : ( axis == 1 ? y : z );

		if ( axis > 0 && axisCoord > 0 && axisCoord < t->cells[axis] )
		{
			b3vSimdGradientRowStride( faces + f, pressure + c - stride, pressure + c, flags + c - stride, flags + c,
									   dimX, invH, B3V_CELL_SOLID );
		}
		else if ( axis == 0 )
		{
			if ( ( flags[c] & B3V_CELL_SOLID ) == 0u )
			{
				faces[f] -= pressure[c] * invH;
			}
			if ( dimX > 2 )
			{
				b3vSimdGradientRowX( faces + f + 1, pressure + c + 1, flags + c + 1, dimX - 2, invH, B3V_CELL_SOLID );
			}
			int32_t xLast = dimX - 1;
			if ( ( flags[c + xLast - 1] & B3V_CELL_SOLID ) == 0u )
			{
				faces[f + xLast] += pressure[c + xLast - 1] * invH;
			}
		}
		else
		{
			for ( int32_t x = 0; x < dimX; ++x, ++f, ++c )
			{
				int32_t lo = axisCoord > 0 ? c - stride : -1;
				int32_t hi = axisCoord < t->cells[axis] ? c : -1;
				if ( ( lo >= 0 && ( flags[lo] & B3V_CELL_SOLID ) != 0u ) ||
					 ( hi >= 0 && ( flags[hi] & B3V_CELL_SOLID ) != 0u ) )
				{
					continue;
				}
				float low = lo >= 0 ? pressure[lo] : 0.0f;
				float high = hi >= 0 ? pressure[hi] : 0.0f;
				faces[f] -= ( high - low ) * invH;
			}
		}
	}
}

static void OutputTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	b3vTurbulence* t = ( (PassContext*)taskContext )->turbulence;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t sz = nx * ny;
	int32_t fxDimX = t->faceDims[0][0];
	int32_t fxDimY = t->faceDims[0][1];
	int32_t fyDimX = t->faceDims[1][0];
	int32_t fyDimY = t->faceDims[1][1];
	int32_t fzDimX = t->faceDims[2][0];
	int32_t fzDimY = t->faceDims[2][1];
	const float* facesX = t->faces[0];
	const float* facesY = t->faces[1];
	const float* facesZ = t->faces[2];
	const uint8_t* flags = t->cellFlags;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % ny;
		int32_t z = r / ny;
		int32_t c = r * nx;
		int32_t fx = fxDimX * ( y + fxDimY * z );
		int32_t fy = fyDimX * ( y + fyDimY * z );
		int32_t fz = fzDimX * ( y + fzDimY * z );

		for ( int32_t x = 0; x < nx; ++x, ++c, ++fx, ++fy, ++fz )
		{
			if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
			{
				t->velocity[c] = t->solidVelocity[c];
			}
			else if ( IsEnclosedCellStrides( flags, nx, ny, nz, sz, x, y, z, c ) )
			{
				t->velocity[c] = b3Vec3_zero;
			}
			else
			{
				b3Vec3 v = { 0.5f * ( facesX[fx] + facesX[fx + 1] ),
							 0.5f * ( facesY[fy] + facesY[fy + fyDimX] ),
							 0.5f * ( facesZ[fz] + facesZ[fz + fzDimX * fzDimY] ) };
				t->velocity[c] = v;
			}
		}
	}
}

static void FineResidualTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const PassContext* context = (const PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	float h2 = t->def.cellSize * t->def.cellSize;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t sz = nx * ny;
	const uint8_t* flags = t->cellFlags;
	const float* div = t->divergence;
	const float* pressure = t->pressure;
	float* res = t->vorticityMagnitude;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % ny;
		int32_t z = r / ny;
		int32_t rowBase = r * nx;
		bool interiorYZ = y > 0 && y < ny - 1 && z > 0 && z < nz - 1;
		for ( int32_t x = 0; x < nx; ++x )
		{
			int32_t c = rowBase + x;
			if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
			{
				res[c] = 0.0f;
				continue;
			}
			float sum;
			int32_t count;
			if ( interiorYZ && x > 0 && x < nx - 1 )
			{
				uint8_t nFlags = flags[c - 1] | flags[c + 1] | flags[c - nx] | flags[c + nx] | flags[c - sz] | flags[c + sz];
				if ( ( nFlags & B3V_CELL_SOLID ) == 0u )
				{
					sum = ( ( ( ( pressure[c - 1] + pressure[c + 1] ) + pressure[c - nx] ) + pressure[c + nx] ) +
							pressure[c - sz] ) +
						  pressure[c + sz];
					count = 6;
				}
				else
				{
					int32_t index[3] = { x, y, z };
					count = PressureStencil( t, c, index, &sum );
				}
			}
			else
			{
				int32_t index[3] = { x, y, z };
				count = PressureStencil( t, c, index, &sum );
			}
			res[c] = count > 0 ? h2 * div[c] - ( sum - (float)count * pressure[c] ) : 0.0f;
		}
	}
}

static void RestrictCoarseTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const PassContext* context = (const PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t sz = nx * ny;
	int32_t cx = t->coarseCells[0];
	int32_t cy = t->coarseCells[1];
	const uint8_t* flags = t->cellFlags;
	const float* fineRes = t->vorticityMagnitude;
	uint8_t* cFlags = t->coarseFlags;
	float* cRhs = t->coarseRhs;
	float* cPressure = t->coarsePressure;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t Y = r % cy;
		int32_t Z = r / cy;
		int32_t cBase = r * cx;
		int32_t fBase = ( 2 * Y ) * nx + ( 2 * Z ) * sz;
		for ( int32_t X = 0; X < cx; ++X )
		{
			int32_t f0 = fBase + 2 * X;
			int32_t children[8] = { f0,			  f0 + 1,		   f0 + nx,			 f0 + nx + 1,
									f0 + sz,	  f0 + sz + 1,	   f0 + sz + nx,	 f0 + sz + nx + 1 };
			float sum = 0.0f;
			int32_t fluidCount = 0;
			for ( int32_t k = 0; k < 8; ++k )
			{
				int32_t fc = children[k];
				if ( ( flags[fc] & B3V_CELL_SOLID ) == 0u )
				{
					sum += fineRes[fc];
					fluidCount += 1;
				}
			}
			int32_t C = cBase + X;
			cFlags[C] = fluidCount == 0 ? B3V_CELL_SOLID : 0u;
			cRhs[C] = fluidCount > 0 ? 2.0f * ( sum / (float)fluidCount ) : 0.0f;
			cPressure[C] = 0.0f;
		}
	}
}

static void SolveCoarseLevel( b3vTurbulence* t, int32_t iterations, float relax )
{
	int32_t nx = t->coarseCells[0];
	int32_t ny = t->coarseCells[1];
	int32_t nz = t->coarseCells[2];
	int32_t sz = nx * ny;
	const uint8_t* flags = t->coarseFlags;
	const float* rhs = t->coarseRhs;
	float* p = t->coarsePressure;

	for ( int32_t it = 0; it < iterations; ++it )
	{
		for ( int32_t color = 0; color < 2; ++color )
		{
			for ( int32_t z = 0; z < nz; ++z )
			{
				for ( int32_t y = 0; y < ny; ++y )
				{
					int32_t rowBase = ( z * ny + y ) * nx;
					int32_t startX = ( ( y + z ) ^ color ) & 1;
					if ( y > 0 && y < ny - 1 && z > 0 && z < nz - 1 )
					{
						int32_t x = startX;
						if ( x == 0 )
						{
							int32_t c = rowBase;
							if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
							{
								p[c] = 0.0f;
							}
							else
							{
								float sum = p[c + 1] + ( ( flags[c - nx] & B3V_CELL_SOLID ) == 0u ? p[c - nx] : 0.0f ) +
											( ( flags[c + nx] & B3V_CELL_SOLID ) == 0u ? p[c + nx] : 0.0f ) +
											( ( flags[c - sz] & B3V_CELL_SOLID ) == 0u ? p[c - sz] : 0.0f ) +
											( ( flags[c + sz] & B3V_CELL_SOLID ) == 0u ? p[c + sz] : 0.0f );
								int32_t cnt = 1 + ( ( flags[c - nx] & B3V_CELL_SOLID ) == 0u ? 1 : 0 ) +
											  ( ( flags[c + nx] & B3V_CELL_SOLID ) == 0u ? 1 : 0 ) +
											  ( ( flags[c - sz] & B3V_CELL_SOLID ) == 0u ? 1 : 0 ) +
											  ( ( flags[c + sz] & B3V_CELL_SOLID ) == 0u ? 1 : 0 );
								if ( ( flags[c + 1] & B3V_CELL_SOLID ) != 0u )
								{
									sum -= p[c + 1];
								}
								else
								{
									cnt += 1;
								}
								float target = ( sum - rhs[c] ) / (float)cnt;
								p[c] += relax * ( target - p[c] );
							}
							x += 2;
						}
						int32_t innerLimit = nx - 1;
						while ( x < innerLimit )
						{
							if ( x + 15 < innerLimit )
							{
								int32_t nextX = b3vSimdRelaxRowRedBlack( p, rhs, flags, rowBase, x, innerLimit, nx, sz,
																		 1.0f, relax, B3V_CELL_SOLID );
								if ( nextX > x )
								{
									x = nextX;
									continue;
								}
							}
							int32_t blockEnd = x + 16 < innerLimit ? x + 16 : innerLimit;
							for ( ; x < blockEnd; x += 2 )
							{
								int32_t c = rowBase + x;
								if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
								{
									p[c] = 0.0f;
									continue;
								}
								uint8_t nFlags = flags[c - 1] | flags[c + 1] | flags[c - nx] | flags[c + nx] |
												 flags[c - sz] | flags[c + sz];
								if ( ( nFlags & B3V_CELL_SOLID ) == 0u )
								{
									float sum = ( ( ( ( p[c - 1] + p[c + 1] ) + p[c - nx] ) + p[c + nx] ) + p[c - sz] ) +
												p[c + sz];
									float target = ( sum - rhs[c] ) / 6.0f;
									p[c] += relax * ( target - p[c] );
								}
								else
								{
									int32_t offs[6] = { -1, 1, -nx, nx, -sz, sz };
									float sum = 0.0f;
									int32_t cnt = 0;
									for ( int32_t k = 0; k < 6; ++k )
									{
										if ( ( flags[c + offs[k]] & B3V_CELL_SOLID ) == 0u )
										{
											sum += p[c + offs[k]];
											cnt += 1;
										}
									}
									if ( cnt == 0 )
									{
										p[c] = 0.0f;
									}
									else
									{
										float target = ( sum - rhs[c] ) / (float)cnt;
										p[c] += relax * ( target - p[c] );
									}
								}
							}
						}
						for ( ; x < nx; x += 2 )
						{
							int32_t c = rowBase + x;
							if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
							{
								p[c] = 0.0f;
								continue;
							}
							float sum = 0.0f;
							int32_t cnt = 0;
							if ( x > 0 )
							{
								if ( ( flags[c - 1] & B3V_CELL_SOLID ) == 0u ) { sum += p[c - 1]; cnt += 1; }
							}
							else { cnt += 1; }
							if ( x + 1 < nx )
							{
								if ( ( flags[c + 1] & B3V_CELL_SOLID ) == 0u ) { sum += p[c + 1]; cnt += 1; }
							}
							else { cnt += 1; }
							if ( ( flags[c - nx] & B3V_CELL_SOLID ) == 0u ) { sum += p[c - nx]; cnt += 1; }
							if ( ( flags[c + nx] & B3V_CELL_SOLID ) == 0u ) { sum += p[c + nx]; cnt += 1; }
							if ( ( flags[c - sz] & B3V_CELL_SOLID ) == 0u ) { sum += p[c - sz]; cnt += 1; }
							if ( ( flags[c + sz] & B3V_CELL_SOLID ) == 0u ) { sum += p[c + sz]; cnt += 1; }
							float target = ( sum - rhs[c] ) / (float)cnt;
							p[c] += relax * ( target - p[c] );
						}
					}
					else
					{
						for ( int32_t x = startX; x < nx; x += 2 )
						{
							int32_t c = rowBase + x;
							if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
							{
								p[c] = 0.0f;
								continue;
							}
							float sum = 0.0f;
							int32_t cnt = 0;
							if ( x > 0 ) { if ( ( flags[c - 1] & B3V_CELL_SOLID ) == 0u ) { sum += p[c - 1]; cnt += 1; } }
							else { cnt += 1; }
							if ( x + 1 < nx ) { if ( ( flags[c + 1] & B3V_CELL_SOLID ) == 0u ) { sum += p[c + 1]; cnt += 1; } }
							else { cnt += 1; }
							if ( y > 0 ) { if ( ( flags[c - nx] & B3V_CELL_SOLID ) == 0u ) { sum += p[c - nx]; cnt += 1; } }
							else { cnt += 1; }
							if ( y + 1 < ny ) { if ( ( flags[c + nx] & B3V_CELL_SOLID ) == 0u ) { sum += p[c + nx]; cnt += 1; } }
							else { cnt += 1; }
							if ( z > 0 ) { if ( ( flags[c - sz] & B3V_CELL_SOLID ) == 0u ) { sum += p[c - sz]; cnt += 1; } }
							else { cnt += 1; }
							if ( z + 1 < nz ) { if ( ( flags[c + sz] & B3V_CELL_SOLID ) == 0u ) { sum += p[c + sz]; cnt += 1; } }
							else { cnt += 1; }
							float target = ( sum - rhs[c] ) / (float)cnt;
							p[c] += relax * ( target - p[c] );
						}
					}
				}
			}
		}
	}
}

static void ProlongateTask( int32_t startRow, int32_t endRow, int32_t workerIndex, void* taskContext )
{
	B3V_UNUSED( workerIndex );
	const PassContext* context = (const PassContext*)taskContext;
	b3vTurbulence* t = context->turbulence;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t sz = nx * ny;
	int32_t cx = t->coarseCells[0];
	int32_t cy = t->coarseCells[1];
	int32_t cz = t->coarseCells[2];
	int32_t csz = cx * cy;
	const uint8_t* flags = t->cellFlags;
	const uint8_t* cFlags = t->coarseFlags;
	const float* cP = t->coarsePressure;
	float* pressure = t->pressure;

	for ( int32_t r = startRow; r < endRow; ++r )
	{
		int32_t y = r % ny;
		int32_t z = r / ny;
		int32_t rowBase = r * nx;
		int32_t Y0 = ( y - 1 ) >> 1;
		int32_t Y1 = ( y + 1 ) >> 1;
		float sy = ( ( y & 1 ) != 0 ) ? 0.25f : 0.75f;
		int32_t Z0 = ( z - 1 ) >> 1;
		int32_t Z1 = ( z + 1 ) >> 1;
		float szw = ( ( z & 1 ) != 0 ) ? 0.25f : 0.75f;
		if ( y == 0 ) { Y0 = -1; }
		if ( z == 0 ) { Z0 = -1; }
		float wy[2] = { 1.0f - sy, sy };
		float wz[2] = { 1.0f - szw, szw };
		int32_t Ys[2] = { Y0, Y1 };
		int32_t Zs[2] = { Z0, Z1 };

		for ( int32_t x = 0; x < nx; ++x )
		{
			int32_t c = rowBase + x;
			if ( ( flags[c] & B3V_CELL_SOLID ) != 0u )
			{
				continue;
			}
			if ( y > 0 && y < ny - 1 && z > 0 && z < nz - 1 && x > 0 && x < nx - 1 &&
				 ( ( flags[c - 1] & flags[c + 1] & flags[c - nx] & flags[c + nx] & flags[c - sz] & flags[c + sz] ) &
				   B3V_CELL_SOLID ) != 0u )
			{
				continue;
			}
			int32_t X0 = x == 0 ? -1 : ( ( x - 1 ) >> 1 );
			int32_t X1 = ( x + 1 ) >> 1;
			float sx = ( ( x & 1 ) != 0 ) ? 0.25f : 0.75f;
			float wx[2] = { 1.0f - sx, sx };
			int32_t Xs[2] = { X0, X1 };

			float num = 0.0f;
			float den = 0.0f;
			for ( int32_t kz = 0; kz < 2; ++kz )
			{
				int32_t czIdx = Zs[kz];
				for ( int32_t ky = 0; ky < 2; ++ky )
				{
					int32_t cyIdx = Ys[ky];
					for ( int32_t kx = 0; kx < 2; ++kx )
					{
						int32_t cxIdx = Xs[kx];
						float w = wx[kx] * wy[ky] * wz[kz];
						if ( cxIdx < 0 || cxIdx >= cx || cyIdx < 0 || cyIdx >= cy || czIdx < 0 || czIdx >= cz )
						{
							den += w;
						}
						else
						{
							int32_t C = cxIdx + cx * cyIdx + csz * czIdx;
							if ( ( cFlags[C] & B3V_CELL_SOLID ) == 0u )
							{
								num += w * cP[C];
								den += w;
							}
						}
					}
				}
			}
			if ( den > 0.0f )
			{
				pressure[c] += num / den;
			}
		}
	}
}

static void Project( b3vTurbulence* t, PassContext* context )
{
	RunCellRowPass( t, DivergenceTask, context );
	t->stats.divergenceInitial = DivergenceRms( t );

	if ( t->coarseFlags != NULL && t->def.pressureIterations >= 8 )
	{
		int32_t cycles = 1;
		int32_t smoothIterations = b3vClampInt( t->def.pressureIterations / 6, 1, 4 );
		int32_t coarseIterations = b3vMinInt( 16, t->def.pressureIterations / 2 );
		if ( t->def.pressureIterations >= 25 )
		{
			cycles = b3vMaxInt( 2, 1 + ( t->def.pressureIterations - 1 ) / 12 );
			smoothIterations = 2;
			coarseIterations = 10;
		}
		for ( int32_t cyc = 0; cyc < cycles; ++cyc )
		{
			for ( int32_t s = 0; s < smoothIterations; ++s )
			{
				for ( int32_t color = 0; color < 2; ++color )
				{
					context->color = color;
					RunCellRowPass( t, RelaxTask, context );
				}
			}
			RunCellRowPass( t, FineResidualTask, context );
			b3vRunParallelFor( &t->def.taskSystem, RestrictCoarseTask, t->coarseCells[1] * t->coarseCells[2], 64,
							   context );
			SolveCoarseLevel( t, coarseIterations, 1.45f );
			RunCellRowPass( t, ProlongateTask, context );
			for ( int32_t s = 0; s < smoothIterations; ++s )
			{
				for ( int32_t color = 0; color < 2; ++color )
				{
					context->color = color;
					RunCellRowPass( t, RelaxTask, context );
				}
			}
		}
	}
	else
	{
		for ( int32_t iteration = 0; iteration < t->def.pressureIterations; ++iteration )
		{
			for ( int32_t color = 0; color < 2; ++color )
			{
				context->color = color;
				RunCellRowPass( t, RelaxTask, context );
			}
		}
	}

	RunFaceRowPass( t, GradientTask, context );
	RunCellRowPass( t, DivergenceTask, context );
	t->stats.divergenceResidual = DivergenceRms( t );
	RunCellRowPass( t, OutputTask, context );
}

// Step

static void UpdateGridStats( b3vTurbulence* t )
{
	int32_t solidCells = 0;
	int32_t indoorCells = 0;
	float maxSpeedSq = 0.0f;
	double weightSum = 0.0;
	int32_t nx = t->cells[0];
	int32_t ny = t->cells[1];
	int32_t nz = t->cells[2];
	int32_t sz = nx * ny;
	const uint8_t* flags = t->cellFlags;
	const float* weights = t->injectionWeight;
	const b3Vec3* velocity = t->velocity;
	int32_t c = 0;

	for ( int32_t z = 0; z < nz; ++z )
	{
		bool zBoundary = z == 0 || z + 1 >= nz;
		for ( int32_t y = 0; y < ny; ++y )
		{
			bool yzBoundary = zBoundary || y == 0 || y + 1 >= ny;
			for ( int32_t x = 0; x < nx; ++x, ++c )
			{
				uint8_t f = flags[c];
				solidCells += ( f & B3V_CELL_SOLID ) != 0u ? 1 : 0;
				indoorCells += ( f & B3V_CELL_INDOOR ) != 0u ? 1 : 0;
				weightSum += (double)weights[c];
				if ( ( f & B3V_CELL_SOLID ) == 0u )
				{
					bool enclosed = !yzBoundary && x > 0 && x + 1 < nx &&
									( ( flags[c - 1] & flags[c + 1] & flags[c - nx] & flags[c + nx] & flags[c - sz] &
										flags[c + sz] ) &
									  B3V_CELL_SOLID ) != 0u;
					if ( !enclosed )
					{
						float sq = b3LengthSquared( velocity[c] );
						if ( sq > maxSpeedSq )
						{
							maxSpeedSq = sq;
						}
					}
				}
			}
		}
	}

	t->stats.solidCells = solidCells;
	t->stats.indoorCells = indoorCells;
	t->stats.maxSpeed = sqrtf( maxSpeedSq );
	t->stats.meanInjectionWeight = (float)( weightSum / (double)t->cellCount );
	t->stats.pressureIterations = t->def.pressureIterations;
}

static void Simulate( b3vTurbulence* t, b3Pos focus, float timeStep )
{
	Recenter( t, focus );

	PassContext context = { 0 };
	context.turbulence = t;
	context.timeStep = timeStep;
	context.factor = 1.0f / ( 1.0f + t->def.velocityDamping * timeStep );
	context.invCellSize = 1.0f / t->def.cellSize;
	// The pressure mask normalizes by the atmospheric wind speed. A gridded atmosphere uses its root mean square over
	// the domain (a 9 x 9 x 9 lattice), not one point, which could sit in a calm eye of the field.
	float atmosphereSpeed = b3Length( t->def.globalWind );
	if ( t->hasAtmosphere )
	{
		float sum = 0.0f;
		for ( int32_t k = 0; k < 9; ++k )
		{
			for ( int32_t j = 0; j < 9; ++j )
			{
				for ( int32_t i = 0; i < 9; ++i )
				{
					b3Vec3 g = { (float)t->cells[0] * ( (float)i + 0.5f ) / 9.0f,
								 (float)t->cells[1] * ( (float)j + 0.5f ) / 9.0f,
								 (float)t->cells[2] * ( (float)k + 0.5f ) / 9.0f };
					b3Vec3 a = Atmosphere( t, GridToLocal( t, g ) );
					sum += b3Dot( a, a );
				}
			}
		}
		atmosphereSpeed = sqrtf( sum / 729.0f );
	}
	float windSpeed = b3vMaxFloat( atmosphereSpeed, t->def.minMaskWindSpeed );
	context.invMaskWindSpeed = 1.0f / ( t->def.cellSize * windSpeed );
	if ( t->indoorCount > 0 )
	{
		b3Vec3 iMin = t->indoorBounds[0].lowerBound;
		b3Vec3 iMax = t->indoorBounds[0].upperBound;
		for ( int32_t i = 1; i < t->indoorCount; ++i )
		{
			iMin = b3Min( iMin, t->indoorBounds[i].lowerBound );
			iMax = b3Max( iMax, t->indoorBounds[i].upperBound );
		}
		context.hasIndoor = true;
		context.indoorMin = iMin;
		context.indoorMax = iMax;
	}

	if ( t->def.geometry != NULL )
	{
		context.colliders = b3vGeometry_GetColliders( t->def.geometry, &context.colliderCount );
		b3Vec3 cMin = { FLT_MAX, FLT_MAX, FLT_MAX };
		b3Vec3 cMax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
		bool anyWind = false;
		for ( int32_t i = 0; i < context.colliderCount; ++i )
		{
			const b3vDynamicCollider* col = context.colliders + i;
			if ( ( col->flags & B3V_COLLIDER_OCCLUDES_WIND ) == 0u )
			{
				continue;
			}
			float reach = fabsf( col->halfExtents.x ) + fabsf( col->halfExtents.y ) + fabsf( col->halfExtents.z ) + 0.01f;
			b3Vec3 ext = { reach, reach, reach };
			b3Vec3 lo = b3Sub( col->center, ext );
			b3Vec3 hi = b3Add( col->center, ext );
			cMin = b3Min( cMin, lo );
			cMax = b3Max( cMax, hi );
			anyWind = true;
		}
		context.hasWindColliders = anyWind;
		context.windColliderMin = cMin;
		context.windColliderMax = cMax;
	}

	context.clearSolidVelocity = context.hasWindColliders || t->hadWindColliders;

	uint64_t geomRev = b3vGeometry_GetStaticRevision( t->def.geometry );
	bool staticDirty = !t->hasStaticMask || t->cachedGeometry != t->def.geometry || t->cachedGeomRev != geomRev ||
					   t->cachedIndoorRev != t->indoorRevision || t->cachedOrigin[0] != t->origin[0] ||
					   t->cachedOrigin[1] != t->origin[1] || t->cachedOrigin[2] != t->origin[2];
	if ( staticDirty )
	{
		RunCellRowPass( t, StaticMaskTask, &context );
		t->hasStaticMask = true;
		t->cachedGeometry = t->def.geometry;
		t->cachedGeomRev = geomRev;
		t->cachedIndoorRev = t->indoorRevision;
		memcpy( t->cachedOrigin, t->origin, sizeof( t->cachedOrigin ) );
	}

	RunCellRowPass( t, MaskTask, &context );
	t->hadWindColliders = context.hasWindColliders;
	RunFaceRowPass( t, GlobalWindTask, &context );
	b3vEmitterRegistry_Inject( t->registry, t->faces, t->cellFlags, t->cells, t->origin, t->def.cellSize, t->time,
							   t->def.emitterCoupling * timeStep );

	RunFaceRowPass( t, AdvectTask, &context );
	SwapFaces( t );

	if ( t->def.vorticityStrength != 0.0f )
	{
		RunCellRowPass( t, CellVelocityTask, &context );
		RunCellRowPass( t, CurlTask, &context );
		RunCellRowPass( t, ConfinementForceTask, &context );
		RunFaceRowPass( t, ApplyForceTask, &context );
	}

	RunFaceRowPass( t, DampAndBoundaryTask, &context );
	Project( t, &context );
	UpdateGridStats( t );
}

void b3vTurbulence_Step( b3vTurbulence* turbulence, b3Pos focus, float timeStep )
{
	b3vTurbulence* t = turbulence;
	if ( t == NULL )
	{
		return;
	}

	uint64_t ticks = b3GetTicks();
	float dt = timeStep > 0.0f ? b3vMinFloat( timeStep, t->def.maxTimeStep ) : 0.0f;
	t->time += dt;

	// Ages the emitters and rebuilds their hash. The indoor hash is rebuilt when the volumes change.
	b3vEmitterRegistry_Update( t->registry, dt );

	if ( t->allocated && t->enabled )
	{
		Simulate( t, focus, dt );
	}
	else
	{
		memset( &t->stats, 0, sizeof( t->stats ) );
	}

	t->stats.stepMilliseconds = b3GetMilliseconds( ticks );
}

// Settings and emitters

void b3vTurbulence_SetGlobalWind( b3vTurbulence* turbulence, b3Vec3 wind )
{
	turbulence->def.globalWind = wind;
}

b3Vec3 b3vTurbulence_GetGlobalWind( const b3vTurbulence* turbulence )
{
	return turbulence->def.globalWind;
}

bool b3vTurbulence_SetAtmosphereGrid( b3vTurbulence* turbulence, const b3vAtmosphereGrid* grid )
{
	if ( turbulence == NULL )
	{
		return false;
	}
	turbulence->hasAtmosphere = false;
	memset( &turbulence->atmosphere, 0, sizeof( turbulence->atmosphere ) );
	if ( grid == NULL )
	{
		return true;
	}
	if ( grid->velocity == NULL || grid->countX < 1 || grid->countY < 1 || grid->countZ < 1 ||
		 !( grid->cellSize > 0.0f ) || isfinite( grid->cellSize ) == false ||
		 isfinite( 1.0f / grid->cellSize ) == false || isfinite( grid->origin.x ) == false ||
		 isfinite( grid->origin.y ) == false || isfinite( grid->origin.z ) == false )
	{
		return false;
	}
	turbulence->atmosphere = *grid;
	turbulence->hasAtmosphere = true;
	return true;
}

b3Vec3 b3vTurbulence_SampleAtmosphere( const b3vTurbulence* turbulence, b3Vec3 localPosition )
{
	return Atmosphere( turbulence, localPosition );
}

void b3vTurbulence_EnableSimulation( b3vTurbulence* turbulence, bool flag )
{
	if ( turbulence->allocated == false || turbulence->enabled == flag )
	{
		return;
	}

	turbulence->enabled = flag;

	// The field of a paused simulation is stale, so the next step starts from the fallback wind.
	turbulence->hasOrigin = false;
}

bool b3vTurbulence_IsSimulationEnabled( const b3vTurbulence* turbulence )
{
	return turbulence->enabled;
}

b3vWindEmitterId b3vTurbulence_CreateEmitter( b3vTurbulence* turbulence, const b3vWindEmitterDef* def )
{
	B3V_ASSERT( def != NULL && def->internalValue == B3V_SECRET_COOKIE );
	if ( def == NULL || (int32_t)def->shape < 0 || (int32_t)def->shape >= (int32_t)b3v_windShapeCount ||
		 (int32_t)def->falloff < 0 || (int32_t)def->falloff >= (int32_t)b3v_falloffCurveCount )
	{
		return b3v_nullEmitterId;
	}

	b3vWindEmitter emitter = b3vMakeWindEmitter( turbulence->def.anchor, def );
	return b3vEmitterRegistry_Add( turbulence->registry, &emitter, def->lifetime );
}

void b3vTurbulence_DestroyEmitter( b3vTurbulence* turbulence, b3vWindEmitterId id )
{
	b3vEmitterRegistry_Remove( turbulence->registry, id );
}

bool b3vTurbulence_IsEmitterValid( const b3vTurbulence* turbulence, b3vWindEmitterId id )
{
	return b3vEmitterRegistry_Find( turbulence->registry, id ) != NULL;
}

void b3vTurbulence_SetEmitterTransform( b3vTurbulence* turbulence, b3vWindEmitterId id, b3Pos position, b3Quat rotation )
{
	const b3vWindEmitter* current = b3vEmitterRegistry_Find( turbulence->registry, id );
	if ( current == NULL )
	{
		return;
	}

	b3vWindEmitter emitter = *current;
	emitter.position = b3vToLocal( turbulence->def.anchor, position );
	emitter.rotation = b3NormalizeQuat( rotation );
	b3vEmitterRegistry_Replace( turbulence->registry, id, &emitter );
}

void b3vTurbulence_SetEmitterIntensity( b3vTurbulence* turbulence, b3vWindEmitterId id, float intensity )
{
	const b3vWindEmitter* current = b3vEmitterRegistry_Find( turbulence->registry, id );
	if ( current == NULL )
	{
		return;
	}

	b3vWindEmitter emitter = *current;
	emitter.intensity = intensity;
	b3vEmitterRegistry_Replace( turbulence->registry, id, &emitter );
}

b3vWindEmitter b3vTurbulence_GetEmitter( const b3vTurbulence* turbulence, b3vWindEmitterId id )
{
	b3vWindEmitter emitter;
	memset( &emitter, 0, sizeof( emitter ) );
	const b3vWindEmitter* current = b3vEmitterRegistry_Find( turbulence->registry, id );
	if ( current != NULL )
	{
		emitter = *current;
	}
	return emitter;
}

// Sampling

static bool HasGridData( const b3vTurbulence* t )
{
	return t->allocated && t->enabled && t->hasOrigin;
}

// Index of the grid cell containing p, or -1 outside the grid or without simulation data.
static int32_t FindCell( const b3vTurbulence* t, b3Vec3 p )
{
	if ( HasGridData( t ) == false )
	{
		return -1;
	}

	b3Vec3 g = LocalToGrid( t, p );
	int32_t index[3];
	for ( int32_t i = 0; i < 3; ++i )
	{
		float x = Component( g, i );
		if ( !( x >= 0.0f && x < (float)t->cells[i] ) )
		{
			return -1;
		}
		index[i] = (int32_t)x;
	}
	return CellIndex( t, index[0], index[1], index[2] );
}

// true when the grid coordinates lie within [0, count] on every axis. NaN lies outside.
static bool IsInsideGrid( const b3vTurbulence* t, b3Vec3 g )
{
	for ( int32_t i = 0; i < 3; ++i )
	{
		float x = Component( g, i );
		if ( !( x >= 0.0f && x <= (float)t->cells[i] ) )
		{
			return false;
		}
	}
	return true;
}

// Trilinear sample of the cell-centered velocity at grid coordinates inside the grid. The clamp covers only
// the outer half cell, between the grid face and the first cell center.
static b3Vec3 SampleFluidVelocity( const b3vTurbulence* t, b3Vec3 g, int32_t ownerCell )
{
	int32_t base[3];
	float fraction[3];
	for ( int32_t i = 0; i < 3; ++i )
	{
		float x = b3vClampFloat( Component( g, i ) - 0.5f, 0.0f, (float)( t->cells[i] - 1 ) );
		base[i] = b3vMinInt( (int32_t)x, t->cells[i] - 2 );
		fraction[i] = x - (float)base[i];
	}

	int32_t sy = t->cells[0];
	int32_t sz = sy * t->cells[1];
	int32_t c0 = base[0] + sy * ( base[1] + t->cells[1] * base[2] );
	int32_t corners[8] = { c0, c0 + 1, c0 + sy, c0 + sy + 1, c0 + sz, c0 + sz + 1, c0 + sz + sy, c0 + sz + sy + 1 };
	uint8_t solidAny = 0u;
	const uint8_t* flags = t->cellFlags;
	for ( int32_t k = 0; k < 8; ++k )
	{
		solidAny |= flags[corners[k]];
	}

	if ( ( solidAny & B3V_CELL_SOLID ) == 0u )
	{
		float v[3][8];
		for ( int32_t k = 0; k < 8; ++k )
		{
			b3Vec3 corner = t->velocity[corners[k]];
			v[0][k] = corner.x;
			v[1][k] = corner.y;
			v[2][k] = corner.z;
		}

		b3Vec3 result = { Trilinear( v[0], fraction ), Trilinear( v[1], fraction ), Trilinear( v[2], fraction ) };
		return result;
	}

	b3Vec3 sum = b3Vec3_zero;
	float weightSum = 0.0f;
	for ( int32_t k = 0; k < 8; ++k )
	{
		if ( ( flags[corners[k]] & B3V_CELL_SOLID ) != 0u )
		{
			continue;
		}

		float wx = ( k & 1 ) != 0 ? fraction[0] : 1.0f - fraction[0];
		float wy = ( ( k >> 1 ) & 1 ) != 0 ? fraction[1] : 1.0f - fraction[1];
		float wz = ( ( k >> 2 ) & 1 ) != 0 ? fraction[2] : 1.0f - fraction[2];
		float weight = wx * wy * wz;
		sum = b3MulAdd( sum, weight, t->velocity[corners[k]] );
		weightSum += weight;
	}

	if ( weightSum > 1.0e-6f )
	{
		return b3MulSV( 1.0f / weightSum, sum );
	}
	return t->velocity[ownerCell];
}

static bool IsOpenCell( const b3vTurbulence* t, int32_t cell )
{
	return ( t->cellFlags[cell] & ( B3V_CELL_SOLID | B3V_CELL_INDOOR ) ) == 0u;
}

static b3Vec3 SampleCellVelocity( const b3vTurbulence* t, b3Vec3 g )
{
	int32_t owner[3];
	for ( int32_t i = 0; i < 3; ++i )
	{
		owner[i] = b3vClampInt( (int32_t)floorf( Component( g, i ) ), 0, t->cells[i] - 1 );
	}

	int32_t cell = CellIndex( t, owner[0], owner[1], owner[2] );
	uint32_t flags = t->cellFlags[cell];
	if ( ( flags & B3V_CELL_SOLID ) == 0u )
	{
		return SampleFluidVelocity( t, g, cell );
	}

	if ( ( flags & B3V_CELL_INDOOR ) != 0u )
	{
		return b3Vec3_zero;
	}

	bool collider = ( flags & B3V_CELL_COLLIDER ) != 0u;
	if ( owner[1] + 1 < t->cells[1] )
	{
		int32_t above = CellIndex( t, owner[0], owner[1] + 1, owner[2] );
		if ( IsOpenCell( t, above ) )
		{
			b3Vec3 surface = { g.x, (float)( owner[1] + 1 ) + 0.5f, g.z };
			return SampleFluidVelocity( t, surface, above );
		}
	}

	if ( collider )
	{
		const int32_t offsets[4][2] = { { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 } };
		b3Vec3 sum = b3Vec3_zero;
		int32_t count = 0;
		for ( int32_t i = 0; i < 4; ++i )
		{
			int32_t x = owner[0] + offsets[i][0];
			int32_t z = owner[2] + offsets[i][1];
			if ( x < 0 || x >= t->cells[0] || z < 0 || z >= t->cells[2] )
			{
				continue;
			}

			int32_t neighbor = CellIndex( t, x, owner[1], z );
			if ( IsOpenCell( t, neighbor ) )
			{
				sum = b3Add( sum, t->velocity[neighbor] );
				count += 1;
			}
		}

		if ( count > 0 )
		{
			return b3MulSV( 1.0f / (float)count, sum );
		}

		if ( b3LengthSquared( t->solidVelocity[cell] ) > 1.0e-6f )
		{
			return t->solidVelocity[cell];
		}
	}

	return t->velocity[cell];
}

b3Vec3 b3vTurbulence_SampleWind( const b3vTurbulence* turbulence, b3Vec3 localPosition )
{
	const b3vTurbulence* t = turbulence;
	if ( HasGridData( t ) == false )
	{
		return FallbackWind( t, localPosition );
	}

	b3Vec3 g = LocalToGrid( t, localPosition );
	if ( IsInsideGrid( t, g ) == false )
	{
		return FallbackWind( t, localPosition );
	}

	float depth = FLT_MAX;
	for ( int32_t i = 0; i < 3; ++i )
	{
		float x = Component( g, i );
		depth = b3vMinFloat( depth, b3vMinFloat( x, (float)t->cells[i] - x ) );
	}

	if ( !( depth > 0.0f ) )
	{
		return FallbackWind( t, localPosition );
	}

	b3Vec3 simulated;
	if ( b3vEmitterRegistry_GetAnalyticOnlyCount( t->registry ) == 0 )
	{
		simulated = SampleCellVelocity( t, g );
	}
	else
	{
		float calm = 1.0f;
		b3Vec3 analytic = b3vEmitterRegistry_Evaluate( t->registry, localPosition, t->time, 1.0f, B3V_EMITTER_ANALYTIC_ONLY, NULL,
													   IsOccludedPosition( t, localPosition ), &calm );
		simulated = b3MulAdd( analytic, calm, SampleCellVelocity( t, g ) );
	}

	float blendCells = (float)t->def.blendCells;
	if ( depth >= blendCells )
	{
		return simulated;
	}

	b3Vec3 fallback = FallbackWind( t, localPosition );
	float weight = b3vSmoothstep( 0.0f, blendCells, depth );
	return b3Add( fallback, b3MulSV( weight, b3Sub( simulated, fallback ) ) );
}

void b3vTurbulence_SampleWindBatch( const b3vTurbulence* turbulence, const b3Vec3* localPositions, b3Vec3* winds,
									int32_t count )
{
	for ( int32_t i = 0; i < count; ++i )
	{
		winds[i] = b3vTurbulence_SampleWind( turbulence, localPositions[i] );
	}
}

b3Vec3 b3vTurbulence_SampleFallbackWind( const b3vTurbulence* turbulence, b3Vec3 localPosition )
{
	return FallbackWind( turbulence, localPosition );
}

float b3vTurbulence_SampleInjectionWeight( const b3vTurbulence* turbulence, b3Vec3 localPosition )
{
	int32_t cell = FindCell( turbulence, localPosition );
	return cell >= 0 ? turbulence->injectionWeight[cell] : 1.0f;
}

float b3vTurbulence_SamplePressure( const b3vTurbulence* turbulence, b3Vec3 localPosition )
{
	int32_t cell = FindCell( turbulence, localPosition );
	return cell >= 0 ? turbulence->pressure[cell] : 0.0f;
}

// Views and statistics

b3vTurbulenceBufferView b3vTurbulence_GetBufferView( const b3vTurbulence* turbulence )
{
	const b3vTurbulence* t = turbulence;
	b3vTurbulenceBufferView view;
	memset( &view, 0, sizeof( view ) );

	if ( t->allocated )
	{
		view.velocity = t->velocity;
		view.faceX = t->faces[0];
		view.faceY = t->faces[1];
		view.faceZ = t->faces[2];
		view.pressure = t->pressure;
		view.injectionWeight = t->injectionWeight;
		view.cellFlags = t->cellFlags;
		view.solidVelocity = t->solidVelocity;
		view.occlusion = t->occlusion;
		view.cellCountX = t->cells[0];
		view.cellCountY = t->cells[1];
		view.cellCountZ = t->cells[2];
		view.originCellX = t->origin[0];
		view.originCellY = t->origin[1];
		view.originCellZ = t->origin[2];
	}

	view.cellSize = t->def.cellSize;
	b3vEmitterRegistry_FillView( t->registry, &view );
	view.indoorVolumes = t->indoorVolumes;
	view.indoorVolumeCount = t->indoorCount;
	view.globalWind = t->def.globalWind;
	view.fallbackAttenuation = t->def.fallbackAttenuation;
	view.fallbackRangeScale = t->def.fallbackRangeScale;
	view.time = t->time;
	view.blendCells = t->def.blendCells;
	view.simulationEnabled = t->enabled;
	return view;
}

b3vTurbulenceStats b3vTurbulence_GetStats( const b3vTurbulence* turbulence )
{
	b3vTurbulenceStats stats = turbulence->stats;
	stats.cellCount = turbulence->allocated ? turbulence->cellCount : 0;
	stats.activeEmitters = b3vEmitterRegistry_GetActiveCount( turbulence->registry );
	stats.simulationEnabled = turbulence->enabled;
	stats.byteCount = turbulence->byteCount;
	return stats;
}

b3Pos b3vTurbulence_GetAnchor( const b3vTurbulence* turbulence )
{
	return turbulence->def.anchor;
}

float b3vTurbulence_GetTime( const b3vTurbulence* turbulence )
{
	return turbulence->time;
}

// Debug draw

typedef struct DrawState
{
	const b3vTurbulence* turbulence;
	const b3vDebugDraw* draw;
	b3Vec3 cullCenter;
	int32_t remaining;
} DrawState;

// Claims one primitive when the point is inside the cull sphere and the budget is not spent.
static bool Claim( DrawState* state, b3Vec3 p )
{
	float radius = state->draw->cullRadius;
	if ( state->remaining <= 0 || !( b3LengthSquared( b3Sub( p, state->cullCenter ) ) <= radius * radius ) )
	{
		return false;
	}
	state->remaining -= 1;
	return true;
}

static b3Pos DrawPosition( const DrawState* state, b3Vec3 p )
{
	return b3vToWorld( state->turbulence->def.anchor, p );
}

static uint32_t SpeedColor( float speed )
{
	float s = b3vSaturate( speed / 10.0f );
	uint32_t red = (uint32_t)b3vLerpFloat( 64.0f, 255.0f, s );
	uint32_t green = (uint32_t)b3vLerpFloat( 192.0f, 64.0f, s );
	uint32_t blue = (uint32_t)b3vLerpFloat( 255.0f, 64.0f, s );
	return ( red << 16 ) | ( green << 8 ) | blue;
}

static void DrawCells( DrawState* state )
{
	const b3vTurbulence* t = state->turbulence;
	const b3vDebugDraw* draw = state->draw;
	bool wind = ( draw->flags & B3V_DRAW_WIND_FIELD ) != 0u && draw->drawArrowFcn != NULL;
	bool pressure = ( draw->flags & B3V_DRAW_PRESSURE ) != 0u && draw->drawPointFcn != NULL;
	bool mask = ( draw->flags & B3V_DRAW_INJECTION_MASK ) != 0u && draw->drawPointFcn != NULL;

	if ( HasGridData( t ) == false || ( wind == false && pressure == false && mask == false ) )
	{
		return;
	}

	for ( int32_t c = 0; c < t->cellCount && state->remaining > 0; ++c )
	{
		if ( IsSolidCell( t, c ) )
		{
			continue;
		}

		int32_t index[3];
		CellCoords( t, c, index );
		b3Vec3 center = CellCenter( t, index );

		float speed = b3Length( t->velocity[c] );
		if ( wind && speed > 0.05f && Claim( state, center ) )
		{
			b3Vec3 tip = b3MulAdd( center, 0.25f, t->velocity[c] );
			draw->drawArrowFcn( DrawPosition( state, center ), DrawPosition( state, tip ), SpeedColor( speed ), draw->context );
		}

		float p = t->pressure[c];
		if ( pressure && fabsf( p ) > 1.0e-3f && Claim( state, center ) )
		{
			uint32_t color = p > 0.0f ? 0xFF0000u : 0x00FF00u;
			draw->drawPointFcn( DrawPosition( state, center ), 2.0f + 8.0f * b3vSaturate( fabsf( p ) ), color, draw->context );
		}

		if ( mask && Claim( state, center ) )
		{
			uint32_t gray = (uint32_t)( b3vSaturate( t->injectionWeight[c] ) * 255.0f );
			draw->drawPointFcn( DrawPosition( state, center ), 4.0f, gray * 0x010101u, draw->context );
		}
	}
}

static void DrawSegment( DrawState* state, b3Vec3 a, b3Vec3 b, uint32_t color )
{
	if ( state->draw->drawSegmentFcn != NULL && Claim( state, a ) )
	{
		state->draw->drawSegmentFcn( DrawPosition( state, a ), DrawPosition( state, b ), color, state->draw->context );
	}
}

static void DrawEmitter( DrawState* state, const b3vWindEmitter* emitter )
{
	const uint32_t color = 0xFFFF00u;
	const b3vDebugDraw* draw = state->draw;
	b3vWindShape shape = b3vEmitterShape( emitter );

	if ( shape == b3v_windSphere )
	{
		if ( draw->drawSphereFcn != NULL && Claim( state, emitter->position ) )
		{
			draw->drawSphereFcn( DrawPosition( state, emitter->position ), emitter->radius, color, draw->context );
		}
	}
	else if ( shape == b3v_windCone )
	{
		b3Vec3 tipLocal = { 0.0f, emitter->halfExtents.y, 0.0f };
		b3Vec3 base = b3Add( emitter->position, b3RotateVector( emitter->rotation, tipLocal ) );
		DrawSegment( state, emitter->position, base, color );
		for ( int32_t i = 0; i < 4; ++i )
		{
			float side = ( i & 1 ) != 0 ? -emitter->radius : emitter->radius;
			b3Vec3 rimLocal = { i < 2 ? side : 0.0f, emitter->halfExtents.y, i < 2 ? 0.0f : side };
			b3Vec3 rim = b3Add( emitter->position, b3RotateVector( emitter->rotation, rimLocal ) );
			DrawSegment( state, emitter->position, rim, color );
		}
	}
	else if ( draw->drawBoxFcn != NULL && Claim( state, emitter->position ) )
	{
		b3Vec3 half = emitter->halfExtents;
		if ( shape == b3v_windCylinder )
		{
			half.x = emitter->radius;
			half.z = emitter->radius;
		}
		draw->drawBoxFcn( DrawPosition( state, emitter->position ), emitter->rotation, half, color, draw->context );
	}
}

void b3vTurbulence_Draw( const b3vTurbulence* turbulence, const b3vDebugDraw* draw )
{
	if ( turbulence == NULL || draw == NULL )
	{
		return;
	}

	DrawState state = { turbulence, draw, b3vToLocal( turbulence->def.anchor, draw->cullCenter ), draw->maxPrimitives };
	DrawCells( &state );

	if ( ( draw->flags & B3V_DRAW_EMITTERS ) != 0u )
	{
		b3vTurbulenceBufferView view = b3vTurbulence_GetBufferView( turbulence );
		for ( int32_t slot = 0; slot < view.emitterSlotCount; ++slot )
		{
			if ( ( b3vEmitterFlags( view.emitters + slot ) & B3V_EMITTER_ACTIVE ) != 0u )
			{
				DrawEmitter( &state, view.emitters + slot );
			}
		}
	}

	if ( ( draw->flags & B3V_DRAW_INDOOR_VOLUMES ) != 0u && draw->drawBoxFcn != NULL )
	{
		for ( int32_t i = 0; i < turbulence->indoorCount; ++i )
		{
			const b3vIndoorVolume* volume = turbulence->indoorVolumes + i;
			if ( Claim( &state, volume->center ) )
			{
				draw->drawBoxFcn( DrawPosition( &state, volume->center ), volume->rotation, volume->halfExtents, 0x8040FFu,
								  draw->context );
			}
		}
	}
}
