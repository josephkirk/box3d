// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_geometry.h"
#include "box3d_vortexel/vortexel_physics.h"
#include "box3d_vortexel/vortexel_thermal.h"
#include "box3d_vortexel/vortexel_turbulence.h"
#include "vortexel_test_macros.h"

#define DEFAULT_MEMORY_LIMIT ( (int64_t)100 * 1024 * 1024 )

int TestVortexelInternal( void );
int VortexelGeometryTest( void );
int VortexelTurbulenceTest( void );
int VortexelThermalTest( void );
int VortexelPhysicsTest( void );
int VortexelIntegrationTest( void );

static int ReportModule( const char* name, int64_t before, int64_t computed, int64_t* total )
{
	int64_t delta = b3vGetByteCount() - before;
	printf( "    %-10s live %lld bytes, computed %lld bytes\n", name, (long long)delta, (long long)computed );
	VENSURE( delta == computed );
	*total += delta;
	return 0;
}

static int DefaultMemoryBudgetTest( void )
{
	VENSURE( b3vGetByteCount() == 0 );
	int64_t total = 0;

	b3vGeometryDef geometryDef = b3vDefaultGeometryDef();
	int64_t before = b3vGetByteCount();
	b3vGeometry* geometry = b3vGeometry_Create( &geometryDef );
	VENSURE( geometry != NULL );
	VENSURE( ReportModule( "geometry", before, b3vComputeGeometryMemory( &geometryDef ), &total ) == 0 );

	b3vTurbulenceDef turbulenceDef = b3vDefaultTurbulenceDef();
	turbulenceDef.geometry = geometry;
	before = b3vGetByteCount();
	b3vTurbulence* turbulence = b3vTurbulence_Create( &turbulenceDef );
	VENSURE( turbulence != NULL );
	VENSURE( ReportModule( "turbulence", before, b3vComputeTurbulenceMemory( &turbulenceDef ), &total ) == 0 );

	b3vThermalDef thermalDef = b3vDefaultThermalDef();
	thermalDef.turbulence = turbulence;
	before = b3vGetByteCount();
	b3vThermal* thermal = b3vThermal_Create( &thermalDef );
	VENSURE( thermal != NULL );
	VENSURE( ReportModule( "thermal", before, b3vComputeThermalMemory( &thermalDef ), &total ) == 0 );

	b3vPhysicsDef physicsDef = b3vDefaultPhysicsDef();
	physicsDef.geometry = geometry;
	physicsDef.turbulence = turbulence;
	before = b3vGetByteCount();
	b3vPhysics* physics = b3vPhysics_Create( &physicsDef );
	VENSURE( physics != NULL );
	VENSURE( ReportModule( "physics", before, b3vComputePhysicsMemory( &physicsDef ), &total ) == 0 );

	printf( "    %-10s live %lld bytes (%.2f MiB), limit %lld bytes\n", "total", (long long)total,
			(double)total / ( 1024.0 * 1024.0 ), (long long)DEFAULT_MEMORY_LIMIT );
	VENSURE( total == b3vGetByteCount() );
	VENSURE( total < DEFAULT_MEMORY_LIMIT );

	b3vPhysics_Destroy( physics );
	b3vThermal_Destroy( thermal );
	b3vTurbulence_Destroy( turbulence );
	b3vGeometry_Destroy( geometry );
	VENSURE( b3vGetByteCount() == 0 );
	return 0;
}

int main( void )
{
	VRUN_TEST( TestVortexelInternal );
	VRUN_TEST( VortexelGeometryTest );
	VRUN_TEST( VortexelTurbulenceTest );
	VRUN_TEST( VortexelThermalTest );
	VRUN_TEST( VortexelPhysicsTest );
	VRUN_TEST( DefaultMemoryBudgetTest );
	VRUN_TEST( VortexelIntegrationTest );
	printf( "vortexel_test passed, byte count %lld\n", (long long)b3vGetByteCount() );
	return 0;
}
