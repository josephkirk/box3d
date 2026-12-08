// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#include "box3d_vortexel/vortexel_physics.h"

#include "vortexel_internal.h"

#include <string.h>

// Unique points b3vWeldVertices remembers on the stack once its output is full.
#define B3V_WELD_EXTRA_POINTS 256

// Largest input b3vWeldVertices can count once both are full. It bounds the stack bit set of kept points.
#define B3V_WELD_MAX_COUNTED_POINTS 65536

static b3vParticleShape MakeShape( b3vParticleShapeType type, int32_t vertexCount )
{
	b3vParticleShape shape;
	memset( &shape, 0, sizeof( shape ) );
	shape.vertexCount = vertexCount;
	shape.type = (uint32_t)type;
	shape.friction = 0.6f;
	shape.restitution = 0.25f;
	shape.windResponse = 0.05f;
	return shape;
}

static b3Vec3 VertexHalfExtents( const b3vParticleShape* shape )
{
	b3Vec3 lower = shape->vertices[0];
	b3Vec3 upper = shape->vertices[0];
	for ( int32_t i = 1; i < shape->vertexCount; ++i )
	{
		lower = b3Min( lower, shape->vertices[i] );
		upper = b3Max( upper, shape->vertices[i] );
	}
	return b3MulSV( 0.5f, b3Sub( upper, lower ) );
}

// Solid box approximation for unit mass.
static b3Vec3 InverseInertia( b3Vec3 e )
{
	float third = 1.0f / 3.0f;
	b3Vec3 inertia = { third * ( e.y * e.y + e.z * e.z ), third * ( e.x * e.x + e.z * e.z ),
					   third * ( e.x * e.x + e.y * e.y ) };
	b3Vec3 inverse = { 1.0f / b3vMaxFloat( inertia.x, 1.0e-6f ), 1.0f / b3vMaxFloat( inertia.y, 1.0e-6f ),
					   1.0f / b3vMaxFloat( inertia.z, 1.0e-6f ) };
	return inverse;
}

// Moves the vertex centroid to the origin, then derives the circumradius and the default inertia.
static void FinishShape( b3vParticleShape* shape )
{
	b3Vec3 sum = b3Vec3_zero;
	for ( int32_t i = 0; i < shape->vertexCount; ++i )
	{
		sum = b3Add( sum, shape->vertices[i] );
	}

	b3Vec3 centroid = b3MulSV( 1.0f / (float)shape->vertexCount, sum );
	float radiusSquared = 0.0f;
	for ( int32_t i = 0; i < shape->vertexCount; ++i )
	{
		shape->vertices[i] = b3Sub( shape->vertices[i], centroid );
		radiusSquared = b3vMaxFloat( radiusSquared, b3LengthSquared( shape->vertices[i] ) );
	}

	shape->circumRadius = sqrtf( radiusSquared );
	shape->invInertia = InverseInertia( VertexHalfExtents( shape ) );
}

b3vParticleShape b3vMakeTetraShape( float circumRadius )
{
	B3V_ASSERT( circumRadius > 0.0f );

	float s = circumRadius / sqrtf( 3.0f );
	b3vParticleShape shape = MakeShape( b3v_particleTetra, 4 );
	shape.vertices[0] = ( b3Vec3 ){ s, s, s };
	shape.vertices[1] = ( b3Vec3 ){ s, -s, -s };
	shape.vertices[2] = ( b3Vec3 ){ -s, s, -s };
	shape.vertices[3] = ( b3Vec3 ){ -s, -s, s };
	FinishShape( &shape );
	shape.inRadius = circumRadius / 3.0f;
	return shape;
}

b3vParticleShape b3vMakeBoxShape( b3Vec3 halfExtents )
{
	B3V_ASSERT( halfExtents.x > 0.0f && halfExtents.y > 0.0f && halfExtents.z > 0.0f );

	b3vParticleShape shape = MakeShape( b3v_particleBox, 8 );
	for ( int32_t k = 0; k < 8; ++k )
	{
		shape.vertices[k].x = ( k & 1 ) != 0 ? halfExtents.x : -halfExtents.x;
		shape.vertices[k].y = ( k & 2 ) != 0 ? halfExtents.y : -halfExtents.y;
		shape.vertices[k].z = ( k & 4 ) != 0 ? halfExtents.z : -halfExtents.z;
	}
	FinishShape( &shape );
	shape.inRadius = b3vMinFloat( halfExtents.x, b3vMinFloat( halfExtents.y, halfExtents.z ) );
	return shape;
}

b3vParticleShape b3vMakeOctahedronShape( float radius )
{
	B3V_ASSERT( radius > 0.0f );

	b3vParticleShape shape = MakeShape( b3v_particleOctahedron, 6 );
	shape.vertices[0] = ( b3Vec3 ){ radius, 0.0f, 0.0f };
	shape.vertices[1] = ( b3Vec3 ){ -radius, 0.0f, 0.0f };
	shape.vertices[2] = ( b3Vec3 ){ 0.0f, radius, 0.0f };
	shape.vertices[3] = ( b3Vec3 ){ 0.0f, -radius, 0.0f };
	shape.vertices[4] = ( b3Vec3 ){ 0.0f, 0.0f, radius };
	shape.vertices[5] = ( b3Vec3 ){ 0.0f, 0.0f, -radius };
	FinishShape( &shape );
	shape.inRadius = radius / sqrtf( 3.0f );
	return shape;
}

b3vParticleShape b3vMakeTriPrismShape( float radius, float halfHeight )
{
	B3V_ASSERT( radius > 0.0f && halfHeight > 0.0f );

	// Angles of 90, 210 and 330 degrees written as constants so no math library rounding is involved.
	float x = 0.866025403784f * radius;
	float z = 0.5f * radius;

	b3vParticleShape shape = MakeShape( b3v_particleTriPrism, 6 );
	for ( int32_t layer = 0; layer < 2; ++layer )
	{
		float y = layer == 0 ? -halfHeight : halfHeight;
		shape.vertices[3 * layer + 0] = ( b3Vec3 ){ 0.0f, y, radius };
		shape.vertices[3 * layer + 1] = ( b3Vec3 ){ -x, y, -z };
		shape.vertices[3 * layer + 2] = ( b3Vec3 ){ x, y, -z };
	}
	FinishShape( &shape );
	shape.inRadius = b3vMinFloat( 0.5f * radius, halfHeight );
	return shape;
}

b3vParticleShape b3vMakeLeafQuadShape( float halfWidth, float halfLength, float halfThickness )
{
	B3V_ASSERT( halfWidth > 0.0f && halfLength > 0.0f && halfThickness > 0.0f );

	b3vParticleShape shape = MakeShape( b3v_particleLeafQuad, 4 );
	shape.vertices[0] = ( b3Vec3 ){ -halfWidth, 0.0f, -halfLength };
	shape.vertices[1] = ( b3Vec3 ){ halfWidth, 0.0f, -halfLength };
	shape.vertices[2] = ( b3Vec3 ){ -halfWidth, 0.0f, halfLength };
	shape.vertices[3] = ( b3Vec3 ){ halfWidth, 0.0f, halfLength };
	FinishShape( &shape );
	shape.inRadius = halfThickness;
	shape.friction = 0.8f;
	shape.restitution = 0.05f;
	shape.windResponse = 4.0f;
	shape.flags = B3V_SHAPE_THIN;

	// A floor on the flat axis keeps the inverse inertia of the thin plate bounded.
	float thickness = b3vMaxFloat( halfThickness, 0.05f * b3vMaxFloat( halfWidth, halfLength ) );
	shape.invInertia = InverseInertia( ( b3Vec3 ){ halfWidth, thickness, halfLength } );
	return shape;
}

b3vParticleShape b3vMakeRockShape( float radius, uint32_t seed )
{
	B3V_ASSERT( radius > 0.0f );

	// Unit icosahedron: a = 1 / sqrt(1 + phi^2) and b = phi * a.
	const float a = 0.525731112119f;
	const float b = 0.850650808352f;
	const b3Vec3 directions[12] = {
		{ -a, b, 0.0f }, { a, b, 0.0f }, { -a, -b, 0.0f }, { a, -b, 0.0f }, { 0.0f, -a, b }, { 0.0f, a, b },
		{ 0.0f, -a, -b }, { 0.0f, a, -b }, { b, 0.0f, -a }, { b, 0.0f, a }, { -b, 0.0f, -a }, { -b, 0.0f, a },
	};

	b3vRandom random = b3vMakeRandom( seed, 7 );
	b3vParticleShape shape = MakeShape( b3v_particleRock, 12 );
	for ( int32_t i = 0; i < 12; ++i )
	{
		float scale = radius * b3vRandomRange( &random, 0.75f, 1.0f );
		shape.vertices[i] = b3MulSV( scale, directions[i] );
	}
	FinishShape( &shape );
	shape.inRadius = 0.75f * radius * 0.7947f;
	shape.friction = 0.7f;
	shape.restitution = 0.2f;
	shape.windResponse = 0.03f;
	return shape;
}

b3vParticleShape b3vMakeSphereShape( float radius )
{
	B3V_ASSERT( radius > 0.0f );

	b3vParticleShape shape = MakeShape( b3v_particleSphere, 0 );
	shape.circumRadius = radius;
	shape.inRadius = radius;
	float inverse = 5.0f / ( 2.0f * radius * radius );
	shape.invInertia = ( b3Vec3 ){ inverse, inverse, inverse };
	return shape;
}

b3vParticleShape b3vMakeCapsuleShape( float radius, float halfHeight )
{
	B3V_ASSERT( radius > 0.0f && halfHeight > 0.0f );

	b3vParticleShape shape = MakeShape( b3v_particleCapsule, 2 );
	shape.vertices[0] = ( b3Vec3 ){ 0.0f, -halfHeight, 0.0f };
	shape.vertices[1] = ( b3Vec3 ){ 0.0f, halfHeight, 0.0f };
	shape.circumRadius = halfHeight + radius;
	shape.inRadius = radius;

	float length = 2.0f * halfHeight;
	float cylinder = length / ( length + ( 4.0f / 3.0f ) * radius );
	float caps = 1.0f - cylinder;
	float r2 = radius * radius;
	float axial = cylinder * 0.5f * r2 + caps * 0.4f * r2;
	float transverse = cylinder * ( 0.25f * r2 + length * length / 12.0f ) +
					   caps * ( 0.4f * r2 + 0.25f * length * length + 0.375f * length * radius );
	shape.invInertia = ( b3Vec3 ){ 1.0f / transverse, 1.0f / axial, 1.0f / transverse };
	return shape;
}

static bool HasNearbyPoint( const b3Vec3* kept, int32_t keptCount, b3Vec3 point, float epsSquared )
{
	for ( int32_t i = 0; i < keptCount; ++i )
	{
		if ( b3DistanceSquared( point, kept[i] ) <= epsSquared )
		{
			return true;
		}
	}
	return false;
}

// Unique count of at most B3V_WELD_MAX_COUNTED_POINTS points, remembering the kept points in a stack bit set.
static int32_t CountUniquePoints( const b3Vec3* points, int32_t count, float epsSquared )
{
	uint64_t keptBits[B3V_WELD_MAX_COUNTED_POINTS / 64];
	memset( keptBits, 0, (size_t)( ( count + 63 ) / 64 ) * sizeof( uint64_t ) );

	int32_t uniqueCount = 0;
	for ( int32_t i = 0; i < count; ++i )
	{
		bool duplicate = false;
		for ( int32_t j = 0; j < i && duplicate == false; ++j )
		{
			bool kept = ( keptBits[j >> 6] & ( (uint64_t)1 << ( j & 63 ) ) ) != 0;
			duplicate = kept && b3DistanceSquared( points[i], points[j] ) <= epsSquared;
		}

		if ( duplicate )
		{
			continue;
		}

		keptBits[i >> 6] |= (uint64_t)1 << ( i & 63 );
		uniqueCount += 1;
	}

	return uniqueCount;
}

int32_t b3vWeldVertices( const b3Vec3* points, int32_t count, float weldEps, b3Vec3* welded, int32_t capacity )
{
	if ( points == NULL || count <= 0 )
	{
		return 0;
	}

	// The kept points fill the output first and then the stack buffer, which serves any input size.
	b3Vec3 extra[B3V_WELD_EXTRA_POINTS];
	int32_t outputCapacity = welded != NULL ? b3vMaxInt( capacity, 0 ) : 0;
	int32_t outputCount = 0;
	int32_t extraCount = 0;
	float epsSquared = weldEps * weldEps;
	for ( int32_t i = 0; i < count; ++i )
	{
		if ( HasNearbyPoint( welded, outputCount, points[i], epsSquared ) ||
			 HasNearbyPoint( extra, extraCount, points[i], epsSquared ) )
		{
			continue;
		}

		if ( outputCount < outputCapacity )
		{
			welded[outputCount] = points[i];
			outputCount += 1;
		}
		else if ( extraCount < B3V_WELD_EXTRA_POINTS )
		{
			extra[extraCount] = points[i];
			extraCount += 1;
		}
		else if ( count <= B3V_WELD_MAX_COUNTED_POINTS )
		{
			// The output is complete. Only the total remains.
			return CountUniquePoints( points, count, epsSquared );
		}
		else
		{
			b3vLog( "b3vWeldVertices: cannot count the unique vertices of %d points", count );
			return -1;
		}
	}

	return outputCount + extraCount;
}

bool b3vMakeCustomShape( const b3Vec3* points, int32_t count, float weldEps, float inRadiusOverride, b3vParticleShape* shape )
{
	if ( points == NULL || shape == NULL || count < 4 || !( weldEps >= 0.0f ) )
	{
		return false;
	}

	// Points are welded as they stream in, so the input size is not limited.
	b3Vec3 welded[B3V_MAX_PARTICLE_VERTICES];
	int32_t uniqueCount = 0;
	float epsSquared = weldEps * weldEps;
	for ( int32_t i = 0; i < count; ++i )
	{
		b3Vec3 point = points[i];
		if ( !isfinite( point.x ) || !isfinite( point.y ) || !isfinite( point.z ) )
		{
			return false;
		}

		bool duplicate = false;
		for ( int32_t j = 0; j < uniqueCount && duplicate == false; ++j )
		{
			duplicate = b3DistanceSquared( point, welded[j] ) <= epsSquared;
		}

		if ( duplicate )
		{
			continue;
		}

		if ( uniqueCount == B3V_MAX_PARTICLE_VERTICES )
		{
			return false;
		}

		welded[uniqueCount] = point;
		uniqueCount += 1;
	}

	if ( uniqueCount < 4 )
	{
		return false;
	}

	b3vParticleShape result = MakeShape( b3v_particleCustom, uniqueCount );
	memcpy( result.vertices, welded, (size_t)uniqueCount * sizeof( b3Vec3 ) );
	FinishShape( &result );

	if ( inRadiusOverride > 0.0f )
	{
		result.inRadius = inRadiusOverride;
	}
	else
	{
		b3Vec3 e = VertexHalfExtents( &result );
		result.inRadius = 0.75f * b3vMinFloat( e.x, b3vMinFloat( e.y, e.z ) );
	}

	*shape = result;
	return true;
}
