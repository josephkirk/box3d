// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include <stdbool.h>
#include <stdio.h>

// Same pattern as the Box3D test macros under V-prefixed names. A test function returns 0 on
// success and 1 on failure.

#define VRUN_TEST( T )                                                                                                           \
	do                                                                                                                           \
	{                                                                                                                            \
		int result = T();                                                                                                        \
		if ( result == 1 )                                                                                                       \
		{                                                                                                                        \
			printf( "test failed: " #T "\n" );                                                                                   \
			return 1;                                                                                                            \
		}                                                                                                                        \
		else                                                                                                                     \
		{                                                                                                                        \
			printf( "test passed: " #T "\n" );                                                                                   \
		}                                                                                                                        \
	}                                                                                                                            \
	while ( false )

#define VRUN_SUBTEST( T )                                                                                                        \
	do                                                                                                                           \
	{                                                                                                                            \
		int result = T();                                                                                                        \
		if ( result == 1 )                                                                                                       \
		{                                                                                                                        \
			printf( "  subtest failed: " #T "\n" );                                                                              \
			return 1;                                                                                                            \
		}                                                                                                                        \
		else                                                                                                                     \
		{                                                                                                                        \
			printf( "  subtest passed: " #T "\n" );                                                                              \
		}                                                                                                                        \
	}                                                                                                                            \
	while ( false )

#define VENSURE( C )                                                                                                             \
	do                                                                                                                           \
	{                                                                                                                            \
		if ( ( C ) == false )                                                                                                    \
		{                                                                                                                        \
			printf( "condition false: " #C "\n" );                                                                               \
			return 1;                                                                                                            \
		}                                                                                                                        \
	}                                                                                                                            \
	while ( false )

#define VENSURE_SMALL( C, tol )                                                                                                  \
	do                                                                                                                           \
	{                                                                                                                            \
		if ( ( C ) < -( tol ) || ( tol ) < ( C ) )                                                                               \
		{                                                                                                                        \
			printf( "condition false: abs(" #C ") < %g\n", tol );                                                                \
			return 1;                                                                                                            \
		}                                                                                                                        \
	}                                                                                                                            \
	while ( false )

#define VARRAY_COUNT( A ) (int)( sizeof( A ) / sizeof( A[0] ) )

/// Prevents the compiler from warning about unused variables.
#define VMAYBE_UNUSED( x ) ( (void)( x ) )
