# SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
# SPDX-License-Identifier: MIT

set(BOX3D_VORTEXEL_TEST_FILES
	vortexel_test_macros.h
	vortexel_test_helpers.h
	vortexel_test_helpers.c
	vortexel_test_main.c
	test_vortexel_internal.c
	test_vortexel_geometry.c
	test_vortexel_turbulence.c
	test_vortexel_thermal.c
	test_vortexel_physics.c
	test_vortexel_integration.c
)

# Internal utilities are tested directly, which needs the static library (same policy as Box3D tests).
if(BUILD_SHARED_LIBS)
	message(STATUS "Skipping Vortexel unit tests (shared library build)")
	return()
endif()

add_executable(vortexel_test ${BOX3D_VORTEXEL_TEST_FILES})

set_target_properties(vortexel_test PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
)

if(BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(vortexel_test PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

# Tests see the internal header to validate utilities directly.
target_include_directories(vortexel_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(vortexel_test PRIVATE box3d_vortexel box3d)

target_compile_definitions(vortexel_test PRIVATE B3V_TEST_EXTERNAL_MAIN)

if(MSVC AND NOT CMAKE_C_COMPILER_ID STREQUAL "Clang")
	target_compile_options(vortexel_test PRIVATE /Wall /wd4820 /wd5045 /wd4061 /wd4711 /wd4710)
elseif(NOT MSVC)
	target_compile_options(vortexel_test PRIVATE -Wall -Wextra -pedantic -Wmissing-prototypes)
endif()

add_executable(vortexel_bench
	vortexel_test_helpers.h
	vortexel_test_helpers.c
	vortexel_bench.c
)

set_target_properties(vortexel_bench PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
)

if(BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(vortexel_bench PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

target_include_directories(vortexel_bench PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_link_libraries(vortexel_bench PRIVATE box3d_vortexel box3d)

if(MSVC AND NOT CMAKE_C_COMPILER_ID STREQUAL "Clang")
	target_compile_options(vortexel_bench PRIVATE /Wall /wd4820 /wd5045 /wd4061 /wd4711 /wd4710)
elseif(NOT MSVC)
	target_compile_options(vortexel_bench PRIVATE -Wall -Wextra -pedantic -Wmissing-prototypes)
endif()

source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" PREFIX "" FILES ${BOX3D_VORTEXEL_TEST_FILES})
