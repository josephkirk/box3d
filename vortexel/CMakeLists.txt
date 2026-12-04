# SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
# SPDX-License-Identifier: MIT

option(BOX3D_VORTEXEL_TESTS "Build the Vortexel unit tests" ON)
option(BOX3D_VORTEXEL_SAMPLES "Add the Vortexel samples to the Box3D samples app" ON)

set(BOX3D_VORTEXEL_SOURCE_FILES
	src/vortexel_internal.h
	src/vortexel_internal.c
	src/vortexel_simd.h
	src/vortexel_simd.c
	src/vortexel_simd_avx2.c
	src/vortexel_geometry.c
	src/vortexel_geometry_raster.c
	src/vortexel_turbulence.c
	src/vortexel_wind_emitter.c
	src/vortexel_thermal.c
	src/vortexel_physics.c
	src/vortexel_physics_shapes.c
	src/vortexel_box3d_bridge.c
	src/vortexel_system.c
)

set(BOX3D_VORTEXEL_INCLUDE_FILES
	include/box3d_vortexel/vortexel_base.h
	include/box3d_vortexel/vortexel_types.h
	include/box3d_vortexel/vortexel_geometry.h
	include/box3d_vortexel/vortexel_turbulence.h
	include/box3d_vortexel/vortexel_thermal.h
	include/box3d_vortexel/vortexel_physics.h
	include/box3d_vortexel/vortexel_box3d_bridge.h
	include/box3d_vortexel/vortexel.h
)

add_library(box3d_vortexel ${BOX3D_VORTEXEL_SOURCE_FILES} ${BOX3D_VORTEXEL_INCLUDE_FILES})
add_library(box3d::vortexel ALIAS box3d_vortexel)

target_include_directories(box3d_vortexel
	PUBLIC
		$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
	PRIVATE
		${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(box3d_vortexel PUBLIC box3d)

set_target_properties(box3d_vortexel PROPERTIES
	C_STANDARD 17
	C_STANDARD_REQUIRED YES
	C_EXTENSIONS NO
	C_VISIBILITY_PRESET hidden
	VISIBILITY_INLINES_HIDDEN YES
)

if(BOX3D_COMPILE_WARNING_AS_ERROR)
	set_target_properties(box3d_vortexel PROPERTIES COMPILE_WARNING_AS_ERROR ON)
endif()

if(MSVC)
	if(BUILD_SHARED_LIBS)
		target_compile_definitions(box3d_vortexel INTERFACE BOX3D_VORTEXEL_DLL)
	endif()
	if(CMAKE_C_COMPILER_ID STREQUAL "Clang")
		target_compile_options(box3d_vortexel PRIVATE /W4 -Wmissing-prototypes)
	else()
		target_compile_options(box3d_vortexel PRIVATE /Wall /wd4820 /wd5045 /wd4061 /wd4711 /wd4710)
	endif()
elseif(MINGW OR APPLE OR UNIX)
	target_compile_options(box3d_vortexel PRIVATE -Wall -Wextra -pedantic -Wmissing-prototypes)
endif()

if(BOX3D_DISABLE_SIMD)
	target_compile_definitions(box3d_vortexel PRIVATE BOX3D_DISABLE_SIMD)
elseif(APPLE)
	if((NOT CMAKE_OSX_ARCHITECTURES AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64") OR CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
		set_source_files_properties(src/vortexel_simd_avx2.c PROPERTIES COMPILE_OPTIONS "-mavx2")
	endif()
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "AMD64|x86_64|X64|i[3-6]86|x86")
	if(MSVC)
		if(CMAKE_C_COMPILER_ID STREQUAL "Clang")
			set_source_files_properties(src/vortexel_simd_avx2.c PROPERTIES COMPILE_OPTIONS "-mavx2")
		else()
			set_source_files_properties(src/vortexel_simd_avx2.c PROPERTIES COMPILE_OPTIONS "/arch:AVX2")
		endif()
	else()
		set_source_files_properties(src/vortexel_simd_avx2.c PROPERTIES COMPILE_OPTIONS "-mavx2")
	endif()
endif()

if(UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
	target_link_libraries(box3d_vortexel PUBLIC m)
endif()

source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES ${BOX3D_VORTEXEL_SOURCE_FILES} ${BOX3D_VORTEXEL_INCLUDE_FILES})

if(BOX3D_VORTEXEL_TESTS)
	add_subdirectory(test)
endif()

if(BOX3D_VORTEXEL_SAMPLES AND TARGET samples)
	add_subdirectory(samples)
endif()
