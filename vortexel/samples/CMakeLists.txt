# SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
# SPDX-License-Identifier: MIT

# Adds Vortexel to the upstream samples target without editing samples/.
# target_sources and target_link_libraries on a target from another directory are valid
# since CMake 3.13 (policy CMP0079), and the root requires 3.22.
target_link_libraries(samples PRIVATE box3d_vortexel)
target_sources(samples PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/sample_vortexel.cpp
	${CMAKE_CURRENT_SOURCE_DIR}/sample_vortexel_sky_vessel.cpp
	${CMAKE_CURRENT_SOURCE_DIR}/sample_vortexel_storm_sailer.cpp
	${CMAKE_CURRENT_SOURCE_DIR}/storm_sailer_air.cpp
	${CMAKE_CURRENT_SOURCE_DIR}/storm_sailer_sim.cpp)
