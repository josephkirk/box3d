# SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
# SPDX-License-Identifier: MIT

# Adds the Vortexel sample to the upstream samples target without editing samples/.
# target_sources and target_link_libraries on a target from another directory are valid
# since CMake 3.13 (policy CMP0079), and the root requires 3.22.
target_sources(samples PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/sample_vortexel.cpp)
target_link_libraries(samples PRIVATE box3d_vortexel)
