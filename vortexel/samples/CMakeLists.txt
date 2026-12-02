# SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
# SPDX-License-Identifier: MIT

# Adds Vortexel to the upstream samples target without editing samples/.
# target_sources and target_link_libraries on a target from another directory are valid
# since CMake 3.13 (policy CMP0079), and the root requires 3.22.
# sample_vortexel.cpp is registered with target_sources when the samples module lands.
target_link_libraries(samples PRIVATE box3d_vortexel)
