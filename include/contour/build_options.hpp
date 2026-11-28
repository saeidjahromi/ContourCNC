#pragma once
// Compile-time build options set by CMake.

// CONTOUR_SIMULATION_ONLY (CMake option of the same name): this build can only run the
// simulator. Connecting to a real controller is compiled out. It is the default on every
// system other than Windows until that system has been tested at the machine.
#ifndef CONTOUR_SIMULATION_ONLY
#define CONTOUR_SIMULATION_ONLY 0
#endif

namespace contour::build {
inline constexpr bool simulation_only = CONTOUR_SIMULATION_ONLY != 0;
} // namespace contour::build
