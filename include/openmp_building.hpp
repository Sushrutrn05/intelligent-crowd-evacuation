#pragma once

#include "building_simulation.hpp"

namespace pcap {

// Advances one building step with the shared device-safe physics. Each OpenMP
// thread owns one output slot and reads only the current state, so the update is
// race-free and matches the sequential reference bit-for-bit.
void step_building_openmp(const BuildingSimulation& simulation,
                          const BuildingState& current, BuildingState& next,
                          int threads);

} // namespace pcap
