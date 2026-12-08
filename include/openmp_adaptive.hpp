#pragma once

#include "adaptive_simulation.hpp"

namespace pcap {

// Parallel adaptive building step. The host applies the shared controller first,
// then each OpenMP thread runs the same device-safe adaptive physics update with
// exclusive ownership of its output slot.
void step_adaptive_openmp(const AdaptiveSimulation& simulation,
                          const AdaptiveState& current, AdaptiveState& next,
                          int step, int threads);

} // namespace pcap
