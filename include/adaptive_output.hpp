#pragma once

#include "adaptive_simulation.hpp"

#include <fstream>
#include <string>

namespace pcap {

// Phase 2 CSV output. Uses a new prefix family so Phase 1 files are untouched.
class AdaptiveOutput {
public:
    AdaptiveOutput(const std::string& prefix, const AdaptiveSimulation& simulation,
                   const std::string& backend = "adaptive-sequential",
                   int threads = 1, int block_size = 0,
                   const std::string& device = "");
    void record(const AdaptiveState& state, const AdaptiveStepMetrics& metrics,
                int step, float time, double simulation_ms, bool final_step = false);
    void finish(double total_ms, double kernel_ms = -1.0,
                double transfer_ms = -1.0);

private:
    const AdaptiveSimulation& simulation_;
    std::string prefix_;
    std::string backend_;
    int threads_;
    int block_size_;
    std::string device_;
    int snapshot_interval_;
    int max_steps_;
    std::ofstream snapshots_, summary_, metrics_;
};

} // namespace pcap
