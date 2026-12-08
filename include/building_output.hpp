#pragma once

#include "building_simulation.hpp"

#include <fstream>
#include <string>

namespace pcap {

// CSV output for the building simulation. Uses a separate format from the
// legacy single-room Output class so existing result files stay untouched.
class BuildingOutput {
public:
    BuildingOutput(const std::string& prefix, const BuildingSimulation& simulation,
                   const std::string& backend = "sequential-building",
                   int threads = 1, int block_size = 0,
                   const std::string& device = "");
    void record(const BuildingState& state, int step, float time,
                double simulation_ms, bool final_step = false);
    void finish(double total_ms, double kernel_ms = -1.0,
                double transfer_ms = -1.0);

private:
    const BuildingSimulation& simulation_;
    std::string prefix_;
    std::string backend_;
    int threads_;
    int block_size_;
    std::string device_;
    int snapshot_interval_;
    int max_steps_;
    std::ofstream snapshots_, summary_;
};

} // namespace pcap
