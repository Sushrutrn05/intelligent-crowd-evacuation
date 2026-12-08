#include "building_output.hpp"
#include "building_simulation.hpp"
#include "config.hpp"
#include "openmp_building.hpp"
#include "simulation.hpp"

#include <chrono>
#include <exception>
#include <iostream>
#include <omp.h>
#include <stdexcept>
#include <utility>

int main(int argc, char** argv) {
    if (argc < 4 || argc > 5) {
        std::cerr << "Usage: pcap_building_openmp BUILDING.building CONFIG.cfg "
                     "OUTPUT_PREFIX [THREADS]\n";
        return 2;
    }
    try {
        const int threads = argc == 5 ? std::stoi(argv[4]) : omp_get_max_threads();
        if (threads < 1 || threads > omp_get_num_procs())
            throw std::invalid_argument(
                "thread count must be between 1 and available processors");
        omp_set_dynamic(0);

        const auto building = pcap::load_building(argv[1]);
        const auto legacy_config = pcap::load_config(argv[2]);
        const auto config = pcap::make_building_sim_config(legacy_config);
        pcap::BuildingSimulation simulation(building, config);
        auto current = simulation.initialize();
        pcap::BuildingState next = current;

        pcap::BuildingOutput output(argv[3], simulation, "openmp-building", threads);
        output.record(current, 0, 0.0f, 0.0);

        double total_ms = 0.0;
        int completed_steps = 0;
        for (int step = 1; step <= config.steps; ++step) {
            const auto start = std::chrono::steady_clock::now();
            pcap::step_building_openmp(simulation, current, next, threads);
            const double step_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            total_ms += step_ms;
            std::swap(current, next);
            completed_steps = step;

            const bool empty =
                config.stop_when_empty && pcap::active_count(current.state) == 0;
            output.record(current, step, static_cast<float>(step * config.dt), step_ms,
                          empty || step == config.steps);
            if (empty) break;
        }

        output.finish(total_ms);
        const int active = static_cast<int>(pcap::active_count(current.state));
        const int total = static_cast<int>(simulation.agent_count());
        std::cout << "building=" << building.name << " backend=openmp agents=" << total
                  << " active=" << active << " exited=" << total - active
                  << " steps=" << completed_steps << " threads=" << threads
                  << " total_ms=" << total_ms << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        return 1;
    }
}
