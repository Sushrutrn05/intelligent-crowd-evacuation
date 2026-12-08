#include "adaptive_config.hpp"
#include "adaptive_output.hpp"
#include "adaptive_simulation.hpp"
#include "building_simulation.hpp"
#include "config.hpp"
#include "openmp_adaptive.hpp"
#include "simulation.hpp"

#include <chrono>
#include <exception>
#include <iostream>
#include <omp.h>
#include <stdexcept>
#include <utility>

int main(int argc, char** argv) {
    if (argc < 5 || argc > 6) {
        std::cerr << "Usage: pcap_adaptive_openmp BUILDING.building BASE.cfg "
                     "ADAPTIVE.cfg OUTPUT_PREFIX [THREADS]\n";
        return 2;
    }
    try {
        const int threads = argc == 6 ? std::stoi(argv[5]) : omp_get_max_threads();
        if (threads < 1 || threads > omp_get_num_procs())
            throw std::invalid_argument(
                "thread count must be between 1 and available processors");
        omp_set_dynamic(0);

        const auto building = pcap::load_building(argv[1]);
        const auto legacy_config = pcap::load_config(argv[2]);
        const auto config = pcap::make_building_sim_config(legacy_config);
        const auto adaptive = pcap::load_adaptive_config(argv[3]);
        pcap::AdaptiveSimulation simulation(building, config, adaptive);
        auto current = simulation.initialize();
        pcap::AdaptiveState next = current;

        pcap::AdaptiveOutput output(argv[4], simulation, "adaptive_openmp", threads);
        auto record = [&](int step, double step_ms, bool final_step) {
            const float time = static_cast<float>(step * simulation.config().dt);
            output.record(current, simulation.metrics(current, step), step, time,
                          step_ms, final_step);
        };
        record(0, 0.0, false);

        double total_ms = 0.0;
        int completed_steps = 0;
        for (int step = 0; step < simulation.config().steps; ++step) {
            const auto start = std::chrono::steady_clock::now();
            pcap::step_adaptive_openmp(simulation, current, next, step, threads);
            const double step_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            total_ms += step_ms;
            std::swap(current, next);
            completed_steps = step + 1;

            const bool empty = simulation.config().stop_when_empty &&
                               pcap::active_count(current.building.state) == 0;
            record(completed_steps, step_ms,
                   empty || completed_steps == simulation.config().steps);
            if (empty) break;
        }

        output.finish(total_ms);
        const int active = static_cast<int>(pcap::active_count(current.building.state));
        const int total = static_cast<int>(simulation.agent_count());
        const auto metrics = simulation.metrics(current, completed_steps);
        std::cout << "building=" << building.name << " backend=adaptive_openmp"
                  << " strategy=" << pcap::adaptive_strategy_name(adaptive.strategy)
                  << " agents=" << total << " active=" << active
                  << " exited=" << total - active << " steps=" << completed_steps
                  << " threads=" << threads << " reroutes=" << metrics.reroutes
                  << " unsafe_routes=" << metrics.unsafe_routes
                  << " no_safe_route=" << metrics.no_safe_route
                  << " trapped=" << metrics.trapped
                  << " emergency_fallback=" << metrics.emergency_fallback
                  << " fallback_decisions=" << metrics.fallback_decisions
                  << " avg_exposure=" << metrics.average_hazard_exposure
                  << " avg_evacuation_time=" << metrics.average_evacuation_time
                  << " total_ms=" << total_ms << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        return 1;
    }
}
