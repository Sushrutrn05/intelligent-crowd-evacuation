#include "adaptive_config.hpp"
#include "adaptive_output.hpp"
#include "adaptive_simulation.hpp"
#include "building_simulation.hpp"
#include "config.hpp"
#include "simulation.hpp"

#include <chrono>
#include <exception>
#include <iostream>
#include <utility>

int main(int argc, char** argv) {
    if (argc != 5) {
        std::cerr << "Usage: pcap_adaptive_sequential BUILDING.building "
                     "BASE.cfg ADAPTIVE.cfg OUTPUT_PREFIX\n";
        return 2;
    }
    try {
        const auto building = pcap::load_building(argv[1]);
        const auto legacy_config = pcap::load_config(argv[2]);
        const auto config = pcap::make_building_sim_config(legacy_config);
        const auto adaptive = pcap::load_adaptive_config(argv[3]);
        pcap::AdaptiveSimulation simulation(building, config, adaptive);
        auto current = simulation.initialize();
        pcap::AdaptiveState next = current;

        pcap::AdaptiveOutput output(argv[4], simulation);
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
            simulation.step(current, next, step);
            const double step_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            total_ms += step_ms;
            std::swap(current, next);
            completed_steps = step + 1;

            const bool empty = simulation.config().stop_when_empty &&
                               pcap::active_count(current.building.state) == 0;
            record(completed_steps, step_ms, empty || completed_steps == simulation.config().steps);
            if (empty) break;
        }

        output.finish(total_ms);
        const int active = static_cast<int>(pcap::active_count(current.building.state));
        const int total = static_cast<int>(simulation.agent_count());
        const auto metrics = simulation.metrics(current, completed_steps);
        std::cout << "building=" << building.name << " backend=adaptive_sequential"
                  << " strategy=" << pcap::adaptive_strategy_name(adaptive.strategy)
                  << " agents=" << total << " active=" << active
                  << " exited=" << total - active << " steps=" << completed_steps
                  << " reroutes=" << metrics.reroutes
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
