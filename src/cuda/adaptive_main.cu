#include "adaptive_config.hpp"
#include "adaptive_cuda.hpp"
#include "adaptive_output.hpp"
#include "adaptive_simulation.hpp"
#include "building_simulation.hpp"
#include "config.hpp"
#include "simulation.hpp"

#include <chrono>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
struct Event {
    cudaEvent_t value = nullptr;
    Event() {
        const cudaError_t error = cudaEventCreate(&value);
        if (error != cudaSuccess)
            throw std::runtime_error(std::string("create CUDA event: ") +
                                     cudaGetErrorString(error));
    }
    ~Event() { if (value) cudaEventDestroy(value); }
};
double milliseconds(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now() - start).count();
}
void check_cuda(cudaError_t error, const char* context) {
    if (error != cudaSuccess)
        throw std::runtime_error(std::string(context) + ": " +
                                 cudaGetErrorString(error));
}
} // namespace

int main(int argc, char** argv) {
    if (argc < 5 || argc > 6) {
        std::cerr << "Usage: pcap_adaptive_cuda BUILDING.building BASE.cfg "
                     "ADAPTIVE.cfg OUTPUT_PREFIX [BLOCK_SIZE=256]\n";
        return 2;
    }
    try {
        const int block_size = argc == 6 ? std::stoi(argv[5]) : 256;
        int device = 0;
        check_cuda(cudaGetDevice(&device), "find CUDA device");
        cudaDeviceProp properties{};
        check_cuda(cudaGetDeviceProperties(&properties, device),
                   "get CUDA device properties");
        if (block_size <= 0 || block_size > properties.maxThreadsPerBlock)
            throw std::invalid_argument("block size exceeds device limit");

        const auto building = pcap::load_building(argv[1]);
        const auto legacy_config = pcap::load_config(argv[2]);
        const auto config = pcap::make_building_sim_config(legacy_config);
        const auto adaptive = pcap::load_adaptive_config(argv[3]);
        pcap::AdaptiveSimulation simulation(building, config, adaptive);
        pcap::AdaptiveState host = simulation.initialize();

        double setup_transfer_ms = 0.0;
        double step_transfer_ms = 0.0;
        double controller_ms = 0.0;
        double kernel_ms = 0.0;
        double total_ms = 0.0;

        auto start = std::chrono::steady_clock::now();
        pcap::cuda::AdaptiveDeviceScene backend(simulation);
        double elapsed = milliseconds(start);
        setup_transfer_ms += elapsed;
        total_ms += elapsed;

        start = std::chrono::steady_clock::now();
        backend.upload(host);
        elapsed = milliseconds(start);
        setup_transfer_ms += elapsed;
        total_ms += elapsed;

        pcap::AdaptiveOutput output(argv[4], simulation, "adaptive_cuda", 1,
                                    block_size, properties.name);
        auto record = [&](int step, double step_ms, bool final_step) {
            const float time = static_cast<float>(step * simulation.config().dt);
            output.record(host, simulation.metrics(host, step), step, time, step_ms,
                          final_step);
        };
        record(0, 0.0, false);

        Event kernel_start, kernel_stop;
        int completed_steps = 0;
        bool evacuated = false;
        for (int step = 0; step < simulation.config().steps; ++step) {
            start = std::chrono::steady_clock::now();
            simulation.apply_controller(host, step);
            backend.upload_controller(host);
            const double control_ms = milliseconds(start);
            controller_ms += control_ms;

            check_cuda(cudaEventRecord(kernel_start.value), "record kernel start");
            backend.step(step, block_size);
            check_cuda(cudaEventRecord(kernel_stop.value), "record kernel stop");
            check_cuda(cudaEventSynchronize(kernel_stop.value), "synchronize kernel");
            float step_kernel_ms = 0.0f;
            check_cuda(cudaEventElapsedTime(&step_kernel_ms, kernel_start.value,
                                            kernel_stop.value), "measure kernel");
            kernel_ms += step_kernel_ms;

            start = std::chrono::steady_clock::now();
            backend.download(host);
            const double download_ms = milliseconds(start);
            step_transfer_ms += download_ms;
            total_ms += control_ms + step_kernel_ms + download_ms;
            completed_steps = step + 1;
            evacuated = simulation.config().stop_when_empty &&
                        pcap::active_count(host.building.state) == 0;
            record(completed_steps, control_ms + step_kernel_ms + download_ms,
                   evacuated || completed_steps == simulation.config().steps);
            if (evacuated) break;
        }

        const double transfer_ms = setup_transfer_ms + step_transfer_ms;
        const double run_ms = kernel_ms + controller_ms + step_transfer_ms;
        output.finish(total_ms, kernel_ms, transfer_ms);
        const int active = static_cast<int>(pcap::active_count(host.building.state));
        const int total = static_cast<int>(simulation.agent_count());
        const auto metrics = simulation.metrics(host, completed_steps);
        std::cout << "building=" << building.name << " backend=adaptive_cuda"
                  << " strategy=" << pcap::adaptive_strategy_name(adaptive.strategy)
                  << " agents=" << total << " active=" << active
                  << " exited=" << total - active << " steps=" << completed_steps
                  << " block=" << block_size << " device=\"" << properties.name << '"'
                  << " reroutes=" << metrics.reroutes
                  << " unsafe_routes=" << metrics.unsafe_routes
                  << " no_safe_route=" << metrics.no_safe_route
                  << " trapped=" << metrics.trapped
                  << " emergency_fallback=" << metrics.emergency_fallback
                  << " fallback_decisions=" << metrics.fallback_decisions
                  << " avg_exposure=" << metrics.average_hazard_exposure
                  << " avg_evacuation_time=" << metrics.average_evacuation_time
                  << " total_ms=" << total_ms << " run_ms=" << run_ms
                  << " kernel_ms=" << kernel_ms << " transfer_ms=" << transfer_ms
                  << " controller_ms=" << controller_ms
                  << " setup_ms=" << setup_transfer_ms << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        return 1;
    }
}
