#include "building_cuda.hpp"
#include "building_output.hpp"
#include "building_simulation.hpp"
#include "config.hpp"
#include "simulation.hpp"

#include <chrono>
#include <exception>
#include <iostream>
#include <string>
#include <utility>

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
    if (argc < 4 || argc > 5) {
        std::cerr << "Usage: pcap_building_cuda BUILDING.building CONFIG.cfg "
                     "OUTPUT_PREFIX [BLOCK_SIZE=256]\n";
        return 2;
    }
    try {
        const int block_size = argc == 5 ? std::stoi(argv[4]) : 256;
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
        pcap::BuildingSimulation simulation(building, config);
        pcap::BuildingState host = simulation.initialize();

        double setup_transfer_ms = 0.0;
        double step_transfer_ms = 0.0;
        double kernel_ms = 0.0;
        double total_ms = 0.0;

        auto start = std::chrono::steady_clock::now();
        pcap::cuda::BuildingDeviceScene backend(simulation);
        double elapsed = milliseconds(start);
        setup_transfer_ms += elapsed;
        total_ms += elapsed;

        start = std::chrono::steady_clock::now();
        backend.upload(host);
        elapsed = milliseconds(start);
        setup_transfer_ms += elapsed;
        total_ms += elapsed;

        pcap::BuildingOutput output(argv[3], simulation, "cuda-building", 1,
                                    block_size, properties.name);
        output.record(host, 0, 0.0f, 0.0);

        Event kernel_start, kernel_stop;
        int completed_steps = 0;
        bool evacuated = false;
        for (int step = 1; step <= config.steps; ++step) {
            check_cuda(cudaEventRecord(kernel_start.value), "record kernel start");
            backend.step(block_size);
            check_cuda(cudaEventRecord(kernel_stop.value), "record kernel stop");
            check_cuda(cudaEventSynchronize(kernel_stop.value), "synchronize kernel");
            float step_kernel_ms = 0.0f;
            check_cuda(cudaEventElapsedTime(&step_kernel_ms, kernel_start.value,
                                            kernel_stop.value),
                       "measure kernel");
            kernel_ms += step_kernel_ms;

            start = std::chrono::steady_clock::now();
            backend.download(host);
            const double download_ms = milliseconds(start);
            step_transfer_ms += download_ms;
            total_ms += step_kernel_ms + download_ms;

            completed_steps = step;
            evacuated = config.stop_when_empty &&
                        pcap::active_count(host.state) == 0;
            output.record(host, step, static_cast<float>(step * config.dt),
                          step_kernel_ms + download_ms,
                          evacuated || step == config.steps);
            if (evacuated) break;
        }

        const double transfer_ms = setup_transfer_ms + step_transfer_ms;
        const double run_ms = kernel_ms + step_transfer_ms;
        output.finish(total_ms, kernel_ms, transfer_ms);
        const int active = static_cast<int>(pcap::active_count(host.state));
        const int total = static_cast<int>(simulation.agent_count());
        std::cout << "building=" << building.name << " backend=cuda agents=" << total
                  << " active=" << active << " exited=" << total - active
                  << " steps=" << completed_steps << " block=" << block_size
                  << " device=\"" << properties.name << "\""
                  << " total_ms=" << total_ms << " run_ms=" << run_ms
                  << " kernel_ms=" << kernel_ms
                  << " transfer_ms=" << transfer_ms
                  << " setup_ms=" << setup_transfer_ms << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        return 1;
    }
}
