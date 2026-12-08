#include "adaptive_config.hpp"
#include "adaptive_cuda.hpp"
#include "adaptive_simulation.hpp"
#include "simulation.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <cassert>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace {

const char* kThreeRoom =
    "name = three_room\n"
    "bounds = 0,0,30,10\n"
    "room = west,West room,0,0,10,10\n"
    "corridor = spine,Central corridor,10,0,20,10\n"
    "room = east,East room,20,0,30,10\n"
    "wall = 0,0,30,0\n"
    "wall = 0,10,14,10\n"
    "wall = 16,10,30,10\n"
    "wall = 0,0,0,10\n"
    "wall = 30,0,30,4\n"
    "wall = 30,6,30,10\n"
    "wall = 10,0,10,4\n"
    "wall = 10,6,10,10\n"
    "wall = 20,0,20,4\n"
    "wall = 20,6,20,10\n"
    "door = west_door,West door,10,4,10,6\n"
    "door = east_door,East door,20,4,20,6\n"
    "exit = main,Main exit,30,4,30,6,1,0\n"
    "exit = service,Service exit,14,10,16,10,0,1\n"
    "spawn = west,20,1,1,9,9\n"
    "spawn = spine,10,11,1,19,9\n"
    "spawn = east,10,21,1,29,9\n"
    "obstacle = 2,8,0.5\n";

pcap::Building parse_text(const char* text) {
    std::istringstream in(text);
    return pcap::parse_building(in, "test");
}

pcap::BuildingSimConfig base_config() {
    pcap::BuildingSimConfig config;
    config.steps = 120;
    config.snapshot_interval = 1;
    config.dt = 0.02f;
    config.radius = 0.22f;
    config.preferred_speed = 1.3f;
    config.max_speed = 2.5f;
    config.mass = 80.0f;
    config.relaxation_time = 0.5f;
    config.interaction_strength = 200.0f;
    config.interaction_range = 0.35f;
    config.body_stiffness = 1200.0f;
    config.interaction_cutoff = 2.0f;
    config.wall_strength = 200.0f;
    config.wall_range = 0.25f;
    return config;
}

pcap::AdaptiveConfig adaptive_config() {
    pcap::AdaptiveConfig a;
    a.strategy = pcap::AdaptiveStrategy::CongestionAware;
    a.recalculation_interval = 10;
    a.distance_weight = 1.0f;
    a.congestion_weight = 1.0f;
    a.queue_weight = 0.8f;
    a.density_weight = 0.5f;
    a.reroute_margin = 0.1f;
    a.hysteresis_seconds = 0.5f;
    a.exit_queue_radius = 3.0f;
    a.corridor_density_radius = 3.0f;
    a.congestion_capacity = 3.0f;
    return a;
}

void test_cuda_matches_sequential() {
    auto building = parse_text(kThreeRoom);
    pcap::AdaptiveSimulation sim(building, base_config(), adaptive_config());
    auto seq = sim.initialize();
    auto seq_next = seq;
    auto cuda_state = seq;

    pcap::cuda::AdaptiveDeviceScene device(sim);
    device.upload(cuda_state);

    for (int step = 0; step < 120; ++step) {
        sim.step(seq, seq_next, step);
        seq = seq_next;

        sim.apply_controller(cuda_state, step);
        device.upload_controller(cuda_state);
        device.step(step, 256);
        device.download(cuda_state);

        for (std::size_t i = 0; i < seq.building.state.size(); ++i) {
            assert(seq.building.state.active[i] == cuda_state.building.state.active[i]);
            assert(seq.building.room[i] == cuda_state.building.room[i]);
            assert(seq.building.route_index[i] == cuda_state.building.route_index[i]);
            assert(seq.target_exit[i] == cuda_state.target_exit[i]);
            assert(seq.no_safe_route[i] == cuda_state.no_safe_route[i]);
            assert(seq.emergency_fallback[i] == cuda_state.emergency_fallback[i]);
            assert(seq.trapped[i] == cuda_state.trapped[i]);
            assert(seq.fallback_count[i] == cuda_state.fallback_count[i]);
            assert(std::fabs(seq.building.state.x[i] - cuda_state.building.state.x[i]) < 1e-3f);
            assert(std::fabs(seq.building.state.y[i] - cuda_state.building.state.y[i]) < 1e-3f);
        }
    }

    // The new classification fields are host-owned controller decisions. They
    // are not part of the device physics arrays, so a device round trip must
    // leave them intact rather than silently clearing them.
    if (!cuda_state.no_safe_route.empty()) {
        cuda_state.no_safe_route[0] = 1;
        cuda_state.emergency_fallback[0] = 1;
        cuda_state.trapped[0] = 1;
        cuda_state.fallback_count[0] = 2;
        device.download(cuda_state);
        assert(cuda_state.no_safe_route[0] == 1);
        assert(cuda_state.emergency_fallback[0] == 1);
        assert(cuda_state.trapped[0] == 1);
        assert(cuda_state.fallback_count[0] == 2);
    }
}

} // namespace

int main() {
    test_cuda_matches_sequential();
    std::cout << "adaptive CUDA tests passed\n";
    return 0;
}
