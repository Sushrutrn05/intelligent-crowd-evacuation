#include "adaptive_config.hpp"
#include "adaptive_simulation.hpp"
#include "openmp_adaptive.hpp"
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

void assert_same(const pcap::AdaptiveState& a, const pcap::AdaptiveState& b) {
    assert(a.building.state.size() == b.building.state.size());
    assert(a.unsafe_route.size() == b.unsafe_route.size());
    assert(a.no_safe_route.size() == b.no_safe_route.size());
    assert(a.emergency_fallback.size() == b.emergency_fallback.size());
    assert(a.trapped.size() == b.trapped.size());
    assert(a.fallback_count.size() == b.fallback_count.size());
    for (std::size_t i = 0; i < a.building.state.size(); ++i) {
        assert(a.building.state.x[i] == b.building.state.x[i]);
        assert(a.building.state.y[i] == b.building.state.y[i]);
        assert(a.building.state.vx[i] == b.building.state.vx[i]);
        assert(a.building.state.vy[i] == b.building.state.vy[i]);
        assert(a.building.state.active[i] == b.building.state.active[i]);
        assert(a.building.room[i] == b.building.room[i]);
        assert(a.building.route_index[i] == b.building.route_index[i]);
        assert(a.target_exit[i] == b.target_exit[i]);
        assert(a.agent_route_offset[i] == b.agent_route_offset[i]);
        assert(a.agent_route_count[i] == b.agent_route_count[i]);
        assert(a.exit_used[i] == b.exit_used[i]);
        assert(a.unsafe_route[i] == b.unsafe_route[i]);
        assert(a.no_safe_route[i] == b.no_safe_route[i]);
        assert(a.emergency_fallback[i] == b.emergency_fallback[i]);
        assert(a.trapped[i] == b.trapped[i]);
        assert(a.reroute_count[i] == b.reroute_count[i]);
        assert(a.fallback_count[i] == b.fallback_count[i]);
        assert(std::fabs(a.evacuation_time[i] - b.evacuation_time[i]) < 1e-5f);
        assert(std::fabs(a.last_reroute_time[i] - b.last_reroute_time[i]) < 1e-5f);
        assert(std::fabs(a.distance_traveled[i] - b.distance_traveled[i]) < 1e-5f);
        assert(std::fabs(a.hazard_exposure[i] - b.hazard_exposure[i]) < 1e-5f);
        assert(std::fabs(a.hazard_exposure_seconds[i] - b.hazard_exposure_seconds[i]) <
               1e-5f);
    }
}

void run_comparison(const pcap::AdaptiveConfig& adaptive) {
    auto building = parse_text(kThreeRoom);
    pcap::AdaptiveSimulation sim(building, base_config(), adaptive);
    auto seq = sim.initialize();
    auto omp = seq;
    auto seq_next = seq;
    auto omp_next = omp;
    for (int step = 0; step < 120; ++step) {
        sim.step(seq, seq_next, step);
        pcap::step_adaptive_openmp(sim, omp, omp_next, step, 4);
        assert_same(seq_next, omp_next);
        seq = seq_next;
        omp = omp_next;
    }
    const auto seq_metrics = sim.metrics(seq, 120);
    const auto omp_metrics = sim.metrics(omp, 120);
    assert(seq_metrics.active == omp_metrics.active);
    assert(seq_metrics.trapped == omp_metrics.trapped);
    assert(seq_metrics.no_safe_route == omp_metrics.no_safe_route);
    assert(seq_metrics.emergency_fallback == omp_metrics.emergency_fallback);
    assert(seq_metrics.fallback_decisions == omp_metrics.fallback_decisions);
}

void test_openmp_matches_sequential() {
    run_comparison(adaptive_config());

    auto hazard_adaptive = adaptive_config();
    hazard_adaptive.strategy = pcap::AdaptiveStrategy::CongestionHazardAware;
    hazard_adaptive.hazard_weight = 4.0f;
    hazard_adaptive.hazard_unsafe_threshold = 0.5f;
    hazard_adaptive.hazards.push_back(
        {"spine_smoke", "smoke", 15.0f, 5.0f, 4.0f, 0.9f, 0.9f, 0.0f, 0.0f, 0.0f});
    run_comparison(hazard_adaptive);
}

} // namespace

int main() {
    test_openmp_matches_sequential();
    std::cout << "adaptive OpenMP tests passed\n";
    return 0;
}
