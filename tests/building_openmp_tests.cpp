#include "building.hpp"
#include "building_simulation.hpp"
#include "openmp_building.hpp"
#include "simulation.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <cassert>
#include <cmath>
#include <iostream>
#include <set>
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

const char* kSolidWall =
    "name = solid_wall\n"
    "bounds = 0,0,20,10\n"
    "room = left,Left room,0,0,10,10\n"
    "room = right,Right room,10,0,20,10\n"
    "wall = 0,0,20,0\n"
    "wall = 0,10,20,10\n"
    "wall = 0,0,0,4\n"
    "wall = 0,6,0,10\n"
    "wall = 20,0,20,4\n"
    "wall = 20,6,20,10\n"
    "wall = 10,0,10,10\n"
    "exit = left_exit,Left exit,0,4,0,6,-1,0\n"
    "exit = right_exit,Right exit,20,4,20,6,1,0\n"
    "spawn = left,1,1,1,9,9\n"
    "spawn = right,1,11,1,19,9\n";

const char* kOpenDoorToExit =
    "name = open_door_to_exit\n"
    "bounds = 0,0,20,10\n"
    "room = left,Left room,0,0,10,10\n"
    "room = right,Right room,10,0,20,10\n"
    "wall = 0,0,20,0\n"
    "wall = 0,10,20,10\n"
    "wall = 0,0,0,10\n"
    "wall = 20,0,20,4\n"
    "wall = 20,6,20,10\n"
    "wall = 10,0,10,4\n"
    "wall = 10,6,10,10\n"
    "door = middle,Middle door,10,4,10,6\n"
    "exit = right_exit,Right exit,20,4,20,6,1,0\n"
    "spawn = left,1,1,1,9,9\n";

pcap::Building parse_text(const std::string& text) {
    std::istringstream input(text);
    return pcap::parse_building(input, "openmp-test");
}

pcap::BuildingSimConfig base_config() {
    pcap::BuildingSimConfig config;
    config.steps = 200;
    config.snapshot_interval = 10;
    config.seed = 42;
    config.dt = 0.02f;
    config.radius = 0.22f;
    config.preferred_speed = 1.3f;
    config.mass = 80.0f;
    config.relaxation_time = 0.5f;
    config.max_speed = 2.5f;
    config.interaction_strength = 200.0f;
    config.interaction_range = 0.35f;
    config.body_stiffness = 1200.0f;
    config.interaction_cutoff = 2.0f;
    config.wall_strength = 200.0f;
    config.wall_range = 0.25f;
    return config;
}

void assert_same_state(const pcap::BuildingState& a, const pcap::BuildingState& b,
                       const char* label) {
    assert(a.state.size() == b.state.size());
    assert(a.room.size() == b.room.size());
    assert(a.route_index.size() == b.route_index.size());
    for (std::size_t i = 0; i < a.state.size(); ++i) {
        assert(a.state.x[i] == b.state.x[i]);
        assert(a.state.y[i] == b.state.y[i]);
        assert(a.state.vx[i] == b.state.vx[i]);
        assert(a.state.vy[i] == b.state.vy[i]);
        assert(a.state.active[i] == b.state.active[i]);
        assert(a.room[i] == b.room[i]);
        assert(a.route_index[i] == b.route_index[i]);
    }
    (void)label;
}

void test_matches_sequential(int threads) {
    const auto building = parse_text(kThreeRoom);
    auto config = base_config();
    config.steps = 250;
    pcap::BuildingSimulation simulation(building, config);
    auto sequential = simulation.initialize();
    auto parallel = sequential;
    auto sequential_next = sequential;
    auto parallel_next = parallel;

    for (int step = 1; step <= config.steps; ++step) {
        simulation.step(sequential, sequential_next);
        pcap::step_building_openmp(simulation, parallel, parallel_next, threads);
        std::swap(sequential, sequential_next);
        std::swap(parallel, parallel_next);
        assert_same_state(sequential, parallel, "openmp-vs-sequential");
    }
}

void test_wall_collision() {
    auto config = base_config();
    const auto building = parse_text(kSolidWall);
    pcap::BuildingSimulation simulation(building, config);
    auto state = simulation.initialize();
    state.state.x[0] = 9.98f;
    state.state.y[0] = 5.0f;
    state.state.vx[0] = 2.5f;
    state.state.vy[0] = 0.0f;
    state.room[0] = 0;
    state.state.active[1] = 0;
    auto next = state;
    pcap::step_building_openmp(simulation, state, next, 4);
    assert(next.state.x[0] <= 10.0f - config.radius + 1e-3f);
    assert(next.room[0] == 0);
}

void test_door_crossing() {
    auto config = base_config();
    const auto building = parse_text(kOpenDoorToExit);
    pcap::BuildingSimulation simulation(building, config);
    auto state = simulation.initialize();
    state.state.x[0] = 9.98f;
    state.state.y[0] = 5.0f;
    state.state.vx[0] = 2.5f;
    state.state.vy[0] = 0.0f;
    state.room[0] = 0;
    auto next = state;
    pcap::step_building_openmp(simulation, state, next, 2);
    assert(next.room[0] == 1);
    assert(next.state.x[0] > 10.0f);
}

void test_spawning_and_completion() {
    const auto building = parse_text(kThreeRoom);
    auto config = base_config();
    config.steps = 1800;
    config.snapshot_interval = 20;
    config.seed = 7;
    config.preferred_speed = 1.4f;
    config.stop_when_empty = 1;

    pcap::BuildingSimulation simulation(building, config);
    auto state = simulation.initialize();
    assert(simulation.agent_count() == 40);

    int room_counts[3] = {0, 0, 0};
    for (std::size_t i = 0; i < state.state.size(); ++i) {
        assert(state.state.active[i] == 1);
        assert(state.room[i] >= 0 && state.room[i] < 3);
        ++room_counts[state.room[i]];
    }
    assert(room_counts[0] == 20);
    assert(room_counts[1] == 10);
    assert(room_counts[2] == 10);

    std::set<int> target_exits;
    for (const auto& route : simulation.spawn_routes())
        if (route.target_exit >= 0) target_exits.insert(route.target_exit);
    assert(target_exits.size() >= 2);

    auto next = state;
    int completed = 0;
    for (int step = 1; step <= config.steps; ++step) {
        pcap::step_building_openmp(simulation, state, next, 4);
        std::swap(state, next);
        completed = step;
        if (pcap::active_count(state.state) == 0) break;
    }
    assert(pcap::active_count(state.state) == 0);
    assert(completed < config.steps);
}

} // namespace

int main() {
    test_matches_sequential(1);
    test_matches_sequential(2);
    test_matches_sequential(4);
    test_wall_collision();
    test_door_crossing();
    test_spawning_and_completion();
    std::cout << "building OpenMP tests passed\n";
    return 0;
}
