#include "building.hpp"
#include "building_cuda.hpp"
#include "building_simulation.hpp"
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
    return pcap::parse_building(input, "cuda-test");
}

pcap::BuildingSimConfig base_config() {
    pcap::BuildingSimConfig config;
    config.steps = 100;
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

void test_upload_download() {
    const auto building = parse_text(kThreeRoom);
    auto config = base_config();
    pcap::BuildingSimulation simulation(building, config);
    const auto initial = simulation.initialize();

    pcap::cuda::BuildingDeviceScene device(simulation);
    device.upload(initial);
    pcap::BuildingState downloaded = initial;
    device.download(downloaded);

    for (std::size_t i = 0; i < initial.state.size(); ++i) {
        assert(initial.state.x[i] == downloaded.state.x[i]);
        assert(initial.state.y[i] == downloaded.state.y[i]);
        assert(initial.state.vx[i] == downloaded.state.vx[i]);
        assert(initial.state.vy[i] == downloaded.state.vy[i]);
        assert(initial.state.active[i] == downloaded.state.active[i]);
        assert(initial.room[i] == downloaded.room[i]);
        assert(initial.route_index[i] == downloaded.route_index[i]);
    }
}

void test_matches_sequential() {
    const auto building = parse_text(kThreeRoom);
    auto config = base_config();
    config.steps = 25;
    pcap::BuildingSimulation simulation(building, config);

    auto sequential = simulation.initialize();
    auto sequential_next = sequential;
    pcap::cuda::BuildingDeviceScene device(simulation);
    device.upload(sequential);
    pcap::BuildingState cuda_state = sequential;
    device.download(cuda_state);

    float max_position_error = 0.0f;
    for (int step = 1; step <= config.steps; ++step) {
        simulation.step(sequential, sequential_next);
        std::swap(sequential, sequential_next);
        device.step(256);
        device.download(cuda_state);

        for (std::size_t i = 0; i < sequential.state.size(); ++i) {
            assert(sequential.state.active[i] == cuda_state.state.active[i]);
            assert(sequential.room[i] == cuda_state.room[i]);
            assert(sequential.route_index[i] == cuda_state.route_index[i]);
            max_position_error = std::fmax(
                max_position_error,
                std::fabs(sequential.state.x[i] - cuda_state.state.x[i]));
            max_position_error = std::fmax(
                max_position_error,
                std::fabs(sequential.state.y[i] - cuda_state.state.y[i]));
        }
    }
    if (max_position_error > 2e-2f) {
        std::cerr << "CUDA/Sequential position divergence after " << config.steps
                  << " steps: " << max_position_error << " m\n";
    }
    assert(max_position_error <= 2e-2f);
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

    pcap::cuda::BuildingDeviceScene device(simulation);
    device.upload(state);
    device.step(128);
    device.download(state);
    assert(state.state.x[0] <= 10.0f - config.radius + 1e-3f);
    assert(state.room[0] == 0);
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

    pcap::cuda::BuildingDeviceScene device(simulation);
    device.upload(state);
    device.step(128);
    device.download(state);
    assert(state.room[0] == 1);
    assert(state.state.x[0] > 10.0f);
}

void test_completion_and_multiple_exits() {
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

    std::set<int> target_exits;
    for (const auto& route : simulation.spawn_routes())
        if (route.target_exit >= 0) target_exits.insert(route.target_exit);
    assert(target_exits.size() >= 2);

    pcap::cuda::BuildingDeviceScene device(simulation);
    device.upload(state);
    int completed = 0;
    for (int step = 1; step <= config.steps; ++step) {
        device.step(256);
        device.download(state);
        completed = step;
        if (pcap::active_count(state.state) == 0) break;
    }
    assert(pcap::active_count(state.state) == 0);
    assert(completed < config.steps);
}

} // namespace

int main() {
    test_upload_download();
    test_matches_sequential();
    test_wall_collision();
    test_door_crossing();
    test_completion_and_multiple_exits();
    std::cout << "building CUDA tests passed\n";
    return 0;
}
