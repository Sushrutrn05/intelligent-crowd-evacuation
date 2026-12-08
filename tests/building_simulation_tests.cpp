#include "building.hpp"
#include "building_simulation.hpp"
#include "simulation.hpp"

#ifdef NDEBUG
#undef NDEBUG // Run building-simulation checks even in Release builds.
#endif

#include <cassert>
#include <cmath>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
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

const char* kDisconnectedPair =
    "name = disconnected_pair\n"
    "bounds = 0,0,20,10\n"
    "room = left,Left room,0,0,10,10\n"
    "room = right,Right room,10,0,20,10\n"
    "wall = 0,0,20,0\n"
    "wall = 0,10,20,10\n"
    "wall = 0,0,0,4\n"
    "wall = 0,6,0,10\n"
    "wall = 10,0,10,10\n"
    "wall = 20,0,20,4\n"
    "wall = 20,6,20,10\n"
    "exit = left_exit,Left exit,0,4,0,6,-1,0\n"
    "exit = right_exit,Right exit,20,4,20,6,1,0\n"
    "spawn = left,1\n"
    "spawn = right,1\n";

const char* kUnreachableSpawn =
    "name = unreachable_spawn\n"
    "bounds = 0,0,20,10\n"
    "room = left,Left room,0,0,10,10\n"
    "room = right,Right room,10,0,20,10\n"
    "wall = 0,0,20,0\n"
    "wall = 0,10,20,10\n"
    "wall = 0,0,0,4\n"
    "wall = 0,6,0,10\n"
    "wall = 10,0,10,10\n"
    "wall = 20,0,20,10\n"
    "exit = left_exit,Left exit,0,4,0,6,-1,0\n"
    "spawn = right,1\n";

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

const char* kOpenDoorWithExits =
    "name = open_door\n"
    "bounds = 0,0,20,10\n"
    "room = left,Left room,0,0,10,10\n"
    "room = right,Right room,10,0,20,10\n"
    "wall = 0,0,20,0\n"
    "wall = 0,10,20,10\n"
    "wall = 0,0,0,4\n"
    "wall = 0,6,0,10\n"
    "wall = 20,0,20,4\n"
    "wall = 20,6,20,10\n"
    "wall = 10,0,10,4\n"
    "wall = 10,6,10,10\n"
    "door = middle,Middle door,10,4,10,6\n"
    "exit = left_exit,Left exit,0,4,0,6,-1,0\n"
    "exit = right_exit,Right exit,20,4,20,6,1,0\n"
    "spawn = left,1,1,1,9,9\n"
    "spawn = right,1,11,1,19,9\n";

const char* kClosedDoorWithExits =
    "name = closed_door\n"
    "bounds = 0,0,20,10\n"
    "room = left,Left room,0,0,10,10\n"
    "room = right,Right room,10,0,20,10\n"
    "wall = 0,0,20,0\n"
    "wall = 0,10,20,10\n"
    "wall = 0,0,0,4\n"
    "wall = 0,6,0,10\n"
    "wall = 20,0,20,4\n"
    "wall = 20,6,20,10\n"
    "wall = 10,0,10,4\n"
    "wall = 10,6,10,10\n"
    "door = middle,Middle door,10,4,10,6,1\n"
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
    return pcap::parse_building(input, "test");
}

pcap::BuildingSimConfig base_config() {
    pcap::BuildingSimConfig config;
    config.steps = 10;
    config.snapshot_interval = 1;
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

int count_room(const pcap::BuildingState& state, int room) {
    int count = 0;
    for (std::size_t i = 0; i < state.state.size(); ++i)
        if (state.state.active[i] && state.room[i] == room) ++count;
    return count;
}

void test_connectivity() {
    const auto building = parse_text(kThreeRoom);
    const auto connectivity = pcap::analyze_connectivity(building);

    assert(connectivity.doors.size() == 2);
    assert(connectivity.doors[0].room_a == 0 && connectivity.doors[0].room_b == 1);
    assert(connectivity.doors[0].open);
    assert(connectivity.doors[1].room_a == 1 && connectivity.doors[1].room_b == 2);
    assert(connectivity.doors[1].open);

    assert(connectivity.exits.size() == 2);
    assert(connectivity.exits[0].room == 2); // main opens from the east room
    assert(connectivity.exits[1].room == 1); // service opens from the corridor

    assert(connectivity.room_neighbors[0] == std::vector<int>{1});
    assert(connectivity.room_neighbors[1] == std::vector<int>({0, 2}));
    assert(connectivity.room_neighbors[2] == std::vector<int>{1});
    assert(connectivity.component_count == 1);
    for (char reaches : connectivity.room_reaches_exit) assert(reaches != 0);

    // The corrected example has exact shared boundaries and exact exit edges.
    assert(building.rooms[0].area.x1 == building.rooms[1].area.x0);
    assert(building.rooms[1].area.x1 == building.rooms[2].area.x0);
    assert(building.exits[0].x1 == building.rooms[2].area.x1);
    assert(building.exits[1].y1 == building.rooms[1].area.y1);
}

void test_disconnected_and_closed_rooms() {
    {
        const auto building = parse_text(kDisconnectedPair);
        const auto connectivity = pcap::analyze_connectivity(building);
        assert(connectivity.component_count == 2);
        assert(connectivity.room_neighbors[0].empty());
        assert(connectivity.room_neighbors[1].empty());
        assert(connectivity.room_reaches_exit[0] != 0);
        assert(connectivity.room_reaches_exit[1] != 0);
    }
    {
        const auto building = parse_text(kUnreachableSpawn);
        const auto connectivity = pcap::analyze_connectivity(building);
        assert(connectivity.component_count == 2);
        assert(connectivity.room_reaches_exit[0] != 0);
        assert(connectivity.room_reaches_exit[1] == 0);
        bool threw = false;
        try {
            pcap::BuildingSimulation simulation(building, base_config());
        } catch (const std::runtime_error&) {
            threw = true;
        }
        assert(threw);
    }
    {
        const auto building = parse_text(kClosedDoorWithExits);
        const auto connectivity = pcap::analyze_connectivity(building);
        assert(connectivity.doors.size() == 1);
        assert(!connectivity.doors[0].open);
        assert(connectivity.room_neighbors[0].empty());
        assert(connectivity.room_neighbors[1].empty());
        assert(connectivity.component_count == 2);
        assert(building.doors[0].closed);
    }
    {
        const auto closed = parse_text(kClosedDoorWithExits);
        auto open_text = std::string(kClosedDoorWithExits);
        const auto position = open_text.find("door = middle,Middle door,10,4,10,6,1");
        assert(position != std::string::npos);
        open_text.replace(position, std::string("door = middle,Middle door,10,4,10,6,1").size(),
                          "door = middle,Middle door,10,4,10,6");
        const auto open = parse_text(open_text);
        const auto closed_connectivity = pcap::analyze_connectivity(closed);
        const auto open_connectivity = pcap::analyze_connectivity(open);
        assert(closed_connectivity.component_count == 2);
        assert(open_connectivity.component_count == 1);
    }
}

void test_invalid_connectivity() {
    auto expect_failure = [](const std::string& text) {
        bool threw = false;
        try {
            const auto building = parse_text(text);
            (void)pcap::analyze_connectivity(building);
        } catch (const std::runtime_error&) {
            threw = true;
        }
        assert(threw);
    };

    // Door floating inside a room instead of on a shared boundary.
    expect_failure(
        "name = bad_door\nbounds = 0,0,10,10\n"
        "room = r,Room,0,0,10,10\n"
        "door = d,Door,5,5,5,6\n"
        "exit = e,Exit,10,4,10,6,1,0\n");
    // Door between rooms that do not touch.
    expect_failure(
        "name = gap_door\nbounds = 0,0,20,10\n"
        "room = a,Room A,0,0,9,10\n"
        "room = b,Room B,10,0,20,10\n"
        "door = d,Door,9,4,9,6\n"
        "exit = e,Exit,20,4,20,6,1,0\n");
    // Exit normal points into its own room.
    expect_failure(
        "name = inward_exit\nbounds = 0,0,10,10\n"
        "room = r,Room,0,0,10,10\n"
        "exit = e,Exit,10,4,10,6,-1,0\n");
    // Exit on a boundary shared by two rooms, so it is not an exterior exit.
    expect_failure(
        "name = internal_exit\nbounds = 0,0,20,10\n"
        "room = a,Room A,0,0,10,10\n"
        "room = b,Room B,10,0,20,10\n"
        "exit = e,Exit,10,4,10,6,1,0\n");
    // Overlapping room interiors.
    expect_failure(
        "name = overlap\nbounds = 0,0,20,10\n"
        "room = a,Room A,0,0,10,10\n"
        "room = b,Room B,5,0,15,10\n"
        "exit = e,Exit,20,4,20,6,1,0\n");
    // Diagonal door cannot lie on a rectangle edge.
    expect_failure(
        "name = diagonal_door\nbounds = 0,0,10,10\n"
        "room = r,Room,0,0,10,10\n"
        "door = d,Door,5,5,6,6\n"
        "exit = e,Exit,10,4,10,6,1,0\n");
}

void test_spawn_counts() {
    const auto building = parse_text(kThreeRoom);
    const auto config = base_config();
    pcap::BuildingSimulation simulation(building, config);
    auto state = simulation.initialize();

    assert(simulation.agent_count() == 40);
    assert(state.state.size() == 40);
    assert(count_room(state, 0) == 20);
    assert(count_room(state, 1) == 10);
    assert(count_room(state, 2) == 10);

    for (std::size_t i = 0; i < state.state.size(); ++i) {
        assert(state.state.active[i] == 1);
        const int room = state.room[i];
        assert(room >= 0 && room < 3);
        const auto& area = building.rooms[static_cast<std::size_t>(room)].area;
        assert(state.state.x[i] >= area.x0 - 1e-3f);
        assert(state.state.x[i] <= area.x1 + 1e-3f);
        assert(state.state.y[i] >= area.y0 - 1e-3f);
        assert(state.state.y[i] <= area.y1 + 1e-3f);
    }
    for (std::size_t i = 0; i < state.state.size(); ++i) {
        for (std::size_t j = i + 1; j < state.state.size(); ++j) {
            assert(std::hypot(state.state.x[i] - state.state.x[j],
                              state.state.y[i] - state.state.y[j]) >=
                   2.0f * config.radius - 1e-3f);
        }
    }
}

void test_wall_and_door_collisions() {
    const auto config = base_config();
    {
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
        simulation.step(state, next);
        assert(next.state.x[0] <= 10.0f - config.radius + 1e-3f);
        assert(next.room[0] == 0);
    }
    {
        const auto building = parse_text(kClosedDoorWithExits);
        pcap::BuildingSimulation simulation(building, config);
        auto state = simulation.initialize();
        state.state.x[0] = 9.98f;
        state.state.y[0] = 5.0f;
        state.state.vx[0] = 2.5f;
        state.state.vy[0] = 0.0f;
        state.room[0] = 0;
        state.state.active[1] = 0;
        auto next = state;
        simulation.step(state, next);
        assert(next.state.x[0] <= 10.0f - config.radius + 1e-3f);
        assert(next.room[0] == 0);
    }
    {
        const auto building = parse_text(kOpenDoorToExit);
        pcap::BuildingSimulation simulation(building, config);
        auto state = simulation.initialize();
        state.state.x[0] = 9.98f;
        state.state.y[0] = 5.0f;
        state.state.vx[0] = 2.5f;
        state.state.vy[0] = 0.0f;
        state.room[0] = 0;
        auto next = state;
        simulation.step(state, next);
        assert(next.room[0] == 1);
        assert(next.state.x[0] > 10.0f);
    }
}

void test_room_aware_interaction() {
    const auto config = base_config();
    {
        const auto building = parse_text(kSolidWall);
        pcap::BuildingSimulation simulation(building, config);
        auto state = simulation.initialize();
        state.state.x[0] = 9.7f;
        state.state.y[0] = 5.0f;
        state.state.x[1] = 10.3f;
        state.state.y[1] = 5.0f;
        state.state.vx[0] = state.state.vy[0] = 0.0f;
        state.state.vx[1] = state.state.vy[1] = 0.0f;
        state.room[0] = 0;
        state.room[1] = 1;
        auto control = state;
        control.state.active[1] = 0;
        auto pair_next = state;
        auto control_next = control;
        simulation.step(state, pair_next);
        simulation.step(control, control_next);
        assert(std::abs(pair_next.state.vx[0] - control_next.state.vx[0]) < 1e-7f);
        assert(std::abs(pair_next.state.vy[0] - control_next.state.vy[0]) < 1e-7f);
    }
    {
        const auto building = parse_text(kOpenDoorWithExits);
        pcap::BuildingSimulation simulation(building, config);
        auto state = simulation.initialize();
        state.state.x[0] = 9.7f;
        state.state.y[0] = 5.0f;
        state.state.x[1] = 10.3f;
        state.state.y[1] = 5.0f;
        state.state.vx[0] = state.state.vy[0] = 0.0f;
        state.state.vx[1] = state.state.vy[1] = 0.0f;
        state.room[0] = 0;
        state.room[1] = 1;
        auto control = state;
        control.state.active[1] = 0;
        auto pair_next = state;
        auto control_next = control;
        simulation.step(state, pair_next);
        simulation.step(control, control_next);
        assert(std::abs(pair_next.state.vx[0] - control_next.state.vx[0]) > 1e-6f);
    }
}

void test_multi_room_run() {
    auto building = parse_text(kThreeRoom);
    for (auto& spawn : building.spawns) spawn.count = 2;
    auto config = base_config();
    config.steps = 1600;
    config.snapshot_interval = 10;
    config.seed = 7;
    config.preferred_speed = 1.4f;
    config.stop_when_empty = 1;

    pcap::BuildingSimulation simulation(building, config);
    auto current = simulation.initialize();
    auto next = current;
    assert(simulation.agent_count() == 6);

    std::set<int> target_exits;
    for (const auto& route : simulation.spawn_routes())
        if (route.target_exit >= 0) target_exits.insert(route.target_exit);
    assert(target_exits.size() >= 2);

    bool saw_multiple_rooms = false;
    bool saw_room_change = false;
    std::vector<int> start_room(current.room);
    for (int step = 1; step <= config.steps; ++step) {
        simulation.step(current, next);
        std::swap(current, next);
        int occupied = 0;
        for (int room = 0; room < 3; ++room) occupied += count_room(current, room) > 0;
        if (occupied >= 2) saw_multiple_rooms = true;
        for (std::size_t i = 0; i < current.state.size(); ++i) {
            if (!current.state.active[i]) continue;
            assert(current.room[i] >= 0 && current.room[i] < 3);
            const auto& area = building.rooms[static_cast<std::size_t>(current.room[i])].area;
            assert(current.state.x[i] >= area.x0 - 1e-2f);
            assert(current.state.x[i] <= area.x1 + 1e-2f);
            assert(current.state.y[i] >= area.y0 - 1e-2f);
            assert(current.state.y[i] <= area.y1 + 1e-2f);
            if (current.room[i] != start_room[i]) saw_room_change = true;
        }
        if (pcap::active_count(current.state) == 0) break;
    }
    assert(saw_multiple_rooms);
    assert(saw_room_change);
    assert(pcap::active_count(current.state) == 0);
    assert(current.state.size() - pcap::active_count(current.state) == 6);
}

void test_config_validation() {
    auto config = base_config();
    config.dt = 0.0f;
    bool threw = false;
    try {
        pcap::validate_building_sim_config(config);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    assert(threw);

    config = base_config();
    config.max_speed = config.preferred_speed * 0.5f;
    threw = false;
    try {
        pcap::validate_building_sim_config(config);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    assert(threw);
}

} // namespace

int main() {
    test_connectivity();
    test_disconnected_and_closed_rooms();
    test_invalid_connectivity();
    test_spawn_counts();
    test_wall_and_door_collisions();
    test_room_aware_interaction();
    test_multi_room_run();
    test_config_validation();
    std::cout << "building simulation tests passed\n";
    return 0;
}
