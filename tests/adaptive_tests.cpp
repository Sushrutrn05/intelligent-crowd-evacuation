#include "adaptive_config.hpp"
#include "adaptive_simulation.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include <cassert>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

const char* kTwoExit =
    "name = two_exit\n"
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
    "spawn = left,0\n"
    "spawn = right,0\n";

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
    "spawn = west,0\n"
    "spawn = spine,0\n"
    "spawn = east,0\n";

// One sealed room with no door and no exit. A manually placed agent in the
// sealed room must be reported as trapped instead of receiving a fake route.
const char* kSealedRoom =
    "name = sealed_room\n"
    "bounds = 0,0,30,10\n"
    "room = open,Open room,0,0,10,10\n"
    "room = sealed,Sealed room,20,0,30,10\n"
    "wall = 0,0,30,0\n"
    "wall = 0,10,30,10\n"
    "wall = 0,0,0,4\n"
    "wall = 0,6,0,10\n"
    "wall = 10,0,10,10\n"
    "wall = 20,0,20,10\n"
    "wall = 30,0,30,10\n"
    "exit = main,Main exit,0,4,0,6,-1,0\n"
    "spawn = open,1,1,1,9,9\n"
    "spawn = sealed,0\n";

pcap::Building parse_text(const char* text) {
    std::istringstream in(text);
    return pcap::parse_building(in, "test");
}

pcap::BuildingSimConfig base_config() {
    pcap::BuildingSimConfig config;
    config.steps = 200;
    config.snapshot_interval = 1;
    config.dt = 0.05f;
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

pcap::AdaptiveConfig congestion_config() {
    pcap::AdaptiveConfig a;
    a.strategy = pcap::AdaptiveStrategy::CongestionAware;
    a.recalculation_interval = 1;
    a.distance_weight = 1.0f;
    a.congestion_weight = 3.0f;
    a.queue_weight = 3.0f;
    a.density_weight = 0.5f;
    a.hazard_weight = 0.0f;
    a.reroute_margin = 0.05f;
    a.hysteresis_seconds = 0.01f;
    a.exit_queue_radius = 2.0f;
    a.corridor_density_radius = 3.0f;
    a.congestion_capacity = 1.0f;
    return a;
}

// Replace the initialized (possibly empty) state with a controlled test size
// and initialise every buffer the controller and physics touch.
void prepare_state(pcap::AdaptiveState& state, std::size_t n) {
    state.building.state = pcap::State(n);
    state.building.room.assign(n, -1);
    state.building.route_index.assign(n, 0);
    state.target_exit.assign(n, -1);
    state.agent_route_offset.assign(n, 0);
    state.agent_route_count.assign(n, 0);
    state.exit_used.assign(n, -1);
    state.unsafe_route.assign(n, 0);
    state.last_reroute_time.assign(n, -100.0f);
    state.distance_traveled.assign(n, 0.0f);
    state.hazard_exposure.assign(n, 0.0f);
    state.hazard_exposure_seconds.assign(n, 0.0f);
    state.evacuation_time.assign(n, -1.0f);
    state.reroute_count.assign(n, 0);
    state.no_safe_route.assign(n, 0);
    state.emergency_fallback.assign(n, 0);
    state.trapped.assign(n, 0);
    state.fallback_count.assign(n, 0);
}

void place_agent(pcap::AdaptiveState& state, int i, float x, float y, int room,
                 int target_exit, int route_offset, int route_count) {
    state.building.state.x[i] = x;
    state.building.state.y[i] = y;
    state.building.state.vx[i] = 0.0f;
    state.building.state.vy[i] = 0.0f;
    state.building.state.active[i] = 1;
    state.building.room[i] = room;
    state.building.route_index[i] = 0;
    state.target_exit[i] = target_exit;
    state.agent_route_offset[i] = route_offset;
    state.agent_route_count[i] = route_count;
}

void test_congestion_switches_exit() {
    auto building = parse_text(kTwoExit);
    auto sim = pcap::AdaptiveSimulation(building, base_config(), congestion_config());
    auto state = sim.initialize();
    prepare_state(state, 4);
    state.building.room.assign(4, 1);
    state.target_exit.assign(4, 1);

    const auto& left_route = sim.room_exit_route(1, 0);
    const auto& right_route = sim.room_exit_route(1, 1);
    // Agent 0 is near middle door, others congest right exit.
    place_agent(state, 0, 10.5f, 5.0f, 1, 1, right_route.offset, right_route.count);
    place_agent(state, 1, 18.5f, 5.0f, 1, 1, right_route.offset, right_route.count);
    place_agent(state, 2, 18.0f, 4.5f, 1, 1, right_route.offset, right_route.count);
    place_agent(state, 3, 18.0f, 5.5f, 1, 1, right_route.offset, right_route.count);

    sim.apply_controller(state, 0);
    assert(state.target_exit[0] == 0);
    assert(state.agent_route_offset[0] == left_route.offset);
    assert(state.reroute_count[0] >= 1);
    assert(state.no_safe_route[0] == 0);
    assert(state.emergency_fallback[0] == 0);
    assert(state.trapped[0] == 0);
}

void test_hysteresis_prevents_flip() {
    auto building = parse_text(kTwoExit);
    auto adaptive = congestion_config();
    adaptive.reroute_margin = 10.0f; // very sticky
    adaptive.hysteresis_seconds = 100.0f;
    auto sim = pcap::AdaptiveSimulation(building, base_config(), adaptive);
    auto state = sim.initialize();
    prepare_state(state, 2);
    state.building.room.assign(2, 1);
    state.target_exit.assign(2, 1);
    state.last_reroute_time.assign(2, 0.0f);

    const auto& right_route = sim.room_exit_route(1, 1);
    place_agent(state, 0, 10.5f, 5.0f, 1, 1, right_route.offset, right_route.count);
    place_agent(state, 1, 18.5f, 5.0f, 1, 1, right_route.offset, right_route.count);

    sim.apply_controller(state, 0);
    assert(state.target_exit[0] == 1);
    assert(state.reroute_count[0] == 0);
}

void test_hazard_avoidance_reroutes() {
    auto building = parse_text(kTwoExit);
    auto adaptive = congestion_config();
    adaptive.strategy = pcap::AdaptiveStrategy::CongestionHazardAware;
    adaptive.hazard_weight = 5.0f;
    adaptive.congestion_weight = 0.0f;
    adaptive.queue_weight = 0.0f;
    adaptive.density_weight = 0.0f;
    adaptive.distance_weight = 0.2f;
    adaptive.reroute_margin = 0.01f;
    adaptive.hysteresis_seconds = 0.01f;
    adaptive.hazard_unsafe_threshold = 0.5f;
    adaptive.hazards.push_back({"smoke", "smoke", 19.0f, 5.0f, 2.5f, 0.9f, 0.9f, 0.0f, 0.0f, 0.0f});
    auto sim = pcap::AdaptiveSimulation(building, base_config(), adaptive);
    auto state = sim.initialize();
    prepare_state(state, 1);
    state.building.room.assign(1, 1);
    state.target_exit.assign(1, 1);
    const auto& right_route = sim.room_exit_route(1, 1);
    place_agent(state, 0, 15.0f, 5.0f, 1, 1, right_route.offset, right_route.count);

    sim.apply_controller(state, 0);
    assert(state.target_exit[0] == 0);
    assert(state.no_safe_route[0] == 0);
    assert(state.emergency_fallback[0] == 0);
    assert(state.unsafe_route[0] == 0);
}

void test_all_exits_hazardous_marks_no_safe_and_fallback() {
    auto building = parse_text(kTwoExit);
    auto adaptive = congestion_config();
    adaptive.strategy = pcap::AdaptiveStrategy::CongestionHazardAware;
    adaptive.hazard_weight = 5.0f;
    adaptive.distance_weight = 0.1f;
    adaptive.reroute_margin = 0.01f;
    adaptive.hysteresis_seconds = 0.01f;
    adaptive.hazard_unsafe_threshold = 0.5f;
    adaptive.hazards.push_back({"smoke1", "smoke", 1.0f, 5.0f, 3.0f, 0.8f, 0.8f, 0.0f, 0.0f, 0.0f});
    adaptive.hazards.push_back({"smoke2", "smoke", 19.0f, 5.0f, 3.0f, 0.9f, 0.9f, 0.0f, 0.0f, 0.0f});
    auto sim = pcap::AdaptiveSimulation(building, base_config(), adaptive);
    auto state = sim.initialize();
    prepare_state(state, 1);
    state.building.room.assign(1, 1);
    place_agent(state, 0, 10.5f, 5.0f, 1, -1, 0, 0);

    sim.apply_controller(state, 0);
    // Must choose a physically reachable exit; cannot silently drop routing.
    assert(state.target_exit[0] == 0 || state.target_exit[0] == 1);
    const auto& route = sim.room_exit_route(1, state.target_exit[0]);
    assert(route.reachable);
    assert(state.agent_route_count[0] > 0);
    assert(state.unsafe_route[0] == 1);
    assert(state.no_safe_route[0] == 1);
    assert(state.emergency_fallback[0] == 1);
    assert(state.fallback_count[0] == 1);
    assert(state.trapped[0] == 0);

    // Repeated controller invocations must not create an infinite reroute loop.
    const int target = state.target_exit[0];
    const int reroutes = state.reroute_count[0];
    for (int step = 1; step <= 25; ++step) {
        sim.apply_controller(state, step);
        assert(state.fallback_count[0] == 1);
        assert(state.target_exit[0] == target);
        assert(state.reroute_count[0] == reroutes);
        assert(state.emergency_fallback[0] == 1);
        assert(state.no_safe_route[0] == 1);
    }
}

void test_all_corridors_hazardous_marks_fallback() {
    // Every exit from the west room passes through the central corridor. A
    // hazard covering that corridor must make both routes explicitly unsafe.
    auto building = parse_text(kThreeRoom);
    auto adaptive = congestion_config();
    adaptive.strategy = pcap::AdaptiveStrategy::CongestionHazardAware;
    adaptive.hazard_weight = 5.0f;
    adaptive.distance_weight = 0.2f;
    adaptive.reroute_margin = 0.01f;
    adaptive.hysteresis_seconds = 0.01f;
    adaptive.hazard_unsafe_threshold = 0.5f;
    adaptive.hazards.push_back({"corridor_smoke", "smoke", 15.0f, 5.0f, 12.0f,
                                1.0f, 1.0f, 0.0f, 0.0f, 0.0f});
    auto sim = pcap::AdaptiveSimulation(building, base_config(), adaptive);
    auto state = sim.initialize();
    prepare_state(state, 1);
    state.building.room.assign(1, 0);
    place_agent(state, 0, 5.0f, 5.0f, 0, -1, 0, 0);

    sim.apply_controller(state, 0);
    assert(state.target_exit[0] >= 0);
    assert(sim.room_exit_route(0, state.target_exit[0]).reachable);
    assert(state.no_safe_route[0] == 1);
    assert(state.emergency_fallback[0] == 1);
    assert(state.unsafe_route[0] == 1);
    assert(state.fallback_count[0] == 1);
    assert(state.trapped[0] == 0);

    const int target = state.target_exit[0];
    const int reroutes = state.reroute_count[0];
    for (int step = 1; step <= 25; ++step) {
        sim.apply_controller(state, step);
        assert(state.fallback_count[0] == 1);
        assert(state.target_exit[0] == target);
        assert(state.reroute_count[0] == reroutes);
    }
}

void test_trapped_room_gets_no_fake_route() {
    auto building = parse_text(kSealedRoom);
    auto adaptive = congestion_config();
    adaptive.strategy = pcap::AdaptiveStrategy::CongestionAware;
    auto sim = pcap::AdaptiveSimulation(building, base_config(), adaptive);
    auto state = sim.initialize();
    prepare_state(state, 1);
    state.building.room.assign(1, 1); // sealed room
    place_agent(state, 0, 25.0f, 5.0f, 1, 0, 0, 0);

    sim.apply_controller(state, 0);
    assert(state.trapped[0] == 1);
    assert(state.no_safe_route[0] == 1);
    assert(state.emergency_fallback[0] == 0);
    assert(state.fallback_count[0] == 0);
    assert(state.target_exit[0] == -1);
    assert(state.agent_route_count[0] == 0);
    assert(state.reroute_count[0] == 0);

    // Repeated calls keep the trapped classification stable.
    for (int step = 1; step <= 10; ++step) sim.apply_controller(state, step);
    assert(state.trapped[0] == 1);
    assert(state.target_exit[0] == -1);
    assert(state.reroute_count[0] == 0);
}

void test_reroute_resets_route_index_for_physics() {
    // Regression: the controller rewrites the route offset/count and resets
    // route_index to 0. Physics must consume that reset index, otherwise a
    // stale index from the previous route can exceed the new route length and
    // the agent returns early forever (frozen at a doorway).
    auto building = parse_text(kTwoExit);
    auto sim = pcap::AdaptiveSimulation(building, base_config(), congestion_config());
    auto state = sim.initialize();
    prepare_state(state, 4);
    state.building.room.assign(4, 1);
    state.target_exit.assign(4, 1);

    const auto& right_route = sim.room_exit_route(1, 1);
    place_agent(state, 0, 12.0f, 5.0f, 1, 1, right_route.offset, right_route.count);
    place_agent(state, 1, 18.5f, 5.0f, 1, 1, right_route.offset, right_route.count);
    place_agent(state, 2, 18.0f, 4.5f, 1, 1, right_route.offset, right_route.count);
    place_agent(state, 3, 18.0f, 5.5f, 1, 1, right_route.offset, right_route.count);
    // Pretend every agent is already partway along the old right-hand route.
    for (int i = 0; i < 4; ++i) state.building.route_index[i] = 1;

    auto next = state;
    sim.step(state, next, 0);
    assert(next.target_exit[0] == 0);
    assert(next.reroute_count[0] >= 1);
    assert(next.building.route_index[0] == 0);
    assert(next.building.route_index[0] < next.agent_route_count[0]);
}

void test_baseline_reports_unsafe_without_rerouting() {
    auto building = parse_text(kTwoExit);
    pcap::AdaptiveConfig adaptive;
    adaptive.strategy = pcap::AdaptiveStrategy::Baseline;
    adaptive.recalculation_interval = 1;
    adaptive.hazard_unsafe_threshold = 0.5f;
    adaptive.hazards.push_back({"smoke1", "smoke", 1.0f, 5.0f, 3.0f, 0.8f, 0.8f, 0.0f, 0.0f, 0.0f});
    adaptive.hazards.push_back({"smoke2", "smoke", 19.0f, 5.0f, 3.0f, 0.9f, 0.9f, 0.0f, 0.0f, 0.0f});
    auto sim = pcap::AdaptiveSimulation(building, base_config(), adaptive);
    auto state = sim.initialize();
    prepare_state(state, 1);
    state.building.room.assign(1, 1);
    const auto& right_route = sim.room_exit_route(1, 1);
    place_agent(state, 0, 15.0f, 5.0f, 1, 1, right_route.offset, right_route.count);

    sim.apply_controller(state, 0);
    // Baseline keeps its static route but must not call it safe.
    assert(state.target_exit[0] == 1);
    assert(state.reroute_count[0] == 0);
    assert(state.unsafe_route[0] == 1);
    assert(state.no_safe_route[0] == 1);
    assert(state.emergency_fallback[0] == 0);
    assert(state.fallback_count[0] == 0);
}

} // namespace

int main() {
    test_congestion_switches_exit();
    test_hysteresis_prevents_flip();
    test_hazard_avoidance_reroutes();
    test_all_exits_hazardous_marks_no_safe_and_fallback();
    test_all_corridors_hazardous_marks_fallback();
    test_trapped_room_gets_no_fake_route();
    test_reroute_resets_route_index_for_physics();
    test_baseline_reports_unsafe_without_rerouting();
    std::cout << "adaptive tests passed\n";
    return 0;
}
