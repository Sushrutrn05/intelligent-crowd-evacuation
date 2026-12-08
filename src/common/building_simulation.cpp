#include "building_simulation.hpp"

#include "model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

namespace pcap {
namespace {

constexpr float kEps = 1e-4f;
constexpr float kSpawnGap = 0.01f;

void closest_point_on_segment(float px, float py, float ax, float ay, float bx, float by,
                              float& cx, float& cy, float& t) {
    const float ex = bx - ax, ey = by - ay;
    const float length2 = ex * ex + ey * ey;
    if (length2 <= 1e-12f) {
        cx = ax; cy = ay; t = 0.0f;
        return;
    }
    t = ((px - ax) * ex + (py - ay) * ey) / length2;
    t = clampf(t, 0.0f, 1.0f);
    cx = ax + t * ex;
    cy = ay + t * ey;
}

bool point_in_rect(float x, float y, const Rect& rect, float eps = kEps) {
    return x >= rect.x0 - eps && x <= rect.x1 + eps &&
           y >= rect.y0 - eps && y <= rect.y1 + eps;
}

int room_at(const Building& building, float x, float y) {
    for (std::size_t i = 0; i < building.rooms.size(); ++i) {
        if (point_in_rect(x, y, building.rooms[i].area)) return static_cast<int>(i);
    }
    return -1;
}

int find_open_door_between(const Building& building, const BuildingConnectivity& connectivity,
                           int room_a, int room_b) {
    int best = -1;
    for (const DoorConnection& door : connectivity.doors) {
        if (!door.open) continue;
        if (!((door.room_a == room_a && door.room_b == room_b) ||
              (door.room_a == room_b && door.room_b == room_a)))
            continue;
        if (best < 0 || door.door < best) best = door.door;
    }
    (void)building;
    return best;
}

bool valid_spawn_position(const Building& building, const std::vector<Wall>& barriers,
                          float x, float y, float radius, const BuildingState& state,
                          int placed_count, int expected_room) {
    if (room_at(building, x, y) != expected_room) return false;
    for (const Wall& wall : barriers) {
        float cx, cy, t;
        closest_point_on_segment(x, y, wall.x1, wall.y1, wall.x2, wall.y2, cx, cy, t);
        if (std::hypot(x - cx, y - cy) < radius - 1e-3f) return false;
    }
    for (const Circle& circle : building.obstacles) {
        if (std::hypot(x - circle.x, y - circle.y) < circle.radius + radius - 1e-3f)
            return false;
    }
    for (int j = 0; j < placed_count; ++j) {
        if (std::hypot(x - state.state.x[j], y - state.state.y[j]) <
            2.0f * radius + kSpawnGap)
            return false;
    }
    return true;
}

} // namespace

BuildingSimConfig make_building_sim_config(const Config& config) {
    BuildingSimConfig result;
    result.steps = config.steps;
    result.snapshot_interval = config.snapshot_interval;
    result.stop_when_empty = config.stop_when_empty;
    result.seed = config.seed;
    result.dt = config.dt;
    result.radius = config.radius;
    result.preferred_speed = config.preferred_speed;
    result.mass = config.mass;
    result.relaxation_time = config.relaxation_time;
    result.max_speed = config.max_speed;
    result.interaction_strength = config.interaction_strength;
    result.interaction_range = config.interaction_range;
    result.body_stiffness = config.body_stiffness;
    result.interaction_cutoff = config.interaction_cutoff;
    result.wall_strength = config.wall_strength;
    result.wall_range = config.wall_range;
    return result;
}

void validate_building_sim_config(const BuildingSimConfig& config) {
    auto positive = [](float value) { return std::isfinite(value) && value > 0.0f; };
    if (config.steps < 0 || config.snapshot_interval <= 0 ||
        (config.stop_when_empty != 0 && config.stop_when_empty != 1) ||
        config.max_spawn_attempts <= 0 || !positive(config.dt) ||
        !positive(config.radius) || !positive(config.preferred_speed) ||
        !positive(config.mass) || !positive(config.relaxation_time) ||
        !positive(config.max_speed) || !positive(config.interaction_strength) ||
        !positive(config.interaction_range) || !positive(config.body_stiffness) ||
        !positive(config.interaction_cutoff) || !positive(config.wall_strength) ||
        !positive(config.wall_range)) {
        throw std::invalid_argument("invalid building simulation parameters");
    }
    if (config.max_speed < config.preferred_speed)
        throw std::invalid_argument("building max_speed must be at least preferred_speed");
}

BuildingSimulation::BuildingSimulation(const Building& building,
                                       const BuildingSimConfig& config)
    : building_(building), config_(config) {
    building_.finalize();
    validate_building_sim_config(config_);
    connectivity_ = analyze_connectivity(building_);

    barriers_ = building_.walls;
    for (const Door& door : building_.doors) {
        if (door.closed) barriers_.push_back({door.x1, door.y1, door.x2, door.y2});
    }

    const std::size_t room_count = building_.rooms.size();
    spawn_routes_.resize(building_.spawns.size());
    for (std::size_t spawn_index = 0; spawn_index < building_.spawns.size();
         ++spawn_index) {
        const SpawnRegion& spawn = building_.spawns[spawn_index];
        SpawnRoute route;
        route.room_index = spawn.room_index;

        const bool reachable =
            spawn.room_index >= 0 &&
            connectivity_.room_reaches_exit[static_cast<std::size_t>(spawn.room_index)] != 0;
        if (!reachable) {
            if (spawn.count > 0) {
                throw std::runtime_error("spawn region in room '" + spawn.room_id +
                                         "' cannot reach any exit");
            }
            spawn_routes_[spawn_index] = std::move(route);
            continue;
        }

        const int infinity = std::numeric_limits<int>::max();
        std::vector<int> distance(room_count, infinity);
        std::vector<int> parent_room(room_count, -1);
        std::queue<int> pending;
        distance[static_cast<std::size_t>(spawn.room_index)] = 0;
        pending.push(spawn.room_index);
        while (!pending.empty()) {
            const int room = pending.front();
            pending.pop();
            for (int neighbor : connectivity_.room_neighbors[static_cast<std::size_t>(room)]) {
                if (distance[static_cast<std::size_t>(neighbor)] == infinity) {
                    distance[static_cast<std::size_t>(neighbor)] =
                        distance[static_cast<std::size_t>(room)] + 1;
                    parent_room[static_cast<std::size_t>(neighbor)] = room;
                    pending.push(neighbor);
                }
            }
        }

        int best_exit = -1;
        int best_cost = infinity;
        int exit_room = -1;
        for (const ExitConnection& connection : connectivity_.exits) {
            const int cost = distance[static_cast<std::size_t>(connection.room)];
            if (cost == infinity) continue;
            if (cost < best_cost ||
                (cost == best_cost && (best_exit < 0 || connection.exit < best_exit))) {
                best_cost = cost;
                best_exit = connection.exit;
                exit_room = connection.room;
            }
        }
        if (best_exit < 0 || exit_room < 0) {
            if (spawn.count > 0) {
                throw std::runtime_error("spawn region in room '" + spawn.room_id +
                                         "' cannot reach any exit");
            }
            spawn_routes_[spawn_index] = std::move(route);
            continue;
        }
        route.target_exit = best_exit;

        std::vector<int> room_path;
        for (int room = exit_room; room >= 0; room = parent_room[static_cast<std::size_t>(room)])
            room_path.push_back(room);
        std::reverse(room_path.begin(), room_path.end());

        for (std::size_t k = 0; k + 1 < room_path.size(); ++k) {
            const int from = room_path[k], to = room_path[k + 1];
            const int door_index =
                find_open_door_between(building_, connectivity_, from, to);
            if (door_index < 0)
                throw std::runtime_error("connectivity graph has a route without a door");
            const Door& door = building_.doors[static_cast<std::size_t>(door_index)];
            BuildingWaypoint waypoint;
            waypoint.x = (door.x1 + door.x2) * 0.5f;
            waypoint.y = (door.y1 + door.y2) * 0.5f;
            waypoint.room_after = to;
            waypoint.exit_index = -1;
            route.waypoints.push_back(waypoint);
        }
        const Exit& exit = building_.exits[static_cast<std::size_t>(best_exit)];
        BuildingWaypoint exit_waypoint;
        exit_waypoint.x = (exit.x1 + exit.x2) * 0.5f;
        exit_waypoint.y = (exit.y1 + exit.y2) * 0.5f;
        exit_waypoint.room_after = -1;
        exit_waypoint.exit_index = best_exit;
        route.waypoints.push_back(exit_waypoint);

        spawn_routes_[spawn_index] = std::move(route);
        for (int i = 0; i < spawn.count; ++i)
            agent_spawn_.push_back(static_cast<int>(spawn_index));
    }

    build_physics_view();
}

void BuildingSimulation::build_physics_view() {
    physics_rooms_.clear();
    physics_barriers_.clear();
    physics_doors_.clear();
    physics_exits_.clear();
    physics_obstacles_.clear();
    physics_waypoints_.clear();
    spawn_route_offset_.clear();
    spawn_route_count_.clear();
    agent_route_offset_.clear();
    agent_route_count_.clear();

    physics_rooms_.reserve(building_.rooms.size());
    for (const Room& room : building_.rooms)
        physics_rooms_.push_back({room.area.x0, room.area.y0, room.area.x1, room.area.y1});

    physics_barriers_.reserve(barriers_.size());
    for (const Wall& wall : barriers_)
        physics_barriers_.push_back({wall.x1, wall.y1, wall.x2, wall.y2});

    physics_doors_.reserve(connectivity_.doors.size());
    for (const DoorConnection& connection : connectivity_.doors) {
        const Door& door = building_.doors[static_cast<std::size_t>(connection.door)];
        physics_doors_.push_back({door.x1, door.y1, door.x2, door.y2,
                                  connection.room_a, connection.room_b,
                                  connection.open ? 1 : 0});
    }

    physics_exits_.reserve(building_.exits.size());
    for (const Exit& exit : building_.exits)
        physics_exits_.push_back({exit.x1, exit.y1, exit.x2, exit.y2, exit.nx, exit.ny});

    physics_obstacles_.reserve(building_.obstacles.size());
    for (const Circle& obstacle : building_.obstacles)
        physics_obstacles_.push_back({obstacle.x, obstacle.y, obstacle.radius});

    spawn_route_offset_.resize(spawn_routes_.size(), 0);
    spawn_route_count_.resize(spawn_routes_.size(), 0);
    for (std::size_t spawn_index = 0; spawn_index < spawn_routes_.size();
         ++spawn_index) {
        spawn_route_offset_[spawn_index] = static_cast<int>(physics_waypoints_.size());
        for (const BuildingWaypoint& waypoint : spawn_routes_[spawn_index].waypoints) {
            BuildingWaypointPOD pod;
            pod.x = waypoint.x;
            pod.y = waypoint.y;
            pod.room_after = waypoint.room_after;
            pod.exit_index = waypoint.exit_index;
            physics_waypoints_.push_back(pod);
        }
        spawn_route_count_[spawn_index] =
            static_cast<int>(spawn_routes_[spawn_index].waypoints.size());
    }

    agent_route_offset_.resize(agent_spawn_.size(), 0);
    agent_route_count_.resize(agent_spawn_.size(), 0);
    for (std::size_t i = 0; i < agent_spawn_.size(); ++i) {
        const std::size_t spawn_index = static_cast<std::size_t>(agent_spawn_[i]);
        agent_route_offset_[i] = spawn_route_offset_[spawn_index];
        agent_route_count_[i] = spawn_route_count_[spawn_index];
    }

    physics_view_ = {};
    physics_view_.rooms = physics_rooms_.data();
    physics_view_.room_count = static_cast<int>(physics_rooms_.size());
    physics_view_.barriers = physics_barriers_.data();
    physics_view_.barrier_count = static_cast<int>(physics_barriers_.size());
    physics_view_.doors = physics_doors_.data();
    physics_view_.door_count = static_cast<int>(physics_doors_.size());
    physics_view_.exits = physics_exits_.data();
    physics_view_.exit_count = static_cast<int>(physics_exits_.size());
    physics_view_.obstacles = physics_obstacles_.data();
    physics_view_.obstacle_count = static_cast<int>(physics_obstacles_.size());
    physics_view_.waypoints = physics_waypoints_.data();
    physics_view_.agent_route_offset = agent_route_offset_.data();
    physics_view_.agent_route_count = agent_route_count_.data();
}

BuildingState BuildingSimulation::initialize() const {
    BuildingState state;
    state.state = State(agent_spawn_.size());
    state.room.assign(agent_spawn_.size(), -1);
    state.route_index.assign(agent_spawn_.size(), 0);

    std::mt19937 rng(config_.seed);
    int placed = 0;
    for (std::size_t spawn_index = 0; spawn_index < building_.spawns.size();
         ++spawn_index) {
        const SpawnRegion& spawn = building_.spawns[spawn_index];
        if (spawn.count <= 0) continue;
        const float low_x = spawn.area.x0 + config_.radius;
        const float high_x = spawn.area.x1 - config_.radius;
        const float low_y = spawn.area.y0 + config_.radius;
        const float high_y = spawn.area.y1 - config_.radius;
        if (high_x < low_x || high_y < low_y) {
            throw std::runtime_error("spawn region in room '" + spawn.room_id +
                                     "' is too small for the pedestrian radius");
        }
        std::uniform_real_distribution<float> x_distribution(low_x, high_x);
        std::uniform_real_distribution<float> y_distribution(low_y, high_y);
        for (int i = 0; i < spawn.count; ++i) {
            bool ok = false;
            float x = 0.0f, y = 0.0f;
            for (int attempt = 0; attempt < config_.max_spawn_attempts && !ok; ++attempt) {
                x = x_distribution(rng);
                y = y_distribution(rng);
                ok = valid_spawn_position(building_, barriers_, x, y, config_.radius,
                                          state, placed, spawn.room_index);
            }
            if (!ok) {
                throw std::runtime_error("cannot place crowd in room '" + spawn.room_id +
                                         "'; reduce count or radius");
            }
            state.state.x[static_cast<std::size_t>(placed)] = x;
            state.state.y[static_cast<std::size_t>(placed)] = y;
            state.state.vx[static_cast<std::size_t>(placed)] = 0.0f;
            state.state.vy[static_cast<std::size_t>(placed)] = 0.0f;
            state.state.preferred_speed[static_cast<std::size_t>(placed)] =
                config_.preferred_speed;
            state.state.radius[static_cast<std::size_t>(placed)] = config_.radius;
            state.state.active[static_cast<std::size_t>(placed)] = 1;
            state.room[static_cast<std::size_t>(placed)] = spawn.room_index;
            state.route_index[static_cast<std::size_t>(placed)] = 0;
            ++placed;
        }
    }
    if (static_cast<std::size_t>(placed) != agent_spawn_.size())
        throw std::runtime_error("spawn count mismatch");
    return state;
}

void BuildingSimulation::step(const BuildingState& current, BuildingState& next) const {
    const std::size_t count = current.state.size();
    if (next.state.size() != count || next.room.size() != count ||
        next.route_index.size() != count) {
        throw std::invalid_argument("building state buffer sizes differ");
    }
    if (count != agent_spawn_.size())
        throw std::invalid_argument("building state size does not match configured crowd");

    const int n = static_cast<int>(count);
    const ConstStateView current_view = view(current.state);
    const StateView next_view = view(next.state);
    for (int i = 0; i < n; ++i) {
        building_physics::update_one(
            i, n, physics_view_, current_view, next_view,
            current.room.data(), next.room.data(),
            current.route_index.data(), next.route_index.data(), config_);
    }
}

} // namespace pcap
