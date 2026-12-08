#include "adaptive_simulation.hpp"

#include "adaptive_physics.hpp"
#include "model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace pcap {
namespace {

constexpr float kEps = 1e-4f;

float distance_point_to_point(float ax, float ay, float bx, float by) {
    return std::sqrt((ax - bx) * (ax - bx) + (ay - by) * (ay - by));
}

int room_exit_index(int room, int exit_index, int exit_count) {
    return room * exit_count + exit_index;
}

} // namespace

AdaptiveSimulation::AdaptiveSimulation(const Building& building,
                                       const BuildingSimConfig& config,
                                       const AdaptiveConfig& adaptive)
    : base_(building, config), adaptive_(adaptive) {
    validate_adaptive_config(adaptive_);
    build_hazards();
    build_room_exit_routes();
    adaptive_view_.waypoints = route_waypoints_.data();
    adaptive_view_.waypoint_count = static_cast<int>(route_waypoints_.size());
    adaptive_view_.room_exit_routes = room_exit_routes_.data();
    adaptive_view_.hazards = hazards_.data();
    adaptive_view_.hazard_count = static_cast<int>(hazards_.size());
}

void AdaptiveSimulation::build_hazards() {
    hazards_.clear();
    hazards_.reserve(adaptive_.hazards.size());
    for (const HazardZoneConfig& zone : adaptive_.hazards) {
        HazardZonePOD pod;
        pod.x = zone.x;
        pod.y = zone.y;
        pod.radius = zone.radius;
        pod.initial_intensity = zone.initial_intensity;
        pod.peak_intensity = zone.peak_intensity;
        pod.growth_rate = zone.growth_rate;
        pod.spread_rate = zone.spread_rate;
        pod.max_radius = zone.max_radius;
        hazards_.push_back(pod);
    }
}

void AdaptiveSimulation::build_room_exit_routes() {
    const Building& building = base_.building();
    const BuildingConnectivity& connectivity = base_.connectivity();
    const std::size_t room_count = building.rooms.size();
    const std::size_t exit_count = building.exits.size();
    room_exit_routes_.assign(room_count * exit_count, {});
    route_waypoints_.clear();

    if (room_count == 0 || exit_count == 0) return;

    for (std::size_t room_index = 0; room_index < room_count; ++room_index) {
        // BFS from room to all rooms through open doors, then attach exits.
        std::vector<int> distance(room_count, std::numeric_limits<int>::max());
        std::vector<int> parent_room(room_count, -1);
        std::queue<int> pending;
        distance[room_index] = 0;
        pending.push(static_cast<int>(room_index));
        while (!pending.empty()) {
            const int room = pending.front();
            pending.pop();
            const auto& neighbors = connectivity.room_neighbors[static_cast<std::size_t>(room)];
            for (int neighbor : neighbors) {
                auto& d = distance[static_cast<std::size_t>(neighbor)];
                if (d != std::numeric_limits<int>::max()) continue;
                d = distance[static_cast<std::size_t>(room)] + 1;
                parent_room[static_cast<std::size_t>(neighbor)] = room;
                pending.push(neighbor);
            }
        }

        for (std::size_t exit_index = 0; exit_index < exit_count; ++exit_index) {
            RoomExitRoutePOD route;
            route.offset = static_cast<int>(route_waypoints_.size());
            route.count = 0;
            route.distance = std::numeric_limits<float>::infinity();
            route.reachable = 0;

            const ExitConnection& connection = connectivity.exits[exit_index];
            const int exit_room = connection.room;
            if (exit_room < 0 ||
                distance[static_cast<std::size_t>(exit_room)] ==
                    std::numeric_limits<int>::max()) {
                room_exit_routes_[room_exit_index(static_cast<int>(room_index),
                                                  static_cast<int>(exit_index),
                                                  static_cast<int>(exit_count))] = route;
                continue;
            }

            // Reconstruct room path.
            std::vector<int> room_path;
            for (int room = exit_room; room >= 0;
                 room = parent_room[static_cast<std::size_t>(room)])
                room_path.push_back(room);
            std::reverse(room_path.begin(), room_path.end());

            float path_distance = 0.0f;
            const Rect& start_rect = building.rooms[room_index].area;
            float prev_x = (start_rect.x0 + start_rect.x1) * 0.5f;
            float prev_y = (start_rect.y0 + start_rect.y1) * 0.5f;

            bool valid = true;
            for (std::size_t k = 0; k + 1 < room_path.size(); ++k) {
                int door_idx = -1;
                const int from = room_path[k];
                const int to = room_path[k + 1];
                for (const DoorConnection& door : connectivity.doors) {
                    if (!door.open) continue;
                    const bool connects =
                        (door.room_a == from && door.room_b == to) ||
                        (door.room_a == to && door.room_b == from);
                    if (connects) { door_idx = door.door; break; }
                }
                if (door_idx < 0) { valid = false; break; }
                const Door& door = building.doors[static_cast<std::size_t>(door_idx)];
                AdaptiveWaypointPOD wp;
                wp.x = (door.x1 + door.x2) * 0.5f;
                wp.y = (door.y1 + door.y2) * 0.5f;
                wp.room_after = to;
                wp.exit_index = -1;
                path_distance += distance_point_to_point(prev_x, prev_y, wp.x, wp.y);
                prev_x = wp.x;
                prev_y = wp.y;
                route_waypoints_.push_back(wp);
                ++route.count;
            }
            if (!valid) {
                // Roll back waypoints added for this invalid route.
                route_waypoints_.resize(static_cast<std::size_t>(route.offset));
                route.count = 0;
                room_exit_routes_[room_exit_index(static_cast<int>(room_index),
                                                  static_cast<int>(exit_index),
                                                  static_cast<int>(exit_count))] = route;
                continue;
            }

            const Exit& exit = building.exits[exit_index];
            AdaptiveWaypointPOD exit_wp;
            exit_wp.x = (exit.x1 + exit.x2) * 0.5f;
            exit_wp.y = (exit.y1 + exit.y2) * 0.5f;
            exit_wp.room_after = -1;
            exit_wp.exit_index = static_cast<int>(exit_index);
            path_distance += distance_point_to_point(prev_x, prev_y, exit_wp.x, exit_wp.y);
            route_waypoints_.push_back(exit_wp);
            ++route.count;
            route.distance = path_distance;
            route.reachable = 1;
            room_exit_routes_[room_exit_index(static_cast<int>(room_index),
                                              static_cast<int>(exit_index),
                                              static_cast<int>(exit_count))] = route;
        }
    }

    adaptive_view_.waypoints = route_waypoints_.data();
    adaptive_view_.waypoint_count = static_cast<int>(route_waypoints_.size());
    adaptive_view_.room_exit_routes = room_exit_routes_.data();
}

const RoomExitRoutePOD& AdaptiveSimulation::room_exit_route(int room,
                                                             int exit_index) const {
    const int exit_count = static_cast<int>(base_.building().exits.size());
    if (room < 0 || room >= static_cast<int>(base_.building().rooms.size()) ||
        exit_index < 0 || exit_index >= exit_count) {
        throw std::out_of_range("room/exit route index out of range");
    }
    return room_exit_routes_[static_cast<std::size_t>(
        room_exit_index(room, exit_index, exit_count))];
}

int AdaptiveSimulation::route_offset_for(int room, int exit_index) const {
    return room_exit_route(room, exit_index).offset;
}

int AdaptiveSimulation::route_count_for(int room, int exit_index) const {
    return room_exit_route(room, exit_index).count;
}

float AdaptiveSimulation::zone_hazard_at(int zone, float x, float y,
                                          float time) const {
    if (zone < 0 || zone >= static_cast<int>(hazards_.size())) return 0.0f;
    adaptive_physics::View view;
    view.hazards = hazards_.data();
    view.hazard_count = 1;
    view.time = time;
    // Use a one-zone view by temporarily selecting the requested zone pointer.
    view.hazards = hazards_.data() + zone;
    return adaptive_physics::hazard_intensity_at(view, x, y);
}

float AdaptiveSimulation::hazard_intensity_at(float x, float y, float time) const {
    adaptive_physics::View view;
    view.hazards = hazards_.data();
    view.hazard_count = static_cast<int>(hazards_.size());
    view.time = time;
    return adaptive_physics::hazard_intensity_at(view, x, y);
}

float AdaptiveSimulation::route_hazard(int room, int exit_index, float time) const {
    if (exit_index < 0 || exit_index >= static_cast<int>(base_.building().exits.size()))
        return 0.0f;
    int current_room = room;
    float worst = hazard_intensity_at(
        (base_.building().rooms[static_cast<std::size_t>(current_room)].area.x0 +
         base_.building().rooms[static_cast<std::size_t>(current_room)].area.x1) * 0.5f,
        (base_.building().rooms[static_cast<std::size_t>(current_room)].area.y0 +
         base_.building().rooms[static_cast<std::size_t>(current_room)].area.y1) * 0.5f,
        time);
    const auto& route = room_exit_route(room, exit_index);
    for (int wi = 0; wi < route.count; ++wi) {
        const auto& wp = route_waypoints_[static_cast<std::size_t>(route.offset + wi)];
        worst = std::max(worst, hazard_intensity_at(wp.x, wp.y, time));
        if (wp.room_after >= 0) current_room = wp.room_after;
    }
    (void)current_room;
    return worst;
}

void AdaptiveSimulation::refresh_adaptive_view(const AdaptiveState& state) const {
    adaptive_view_.waypoints = route_waypoints_.data();
    adaptive_view_.waypoint_count = static_cast<int>(route_waypoints_.size());
    adaptive_view_.room_exit_routes = room_exit_routes_.data();
    adaptive_view_.hazards = hazards_.data();
    adaptive_view_.hazard_count = static_cast<int>(hazards_.size());
    adaptive_view_.agent_route_offset = state.agent_route_offset.data();
    adaptive_view_.agent_route_count = state.agent_route_count.data();
    adaptive_view_.agent_target_exit = state.target_exit.data();
}

AdaptiveState AdaptiveSimulation::initialize() const {
    AdaptiveState state;
    state.building = base_.initialize();
    const std::size_t n = state.building.state.size();
    state.target_exit.assign(n, -1);
    state.agent_route_offset.assign(n, 0);
    state.agent_route_count.assign(n, 0);
    state.exit_used.assign(n, -1);
    state.unsafe_route.assign(n, 0);
    state.last_reroute_time.assign(n, -1e9f);
    state.distance_traveled.assign(n, 0.0f);
    state.hazard_exposure.assign(n, 0.0f);
    state.hazard_exposure_seconds.assign(n, 0.0f);
    state.evacuation_time.assign(n, -1.0f);
    state.reroute_count.assign(n, 0);
    state.no_safe_route.assign(n, 0);
    state.emergency_fallback.assign(n, 0);
    state.trapped.assign(n, 0);
    state.fallback_count.assign(n, 0);

    const bool hazards_present = !hazards_.empty();
    for (std::size_t i = 0; i < n; ++i) {
        const int room = state.building.room[i];
        const int spawn_index = base_.agent_spawn()[i];
        const SpawnRoute& spawn_route =
            base_.spawn_routes()[static_cast<std::size_t>(spawn_index)];
        int target_exit = -1;
        int reachable_count = 0;
        int safe_count = 0;
        if (room >= 0) {
            if (spawn_route.target_exit >= 0) {
                const RoomExitRoutePOD& preferred =
                    room_exit_route(room, spawn_route.target_exit);
                if (preferred.reachable && preferred.count > 0)
                    target_exit = spawn_route.target_exit;
            }
            for (std::size_t e = 0; e < base_.building().exits.size(); ++e) {
                const RoomExitRoutePOD& r = room_exit_route(room, static_cast<int>(e));
                if (!r.reachable || r.count <= 0) continue;
                ++reachable_count;
                if (target_exit < 0) target_exit = static_cast<int>(e);
                if (hazards_present &&
                    route_hazard(room, static_cast<int>(e), 0.0f) <
                        adaptive_.hazard_unsafe_threshold) {
                    ++safe_count;
                }
            }
        }

        state.trapped[i] = reachable_count == 0 ? 1 : 0;
        state.no_safe_route[i] =
            (reachable_count == 0 || (hazards_present && safe_count == 0)) ? 1 : 0;
        state.target_exit[i] = target_exit;
        if (target_exit >= 0 && room >= 0) {
            const RoomExitRoutePOD& r = room_exit_route(room, target_exit);
            state.agent_route_offset[i] = r.offset;
            state.agent_route_count[i] = r.count;
        } else {
            state.agent_route_offset[i] = 0;
            state.agent_route_count[i] = 0;
        }
        state.building.route_index[i] = 0;
        state.unsafe_route[i] =
            (hazards_present && target_exit >= 0 && room >= 0 &&
             route_hazard(room, target_exit, 0.0f) >=
                 adaptive_.hazard_unsafe_threshold)
                ? 1
                : 0;
        // Initial placement only classifies safety. Emergency fallback is a
        // controller decision and stays off until the hazard-aware controller
        // explicitly enters it.
        state.emergency_fallback[i] = 0;
        state.fallback_count[i] = 0;
    }
    refresh_adaptive_view(state);
    return state;
}

std::vector<float> AdaptiveSimulation::compute_exit_costs(const AdaptiveState& state,
                                                          int agent_index, int step,
                                                          bool include_hazards) const {
    const Building& building = base_.building();
    const std::size_t exit_count = building.exits.size();
    std::vector<float> costs(exit_count, std::numeric_limits<float>::infinity());
    if (agent_index < 0 || agent_index >= static_cast<int>(state.building.state.size()))
        return costs;
    if (!state.building.state.active[static_cast<std::size_t>(agent_index)]) return costs;

    const int room = state.building.room[static_cast<std::size_t>(agent_index)];
    if (room < 0) return costs;
    const float now = static_cast<float>(step) * config().dt;
    const float x = state.building.state.x[static_cast<std::size_t>(agent_index)];
    const float y = state.building.state.y[static_cast<std::size_t>(agent_index)];

    std::vector<int> exit_queue(exit_count, 0);
    std::vector<int> exit_assigned(exit_count, 0);
    std::vector<int> room_occupancy(building.rooms.size(), 0);
    for (std::size_t i = 0; i < state.building.state.size(); ++i) {
        if (!state.building.state.active[i]) continue;
        const int r = state.building.room[i];
        if (r >= 0 && r < static_cast<int>(room_occupancy.size())) ++room_occupancy[r];
        const int te = state.target_exit[i];
        if (te >= 0 && te < static_cast<int>(exit_count)) {
            ++exit_assigned[static_cast<std::size_t>(te)];
            const Exit& exit = building.exits[static_cast<std::size_t>(te)];
            const float ex = (exit.x1 + exit.x2) * 0.5f;
            const float ey = (exit.y1 + exit.y2) * 0.5f;
            if (distance_point_to_point(state.building.state.x[i], state.building.state.y[i],
                                        ex, ey) <= adaptive_.exit_queue_radius) {
                ++exit_queue[static_cast<std::size_t>(te)];
            }
        }
    }

    float max_dist = 1.0f;
    for (std::size_t e = 0; e < exit_count; ++e) {
        const auto& route = room_exit_route(room, static_cast<int>(e));
        if (!route.reachable) continue;
        const Exit& exit = building.exits[e];
        const float ex = (exit.x1 + exit.x2) * 0.5f;
        const float ey = (exit.y1 + exit.y2) * 0.5f;
        const float d = distance_point_to_point(x, y, ex, ey) + route.distance;
        max_dist = std::max(max_dist, d);
    }

    for (std::size_t e = 0; e < exit_count; ++e) {
        const auto& route = room_exit_route(room, static_cast<int>(e));
        if (!route.reachable || route.count <= 0) continue;
        const Exit& exit = building.exits[e];
        const float ex = (exit.x1 + exit.x2) * 0.5f;
        const float ey = (exit.y1 + exit.y2) * 0.5f;
        const float dist = distance_point_to_point(x, y, ex, ey) + route.distance;
        const float dist_norm = dist / max_dist;
        const float queue_norm = static_cast<float>(exit_queue[e]) /
                                 std::max(1.0f, adaptive_.congestion_capacity);
        const float congestion_norm = static_cast<float>(exit_assigned[e]) /
                                      std::max(1.0f, adaptive_.congestion_capacity * 4.0f);

        float density_norm = 0.0f;
        // Approximate corridor/route density by occupancy of rooms touched by the route.
        std::vector<char> seen(building.rooms.size(), 0);
        int room_samples = 0;
        float density_sum = 0.0f;
        auto add_room_density = [&](int rid) {
            if (rid < 0 || rid >= static_cast<int>(building.rooms.size())) return;
            if (seen[static_cast<std::size_t>(rid)]) return;
            seen[static_cast<std::size_t>(rid)] = 1;
            const Rect& area = building.rooms[static_cast<std::size_t>(rid)].area;
            const float area_m2 = std::max(1.0f, area.width() * area.height());
            density_sum += static_cast<float>(room_occupancy[static_cast<std::size_t>(rid)]) / area_m2;
            ++room_samples;
        };
        add_room_density(room);
        for (int wi = 0; wi < route.count; ++wi) {
            const auto& wp = route_waypoints_[static_cast<std::size_t>(route.offset + wi)];
            if (wp.room_after >= 0) add_room_density(wp.room_after);
        }
        if (room_samples > 0) density_norm = std::clamp(density_sum / room_samples, 0.0f, 2.0f);

        float hazard_norm = 0.0f;
        if (include_hazards && adaptive_.hazard_weight > 0.0f) {
            float max_hazard = hazard_intensity_at(x, y, now);
            for (int wi = 0; wi < route.count; ++wi) {
                const auto& wp = route_waypoints_[static_cast<std::size_t>(route.offset + wi)];
                max_hazard = std::max(max_hazard, hazard_intensity_at(wp.x, wp.y, now));
            }
            hazard_norm = std::clamp(max_hazard, 0.0f, 1.0f);
        }

        float cost = adaptive_.distance_weight * dist_norm +
                     adaptive_.congestion_weight * congestion_norm +
                     adaptive_.queue_weight * queue_norm +
                     adaptive_.density_weight * density_norm +
                     adaptive_.hazard_weight * hazard_norm;
        // Strongly penalize exits whose immediate area is unsafe, but don't make
        // them impossible when all routes are hazardous.
        if (include_hazards) {
            const float exit_hazard = hazard_intensity_at(ex, ey, now);
            if (exit_hazard >= adaptive_.hazard_unsafe_threshold) cost += 10.0f + exit_hazard;
        }
        costs[e] = cost;
    }
    return costs;
}

void AdaptiveSimulation::apply_controller(AdaptiveState& state, int step) const {
    const std::size_t n = state.building.state.size();
    const std::size_t exit_count = base_.building().exits.size();
    if (n == 0 || exit_count == 0) return;
    if (step < 0) step = 0;
    if (step % adaptive_.recalculation_interval != 0) return;

    const float now = static_cast<float>(step) * config().dt;
    const bool dynamic_routing =
        adaptive_.strategy != AdaptiveStrategy::Baseline;
    const bool hazard_routing =
        adaptive_.strategy == AdaptiveStrategy::CongestionHazardAware;
    const bool hazards_present = !hazards_.empty();

    for (std::size_t i = 0; i < n; ++i) {
        if (!state.building.state.active[i]) continue;
        const int room = state.building.room[i];
        if (room < 0) {
            state.trapped[i] = 1;
            state.no_safe_route[i] = 1;
            state.emergency_fallback[i] = 0;
            continue;
        }

        // Reachability and per-route safety are evaluated explicitly. A route
        // is never treated as safe just because a hazard penalty is finite.
        std::vector<char> reachable(exit_count, 0);
        std::vector<char> safe(exit_count, 0);
        int reachable_count = 0;
        int safe_count = 0;
        for (std::size_t e = 0; e < exit_count; ++e) {
            const RoomExitRoutePOD& route = room_exit_route(room, static_cast<int>(e));
            if (!route.reachable || route.count <= 0) continue;
            reachable[e] = 1;
            ++reachable_count;
            const bool route_safe =
                !hazards_present ||
                route_hazard(room, static_cast<int>(e), now) <
                    adaptive_.hazard_unsafe_threshold;
            if (route_safe) {
                safe[e] = 1;
                ++safe_count;
            }
        }

        if (reachable_count == 0) {
            // Physically trapped: no exit can be reached from this room. Stop
            // the stale route once and do not create a reroute loop.
            state.trapped[i] = 1;
            state.no_safe_route[i] = 1;
            state.emergency_fallback[i] = 0;
            state.unsafe_route[i] = 0;
            state.target_exit[i] = -1;
            state.agent_route_offset[i] = 0;
            state.agent_route_count[i] = 0;
            state.building.route_index[i] = 0;
            continue;
        }

        state.trapped[i] = 0;
        const bool no_safe = hazards_present && safe_count == 0;
        state.no_safe_route[i] = no_safe ? 1 : 0;

        const int current_exit = state.target_exit[i];
        const bool current_valid =
            current_exit >= 0 && current_exit < static_cast<int>(exit_count) &&
            reachable[static_cast<std::size_t>(current_exit)];
        const bool current_safe =
            current_valid &&
            (!hazards_present || safe[static_cast<std::size_t>(current_exit)]);

        // Keep the route-level classification truthful even for the baseline
        // strategy, which never reroutes but must not hide an unsafe route.
        if (current_valid) {
            state.unsafe_route[i] = current_safe ? 0 : 1;
        } else {
            state.unsafe_route[i] = 0;
        }

        if (!dynamic_routing) {
            // Baseline: static nearest-exit route, safety flags only.
            state.emergency_fallback[i] = 0;
            continue;
        }

        const std::vector<float> costs =
            compute_exit_costs(state, static_cast<int>(i), step, hazard_routing);
        const bool fallback_mode = hazard_routing && no_safe;
        const bool safe_only = hazard_routing && hazards_present && safe_count > 0;

        int best_exit = -1;
        float best_cost = std::numeric_limits<float>::infinity();
        for (std::size_t e = 0; e < exit_count; ++e) {
            if (!reachable[e]) continue;
            if (safe_only && !safe[e]) continue;
            if (!std::isfinite(costs[e])) continue;
            if (costs[e] < best_cost) {
                best_cost = costs[e];
                best_exit = static_cast<int>(e);
            }
        }
        if (best_exit < 0) {
            // Defensive fallback: never leave a mobile agent without a route
            // when at least one exit is physically reachable.
            for (std::size_t e = 0; e < exit_count; ++e) {
                if (reachable[e]) {
                    best_exit = static_cast<int>(e);
                    break;
                }
            }
        }
        if (best_exit < 0) {
            state.trapped[i] = 1;
            state.no_safe_route[i] = 1;
            continue;
        }

        auto apply_route = [&](int exit_index) {
            const RoomExitRoutePOD& route = room_exit_route(room, exit_index);
            if (!route.reachable || route.count <= 0) return false;
            state.target_exit[i] = exit_index;
            state.agent_route_offset[i] = route.offset;
            state.agent_route_count[i] = route.count;
            state.building.route_index[i] = 0;
            state.last_reroute_time[i] = now;
            ++state.reroute_count[i];
            return true;
        };

        if (fallback_mode) {
            // All routes are hazardous. Enter the least-bad reachable route
            // once and keep it for the rest of the fallback episode. The best
            // unsafe exit can change as queue counts move, so switching on
            // every evaluation would oscillate forever. Reselect only when the
            // current route becomes physically unreachable.
            const bool entering_fallback = !state.emergency_fallback[i];
            if (!current_valid && best_exit >= 0) apply_route(best_exit);
            state.emergency_fallback[i] = 1;
            state.no_safe_route[i] = 1;
            state.unsafe_route[i] = 1;
            if (entering_fallback) ++state.fallback_count[i];
            continue;
        }

        // A safe route exists (or hazards are disabled for routing). Safety
        // overrides hysteresis: an agent on an unsafe route is moved to a safe
        // one immediately.
        state.emergency_fallback[i] = 0;
        const bool force_change =
            !current_valid || (hazard_routing && hazards_present && !current_safe);
        if (!force_change) {
            const float since = now - state.last_reroute_time[i];
            if (since < adaptive_.hysteresis_seconds) continue;
            const float current_cost =
                current_valid
                    ? costs[static_cast<std::size_t>(current_exit)]
                    : std::numeric_limits<float>::infinity();
            const bool significantly_better =
                best_exit != current_exit && std::isfinite(current_cost) &&
                best_cost + adaptive_.reroute_margin < current_cost;
            if (!significantly_better) continue;
        }
        if (!apply_route(best_exit)) continue;
        state.unsafe_route[i] =
            (hazards_present &&
             !safe[static_cast<std::size_t>(best_exit)])
                ? 1
                : 0;
        // `no_safe_route` describes the room, not the selected route. Keep the
        // truthful classification computed above even when a congestion-only
        // strategy still routes through an unsafe exit.
        state.no_safe_route[i] = no_safe ? 1 : 0;
    }
}

AdaptiveStepMetrics AdaptiveSimulation::metrics(const AdaptiveState& state, int step) const {
    AdaptiveStepMetrics m;
    const std::size_t n = state.building.state.size();
    const std::size_t exit_count = base_.building().exits.size();
    m.exit_usage.assign(exit_count, 0);
    m.exit_queue.assign(exit_count, 0);
    m.exit_congestion.assign(exit_count, 0.0f);

    int active = 0;
    double travel_sum = 0.0;
    double exposure_sum = 0.0;
    double exposure_seconds_sum = 0.0;
    double evacuation_time_sum = 0.0;
    int evacuated_with_time = 0;
    int reroutes = 0;
    int unsafe = 0;
    int no_safe = 0;
    int trapped = 0;
    int emergency = 0;
    int fallback_decisions = 0;
    std::vector<int> room_counts(base_.building().rooms.size(), 0);
    for (std::size_t i = 0; i < n; ++i) {
        reroutes += state.reroute_count[i];
        fallback_decisions += state.fallback_count[i];
        if (state.unsafe_route[i]) ++unsafe;
        // Travel and exposure are cumulative per agent. Average them over every
        // agent so a final run is comparable even when only a few agents remain.
        travel_sum += state.distance_traveled[i];
        exposure_sum += state.hazard_exposure[i];
        exposure_seconds_sum += state.hazard_exposure_seconds[i];
        if (!state.building.state.active[i]) {
            if (state.evacuation_time[i] >= 0.0f) {
                evacuation_time_sum += state.evacuation_time[i];
                ++evacuated_with_time;
            }
            if (state.exit_used[i] >= 0 &&
                state.exit_used[i] < static_cast<int>(exit_count))
                ++m.exit_usage[static_cast<std::size_t>(state.exit_used[i])];
            continue;
        }
        ++active;
        if (state.no_safe_route[i]) ++no_safe;
        if (state.trapped[i]) ++trapped;
        if (state.emergency_fallback[i]) ++emergency;
        const int room = state.building.room[i];
        if (room >= 0 && room < static_cast<int>(room_counts.size())) ++room_counts[room];
        const int te = state.target_exit[i];
        if (te >= 0 && te < static_cast<int>(exit_count)) {
            const Exit& exit = base_.building().exits[static_cast<std::size_t>(te)];
            const float ex = (exit.x1 + exit.x2) * 0.5f;
            const float ey = (exit.y1 + exit.y2) * 0.5f;
            const float d = distance_point_to_point(state.building.state.x[i],
                                                   state.building.state.y[i], ex, ey);
            if (d <= adaptive_.exit_queue_radius)
                ++m.exit_queue[static_cast<std::size_t>(te)];
        }
    }

    m.active = active;
    m.exited = static_cast<int>(n) - active;
    m.evacuation_fraction = n == 0 ? 1.0f : static_cast<float>(m.exited) / static_cast<float>(n);
    m.average_travel_distance =
        n == 0 ? 0.0f : static_cast<float>(travel_sum / static_cast<double>(n));
    m.average_hazard_exposure =
        n == 0 ? 0.0f : static_cast<float>(exposure_sum / static_cast<double>(n));
    m.average_hazard_exposure_seconds =
        n == 0 ? 0.0f : static_cast<float>(exposure_seconds_sum / static_cast<double>(n));
    m.average_evacuation_time =
        evacuated_with_time == 0
            ? 0.0f
            : static_cast<float>(evacuation_time_sum /
                                 static_cast<double>(evacuated_with_time));
    m.reroutes = reroutes;
    m.unsafe_routes = unsafe;
    m.no_safe_route = no_safe;
    m.trapped = trapped;
    m.emergency_fallback = emergency;
    m.fallback_decisions = fallback_decisions;

    double congestion_sum = 0.0;
    for (std::size_t e = 0; e < exit_count; ++e) {
        m.exit_congestion[e] = static_cast<float>(m.exit_queue[e]) /
                               std::max(1.0f, adaptive_.congestion_capacity);
        m.max_exit_congestion = std::max(m.max_exit_congestion, m.exit_congestion[e]);
        congestion_sum += m.exit_congestion[e];
    }
    m.mean_exit_utilization =
        exit_count == 0 ? 0.0f : static_cast<float>(congestion_sum / exit_count);

    double density_sum = 0.0;
    int density_rooms = 0;
    for (std::size_t r = 0; r < base_.building().rooms.size(); ++r) {
        const Rect& area = base_.building().rooms[r].area;
        const float a = std::max(1.0f, area.width() * area.height());
        density_sum += static_cast<float>(room_counts[r]) / a;
        ++density_rooms;
    }
    m.mean_room_density = density_rooms == 0 ? 0.0f : static_cast<float>(density_sum / density_rooms);
    (void)step;
    return m;
}

void AdaptiveSimulation::step(const AdaptiveState& current, AdaptiveState& next,
                              int step) const {
    const std::size_t n = current.building.state.size();
    if (next.building.state.size() != n || next.building.room.size() != n ||
        next.building.route_index.size() != n || next.target_exit.size() != n ||
        next.agent_route_offset.size() != n || next.agent_route_count.size() != n ||
        next.exit_used.size() != n || next.unsafe_route.size() != n ||
        next.last_reroute_time.size() != n || next.distance_traveled.size() != n ||
        next.hazard_exposure.size() != n || next.hazard_exposure_seconds.size() != n ||
        next.evacuation_time.size() != n || next.reroute_count.size() != n ||
        next.no_safe_route.size() != n || next.emergency_fallback.size() != n ||
        next.trapped.size() != n || next.fallback_count.size() != n) {
        throw std::invalid_argument("adaptive state buffer sizes differ");
    }

    // Controller reads current state and writes routing decisions into next's
    // routing fields, then physics reads current + next routing fields.
    next = current;
    apply_controller(next, step);
    refresh_adaptive_view(next);

    adaptive_physics::View aview;
    aview.waypoints = route_waypoints_.data();
    aview.agent_route_offset = next.agent_route_offset.data();
    aview.agent_route_count = next.agent_route_count.data();
    aview.target_exit = next.target_exit.data();
    aview.hazards = hazards_.data();
    aview.hazard_count = static_cast<int>(hazards_.size());
    aview.time = static_cast<float>(step) * config().dt;

    adaptive_physics::Config pcfg;
    pcfg.dt = config().dt;
    pcfg.mass = config().mass;
    pcfg.relaxation_time = config().relaxation_time;
    pcfg.max_speed = config().max_speed;
    pcfg.interaction_strength = config().interaction_strength;
    pcfg.interaction_range = config().interaction_range;
    pcfg.body_stiffness = config().body_stiffness;
    pcfg.interaction_cutoff = config().interaction_cutoff;
    pcfg.wall_strength = config().wall_strength;
    pcfg.wall_range = config().wall_range;
    pcfg.hazard_avoidance_strength = adaptive_.hazard_avoidance_strength;
    pcfg.hazard_speed_factor = adaptive_.hazard_speed_factor;
    pcfg.hazard_unsafe_threshold = adaptive_.hazard_unsafe_threshold;
    pcfg.use_hazards =
        adaptive_.strategy == AdaptiveStrategy::CongestionHazardAware ? 1 : 0;
    pcfg.track_hazards = hazards_.empty() ? 0 : 1;

    const ConstStateView current_view = view(current.building.state);
    const StateView next_view = view(next.building.state);
    const int count = static_cast<int>(n);
    for (int i = 0; i < count; ++i) {
        adaptive_physics::update_one(
            i, count, physics_view(), aview, current_view, next_view,
            current.building.room.data(), next.building.room.data(),
            next.building.route_index.data(), next.building.route_index.data(),
            next.target_exit.data(), next.target_exit.data(),
            next.agent_route_offset.data(), next.agent_route_offset.data(),
            next.agent_route_count.data(), next.agent_route_count.data(),
            current.exit_used.data(), next.exit_used.data(),
            next.unsafe_route.data(), next.unsafe_route.data(),
            next.last_reroute_time.data(), next.last_reroute_time.data(),
            current.distance_traveled.data(), next.distance_traveled.data(),
            current.hazard_exposure.data(), next.hazard_exposure.data(),
            current.hazard_exposure_seconds.data(), next.hazard_exposure_seconds.data(),
            current.evacuation_time.data(), next.evacuation_time.data(),
            next.reroute_count.data(), next.reroute_count.data(), pcfg);
    }
}

} // namespace pcap
