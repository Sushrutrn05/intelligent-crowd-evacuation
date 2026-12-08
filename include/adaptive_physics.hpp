#pragma once

#include "adaptive_config.hpp"
#include "building_physics.hpp"
#include "model.hpp"
#include "state.hpp"

namespace pcap {
namespace adaptive_physics {

struct Config {
    float dt = 0.02f;
    float mass = 80.0f;
    float relaxation_time = 0.5f;
    float max_speed = 2.5f;
    float interaction_strength = 200.0f;
    float interaction_range = 0.35f;
    float body_stiffness = 1200.0f;
    float interaction_cutoff = 2.0f;
    float wall_strength = 200.0f;
    float wall_range = 0.25f;
    float hazard_avoidance_strength = 0.0f;
    float hazard_speed_factor = 1.0f;
    float hazard_unsafe_threshold = 0.75f;
    int use_hazards = 0;
    int track_hazards = 0;
};

// Device-safe view of per-agent routes and dynamic hazards. The controller on
// the host writes target_exit/route offsets before each step; CUDA uploads the
// same POD layout to the device before launching the kernel.
struct View {
    const AdaptiveWaypointPOD* waypoints = nullptr;
    const int* agent_route_offset = nullptr;
    const int* agent_route_count = nullptr;
    const int* target_exit = nullptr;
    const HazardZonePOD* hazards = nullptr;
    int hazard_count = 0;
    float time = 0.0f;
};

PCAP_HD inline float zone_radius(const HazardZonePOD& zone, float time) {
    const float expanded = zone.radius + zone.spread_rate * time;
    return zone.max_radius > 0.0f ? fminf(zone.max_radius, expanded) : expanded;
}

PCAP_HD inline float zone_intensity(const HazardZonePOD& zone, float time) {
    const float value = zone.initial_intensity + zone.growth_rate * time;
    return clampf(value, 0.0f, zone.peak_intensity);
}

PCAP_HD inline float hazard_intensity_at(const View& view, float x, float y) {
    float total = 0.0f;
    for (int h = 0; h < view.hazard_count; ++h) {
        const HazardZonePOD& zone = view.hazards[h];
        const float radius = zone_radius(zone, view.time);
        if (radius <= building_physics::kEps) continue;
        const float dx = x - zone.x, dy = y - zone.y;
        const float distance = sqrtf(dx * dx + dy * dy);
        if (distance >= radius) continue;
        const float local = zone_intensity(zone, view.time) *
                            fmaxf(0.0f, 1.0f - distance / radius);
        total += local;
    }
    return clampf(total, 0.0f, 1.0f);
}

PCAP_HD inline void hazard_force(const View& view, float x, float y,
                                 float strength, float& fx, float& fy) {
    if (!view.hazards || view.hazard_count <= 0 || strength <= 0.0f) return;
    for (int h = 0; h < view.hazard_count; ++h) {
        const HazardZonePOD& zone = view.hazards[h];
        const float radius = zone_radius(zone, view.time);
        if (radius <= building_physics::kEps) continue;
        float dx = x - zone.x, dy = y - zone.y;
        float distance = sqrtf(dx * dx + dy * dy);
        if (distance >= radius) continue;
        if (distance < 1e-4f) { dx = 1.0f; dy = 0.0f; distance = 1.0f; }
        const float intensity = zone_intensity(zone, view.time) *
                                (1.0f - distance / radius);
        const float magnitude = strength * intensity / distance;
        fx += dx * magnitude;
        fy += dy * magnitude;
    }
}

// Shared adaptive movement update. Reads only current arrays and writes only
// slot i of next arrays. Same source is used by Sequential, OpenMP and CUDA.
PCAP_HD inline void update_one(int i, int n, const BuildingView& building,
                               const View& adaptive,
                               ConstStateView current, StateView next,
                               const int* current_room, int* next_room,
                               const int* current_route_index, int* next_route_index,
                               const int* current_target_exit, int* next_target_exit,
                               const int* current_route_offset, int* next_route_offset,
                               const int* current_route_count, int* next_route_count,
                               const int* current_exit_used, int* next_exit_used,
                               const std::uint8_t* current_unsafe, std::uint8_t* next_unsafe,
                               const float* current_last_reroute,
                               float* next_last_reroute,
                               const float* current_distance,
                               float* next_distance,
                               const float* current_exposure,
                               float* next_exposure,
                               const float* current_exposure_seconds,
                               float* next_exposure_seconds,
                               const float* current_evacuation_time,
                               float* next_evacuation_time,
                               const int* current_reroute_count,
                               int* next_reroute_count,
                               const Config& config) {
    next.preferred_speed[i] = current.preferred_speed[i];
    next.radius[i] = current.radius[i];
    next.active[i] = current.active[i];
    next.x[i] = current.x[i];
    next.y[i] = current.y[i];
    next.vx[i] = current.vx[i];
    next.vy[i] = current.vy[i];
    next_room[i] = current_room[i];
    next_route_index[i] = current_route_index[i];
    next_target_exit[i] = current_target_exit[i];
    next_route_offset[i] = current_route_offset[i];
    next_route_count[i] = current_route_count[i];
    next_exit_used[i] = -1;
    next_unsafe[i] = current_unsafe[i];
    next_last_reroute[i] = current_last_reroute[i];
    next_distance[i] = current_distance[i];
    next_exposure[i] = current_exposure[i];
    next_exposure_seconds[i] = current_exposure_seconds[i];
    next_evacuation_time[i] = current_evacuation_time[i];
    next_reroute_count[i] = current_reroute_count[i];
    if (!current.active[i]) {
        next_exit_used[i] = current_exit_used[i];
        return;
    }

    const int route_offset = current_route_offset[i];
    const int route_count = current_route_count[i];
    const AdaptiveWaypointPOD* route = adaptive.waypoints + route_offset;

    int route_index = current_route_index[i];
    while (route_index >= 0 && route_index < route_count &&
           route[route_index].exit_index < 0 &&
           current_room[i] == route[route_index].room_after) {
        ++route_index;
    }
    if (route_index < 0 || route_index >= route_count) {
        next_route_index[i] = route_index;
        return;
    }

    const AdaptiveWaypointPOD& waypoint = route[route_index];
    const float r = current.radius[i];
    const float x = current.x[i], y = current.y[i];
    const float mass = config.mass;
    const bool track_hazards = config.use_hazards || config.track_hazards;
    const float local_hazard = track_hazards
                                   ? hazard_intensity_at(adaptive, x, y)
                                   : 0.0f;
    const float speed_scale = config.use_hazards
                                  ? fmaxf(0.1f, 1.0f - local_hazard *
                                           (1.0f - config.hazard_speed_factor))
                                  : 1.0f;
    float ex, ey, distance;
    unit(waypoint.x - x, waypoint.y - y, i, -waypoint.exit_index - 1, ex, ey,
         distance);
    float fx = mass * (current.preferred_speed[i] * speed_scale * ex - current.vx[i]) /
               config.relaxation_time;
    float fy = mass * (current.preferred_speed[i] * speed_scale * ey - current.vy[i]) /
               config.relaxation_time;

    if (config.use_hazards)
        hazard_force(adaptive, x, y, config.hazard_avoidance_strength, fx, fy);

    for (int other = 0; other < n; ++other) {
        if (other == i || !current.active[other]) continue;
        const float dx = x - current.x[other];
        const float dy = y - current.y[other];
        const float separation = sqrtf(dx * dx + dy * dy);
        if (separation > config.interaction_cutoff) continue;
        bool interact = current_room[i] == current_room[other];
        if (!interact) {
            interact = building_physics::line_of_sight_clear(
                x, y, current.x[other], current.y[other], building);
        }
        if (!interact) continue;
        repulsion(dx, dy, separation - r - current.radius[other],
                                    i, other, config.interaction_strength,
                                    config.interaction_range, config.body_stiffness,
                                    fx, fy);
    }

    for (int barrier_index = 0; barrier_index < building.barrier_count;
         ++barrier_index) {
        const BuildingBarrier& wall = building.barriers[barrier_index];
        float cx, cy, t;
        building_physics::closest_point_on_segment(x, y, wall.x1, wall.y1, wall.x2,
                                                   wall.y2, cx, cy, t);
        const float dx = x - cx, dy = y - cy;
        const float separation = sqrtf(dx * dx + dy * dy);
        if (separation - r <= config.interaction_cutoff) {
            repulsion(dx, dy, separation - r, i,
                                        -1000 - barrier_index, config.wall_strength,
                                        config.wall_range, config.body_stiffness,
                                        fx, fy);
        }
    }
    for (int obstacle_index = 0; obstacle_index < building.obstacle_count;
         ++obstacle_index) {
        const BuildingObstacle& obstacle = building.obstacles[obstacle_index];
        const float dx = x - obstacle.x, dy = y - obstacle.y;
        const float separation = sqrtf(dx * dx + dy * dy);
        if (separation <= config.interaction_cutoff + obstacle.radius) {
            repulsion(dx, dy, separation - r - obstacle.radius, i,
                                        -2000 - obstacle_index, config.wall_strength,
                                        config.wall_range, config.body_stiffness,
                                        fx, fy);
        }
    }

    float vx = current.vx[i] + (fx / mass) * config.dt;
    float vy = current.vy[i] + (fy / mass) * config.dt;
    const float speed = sqrtf(vx * vx + vy * vy);
    if (speed > config.max_speed) {
        vx *= config.max_speed / speed;
        vy *= config.max_speed / speed;
    }
    float nx = x + vx * config.dt;
    float ny = y + vy * config.dt;

    bool exited = false;
    int used_exit = -1;
    for (int e = 0; e < building.exit_count; ++e) {
        const BuildingExit& exit = building.exits[e];
        if ((nx - x) * exit.nx + (ny - y) * exit.ny <= 0.0f) continue;
        if (building_physics::segments_intersect(x, y, nx, ny, exit.x1, exit.y1,
                                                  exit.x2, exit.y2)) {
            exited = true;
            used_exit = e;
            break;
        }
    }
    if (exited) {
        next.x[i] = nx;
        next.y[i] = ny;
        next.vx[i] = vx;
        next.vy[i] = vy;
        next.active[i] = 0;
        next_room[i] = -1;
        next_route_index[i] = route_index;
        next_exit_used[i] = used_exit;
        next_evacuation_time[i] = adaptive.time + config.dt;
        next_distance[i] += sqrtf((nx - x) * (nx - x) + (ny - y) * (ny - y));
        if (track_hazards) {
            const float end_hazard = hazard_intensity_at(adaptive, nx, ny);
            next_exposure[i] += 0.5f * (local_hazard + end_hazard) * config.dt;
            if (local_hazard > 0.0f || end_hazard > 0.0f)
                next_exposure_seconds[i] += config.dt;
        }
        // Route-level unsafe classification belongs to the controller. Physics
        // must not silently clear it just because the agent left a hazard cell.
        return;
    }

    const float old_x = x, old_y = y;
    for (int pass = 0; pass < 3; ++pass) {
        for (int barrier_index = 0; barrier_index < building.barrier_count;
             ++barrier_index) {
            building_physics::resolve_barrier(building.barriers[barrier_index],
                                              old_x, old_y, nx, ny, vx, vy, r);
        }
        for (int obstacle_index = 0; obstacle_index < building.obstacle_count;
             ++obstacle_index) {
            building_physics::resolve_obstacle(building.obstacles[obstacle_index],
                                               nx, ny, vx, vy, r, i, obstacle_index);
        }
    }

    const int old_room = current_room[i];
    int new_room = building_physics::room_at(building, nx, ny);
    bool allowed = false;
    if (new_room < 0) {
        allowed = false;
    } else if (new_room == old_room) {
        allowed = true;
    } else if (old_room >= 0 &&
               building_physics::crosses_open_door(building, old_room, new_room,
                                                   old_x, old_y, nx, ny)) {
        allowed = true;
    }
    if (!allowed) {
        nx = old_x;
        ny = old_y;
        vx = 0.0f;
        vy = 0.0f;
        new_room = old_room;
    }

    next.x[i] = nx;
    next.y[i] = ny;
    next.vx[i] = vx;
    next.vy[i] = vy;
    next_room[i] = new_room;
    while (route_index < route_count && route[route_index].exit_index < 0 &&
           new_room == route[route_index].room_after) {
        ++route_index;
    }
    next_route_index[i] = route_index;
    next_distance[i] += sqrtf((nx - x) * (nx - x) + (ny - y) * (ny - y));
    if (track_hazards) {
        const float end_hazard = hazard_intensity_at(adaptive, nx, ny);
        next_exposure[i] += 0.5f * (local_hazard + end_hazard) * config.dt;
        if (local_hazard > 0.0f || end_hazard > 0.0f)
            next_exposure_seconds[i] += config.dt;
    }
}

} // namespace adaptive_physics
} // namespace pcap
