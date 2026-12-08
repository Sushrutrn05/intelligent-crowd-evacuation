#pragma once

#include "model.hpp"
#include "state.hpp"

#include <cstdint>

namespace pcap {

// Physics and run controls for the building simulation. The legacy Config is
// still accepted as a source of shared force constants, but the building scene
// itself (rooms, doors, exits, spawns) comes from Building.
struct BuildingSimConfig {
    int steps = 500;
    int snapshot_interval = 10;
    int stop_when_empty = 0;
    std::uint32_t seed = 42;
    float dt = 0.02f;
    float radius = 0.22f;
    float preferred_speed = 1.3f;
    float mass = 80.0f;
    float relaxation_time = 0.5f;
    float max_speed = 2.5f;
    float interaction_strength = 200.0f;
    float interaction_range = 0.35f;
    float body_stiffness = 1200.0f;
    float interaction_cutoff = 2.0f;
    float wall_strength = 200.0f;
    float wall_range = 0.25f;
    int max_spawn_attempts = 200000;
};

// Device-safe building records. The host Building owns strings and vectors;
// these fixed-layout copies are what Sequential, OpenMP and CUDA share.
struct BuildingRect {
    float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;
};

struct BuildingBarrier {
    float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
};

struct BuildingDoor {
    float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
    int room_a = -1;
    int room_b = -1;
    int open = 1;
};

struct BuildingExit {
    float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
    float nx = 1.0f, ny = 0.0f;
};

struct BuildingObstacle {
    float x = 0.0f, y = 0.0f, radius = 0.0f;
};

struct BuildingWaypointPOD {
    float x = 0.0f, y = 0.0f;
    int room_after = -1;
    int exit_index = -1;
};

// Flat, pointer-only view passed to host loops and CUDA kernels. All arrays must
// stay alive for the duration of a step.
struct BuildingView {
    const BuildingRect* rooms = nullptr;
    int room_count = 0;
    const BuildingBarrier* barriers = nullptr;
    int barrier_count = 0;
    const BuildingDoor* doors = nullptr;
    int door_count = 0;
    const BuildingExit* exits = nullptr;
    int exit_count = 0;
    const BuildingObstacle* obstacles = nullptr;
    int obstacle_count = 0;
    const BuildingWaypointPOD* waypoints = nullptr;
    const int* agent_route_offset = nullptr;
    const int* agent_route_count = nullptr;
};

namespace building_physics {

constexpr float kEps = 1e-4f;
constexpr float kGeomEps = 1e-5f;

PCAP_HD inline float cross2(float ax, float ay, float bx, float by, float cx, float cy) {
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

PCAP_HD inline bool point_on_segment(float ax, float ay, float bx, float by,
                                     float px, float py) {
    return px >= fminf(ax, bx) - kGeomEps && px <= fmaxf(ax, bx) + kGeomEps &&
           py >= fminf(ay, by) - kGeomEps && py <= fmaxf(ay, by) + kGeomEps;
}

PCAP_HD inline bool segments_intersect(float ax, float ay, float bx, float by,
                                       float cx, float cy, float dx, float dy) {
    const float d1 = cross2(cx, cy, dx, dy, ax, ay);
    const float d2 = cross2(cx, cy, dx, dy, bx, by);
    const float d3 = cross2(ax, ay, bx, by, cx, cy);
    const float d4 = cross2(ax, ay, bx, by, dx, dy);
    if (((d1 > kGeomEps && d2 < -kGeomEps) || (d1 < -kGeomEps && d2 > kGeomEps)) &&
        ((d3 > kGeomEps && d4 < -kGeomEps) || (d3 < -kGeomEps && d4 > kGeomEps)))
        return true;
    if (fabsf(d1) <= kGeomEps && point_on_segment(cx, cy, dx, dy, ax, ay)) return true;
    if (fabsf(d2) <= kGeomEps && point_on_segment(cx, cy, dx, dy, bx, by)) return true;
    if (fabsf(d3) <= kGeomEps && point_on_segment(ax, ay, bx, by, cx, cy)) return true;
    if (fabsf(d4) <= kGeomEps && point_on_segment(ax, ay, bx, by, dx, dy)) return true;
    return false;
}

PCAP_HD inline void closest_point_on_segment(float px, float py,
                                             float ax, float ay, float bx, float by,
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

PCAP_HD inline bool point_in_rect(float x, float y, const BuildingRect& rect,
                                  float eps = kEps) {
    return x >= rect.x0 - eps && x <= rect.x1 + eps &&
           y >= rect.y0 - eps && y <= rect.y1 + eps;
}

PCAP_HD inline int room_at(const BuildingView& building, float x, float y) {
    for (int i = 0; i < building.room_count; ++i) {
        if (point_in_rect(x, y, building.rooms[i])) return i;
    }
    return -1;
}

PCAP_HD inline bool line_of_sight_clear(float ax, float ay, float bx, float by,
                                        const BuildingView& building) {
    for (int i = 0; i < building.barrier_count; ++i) {
        const BuildingBarrier& wall = building.barriers[i];
        if (segments_intersect(ax, ay, bx, by, wall.x1, wall.y1, wall.x2, wall.y2))
            return false;
    }
    return true;
}

PCAP_HD inline bool crosses_open_door(const BuildingView& building,
                                      int old_room, int new_room,
                                      float ox, float oy, float nx, float ny) {
    if (old_room < 0 || new_room < 0) return false;
    if (old_room == new_room) return true;
    for (int i = 0; i < building.door_count; ++i) {
        const BuildingDoor& door = building.doors[i];
        if (!door.open) continue;
        const bool connects =
            (door.room_a == old_room && door.room_b == new_room) ||
            (door.room_a == new_room && door.room_b == old_room);
        if (!connects) continue;
        if (segments_intersect(ox, oy, nx, ny, door.x1, door.y1, door.x2, door.y2))
            return true;
        float cx, cy, t;
        closest_point_on_segment(nx, ny, door.x1, door.y1, door.x2, door.y2,
                                 cx, cy, t);
        if (sqrtf((nx - cx) * (nx - cx) + (ny - cy) * (ny - cy)) <= 1e-3f)
            return true;
    }
    return false;
}

PCAP_HD inline void resolve_barrier(const BuildingBarrier& wall,
                                    float old_x, float old_y,
                                    float& x, float& y, float& vx, float& vy,
                                    float radius) {
    const float ex = wall.x2 - wall.x1, ey = wall.y2 - wall.y1;
    const float length2 = ex * ex + ey * ey;
    if (length2 <= 1e-12f) return;

    const float length = sqrtf(length2);
    const float nx = -ey / length, ny = ex / length;
    const float side_old = (old_x - wall.x1) * nx + (old_y - wall.y1) * ny;
    const float side_new = (x - wall.x1) * nx + (y - wall.y1) * ny;
    const int side_sign = side_old >= 0.0f ? 1 : -1;

    if (side_old * side_new < 0.0f) {
        const float denominator = side_old - side_new;
        const float t = denominator != 0.0f ? side_old / denominator : 0.0f;
        if (t >= 0.0f && t <= 1.0f) {
            const float ix = old_x + t * (x - old_x);
            const float iy = old_y + t * (y - old_y);
            const float along = ((ix - wall.x1) * ex + (iy - wall.y1) * ey) / length2;
            if (along >= 0.0f && along <= 1.0f) {
                const float push = static_cast<float>(side_sign) * radius - side_new;
                x += nx * push;
                y += ny * push;
                const float vn = vx * nx + vy * ny;
                if (vn * static_cast<float>(side_sign) < 0.0f) {
                    vx -= vn * nx;
                    vy -= vn * ny;
                }
                return;
            }
        }
    }

    float cx, cy, t;
    closest_point_on_segment(x, y, wall.x1, wall.y1, wall.x2, wall.y2, cx, cy, t);
    float dx = x - cx, dy = y - cy;
    float distance = sqrtf(dx * dx + dy * dy);
    if (distance >= radius) return;
    if (distance < 1e-6f) {
        dx = nx * static_cast<float>(side_sign);
        dy = ny * static_cast<float>(side_sign);
        distance = 1.0f;
    }
    const float ux = dx / distance, uy = dy / distance;
    x = cx + ux * radius;
    y = cy + uy * radius;
    const float vn = vx * ux + vy * uy;
    if (vn < 0.0f) {
        vx -= vn * ux;
        vy -= vn * uy;
    }
}

PCAP_HD inline void resolve_obstacle(const BuildingObstacle& circle,
                                     float& x, float& y, float& vx, float& vy,
                                     float radius, int agent_index,
                                     int obstacle_index) {
    float dx = x - circle.x, dy = y - circle.y;
    float distance = sqrtf(dx * dx + dy * dy);
    const float limit = circle.radius + radius;
    if (distance >= limit) return;
    float ux, uy, unit_distance;
    unit(dx, dy, agent_index, -2000 - obstacle_index, ux, uy, unit_distance);
    x = circle.x + ux * limit;
    y = circle.y + uy * limit;
    const float vn = vx * ux + vy * uy;
    if (vn < 0.0f) {
        vx -= vn * ux;
        vy -= vn * uy;
    }
}

// One shared movement update. Reads only current arrays and writes only slot i.
PCAP_HD inline void update_one(int i, int n, const BuildingView& building,
                               ConstStateView current, StateView next,
                               const int* current_room, int* next_room,
                               const int* current_route_index,
                               int* next_route_index,
                               const BuildingSimConfig& config) {
    next.preferred_speed[i] = current.preferred_speed[i];
    next.radius[i] = current.radius[i];
    next.active[i] = current.active[i];
    next.x[i] = current.x[i];
    next.y[i] = current.y[i];
    next.vx[i] = current.vx[i];
    next.vy[i] = current.vy[i];
    next_room[i] = current_room[i];
    next_route_index[i] = current_route_index[i];
    if (!current.active[i]) return;

    const int route_offset = building.agent_route_offset[i];
    const int route_count = building.agent_route_count[i];
    const BuildingWaypointPOD* route = building.waypoints + route_offset;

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

    const BuildingWaypointPOD& waypoint = route[route_index];
    const float r = current.radius[i];
    const float x = current.x[i], y = current.y[i];
    const float mass = config.mass;
    float ex, ey, distance;
    unit(waypoint.x - x, waypoint.y - y, i, -waypoint.exit_index - 1, ex, ey,
         distance);
    float fx = mass * (current.preferred_speed[i] * ex - current.vx[i]) /
               config.relaxation_time;
    float fy = mass * (current.preferred_speed[i] * ey - current.vy[i]) /
               config.relaxation_time;

    for (int other = 0; other < n; ++other) {
        if (other == i || !current.active[other]) continue;
        const float dx = x - current.x[other];
        const float dy = y - current.y[other];
        const float separation = sqrtf(dx * dx + dy * dy);
        if (separation > config.interaction_cutoff) continue;
        bool interact = current_room[i] == current_room[other];
        if (!interact) {
            interact = line_of_sight_clear(x, y, current.x[other], current.y[other],
                                           building);
        }
        if (!interact) continue;
        repulsion(dx, dy, separation - r - current.radius[other], i, other,
                  config.interaction_strength, config.interaction_range,
                  config.body_stiffness, fx, fy);
    }

    for (int barrier_index = 0; barrier_index < building.barrier_count;
         ++barrier_index) {
        const BuildingBarrier& wall = building.barriers[barrier_index];
        float cx, cy, t;
        closest_point_on_segment(x, y, wall.x1, wall.y1, wall.x2, wall.y2,
                                 cx, cy, t);
        const float dx = x - cx, dy = y - cy;
        const float separation = sqrtf(dx * dx + dy * dy);
        if (separation - r <= config.interaction_cutoff) {
            repulsion(dx, dy, separation - r, i, -1000 - barrier_index,
                      config.wall_strength, config.wall_range,
                      config.body_stiffness, fx, fy);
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
                      config.wall_range, config.body_stiffness, fx, fy);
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
    for (int e = 0; e < building.exit_count; ++e) {
        const BuildingExit& exit = building.exits[e];
        if ((nx - x) * exit.nx + (ny - y) * exit.ny <= 0.0f) continue;
        if (segments_intersect(x, y, nx, ny, exit.x1, exit.y1, exit.x2, exit.y2)) {
            exited = true;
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
        return;
    }

    const float old_x = x, old_y = y;
    for (int pass = 0; pass < 3; ++pass) {
        for (int barrier_index = 0; barrier_index < building.barrier_count;
             ++barrier_index) {
            resolve_barrier(building.barriers[barrier_index], old_x, old_y, nx, ny,
                            vx, vy, r);
        }
        for (int obstacle_index = 0; obstacle_index < building.obstacle_count;
             ++obstacle_index) {
            resolve_obstacle(building.obstacles[obstacle_index], nx, ny, vx, vy, r,
                             i, obstacle_index);
        }
    }

    const int old_room = current_room[i];
    int new_room = room_at(building, nx, ny);
    bool allowed = false;
    if (new_room < 0) {
        allowed = false;
    } else if (new_room == old_room) {
        allowed = true;
    } else if (old_room >= 0 &&
               crosses_open_door(building, old_room, new_room, old_x, old_y, nx,
                                 ny)) {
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
}

} // namespace building_physics
} // namespace pcap
