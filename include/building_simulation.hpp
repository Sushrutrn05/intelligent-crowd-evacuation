#pragma once

#include "building.hpp"
#include "building_physics.hpp"
#include "config.hpp"
#include "state.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace pcap {

BuildingSimConfig make_building_sim_config(const Config& config);
void validate_building_sim_config(const BuildingSimConfig& config);

struct BuildingWaypoint {
    float x = 0.0f, y = 0.0f;
    // Room entered after crossing this waypoint, or -1 for the final exit.
    int room_after = -1;
    // Exit index for the final waypoint, or -1 for a door waypoint.
    int exit_index = -1;
};

// Static route from one spawn region to one exit. Routes are computed once from
// the connectivity graph; Stage 2 does not adapt them at runtime.
struct SpawnRoute {
    int room_index = -1;
    int target_exit = -1;
    std::vector<BuildingWaypoint> waypoints;
};

// Shared pedestrian state plus per-agent room and route progress.
struct BuildingState {
    State state;
    std::vector<int> room;
    std::vector<int> route_index;
};

class BuildingSimulation {
public:
    BuildingSimulation(const Building& building, const BuildingSimConfig& config);

    const Building& building() const { return building_; }
    const BuildingSimConfig& config() const { return config_; }
    const BuildingConnectivity& connectivity() const { return connectivity_; }
    const std::vector<SpawnRoute>& spawn_routes() const { return spawn_routes_; }
    const std::vector<int>& agent_spawn() const { return agent_spawn_; }
    std::size_t agent_count() const { return agent_spawn_.size(); }

    // Flat POD scene shared by the Sequential, OpenMP and CUDA backends. The
    // pointers stay valid for the lifetime of this BuildingSimulation.
    const BuildingView& physics_view() const { return physics_view_; }

    // Places every configured spawn count without overlap, walls, or obstacles.
    BuildingState initialize() const;

    // Advances one deterministic sequential step using the shared physics.
    void step(const BuildingState& current, BuildingState& next) const;

private:
    void build_physics_view();

    Building building_;
    BuildingSimConfig config_;
    BuildingConnectivity connectivity_;
    std::vector<SpawnRoute> spawn_routes_;
    std::vector<int> agent_spawn_;
    std::vector<Wall> barriers_; // walls plus closed doors

    std::vector<BuildingRect> physics_rooms_;
    std::vector<BuildingBarrier> physics_barriers_;
    std::vector<BuildingDoor> physics_doors_;
    std::vector<BuildingExit> physics_exits_;
    std::vector<BuildingObstacle> physics_obstacles_;
    std::vector<BuildingWaypointPOD> physics_waypoints_;
    std::vector<int> spawn_route_offset_;
    std::vector<int> spawn_route_count_;
    std::vector<int> agent_route_offset_;
    std::vector<int> agent_route_count_;
    BuildingView physics_view_;
};

} // namespace pcap
