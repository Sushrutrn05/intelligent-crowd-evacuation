#pragma once

#include "adaptive_config.hpp"
#include "building_simulation.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace pcap {

// Precomputed static path from a room to an exit. The controller selects among
// these routes at runtime; physics only follows the selected waypoint list.
struct RoomExitRoutePOD {
    int offset = 0;
    int count = 0;
    float distance = 0.0f;
    int reachable = 0;
};

// Device-safe view of adaptive navigation and hazard data.
struct AdaptiveView {
    const AdaptiveWaypointPOD* waypoints = nullptr;
    int waypoint_count = 0;
    const RoomExitRoutePOD* room_exit_routes = nullptr; // room_count * exit_count
    const HazardZonePOD* hazards = nullptr;
    int hazard_count = 0;
    const int* agent_route_offset = nullptr;
    const int* agent_route_count = nullptr;
    const int* agent_target_exit = nullptr;
    float current_time = 0.0f;
};

struct AdaptiveState {
    BuildingState building;
    std::vector<int> target_exit;
    std::vector<int> agent_route_offset;
    std::vector<int> agent_route_count;
    std::vector<int> exit_used;
    std::vector<std::uint8_t> unsafe_route;
    std::vector<float> last_reroute_time;
    std::vector<float> distance_traveled;
    std::vector<float> hazard_exposure;
    std::vector<float> hazard_exposure_seconds;
    std::vector<float> evacuation_time; // simulated exit time, -1 while active
    std::vector<int> reroute_count;
    // Explicit hazard-safety classification. `no_safe_route` is set whenever at
    // least one exit is reachable but none is below the unsafe threshold.
    // `emergency_fallback` is set only when the hazard-aware controller has to
    // fall back to the least-bad unsafe route. `trapped` means no exit is
    // reachable at all, so the pedestrian cannot evacuate even unsafely.
    std::vector<std::uint8_t> no_safe_route;
    std::vector<std::uint8_t> emergency_fallback;
    std::vector<std::uint8_t> trapped;
    std::vector<int> fallback_count; // cumulative fallback entries per agent
};

struct AdaptiveStepMetrics {
    int active = 0;
    int exited = 0;
    float evacuation_fraction = 0.0f;
    float average_travel_distance = 0.0f;
    float average_hazard_exposure = 0.0f;
    float average_hazard_exposure_seconds = 0.0f;
    float max_exit_congestion = 0.0f;
    float mean_room_density = 0.0f;
    float mean_exit_utilization = 0.0f;
    float average_evacuation_time = 0.0f;
    int reroutes = 0;
    int unsafe_routes = 0;
    int no_safe_route = 0;
    int trapped = 0;
    int emergency_fallback = 0;
    int fallback_decisions = 0;
    std::vector<int> exit_usage;
    std::vector<int> exit_queue;
    std::vector<float> exit_congestion;
};

class AdaptiveSimulation {
public:
    AdaptiveSimulation(const Building& building, const BuildingSimConfig& config,
                       const AdaptiveConfig& adaptive);

    const BuildingSimulation& base() const { return base_; }
    const BuildingSimConfig& config() const { return base_.config(); }
    const AdaptiveConfig& adaptive_config() const { return adaptive_; }
    std::size_t agent_count() const { return base_.agent_count(); }

    const BuildingView& physics_view() const { return base_.physics_view(); }
    const AdaptiveView& adaptive_view() const { return adaptive_view_; }

    AdaptiveState initialize() const;
    void step(const AdaptiveState& current, AdaptiveState& next, int step) const;

    // Host-side controller: updates target exits/routes in-place. It is called by
    // Sequential/OpenMP/CUDA hosts on the same state layout.
    void apply_controller(AdaptiveState& state, int step) const;

    AdaptiveStepMetrics metrics(const AdaptiveState& state, int step) const;
    float hazard_intensity_at(float x, float y, float time) const;
    float route_hazard(int room, int exit_index, float time) const;
    float zone_hazard_at(int zone, float x, float y, float time) const;

    // Route table helpers used by tests and controller.
    const RoomExitRoutePOD& room_exit_route(int room, int exit_index) const;
    int route_offset_for(int room, int exit_index) const;
    int route_count_for(int room, int exit_index) const;

private:
    void build_room_exit_routes();
    void build_hazards();
    void refresh_adaptive_view(const AdaptiveState& state) const;
    std::vector<float> compute_exit_costs(const AdaptiveState& state,
                                          int agent_index, int step,
                                          bool include_hazards) const;

    BuildingSimulation base_;
    AdaptiveConfig adaptive_;
    std::vector<AdaptiveWaypointPOD> route_waypoints_;
    std::vector<RoomExitRoutePOD> room_exit_routes_; // room * exits + exit
    std::vector<HazardZonePOD> hazards_;
    mutable AdaptiveView adaptive_view_{};
};

} // namespace pcap
