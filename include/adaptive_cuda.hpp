#pragma once

#include "adaptive_physics.hpp"
#include "adaptive_simulation.hpp"

#include <cuda_runtime.h>

#include <cstddef>
#include <vector>

namespace pcap::cuda {

// Real CUDA device scene for Phase 2. The controller runs on the host on the
// same POD state layout, and its routing decisions are uploaded before the
// device kernel executes. No CPU physics fallback exists.
class AdaptiveDeviceScene {
public:
    explicit AdaptiveDeviceScene(const AdaptiveSimulation& simulation);
    ~AdaptiveDeviceScene();
    AdaptiveDeviceScene(const AdaptiveDeviceScene&) = delete;
    AdaptiveDeviceScene& operator=(const AdaptiveDeviceScene&) = delete;
    AdaptiveDeviceScene(AdaptiveDeviceScene&&) = delete;
    AdaptiveDeviceScene& operator=(AdaptiveDeviceScene&&) = delete;

    void upload(const AdaptiveState& host);
    void upload_controller(const AdaptiveState& host);
    void download(AdaptiveState& host) const;
    void step(int step, int block_size);

    std::size_t size() const { return n_; }

private:
    void release();

    std::size_t n_ = 0;
    BuildingSimConfig building_config_{};
    AdaptiveConfig adaptive_config_{};
    adaptive_physics::Config physics_config_{};

    BuildingRect* d_rooms_ = nullptr;
    BuildingBarrier* d_barriers_ = nullptr;
    BuildingDoor* d_doors_ = nullptr;
    BuildingExit* d_exits_ = nullptr;
    BuildingObstacle* d_obstacles_ = nullptr;
    AdaptiveWaypointPOD* d_waypoints_ = nullptr;
    int* d_agent_route_offset_ = nullptr;
    int* d_agent_route_count_ = nullptr;
    HazardZonePOD* d_hazards_ = nullptr;

    float *cur_x_ = nullptr, *cur_y_ = nullptr, *cur_vx_ = nullptr, *cur_vy_ = nullptr;
    float *cur_preferred_speed_ = nullptr, *cur_radius_ = nullptr;
    std::uint8_t* cur_active_ = nullptr;
    int* cur_room_ = nullptr;
    int* cur_route_index_ = nullptr;
    int* cur_target_exit_ = nullptr;
    int* cur_agent_route_offset_ = nullptr;
    int* cur_agent_route_count_ = nullptr;
    int* cur_exit_used_ = nullptr;
    std::uint8_t* cur_unsafe_ = nullptr;
    float* cur_last_reroute_ = nullptr;
    float* cur_distance_ = nullptr;
    float* cur_exposure_ = nullptr;
    float* cur_exposure_seconds_ = nullptr;
    float* cur_evacuation_time_ = nullptr;
    int* cur_reroute_count_ = nullptr;

    float *next_x_ = nullptr, *next_y_ = nullptr, *next_vx_ = nullptr, *next_vy_ = nullptr;
    float *next_preferred_speed_ = nullptr, *next_radius_ = nullptr;
    std::uint8_t* next_active_ = nullptr;
    int* next_room_ = nullptr;
    int* next_route_index_ = nullptr;
    int* next_target_exit_ = nullptr;
    int* next_agent_route_offset_ = nullptr;
    int* next_agent_route_count_ = nullptr;
    int* next_exit_used_ = nullptr;
    std::uint8_t* next_unsafe_ = nullptr;
    float* next_last_reroute_ = nullptr;
    float* next_distance_ = nullptr;
    float* next_exposure_ = nullptr;
    float* next_exposure_seconds_ = nullptr;
    float* next_evacuation_time_ = nullptr;
    int* next_reroute_count_ = nullptr;

    BuildingView building_view_{};
};

} // namespace pcap::cuda
