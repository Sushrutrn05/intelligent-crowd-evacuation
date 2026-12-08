#pragma once

#include "building_simulation.hpp"

#include <cuda_runtime.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace pcap::cuda {

// Owns the device copy of a BuildingSimulation scene plus two full pedestrian
// state buffers. The kernel is the same shared building_physics::update_one used
// by Sequential and OpenMP, compiled for the device.
class BuildingDeviceScene {
public:
    explicit BuildingDeviceScene(const BuildingSimulation& simulation);
    ~BuildingDeviceScene();
    BuildingDeviceScene(const BuildingDeviceScene&) = delete;
    BuildingDeviceScene& operator=(const BuildingDeviceScene&) = delete;
    BuildingDeviceScene(BuildingDeviceScene&&) = delete;
    BuildingDeviceScene& operator=(BuildingDeviceScene&&) = delete;

    void upload(const BuildingState& host);
    void download(BuildingState& host) const;
    void download_active(std::vector<std::uint8_t>& active) const;
    void step(int block_size);

    std::size_t size() const { return n_; }

private:
    void release();

    std::size_t n_ = 0;
    BuildingSimConfig config_{};

    BuildingRect* d_rooms_ = nullptr;
    BuildingBarrier* d_barriers_ = nullptr;
    BuildingDoor* d_doors_ = nullptr;
    BuildingExit* d_exits_ = nullptr;
    BuildingObstacle* d_obstacles_ = nullptr;
    BuildingWaypointPOD* d_waypoints_ = nullptr;
    int* d_agent_route_offset_ = nullptr;
    int* d_agent_route_count_ = nullptr;

    float *cur_x_ = nullptr, *cur_y_ = nullptr, *cur_vx_ = nullptr, *cur_vy_ = nullptr;
    float *cur_preferred_speed_ = nullptr, *cur_radius_ = nullptr;
    std::uint8_t* cur_active_ = nullptr;
    int* cur_room_ = nullptr;
    int* cur_route_index_ = nullptr;

    float *next_x_ = nullptr, *next_y_ = nullptr, *next_vx_ = nullptr, *next_vy_ = nullptr;
    float *next_preferred_speed_ = nullptr, *next_radius_ = nullptr;
    std::uint8_t* next_active_ = nullptr;
    int* next_room_ = nullptr;
    int* next_route_index_ = nullptr;

    BuildingView device_view_{};
};

} // namespace pcap::cuda
