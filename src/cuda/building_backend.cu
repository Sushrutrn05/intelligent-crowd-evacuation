#include "building_cuda.hpp"

#include "building_physics.hpp"

#include <stdexcept>
#include <string>
#include <utility>

namespace pcap::cuda {
namespace {

void check_cuda(cudaError_t error, const char* context) {
    if (error != cudaSuccess)
        throw std::runtime_error(std::string(context) + ": " + cudaGetErrorString(error));
}

template <typename T>
T* allocate_device(std::size_t count, const char* context) {
    if (count == 0) return nullptr;
    T* pointer = nullptr;
    check_cuda(cudaMalloc(&pointer, count * sizeof(T)), context);
    return pointer;
}

template <typename T>
void upload_device(T*& device, const T* host, std::size_t count, const char* context) {
    if (count == 0) return;
    device = allocate_device<T>(count, context);
    check_cuda(cudaMemcpy(device, host, count * sizeof(T), cudaMemcpyHostToDevice), context);
}

template <typename T>
void free_device(T*& pointer) {
    if (pointer) cudaFree(pointer);
    pointer = nullptr;
}

} // namespace

__global__ void building_step_kernel(BuildingView building, ConstStateView current,
                                     StateView next, const int* current_room,
                                     int* next_room, const int* current_route_index,
                                     int* next_route_index, BuildingSimConfig config,
                                     int n) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) {
        building_physics::update_one(i, n, building, current, next, current_room,
                                     next_room, current_route_index, next_route_index,
                                     config);
    }
}

BuildingDeviceScene::BuildingDeviceScene(const BuildingSimulation& simulation)
    : n_(simulation.agent_count()), config_(simulation.config()) {
    const BuildingView& source = simulation.physics_view();
    try {
        upload_device(d_rooms_, source.rooms,
                      static_cast<std::size_t>(source.room_count), "upload rooms");
        upload_device(d_barriers_, source.barriers,
                      static_cast<std::size_t>(source.barrier_count), "upload barriers");
        upload_device(d_doors_, source.doors,
                      static_cast<std::size_t>(source.door_count), "upload doors");
        upload_device(d_exits_, source.exits,
                      static_cast<std::size_t>(source.exit_count), "upload exits");
        upload_device(d_obstacles_, source.obstacles,
                      static_cast<std::size_t>(source.obstacle_count), "upload obstacles");
        // The view does not store the waypoint count; recover it from the
        // largest agent route (offset plus that route's length).
        int waypoint_count = 0;
        for (std::size_t i = 0; i < n_; ++i) {
            const int offset = source.agent_route_offset[i];
            const int count = source.agent_route_count[i];
            if (offset + count > waypoint_count) waypoint_count = offset + count;
        }
        upload_device(d_waypoints_, source.waypoints,
                      static_cast<std::size_t>(waypoint_count), "upload waypoints");
        upload_device(d_agent_route_offset_, source.agent_route_offset, n_,
                      "upload route offsets");
        upload_device(d_agent_route_count_, source.agent_route_count, n_,
                      "upload route counts");

        cur_x_ = allocate_device<float>(n_, "allocate current x");
        cur_y_ = allocate_device<float>(n_, "allocate current y");
        cur_vx_ = allocate_device<float>(n_, "allocate current vx");
        cur_vy_ = allocate_device<float>(n_, "allocate current vy");
        cur_preferred_speed_ = allocate_device<float>(n_, "allocate current speed");
        cur_radius_ = allocate_device<float>(n_, "allocate current radius");
        cur_active_ = allocate_device<std::uint8_t>(n_, "allocate current active");
        cur_room_ = allocate_device<int>(n_, "allocate current room");
        cur_route_index_ = allocate_device<int>(n_, "allocate current route index");

        next_x_ = allocate_device<float>(n_, "allocate next x");
        next_y_ = allocate_device<float>(n_, "allocate next y");
        next_vx_ = allocate_device<float>(n_, "allocate next vx");
        next_vy_ = allocate_device<float>(n_, "allocate next vy");
        next_preferred_speed_ = allocate_device<float>(n_, "allocate next speed");
        next_radius_ = allocate_device<float>(n_, "allocate next radius");
        next_active_ = allocate_device<std::uint8_t>(n_, "allocate next active");
        next_room_ = allocate_device<int>(n_, "allocate next room");
        next_route_index_ = allocate_device<int>(n_, "allocate next route index");

        device_view_ = {};
        device_view_.rooms = d_rooms_;
        device_view_.room_count = source.room_count;
        device_view_.barriers = d_barriers_;
        device_view_.barrier_count = source.barrier_count;
        device_view_.doors = d_doors_;
        device_view_.door_count = source.door_count;
        device_view_.exits = d_exits_;
        device_view_.exit_count = source.exit_count;
        device_view_.obstacles = d_obstacles_;
        device_view_.obstacle_count = source.obstacle_count;
        device_view_.waypoints = d_waypoints_;
        device_view_.agent_route_offset = d_agent_route_offset_;
        device_view_.agent_route_count = d_agent_route_count_;
    } catch (...) {
        release();
        throw;
    }
}

BuildingDeviceScene::~BuildingDeviceScene() { release(); }

void BuildingDeviceScene::release() {
    free_device(d_rooms_);
    free_device(d_barriers_);
    free_device(d_doors_);
    free_device(d_exits_);
    free_device(d_obstacles_);
    free_device(d_waypoints_);
    free_device(d_agent_route_offset_);
    free_device(d_agent_route_count_);

    free_device(cur_x_);
    free_device(cur_y_);
    free_device(cur_vx_);
    free_device(cur_vy_);
    free_device(cur_preferred_speed_);
    free_device(cur_radius_);
    free_device(cur_active_);
    free_device(cur_room_);
    free_device(cur_route_index_);

    free_device(next_x_);
    free_device(next_y_);
    free_device(next_vx_);
    free_device(next_vy_);
    free_device(next_preferred_speed_);
    free_device(next_radius_);
    free_device(next_active_);
    free_device(next_room_);
    free_device(next_route_index_);
}

void BuildingDeviceScene::upload(const BuildingState& host) {
    if (host.state.size() != n_ || host.room.size() != n_ ||
        host.route_index.size() != n_) {
        throw std::invalid_argument("CUDA building upload size mismatch");
    }
    if (n_ == 0) return;
#define UPLOAD(field, target, type) \
    check_cuda(cudaMemcpy(target, host.field.data(), n_ * sizeof(type), \
                          cudaMemcpyHostToDevice), "upload " #field)
    UPLOAD(state.x, cur_x_, float);
    UPLOAD(state.y, cur_y_, float);
    UPLOAD(state.vx, cur_vx_, float);
    UPLOAD(state.vy, cur_vy_, float);
    UPLOAD(state.preferred_speed, cur_preferred_speed_, float);
    UPLOAD(state.radius, cur_radius_, float);
    UPLOAD(state.active, cur_active_, std::uint8_t);
    UPLOAD(room, cur_room_, int);
    UPLOAD(route_index, cur_route_index_, int);
#undef UPLOAD
}

void BuildingDeviceScene::download(BuildingState& host) const {
    if (host.state.size() != n_ || host.room.size() != n_ ||
        host.route_index.size() != n_) {
        throw std::invalid_argument("CUDA building download size mismatch");
    }
    if (n_ == 0) return;
#define DOWNLOAD(field, source, type) \
    check_cuda(cudaMemcpy(host.field.data(), source, n_ * sizeof(type), \
                          cudaMemcpyDeviceToHost), "download " #field)
    DOWNLOAD(state.x, cur_x_, float);
    DOWNLOAD(state.y, cur_y_, float);
    DOWNLOAD(state.vx, cur_vx_, float);
    DOWNLOAD(state.vy, cur_vy_, float);
    DOWNLOAD(state.preferred_speed, cur_preferred_speed_, float);
    DOWNLOAD(state.radius, cur_radius_, float);
    DOWNLOAD(state.active, cur_active_, std::uint8_t);
    DOWNLOAD(room, cur_room_, int);
    DOWNLOAD(route_index, cur_route_index_, int);
#undef DOWNLOAD
}

void BuildingDeviceScene::download_active(std::vector<std::uint8_t>& active) const {
    active.resize(n_);
    if (n_ == 0) return;
    check_cuda(cudaMemcpy(active.data(), cur_active_, n_ * sizeof(std::uint8_t),
                          cudaMemcpyDeviceToHost), "download active");
}

void BuildingDeviceScene::step(int block_size) {
    if (n_ == 0) return;
    if (block_size <= 0 || block_size > 1024)
        throw std::invalid_argument("invalid CUDA block size");

    const ConstStateView current{cur_x_,      cur_y_,       cur_vx_,
                                 cur_vy_,     cur_preferred_speed_, cur_radius_,
                                 cur_active_};
    const StateView next{next_x_,      next_y_,       next_vx_,
                         next_vy_,     next_preferred_speed_, next_radius_,
                         next_active_};
    const int blocks = (static_cast<int>(n_) + block_size - 1) / block_size;
    building_step_kernel<<<blocks, block_size>>>(
        device_view_, current, next, cur_room_, next_room_, cur_route_index_,
        next_route_index_, config_, static_cast<int>(n_));
    check_cuda(cudaGetLastError(), "launch building step kernel");

    std::swap(cur_x_, next_x_);
    std::swap(cur_y_, next_y_);
    std::swap(cur_vx_, next_vx_);
    std::swap(cur_vy_, next_vy_);
    std::swap(cur_preferred_speed_, next_preferred_speed_);
    std::swap(cur_radius_, next_radius_);
    std::swap(cur_active_, next_active_);
    std::swap(cur_room_, next_room_);
    std::swap(cur_route_index_, next_route_index_);
}

} // namespace pcap::cuda
