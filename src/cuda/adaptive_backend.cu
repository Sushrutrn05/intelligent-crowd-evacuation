#include "adaptive_cuda.hpp"

#include "adaptive_physics.hpp"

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
    check_cuda(cudaMemcpy(device, host, count * sizeof(T), cudaMemcpyHostToDevice),
               context);
}

template <typename T>
void free_device(T*& pointer) {
    if (pointer) cudaFree(pointer);
    pointer = nullptr;
}

adaptive_physics::Config make_physics_config(const AdaptiveSimulation& simulation) {
    const BuildingSimConfig& b = simulation.config();
    const AdaptiveConfig& a = simulation.adaptive_config();
    adaptive_physics::Config c;
    c.dt = b.dt;
    c.mass = b.mass;
    c.relaxation_time = b.relaxation_time;
    c.max_speed = b.max_speed;
    c.interaction_strength = b.interaction_strength;
    c.interaction_range = b.interaction_range;
    c.body_stiffness = b.body_stiffness;
    c.interaction_cutoff = b.interaction_cutoff;
    c.wall_strength = b.wall_strength;
    c.wall_range = b.wall_range;
    c.hazard_avoidance_strength = a.hazard_avoidance_strength;
    c.hazard_speed_factor = a.hazard_speed_factor;
    c.hazard_unsafe_threshold = a.hazard_unsafe_threshold;
    c.use_hazards =
        a.strategy == AdaptiveStrategy::CongestionHazardAware ? 1 : 0;
    c.track_hazards = a.hazards.empty() ? 0 : 1;
    return c;
}

} // namespace

__global__ void adaptive_step_kernel(
    BuildingView building, adaptive_physics::View adaptive,
    ConstStateView current, StateView next,
    const int* current_room, int* next_room,
    const int* current_route_index, int* next_route_index,
    const int* current_target_exit, int* next_target_exit,
    const int* current_route_offset, int* next_route_offset,
    const int* current_route_count, int* next_route_count,
    const int* current_exit_used, int* next_exit_used,
    const std::uint8_t* current_unsafe, std::uint8_t* next_unsafe,
    const float* current_last_reroute, float* next_last_reroute,
    const float* current_distance, float* next_distance,
    const float* current_exposure, float* next_exposure,
    const float* current_exposure_seconds, float* next_exposure_seconds,
    const float* current_evacuation_time, float* next_evacuation_time,
    const int* current_reroute_count, int* next_reroute_count,
    adaptive_physics::Config config, int n) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    adaptive_physics::update_one(
        i, n, building, adaptive, current, next,
        current_room, next_room, current_route_index, next_route_index,
        current_target_exit, next_target_exit,
        current_route_offset, next_route_offset,
        current_route_count, next_route_count,
        current_exit_used, next_exit_used,
        current_unsafe, next_unsafe,
        current_last_reroute, next_last_reroute,
        current_distance, next_distance,
        current_exposure, next_exposure,
        current_exposure_seconds, next_exposure_seconds,
        current_evacuation_time, next_evacuation_time,
        current_reroute_count, next_reroute_count, config);
}

AdaptiveDeviceScene::AdaptiveDeviceScene(const AdaptiveSimulation& simulation)
    : n_(simulation.agent_count()), building_config_(simulation.config()),
      adaptive_config_(simulation.adaptive_config()),
      physics_config_(make_physics_config(simulation)) {
    const BuildingView& source = simulation.physics_view();
    const AdaptiveView& adaptive_source = simulation.adaptive_view();
    try {
        upload_device(d_rooms_, source.rooms, source.room_count, "upload rooms");
        upload_device(d_barriers_, source.barriers, source.barrier_count, "upload barriers");
        upload_device(d_doors_, source.doors, source.door_count, "upload doors");
        upload_device(d_exits_, source.exits, source.exit_count, "upload exits");
        upload_device(d_obstacles_, source.obstacles, source.obstacle_count,
                      "upload obstacles");
        upload_device(d_waypoints_, adaptive_source.waypoints,
                      adaptive_source.waypoint_count, "upload adaptive waypoints");
        upload_device(d_agent_route_offset_, source.agent_route_offset, n_,
                      "upload scene route offsets");
        upload_device(d_agent_route_count_, source.agent_route_count, n_,
                      "upload scene route counts");
        upload_device(d_hazards_, adaptive_source.hazards, adaptive_source.hazard_count,
                      "upload hazards");

        cur_x_ = allocate_device<float>(n_, "allocate current x");
        cur_y_ = allocate_device<float>(n_, "allocate current y");
        cur_vx_ = allocate_device<float>(n_, "allocate current vx");
        cur_vy_ = allocate_device<float>(n_, "allocate current vy");
        cur_preferred_speed_ = allocate_device<float>(n_, "allocate current speed");
        cur_radius_ = allocate_device<float>(n_, "allocate current radius");
        cur_active_ = allocate_device<std::uint8_t>(n_, "allocate current active");
        cur_room_ = allocate_device<int>(n_, "allocate current room");
        cur_route_index_ = allocate_device<int>(n_, "allocate current route index");
        cur_target_exit_ = allocate_device<int>(n_, "allocate current target exit");
        cur_agent_route_offset_ = allocate_device<int>(n_, "allocate current route offset");
        cur_agent_route_count_ = allocate_device<int>(n_, "allocate current route count");
        cur_exit_used_ = allocate_device<int>(n_, "allocate current exit used");
        cur_unsafe_ = allocate_device<std::uint8_t>(n_, "allocate current unsafe");
        cur_last_reroute_ = allocate_device<float>(n_, "allocate current reroute time");
        cur_distance_ = allocate_device<float>(n_, "allocate current distance");
        cur_exposure_ = allocate_device<float>(n_, "allocate current exposure");
        cur_exposure_seconds_ = allocate_device<float>(n_, "allocate current exposure seconds");
        cur_evacuation_time_ = allocate_device<float>(n_, "allocate current evacuation time");
        cur_reroute_count_ = allocate_device<int>(n_, "allocate current reroute count");

        next_x_ = allocate_device<float>(n_, "allocate next x");
        next_y_ = allocate_device<float>(n_, "allocate next y");
        next_vx_ = allocate_device<float>(n_, "allocate next vx");
        next_vy_ = allocate_device<float>(n_, "allocate next vy");
        next_preferred_speed_ = allocate_device<float>(n_, "allocate next speed");
        next_radius_ = allocate_device<float>(n_, "allocate next radius");
        next_active_ = allocate_device<std::uint8_t>(n_, "allocate next active");
        next_room_ = allocate_device<int>(n_, "allocate next room");
        next_route_index_ = allocate_device<int>(n_, "allocate next route index");
        next_target_exit_ = allocate_device<int>(n_, "allocate next target exit");
        next_agent_route_offset_ = allocate_device<int>(n_, "allocate next route offset");
        next_agent_route_count_ = allocate_device<int>(n_, "allocate next route count");
        next_exit_used_ = allocate_device<int>(n_, "allocate next exit used");
        next_unsafe_ = allocate_device<std::uint8_t>(n_, "allocate next unsafe");
        next_last_reroute_ = allocate_device<float>(n_, "allocate next reroute time");
        next_distance_ = allocate_device<float>(n_, "allocate next distance");
        next_exposure_ = allocate_device<float>(n_, "allocate next exposure");
        next_exposure_seconds_ = allocate_device<float>(n_, "allocate next exposure seconds");
        next_evacuation_time_ = allocate_device<float>(n_, "allocate next evacuation time");
        next_reroute_count_ = allocate_device<int>(n_, "allocate next reroute count");

        building_view_ = {};
        building_view_.rooms = d_rooms_;
        building_view_.room_count = source.room_count;
        building_view_.barriers = d_barriers_;
        building_view_.barrier_count = source.barrier_count;
        building_view_.doors = d_doors_;
        building_view_.door_count = source.door_count;
        building_view_.exits = d_exits_;
        building_view_.exit_count = source.exit_count;
        building_view_.obstacles = d_obstacles_;
        building_view_.obstacle_count = source.obstacle_count;
        building_view_.waypoints = nullptr;
        building_view_.agent_route_offset = d_agent_route_offset_;
        building_view_.agent_route_count = d_agent_route_count_;
    } catch (...) {
        release();
        throw;
    }
}

AdaptiveDeviceScene::~AdaptiveDeviceScene() { release(); }

void AdaptiveDeviceScene::release() {
    free_device(d_rooms_);
    free_device(d_barriers_);
    free_device(d_doors_);
    free_device(d_exits_);
    free_device(d_obstacles_);
    free_device(d_waypoints_);
    free_device(d_agent_route_offset_);
    free_device(d_agent_route_count_);
    free_device(d_hazards_);

    free_device(cur_x_);
    free_device(cur_y_);
    free_device(cur_vx_);
    free_device(cur_vy_);
    free_device(cur_preferred_speed_);
    free_device(cur_radius_);
    free_device(cur_active_);
    free_device(cur_room_);
    free_device(cur_route_index_);
    free_device(cur_target_exit_);
    free_device(cur_agent_route_offset_);
    free_device(cur_agent_route_count_);
    free_device(cur_exit_used_);
    free_device(cur_unsafe_);
    free_device(cur_last_reroute_);
    free_device(cur_distance_);
    free_device(cur_exposure_);
    free_device(cur_exposure_seconds_);
    free_device(cur_evacuation_time_);
    free_device(cur_reroute_count_);

    free_device(next_x_);
    free_device(next_y_);
    free_device(next_vx_);
    free_device(next_vy_);
    free_device(next_preferred_speed_);
    free_device(next_radius_);
    free_device(next_active_);
    free_device(next_room_);
    free_device(next_route_index_);
    free_device(next_target_exit_);
    free_device(next_agent_route_offset_);
    free_device(next_agent_route_count_);
    free_device(next_exit_used_);
    free_device(next_unsafe_);
    free_device(next_last_reroute_);
    free_device(next_distance_);
    free_device(next_exposure_);
    free_device(next_exposure_seconds_);
    free_device(next_evacuation_time_);
    free_device(next_reroute_count_);
}

void AdaptiveDeviceScene::upload(const AdaptiveState& host) {
    if (host.building.state.size() != n_ || host.building.room.size() != n_ ||
        host.building.route_index.size() != n_ || host.target_exit.size() != n_ ||
        host.agent_route_offset.size() != n_ || host.agent_route_count.size() != n_ ||
        host.exit_used.size() != n_ || host.unsafe_route.size() != n_ ||
        host.last_reroute_time.size() != n_ || host.distance_traveled.size() != n_ ||
        host.hazard_exposure.size() != n_ || host.hazard_exposure_seconds.size() != n_ ||
        host.evacuation_time.size() != n_ || host.reroute_count.size() != n_ ||
        host.no_safe_route.size() != n_ || host.emergency_fallback.size() != n_ ||
        host.trapped.size() != n_ || host.fallback_count.size() != n_) {
        throw std::invalid_argument("CUDA adaptive upload size mismatch");
    }
    if (n_ == 0) return;
#define UPLOAD(field, target, type) \
    check_cuda(cudaMemcpy(target, host.field.data(), n_ * sizeof(type), \
                          cudaMemcpyHostToDevice), "upload " #field)
    UPLOAD(building.state.x, cur_x_, float);
    UPLOAD(building.state.y, cur_y_, float);
    UPLOAD(building.state.vx, cur_vx_, float);
    UPLOAD(building.state.vy, cur_vy_, float);
    UPLOAD(building.state.preferred_speed, cur_preferred_speed_, float);
    UPLOAD(building.state.radius, cur_radius_, float);
    UPLOAD(building.state.active, cur_active_, std::uint8_t);
    UPLOAD(building.room, cur_room_, int);
    UPLOAD(building.route_index, cur_route_index_, int);
    UPLOAD(target_exit, cur_target_exit_, int);
    UPLOAD(agent_route_offset, cur_agent_route_offset_, int);
    UPLOAD(agent_route_count, cur_agent_route_count_, int);
    UPLOAD(exit_used, cur_exit_used_, int);
    UPLOAD(unsafe_route, cur_unsafe_, std::uint8_t);
    UPLOAD(last_reroute_time, cur_last_reroute_, float);
    UPLOAD(distance_traveled, cur_distance_, float);
    UPLOAD(hazard_exposure, cur_exposure_, float);
    UPLOAD(hazard_exposure_seconds, cur_exposure_seconds_, float);
    UPLOAD(evacuation_time, cur_evacuation_time_, float);
    UPLOAD(reroute_count, cur_reroute_count_, int);
#undef UPLOAD
}

void AdaptiveDeviceScene::upload_controller(const AdaptiveState& host) {
    if (host.target_exit.size() != n_ || host.agent_route_offset.size() != n_ ||
        host.agent_route_count.size() != n_ || host.unsafe_route.size() != n_ ||
        host.last_reroute_time.size() != n_ || host.reroute_count.size() != n_ ||
        host.no_safe_route.size() != n_ || host.emergency_fallback.size() != n_ ||
        host.trapped.size() != n_ || host.fallback_count.size() != n_) {
        throw std::invalid_argument("CUDA adaptive controller upload size mismatch");
    }
    if (n_ == 0) return;
#define UPLOAD_CTRL(field, target, type) \
    check_cuda(cudaMemcpy(target, host.field.data(), n_ * sizeof(type), \
                          cudaMemcpyHostToDevice), "upload " #field)
    UPLOAD_CTRL(building.route_index, cur_route_index_, int);
    UPLOAD_CTRL(target_exit, cur_target_exit_, int);
    UPLOAD_CTRL(agent_route_offset, cur_agent_route_offset_, int);
    UPLOAD_CTRL(agent_route_count, cur_agent_route_count_, int);
    UPLOAD_CTRL(unsafe_route, cur_unsafe_, std::uint8_t);
    UPLOAD_CTRL(last_reroute_time, cur_last_reroute_, float);
    UPLOAD_CTRL(reroute_count, cur_reroute_count_, int);
#undef UPLOAD_CTRL
}

void AdaptiveDeviceScene::download(AdaptiveState& host) const {
    if (host.building.state.size() != n_ || host.building.room.size() != n_ ||
        host.building.route_index.size() != n_ || host.target_exit.size() != n_ ||
        host.agent_route_offset.size() != n_ || host.agent_route_count.size() != n_ ||
        host.exit_used.size() != n_ || host.unsafe_route.size() != n_ ||
        host.last_reroute_time.size() != n_ || host.distance_traveled.size() != n_ ||
        host.hazard_exposure.size() != n_ || host.hazard_exposure_seconds.size() != n_ ||
        host.evacuation_time.size() != n_ || host.reroute_count.size() != n_ ||
        host.no_safe_route.size() != n_ || host.emergency_fallback.size() != n_ ||
        host.trapped.size() != n_ || host.fallback_count.size() != n_) {
        throw std::invalid_argument("CUDA adaptive download size mismatch");
    }
    if (n_ == 0) return;
#define DOWNLOAD(field, source, type) \
    check_cuda(cudaMemcpy(host.field.data(), source, n_ * sizeof(type), \
                          cudaMemcpyDeviceToHost), "download " #field)
    DOWNLOAD(building.state.x, cur_x_, float);
    DOWNLOAD(building.state.y, cur_y_, float);
    DOWNLOAD(building.state.vx, cur_vx_, float);
    DOWNLOAD(building.state.vy, cur_vy_, float);
    DOWNLOAD(building.state.preferred_speed, cur_preferred_speed_, float);
    DOWNLOAD(building.state.radius, cur_radius_, float);
    DOWNLOAD(building.state.active, cur_active_, std::uint8_t);
    DOWNLOAD(building.room, cur_room_, int);
    DOWNLOAD(building.route_index, cur_route_index_, int);
    DOWNLOAD(target_exit, cur_target_exit_, int);
    DOWNLOAD(agent_route_offset, cur_agent_route_offset_, int);
    DOWNLOAD(agent_route_count, cur_agent_route_count_, int);
    DOWNLOAD(exit_used, cur_exit_used_, int);
    DOWNLOAD(unsafe_route, cur_unsafe_, std::uint8_t);
    DOWNLOAD(last_reroute_time, cur_last_reroute_, float);
    DOWNLOAD(distance_traveled, cur_distance_, float);
    DOWNLOAD(hazard_exposure, cur_exposure_, float);
    DOWNLOAD(hazard_exposure_seconds, cur_exposure_seconds_, float);
    DOWNLOAD(evacuation_time, cur_evacuation_time_, float);
    DOWNLOAD(reroute_count, cur_reroute_count_, int);
#undef DOWNLOAD
}

void AdaptiveDeviceScene::step(int step, int block_size) {
    if (n_ == 0) return;
    if (block_size <= 0 || block_size > 1024)
        throw std::invalid_argument("invalid CUDA block size");

    adaptive_physics::View aview;
    aview.waypoints = d_waypoints_;
    aview.agent_route_offset = cur_agent_route_offset_;
    aview.agent_route_count = cur_agent_route_count_;
    aview.target_exit = cur_target_exit_;
    aview.hazards = d_hazards_;
    aview.hazard_count = adaptive_config_.hazards.size() > 0
                             ? static_cast<int>(adaptive_config_.hazards.size())
                             : 0;
    aview.time = static_cast<float>(step) * building_config_.dt;

    const ConstStateView current{cur_x_, cur_y_, cur_vx_, cur_vy_,
                                 cur_preferred_speed_, cur_radius_, cur_active_};
    const StateView next{next_x_, next_y_, next_vx_, next_vy_,
                         next_preferred_speed_, next_radius_, next_active_};
    const int blocks = (static_cast<int>(n_) + block_size - 1) / block_size;
    adaptive_step_kernel<<<blocks, block_size>>>(
        building_view_, aview, current, next,
        cur_room_, next_room_, cur_route_index_, next_route_index_,
        cur_target_exit_, next_target_exit_,
        cur_agent_route_offset_, next_agent_route_offset_,
        cur_agent_route_count_, next_agent_route_count_,
        cur_exit_used_, next_exit_used_, cur_unsafe_, next_unsafe_,
        cur_last_reroute_, next_last_reroute_, cur_distance_, next_distance_,
        cur_exposure_, next_exposure_, cur_exposure_seconds_,
        next_exposure_seconds_, cur_evacuation_time_, next_evacuation_time_,
        cur_reroute_count_, next_reroute_count_,
        physics_config_, static_cast<int>(n_));
    check_cuda(cudaGetLastError(), "launch adaptive step kernel");

    std::swap(cur_x_, next_x_);
    std::swap(cur_y_, next_y_);
    std::swap(cur_vx_, next_vx_);
    std::swap(cur_vy_, next_vy_);
    std::swap(cur_preferred_speed_, next_preferred_speed_);
    std::swap(cur_radius_, next_radius_);
    std::swap(cur_active_, next_active_);
    std::swap(cur_room_, next_room_);
    std::swap(cur_route_index_, next_route_index_);
    std::swap(cur_target_exit_, next_target_exit_);
    std::swap(cur_agent_route_offset_, next_agent_route_offset_);
    std::swap(cur_agent_route_count_, next_agent_route_count_);
    std::swap(cur_exit_used_, next_exit_used_);
    std::swap(cur_unsafe_, next_unsafe_);
    std::swap(cur_last_reroute_, next_last_reroute_);
    std::swap(cur_distance_, next_distance_);
    std::swap(cur_exposure_, next_exposure_);
    std::swap(cur_exposure_seconds_, next_exposure_seconds_);
    std::swap(cur_evacuation_time_, next_evacuation_time_);
    std::swap(cur_reroute_count_, next_reroute_count_);
}

} // namespace pcap::cuda
