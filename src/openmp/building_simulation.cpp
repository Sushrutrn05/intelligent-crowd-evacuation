#include "openmp_building.hpp"

#include "building_physics.hpp"

#include <stdexcept>

namespace pcap {
void step_building_openmp(const BuildingSimulation& simulation,
                          const BuildingState& current, BuildingState& next,
                          int threads) {
    const std::size_t count = current.state.size();
    if (next.state.size() != count || next.room.size() != count ||
        next.route_index.size() != count) {
        throw std::invalid_argument("building state buffer sizes differ");
    }
    if (count != simulation.agent_count())
        throw std::invalid_argument("building state size does not match configured crowd");
    if (threads < 1) throw std::invalid_argument("OpenMP thread count must be positive");

    const int n = static_cast<int>(count);
    const ConstStateView current_view = view(current.state);
    const StateView next_view = view(next.state);
    const BuildingView& building = simulation.physics_view();
    const BuildingSimConfig& config = simulation.config();
    const int* current_room = current.room.data();
    int* next_room = next.room.data();
    const int* current_route_index = current.route_index.data();
    int* next_route_index = next.route_index.data();

#pragma omp parallel for schedule(static) num_threads(threads)
    for (int i = 0; i < n; ++i) {
        building_physics::update_one(i, n, building, current_view, next_view,
                                     current_room, next_room, current_route_index,
                                     next_route_index, config);
    }
}
} // namespace pcap
