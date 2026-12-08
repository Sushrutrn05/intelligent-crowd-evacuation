#include "openmp_adaptive.hpp"

#include "adaptive_physics.hpp"

#include <stdexcept>

namespace pcap {

void step_adaptive_openmp(const AdaptiveSimulation& simulation,
                          const AdaptiveState& current, AdaptiveState& next,
                          int step, int threads) {
    const std::size_t count = current.building.state.size();
    if (next.building.state.size() != count ||
        next.building.room.size() != count ||
        next.building.route_index.size() != count ||
        next.target_exit.size() != count ||
        next.agent_route_offset.size() != count ||
        next.agent_route_count.size() != count ||
        next.exit_used.size() != count ||
        next.unsafe_route.size() != count ||
        next.last_reroute_time.size() != count ||
        next.distance_traveled.size() != count ||
        next.hazard_exposure.size() != count ||
        next.hazard_exposure_seconds.size() != count ||
        next.evacuation_time.size() != count ||
        next.reroute_count.size() != count ||
        next.no_safe_route.size() != count ||
        next.emergency_fallback.size() != count ||
        next.trapped.size() != count ||
        next.fallback_count.size() != count) {
        throw std::invalid_argument("adaptive state buffer sizes differ");
    }
    if (count != simulation.agent_count())
        throw std::invalid_argument("adaptive state size does not match configured crowd");
    if (threads < 1) throw std::invalid_argument("OpenMP thread count must be positive");

    next = current;
    simulation.apply_controller(next, step);

    adaptive_physics::View aview;
    aview.waypoints = simulation.adaptive_view().waypoints;
    aview.agent_route_offset = next.agent_route_offset.data();
    aview.agent_route_count = next.agent_route_count.data();
    aview.target_exit = next.target_exit.data();
    aview.hazards = simulation.adaptive_view().hazards;
    aview.hazard_count = simulation.adaptive_view().hazard_count;
    aview.time = static_cast<float>(step) * simulation.config().dt;

    adaptive_physics::Config pcfg;
    const BuildingSimConfig& config = simulation.config();
    const AdaptiveConfig& adaptive = simulation.adaptive_config();
    pcfg.dt = config.dt;
    pcfg.mass = config.mass;
    pcfg.relaxation_time = config.relaxation_time;
    pcfg.max_speed = config.max_speed;
    pcfg.interaction_strength = config.interaction_strength;
    pcfg.interaction_range = config.interaction_range;
    pcfg.body_stiffness = config.body_stiffness;
    pcfg.interaction_cutoff = config.interaction_cutoff;
    pcfg.wall_strength = config.wall_strength;
    pcfg.wall_range = config.wall_range;
    pcfg.hazard_avoidance_strength = adaptive.hazard_avoidance_strength;
    pcfg.hazard_speed_factor = adaptive.hazard_speed_factor;
    pcfg.hazard_unsafe_threshold = adaptive.hazard_unsafe_threshold;
    pcfg.use_hazards =
        adaptive.strategy == AdaptiveStrategy::CongestionHazardAware ? 1 : 0;
    pcfg.track_hazards = simulation.adaptive_view().hazard_count > 0 ? 1 : 0;

    const int n = static_cast<int>(count);
    const ConstStateView current_view = view(current.building.state);
    const StateView next_view = view(next.building.state);
    const BuildingView& building = simulation.physics_view();

#pragma omp parallel for schedule(static) num_threads(threads)
    for (int i = 0; i < n; ++i) {
        adaptive_physics::update_one(
            i, n, building, aview, current_view, next_view,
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
