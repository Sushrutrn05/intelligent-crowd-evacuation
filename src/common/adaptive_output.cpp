#include "adaptive_output.hpp"

#include <iomanip>
#include <stdexcept>
#include <vector>

namespace pcap {
namespace {

std::string csv_field(const std::string& value) {
    if (value.find_first_of(",\"\r\n") == std::string::npos) return value;
    std::string quoted = "\"";
    for (char character : value) {
        if (character == '"') quoted += "\"\"";
        else quoted += character;
    }
    quoted += '"';
    return quoted;
}

} // namespace

AdaptiveOutput::AdaptiveOutput(const std::string& prefix,
                               const AdaptiveSimulation& simulation,
                               const std::string& backend, int threads,
                               int block_size, const std::string& device)
    : simulation_(simulation), prefix_(prefix), backend_(backend),
      threads_(threads), block_size_(block_size), device_(device),
      snapshot_interval_(simulation.config().snapshot_interval),
      max_steps_(simulation.config().steps),
      snapshots_(prefix + "_snapshots.csv"),
      summary_(prefix + "_summary.csv"), metrics_(prefix + "_metrics.csv") {
    if (!snapshots_ || !summary_ || !metrics_)
        throw std::runtime_error("cannot create adaptive output files at " + prefix);

    const Building& building = simulation.base().building();
    write_geometry_csv(building, prefix + "_geometry.csv");
    write_connectivity_csv(building, simulation.base().connectivity(),
                           prefix + "_connectivity.csv");

    snapshots_ << "step,time,id,x,y,vx,vy,preferred_speed,radius,active,room_id,"
                  "route_index,target_exit,exit_used,unsafe_route,no_safe_route,"
                  "emergency_fallback,trapped,fallback_count,distance_traveled,"
                  "hazard_exposure,hazard_exposure_seconds,evacuation_time\n";
    summary_ << "step,time,active,exited,evacuation_fraction,average_travel_distance,"
                "average_hazard_exposure,average_hazard_exposure_seconds,"
                "average_evacuation_time,max_exit_congestion,mean_room_density,"
                "mean_exit_utilization,reroutes,unsafe_routes,no_safe_route,"
                "trapped,emergency_fallback,fallback_decisions,simulation_ms\n";
    metrics_ << "step,time,active,exited,evacuation_fraction,average_travel_distance,"
                "average_hazard_exposure,average_hazard_exposure_seconds,"
                "average_evacuation_time,max_exit_congestion,mean_room_density,"
                "mean_exit_utilization,reroutes,unsafe_routes,no_safe_route,"
                "trapped,emergency_fallback,fallback_decisions";
    for (std::size_t e = 0; e < building.exits.size(); ++e) {
        const std::string id = csv_field(building.exits[e].id);
        metrics_ << ",utilization_" << id << ",queue_" << id << ",congestion_" << id;
    }
    metrics_ << "\n";

    snapshots_ << std::setprecision(9);
    summary_ << std::setprecision(9);
    metrics_ << std::setprecision(9);
}

void AdaptiveOutput::record(const AdaptiveState& state,
                            const AdaptiveStepMetrics& metrics, int step,
                            float time, double simulation_ms, bool final_step) {
    const Building& building = simulation_.base().building();
    summary_ << step << ',' << time << ',' << metrics.active << ',' << metrics.exited
             << ',' << metrics.evacuation_fraction << ','
             << metrics.average_travel_distance << ','
             << metrics.average_hazard_exposure << ','
             << metrics.average_hazard_exposure_seconds << ','
             << metrics.average_evacuation_time << ','
             << metrics.max_exit_congestion << ',' << metrics.mean_room_density << ','
             << metrics.mean_exit_utilization << ',' << metrics.reroutes << ','
             << metrics.unsafe_routes << ',' << metrics.no_safe_route << ','
             << metrics.trapped << ',' << metrics.emergency_fallback << ','
             << metrics.fallback_decisions << ',' << simulation_ms << '\n';
    summary_.flush();

    metrics_ << step << ',' << time << ',' << metrics.active << ',' << metrics.exited
             << ',' << metrics.evacuation_fraction << ','
             << metrics.average_travel_distance << ','
             << metrics.average_hazard_exposure << ','
             << metrics.average_hazard_exposure_seconds << ','
             << metrics.average_evacuation_time << ','
             << metrics.max_exit_congestion << ',' << metrics.mean_room_density << ','
             << metrics.mean_exit_utilization << ',' << metrics.reroutes << ','
             << metrics.unsafe_routes << ',' << metrics.no_safe_route << ','
             << metrics.trapped << ',' << metrics.emergency_fallback << ','
             << metrics.fallback_decisions;
    for (std::size_t e = 0; e < building.exits.size(); ++e) {
        metrics_ << ',' << metrics.exit_usage[e] << ',' << metrics.exit_queue[e]
                 << ',' << metrics.exit_congestion[e];
    }
    metrics_ << '\n';
    metrics_.flush();

    if (step % snapshot_interval_ == 0 || step == max_steps_ || final_step) {
        for (std::size_t i = 0; i < state.building.state.size(); ++i) {
            std::string room_id;
            if (state.building.state.active[i] && state.building.room[i] >= 0)
                room_id = building.rooms[static_cast<std::size_t>(state.building.room[i])].id;
            std::string target_id;
            if (state.target_exit[i] >= 0)
                target_id = building.exits[static_cast<std::size_t>(state.target_exit[i])].id;
            std::string used_id;
            if (state.exit_used[i] >= 0)
                used_id = building.exits[static_cast<std::size_t>(state.exit_used[i])].id;
            snapshots_ << step << ',' << time << ',' << i << ','
                       << state.building.state.x[i] << ',' << state.building.state.y[i]
                       << ',' << state.building.state.vx[i] << ','
                       << state.building.state.vy[i] << ','
                       << state.building.state.preferred_speed[i] << ','
                       << state.building.state.radius[i] << ','
                       << static_cast<int>(state.building.state.active[i]) << ','
                       << csv_field(room_id) << ',' << state.building.route_index[i]
                       << ',' << csv_field(target_id) << ',' << csv_field(used_id)
                       << ',' << static_cast<int>(state.unsafe_route[i]) << ','
                       << static_cast<int>(state.no_safe_route[i]) << ','
                       << static_cast<int>(state.emergency_fallback[i]) << ','
                       << static_cast<int>(state.trapped[i]) << ','
                       << state.fallback_count[i] << ','
                       << state.distance_traveled[i] << ','
                       << state.hazard_exposure[i] << ','
                       << state.hazard_exposure_seconds[i] << ','
                       << state.evacuation_time[i] << '\n';
        }
        snapshots_.flush();
    }
}

void AdaptiveOutput::finish(double total_ms, double kernel_ms, double transfer_ms) {
    std::ofstream run(prefix_ + "_run.csv");
    if (!run) throw std::runtime_error("cannot create adaptive run metadata");
    const Building& building = simulation_.base().building();
    const BuildingSimConfig& config = simulation_.config();
    const AdaptiveConfig& adaptive = simulation_.adaptive_config();
    const double reported_kernel = kernel_ms >= 0.0 ? kernel_ms : total_ms;
    const double reported_transfer = transfer_ms >= 0.0 ? transfer_ms : 0.0;

    run << "backend,threads,block_size,device,building,agents,steps,"
           "snapshot_interval,seed,dt,strategy,recalculation_interval,"
           "distance_weight,congestion_weight,queue_weight,density_weight,"
           "hazard_weight,reroute_margin,hysteresis_seconds,exit_queue_radius,"
           "corridor_density_radius,congestion_capacity,hazard_unsafe_threshold,"
           "hazard_avoidance_strength,hazard_speed_factor,hazard_zones,"
           "rooms,walls,doors,exits,obstacles,spawns,"
           "kernel_ms,transfer_ms,total_ms\n";
    run << std::setprecision(9) << csv_field(backend_) << ',' << threads_ << ','
        << block_size_ << ',' << csv_field(device_) << ','
        << csv_field(building.name) << ',' << simulation_.agent_count() << ','
        << config.steps << ',' << config.snapshot_interval << ',' << config.seed
        << ',' << config.dt << ','
        << csv_field(pcap::adaptive_strategy_name(adaptive.strategy)) << ','
        << adaptive.recalculation_interval << ',' << adaptive.distance_weight << ','
        << adaptive.congestion_weight << ',' << adaptive.queue_weight << ','
        << adaptive.density_weight << ',' << adaptive.hazard_weight << ','
        << adaptive.reroute_margin << ',' << adaptive.hysteresis_seconds << ','
        << adaptive.exit_queue_radius << ',' << adaptive.corridor_density_radius << ','
        << adaptive.congestion_capacity << ',' << adaptive.hazard_unsafe_threshold << ','
        << adaptive.hazard_avoidance_strength << ',' << adaptive.hazard_speed_factor
        << ',' << adaptive.hazards.size() << ',' << building.rooms.size() << ','
        << building.walls.size() << ',' << building.doors.size() << ','
        << building.exits.size() << ',' << building.obstacles.size() << ','
        << building.spawns.size() << ',' << reported_kernel << ','
        << reported_transfer << ',' << total_ms << '\n';
}

} // namespace pcap
