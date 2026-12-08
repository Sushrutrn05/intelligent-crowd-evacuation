#include "building_output.hpp"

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

BuildingOutput::BuildingOutput(const std::string& prefix,
                               const BuildingSimulation& simulation,
                               const std::string& backend, int threads,
                               int block_size, const std::string& device)
    : simulation_(simulation), prefix_(prefix), backend_(backend),
      threads_(threads), block_size_(block_size), device_(device),
      snapshot_interval_(simulation.config().snapshot_interval),
      max_steps_(simulation.config().steps),
      snapshots_(prefix + "_snapshots.csv"), summary_(prefix + "_summary.csv") {
    if (!snapshots_ || !summary_)
        throw std::runtime_error("cannot create building output files at " + prefix);

    write_geometry_csv(simulation.building(), prefix + "_geometry.csv");
    write_connectivity_csv(simulation.building(), simulation.connectivity(),
                           prefix + "_connectivity.csv");

    snapshots_ << "step,time,id,x,y,vx,vy,preferred_speed,radius,active,room_id,"
                  "route_index,target_exit\n";
    summary_ << "step,time,active,exited";
    for (const Room& room : simulation.building().rooms)
        summary_ << ',' << csv_field(room.id + "_count");
    summary_ << ",simulation_ms\n";
    snapshots_ << std::setprecision(9);
    summary_ << std::setprecision(9);
}

void BuildingOutput::record(const BuildingState& state, int step, float time,
                            double simulation_ms, bool final_step) {
    const Building& building = simulation_.building();
    std::vector<int> room_counts(building.rooms.size(), 0);
    int active = 0;
    for (std::size_t i = 0; i < state.state.size(); ++i) {
        if (!state.state.active[i]) continue;
        ++active;
        const int room = state.room[i];
        if (room >= 0 && room < static_cast<int>(room_counts.size()))
            ++room_counts[static_cast<std::size_t>(room)];
    }
    const int total = static_cast<int>(state.state.size());
    summary_ << step << ',' << time << ',' << active << ',' << total - active;
    for (int count : room_counts) summary_ << ',' << count;
    summary_ << ',' << simulation_ms << '\n';
    summary_.flush();

    if (step % snapshot_interval_ == 0 || step == max_steps_ || final_step) {
        for (std::size_t i = 0; i < state.state.size(); ++i) {
            const SpawnRoute& route =
                simulation_.spawn_routes()[static_cast<std::size_t>(
                    simulation_.agent_spawn()[i])];
            std::string room_id;
            if (state.state.active[i] && state.room[i] >= 0)
                room_id = building.rooms[static_cast<std::size_t>(state.room[i])].id;
            std::string exit_id;
            if (route.target_exit >= 0)
                exit_id = building.exits[static_cast<std::size_t>(route.target_exit)].id;
            snapshots_ << step << ',' << time << ',' << i << ',' << state.state.x[i]
                       << ',' << state.state.y[i] << ',' << state.state.vx[i] << ','
                       << state.state.vy[i] << ',' << state.state.preferred_speed[i]
                       << ',' << state.state.radius[i] << ','
                       << static_cast<int>(state.state.active[i]) << ','
                       << csv_field(room_id) << ',' << state.route_index[i] << ','
                       << csv_field(exit_id) << '\n';
        }
        snapshots_.flush();
    }
}

void BuildingOutput::finish(double total_ms, double kernel_ms,
                            double transfer_ms) {
    std::ofstream run(prefix_ + "_run.csv");
    if (!run) throw std::runtime_error("cannot create building run metadata");
    const Building& building = simulation_.building();
    const BuildingSimConfig& config = simulation_.config();
    const double reported_kernel = kernel_ms >= 0.0 ? kernel_ms : total_ms;
    const double reported_transfer = transfer_ms >= 0.0 ? transfer_ms : 0.0;
    run << "backend,threads,block_size,device,building,agents,steps,"
           "snapshot_interval,seed,dt,radius,preferred_speed,mass,"
           "relaxation_time,max_speed,interaction_strength,interaction_range,"
           "body_stiffness,interaction_cutoff,wall_strength,wall_range,rooms,"
           "walls,doors,exits,obstacles,spawns,components,kernel_ms,transfer_ms,"
           "total_ms\n";
    run << std::setprecision(9) << csv_field(backend_) << ',' << threads_ << ','
        << block_size_ << ',' << csv_field(device_) << ','
        << csv_field(building.name) << ',' << simulation_.agent_count() << ','
        << config.steps << ',' << config.snapshot_interval << ',' << config.seed
        << ',' << config.dt << ',' << config.radius << ','
        << config.preferred_speed << ',' << config.mass << ','
        << config.relaxation_time << ',' << config.max_speed << ','
        << config.interaction_strength << ',' << config.interaction_range << ','
        << config.body_stiffness << ',' << config.interaction_cutoff << ','
        << config.wall_strength << ',' << config.wall_range << ','
        << building.rooms.size() << ',' << building.walls.size() << ','
        << building.doors.size() << ',' << building.exits.size() << ','
        << building.obstacles.size() << ',' << building.spawns.size() << ','
        << simulation_.connectivity().component_count << ',' << reported_kernel
        << ',' << reported_transfer << ',' << total_ms << '\n';
}

} // namespace pcap
