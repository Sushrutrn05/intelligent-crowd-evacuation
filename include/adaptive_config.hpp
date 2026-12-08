#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace pcap {

enum class AdaptiveStrategy {
    Baseline,
    CongestionAware,
    CongestionHazardAware,
};

struct HazardZoneConfig {
    std::string id;
    std::string kind = "smoke";
    float x = 0.0f;
    float y = 0.0f;
    float radius = 1.0f;
    float initial_intensity = 0.0f;
    float peak_intensity = 1.0f;
    float growth_rate = 0.0f;
    float spread_rate = 0.0f;
    float max_radius = 0.0f;
};

// Fixed-layout hazard record shared by host controller, host physics and CUDA
// kernels. Dynamic intensity/radius are derived from elapsed simulation time.
struct HazardZonePOD {
    float x = 0.0f;
    float y = 0.0f;
    float radius = 0.0f;
    float initial_intensity = 0.0f;
    float peak_intensity = 1.0f;
    float growth_rate = 0.0f;
    float spread_rate = 0.0f;
    float max_radius = 0.0f;
};

struct AdaptiveWaypointPOD {
    float x = 0.0f;
    float y = 0.0f;
    int room_after = -1;
    int exit_index = -1;
};

// Every adaptive setting is owned by this separate configuration file. The
// legacy Config/BuildingSimConfig defaults are not extended with new keys.
struct AdaptiveConfig {
    AdaptiveStrategy strategy = AdaptiveStrategy::Baseline;
    int recalculation_interval = 50;
    float distance_weight = 1.0f;
    float congestion_weight = 1.0f;
    float queue_weight = 1.0f;
    float density_weight = 1.0f;
    float hazard_weight = 0.0f;
    float reroute_margin = 0.15f;
    float hysteresis_seconds = 1.0f;
    float exit_queue_radius = 4.0f;
    float corridor_density_radius = 4.0f;
    float congestion_capacity = 3.0f;
    float hazard_unsafe_threshold = 0.75f;
    float hazard_avoidance_strength = 0.0f;
    float hazard_speed_factor = 1.0f;
    std::vector<HazardZoneConfig> hazards;
};

AdaptiveConfig load_adaptive_config(const std::string& path);
void validate_adaptive_config(const AdaptiveConfig& config);
const char* adaptive_strategy_name(AdaptiveStrategy strategy);

} // namespace pcap
