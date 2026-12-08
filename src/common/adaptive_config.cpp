#include "adaptive_config.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace pcap {
namespace {

std::string trim(const std::string& value) {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

std::vector<std::string> split_fields(const std::string& value) {
    std::vector<std::string> fields;
    std::size_t start = 0;
    while (true) {
        const auto comma = value.find(',', start);
        if (comma == std::string::npos) {
            fields.push_back(trim(value.substr(start)));
            break;
        }
        fields.push_back(trim(value.substr(start, comma - start)));
        start = comma + 1;
    }
    return fields;
}

float parse_float(const std::string& value, const std::string& where) {
    std::size_t consumed = 0;
    float result = 0.0f;
    try {
        result = std::stof(value, &consumed);
    } catch (...) {
        throw std::runtime_error(where + ": invalid float '" + value + "'");
    }
    if (consumed != value.size() || !std::isfinite(result))
        throw std::runtime_error(where + ": invalid float '" + value + "'");
    return result;
}

int parse_int(const std::string& value, const std::string& where) {
    const float parsed = parse_float(value, where);
    if (parsed != std::floor(parsed) || parsed < -2147483648.0f ||
        parsed > 2147483647.0f)
        throw std::runtime_error(where + ": invalid integer '" + value + "'");
    return static_cast<int>(parsed);
}

void require_field_count(const std::vector<std::string>& fields, std::size_t count,
                         const std::string& where, const std::string& key) {
    if (fields.size() != count)
        throw std::runtime_error(where + ": '" + key + "' expects " +
                                 std::to_string(count) + " fields, found " +
                                 std::to_string(fields.size()));
}

HazardZoneConfig parse_hazard(const std::vector<std::string>& fields,
                              const std::string& where) {
    if (fields.size() != 10)
        throw std::runtime_error(where +
                                 ": 'hazard' expects id,kind,x,y,radius,"
                                 "initial_intensity,peak_intensity,growth_rate,"
                                 "spread_rate,max_radius (10 fields)");
    HazardZoneConfig zone;
    zone.id = fields[0];
    zone.kind = fields[1];
    if (zone.id.empty() || zone.kind.empty())
        throw std::runtime_error(where + ": hazard id and kind must not be empty");
    if (zone.kind != "fire" && zone.kind != "smoke")
        throw std::runtime_error(where + ": hazard kind must be fire or smoke");
    zone.x = parse_float(fields[2], where);
    zone.y = parse_float(fields[3], where);
    zone.radius = parse_float(fields[4], where);
    zone.initial_intensity = parse_float(fields[5], where);
    zone.peak_intensity = parse_float(fields[6], where);
    zone.growth_rate = parse_float(fields[7], where);
    zone.spread_rate = parse_float(fields[8], where);
    zone.max_radius = parse_float(fields[9], where);
    return zone;
}

} // namespace

const char* adaptive_strategy_name(AdaptiveStrategy strategy) {
    switch (strategy) {
    case AdaptiveStrategy::Baseline: return "baseline";
    case AdaptiveStrategy::CongestionAware: return "congestion";
    case AdaptiveStrategy::CongestionHazardAware: return "congestion_hazard";
    }
    return "unknown";
}

void validate_adaptive_config(const AdaptiveConfig& config) {
    const auto nonnegative = [](float value) {
        return std::isfinite(value) && value >= 0.0f;
    };
    const auto positive = [](float value) {
        return std::isfinite(value) && value > 0.0f;
    };
    if (config.recalculation_interval <= 0)
        throw std::invalid_argument("adaptive recalculation_interval must be positive");
    if (!nonnegative(config.distance_weight) || !nonnegative(config.congestion_weight) ||
        !nonnegative(config.queue_weight) || !nonnegative(config.density_weight) ||
        !nonnegative(config.hazard_weight))
        throw std::invalid_argument("adaptive cost weights must be non-negative");
    if (config.distance_weight + config.congestion_weight + config.queue_weight +
            config.density_weight + config.hazard_weight <= 0.0f)
        throw std::invalid_argument("at least one adaptive cost weight must be positive");
    if (config.reroute_margin < 0.0f || !std::isfinite(config.reroute_margin))
        throw std::invalid_argument("adaptive reroute_margin must be non-negative");
    if (!positive(config.hysteresis_seconds))
        throw std::invalid_argument("adaptive hysteresis_seconds must be positive");
    if (!positive(config.exit_queue_radius) ||
        !positive(config.corridor_density_radius) ||
        !positive(config.congestion_capacity))
        throw std::invalid_argument("adaptive radii and capacity must be positive");
    if (!positive(config.hazard_unsafe_threshold) ||
        !nonnegative(config.hazard_avoidance_strength) ||
        !positive(config.hazard_speed_factor))
        throw std::invalid_argument("invalid adaptive hazard parameters");

    std::set<std::string> ids;
    for (const HazardZoneConfig& zone : config.hazards) {
        if (!ids.insert(zone.id).second)
            throw std::invalid_argument("duplicate hazard id: " + zone.id);
        if (!positive(zone.radius) || !nonnegative(zone.initial_intensity) ||
            !nonnegative(zone.peak_intensity) || !nonnegative(zone.growth_rate) ||
            !nonnegative(zone.spread_rate))
            throw std::invalid_argument("invalid hazard zone values: " + zone.id);
        if (zone.peak_intensity < zone.initial_intensity)
            throw std::invalid_argument("hazard peak_intensity must be at least "
                                        "initial_intensity: " + zone.id);
        if (zone.max_radius < 0.0f || !std::isfinite(zone.max_radius))
            throw std::invalid_argument("invalid hazard max_radius: " + zone.id);
        if (zone.max_radius > 0.0f && zone.max_radius < zone.radius)
            throw std::invalid_argument("hazard max_radius must not be smaller than "
                                        "initial radius: " + zone.id);
    }
    if (config.strategy == AdaptiveStrategy::CongestionHazardAware && config.hazards.empty())
        throw std::invalid_argument("congestion_hazard strategy requires at least one hazard");
}

AdaptiveConfig load_adaptive_config(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open adaptive configuration: " + path);

    AdaptiveConfig config;
    std::map<std::string, std::string> scalars;
    std::set<std::string> scalar_keys;
    std::string line;
    int line_number = 0;
    while (std::getline(input, line)) {
        ++line_number;
        const auto comment = line.find('#');
        if (comment != std::string::npos) line.resize(comment);
        if (trim(line).empty()) continue;
        const auto equals = line.find('=');
        const std::string where = path + ":" + std::to_string(line_number);
        if (equals == std::string::npos)
            throw std::runtime_error(where + ": expected key=value");
        const std::string key = trim(line.substr(0, equals));
        const std::string raw = trim(line.substr(equals + 1));
        if (key.empty()) throw std::runtime_error(where + ": empty key");

        if (key == "hazard") {
            config.hazards.push_back(parse_hazard(split_fields(raw), where));
            continue;
        }
        if (!scalar_keys.insert(key).second)
            throw std::runtime_error(where + ": duplicate key '" + key + "'");
        scalars[key] = raw;
    }

    auto set_float = [&](const char* key, float& target) {
        const auto it = scalars.find(key);
        if (it == scalars.end()) return;
        target = parse_float(it->second, path + ": key " + key);
    };
    auto set_int = [&](const char* key, int& target) {
        const auto it = scalars.find(key);
        if (it == scalars.end()) return;
        target = parse_int(it->second, path + ": key " + key);
    };
    auto set_strategy = [&](const char* key, AdaptiveStrategy& target) {
        const auto it = scalars.find(key);
        if (it == scalars.end()) return;
        const std::string& name = it->second;
        if (name == "baseline") target = AdaptiveStrategy::Baseline;
        else if (name == "congestion") target = AdaptiveStrategy::CongestionAware;
        else if (name == "congestion_hazard" || name == "congestion+hazard" ||
                 name == "hazard")
            target = AdaptiveStrategy::CongestionHazardAware;
        else
            throw std::runtime_error(path + ": key " + key +
                                     ": unknown strategy '" + name + "'");
    };

    set_strategy("strategy", config.strategy);
    set_int("recalculation_interval", config.recalculation_interval);
    set_float("distance_weight", config.distance_weight);
    set_float("congestion_weight", config.congestion_weight);
    set_float("queue_weight", config.queue_weight);
    set_float("density_weight", config.density_weight);
    set_float("hazard_weight", config.hazard_weight);
    set_float("reroute_margin", config.reroute_margin);
    set_float("hysteresis_seconds", config.hysteresis_seconds);
    set_float("exit_queue_radius", config.exit_queue_radius);
    set_float("corridor_density_radius", config.corridor_density_radius);
    set_float("congestion_capacity", config.congestion_capacity);
    set_float("hazard_unsafe_threshold", config.hazard_unsafe_threshold);
    set_float("hazard_avoidance_strength", config.hazard_avoidance_strength);
    set_float("hazard_speed_factor", config.hazard_speed_factor);

    const std::set<std::string> known = {
        "strategy", "recalculation_interval", "distance_weight",
        "congestion_weight", "queue_weight", "density_weight", "hazard_weight",
        "reroute_margin", "hysteresis_seconds", "exit_queue_radius",
        "corridor_density_radius", "congestion_capacity",
        "hazard_unsafe_threshold", "hazard_avoidance_strength",
        "hazard_speed_factor",
    };
    for (const auto& entry : scalars) {
        if (known.count(entry.first) == 0)
            throw std::runtime_error(path + ": unknown adaptive key '" + entry.first + "'");
    }

    validate_adaptive_config(config);
    return config;
}

} // namespace pcap
