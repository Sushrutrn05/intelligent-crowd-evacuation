#include "building.hpp"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <initializer_list>
#include <map>
#include <queue>
#include <set>
#include <sstream>
#include <stdexcept>

namespace pcap {
namespace {

constexpr float kEps = 1e-4f;

bool finite_value(float value) { return std::isfinite(value); }

bool finite_rect(const Rect& rect) {
    return finite_value(rect.x0) && finite_value(rect.y0) &&
           finite_value(rect.x1) && finite_value(rect.y1);
}

bool positive_size(float value) { return finite_value(value) && value > kEps; }

bool inside_bounds(float x, float y, const Rect& bounds) {
    return x >= bounds.x0 - kEps && x <= bounds.x1 + kEps &&
           y >= bounds.y0 - kEps && y <= bounds.y1 + kEps;
}

bool rect_inside(const Rect& inner, const Rect& outer) {
    return inner.x0 >= outer.x0 - kEps && inner.y0 >= outer.y0 - kEps &&
           inner.x1 <= outer.x1 + kEps && inner.y1 <= outer.y1 + kEps;
}

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

std::string trim(std::string text) {
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    const auto last = text.find_last_not_of(" \t\r\n");
    return text.substr(first, last - first + 1);
}

std::string line_location(const std::string& source, std::size_t line) {
    return source + ":" + std::to_string(line);
}

float parse_float(const std::string& field, const std::string& where) {
    std::size_t used = 0;
    float value = 0.0f;
    try {
        value = std::stof(field, &used);
    } catch (const std::exception&) {
        throw std::runtime_error(where + ": invalid number '" + field + "'");
    }
    if (used != field.size() || !finite_value(value))
        throw std::runtime_error(where + ": invalid number '" + field + "'");
    return value;
}

int parse_int(const std::string& field, const std::string& where) {
    std::size_t used = 0;
    long long value = 0;
    try {
        value = std::stoll(field, &used);
    } catch (const std::exception&) {
        throw std::runtime_error(where + ": invalid integer '" + field + "'");
    }
    if (used != field.size() || value < INT32_MIN || value > INT32_MAX)
        throw std::runtime_error(where + ": invalid integer '" + field + "'");
    return static_cast<int>(value);
}

bool parse_bool(const std::string& field, const std::string& where) {
    if (field == "0" || field == "false") return false;
    if (field == "1" || field == "true") return true;
    throw std::runtime_error(where + ": invalid boolean '" + field + "' (use 0 or 1)");
}

bool point_in_rect(float x, float y, const Rect& rect, float eps = kEps) {
    return x >= rect.x0 - eps && x <= rect.x1 + eps &&
           y >= rect.y0 - eps && y <= rect.y1 + eps;
}

// True when a horizontal or vertical segment lies on one of the rectangle's
// four edges. Diagonal openings cannot be mapped to rectangle boundaries.
bool segment_on_rect_boundary(float x1, float y1, float x2, float y2, const Rect& rect) {
    constexpr float boundary_eps = 1e-3f;
    if (std::abs(y1 - y2) <= boundary_eps) {
        const bool on_edge = std::abs(y1 - rect.y0) <= boundary_eps ||
                             std::abs(y1 - rect.y1) <= boundary_eps;
        const float lo = std::min(x1, x2), hi = std::max(x1, x2);
        return on_edge && lo >= rect.x0 - boundary_eps && hi <= rect.x1 + boundary_eps;
    }
    if (std::abs(x1 - x2) <= boundary_eps) {
        const bool on_edge = std::abs(x1 - rect.x0) <= boundary_eps ||
                             std::abs(x1 - rect.x1) <= boundary_eps;
        const float lo = std::min(y1, y2), hi = std::max(y1, y2);
        return on_edge && lo >= rect.y0 - boundary_eps && hi <= rect.y1 + boundary_eps;
    }
    return false;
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

void require_field_count(const std::vector<std::string>& fields, std::size_t expected,
                         const std::string& where, const std::string& key) {
    if (fields.size() != expected) {
        throw std::runtime_error(where + ": '" + key + "' expects " +
                                 std::to_string(expected) + " fields, found " +
                                 std::to_string(fields.size()));
    }
}

std::string number(float value) {
    std::ostringstream stream;
    stream << std::setprecision(9) << value;
    return stream.str();
}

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

void write_row(std::ostream& out, std::initializer_list<std::string> fields) {
    if (fields.size() != 14)
        throw std::runtime_error("geometry row must have 14 fields");
    bool first = true;
    for (const std::string& field : fields) {
        if (!first) out << ',';
        out << csv_field(field);
        first = false;
    }
    out << '\n';
}

} // namespace

void Building::finalize() {
    require(!name.empty(), "building name must not be empty");
    require(finite_rect(bounds) && positive_size(bounds.width()) &&
                positive_size(bounds.height()),
            "building bounds must be finite and have positive width and height");
    require(!rooms.empty(), "building must contain at least one room or corridor");
    require(!exits.empty(), "building must contain at least one exit");

    std::map<std::string, int> room_ids;
    for (std::size_t i = 0; i < rooms.size(); ++i) {
        Room& room = rooms[i];
        require(!room.id.empty(),
                "room " + std::to_string(i) + " has an empty id");
        require(!room.name.empty(),
                "room '" + room.id + "' has an empty name");
        require(room.kind == "room" || room.kind == "corridor",
                "room '" + room.id + "' has unknown kind '" + room.kind + "'");
        require(room_ids.emplace(room.id, static_cast<int>(i)).second,
                "duplicate room/corridor id '" + room.id + "'");
        require(finite_rect(room.area) && positive_size(room.area.width()) &&
                    positive_size(room.area.height()),
                "room '" + room.id + "' must have finite bounds with positive size");
        require(rect_inside(room.area, bounds),
                "room '" + room.id + "' lies outside the building bounds");
        room.index = static_cast<int>(i);
    }

    for (std::size_t i = 0; i < walls.size(); ++i) {
        Wall& wall = walls[i];
        require(finite_value(wall.x1) && finite_value(wall.y1) &&
                    finite_value(wall.x2) && finite_value(wall.y2),
                "wall " + std::to_string(i) + " has a non-finite coordinate");
        require(inside_bounds(wall.x1, wall.y1, bounds) &&
                    inside_bounds(wall.x2, wall.y2, bounds),
                "wall " + std::to_string(i) + " lies outside the building bounds");
        require(wall.length() > kEps,
                "wall " + std::to_string(i) + " has zero length");
        wall.index = static_cast<int>(i);
    }

    std::map<std::string, int> door_ids;
    for (std::size_t i = 0; i < doors.size(); ++i) {
        Door& door = doors[i];
        require(!door.id.empty(),
                "door " + std::to_string(i) + " has an empty id");
        require(!door.name.empty(),
                "door '" + door.id + "' has an empty name");
        require(door_ids.emplace(door.id, static_cast<int>(i)).second,
                "duplicate door id '" + door.id + "'");
        require(finite_value(door.x1) && finite_value(door.y1) &&
                    finite_value(door.x2) && finite_value(door.y2),
                "door '" + door.id + "' has a non-finite coordinate");
        require(inside_bounds(door.x1, door.y1, bounds) &&
                    inside_bounds(door.x2, door.y2, bounds),
                "door '" + door.id + "' lies outside the building bounds");
        require(door.width() > kEps,
                "door '" + door.id + "' has zero width");
        door.index = static_cast<int>(i);
    }

    std::map<std::string, int> exit_ids;
    for (std::size_t i = 0; i < exits.size(); ++i) {
        Exit& exit = exits[i];
        require(!exit.id.empty(),
                "exit " + std::to_string(i) + " has an empty id");
        require(!exit.name.empty(),
                "exit '" + exit.id + "' has an empty name");
        require(exit_ids.emplace(exit.id, static_cast<int>(i)).second,
                "duplicate exit id '" + exit.id + "'");
        require(finite_value(exit.x1) && finite_value(exit.y1) &&
                    finite_value(exit.x2) && finite_value(exit.y2),
                "exit '" + exit.id + "' has a non-finite coordinate");
        require(inside_bounds(exit.x1, exit.y1, bounds) &&
                    inside_bounds(exit.x2, exit.y2, bounds),
                "exit '" + exit.id + "' lies outside the building bounds");
        require(exit.width() > kEps,
                "exit '" + exit.id + "' has zero width");
        require(finite_value(exit.nx) && finite_value(exit.ny),
                "exit '" + exit.id + "' has a non-finite normal");
        const float normal_length = std::sqrt(exit.nx * exit.nx + exit.ny * exit.ny);
        require(normal_length > kEps,
                "exit '" + exit.id + "' has a zero-length normal");
        exit.nx /= normal_length;
        exit.ny /= normal_length;
        exit.index = static_cast<int>(i);
    }

    for (std::size_t i = 0; i < obstacles.size(); ++i) {
        Circle& circle = obstacles[i];
        require(finite_value(circle.x) && finite_value(circle.y) &&
                    finite_value(circle.radius),
                "obstacle " + std::to_string(i) + " has a non-finite value");
        require(circle.radius > kEps,
                "obstacle " + std::to_string(i) + " must have a positive radius");
        require(circle.x - circle.radius >= bounds.x0 - kEps &&
                    circle.x + circle.radius <= bounds.x1 + kEps &&
                    circle.y - circle.radius >= bounds.y0 - kEps &&
                    circle.y + circle.radius <= bounds.y1 + kEps,
                "obstacle " + std::to_string(i) + " lies outside the building bounds");
        circle.index = static_cast<int>(i);
    }

    for (std::size_t i = 0; i < spawns.size(); ++i) {
        SpawnRegion& spawn = spawns[i];
        require(!spawn.room_id.empty(),
                "spawn " + std::to_string(i) + " has an empty room id");
        const auto room = room_ids.find(spawn.room_id);
        require(room != room_ids.end(),
                "spawn " + std::to_string(i) + " references unknown room '" +
                    spawn.room_id + "'");
        spawn.room_index = room->second;
        require(spawn.count >= 0,
                "spawn " + std::to_string(i) + " has a negative count");
        const Rect& room_area = rooms[static_cast<std::size_t>(room->second)].area;
        if (spawn.area_specified) {
            require(finite_rect(spawn.area) && positive_size(spawn.area.width()) &&
                        positive_size(spawn.area.height()),
                    "spawn " + std::to_string(i) +
                        " must have finite bounds with positive size");
            require(rect_inside(spawn.area, room_area),
                    "spawn " + std::to_string(i) + " area lies outside room '" +
                        spawn.room_id + "'");
        } else {
            spawn.area = room_area;
        }
    }
}

BuildingConnectivity analyze_connectivity(const Building& building) {
    const std::size_t room_count = building.rooms.size();
    require(room_count > 0, "building must contain at least one room or corridor");

    BuildingConnectivity connectivity;
    connectivity.room_neighbors.assign(room_count, {});
    connectivity.room_doors.assign(room_count, {});
    connectivity.room_exits.assign(room_count, {});
    connectivity.room_component.assign(room_count, -1);
    connectivity.room_reaches_exit.assign(room_count, 0);

    // Rooms may share a boundary, but their interiors must not overlap.
    for (std::size_t i = 0; i < room_count; ++i) {
        for (std::size_t j = i + 1; j < room_count; ++j) {
            const Rect& a = building.rooms[i].area;
            const Rect& b = building.rooms[j].area;
            const float overlap_x = std::min(a.x1, b.x1) - std::max(a.x0, b.x0);
            const float overlap_y = std::min(a.y1, b.y1) - std::max(a.y0, b.y0);
            require(overlap_x <= kEps || overlap_y <= kEps,
                    "rooms '" + building.rooms[i].id + "' and '" +
                        building.rooms[j].id + "' overlap");
        }
    }

    for (std::size_t d = 0; d < building.doors.size(); ++d) {
        const Door& door = building.doors[d];
        std::vector<int> candidates;
        for (std::size_t r = 0; r < room_count; ++r) {
            if (segment_on_rect_boundary(door.x1, door.y1, door.x2, door.y2,
                                         building.rooms[r].area))
                candidates.push_back(static_cast<int>(r));
        }
        require(candidates.size() == 2,
                "door '" + door.id +
                    "' must lie on the shared boundary of exactly two rooms");
        std::sort(candidates.begin(), candidates.end());
        const int room_a = candidates[0], room_b = candidates[1];

        const float mx = (door.x1 + door.x2) * 0.5f;
        const float my = (door.y1 + door.y2) * 0.5f;
        const float dx = door.x2 - door.x1, dy = door.y2 - door.y1;
        const float length = std::sqrt(dx * dx + dy * dy);
        require(length > kEps, "door '" + door.id + "' has zero width");
        const float nx = -dy / length, ny = dx / length;
        auto side = [&](int room) {
            const Rect& area = building.rooms[static_cast<std::size_t>(room)].area;
            const float cx = (area.x0 + area.x1) * 0.5f;
            const float cy = (area.y0 + area.y1) * 0.5f;
            return (cx - mx) * nx + (cy - my) * ny;
        };
        const float side_a = side(room_a), side_b = side(room_b);
        require(side_a * side_b < -kEps,
                "door '" + door.id + "' must connect rooms on opposite sides");
        const int positive_room = side_a > 0.0f ? room_a : room_b;
        const int negative_room = positive_room == room_a ? room_b : room_a;
        const float sample = 1e-3f;
        require(point_in_rect(mx + nx * sample, my + ny * sample,
                              building.rooms[static_cast<std::size_t>(positive_room)].area),
                "door '" + door.id + "' opening does not lie inside room '" +
                    building.rooms[static_cast<std::size_t>(positive_room)].id + "'");
        require(point_in_rect(mx - nx * sample, my - ny * sample,
                              building.rooms[static_cast<std::size_t>(negative_room)].area),
                "door '" + door.id + "' opening does not lie inside room '" +
                    building.rooms[static_cast<std::size_t>(negative_room)].id + "'");

        DoorConnection connection;
        connection.door = static_cast<int>(d);
        connection.room_a = room_a;
        connection.room_b = room_b;
        connection.open = !door.closed;
        connectivity.doors.push_back(connection);
        connectivity.room_doors[static_cast<std::size_t>(room_a)].push_back(
            static_cast<int>(d));
        connectivity.room_doors[static_cast<std::size_t>(room_b)].push_back(
            static_cast<int>(d));
        if (connection.open) {
            connectivity.room_neighbors[static_cast<std::size_t>(room_a)].push_back(room_b);
            connectivity.room_neighbors[static_cast<std::size_t>(room_b)].push_back(room_a);
        }
    }

    for (std::size_t e = 0; e < building.exits.size(); ++e) {
        const Exit& exit = building.exits[e];
        std::vector<int> candidates;
        for (std::size_t r = 0; r < room_count; ++r) {
            if (segment_on_rect_boundary(exit.x1, exit.y1, exit.x2, exit.y2,
                                         building.rooms[r].area))
                candidates.push_back(static_cast<int>(r));
        }
        require(candidates.size() == 1,
                "exit '" + exit.id + "' must lie on exactly one room boundary");
        const int room = candidates[0];
        const Rect& area = building.rooms[static_cast<std::size_t>(room)].area;
        const float mx = (exit.x1 + exit.x2) * 0.5f;
        const float my = (exit.y1 + exit.y2) * 0.5f;
        const float cx = (area.x0 + area.x1) * 0.5f;
        const float cy = (area.y0 + area.y1) * 0.5f;
        require((cx - mx) * exit.nx + (cy - my) * exit.ny < -kEps,
                "exit '" + exit.id + "' normal must point out of room '" +
                    building.rooms[static_cast<std::size_t>(room)].id + "'");

        // The outward side of an exit must not open into another walkable room.
        const float sample = 1e-3f;
        for (std::size_t other = 0; other < room_count; ++other) {
            require(!point_in_rect(mx + exit.nx * sample, my + exit.ny * sample,
                                   building.rooms[other].area),
                    "exit '" + exit.id + "' opens into room '" +
                        building.rooms[other].id + "'");
        }
        connectivity.exits.push_back({static_cast<int>(e), room});
        connectivity.room_exits[static_cast<std::size_t>(room)].push_back(
            static_cast<int>(e));
    }

    for (auto& neighbors : connectivity.room_neighbors) {
        std::sort(neighbors.begin(), neighbors.end());
        neighbors.erase(std::unique(neighbors.begin(), neighbors.end()), neighbors.end());
    }
    for (auto& doors : connectivity.room_doors) {
        std::sort(doors.begin(), doors.end());
        doors.erase(std::unique(doors.begin(), doors.end()), doors.end());
    }
    for (auto& exits : connectivity.room_exits) {
        std::sort(exits.begin(), exits.end());
        exits.erase(std::unique(exits.begin(), exits.end()), exits.end());
    }

    // Connected components follow open doors only. Closed doors stay as
    // geometric barriers but do not connect their two rooms.
    int component = 0;
    for (std::size_t start = 0; start < room_count; ++start) {
        if (connectivity.room_component[start] != -1) continue;
        std::queue<int> pending;
        pending.push(static_cast<int>(start));
        connectivity.room_component[start] = component;
        while (!pending.empty()) {
            const int room = pending.front();
            pending.pop();
            for (int neighbor : connectivity.room_neighbors[static_cast<std::size_t>(room)]) {
                if (connectivity.room_component[static_cast<std::size_t>(neighbor)] == -1) {
                    connectivity.room_component[static_cast<std::size_t>(neighbor)] = component;
                    pending.push(neighbor);
                }
            }
        }
        ++component;
    }
    connectivity.component_count = component;

    std::vector<char> component_has_exit(static_cast<std::size_t>(component), 0);
    for (const ExitConnection& connection : connectivity.exits) {
        const int c = connectivity.room_component[static_cast<std::size_t>(connection.room)];
        if (c >= 0) component_has_exit[static_cast<std::size_t>(c)] = 1;
    }
    for (std::size_t r = 0; r < room_count; ++r) {
        connectivity.room_reaches_exit[r] =
            component_has_exit[static_cast<std::size_t>(connectivity.room_component[r])];
    }
    return connectivity;
}

Building parse_building(std::istream& input, const std::string& source_name) {
    Building building;
    std::set<std::string> scalar_keys;
    std::string line;
    std::size_t line_number = 0;
    while (std::getline(input, line)) {
        ++line_number;
        const auto comment = line.find('#');
        if (comment != std::string::npos) line.erase(comment);
        line = trim(line);
        if (line.empty()) continue;

        const auto equals = line.find('=');
        if (equals == std::string::npos)
            throw std::runtime_error(line_location(source_name, line_number) +
                                     ": expected key=value");
        const std::string key = trim(line.substr(0, equals));
        const std::string value = trim(line.substr(equals + 1));
        const std::string where = line_location(source_name, line_number);
        if (key.empty())
            throw std::runtime_error(where + ": empty key");

        if (key == "name") {
            require(scalar_keys.insert(key).second,
                    where + ": duplicate key '" + key + "'");
            require(!value.empty(), where + ": 'name' must not be empty");
            building.name = value;
        } else if (key == "bounds") {
            require(scalar_keys.insert(key).second,
                    where + ": duplicate key '" + key + "'");
            const auto fields = split_fields(value);
            require_field_count(fields, 4, where, key);
            building.bounds = {parse_float(fields[0], where), parse_float(fields[1], where),
                               parse_float(fields[2], where), parse_float(fields[3], where)};
        } else if (key == "room" || key == "corridor") {
            const auto fields = split_fields(value);
            require_field_count(fields, 6, where, key);
            Room room;
            room.id = fields[0];
            room.name = fields[1];
            room.kind = key;
            room.area = {parse_float(fields[2], where), parse_float(fields[3], where),
                         parse_float(fields[4], where), parse_float(fields[5], where)};
            building.rooms.push_back(room);
        } else if (key == "wall") {
            const auto fields = split_fields(value);
            require_field_count(fields, 4, where, key);
            building.walls.push_back({parse_float(fields[0], where), parse_float(fields[1], where),
                                      parse_float(fields[2], where), parse_float(fields[3], where)});
        } else if (key == "door") {
            const auto fields = split_fields(value);
            if (fields.size() != 6 && fields.size() != 7)
                throw std::runtime_error(where + ": 'door' expects 6 or 7 fields, found " +
                                         std::to_string(fields.size()));
            Door door;
            door.id = fields[0];
            door.name = fields[1];
            door.x1 = parse_float(fields[2], where);
            door.y1 = parse_float(fields[3], where);
            door.x2 = parse_float(fields[4], where);
            door.y2 = parse_float(fields[5], where);
            if (fields.size() == 7) door.closed = parse_bool(fields[6], where);
            building.doors.push_back(door);
        } else if (key == "exit") {
            const auto fields = split_fields(value);
            require_field_count(fields, 8, where, key);
            Exit exit;
            exit.id = fields[0];
            exit.name = fields[1];
            exit.x1 = parse_float(fields[2], where);
            exit.y1 = parse_float(fields[3], where);
            exit.x2 = parse_float(fields[4], where);
            exit.y2 = parse_float(fields[5], where);
            exit.nx = parse_float(fields[6], where);
            exit.ny = parse_float(fields[7], where);
            building.exits.push_back(exit);
        } else if (key == "spawn") {
            const auto fields = split_fields(value);
            if (fields.size() != 2 && fields.size() != 6)
                throw std::runtime_error(where + ": 'spawn' expects 2 or 6 fields, found " +
                                         std::to_string(fields.size()));
            SpawnRegion spawn;
            spawn.room_id = fields[0];
            spawn.count = parse_int(fields[1], where);
            if (fields.size() == 6) {
                spawn.area = {parse_float(fields[2], where), parse_float(fields[3], where),
                              parse_float(fields[4], where), parse_float(fields[5], where)};
                spawn.area_specified = true;
            }
            building.spawns.push_back(spawn);
        } else if (key == "obstacle") {
            const auto fields = split_fields(value);
            require_field_count(fields, 3, where, key);
            building.obstacles.push_back({parse_float(fields[0], where),
                                          parse_float(fields[1], where),
                                          parse_float(fields[2], where)});
        } else {
            throw std::runtime_error(where + ": unknown key '" + key + "'");
        }
    }

    building.finalize();
    return building;
}

Building load_building(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open building file: " + path);
    return parse_building(input, path);
}

Building make_legacy_building(const Config& config) {
    Building building;
    building.name = "legacy";
    building.bounds = {0.0f, 0.0f, config.room_width, config.room_height};

    Room room;
    room.id = "legacy_room";
    room.name = "Legacy room";
    room.kind = "room";
    room.area = building.bounds;
    building.rooms.push_back(room);

    building.walls.push_back({0.0f, 0.0f, 0.0f, config.room_height});
    building.walls.push_back({0.0f, 0.0f, config.room_width, 0.0f});
    building.walls.push_back({0.0f, config.room_height, config.room_width, config.room_height});

    const float exit_low = config.exit_center_y - config.exit_width * 0.5f;
    const float exit_high = config.exit_center_y + config.exit_width * 0.5f;
    if (exit_low > kEps)
        building.walls.push_back({config.room_width, 0.0f, config.room_width, exit_low});
    if (exit_high < config.room_height - kEps)
        building.walls.push_back({config.room_width, exit_high, config.room_width,
                                  config.room_height});

    Exit exit;
    exit.id = "legacy_exit";
    exit.name = "Legacy exit";
    exit.x1 = config.room_width;
    exit.y1 = exit_low;
    exit.x2 = config.room_width;
    exit.y2 = exit_high;
    exit.nx = 1.0f;
    exit.ny = 0.0f;
    building.exits.push_back(exit);

    if (config.obstacle_radius > 0.0f)
        building.obstacles.push_back(
            {config.obstacle_x, config.obstacle_y, config.obstacle_radius});

    SpawnRegion spawn;
    spawn.room_id = room.id;
    spawn.count = config.pedestrians;
    spawn.area = {config.radius, config.radius, config.room_width * 0.72f,
                  config.room_height - config.radius};
    spawn.area_specified = true;
    building.spawns.push_back(spawn);

    building.finalize();
    return building;
}

void write_geometry(std::ostream& out, const Building& building) {
    out << "type,id,name,kind,index,x1,y1,x2,y2,nx,ny,radius,count,room_id\n";

    write_row(out, {"building", building.name, building.name, "", "",
                    number(building.bounds.x0), number(building.bounds.y0),
                    number(building.bounds.x1), number(building.bounds.y1),
                    "", "", "", "", ""});

    for (const Room& room : building.rooms) {
        write_row(out, {room.kind, room.id, room.name,
                        room.kind, std::to_string(room.index),
                        number(room.area.x0), number(room.area.y0),
                        number(room.area.x1), number(room.area.y1),
                        "", "", "", "", ""});
    }
    for (const Wall& wall : building.walls) {
        write_row(out, {"wall", "", "", "", std::to_string(wall.index),
                        number(wall.x1), number(wall.y1),
                        number(wall.x2), number(wall.y2),
                        "", "", "", "", ""});
    }
    for (const Door& door : building.doors) {
        write_row(out, {"door", door.id, door.name, "",
                        std::to_string(door.index), number(door.x1),
                        number(door.y1), number(door.x2),
                        number(door.y2), "", "", "", "", ""});
    }
    for (const Exit& exit : building.exits) {
        write_row(out, {"exit", exit.id, exit.name, "",
                        std::to_string(exit.index), number(exit.x1),
                        number(exit.y1), number(exit.x2),
                        number(exit.y2), number(exit.nx),
                        number(exit.ny), "", "", ""});
    }
    for (const Circle& circle : building.obstacles) {
        write_row(out, {"obstacle", "", "", "", std::to_string(circle.index),
                        number(circle.x), number(circle.y), "", "",
                        "", "", number(circle.radius), "", ""});
    }
    for (std::size_t i = 0; i < building.spawns.size(); ++i) {
        const SpawnRegion& spawn = building.spawns[i];
        write_row(out, {"spawn", spawn.room_id, "", "",
                        std::to_string(i), number(spawn.area.x0),
                        number(spawn.area.y0), number(spawn.area.x1),
                        number(spawn.area.y1), "", "", "",
                        std::to_string(spawn.count), spawn.room_id});
    }
}

void write_geometry_csv(const Building& building, const std::string& path) {
    std::ofstream output(path);
    if (!output) throw std::runtime_error("cannot create geometry file: " + path);
    write_geometry(output, building);
}

void write_connectivity(std::ostream& out, const Building& building,
                        const BuildingConnectivity& connectivity) {
    out << "type,index,id,room_a,room_b,open,component,reaches_exit,room\n";
    for (std::size_t i = 0; i < building.rooms.size(); ++i) {
        const Room& room = building.rooms[i];
        out << "room," << i << ',' << csv_field(room.id) << ",,,,"
            << connectivity.room_component[i] << ','
            << static_cast<int>(connectivity.room_reaches_exit[i]) << ",\n";
    }
    for (const DoorConnection& door : connectivity.doors) {
        out << "door," << door.door << ','
            << csv_field(building.doors[static_cast<std::size_t>(door.door)].id)
            << ',' << door.room_a << ',' << door.room_b << ','
            << (door.open ? 1 : 0) << ",,,\n";
    }
    for (const ExitConnection& exit : connectivity.exits) {
        out << "exit," << exit.exit << ','
            << csv_field(building.exits[static_cast<std::size_t>(exit.exit)].id)
            << ",,,,,," << exit.room << '\n';
    }
}

void write_connectivity_csv(const Building& building,
                            const BuildingConnectivity& connectivity,
                            const std::string& path) {
    std::ofstream output(path);
    if (!output) throw std::runtime_error("cannot create connectivity file: " + path);
    write_connectivity(output, building, connectivity);
}

} // namespace pcap
