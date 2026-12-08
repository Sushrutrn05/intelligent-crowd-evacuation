#include "building.hpp"
#ifdef NDEBUG
#undef NDEBUG // Run building checks even in Release builds.
#endif
#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

// Corrected Stage 2 example: rooms and the corridor share exact boundaries,
// and both exits sit on the room edge they serve. There are no gaps between
// walkable regions or between a room and its exit.
const char* kValidBuilding =
    "name = three_room\n"
    "bounds = 0,0,30,10\n"
    "room = west,West room,0,0,10,10\n"
    "corridor = spine,Central corridor,10,0,20,10\n"
    "room = east,East room,20,0,30,10\n"
    "wall = 0,0,30,0\n"
    "wall = 0,10,14,10\n"
    "wall = 16,10,30,10\n"
    "wall = 0,0,0,10\n"
    "wall = 30,0,30,4\n"
    "wall = 30,6,30,10\n"
    "wall = 10,0,10,4\n"
    "wall = 10,6,10,10\n"
    "wall = 20,0,20,4\n"
    "wall = 20,6,20,10\n"
    "door = west_door,West door,10,4,10,6\n"
    "door = east_door,East door,20,4,20,6\n"
    "exit = main,Main exit,30,4,30,6,1,0\n"
    "exit = service,Service exit,14,10,16,10,0,1\n"
    "spawn = west,20,1,1,9,9\n"
    "spawn = spine,10,11,1,19,9\n"
    "spawn = east,10,21,1,29,9\n"
    "obstacle = 2,8,0.5\n";

pcap::Building parse_text(const std::string& text) {
    std::istringstream input(text);
    return pcap::parse_building(input, "test");
}

void expect_parse_failure(const std::string& text) {
    bool threw = false;
    try {
        (void)parse_text(text);
    } catch (const std::runtime_error&) {
        threw = true;
    }
    assert(threw);
}

void test_legacy_adapter() {
    pcap::Config config;
    auto building = pcap::make_legacy_building(config);

    assert(building.name == "legacy");
    assert(building.bounds.x0 == 0.0f && building.bounds.y0 == 0.0f);
    assert(building.bounds.x1 == config.room_width);
    assert(building.bounds.y1 == config.room_height);

    assert(building.rooms.size() == 1);
    assert(building.rooms[0].id == "legacy_room");
    assert(building.rooms[0].kind == "room");
    assert(building.rooms[0].index == 0);
    assert(building.rooms[0].area.x0 == 0.0f);
    assert(building.rooms[0].area.y0 == 0.0f);
    assert(building.rooms[0].area.x1 == config.room_width);
    assert(building.rooms[0].area.y1 == config.room_height);

    assert(building.walls.size() == 5);
    for (std::size_t i = 0; i < building.walls.size(); ++i)
        assert(building.walls[i].index == static_cast<int>(i));

    assert(building.exits.size() == 1);
    assert(building.exits[0].id == "legacy_exit");
    assert(building.exits[0].index == 0);
    assert(std::abs(building.exits[0].width() - config.exit_width) < 1e-5f);
    assert(building.exits[0].nx == 1.0f && building.exits[0].ny == 0.0f);
    assert(building.exits[0].x1 == config.room_width);
    assert(std::abs(building.exits[0].y1 -
                    (config.exit_center_y - config.exit_width * 0.5f)) < 1e-6f);

    assert(building.obstacles.empty());

    assert(building.spawns.size() == 1);
    assert(building.spawns[0].room_id == "legacy_room");
    assert(building.spawns[0].room_index == 0);
    assert(building.spawns[0].count == config.pedestrians);
    assert(building.spawns[0].area_specified);
    assert(building.spawns[0].area.x0 == config.radius);
    assert(building.spawns[0].area.y0 == config.radius);
    assert(building.spawns[0].area.x1 == config.room_width * 0.72f);
    assert(building.spawns[0].area.y1 == config.room_height - config.radius);

    config.obstacle_x = 5.0f;
    config.obstacle_y = 6.0f;
    config.obstacle_radius = 1.0f;
    auto with_obstacle = pcap::make_legacy_building(config);
    assert(with_obstacle.obstacles.size() == 1);
    assert(with_obstacle.obstacles[0].index == 0);
    assert(with_obstacle.obstacles[0].x == 5.0f);
    assert(with_obstacle.obstacles[0].y == 6.0f);
    assert(with_obstacle.obstacles[0].radius == 1.0f);
}

void test_parser_valid() {
    const auto building = parse_text(kValidBuilding);

    assert(building.name == "three_room");
    assert(building.bounds.x1 == 30.0f && building.bounds.y1 == 10.0f);

    assert(building.rooms.size() == 3);
    assert(building.rooms[0].id == "west" && building.rooms[0].kind == "room");
    assert(building.rooms[1].id == "spine" && building.rooms[1].kind == "corridor");
    assert(building.rooms[2].id == "east" && building.rooms[2].kind == "room");
    assert(building.rooms[0].area.x1 == building.rooms[1].area.x0);
    assert(building.rooms[1].area.x1 == building.rooms[2].area.x0);
    for (std::size_t i = 0; i < building.rooms.size(); ++i)
        assert(building.rooms[i].index == static_cast<int>(i));

    assert(building.walls.size() == 10);
    assert(building.doors.size() == 2);
    assert(building.doors[0].id == "west_door");
    assert(building.doors[0].index == 0);
    assert(!building.doors[0].closed);
    assert(std::abs(building.doors[0].width() - 2.0f) < 1e-6f);
    assert(building.doors[1].id == "east_door");
    assert(building.doors[1].index == 1);
    assert(!building.doors[1].closed);

    assert(building.exits.size() == 2);
    assert(building.exits[0].id == "main");
    assert(building.exits[0].index == 0);
    assert(std::abs(building.exits[0].nx - 1.0f) < 1e-6f);
    assert(std::abs(building.exits[0].ny) < 1e-6f);
    assert(building.exits[1].id == "service");
    assert(building.exits[1].index == 1);
    assert(std::abs(building.exits[1].nx) < 1e-6f);
    assert(std::abs(building.exits[1].ny - 1.0f) < 1e-6f);

    assert(building.obstacles.size() == 1);
    assert(building.obstacles[0].index == 0);
    assert(building.obstacles[0].radius == 0.5f);

    assert(building.spawns.size() == 3);
    assert(building.spawns[0].room_id == "west");
    assert(building.spawns[0].room_index == 0);
    assert(building.spawns[0].count == 20);
    assert(building.spawns[0].area.x0 == 1.0f);
    assert(building.spawns[0].area.y0 == 1.0f);
    assert(building.spawns[0].area.x1 == 9.0f);
    assert(building.spawns[0].area.y1 == 9.0f);
    assert(building.spawns[1].room_id == "spine");
    assert(building.spawns[1].room_index == 1);
    assert(building.spawns[1].count == 10);
    assert(building.spawns[2].room_id == "east");
    assert(building.spawns[2].room_index == 2);
    assert(building.spawns[2].count == 10);
    assert(building.spawns[2].area.x0 == 21.0f);
    assert(building.spawns[2].area.y0 == 1.0f);
    assert(building.spawns[2].area.x1 == 29.0f);
    assert(building.spawns[2].area.y1 == 9.0f);
}

void test_parser_rejects_invalid_input() {
    expect_parse_failure(std::string(kValidBuilding) + "bogus = 1\n");
    expect_parse_failure("name = a\nname = b\nbounds = 0,0,10,10\n"
                         "room = r,R,0,0,5,5\nexit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\n"
                         "room = r,R,0,0,5,5\nroom = r,R2,5,5,9,9\n"
                         "exit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "door = d,D,5,0,5,1\ndoor = d,D2,5,2,5,3\n"
                         "exit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "exit = e,E,10,0,10,1,1,0\nexit = e,E2,10,2,10,3,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,nan,10\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "exit = e,E,10,0,10,abc,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "wall = 2,2,2,2\nexit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "wall = -1,2,2,2\nexit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "exit = e,E,10,5,10,5,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "exit = e,E,10,0,10,1,0,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "obstacle = 9,9,2\nexit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "spawn = missing,10\nexit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "spawn = r,10,6,6,7,7\nexit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\n"
                         "exit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nthis is not a record\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nbounds = 0,0,10,10\n"
                         "room = r,R,0,0,5,5\nexit = e,E,10,0,10,1,1,0\n");
    expect_parse_failure("name = b\nbounds = 0,0,10,10\nroom = r,R,0,0,5,5\n"
                         "spawn = r,-1\nexit = e,E,10,0,10,1,1,0\n");
}

void test_geometry_export() {
    const auto building = parse_text(kValidBuilding);
    std::ostringstream csv;
    pcap::write_geometry(csv, building);

    std::istringstream lines(csv.str());
    std::string line;
    assert(std::getline(lines, line));
    assert(line == "type,id,name,kind,index,x1,y1,x2,y2,nx,ny,radius,count,room_id");

    std::size_t rows = 0;
    bool saw_building = false;
    while (std::getline(lines, line)) {
        if (rows == 0) {
            assert(line.rfind("building,three_room,three_room,", 0) == 0);
            saw_building = true;
        }
        ++rows;
    }
    assert(saw_building);
    // building + 3 rooms/corridors + 10 walls + 2 doors + 2 exits + 1 obstacle + 3 spawns
    assert(rows == 22);
    assert(csv.str().find("exit,main,Main exit") != std::string::npos);
    assert(csv.str().find("exit,service,Service exit") != std::string::npos);
    assert(csv.str().find("spawn,east") != std::string::npos);
}

void test_file_loading_and_export() {
    const auto directory = std::filesystem::temp_directory_path() / "pcap_building_tests";
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);

    const auto building_path = directory / "valid.building";
    {
        std::ofstream output(building_path);
        assert(output);
        output << kValidBuilding;
    }

    const auto loaded = pcap::load_building(building_path.string());
    assert(loaded.name == "three_room");
    assert(loaded.rooms.size() == 3);
    assert(loaded.exits.size() == 2);

    const auto geometry_path = directory / "geometry.csv";
    pcap::write_geometry_csv(loaded, geometry_path.string());
    std::ifstream geometry(geometry_path);
    assert(geometry);
    std::string header;
    assert(std::getline(geometry, header));
    assert(header == "type,id,name,kind,index,x1,y1,x2,y2,nx,ny,radius,count,room_id");
    geometry.close();

    bool threw = false;
    try {
        (void)pcap::load_building((directory / "missing.building").string());
    } catch (const std::runtime_error&) {
        threw = true;
    }
    assert(threw);

    std::filesystem::remove_all(directory);
}

} // namespace

int main() {
    test_legacy_adapter();
    test_parser_valid();
    test_parser_rejects_invalid_input();
    test_geometry_export();
    test_file_loading_and_export();
    std::cout << "building tests passed\n";
    return 0;
}
