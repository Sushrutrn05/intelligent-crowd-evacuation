#pragma once

#include "config.hpp"

#include <cmath>
#include <iosfwd>
#include <string>
#include <vector>

namespace pcap {

// Axis-aligned rectangle. Coordinates are metres.
struct Rect {
    float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;
    float width() const { return x1 - x0; }
    float height() const { return y1 - y0; }
};

// A walkable space. `kind` is "room" or "corridor" for parsed buildings.
// Rooms and corridors are both walkable; doors and exits connect them.
struct Room {
    std::string id;
    std::string name;
    std::string kind = "room";
    Rect area;
    int index = -1;
};

// Solid wall segment. Door and exit openings are represented by gaps between
// wall segments (or by explicit Door/Exit records for later navigation).
struct Wall {
    float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
    int index = -1;
    float length() const { return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1)); }
};

// Opening in a wall. The segment is the opening span. A closed door is still an
// opening geometrically, but it acts as a solid barrier and does not connect
// rooms in the connectivity graph.
struct Door {
    std::string id;
    std::string name;
    float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
    bool closed = false;
    int index = -1;
    float width() const { return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1)); }
};

// Emergency exit opening. (nx,ny) is the outward unit normal, normalized by
// Building::finalize().
struct Exit {
    std::string id;
    std::string name;
    float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
    float nx = 1.0f, ny = 0.0f;
    int index = -1;
    float width() const { return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1)); }
};

// Solid circular obstacle (for example the legacy pillar).
struct Circle {
    float x = 0.0f, y = 0.0f, radius = 0.0f;
    int index = -1;
};

// Configurable starting region. If `area_specified` is false, finalize()
// replaces `area` with the referenced room's full rectangle.
struct SpawnRegion {
    std::string room_id;
    int room_index = -1;
    int count = 0;
    Rect area;
    bool area_specified = false;
};

// Building definition used by the host-side parser, adapter, and geometry CSV
// exporter. The later CUDA/navigation stages pass flat POD views to the device;
// this host class intentionally owns std::vector/std::string.
struct Building {
    std::string name;
    Rect bounds;
    std::vector<Room> rooms;       // rooms and corridors
    std::vector<Wall> walls;       // solid segments
    std::vector<Door> doors;       // passable openings
    std::vector<Exit> exits;       // emergency exits
    std::vector<Circle> obstacles; // solid circular obstacles
    std::vector<SpawnRegion> spawns;

    // Validates geometry, resolves default spawn areas, normalizes exit
    // normals, and assigns stable zero-based indices. Throws std::runtime_error.
    void finalize();
};

// Resolved precedence-free connectivity. Room A and room B are ordered by room
// index, not by file order, so results are deterministic.
struct DoorConnection {
    int door = -1;
    int room_a = -1;
    int room_b = -1;
    bool open = true;
};

struct ExitConnection {
    int exit = -1;
    int room = -1;
};

struct BuildingConnectivity {
    std::vector<DoorConnection> doors;
    std::vector<ExitConnection> exits;
    std::vector<std::vector<int>> room_neighbors; // adjacent rooms through open doors
    std::vector<std::vector<int>> room_doors;     // all incident doors, open or closed
    std::vector<std::vector<int>> room_exits;
    std::vector<int> room_component;             // connected-component id per room
    std::vector<char> room_reaches_exit;         // nonzero when the component has an exit
    int component_count = 0;
};

// Resolves each door to the two rooms it separates and each exit to the room it
// serves. Rejects doors that are not on a shared room boundary, exits that do
// not lead outside a room, and overlapping rooms. Closed doors are recorded but
// omitted from the traversable room graph.
BuildingConnectivity analyze_connectivity(const Building& building);

// Building file grammar (one record per line, '#' starts a comment):
//   name     = <text>
//   bounds   = x0,y0,x1,y1
//   room     = id,name,x0,y0,x1,y1
//   corridor = id,name,x0,y0,x1,y1
//   wall     = x1,y1,x2,y2
//   door     = id,name,x1,y1,x2,y2[,closed]   (closed: 0/1, default 0)
//   exit     = id,name,x1,y1,x2,y2,nx,ny
//   spawn    = room_id,count[,x0,y0,x1,y1]
//   obstacle = x,y,radius
Building parse_building(std::istream& input, const std::string& source_name = "<stream>");
Building load_building(const std::string& path);

// Converts the existing single-room Config into equivalent building geometry.
// Used by tests in Stage 1; later stages can use it as the legacy path adapter.
Building make_legacy_building(const Config& config);

// Normalized geometry table:
// type,id,name,kind,index,x1,y1,x2,y2,nx,ny,radius,count,room_id
void write_geometry(std::ostream& out, const Building& building);
void write_geometry_csv(const Building& building, const std::string& path);

// Connectivity table:
// type,index,id,room_a,room_b,open,component,reaches_exit,room
void write_connectivity(std::ostream& out, const Building& building,
                        const BuildingConnectivity& connectivity);
void write_connectivity_csv(const Building& building,
                            const BuildingConnectivity& connectivity,
                            const std::string& path);

} // namespace pcap
