#!/usr/bin/env python3
"""Phase 3 interactive evacuation dashboard server.

The server is dependency-free (Python standard library only). It serves the
static dashboard in ``dashboard/`` and launches the real native adaptive
executables for the Sequential, OpenMP and CUDA backends. Runs, generated
buildings and generated configs are written under ``results/phase3_runs/`` so
that the approved Phase 1 and Phase 2 artefacts are never modified.

Typical use::

    python scripts/phase3_dashboard.py --port 8043

Then open http://127.0.0.1:8043/ in a browser.
"""

from __future__ import annotations

import argparse
import atexit
import csv
import io
import json
import math
import os
import re
import secrets
import shutil
import subprocess
import sys
import threading
import time
import traceback
from collections import OrderedDict, deque
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

ROOT = Path(__file__).resolve().parents[1]
DASHBOARD_DIR = ROOT / "dashboard"
BUILDING_DIR = ROOT / "buildings"
CONFIG_DIR = ROOT / "configs"
RESULTS_DIR = ROOT / "results" / "phase3_runs"
BUILD_RELEASE = ROOT / "build-all" / "Release"

EXE_SUFFIX = ".exe" if os.name == "nt" else ""

MAX_AGENTS = 5000
MAX_STEPS_LIMIT = 50000
RUN_TIMEOUT_SECONDS = 240.0
MAX_RENDER_AGENTS = 4500
MAX_FRAME_POINTS = 240

STRATEGIES: "OrderedDict[str, dict]" = OrderedDict([
    ("baseline", {
        "label": "Nearest exit",
        "short": "Baseline",
        "description": "Static nearest-exit routing. Records hazard exposure and unsafe routes but does not react to either.",
        "color": "#ff9d4d",
    }),
    ("congestion", {
        "label": "Congestion-aware",
        "short": "Congestion",
        "description": "Re-evaluates every reachable exit using distance, exit queue, congestion and route density.",
        "color": "#37c5e0",
    }),
    ("congestion_hazard", {
        "label": "Congestion + hazard-aware",
        "short": "Hazard",
        "description": "Adds growing fire/smoke zones, avoidance forces, speed penalties and unsafe-exit filtering.",
        "color": "#a78bfa",
    }),
])

# Weights mirror the approved Phase 2 strategy configs.
STRATEGY_WEIGHTS = {
    "baseline": {
        "recalculation_interval": 50,
        "distance_weight": 1.0,
        "congestion_weight": 0.0,
        "queue_weight": 0.0,
        "density_weight": 0.0,
        "hazard_weight": 0.0,
        "reroute_margin": 0.15,
        "hysteresis_seconds": 1.0,
        "hazard_unsafe_threshold": 0.75,
        "hazard_avoidance_strength": 0.0,
        "hazard_speed_factor": 1.0,
    },
    "congestion": {
        "recalculation_interval": 25,
        "distance_weight": 1.0,
        "congestion_weight": 1.2,
        "queue_weight": 1.0,
        "density_weight": 0.8,
        "hazard_weight": 0.0,
        "reroute_margin": 0.10,
        "hysteresis_seconds": 1.0,
        "hazard_unsafe_threshold": 0.75,
        "hazard_avoidance_strength": 0.0,
        "hazard_speed_factor": 1.0,
    },
    "congestion_hazard": {
        "recalculation_interval": 25,
        "distance_weight": 1.0,
        "congestion_weight": 0.8,
        "queue_weight": 0.5,
        "density_weight": 0.4,
        "hazard_weight": 8.0,
        "reroute_margin": 0.08,
        "hysteresis_seconds": 1.0,
        "hazard_unsafe_threshold": 0.50,
        "hazard_avoidance_strength": 80.0,
        "hazard_speed_factor": 0.50,
    },
}

BASE_CONFIG = "phase2_physics.cfg"
EXIT_COLORS = ["#37c5e0", "#ff9d4d", "#a78bfa", "#52d68a", "#ffd166", "#ff6b8a"]

_RUNS: "OrderedDict[str, SimulationRun]" = OrderedDict()
_RUNS_LOCK = threading.Lock()
_SERVER: ThreadingHTTPServer | None = None


# ---------------------------------------------------------------------------
# Geometry parsing and dashboard payloads
# ---------------------------------------------------------------------------

def _number(value: str) -> float:
    value = value.strip()
    try:
        return float(value)
    except ValueError as error:
        raise ValueError(f"invalid number '{value}'") from error


def _midpoint(record: dict) -> list[float]:
    return [(record["x1"] + record["x2"]) * 0.5, (record["y1"] + record["y2"]) * 0.5]


def _segment_on_rect_boundary(x1: float, y1: float, x2: float, y2: float,
                              room: dict, eps: float = 1e-3) -> bool:
    if abs(y1 - y2) <= eps:
        on_edge = abs(y1 - room["y0"]) <= eps or abs(y1 - room["y1"]) <= eps
        lo, hi = min(x1, x2), max(x1, x2)
        return on_edge and lo >= room["x0"] - eps and hi <= room["x1"] + eps
    if abs(x1 - x2) <= eps:
        on_edge = abs(x1 - room["x0"]) <= eps or abs(x1 - room["x1"]) <= eps
        lo, hi = min(y1, y2), max(y1, y2)
        return on_edge and lo >= room["y0"] - eps and hi <= room["y1"] + eps
    return False


def parse_building_text(text: str, source: str = "<memory>") -> dict:
    building = {
        "name": "",
        "bounds": None,
        "rooms": [],
        "walls": [],
        "doors": [],
        "exits": [],
        "obstacles": [],
        "spawns": [],
        "source": source,
    }
    scalar_seen: set[str] = set()
    for line_number, raw in enumerate(text.splitlines(), 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if "=" not in line:
            raise ValueError(f"{source}:{line_number}: expected key=value")
        key, value = line.split("=", 1)
        key = key.strip()
        fields = [part.strip() for part in value.split(",")]
        where = f"{source}:{line_number}"
        try:
            if key == "name":
                if key in scalar_seen:
                    raise ValueError("duplicate name")
                scalar_seen.add(key)
                building["name"] = value.strip()
            elif key == "bounds":
                if key in scalar_seen:
                    raise ValueError("duplicate bounds")
                scalar_seen.add(key)
                if len(fields) != 4:
                    raise ValueError("bounds expects 4 fields")
                building["bounds"] = [_number(f) for f in fields]
            elif key in ("room", "corridor"):
                if len(fields) != 6:
                    raise ValueError(f"{key} expects 6 fields")
                building["rooms"].append({
                    "id": fields[0], "name": fields[1], "kind": key,
                    "x0": _number(fields[2]), "y0": _number(fields[3]),
                    "x1": _number(fields[4]), "y1": _number(fields[5]),
                })
            elif key == "wall":
                if len(fields) != 4:
                    raise ValueError("wall expects 4 fields")
                building["walls"].append({
                    "x1": _number(fields[0]), "y1": _number(fields[1]),
                    "x2": _number(fields[2]), "y2": _number(fields[3]),
                })
            elif key == "door":
                if len(fields) not in (6, 7):
                    raise ValueError("door expects 6 or 7 fields")
                building["doors"].append({
                    "id": fields[0], "name": fields[1],
                    "x1": _number(fields[2]), "y1": _number(fields[3]),
                    "x2": _number(fields[4]), "y2": _number(fields[5]),
                    "open": len(fields) == 6 or fields[6] not in ("0", "false"),
                })
            elif key == "exit":
                if len(fields) != 8:
                    raise ValueError("exit expects 8 fields")
                nx, ny = _number(fields[6]), _number(fields[7])
                length = math.hypot(nx, ny)
                if length <= 1e-9:
                    raise ValueError("exit normal must be non-zero")
                building["exits"].append({
                    "id": fields[0], "name": fields[1],
                    "x1": _number(fields[2]), "y1": _number(fields[3]),
                    "x2": _number(fields[4]), "y2": _number(fields[5]),
                    "nx": nx / length, "ny": ny / length,
                })
            elif key == "spawn":
                if len(fields) not in (2, 6):
                    raise ValueError("spawn expects 2 or 6 fields")
                spawn = {"room_id": fields[0], "count": int(float(fields[1]))}
                if len(fields) == 6:
                    spawn["area"] = [_number(f) for f in fields[2:]]
                building["spawns"].append(spawn)
            elif key == "obstacle":
                if len(fields) != 3:
                    raise ValueError("obstacle expects 3 fields")
                building["obstacles"].append({
                    "x": _number(fields[0]), "y": _number(fields[1]),
                    "radius": _number(fields[2]),
                })
            else:
                raise ValueError(f"unknown key '{key}'")
        except ValueError as error:
            raise ValueError(f"{where}: {error}") from error

    if not building["name"]:
        raise ValueError(f"{source}: missing name")
    if building["bounds"] is None or len(building["bounds"]) != 4:
        raise ValueError(f"{source}: missing bounds")
    if not building["rooms"]:
        raise ValueError(f"{source}: no rooms")
    if not building["exits"]:
        raise ValueError(f"{source}: no exits")

    room_ids: dict[str, int] = {}
    for index, room in enumerate(building["rooms"]):
        if room["id"] in room_ids:
            raise ValueError(f"{source}: duplicate room id '{room['id']}'")
        room_ids[room["id"]] = index
        room["index"] = index
    exit_ids: dict[str, int] = {}
    for index, exit_record in enumerate(building["exits"]):
        if exit_record["id"] in exit_ids:
            raise ValueError(f"{source}: duplicate exit id '{exit_record['id']}'")
        exit_ids[exit_record["id"]] = index
        exit_record["index"] = index
    for door in building["doors"]:
        door["mid"] = _midpoint(door)
    for exit_record in building["exits"]:
        exit_record["mid"] = _midpoint(exit_record)
    for spawn in building["spawns"]:
        if spawn["room_id"] not in room_ids:
            raise ValueError(
                f"{source}: spawn references unknown room '{spawn['room_id']}'")
    building["room_ids"] = room_ids
    building["exit_ids"] = exit_ids
    return building


def load_building_file(path: Path) -> dict:
    return parse_building_text(path.read_text(encoding="utf-8"), str(path))


def building_geometry_payload(building: dict) -> dict:
    bounds = building["bounds"]
    room_payload = []
    for room in building["rooms"]:
        room_payload.append({
            "id": room["id"], "name": room["name"], "kind": room["kind"],
            "x0": room["x0"], "y0": room["y0"],
            "x1": room["x1"], "y1": room["y1"],
        })
    exit_payload = []
    for index, exit_record in enumerate(building["exits"]):
        exit_payload.append({
            "id": exit_record["id"], "name": exit_record["name"],
            "x1": exit_record["x1"], "y1": exit_record["y1"],
            "x2": exit_record["x2"], "y2": exit_record["y2"],
            "nx": exit_record["nx"], "ny": exit_record["ny"],
            "color": EXIT_COLORS[index % len(EXIT_COLORS)],
        })
    door_payload = [{
        "id": door["id"], "name": door["name"],
        "x1": door["x1"], "y1": door["y1"],
        "x2": door["x2"], "y2": door["y2"],
        "open": door["open"],
    } for door in building["doors"]]
    obstacle_payload = [{
        "x": obstacle["x"], "y": obstacle["y"], "radius": obstacle["radius"],
    } for obstacle in building["obstacles"]]
    spawn_payload = [{
        "room_id": spawn["room_id"], "count": spawn["count"],
    } for spawn in building["spawns"]]
    routes, exit_rooms = build_room_routes(building)
    return {
        "name": building["name"],
        "bounds": bounds,
        "rooms": room_payload,
        "walls": building["walls"],
        "doors": door_payload,
        "exits": exit_payload,
        "obstacles": obstacle_payload,
        "spawns": spawn_payload,
        "routes": routes,
        "exit_rooms": exit_rooms,
    }


def build_room_routes(building: dict):
    """Approximate the native room->exit waypoint routes for visualisation.

    The native controller finds a shortest room path through open doors and
    steers through each door midpoint. We rebuild the same room graph here so
    the dashboard can draw the route network that agents actually share.
    """
    rooms = building["rooms"]
    neighbors: list[list[tuple[int, list[float]]]] = [[] for _ in rooms]
    for door in building["doors"]:
        if not door["open"]:
            continue
        candidates = [
            index for index, room in enumerate(rooms)
            if _segment_on_rect_boundary(door["x1"], door["y1"], door["x2"],
                                         door["y2"], room)
        ]
        if len(candidates) == 2:
            a, b = candidates
            neighbors[a].append((b, door["mid"]))
            neighbors[b].append((a, door["mid"]))

    exit_rooms: dict[str, str] = {}
    exit_room_index: list[int | None] = []
    for exit_record in building["exits"]:
        candidates = [
            index for index, room in enumerate(rooms)
            if _segment_on_rect_boundary(exit_record["x1"], exit_record["y1"],
                                         exit_record["x2"], exit_record["y2"], room)
        ]
        room_index = candidates[0] if len(candidates) == 1 else None
        exit_room_index.append(room_index)
        exit_rooms[exit_record["id"]] = (
            rooms[room_index]["id"] if room_index is not None else "")

    routes: dict[str, dict[str, list[list[float]]]] = {}
    for start in range(len(rooms)):
        parent: dict[int, int | None] = {start: None}
        parent_door: dict[int, list[float]] = {}
        pending = deque([start])
        while pending:
            room = pending.popleft()
            for neighbor, mid in neighbors[room]:
                if neighbor in parent:
                    continue
                parent[neighbor] = room
                parent_door[neighbor] = mid
                pending.append(neighbor)
        start_routes: dict[str, list[list[float]]] = {}
        for exit_index, exit_record in enumerate(building["exits"]):
            exit_room = exit_room_index[exit_index]
            if exit_room is None or exit_room not in parent:
                continue
            path_rooms = [exit_room]
            node = exit_room
            while parent[node] is not None:
                node = parent[node]
                path_rooms.append(node)
            path_rooms.reverse()
            points: list[list[float]] = []
            for node in path_rooms[1:]:
                points.append(parent_door[node])
            points.append(exit_record["mid"])
            # Prepend the room centre so the shared route network reads as a
            # corridor path even when no agent happens to be near the edge.
            room = rooms[start]
            centre = [(room["x0"] + room["x1"]) * 0.5,
                      (room["y0"] + room["y1"]) * 0.5]
            start_routes[exit_record["id"]] = [centre] + points
        if start_routes:
            routes[rooms[start]["id"]] = start_routes
    return routes, exit_rooms


def scale_spawns(building: dict, pedestrians: int) -> dict[str, int]:
    spawns = building["spawns"]
    if not spawns:
        largest = max(building["rooms"],
                      key=lambda room: (room["x1"] - room["x0"]) *
                                       (room["y1"] - room["y0"]))
        spawns = [{"room_id": largest["id"], "count": 0}]
    weights = [max(0, int(spawn["count"])) for spawn in spawns]
    if sum(weights) == 0:
        weights = []
        for spawn in spawns:
            room = building["rooms"][building["room_ids"][spawn["room_id"]]]
            weights.append(max(1.0, (room["x1"] - room["x0"]) *
                               (room["y1"] - room["y0"])))
    total_weight = sum(weights) or 1.0
    raw = [pedestrians * weight / total_weight for weight in weights]
    counts = [int(math.floor(value)) for value in raw]
    remainder = pedestrians - sum(counts)
    order = sorted(range(len(raw)), key=lambda i: raw[i] - counts[i], reverse=True)
    for index in order[:remainder]:
        counts[index] += 1
    return {spawn["room_id"]: count for spawn, count in zip(spawns, counts)}


def building_text(building: dict, spawn_counts: dict[str, int]) -> str:
    bounds = building["bounds"]
    lines = [
        "# Generated by scripts/phase3_dashboard.py. Do not edit by hand.",
        f"name = {building['name']}",
        "bounds = " + ",".join(_fmt(value) for value in bounds),
        "",
    ]
    for room in building["rooms"]:
        lines.append(
            f"{room['kind']} = {room['id']},{room['name']},"
            f"{_fmt(room['x0'])},{_fmt(room['y0'])},"
            f"{_fmt(room['x1'])},{_fmt(room['y1'])}")
    lines.append("")
    for wall in building["walls"]:
        lines.append(
            f"wall = {_fmt(wall['x1'])},{_fmt(wall['y1'])},"
            f"{_fmt(wall['x2'])},{_fmt(wall['y2'])}")
    lines.append("")
    for door in building["doors"]:
        fields = [door["id"], door["name"], _fmt(door["x1"]), _fmt(door["y1"]),
                  _fmt(door["x2"]), _fmt(door["y2"])]
        if not door["open"]:
            fields.append("0")
        lines.append("door = " + ",".join(fields))
    for exit_record in building["exits"]:
        lines.append(
            f"exit = {exit_record['id']},{exit_record['name']},"
            f"{_fmt(exit_record['x1'])},{_fmt(exit_record['y1'])},"
            f"{_fmt(exit_record['x2'])},{_fmt(exit_record['y2'])},"
            f"{_fmt(exit_record['nx'])},{_fmt(exit_record['ny'])}")
    for obstacle in building["obstacles"]:
        lines.append(
            f"obstacle = {_fmt(obstacle['x'])},{_fmt(obstacle['y'])},"
            f"{_fmt(obstacle['radius'])}")
    lines.append("")
    seen: set[str] = set()
    for spawn in building["spawns"]:
        room_id = spawn["room_id"]
        if room_id in seen:
            continue
        seen.add(room_id)
        fields = [room_id, str(spawn_counts.get(room_id, 0))]
        if "area" in spawn:
            fields.extend(_fmt(value) for value in spawn["area"])
        lines.append("spawn = " + ",".join(fields))
    for room_id, count in spawn_counts.items():
        if room_id not in seen:
            lines.append(f"spawn = {room_id},{count}")
    lines.append("")
    return "\n".join(lines)


def _fmt(value: float) -> str:
    if abs(value - round(value)) < 1e-9:
        return str(int(round(value)))
    return f"{value:.6g}"


def hazard_plan(building: dict) -> list[dict]:
    """Create a deterministic, geometry-aware fire + smoke scenario.

    A fire starts just inside the first exit; smoke starts near the building
    centroid (or a nearby room centre if the centroid would overlap the fire).
    Both zones grow and spread with simulation time. The same scenario is used
    for every strategy so exposure comparisons are fair; only the hazard-aware
    strategy reacts to it for routing.
    """
    x0, y0, x1, y1 = building["bounds"]
    width, height = x1 - x0, y1 - y0
    diagonal = math.hypot(width, height)
    min_dimension = max(1.0, min(width, height))
    max_dimension = max(width, height)

    fire_exit = building["exits"][0]
    mx, my = fire_exit["mid"]
    offset = max(1.5, min(6.0, 0.06 * diagonal))
    fx = _clamp(mx - fire_exit["nx"] * offset, x0 + 0.8, x1 - 0.8)
    fy = _clamp(my - fire_exit["ny"] * offset, y0 + 0.8, y1 - 0.8)
    fire_radius = _clamp(0.10 * min_dimension, 2.5, 5.5)

    smoke_radius = _clamp(0.14 * max_dimension, 3.0, 9.0)
    cx = (x0 + x1) * 0.5
    cy = (y0 + y1) * 0.5
    if math.hypot(cx - fx, cy - fy) < 2.0 * smoke_radius:
        candidates = sorted(
            (room for room in building["rooms"]),
            key=lambda room: (room["x1"] - room["x0"]) * (room["y1"] - room["y0"]),
            reverse=True,
        )
        for room in candidates:
            centre_x = (room["x0"] + room["x1"]) * 0.5
            centre_y = (room["y0"] + room["y1"]) * 0.5
            if math.hypot(centre_x - fx, centre_y - fy) >= 2.0 * smoke_radius:
                cx, cy = centre_x, centre_y
                break
        else:
            cx = _clamp(cx, x0 + smoke_radius, x1 - smoke_radius)
            cy = _clamp(cy, y0 + smoke_radius, y1 - smoke_radius)

    return [
        {
            "id": "fire_exit", "kind": "fire", "x": fx, "y": fy,
            "radius": fire_radius, "initial_intensity": 0.85,
            "peak_intensity": 1.0, "growth_rate": 0.004,
            "spread_rate": 0.018, "max_radius": fire_radius * 3.0,
            "label": f"Fire near {fire_exit['name']}",
        },
        {
            "id": "smoke_core", "kind": "smoke", "x": cx, "y": cy,
            "radius": smoke_radius, "initial_intensity": 0.04,
            "peak_intensity": 0.42, "growth_rate": 0.003,
            "spread_rate": 0.010, "max_radius": smoke_radius * 2.5,
            "label": "Smoke plume",
        },
    ]


def _clamp(value: float, low: float, high: float) -> float:
    if high < low:
        return (low + high) * 0.5
    return max(low, min(high, value))


def adaptive_config_text(strategy: str, hazards: list[dict]) -> str:
    weights = STRATEGY_WEIGHTS[strategy]
    lines = [
        "# Generated by scripts/phase3_dashboard.py. Do not edit by hand.",
        f"strategy={strategy}",
        f"recalculation_interval={weights['recalculation_interval']}",
        f"distance_weight={_fmt(weights['distance_weight'])}",
        f"congestion_weight={_fmt(weights['congestion_weight'])}",
        f"queue_weight={_fmt(weights['queue_weight'])}",
        f"density_weight={_fmt(weights['density_weight'])}",
        f"hazard_weight={_fmt(weights['hazard_weight'])}",
        f"reroute_margin={_fmt(weights['reroute_margin'])}",
        f"hysteresis_seconds={_fmt(weights['hysteresis_seconds'])}",
        "exit_queue_radius=4.0",
        "corridor_density_radius=4.0",
        "congestion_capacity=4.0",
        f"hazard_unsafe_threshold={_fmt(weights['hazard_unsafe_threshold'])}",
        f"hazard_avoidance_strength={_fmt(weights['hazard_avoidance_strength'])}",
        f"hazard_speed_factor={_fmt(weights['hazard_speed_factor'])}",
        "",
    ]
    for hazard in hazards:
        lines.append(
            "hazard=" + ",".join([
                hazard["id"], hazard["kind"],
                _fmt(hazard["x"]), _fmt(hazard["y"]),
                _fmt(hazard["radius"]),
                _fmt(hazard["initial_intensity"]),
                _fmt(hazard["peak_intensity"]),
                _fmt(hazard["growth_rate"]),
                _fmt(hazard["spread_rate"]),
                _fmt(hazard["max_radius"]),
            ]))
    lines.append("")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Config discovery
# ---------------------------------------------------------------------------

def available_backends() -> list[dict]:
    specs = []
    exe = BUILD_RELEASE / f"pcap_adaptive_sequential{EXE_SUFFIX}"
    if exe.exists():
        specs.append({"id": "sequential", "label": "Sequential CPU",
                      "path": str(exe), "threads": 1, "block_size": 0})
    exe = BUILD_RELEASE / f"pcap_adaptive_openmp{EXE_SUFFIX}"
    if exe.exists():
        specs.append({"id": "openmp", "label": "OpenMP CPU",
                      "path": str(exe), "threads": 4, "block_size": 0})
    exe = BUILD_RELEASE / f"pcap_adaptive_cuda{EXE_SUFFIX}"
    if exe.exists():
        specs.append({"id": "cuda", "label": "CUDA GPU",
                      "path": str(exe), "threads": 0, "block_size": 256})
    return specs


def physics_configs() -> list[dict]:
    configs = []
    for path in sorted(CONFIG_DIR.glob("*.cfg")):
        text = path.read_text(encoding="utf-8", errors="replace")
        if re.search(r"^\s*strategy\s*=", text, re.MULTILINE):
            continue
        settings = dict(re.findall(r"^\s*(\w+)\s*=\s*([^\s#]+)",
                                   text, re.MULTILINE))
        configs.append({
            "id": path.name,
            "label": path.stem.replace("_", " "),
            "steps": int(float(settings.get("steps", 0) or 0)),
            "snapshot_interval": int(float(
                settings.get("snapshot_interval", 10) or 10)),
        })
    defaults = [c for c in configs if c["id"] == BASE_CONFIG]
    configs.sort(key=lambda item: (item["id"] != BASE_CONFIG, item["id"]))
    if not defaults and configs:
        BASE_CONFIG_ID = configs[0]["id"]
    return configs


def building_catalog() -> list[dict]:
    entries = []
    for path in sorted(BUILDING_DIR.glob("*.building")):
        try:
            building = load_building_file(path)
        except Exception as error:  # Keep a broken file visible but not runnable.
            entries.append({
                "id": path.stem, "file": path.name, "name": path.stem,
                "error": str(error), "rooms": 0, "corridors": 0, "exits": 0,
                "doors": 0, "default_pedestrians": 0,
            })
            continue
        rooms = sum(1 for room in building["rooms"] if room["kind"] == "room")
        corridors = sum(1 for room in building["rooms"]
                        if room["kind"] == "corridor")
        entries.append({
            "id": path.stem,
            "file": path.name,
            "name": building["name"],
            "rooms": rooms,
            "corridors": corridors,
            "exits": len(building["exits"]),
            "doors": len(building["doors"]),
            "obstacles": len(building["obstacles"]),
            "default_pedestrians": sum(max(0, spawn["count"])
                                       for spawn in building["spawns"]),
            "bounds": building["bounds"],
            "gate": "/api/buildings/" + path.stem,
        })
    entries.sort(key=lambda item: (not item["id"].startswith("phase3"), item["id"]))
    return entries


def catalog_payload() -> dict:
    buildings = building_catalog()
    configs = physics_configs()
    return {
        "buildings": buildings,
        "configs": configs,
        "strategies": [
            {"id": key, **value} for key, value in STRATEGIES.items()
        ],
        "backends": available_backends(),
        "defaults": {
            "building": "phase3_civic_center"
                         if any(b["id"] == "phase3_civic_center" for b in buildings)
                         else (buildings[0]["id"] if buildings else ""),
            "pedestrians": 300,
            "backend": "sequential",
            "strategy": "congestion_hazard",
            "config": BASE_CONFIG if any(c["id"] == BASE_CONFIG for c in configs)
                      else (configs[0]["id"] if configs else ""),
            "seed": 12345,
            "max_steps": 6000,
            "threads": 4,
            "block_size": 256,
        },
        "limits": {
            "pedestrians": [1, MAX_AGENTS],
            "steps": [50, MAX_STEPS_LIMIT],
            "seed": [0, 4294967295],
        },
    }


# ---------------------------------------------------------------------------
# Analytics and frame helpers
# ---------------------------------------------------------------------------

def _sample_indices(count: int, limit: int) -> list[int]:
    if count <= limit:
        return list(range(count))
    step = (count - 1) / (limit - 1)
    indices = sorted({int(round(i * step)) for i in range(limit)})
    if indices[-1] != count - 1:
        indices[-1] = count - 1
    return indices


def _to_float(value: str, default: float = 0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _to_int(value: str, default: int = 0) -> int:
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return default


def compute_analytics(metrics_rows: list[dict], header: list[str],
                      run_metadata: dict, stdout_fields: dict,
                      total_agents: int, dt: float) -> dict:
    if not metrics_rows:
        return {}
    exit_columns = [name for name in header if name.startswith("utilization_")]
    queue_columns = [name for name in header if name.startswith("queue_")]
    congestion_columns = [name for name in header if name.startswith("congestion_")]
    final = metrics_rows[-1]
    exit_ids = [name[len("utilization_"):] for name in exit_columns]

    peak_queue_total = 0.0
    peak_congestion = 0.0
    peak_density = 0.0
    peak_exposure = 0.0
    peak_exposure_seconds = 0.0
    peak_trapped = 0
    peak_no_safe = 0
    peak_fallback = 0
    peak_unsafe = 0
    congestion_sum = 0.0
    exit_peak_queue = {name: 0.0 for name in exit_ids}
    exit_peak_congestion = {name: 0.0 for name in exit_ids}
    for row in metrics_rows:
        peak_queue_total = max(
            peak_queue_total,
            sum(_to_float(row.get(name, "0")) for name in queue_columns))
        peak_congestion = max(
            peak_congestion, _to_float(row.get("max_exit_congestion", "0")))
        congestion_sum += _to_float(row.get("max_exit_congestion", "0"))
        peak_density = max(
            peak_density, _to_float(row.get("mean_room_density", "0")))
        peak_exposure = max(
            peak_exposure, _to_float(row.get("average_hazard_exposure", "0")))
        peak_exposure_seconds = max(
            peak_exposure_seconds,
            _to_float(row.get("average_hazard_exposure_seconds", "0")))
        peak_trapped = max(peak_trapped, _to_int(row.get("trapped", "0")))
        peak_no_safe = max(peak_no_safe, _to_int(row.get("no_safe_route", "0")))
        peak_fallback = max(
            peak_fallback, _to_int(row.get("emergency_fallback", "0")))
        peak_unsafe = max(peak_unsafe, _to_int(row.get("unsafe_routes", "0")))
        for exit_id in exit_ids:
            exit_peak_queue[exit_id] = max(
                exit_peak_queue[exit_id],
                _to_float(row.get(f"queue_{exit_id}", "0")))
            exit_peak_congestion[exit_id] = max(
                exit_peak_congestion[exit_id],
                _to_float(row.get(f"congestion_{exit_id}", "0")))

    usage = {name: _to_int(final.get(f"utilization_{name}", "0"))
             for name in exit_ids}
    usage_total = sum(usage.values()) or 1
    exits = []
    for name in exit_ids:
        exits.append({
            "id": name,
            "count": usage[name],
            "share": usage[name] / usage_total,
            "peak_queue": exit_peak_queue[name],
            "peak_congestion": exit_peak_congestion[name],
            "final_queue": _to_float(final.get(f"queue_{name}", "0")),
            "final_congestion": _to_float(final.get(f"congestion_{name}", "0")),
        })
    exits.sort(key=lambda item: item["count"], reverse=True)
    bottleneck = max(exits, key=lambda item: (
        item["peak_congestion"], item["peak_queue"]), default=None)

    active = _to_int(final.get("active", "0"))
    steps = _to_int(final.get("step", "0"))
    total = total_agents or (active + _to_int(final.get("exited", "0")))
    total = max(total, 1)
    exited = total - active
    total_ms = _to_float(run_metadata.get("total_ms", 0))
    kernel_ms = _to_float(run_metadata.get("kernel_ms", 0))
    transfer_ms = _to_float(run_metadata.get("transfer_ms", 0))
    controller_ms = _to_float(stdout_fields.get("controller_ms", 0))
    if total_ms <= 0:
        total_ms = _to_float(stdout_fields.get("total_ms", 0))
    wall_seconds = total_ms / 1000.0
    sim_seconds = _to_float(final.get("time", 0))
    throughput_agents = total / wall_seconds if wall_seconds > 0 else 0.0
    throughput_steps = steps / wall_seconds if wall_seconds > 0 else 0.0

    return {
        "total_agents": total,
        "active": active,
        "exited": exited,
        "completion": exited / total,
        "completed": active == 0,
        "steps": steps,
        "sim_time_s": sim_seconds,
        "evacuation_time_s": sim_seconds if active == 0 else None,
        "average_evacuation_time_s": _to_float(
            final.get("average_evacuation_time", 0)),
        "average_travel_distance": _to_float(
            final.get("average_travel_distance", 0)),
        "average_hazard_exposure": _to_float(
            final.get("average_hazard_exposure", 0)),
        "average_hazard_exposure_seconds": _to_float(
            final.get("average_hazard_exposure_seconds", 0)),
        "peak_hazard_exposure": peak_exposure,
        "peak_hazard_exposure_seconds": peak_exposure_seconds,
        "peak_exit_congestion": peak_congestion,
        "mean_exit_congestion": congestion_sum / max(1, len(metrics_rows)),
        "peak_queue_total": peak_queue_total,
        "peak_room_density": peak_density,
        "trapped": _to_int(final.get("trapped", "0")),
        "peak_trapped": peak_trapped,
        "no_safe_route": _to_int(final.get("no_safe_route", "0")),
        "peak_no_safe_route": peak_no_safe,
        "emergency_fallback": _to_int(final.get("emergency_fallback", "0")),
        "peak_emergency_fallback": peak_fallback,
        "fallback_decisions": _to_int(final.get("fallback_decisions", "0")),
        "unsafe_routes": _to_int(final.get("unsafe_routes", "0")),
        "peak_unsafe_routes": peak_unsafe,
        "reroutes": _to_int(final.get("reroutes", "0")),
        "exits": exits,
        "bottleneck_exit": bottleneck["id"] if bottleneck else "",
        "throughput_agents_per_s": throughput_agents,
        "throughput_steps_per_s": throughput_steps,
        "sim_seconds_per_wall_second": (
            sim_seconds / wall_seconds if wall_seconds > 0 else 0.0),
        "backend": {
            "total_ms": total_ms,
            "kernel_ms": kernel_ms,
            "transfer_ms": transfer_ms,
            "controller_ms": controller_ms,
        },
        "dt": dt,
    }


def metrics_chart(metrics_rows: list[dict]) -> dict:
    fields = ["time", "active", "exited", "congestion", "density",
              "exposure", "trapped", "no_safe", "fallback"]
    indices = _sample_indices(len(metrics_rows), 400)
    series = []
    for index in indices:
        row = metrics_rows[index]
        series.append([
            round(_to_float(row.get("time", 0)), 4),
            _to_int(row.get("active", 0)),
            _to_int(row.get("exited", 0)),
            round(_to_float(row.get("max_exit_congestion", 0)), 4),
            round(_to_float(row.get("mean_room_density", 0)), 4),
            round(_to_float(row.get("average_hazard_exposure", 0)), 4),
            _to_int(row.get("trapped", 0)),
            _to_int(row.get("no_safe_route", 0)),
            _to_int(row.get("emergency_fallback", 0)),
        ])
    return {"fields": fields, "points": series}


def frame_counts(agents: list[list]) -> dict:
    counts = {"active": 0, "evacuated": 0, "trapped": 0, "unsafe": 0,
              "no_safe": 0, "fallback": 0}
    for agent in agents:
        if agent[2]:
            counts["active"] += 1
        else:
            counts["evacuated"] += 1
        flags = agent[6]
        if flags & 8:
            counts["trapped"] += 1
        if flags & 1:
            counts["unsafe"] += 1
        if flags & 2:
            counts["no_safe"] += 1
        if flags & 4:
            counts["fallback"] += 1
    return counts


def frame_for_client(frame: dict, limit: int = MAX_RENDER_AGENTS) -> dict:
    agents = frame["agents"]
    counts = frame_counts(agents)
    if len(agents) <= limit:
        return {"step": frame["step"], "time": frame["time"],
                "agents": agents, "total_agents": len(agents),
                "displayed_agents": len(agents), "counts": counts}
    active = [agent for agent in agents if agent[2]]
    inactive = [agent for agent in agents if not agent[2]]
    if len(active) >= limit:
        keep_active = active[::max(1, math.ceil(len(active) / limit))][:limit]
        shown = keep_active
    else:
        budget = limit - len(active)
        keep_inactive = inactive[::max(1, math.ceil(len(inactive) / max(1, budget)))][:budget]
        shown = active + keep_inactive
    return {"step": frame["step"], "time": frame["time"], "agents": shown,
            "total_agents": len(agents), "displayed_agents": len(shown),
            "counts": counts}


# ---------------------------------------------------------------------------
# Simulation run manager
# ---------------------------------------------------------------------------

class SimulationRun:
    def __init__(self, request: dict, run_dir: Path, command: list[str],
                 geometry: dict, hazards: list[dict], dt: float,
                 max_steps: int, total_agents: int):
        self.id = run_dir.name
        self.request = request
        self.run_dir = run_dir
        self.command = command
        self.geometry = geometry
        self.hazards = hazards
        self.dt = dt
        self.max_steps = max_steps
        self.total_agents = total_agents
        self.prefix = run_dir / "run"
        self.status = "queued"
        self.error = ""
        self.stdout = ""
        self.stderr = ""
        self.started_at = time.time()
        self.finished_at: float | None = None
        self.process: subprocess.Popen | None = None
        self.cancelled = False
        self.thread = threading.Thread(target=self._monitor, daemon=True)
        self.lock = threading.RLock()

        self.frames: list[dict] = []
        self.metrics_rows: list[dict] = []
        self.metrics_header: list[str] = []
        self.run_metadata: dict = {}
        self.stdout_fields: dict = {}
        self.analytics_cache: dict | None = None
        self.chart_cache: dict | None = None
        self._chart_row_count = -1
        self._analytics_dirty = True

        self._snapshot_header: list[str] | None = None
        self._snapshot_offset = 0
        self._snapshot_pending = ""
        self._current_step: int | None = None
        self._current_time = 0.0
        self._current_rows: list[dict] = []
        self._last_step = 0

        self._metrics_offset = 0
        self._metrics_pending = ""

    # -- lifecycle ---------------------------------------------------------
    def start(self) -> None:
        self.thread.start()

    def _monitor(self) -> None:
        try:
            creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            self.process = subprocess.Popen(
                self.command, cwd=str(ROOT), stdout=subprocess.PIPE,
                stderr=subprocess.PIPE, text=True, encoding="utf-8",
                errors="replace", creationflags=creationflags)
            self.status = "running"
            stdout_lines: list[str] = []
            stderr_lines: list[str] = []

            def reader(stream, sink):
                try:
                    for line in stream:
                        sink.append(line)
                except Exception:
                    pass

            out_thread = threading.Thread(
                target=reader, args=(self.process.stdout, stdout_lines), daemon=True)
            err_thread = threading.Thread(
                target=reader, args=(self.process.stderr, stderr_lines), daemon=True)
            out_thread.start()
            err_thread.start()

            while self.process.poll() is None:
                with self.lock:
                    self._poll_metrics()
                    self._poll_snapshots()
                if time.time() - self.started_at > RUN_TIMEOUT_SECONDS:
                    self.cancelled = True
                    try:
                        self.process.terminate()
                    except Exception:
                        pass
                    self.error = (f"Run exceeded {RUN_TIMEOUT_SECONDS:.0f} s "
                                  "and was stopped.")
                    break
                time.sleep(0.15)

            exit_code = self.process.wait()
            out_thread.join(timeout=2.0)
            err_thread.join(timeout=2.0)
            with self.lock:
                self.stdout = "".join(stdout_lines)
                self.stderr = "".join(stderr_lines)
                self.stdout_fields = parse_stdout_fields(self.stdout)
                self._poll_metrics()
                self._poll_snapshots(final=True)
                self._read_run_metadata()
                self._analytics_dirty = True
                if self.cancelled:
                    self.status = "cancelled"
                elif exit_code == 0 and not self.error:
                    self.status = "done"
                else:
                    self.status = "error"
                    if not self.error:
                        self.error = (self.stderr.strip().splitlines()[-1]
                                      if self.stderr.strip() else
                                      f"Simulation exited with code {exit_code}")
                self.finished_at = time.time()
        except Exception as error:
            self.error = f"{type(error).__name__}: {error}"
            self.stderr = traceback.format_exc()
            self.status = "error"
            self.finished_at = time.time()
        finally:
            if self.finished_at is None:
                self.finished_at = time.time()

    def cancel(self) -> None:
        with self.lock:
            if self.status in ("queued", "running"):
                self.cancelled = True
                self.status = "cancelling"
        if self.process is not None:
            try:
                self.process.terminate()
            except Exception:
                pass

    # -- incremental file parsing -----------------------------------------
    def _read_new_text(self, path: Path, offset_attr: str,
                       pending_attr: str) -> tuple[str, int]:
        if not path.exists():
            return "", getattr(self, offset_attr)
        offset = getattr(self, offset_attr)
        with path.open("r", encoding="utf-8", newline="") as handle:
            handle.seek(offset)
            text = handle.read()
            new_offset = handle.tell()
        setattr(self, offset_attr, new_offset)
        pending = getattr(self, pending_attr) + text
        lines = pending.split("\n")
        setattr(self, pending_attr, lines.pop())
        return "\n".join(lines), new_offset

    def _poll_metrics(self) -> None:
        text, _ = self._read_new_text(
            Path(str(self.prefix) + "_metrics.csv"),
            "_metrics_offset", "_metrics_pending")
        if not text:
            return
        for line in text.splitlines():
            if not line:
                continue
            values = next(csv.reader([line]), [])
            if not self.metrics_header:
                self.metrics_header = values
                continue
            if len(values) != len(self.metrics_header):
                continue
            row = dict(zip(self.metrics_header, values))
            self.metrics_rows.append(row)
            self.chart_cache = None
            step = _to_int(row.get("step", "0"))
            self._last_step = max(self._last_step, step)
            self._analytics_dirty = True

    def _poll_snapshots(self, final: bool = False) -> None:
        text, _ = self._read_new_text(
            Path(str(self.prefix) + "_snapshots.csv"),
            "_snapshot_offset", "_snapshot_pending")
        if not text and not final:
            return
        for line in text.splitlines():
            if not line:
                continue
            values = next(csv.reader([line]), [])
            if not self._snapshot_header:
                self._snapshot_header = values
                continue
            if len(values) != len(self._snapshot_header):
                continue
            row = dict(zip(self._snapshot_header, values))
            step = _to_int(row.get("step", "0"))
            if self._current_step is None:
                self._current_step = step
                self._current_time = _to_float(row.get("time", "0"))
            elif step != self._current_step:
                self._finalize_frame()
                self._current_step = step
                self._current_time = _to_float(row.get("time", "0"))
            self._current_rows.append(row)
        if final:
            self._finalize_frame()

    def _finalize_frame(self) -> None:
        if self._current_step is None or not self._current_rows:
            self._current_rows = []
            return
        room_map = self.geometry.get("_room_index", {})
        exit_map = self.geometry.get("_exit_index", {})
        agents = []
        for row in sorted(self._current_rows,
                          key=lambda item: _to_int(item.get("id", "0"))):
            flags = 0
            if _to_int(row.get("unsafe_route", "0")):
                flags |= 1
            if _to_int(row.get("no_safe_route", "0")):
                flags |= 2
            if _to_int(row.get("emergency_fallback", "0")):
                flags |= 4
            if _to_int(row.get("trapped", "0")):
                flags |= 8
            x = _to_float(row.get("x", "0"))
            y = _to_float(row.get("y", "0"))
            active = 1 if _to_int(row.get("active", "0")) else 0
            exit_used = exit_map.get(row.get("exit_used", ""), -1)
            target = exit_map.get(row.get("target_exit", ""), -1)
            room = room_map.get(row.get("room_id", ""), -1)
            agents.append([
                round(x, 4), round(y, 4), active, room, target, exit_used,
                flags, _to_int(row.get("route_index", "0")),
                round(_to_float(row.get("evacuation_time", "-1")), 3),
            ])
        self.frames.append({
            "step": self._current_step,
            "time": round(self._current_time, 4),
            "agents": agents,
        })
        self._current_rows = []

    def _read_run_metadata(self) -> None:
        path = Path(str(self.prefix) + "_run.csv")
        if not path.exists():
            return
        try:
            with path.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            if rows:
                self.run_metadata = rows[-1]
        except Exception:
            self.run_metadata = {}

    # -- views -------------------------------------------------------------
    def analytics(self) -> dict:
        with self.lock:
            if self._analytics_dirty or self.analytics_cache is None:
                self.analytics_cache = compute_analytics(
                    self.metrics_rows, self.metrics_header,
                    self.run_metadata, self.stdout_fields,
                    self.total_agents, self.dt)
                self._analytics_dirty = False
            return self.analytics_cache

    def chart(self) -> dict:
        with self.lock:
            # Rebuild whenever the metrics row count changes. The old code
            # cached the first (possibly empty) chart forever, which left the
            # exposure chart stuck on "Waiting for run data" after a run.
            if self.chart_cache is None or self._chart_row_count != len(self.metrics_rows):
                self.chart_cache = metrics_chart(self.metrics_rows)
                self._chart_row_count = len(self.metrics_rows)
            return self.chart_cache

    def status_payload(self) -> dict:
        with self.lock:
            analytics = self.analytics()
            elapsed = (self.finished_at or time.time()) - self.started_at
            progress = min(1.0, self._last_step / max(1, self.max_steps))
            status = self.status
            if status in ("done", "error", "cancelled") and progress < 1.0:
                # A completed-on-empty run can finish before max_steps; the
                # progress bar should still read as complete.
                progress = 1.0 if analytics.get("completed") else progress
            return {
                "id": self.id,
                "status": status,
                "progress": progress,
                "step": self._last_step,
                "max_steps": self.max_steps,
                "frames_ready": len(self.frames),
                "elapsed_s": elapsed,
                "error": self.error,
                "request": self.request,
                "analytics": analytics,
                "run_metadata": self.run_metadata,
                "hazards": self.hazards,
                "command": " ".join(self.command),
                "stdout": self.stdout[-4000:],
                "stderr": self.stderr[-4000:],
            }

    def data_payload(self) -> dict:
        with self.lock:
            return {
                "id": self.id,
                "request": self.request,
                "status": self.status,
                "error": self.error,
                "geometry": public_geometry(self.geometry),
                "hazards": self.hazards,
                "analytics": self.analytics(),
                "chart": self.chart(),
                "run_metadata": self.run_metadata,
                "stdout_fields": self.stdout_fields,
                "frames_ready": len(self.frames),
                "dt": self.dt,
            }

    def frames_payload(self, start: int) -> dict:
        with self.lock:
            start = max(0, min(start, len(self.frames)))
            frames = [frame_for_client(frame) for frame in self.frames[start:]]
            return {
                "frames": frames,
                "next": len(self.frames),
                "complete": self.status in ("done", "error", "cancelled"),
            }


def public_geometry(geometry: dict) -> dict:
    return {key: value for key, value in geometry.items()
            if not key.startswith("_")}


def parse_stdout_fields(text: str) -> dict:
    fields = {}
    for token in text.split():
        if "=" in token:
            key, value = token.split("=", 1)
            fields[key.strip()] = value.strip()
    return fields


# ---------------------------------------------------------------------------
# Run creation
# ---------------------------------------------------------------------------

def _validate_request(payload: dict, catalog: dict) -> dict:
    buildings = {entry["id"]: entry for entry in catalog["buildings"]}
    configs = {entry["id"]: entry for entry in catalog["configs"]}
    backends = {entry["id"]: entry for entry in catalog["backends"]}
    if not payload.get("building") in buildings:
        raise ValueError("unknown building")
    if buildings[payload["building"]].get("error"):
        raise ValueError("selected building file is invalid: " +
                         buildings[payload["building"]]["error"])
    if not payload.get("backend") in backends:
        raise ValueError("backend is not available in this build")
    if not payload.get("strategy") in STRATEGIES:
        raise ValueError("unknown strategy")
    if not payload.get("config") in configs:
        raise ValueError("unknown physics config")
    pedestrians = int(payload.get("pedestrians", 300))
    if not 1 <= pedestrians <= MAX_AGENTS:
        raise ValueError(f"pedestrians must be between 1 and {MAX_AGENTS}")
    seed = int(payload.get("seed", 12345))
    if not 0 <= seed <= 4294967295:
        raise ValueError("seed must be between 0 and 4294967295")
    max_steps = int(payload.get("max_steps", 12000))
    if not 50 <= max_steps <= MAX_STEPS_LIMIT:
        raise ValueError(f"max steps must be between 50 and {MAX_STEPS_LIMIT}")
    threads = int(payload.get("threads", 4))
    if not 1 <= threads <= 64:
        raise ValueError("threads must be between 1 and 64")
    block_size = int(payload.get("block_size", 256))
    if not 32 <= block_size <= 1024:
        raise ValueError("block size must be between 32 and 1024")
    snapshot = payload.get("snapshot_interval")
    if snapshot is not None:
        snapshot = int(snapshot)
        if not 1 <= snapshot <= 5000:
            raise ValueError("snapshot interval must be between 1 and 5000")
    return {
        "building": payload["building"],
        "pedestrians": pedestrians,
        "backend": payload["backend"],
        "strategy": payload["strategy"],
        "config": payload["config"],
        "seed": seed,
        "max_steps": max_steps,
        "threads": threads,
        "block_size": block_size,
        "snapshot_interval": snapshot,
    }


def _auto_snapshot(crowd: int, max_steps: int, base_snapshot: int) -> int:
    """Choose a playback-friendly snapshot interval.

    The benchmark configs use sparse snapshots (for example 500 steps) which is
    correct for CSV analysis but too coarse for live animation. For dashboard
    runs we instead target roughly 40-240 frames, independent of the base
    config, unless the user explicitly sets an interval.
    """
    max_frames = max(40, min(MAX_FRAME_POINTS, 300000 // max(1, crowd)))
    return max(1, math.ceil(max_steps / max_frames))


def _read_physics_config(path: Path) -> dict:
    text = path.read_text(encoding="utf-8")
    values = {}
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line or "=" not in line:
            continue
        key, value = line.split("=", 1)
        values[key.strip()] = value.strip()
    return values


def _physics_config_text(base: dict, steps: int, seed: int,
                         snapshot: int) -> str:
    defaults = {
        "steps": steps, "snapshot_interval": snapshot, "stop_when_empty": 1,
        "seed": seed, "dt": 0.02, "radius": 0.22, "preferred_speed": 1.3,
        "mass": 80, "relaxation_time": 0.5, "max_speed": 2.5,
        "interaction_strength": 200, "interaction_range": 0.35,
        "body_stiffness": 1200, "interaction_cutoff": 2,
        "wall_strength": 200, "wall_range": 0.25,
    }
    merged = dict(defaults)
    for key, value in base.items():
        if key in merged:
            merged[key] = value
    merged["steps"] = steps
    merged["seed"] = seed
    merged["snapshot_interval"] = snapshot
    merged["stop_when_empty"] = 1
    lines = ["# Generated by scripts/phase3_dashboard.py. Do not edit by hand."]
    for key, value in merged.items():
        lines.append(f"{key}={value}")
    lines.append("")
    return "\n".join(lines)


def create_run(payload: dict) -> SimulationRun:
    catalog = catalog_payload()
    request = _validate_request(payload, catalog)
    building_entry = next(entry for entry in catalog["buildings"]
                          if entry["id"] == request["building"])
    config_entry = next(entry for entry in catalog["configs"]
                        if entry["id"] == request["config"])
    building = load_building_file(BUILDING_DIR / building_entry["file"])

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_id = f"{timestamp}_{secrets.token_hex(3)}"
    run_dir = RESULTS_DIR / run_id
    run_dir.mkdir(parents=True, exist_ok=False)

    spawn_counts = scale_spawns(building, request["pedestrians"])
    generated_building = building_text(building, spawn_counts)
    building_path = run_dir / "building.building"
    building_path.write_text(generated_building, encoding="utf-8")

    base_settings = _read_physics_config(CONFIG_DIR / config_entry["id"])
    dt = float(base_settings.get("dt", 0.02))
    base_snapshot = int(float(base_settings.get(
        "snapshot_interval", config_entry["snapshot_interval"] or 10)))
    snapshot = request["snapshot_interval"] or _auto_snapshot(
        request["pedestrians"], request["max_steps"], base_snapshot)
    physics_path = run_dir / "physics.cfg"
    physics_path.write_text(
        _physics_config_text(base_settings, request["max_steps"],
                             request["seed"], snapshot), encoding="utf-8")

    hazards = hazard_plan(building)
    adaptive_path = run_dir / "adaptive.cfg"
    adaptive_path.write_text(
        adaptive_config_text(request["strategy"], hazards), encoding="utf-8")

    geometry = building_geometry_payload(building)
    # Private lookup maps for the snapshot parser.
    geometry["_room_index"] = {room["id"]: index
                               for index, room in enumerate(building["rooms"])}
    geometry["_exit_index"] = {exit_record["id"]: index
                               for index, exit_record in
                               enumerate(building["exits"])}

    backend = next(entry for entry in catalog["backends"]
                   if entry["id"] == request["backend"])
    executable = Path(backend["path"])
    prefix = run_dir / "run"
    command = [str(executable), str(building_path), str(physics_path),
               str(adaptive_path), str(prefix)]
    if request["backend"] == "openmp":
        command.append(str(request["threads"]))
    elif request["backend"] == "cuda":
        command.append(str(request["block_size"]))

    metadata = dict(request)
    metadata.update({
        "building_file": building_entry["file"],
        "building_name": building["name"],
        "config_file": config_entry["id"],
        "snapshot_interval": snapshot,
        "dt": dt,
        "generated_spawns": spawn_counts,
        "created": datetime.now().isoformat(timespec="seconds"),
        "hazard_plan": hazards,
    })
    (run_dir / "request.json").write_text(
        json.dumps(metadata, indent=2), encoding="utf-8")

    run = SimulationRun(request=metadata, run_dir=run_dir, command=command,
                        geometry=geometry, hazards=hazards, dt=dt,
                        max_steps=request["max_steps"],
                        total_agents=request["pedestrians"])
    with _RUNS_LOCK:
        _RUNS[run.id] = run
        while len(_RUNS) > 60:
            _RUNS.popitem(last=False)
    run.start()
    return run


def get_run(run_id: str) -> SimulationRun | None:
    with _RUNS_LOCK:
        return _RUNS.get(run_id)


def list_runs() -> list[dict]:
    with _RUNS_LOCK:
        runs = list(_RUNS.values())[::-1]
    result = []
    for run in runs[:40]:
        with run.lock:
            result.append({
                "id": run.id,
                "status": run.status,
                "created": run.request.get("created", ""),
                "building": run.request.get("building", ""),
                "pedestrians": run.request.get("pedestrians", 0),
                "backend": run.request.get("backend", ""),
                "strategy": run.request.get("strategy", ""),
                "steps": run._last_step,
                "frames_ready": len(run.frames),
            })
    return result


# ---------------------------------------------------------------------------
# HTTP server
# ---------------------------------------------------------------------------

class Handler(BaseHTTPRequestHandler):
    server_version = "Phase3Dashboard/1.0"

    def do_GET(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        path = unquote(parsed.path)
        try:
            if path in ("/", "/index.html"):
                return self._serve_file(DASHBOARD_DIR / "index.html",
                                        "text/html; charset=utf-8")
            if path == "/styles.css":
                return self._serve_file(DASHBOARD_DIR / "styles.css",
                                        "text/css; charset=utf-8")
            if path == "/app.js":
                return self._serve_file(DASHBOARD_DIR / "app.js",
                                        "application/javascript; charset=utf-8")
            if path == "/api/health":
                return self._json({"ok": True, "runs": len(_RUNS),
                                   "results": str(RESULTS_DIR)})
            if path == "/api/catalog":
                return self._json(catalog_payload())
            if path == "/api/runs":
                return self._json({"runs": list_runs()})
            match = re.fullmatch(r"/api/buildings/([A-Za-z0-9_.-]+)", path)
            if match:
                return self._building_payload(match.group(1))
            match = re.fullmatch(r"/api/runs/([0-9]{8}_[0-9]{6}_[a-f0-9]+)",
                                 path)
            if match:
                run = get_run(match.group(1))
                if run is None:
                    return self._json({"error": "run not found"}, 404)
                return self._json(run.status_payload())
            match = re.fullmatch(
                r"/api/runs/([0-9]{8}_[0-9]{6}_[a-f0-9]+)/data", path)
            if match:
                run = get_run(match.group(1))
                if run is None:
                    return self._json({"error": "run not found"}, 404)
                return self._json(run.data_payload())
            match = re.fullmatch(
                r"/api/runs/([0-9]{8}_[0-9]{6}_[a-f0-9]+)/frames", path)
            if match:
                run = get_run(match.group(1))
                if run is None:
                    return self._json({"error": "run not found"}, 404)
                query = parse_qs(parsed.query)
                start = int(query.get("from", ["0"])[0] or 0)
                return self._json(run.frames_payload(start))
            return self._json({"error": "not found"}, 404)
        except Exception as error:
            traceback.print_exc()
            return self._json({"error": f"{type(error).__name__}: {error}"}, 500)

    def do_POST(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        path = unquote(parsed.path)
        try:
            if path == "/api/runs":
                payload = self._read_json()
                run = create_run(payload)
                return self._json({"id": run.id, "status": run.status}, 202)
            match = re.fullmatch(
                r"/api/runs/([0-9]{8}_[0-9]{6}_[a-f0-9]+)/cancel", path)
            if match:
                run = get_run(match.group(1))
                if run is None:
                    return self._json({"error": "run not found"}, 404)
                run.cancel()
                return self._json({"id": run.id, "status": run.status})
            return self._json({"error": "not found"}, 404)
        except ValueError as error:
            return self._json({"error": str(error)}, 400)
        except Exception as error:
            traceback.print_exc()
            return self._json({"error": f"{type(error).__name__}: {error}"}, 500)

    # -- helpers -----------------------------------------------------------
    def _building_payload(self, building_id: str) -> None:
        path = BUILDING_DIR / f"{building_id}.building"
        if not path.exists():
            return self._json({"error": "building not found"}, 404)
        building = load_building_file(path)
        geometry = building_geometry_payload(building)
        return self._json({
            "id": building_id,
            "file": path.name,
            "geometry": geometry,
            "hazards": hazard_plan(building),
        })

    def _read_json(self) -> dict:
        length = int(self.headers.get("Content-Length", "0") or 0)
        if length <= 0 or length > 1_000_000:
            raise ValueError("invalid request body")
        raw = self.rfile.read(length)
        try:
            payload = json.loads(raw.decode("utf-8"))
        except Exception as error:
            raise ValueError("invalid JSON body") from error
        if not isinstance(payload, dict):
            raise ValueError("expected a JSON object")
        return payload

    def _serve_file(self, path: Path, content_type: str) -> None:
        if not path.exists():
            return self._json({"error": "not found"}, 404)
        data = path.read_bytes()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _json(self, payload: dict, status: int = 200) -> None:
        data = json.dumps(payload, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, fmt: str, *args) -> None:
        if os.environ.get("PCAP_DASHBOARD_VERBOSE"):
            super().log_message(fmt, *args)


def shutdown_runs() -> None:
    with _RUNS_LOCK:
        runs = list(_RUNS.values())
    for run in runs:
        if run.status in ("queued", "running", "cancelling"):
            run.cancel()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8043)
    parser.add_argument("--no-browser", action="store_true",
                        help="do not attempt to open a browser window")
    args = parser.parse_args()

    if not DASHBOARD_DIR.exists():
        print(f"dashboard directory missing: {DASHBOARD_DIR}", file=sys.stderr)
        return 2
    if not available_backends():
        print("no adaptive executables found in build-all/Release; "
              "build the project first", file=sys.stderr)
        return 2

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    atexit.register(shutdown_runs)
    global _SERVER
    _SERVER = ThreadingHTTPServer((args.host, args.port), Handler)
    _SERVER.daemon_threads = True
    url = f"http://{args.host}:{args.port}/"
    print(f"Phase 3 dashboard serving {DASHBOARD_DIR}")
    print(f"Open {url} (Ctrl+C to stop)")
    if not args.no_browser:
        try:
            import webbrowser
            threading.Timer(0.8, lambda: webbrowser.open(url)).start()
        except Exception:
            pass
    try:
        _SERVER.serve_forever()
    except KeyboardInterrupt:
        print("\nstopping dashboard")
    finally:
        shutdown_runs()
        _SERVER.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
