# Phase 3 report: interactive evacuation application

Date: 8 December 2026

Status: **Phase 3 complete.** The interactive application drives the real
Sequential, OpenMP and CUDA adaptive backends; it does not re-implement or
simulate movement in JavaScript or Python.

## 1. What was built

Phase 3 turns the Phase 2 adaptive simulation into a polished, browser-based
application for demonstration:

- a complete 2D top-down floor plan rendered from `.building` files;
- live animation of real pedestrians, routes, fire/smoke, congestion heatmaps
  and danger zones;
- working controls for backend, building, crowd, seed, strategy, start/pause/
  resume/reset and playback speed;
- a live analytics dashboard fed only by the C++ CSV/stdout outputs;
- a comparison page that runs the three strategies on identical inputs and plots
  the real results;
- an end-to-end verification script and screenshots.

Nothing in the frontend invents movement or metrics. The browser starts a native
executable, the Python bridge streams the executable's snapshot CSV as it is
written, and every number shown is parsed from the executable's own output.

## 2. Architecture

```text
+----------------------------- Browser (dashboard/) ------------------------------+
|  index.html + styles.css + app.js (canvas UI, charts, controls)                 |
|      |  fetch JSON /api/*                                                       |
+------|--------------------------------------------------------------------------+
       v
+--------------------- Python bridge (scripts/phase3_dashboard.py) ---------------+
|  stdlib http.server, no third-party packages                                    |
|  - catalog: enumerate buildings/configs/backends/strategies                     |
|  - geometry: parse .building once, cache, serve to the canvas                   |
|  - run manager: write generated configs, launch a native executable            |
|  - streaming: tail *_snapshots.csv, convert rows to frames                      |
|  - analytics: parse *_metrics.csv / *_run.csv into KPIs                         |
+------|--------------------------------------------------------------------------+
       | subprocess (real executable, real files)
       v
+---------------- C++ simulation (unchanged Phase 1/2 engines) --------------------+
|  pcap_adaptive_sequential | pcap_adaptive_openmp | pcap_adaptive_cuda          |
|  shared adaptive physics + host controller + real CUDA kernel                   |
+---------------------------------------------------------------------------------+
```

Key decisions:

- **Reuse, do not duplicate.** The bridge only launches executables and parses
  files. All routing, hazard, contact and timing logic stays in C++.
- **Dependency-free bridge.** `phase3_dashboard.py` uses only the Python standard
  library, so no `pip install` is required to launch the application.
- **Geometry is parsed once** from the `.building` file and cached per building;
  it is not recomputed during a run.
- **Snapshot streaming.** The bridge tails the growing snapshot CSV and appends
  decoded frames, so the browser polls only new frames instead of re-reading a
  whole file.
- **Auto snapshot interval.** Benchmark configs use sparse snapshots (for
  example 250 or 500 steps). For interactive runs the bridge picks a
  playback-friendly interval targeting roughly 40-240 frames, scaled down for
  very large crowds. This only changes how often a frame is recorded, never the
  physics.
- **Metrics are parsed, not synthesized.** Completion, evacuation time, average
  evacuation time, exposure, congestion, exit utilization, reroutes, trapped and
  unsafe counts, and backend timings all come from the executable's CSV/stdout.

### HTTP API

| Method | Path | Purpose |
| --- | --- | --- |
| GET | `/api/health` | liveness and run count |
| GET | `/api/catalog` | buildings, configs, backends, strategies |
| GET | `/api/buildings/<id>` | parsed geometry + per-room exit routes |
| POST | `/api/runs` | create and start a run |
| GET | `/api/runs` | list runs |
| GET | `/api/runs/<id>` | status, progress, current step |
| GET | `/api/runs/<id>/data` | geometry, analytics, chart series |
| GET | `/api/runs/<id>/frames?from=N` | streamed animation frames after N |
| POST | `/api/runs/<id>/cancel` | stop a running executable |

## 3. Building model

`.building` files describe the floor plan in metres:

```text
name = phase3_civic_center
bounds = 0,0,64,36
room = nw,North-west hall,0,18,20,36
corridor = spine,Central spine,0,12,64,18
wall = 0,18,8,18
door = nw_spine,nw,spine,10,18
exit = west,west exit,0,13,0,17
```

Rooms and corridors are walkable rectangles with exact shared edges. Walls are
segments with gaps at doors and exits. Doors and exits carry the connectivity
the router uses to build room-to-exit routes. The UI draws room names, walls,
doors, exits, pedestrian agents, routes and hazard overlays from this data.

Two purpose-built demonstration buildings ship with Phase 3:

- `buildings/phase3_civic_center.building` - seven regions (three north halls, a
  central spine, three south halls) and three exits (west, east, south).
- `buildings/phase3_atrium.building` - seven regions and four exits.

All earlier buildings (for example `three_room`, `benchmark_hall_*`) are also
selectable in the catalog.

## 4. Application features

### Building visualisation

- full floor plan with named rooms and corridors;
- walls, door gaps and multiple exits drawn distinctly;
- pedestrian routes and exit assignments;
- expanding fire and smoke zones;
- congestion and danger heatmaps;
- pedestrians drawn by status: **active**, **evacuated**, **trapped**.

### Simulation controls

- backend: Sequential CPU, OpenMP CPU, CUDA GPU;
- building selection (all catalogued `.building` files);
- pedestrian count and random seed;
- strategy: nearest-exit baseline, congestion-aware, congestion + hazard-aware;
- OpenMP thread count and CUDA block size;
- start, pause, resume, reset, and playback speed;
- every control feeds the real executable invocation; there are no decorative
  controls.

### Analytics

- total, active and evacuated pedestrians;
- completion percentage and evacuation time;
- average evacuation time per person;
- exit-wise utilization and queue/congestion per exit;
- peak congestion and corridor bottlenecks;
- hazard exposure;
- trapped and unsafe-route counts;
- backend execution time, throughput, and (for CUDA) kernel/transfer/controller
  timings.

### Comparison mode

Runs the three strategies with the same building, crowd, seed and backend, then
shows:

- an outcome table (completion, evacuation time, average per person, exposure,
  peak congestion, trapped, throughput);
- four comparison bar charts;
- an overlaid active-population chart.

The comparison uses the actual runs it launches; no values are hard-coded.

## 5. Performance notes

- Geometry is parsed and cached once per building.
- Frames are streamed incrementally and the browser requests only frames after
  the last one it has.
- Chart canvases keep a cached logical height so redraws never grow the canvas
  (a bug found and fixed during Phase 3 verification).
- Simulation timing and rendering are separate: the executable's millisecond
  timers are reported untouched, while animation speed only affects playback.
- Large crowds are supported; the auto snapshot interval scales the frame count
  down as the crowd grows.

## 6. Verification

Verification is automated in `scripts/verify_phase3.py`. It starts a private
dashboard instance on a free port, runs real executables, and checks real files.
Outputs go to `results/phase3_verify/`.

```powershell
python scripts\verify_phase3.py
```

Latest result: **61/61 checks passed**. The script confirms:

- all expected native executables exist;
- the Sequential, OpenMP and CUDA adaptive backends run on a generated Phase 3
  building, write run/metrics/snapshot/geometry CSVs, expose the correction
  fields, and agree on aggregate outcomes;
- the legacy room and legacy building simulations still run;
- the dashboard serves the catalog and geometry, launches a run, streams frames,
  and returns real analytics;
- comparison mode launches all three strategies and returns self-consistent,
  real metrics.

The full C++ suite also passes: **10/10 CTest tests**, including the Phase 2
adaptive correction tests.

### Backend consistency

CUDA runs on the real GPU (`NVIDIA GeForce RTX 3050 Laptop GPU`) with the real
`adaptive_step_kernel`; there is no CPU fallback. OpenMP matches Sequential
exactly for the same inputs. CUDA aggregate outcomes (all agents evacuated, total
agents, exit counts) agree with the CPU backends, while individual trajectories
and reroutes can differ because floating-point ordering differs between the host
controller and the GPU. Phase 3 therefore claims **aggregate** consistency, never
exact per-pedestrian trajectory equivalence. Section 7 of
[Phase 2 novelties](phase2_novelties.md) records the measured divergence.

### Screenshots

| Screenshot | Shows |
| --- | --- |
| `docs/screenshots/simulation.png` | Hazard-aware Sequential run mid-evacuation: floor plan, routes, fire/smoke, status colours, KPIs and exit analytics |
| `docs/screenshots/cuda_atrium.png` | CUDA run on the atrium: real GPU timings in the backend pane, four-exit utilization, hazard overlay |
| `docs/screenshots/comparison.png` | Comparison page: outcome table, four bar charts and the overlaid active-population chart |

## 7. How to run

```powershell
# 1. Build the native backends
cmake -S . -B build-all
cmake --build build-all --config Release
ctest --test-dir build-all -C Release --output-on-failure

# 2. Launch the dashboard (opens the browser by default)
python scripts\phase3_dashboard.py --port 8043

# Headless / no auto-open:
python scripts\phase3_dashboard.py --port 8043 --no-browser
```

Then open `http://127.0.0.1:8043/`, choose a building, crowd, seed, backend and
strategy, and press **Start**. Use **Compare** for the strategy comparison.

The bridge finds executables under `build-all\Release`. If a backend is missing,
rebuild that target; the dashboard reports the real error instead of hiding it.

## 8. Changed and added files (Phase 3)

| Path | Change |
| --- | --- |
| `scripts/phase3_dashboard.py` | **New.** Dependency-free HTTP bridge: catalog, geometry cache, run manager, snapshot streaming, analytics, comparison. |
| `dashboard/index.html` | **New.** Application layout and controls. |
| `dashboard/styles.css` | **New.** Dark, polished visual design. |
| `dashboard/app.js` | **New.** Canvas rendering, animation, polling, charts, comparison view. |
| `scripts/verify_phase3.py` | **New.** End-to-end verification of backends, legacy, and dashboard. |
| `scripts/phase2_plot.py` | **New.** Renders `results/phase2_benchmark_seeds/charts/strategy_comparison.svg` from the real summary CSV. |
| `buildings/phase3_civic_center.building` | **New.** Seven-region, three-exit demo building. |
| `buildings/phase3_atrium.building` | **New.** Seven-region, four-exit demo building. |
| `results/phase3_runs/` | **New.** Real dashboard-generated runs (per-run configs, run/metrics/snapshot CSVs). |
| `results/phase3_verify/` | **New.** Verification outputs and summary JSON. |
| `docs/screenshots/` | **New.** Application screenshots. |
| `docs/phase3_application.md` | **New.** This report. |
| `README.md`, `docs/README.md`, `results/README.md` | Phase 3 setup/run/architecture/screenshot documentation. |

Phase 1 and Phase 2 sources, buildings, configs and results are unchanged and
remain in place.

## 9. Limitations

1. **The dashboard is a thin bridge, not a new physics engine.** Its correctness
   depends on the native executables, which are verified separately.
2. **Playback is decoupled from execution.** The executable runs to completion as
   fast as it can; the animation replays streamed frames. A very large crowd can
   finish before playback catches up, which is expected.
3. **CUDA is aggregate-consistent, not trajectory-identical.** See above.
4. **Hazard exposure remains an uncalibrated simulation indicator**, not a
   validated injury probability.
5. **MPI/hybrid targets are still out of scope** in this environment (MS-MPI is
   not installed), exactly as in Phase 2.
