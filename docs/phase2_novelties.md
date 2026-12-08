# Phase 2 report: congestion-aware exits and hazard-aware evacuation

Date: 4 December 2026

Status: **Phase 2 complete, corrections applied.** Hazard fallback semantics were
tightened and a multi-seed reliability matrix was added after review. Phase 3 is
delivered separately in [phase3_application.md](phase3_application.md).

## 1. Objective and outcome

Phase 2 adds two behavioural novelties on top of the approved Phase 1 building
simulation without changing the Phase 1 geometry, legacy scenarios or approved
outputs:

1. **Congestion-aware exit selection** — periodically re-evaluates every
   reachable exit using distance, exit congestion, queue length and route
   density, and reroutes an agent only when another exit is significantly better
   and the hysteresis window has elapsed.
2. **Hazard-aware evacuation** — configurable fire/smoke zones grow and spread
   over time, add avoidance forces and speed penalties, make exits unsafe, and
   are included in the exit cost so agents prefer safer corridors and exits. If
   every route is hazardous, the least-bad reachable route is still chosen and
   flagged as unsafe rather than dropping the agent.

Both novelties run in the Sequential, OpenMP and real CUDA adaptive backends.
CUDA executes the shared physics in `adaptive_step_kernel`; there is no CPU
physics fallback and no faked GPU execution. A controller regression that could
freeze agents at a doorway after a reroute was found during benchmarking and
fixed in all three backends.

Deliverables:

- shared POD routing/hazard state and device-safe adaptive physics;
- three strategy configurations (baseline nearest exit, congestion-aware,
  congestion + hazard-aware) over the same five-room benchmark geometry;
- adaptive CSV output with exit utilization, queue, congestion, reroutes,
  hazardous-route counts and per-agent exposure;
- Sequential/OpenMP/CUDA adaptive executables and automated tests;
- a 27-run benchmark matrix (3 crowds x 3 strategies x 3 backends) in which
  every run fully evacuates;
- comparison and backend-consistency CSVs under `results/phase2_benchmark/`.

## 2. Design

### 2.1 Strategy modes

`AdaptiveStrategy` selects behaviour:

| Strategy | Exit choice | Hazard routing | Exposure recorded |
| --- | --- | --- | --- |
| `baseline` | Static nearest exit from spawn route | No | Yes, when zones exist |
| `congestion` | Dynamic cost: distance, congestion, queue, density | No | Yes, when zones exist |
| `congestion_hazard` | Dynamic cost plus hazard cost | Yes | Yes |

`track_hazards` is separate from `use_hazards`. This lets the baseline and
congestion strategies walk through the same hazard scenario and record exposure
for a fair comparison, while only `congestion_hazard` applies avoidance forces
and hazard routing costs.

### 2.2 Congestion-aware exit selection

For each active agent, the controller evaluates every exit reachable from the
agent's current room. The cost of exit `e` is

```text
cost(e) = distance_weight  * distance_norm(e)
        + congestion_weight * assigned_norm(e)
        + queue_weight      * queue_norm(e)
        + density_weight    * density_norm(e)
        + hazard_weight     * hazard_norm(e)
```

where:

- `distance_norm` is the straight-line distance to the exit plus the
  precomputed room/door route length, normalised by the largest reachable exit
  distance for that agent;
- `assigned_norm` is the number of active agents already targeting the exit
  divided by `congestion_capacity * 4`;
- `queue_norm` is the number of agents targeting the exit within
  `exit_queue_radius` metres of it, divided by `congestion_capacity`;
- `density_norm` is the mean occupancy per square metre of the rooms touched by
  the route, clamped to `[0, 2]`;
- `hazard_norm` is the worst hazard intensity at the agent and along the route
  waypoints (used only by the hazard-aware strategy).

The controller runs every `recalculation_interval` steps. An agent is rerouted
only if:

- at least `hysteresis_seconds` have passed since its previous reroute; and
- `best_cost + reroute_margin < current_cost`, or the current route is no
  longer reachable.

On a reroute the target exit, route offset, route count and route index are
updated together, and `reroute_count` is incremented. Hysteresis and the margin
prevent oscillation between two similar exits.

If the current and best exit are the same, the agent keeps its route and no
reroute is counted. The baseline strategy never calls the dynamic controller.

### 2.3 Hazard model

Hazard zones are configured as:

```text
hazard = id, kind, x, y, radius, initial_intensity, peak_intensity,
         growth_rate, spread_rate, max_radius
```

At simulated time `t`:

```text
radius(t)    = min(max_radius, radius + spread_rate * t)
intensity(t) = clamp(initial_intensity + growth_rate * t, 0, peak_intensity)
```

The intensity at a point is the sum over zones of
`intensity(t) * max(0, 1 - distance / radius(t))`, clamped to `[0, 1]`.

In the hazard-aware strategy the local hazard:

- adds a repulsive force away from each zone, scaled by
  `hazard_avoidance_strength`;
- reduces preferred speed by `hazard_speed_factor`;
- raises the route cost and strongly penalises exits whose immediate area is
  unsafe;
- marks the agent's route `unsafe_route` when the worst route intensity reaches
  `hazard_unsafe_threshold`.

When every reachable route is hazardous, the controller never reclassifies an
unsafe route as safe. Instead it:

- selects the least-bad *reachable* route so the agent keeps moving (no frozen
  agent, no reroute loop);
- marks that route `unsafe_route`, so it is counted as a pedestrian with no safe
  available route;
- distinguishes **trapped** pedestrians (no reachable route at all) from
  **emergency-fallback** decisions (a route was taken but only because every
  option was hazardous);
- records `no_safe_route`, `trapped` and `emergency_fallback` as separate metrics,
  alongside `fallback_decisions`.

This separation is exercised by dedicated tests where all exits, and separately
all connecting corridors, are made hazardous, confirming the simulation neither
crashes nor loops while rerouting.

Exposure is integrated as the trapezoidal intensity over each step. Exposure
seconds count any step with non-zero local hazard. Both are averaged over all
agents, not only the agents still active, so complete and capped runs are
comparable.

### 2.4 Shared controller and backends

`AdaptiveSimulation` wraps the approved Phase 1 `BuildingSimulation`. It owns:

- the adaptive configuration and hazard POD array;
- room-to-exit routes (`RoomExitRoutePOD` and `AdaptiveWaypointPOD`);
- the per-agent adaptive state (`target_exit`, route offset/count/index,
  `unsafe_route`, exposure, distance travelled, reroute count);
- `apply_controller()`, `compute_exit_costs()`, metrics and hazard queries.

The controller is host-side in all three backends:

- **Sequential** (`src/common/adaptive_simulation.cpp`): applies the controller
  to `next`, then runs the shared `adaptive_physics::update_one` per agent.
- **OpenMP** (`src/openmp/adaptive_simulation.cpp`): applies the same controller,
  then `#pragma omp parallel for` over the same `update_one`. Each iteration
  reads the immutable current state and writes only slot `i` of `next`.
- **CUDA** (`src/cuda/adaptive_backend.cu`, `src/cuda/adaptive_main.cu`): the
  host applies the controller, uploads the routing decisions, and launches
  `adaptive_step_kernel<<<blocks, block_size>>>`, one thread per pedestrian.
  The kernel calls the same `adaptive_physics::update_one`. State is downloaded
  each step so evacuation, CSV output and metrics are identical in structure to
  the CPU backends.

The shared physics is marked `PCAP_HD` and is compiled for both host and device.
No backend has a separate movement model.

### 2.5 Route-index regression fix

During the 500/1000-agent benchmark, a few agents froze permanently in
doorways. The trace showed `route_index == route_count`: the controller had
rerouted the agent and reset `route_index` to `0` in the decision state, but the
physics call still received the old `route_index` while receiving the new route
offset/count. When the old index was larger than the new route, `update_one`
returned early without moving the agent, and every later step repeated the same
state.

The fix is applied in all three backends:

- Sequential and OpenMP pass the controller-updated `next.building.route_index`
  to `update_one`;
- CUDA uploads `building.route_index` together with the other controller
  decisions in `upload_controller()`.

A regression test (`test_reroute_resets_route_index_for_physics`) starts agents
partway along an old route, forces a congestion reroute, and asserts that physics
uses index `0` and that `route_index < route_count`.

## 3. Changed and added files

| Path | Change |
| --- | --- |
| `include/adaptive_config.hpp`, `src/common/adaptive_config.cpp` | **New.** Strict adaptive strategy, routing-weight, hysteresis and hazard-zone parsing/validation. |
| `include/adaptive_simulation.hpp`, `src/common/adaptive_simulation.cpp` | **New.** Adaptive state, controller, exit costs, room/exit routes, hazard queries, metrics and Sequential step. |
| `include/adaptive_physics.hpp` | **New.** Device-safe adaptive POD view and shared `update_one` with hazard forces, exposure and unsafe-route tracking. |
| `include/adaptive_output.hpp`, `src/common/adaptive_output.cpp` | **New.** Phase 2 run, metrics and snapshot CSV schema. |
| `include/openmp_adaptive.hpp`, `src/openmp/adaptive_simulation.cpp` | **New.** Race-free OpenMP adaptive step. |
| `src/openmp/adaptive_main.cpp` | **New.** OpenMP adaptive executable and timing output. |
| `include/adaptive_cuda.hpp`, `src/cuda/adaptive_backend.cu` | **New.** CUDA adaptive scene, real `adaptive_step_kernel`, double buffering, controller upload/download. |
| `src/cuda/adaptive_main.cu` | **New.** CUDA adaptive executable and timing instrumentation. |
| `src/sequential/adaptive_main.cpp` | **New.** Sequential adaptive executable. |
| `tests/adaptive_tests.cpp` | **New.** Congestion switching, hysteresis, hazard avoidance, all-routes-hazardous fallback, baseline non-rerouting and route-index regression tests. |
| `tests/adaptive_openmp_tests.cpp` | **New.** OpenMP equivalence, reroute, hazard and completion tests. |
| `tests/adaptive_cuda_tests.cpp` | **New.** CUDA upload/download, Sequential comparison, reroute, hazard and completion tests. |
| `configs/phase2_physics.cfg` | **New.** Shared Phase 2 physics/run settings. |
| `configs/phase2_baseline.cfg` | **New.** Nearest-exit baseline with exposure tracking. |
| `configs/phase2_congestion.cfg` | **New.** Congestion-aware strategy. |
| `configs/phase2_hazard.cfg` | **New.** Congestion + hazard-aware strategy. |
| `scripts/phase2_benchmark.py` | **New.** Generates the Phase 2 geometry/configs and runs the full matrix, comparison and consistency CSVs. |
| `results/phase2_benchmark/` | **New.** Raw runs, strategy comparison, backend consistency, per-run CSVs and snapshots. |
| `CMakeLists.txt` | Added Phase 2 libraries, executables and CTest entries. |
| `docs/phase2_novelties.md`, `docs/README.md`, `results/README.md` | Phase 2 documentation and index updates. |

Phase 1 and legacy sources, buildings, configs and results were not modified.
The Phase 1 benchmark geometry is reused in a separate Phase 2 copy under
`results/phase2_benchmark/buildings/`; the original
`buildings/benchmark_hall_*.building` files are untouched.

## 4. Configuration

Common physics and run settings (`configs/phase2_physics.cfg`):

```text
steps=20000  snapshot_interval=250  stop_when_empty=1  seed=12345  dt=0.02
radius=0.22  preferred_speed=1.3  mass=80  relaxation_time=0.5  max_speed=2.5
interaction_strength=200  interaction_range=0.35  body_stiffness=1200
interaction_cutoff=2  wall_strength=200  wall_range=0.25
```

Strategy parameters:

| Parameter | Baseline | Congestion | Congestion + hazard |
| --- | ---: | ---: | ---: |
| `recalculation_interval` | 50 | 25 | 25 |
| `distance_weight` | 1.0 | 1.0 | 1.0 |
| `congestion_weight` | 0.0 | 1.2 | 0.8 |
| `queue_weight` | 0.0 | 1.0 | 0.5 |
| `density_weight` | 0.0 | 0.8 | 0.4 |
| `hazard_weight` | 0.0 | 0.0 | 8.0 |
| `reroute_margin` | 0.15 | 0.10 | 0.08 |
| `hysteresis_seconds` | 1.0 | 1.0 | 1.0 |
| `exit_queue_radius` | 4.0 | 4.0 | 4.0 |
| `corridor_density_radius` | 4.0 | 4.0 | 4.0 |
| `congestion_capacity` | 3.0 | 4.0 | 4.0 |
| `hazard_unsafe_threshold` | 0.75 | 0.75 | 0.50 |
| `hazard_avoidance_strength` | 0.0 | 0.0 | 80.0 |
| `hazard_speed_factor` | 1.0 | 1.0 | 0.50 |

The hazard scenario is identical in all three configs:

```text
hazard=smoke_mid,smoke,80.0,15.0,5.0,0.05,0.40,0.003,0.012,16.0
hazard=fire_left_exit,fire,1.0,15.0,5.0,0.90,1.00,0.004,0.018,22.0
```

A lethal fire sits on the left exit and moderate smoke spreads in the middle
corridor. Baseline and congestion-aware ignore the zones for routing but record
their exposure.

## 5. Build and automated tests

Build environment: Windows, Visual Studio 2026 generator, MSVC 14.50.35717,
CMake 4.5.1, CUDA Toolkit 13.3.73, OpenMP enabled. MS-MPI is not installed, so
MPI targets remain outside this phase.

```powershell
cmake -S . -B build-all
cmake --build build-all --config Release
ctest --test-dir build-all -C Release --output-on-failure
```

Result: **10/10 tests passed**.

| Test | Phase 2 relevance |
| --- | --- |
| `model`, `metrics`, `building`, `building_simulation`, `openmp`, `building_openmp`, `building_cuda` | Phase 1 regression; unchanged and still passing. |
| `adaptive` | Congestion switching, hysteresis, hazard avoidance, all-routes-hazardous fallback, baseline non-rerouting, route-index regression. |
| `adaptive_openmp` | OpenMP adaptive step matches Sequential, including reroutes and hazards. |
| `adaptive_cuda` | Real device run, upload/download, Sequential comparison, reroute, hazard and completion. |

The CUDA tests fail if no CUDA device is available; they do not fall back to
the CPU.

## 6. Benchmark method

- **Geometry:** 200 m x 30 m hall, five 40 m rooms, four 10 m interior doors and
  a 10 m exit at each end. This is the Phase 1 hall geometry, generated in a
  separate Phase 2 directory.
- **Spawn distribution:** deliberately left-heavy weights `50/25/15/8/2`.
  The nearest-exit baseline therefore overloads the left exit, which makes
  congestion and hazard rerouting observable.
- **Identical inputs:** every backend and strategy uses the same building file,
  seed (`12345`), physics file, step budget (`20000`) and snapshot interval
  (`500`).
- **Backends:** Sequential; OpenMP with 4 threads; CUDA with block size 256.
- **Repetitions:** one run per backend/strategy/crowd. Comparison values are
  medians across the three backends for that strategy, not run-to-run
  repetitions.
- **Stop condition:** `stop_when_empty=1`; a run is complete when every agent
  has crossed an exit.
- **Simulated horizon:** 20,000 steps = 400 s. All 27 runs finished before the
  cap.

Metrics:

- **Evacuation time / steps:** step at which the last agent exits.
- **Average travel distance:** cumulative path length per agent, averaged over
  all agents.
- **Average hazard exposure / exposure seconds:** trapezoidal intensity integral
  and time in any hazard, averaged over all agents.
- **Peak exit congestion:** maximum over the run of
  `agents within exit queue radius / congestion_capacity`.
- **Peak queue:** maximum over the run of agents within `exit_queue_radius` of
  any exit.
- **Exit share:** fraction of exited agents using the left and right exits.
- **Reroutes / unsafe routes:** cumulative controller reroutes and agent-steps
  flagged with an unsafe route.

Timing definitions follow Phase 1:

- CPU `run_ms` is the measured step loop; `transfer_ms` is 0.
- CUDA `kernel_ms` is the sum of per-step CUDA-event kernel times; `run_ms`
  includes kernel, host controller and per-step download; `total_ms` also
  includes one-time device setup/upload.
- File output is outside the step timers.

## 7. Results

### 7.1 Strategy comparison

Medians across Sequential, OpenMP and CUDA. All rows are 3/3 backends
completed.

| Crowd | Strategy | Steps | Time (s) | Travel (m) | Exposure | Peak cong. | Peak queue | Reroutes | Unsafe | Exit L/R |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 100 | baseline | 4,593 | 91.86 | 48.83 | 2.545 | 3.33 | 11 | 0 | 81 | 90/10 |
| 100 | congestion | 7,812 | 156.24 | 63.98 | 2.164 | 2.25 | 9 | 261 | 64 | 71/29 |
| 100 | congestion+hazard | 7,966 | 159.32 | 146.37 | 0.596 | 2.00 | 8 | 90 | 0 | 0/100 |
| 500 | baseline | 4,817 | 96.34 | 47.21 | 2.529 | 12.00 | 37 | 0 | 322 | 90/10 |
| 500 | congestion | 9,980 | 199.60 | 72.88 | 2.221 | 5.75 | 29 | 1,018 | 293 | 70/30 |
| 500 | congestion+hazard | 11,527 | 230.54 | 115.96 | 1.590 | 5.00 | 25 | 777 | 117 | 23/77 |
| 1000 | baseline | 5,038 | 100.76 | 47.01 | 2.395 | 19.67 | 62 | 0 | 525 | 90/10 |
| 1000 | congestion | 14,191 | 283.82 | 81.46 | 2.410 | 9.00 | 45 | 1,779 | 551 | 70/30 |
| 1000 | congestion+hazard | 13,607 | 272.14 | 98.68 | 2.256 | 10.50 | 52 | 1,584 | 403 | 42/58 |

Changes against the baseline for the same crowd:

| Crowd | Strategy | Evacuation time | Exposure | Peak congestion |
| ---: | --- | ---: | ---: | ---: |
| 100 | congestion | +70.1% | -0.381 | -1.08 |
| 100 | congestion+hazard | +73.4% | -1.949 | -1.33 |
| 500 | congestion | +107.2% | -0.308 | -6.25 |
| 500 | congestion+hazard | +139.3% | -0.939 | -7.00 |
| 1000 | congestion | +181.7% | +0.014 | -10.67 |
| 1000 | congestion+hazard | +170.1% | -0.139 | -9.17 |

### 7.2 What the numbers show

- **Congestion-aware routing balances exits and cuts peak congestion.** Peak
  exit congestion falls from `3.33` to `2.25` at 100 agents, `12.0` to `5.75`
  at 500 and `19.67` to `9.0` at 1000. Exit shares move from `90/10` toward
  `70/30`, and reroutes rise with crowd size.
- **Hazard-aware routing reduces exposure at every tested crowd size.** Average
  exposure falls from `2.545` to `0.596` at 100, `2.529` to `1.590` at 500 and
  `2.395` to `2.256` at 1000. At 100 and 500 agents it avoids the burning left
  exit almost entirely; at 1000 agents congestion pushes part of the crowd back
  through the left side (`42/58` exit share), so the gain shrinks.
- **These benefits cost evacuation time in this geometry.** The hall is long and
  the crowd starts near the left exit, so the nearest-exit baseline is the
  fastest way out. Sending agents to the far exit raises travel distance and
  evacuation time, especially for the hazard-aware strategy. The trade-off is
  explicit: lower peak congestion and lower exposure, longer evacuation.
- **Unsafe-route counts are not zero for the hazard strategy at large crowds.**
  When all reachable routes are hazardous or the safer exit is saturated, the
  controller chooses the least-bad reachable route and flags it. This is the
  intended fallback, not an agent left without a route.

### 7.3 Backend consistency

All 18 non-Sequential runs completed and exited the same number of agents as
Sequential. OpenMP matched Sequential exactly on every metric in every run.

CUDA is real GPU execution and remains outcome-consistent, with small
differences that grow in dense, rerouting cases:

| Crowd | Strategy | Steps delta | Travel delta (m) | Exposure delta | Reroutes delta |
| ---: | --- | ---: | ---: | ---: | ---: |
| 100 | baseline | 0 | +0.000008 | -0.000002 | 0 |
| 100 | congestion | 0 | +0.000256 | -0.000001 | 0 |
| 100 | congestion+hazard | 0 | +0.000854 | -0.000001 | 0 |
| 500 | baseline | 0 | +0.000008 | +0.000001 | 0 |
| 500 | congestion | +145 | -0.167 | -0.0086 | -19 |
| 500 | congestion+hazard | +682 | +0.427 | -0.0145 | -3 |
| 1000 | baseline | 0 | -0.000008 | -0.000023 | 0 |
| 1000 | congestion | -1,185 | -0.034 | -0.0054 | +42 |
| 1000 | congestion+hazard | +228 | +1.771 | -0.0217 | -22 |

At 100 agents CUDA is at floating-point round-off. At 500/1000, tiny
floating-point differences are amplified by dense contact networks and
rerouting decisions, so individual reroutes and evacuation steps diverge while
the final outcomes (all exited, similar travel and exposure) agree. This is the
same chaotic amplification documented for Phase 1, not a different movement
model. OpenMP is bit-identical because it uses the same host arithmetic and
deterministic reduction order.

### 7.4 Timing

Median total/run time across backends (milliseconds) from `raw_runs.csv`:

| Crowd | Strategy | Sequential | OpenMP 4 | CUDA run | CUDA kernel |
| ---: | --- | ---: | ---: | ---: | ---: |
| 100 | baseline | 474.6 | 290.3 | 2,754.1 | 348.9 |
| 100 | congestion | 588.7 | 404.5 | 4,620.1 | 530.8 |
| 100 | congestion+hazard | 1,338.0 | 654.0 | 4,754.2 | 708.5 |
| 500 | baseline | 3,711.5 | 1,978.2 | 3,509.8 | 745.0 |
| 500 | congestion | 6,141.9 | 3,190.8 | 7,218.5 | 1,549.4 |
| 500 | congestion+hazard | 9,894.6 | 4,736.1 | 9,267.5 | 2,202.0 |
| 1000 | baseline | 11,662.2 | 5,870.3 | 2,621.9 | 935.9 |
| 1000 | congestion | 22,961.3 | 11,327.9 | 10,904.2 | 3,013.2 |
| 1000 | congestion+hazard | 26,305.8 | 12,180.0 | 11,707.9 | 3,316.7 |

CUDA `run` includes the host controller, kernel and per-step download; `kernel`
is device time only. The per-step host controller and full-state download
dominate these small adaptive runs; kernel time is not the bottleneck. Final
per-run controller/transfer times are in `raw_runs.csv`.

### 7.5 Multi-seed reliability benchmark (correction)

A second matrix re-ran the full strategy/backend set at 100, 500 and 1000
pedestrians across **three seeds** (12345, 23456, 34567), for 9 runs per
crowd/strategy (3 seeds x 3 backends). Outputs are in
`results/phase2_benchmark_seeds/`; values below are means (and standard
deviations where useful) over the seeds. Every run completed (100%). The
generated comparison chart is
`results/phase2_benchmark_seeds/charts/strategy_comparison.svg` (four panels:
evacuation time, average time per person, hazard exposure, peak congestion;
bars are means and the whiskers are standard deviations across seeds).

| Crowd | Strategy | Last-exit time (s) | Avg per person (s) | Exposure | Peak cong. |
| ---: | --- | ---: | ---: | ---: | ---: |
| 100 | baseline | 90.10 ± 3.87 | 37.15 | 2.528 | 3.33 |
| 100 | congestion | 160.18 ± 8.99 | 51.35 | 2.197 | 2.25 |
| 100 | congestion+hazard | 159.85 ± 0.74 | 114.61 | 0.621 | 1.75 |
| 500 | baseline | 96.72 ± 0.59 | 37.98 | 2.530 | 11.67 |
| 500 | congestion | 218.39 ± 22.22 | 60.16 | 2.263 | 6.06 |
| 500 | congestion+hazard | 169.61 ± 0.32 | 117.85 | 0.597 | 2.42 |
| 1000 | baseline | 100.06 ± 0.61 | 38.12 | 2.393 | 18.89 |
| 1000 | congestion | 264.78 ± 11.58 | 69.94 | 2.381 | 9.22 |
| 1000 | congestion+hazard | 177.94 ± 0.78 | 119.48 | 0.578 | 4.58 |

Findings, stated plainly:

- **Hazard-aware routing cuts exposure by roughly 1.9-4x** (about 2.5 down to
  about 0.6 at every crowd size) while keeping 100% completion.
- **That safety benefit costs evacuation time, and the trade-off is not hidden.**
  The congestion+hazard strategy roughly doubles average per-person evacuation
  time (for example 38 s to 119 s at 1000 agents) by sending people to safer,
  longer routes. Congestion-aware routing also trades baseline speed for lower
  peak congestion.
- **Variability is small for a fixed seed set**, except the congestion-aware
  500-agent last-exit time (std about 22 s), where exit balancing is most
  sensitive to the seed.
- **`no_safe_route`, `trapped` and `emergency_fallback` peaks are zero in this
  benchmark**, because the scenario never makes *every* route hazardous. The
  all-routes-hazardous behaviour is covered by unit tests, not claimed from this
  matrix.

## 8. Limitations

1. **The benchmark geometry favours the baseline on evacuation time.** The
   crowd starts near the left exit in a long hall, so nearest-exit is
   inherently fast. Congestion/hazard benefits show up as lower peak congestion
   and lower exposure, not shorter evacuation. A different geometry or spawn
   distribution could reverse the time result.
2. **Hazard-aware gains shrink at 1000 agents.** The safe route is long and the
   safer exit saturates; congestion plus the all-routes-hazardous fallback pushes
   some agents back toward the fire. Exposure is still lower than baseline, but
   the margin is small.
3. **CUDA divergence at 500/1000 agents.** Outcomes agree, but evacuation steps
   differ by up to about 8% in congestion cases and reroute counts differ. This
   is expected chaotic amplification of floating-point differences in dense
   contact networks. OpenMP remains bit-identical to Sequential.
4. **One run per backend/strategy/crowd.** Comparison values are medians across
   backends, not repeated runs of the same backend. Run-to-run variability is
   therefore not reported for Phase 2; Phase 1's repeated fixed-budget runs
   remain the variability reference.
5. **Hazard exposure is a simulation indicator.** Intensity and exposure values
   are uncalibrated; they are not injury probabilities or validated fire/smoke
   models.
6. **MPI is out of scope.** MS-MPI headers/libraries are unavailable, so the MPI
   and hybrid targets do not build in this environment.
7. **The Phase 2 benchmark uses a generated copy of the Phase 1 geometry.** The
   approved Phase 1 buildings/configs/results were not overwritten, but the
   Phase 2 copy is intentionally left-heavy and is not the same crowd
   distribution as the Phase 1 benchmark.

## 9. Reproduce

```powershell
cmake --build build-all --config Release
ctest --test-dir build-all -C Release --output-on-failure

# Original single-seed Phase 2 matrix (Sequential, OpenMP 4, CUDA 256)
python scripts/phase2_benchmark.py --sizes 100 500 1000 --max-steps 20000 `
  --seeds 12345 --output results/phase2_benchmark

# Corrected multi-seed reliability matrix (default output: results/phase2_benchmark_seeds)
python scripts/phase2_benchmark.py --sizes 100 500 1000 --max-steps 20000 `
  --seeds 12345 23456 34567

# Render the comparison chart from the summary CSV
python scripts/phase2_plot.py

# Single strategy/backend example
build-all/Release/pcap_adaptive_sequential.exe `
  results/phase2_benchmark/buildings/phase2_hall_500.building `
  configs/phase2_physics.cfg configs/phase2_hazard.cfg `
  results/phase2_benchmark/manual_hazard_500
```

Outputs:

- `results/phase2_benchmark/raw_runs.csv` — one row per backend/strategy/crowd;
- `results/phase2_benchmark/strategy_comparison.csv` — strategy medians and
  baseline deltas;
- `results/phase2_benchmark/backend_consistency.csv` — OpenMP/CUDA deltas
  against Sequential;
- `results/phase2_benchmark/runs/<crowd>/<strategy>/` — per-run run, metrics and
  snapshot CSVs;
- `results/phase2_benchmark/buildings/` and `configs/` — generated benchmark
  inputs.

## 10. Status

Phase 2 is implemented, tested, benchmarked and documented, with the requested
corrections applied: the all-routes-hazardous fallback is explicit and tested,
the fallback/trapped states are tracked separately, a three-seed reliability
matrix is reported with variability, and CUDA is described as aggregate-
consistent rather than trajectory-identical. Phase 1 and legacy artefacts are
preserved. Phase 3 is delivered separately in
[phase3_application.md](phase3_application.md).
