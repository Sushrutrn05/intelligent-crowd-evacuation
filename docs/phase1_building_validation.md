# Phase 1 report: multi-room building simulation on Sequential, OpenMP and CUDA

Date: 4 December 2026

Status: **Phase 1 complete. Stopped for approval before Phase 2.**

## 1. Objective and outcome

Phase 1 integrates the multi-room building simulation into the OpenMP and CUDA
backends while keeping the existing Sequential building simulation as the
reference. The legacy single-room runtimes (`pcap_sequential`, `pcap_openmp`,
`pcap_cuda`) and their outputs remain intact.

The result is:

- a shared, device-safe physics update used by all three building backends;
- a race-free OpenMP building loop with configurable thread count;
- a real CUDA building kernel with multiple rooms, corridors, doors, walls,
  obstacles, multiple exits and wall collisions, with no CPU fallback;
- automated tests for every backend;
- a 90-run fixed-budget benchmark across 30 configurations (100, 500, 1000,
  2000 and 5000 pedestrians, three repetitions each);
- an 18-run full-evacuation benchmark (100, 500 and 1000 pedestrians);
- a byte-identical regression check for the legacy `wide_exit` outputs.

## 2. Architecture

### 2.1 Shared physics and POD scene

`include/building_physics.hpp` now owns `BuildingSimConfig` and the flattened
scene records used by every backend:

- `BuildingRect`, `BuildingBarrier`, `BuildingDoor`, `BuildingExit`,
  `BuildingObstacle`, `BuildingWaypointPOD`;
- `BuildingView`, `ConstStateView` and `StateView`;
- `building_physics::update_one(...)`, marked `PCAP_HD` so the same source can
  be compiled for the host and the device.

`update_one` reads only the current state arrays and writes only slot `i` of the
next state. That property is what makes the OpenMP loop race-free and lets the
CUDA kernel use one thread per pedestrian without locks. The shared update
handles:

- preferred-direction forcing along a precomputed static route;
- room-aware pedestrian interaction, including line-of-sight interaction across
  open doors and blocked interaction across walls and closed doors;
- wall repulsion and three-pass swept capsule collision resolution;
- obstacle repulsion and penetration resolution;
- exit-segment crossing and removal;
- room transitions, only through open doors;
- route-index advancement.

`BuildingSimulation` builds the POD scene once after parsing and connectivity
analysis and exposes it through `physics_view()`. Spawn routes are static and
read-only during stepping.

### 2.2 Sequential

`BuildingSimulation::step` iterates agents in index order and calls the shared
`update_one`. It is the behavioural reference for the other two backends.

### 2.3 OpenMP

`src/openmp/building_simulation.cpp` runs:

```cpp
#pragma omp parallel for schedule(static) num_threads(threads)
for (int i = 0; i < n; ++i) {
    building_physics::update_one(i, n, building, current_view, next_view,
                                 current_room, next_room,
                                 current_route_index, next_route_index, config);
}
```

Each iteration reads the immutable current state and writes only `next[i]`,
`next_room[i]` and `next_route_index[i]`. Wall and door collision handling is
the same shared code used by Sequential. The thread count is a command-line
argument and must be between 1 and the number of available processors.

### 2.4 CUDA

`src/cuda/building_backend.cu` owns:

- a device copy of the POD building scene, separate from the legacy `Config`;
- double-buffered device pedestrian state (`x`, `y`, `vx`, `vy`,
  preferred speed, radius, active, room, route index);
- `building_step_kernel<<<blocks, block_size>>>`, one thread per pedestrian,
  calling the same `update_one`;
- device upload of the initial state and device download of the updated state.

The CUDA executable reports scene-setup transfer, per-step transfer, kernel time,
run time and total time separately. The per-step download is deliberate: it lets
CUDA produce the same host-side CSV output and detect evacuation exactly like
the CPU backends. No CPU physics fallback is used.

Building scene data is passed to the device directly from `BuildingView`; the
legacy `Config` structure is not extended with building geometry.

## 3. Changed and added files

| Path | Change |
| --- | --- |
| `include/building_physics.hpp` | **New.** POD scene, `BuildingSimConfig`, shared device-safe physics. |
| `include/building_simulation.hpp` | Added `physics_view()`, flattened scene storage and `build_physics_view()`. |
| `src/common/building_simulation.cpp` | Builds the POD scene and now calls the shared `update_one` for the Sequential step. |
| `include/openmp_building.hpp` | **New.** OpenMP building-step declaration. |
| `src/openmp/building_simulation.cpp` | **New.** Race-free parallel building step. |
| `src/openmp/building_main.cpp` | **New.** OpenMP building executable. |
| `include/building_cuda.hpp` | **New.** CUDA device-scene class. |
| `src/cuda/building_backend.cu` | **New.** CUDA kernel, device upload/download and double buffering. |
| `src/cuda/building_main.cu` | **New.** CUDA building executable and timing instrumentation. |
| `include/building_output.hpp`, `src/common/building_output.cpp` | Extended CSV metadata with backend, threads, block size, device, kernel/transfer/total timing. |
| `src/sequential/building_main.cpp` | Building demo executable using the shared Sequential step. |
| `tests/building_simulation_tests.cpp` | Sequential building tests; added an explicit multiple-exit assertion. |
| `tests/building_openmp_tests.cpp` | **New.** OpenMP equivalence, collision, door, spawn and completion tests. |
| `tests/building_cuda_tests.cpp` | **New.** CUDA upload/download, sequential comparison, collision, door and completion tests. |
| `CMakeLists.txt` | OpenMP/CUDA building libraries, executables and tests. |
| `scripts/benchmark_building.py` | **New.** Fixed-budget benchmark generator/runner. |
| `scripts/benchmark_completion.py` | **New.** Full-evacuation benchmark runner. |
| `buildings/benchmark_hall_*.building` | **New.** Five-room benchmark geometry at each crowd size. |
| `configs/building_three_room.cfg` | Demo run controls for the three-room consistency scene. |
| `results/phase1_*` | New consistency, legacy-regression, benchmark and completion outputs. |

Existing legacy sources and results were not modified: `include/config.hpp`,
`include/model.hpp`, `src/common/simulation.cpp`, `src/sequential/main.cpp`,
the legacy OpenMP/CUDA sources, and all `results/stage*` directories remain as
they were.

## 4. Build and automated tests

Build environment: Windows, Visual Studio 2026 generator, MSVC 14.50.35717,
CMake 4.5.1, CUDA Toolkit 13.3.73, OpenMP enabled. MPI was not available
(MS-MPI SDK headers/library are not installed), so the optional `pcap_mpi`
and `pcap_hybrid` targets are not part of this phase.

```powershell
cmake -S . -B build-all
cmake --build build-all --config Release
ctest --test-dir build-all -C Release --output-on-failure
```

Result: **7/7 tests passed** in 3.20 s.

| Test | Coverage |
| --- | --- |
| `model` | Legacy shared physics regression. |
| `metrics` | Legacy metric calculations. |
| `building` | Building parser, geometry export and legacy adapter. |
| `building_simulation` | Sequential connectivity, closed/disconnected rooms, spawning, wall and closed-door collisions, open-door crossing, room-aware interaction, multiple exits, full multi-room evacuation. |
| `openmp` | Legacy OpenMP regression. |
| `building_openmp` | OpenMP vs Sequential bit-equivalence at 1/2/4/8 threads, wall collision, door crossing, spawning and full evacuation. |
| `building_cuda` | CUDA upload/download, CUDA vs Sequential, wall collision, door crossing, multiple exits and full evacuation. |

The CUDA test is a real device test; it fails if no CUDA device is available
rather than silently using the CPU.

## 5. Behavioural consistency

### 5.1 Three-room reference scene

`buildings/three_room.building` has three walkable regions, two doors, two exits
and 40 pedestrians. Every backend ran with the same seed and config and stopped
at step 860 with **40/40 pedestrians exited**.

| Comparison | Snapshot rows | Max position difference | Max velocity difference | Active / room / route mismatches |
| --- | ---: | ---: | ---: | ---: |
| Sequential vs OpenMP 1/2/4/8 | 1,760 each | 0 | 0 | 0 |
| Sequential vs CUDA | 1,760 | 9.54e-06 m | 1.2934e-05 m/s | 0 |

OpenMP output was bit-identical to Sequential at every thread count. CUDA
differs only at floating-point round-off level on this 860-step scene.

### 5.2 Fixed-budget benchmark trajectories

Snapshot-by-snapshot comparison across the five benchmark crowds:

| Crowd | Snapshot rows | OpenMP max position diff | CUDA max position diff | CUDA max velocity diff | CUDA state mismatches | Same final exited count |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 100 | 4,100 | 0 | 0.00035 m | 0.002177 m/s | 0 | yes, 47 |
| 500 | 30,500 | 0 | 0.01949 m | 0.009255 m/s | 0 | yes, 370 |
| 1000 | 81,000 | 0 | 0.2599 m | 0.3631 m/s | 4 (transient) | yes, 884 |
| 2000 | 26,000 | 0 | 0.000389 m | 0.0007285 m/s | 0 | yes, 233 |
| 5000 | 35,000 | 0 | 0.000227 m | 0.0005792 m/s | 0 | yes, 174 |

OpenMP matched Sequential exactly on every row at every crowd size. CUDA
agreement is at round-off level for four of the five crowds.

The 1000-pedestrian case was investigated because its divergence is larger.
The first visible separation appears around step 1000, but active/room/route
state still agrees until step 2600. Four state mismatches appear at step 2650
and are gone by step 2700; two more appear at step 3850 and are gone by step
3900. These are pedestrians exiting one snapshot interval earlier or later, not
a different route or a stuck pedestrian. The final exit count is identical
(884/1000). This is the expected chaotic amplification of tiny floating-point
differences in a dense contact network, not a systematic CUDA behaviour change.

### 5.3 Full-evacuation comparison

The dedicated completion benchmark uses a 12,000-step cap and stops when the
building is empty. All 18 runs evacuated 100% of pedestrians, and every backend
reported the same evacuation step at each crowd size:

| Crowd | Steps to empty | Sequential | OpenMP 1 | OpenMP 2 | OpenMP 4 | OpenMP 8 | CUDA run | CUDA kernel |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 100 | 4,609 | 511.1 ms | 488.9 ms | 270.1 ms | 252.9 ms | 179.6 ms | 1,085.6 ms | 310.8 ms |
| 500 | 4,855 | 4,550.8 ms | 4,739.6 ms | 2,199.8 ms | 1,958.3 ms | 1,340.3 ms | 1,539.0 ms | 650.7 ms |
| 1000 | 5,078 | 18,610.1 ms | 18,120.5 ms | 8,080.8 ms | 7,069.7 ms | 4,535.1 ms | 1,880.7 ms | 1,038.4 ms |

CUDA `run` includes the per-step full-state download; `kernel` is kernel time
only. Full completion confirms that the fixed-budget trajectory differences do
not change the evacuation outcome.

### 5.4 Legacy regression

The untouched legacy `wide_exit` scenario was rerun on all three legacy
executables and compared with the frozen Stage 0 baseline:

- `snapshots.csv`, `cells.csv` and `metrics.csv` are **byte-identical** for
  Sequential, OpenMP and CUDA;
- the summary columns `step,time,active,exited` are identical;
- all three report **52/100 exited**, as in the baseline.

Only timing columns differ, as expected on a different run.

## 6. Benchmarks

### 6.1 Hardware and software

| Item | Value |
| --- | --- |
| CPU | 12th Gen Intel Core i5-12450H, 12 logical processors |
| GPU | NVIDIA GeForce RTX 3050 Laptop GPU, 4 GiB |
| NVIDIA driver | 610.91 |
| CUDA Toolkit | 13.3.73 |
| Compiler | MSVC 14.50.35717, Visual Studio 2026 generator |
| CMake | 4.5.1 |
| OpenMP | Enabled |

### 6.2 Geometry and method

The benchmark building is a 200 m x 30 m hall of five 40 m x 30 m rooms, four
10 m interior doors and a 10 m exit at each end. Pedestrians are spread evenly
over the five rooms. Every run uses `seed=12345`, `dt=0.02`, `radius=0.22`,
`preferred_speed=1.3`, `snapshot_interval=50` and `stop_when_empty=1`.

Fixed-budget runs use 3 repetitions per configuration and report medians:

| Crowd | Steps | Simulated horizon |
| ---: | ---: | ---: |
| 100 | 2,000 | 40 s |
| 500 | 3,000 | 60 s |
| 1000 | 4,000 | 80 s |
| 2000 | 600 | 12 s |
| 5000 | 300 | 6 s |

The 2000 and 5000 budgets are short on purpose: they bound the total wall-clock
time of the sweep. They measure throughput, not time-to-evacuate. The
completion benchmark in section 5.3 covers full evacuation for 100, 500 and
1000 pedestrians.

### 6.3 Timing definitions

- **CPU run time**: measured step loop only. File output is outside the timer.
  CPU `kernel_ms` is the same step-loop time and `transfer_ms` is 0; there is no
  CPU kernel/transfer split.
- **CUDA kernel time**: sum of per-step CUDA-event kernel times.
- **CUDA setup time**: one-time device allocation plus scene/state upload.
  Included in `total_ms`, excluded from `run_ms`.
- **CUDA transfer time**: setup transfer plus per-step host download.
- **CUDA run time**: kernel time plus per-step download. This is the fair
  comparison against CPU run time.
- **CUDA total time**: setup time plus run time.
- **Throughput**: `crowd * measured_steps / run_ms * 1000` agent-updates per
  second. Kernel throughput substitutes `kernel_ms`.

### 6.4 Fixed-budget comparison

Run times in milliseconds; medians of three repetitions.

| Crowd | Steps | Sequential | OpenMP 1 | OpenMP 2 | OpenMP 4 | OpenMP 8 | CUDA run | CUDA kernel | Seq / CUDA run | Seq / CUDA kernel |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 100 | 2,000 | 284.7 | 229.8 | 141.1 | 117.2 | 93.2 | 413.1 | 151.7 | 0.69x | 1.88x |
| 500 | 3,000 | 2,733.8 | 2,638.0 | 1,061.5 | 878.3 | 632.4 | 1,040.7 | 498.0 | 2.63x | 5.49x |
| 1000 | 4,000 | 15,321.7 | 15,198.9 | 4,772.5 | 2,757.3 | 2,183.3 | 1,632.2 | 980.8 | 9.39x | 15.62x |
| 2000 | 600 | 15,154.8 | 15,396.8 | 8,289.2 | 5,612.7 | 2,936.1 | 445.1 | 323.1 | 34.05x | 46.91x |
| 5000 | 300 | 56,157.3 | 55,511.4 | 27,241.3 | 17,772.8 | 13,769.5 | 378.1 | 301.2 | 148.51x | 186.42x |

OpenMP speed-up over Sequential:

| Crowd | OMP 1 | OMP 2 | OMP 4 | OMP 8 |
| ---: | ---: | ---: | ---: | ---: |
| 100 | 1.24x | 2.02x | 2.43x | 3.06x |
| 500 | 1.04x | 2.58x | 3.11x | 4.32x |
| 1000 | 1.01x | 3.21x | 5.56x | 7.02x |
| 2000 | 0.98x | 1.83x | 2.70x | 5.16x |
| 5000 | 1.01x | 2.06x | 3.16x | 4.08x |

Observations:

- OpenMP 1 thread is within noise of Sequential, as intended.
- OpenMP scales well through 1000 pedestrians, reaching 7.02x with 8 threads.
  At 5000 pedestrians the 8-thread result is 4.08x, consistent with memory
  bandwidth and the O(n²) interaction scan becoming the limit.
- CUDA run time crosses Sequential between 100 and 500 pedestrians. At 100
  pedestrians the 2000 per-step synchronisations and full-state downloads cost
  more than the tiny kernel saves. From 500 upward CUDA is faster, reaching
  148.5x at 5000 pedestrians for a 300-step run.
- CUDA kernel-only speed-up is larger: 1.88x at 100, 15.62x at 1000 and 186.42x
  at 5000. A production run that downloads only at output intervals would sit
  closer to these numbers.

Run-to-run spread is stored in `raw_runs.csv`. The 100-agent fixed-budget runs
are very short and dominated by host scheduling noise; their throughput
ordering is directional only. The 1000+ runs are much more stable, and the
completion runs use a longer horizon and are the better end-to-end comparison.

## 7. Reproduction

```powershell
# Build and test
cmake -S . -B build-all
cmake --build build-all --config Release
ctest --test-dir build-all -C Release --output-on-failure

# Three-room consistency run
build-all\Release\pcap_building_sequential.exe buildings\three_room.building configs\building_three_room.cfg results\phase1_consistency\three_room_sequential
build-all\Release\pcap_building_openmp.exe buildings\three_room.building configs\building_three_room.cfg results\phase1_consistency\three_room_openmp_8 8
build-all\Release\pcap_building_cuda.exe buildings\three_room.building configs\building_three_room.cfg results\phase1_consistency\three_room_cuda 256

# Fixed-budget benchmark and full-evacuation benchmark
python scripts\benchmark_building.py
python scripts\benchmark_completion.py
```

Outputs are under `results/phase1_consistency/`,
`results/phase1_legacy_check/`, `results/phase1_benchmark/` and
`results/phase1_completion/`.

## 8. Limitations and notes

- MPI was not built because the MS-MPI SDK is absent on this machine. It is
  optional and outside the Phase 1 requirement; no MPI result is claimed.
- CUDA downloads the full state every step to produce identical CSV output and
  detect completion. This is conservative and is included in CUDA run time.
  Kernel-only numbers are reported separately.
- The fixed-budget benchmark intentionally does not evacuate the 2000 and 5000
  crowds within its short horizons. It is a throughput measurement. Full
  evacuation is demonstrated separately for 100, 500 and 1000 pedestrians and
  by the automated three-room completion tests.
- Long dense runs can amplify floating-point differences. Agreement is exact
  for OpenMP and at round-off level for CUDA on most runs; where trajectories
  separate, exit counts and evacuation steps still agree.
- These are engineering performance and consistency results. They are not a
  calibrated pedestrian-safety or injury model.

## 9. Approval gate

Phase 1 is complete: implementation, build, automated tests, consistency runs,
legacy regression and benchmarks are all done. Work stops here pending approval
for Phase 2.
