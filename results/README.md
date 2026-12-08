# Experiment results

Commit selected reproducible CSV summaries and final plots here.
Record hardware, software versions, seed, crowd size, steps, backend, rank/thread/GPU counts and block size.
Use warm-up plus five measured repetitions; report median and variability.
Keep large temporary snapshots outside Git.

`benchmarks/all_backends/` contains the 175-run five-backend benchmark:
raw timing rows, medians/quartiles and three SVG plots. Its methodology and
timing boundaries are in `docs/hybrid_validation.md`.

`benchmarks/configuration_study/` contains 145 measured runs across 29
OpenMP, MPI, CUDA, and hybrid configurations, including CPU efficiency and
five SVG figures. `risk_study/` contains 30 backend/scenario summaries,
1,830 metric time-series rows, six SVG figures, and a join to the matching
100-person five-backend timing cases. Methods and limits are in
`docs/report_studies.md`.

`phase1_benchmark/` contains the 90-run (30 configurations) fixed-budget
multi-room comparison of Sequential, OpenMP and CUDA at 100 to 5000
pedestrians, with three repetitions per configuration. `phase1_completion/`
contains 18 full-evacuation runs at 100, 500 and 1000 pedestrians. Both use the
five-room `benchmark_hall` geometry and record timing boundaries, throughput and
completion in their README files. The three-room consistency and
legacy-regression outputs are in `phase1_consistency/` and
`phase1_legacy_check/`. Phase 1 used three repetitions without a separate
warm-up because the 5000-pedestrian CPU runs dominate the sweep time; per-run
variability is retained in `raw_runs.csv`. Methodology and results are in
`docs/phase1_building_validation.md`.

`phase2_benchmark/` contains the 27-run Phase 2 matrix: nearest-exit baseline,
congestion-aware and congestion+hazard-aware strategies at 100, 500 and 1000
pedestrians across Sequential, OpenMP (4 threads) and CUDA (block 256), using
one generated five-room building, one seed and a 20,000-step budget. All runs
fully evacuate. `raw_runs.csv`, `strategy_comparison.csv` and
`backend_consistency.csv` are complemented by per-run run/metrics/snapshot CSVs
and the generated buildings/configs. Methods, results and limitations are in
`docs/phase2_novelties.md`. These files are separate from the Phase 1 outputs,
which remain unchanged.

`phase2_benchmark_seeds/` contains the corrected multi-seed reliability matrix:
the same three strategies and three backends, now at 100, 500 and 1000
pedestrians across **three seeds** (12345, 23456, 34567), with per-seed and
per-strategy means and standard deviations. `raw_runs.csv`, `seed_summary.csv`,
`strategy_summary.csv`, `backend_consistency.csv` and
`backend_consistency_summary.csv` are complemented by per-run CSVs.
`charts/strategy_comparison.svg` is generated from `strategy_summary.csv` by
`scripts/phase2_plot.py` (means with seed standard-deviation whiskers). All runs
complete; the tables distinguish evacuation time, average per-person evacuation
time, hazard exposure, congestion and completion, and report the evacuation-time
trade-off honestly.

`phase3_runs/` contains real runs produced by the Phase 3 dashboard
(`scripts/phase3_dashboard.py`): each run directory holds the generated
building/physics/adaptive configs, the exact command, and run/metrics/snapshot/
geometry CSVs. `phase3_verify/` contains the outputs of
`scripts/verify_phase3.py`, including `verification_summary.json`, native backend
runs and legacy-regression runs. Phase 3 results are demonstration and
verification runs, not a new benchmark matrix.

The [IEEE report](../report/README.md) uses these committed summaries and
figures. Its numeric agreement values describe backend consistency, not
accuracy against observed pedestrian behavior. Do not use the risk labels as
calibrated injury probabilities.
