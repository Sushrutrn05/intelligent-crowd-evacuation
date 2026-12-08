#!/usr/bin/env python3
"""Benchmark the multi-room building simulation on every backend.

The script generates one building per crowd size (same geometry, different spawn
counts), runs Sequential, OpenMP (1/2/4/8 threads) and CUDA, and writes raw and
median summaries under results/phase1_benchmark/.
"""

from __future__ import annotations

import argparse
import csv
import re
import statistics
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILD_RELEASE = ROOT / "build-all" / "Release"
RESULTS = ROOT / "results" / "phase1_benchmark"
BUILDINGS = ROOT / "buildings"

DEFAULT_SIZES = [100, 500, 1000, 2000, 5000]
DEFAULT_THREADS = [1, 2, 4, 8]
DEFAULT_BLOCKS = [256]
STEP_BUDGET = {100: 2000, 500: 3000, 1000: 4000, 2000: 600, 5000: 300}
REPEATS = {100: 3, 500: 3, 1000: 3, 2000: 3, 5000: 3}

CONFIG_TEXT = """\
steps={steps}
snapshot_interval=50
stop_when_empty=1
seed=12345
dt=0.02
radius=0.22
preferred_speed=1.3
mass=80
relaxation_time=0.5
max_speed=2.5
interaction_strength=200
interaction_range=0.35
body_stiffness=1200
interaction_cutoff=2
wall_strength=200
wall_range=0.25
"""

BUILDING_TEMPLATE = """\
# Phase 1 benchmark building: five 40 m x 30 m rooms in a row.
# Exits are 10 m openings at the far left and far right; the four interior
# partitions have 10 m doors. Crowd size: {crowd}.
name = benchmark_hall
bounds = 0,0,200,30
room = r0,Room 0,0,0,40,30
room = r1,Room 1,40,0,80,30
room = r2,Room 2,80,0,120,30
room = r3,Room 3,120,0,160,30
room = r4,Room 4,160,0,200,30
wall = 0,0,200,0
wall = 0,30,200,30
wall = 0,0,0,10
wall = 0,20,0,30
wall = 200,0,200,10
wall = 200,20,200,30
wall = 40,0,40,10
wall = 40,20,40,30
wall = 80,0,80,10
wall = 80,20,80,30
wall = 120,0,120,10
wall = 120,20,120,30
wall = 160,0,160,10
wall = 160,20,160,30
door = d0,Door 0,40,10,40,20
door = d1,Door 1,80,10,80,20
door = d2,Door 2,120,10,120,20
door = d3,Door 3,160,10,160,20
exit = left,Left exit,0,10,0,20,-1,0
exit = right,Right exit,200,10,200,20,1,0
spawn = r0,{c0}
spawn = r1,{c1}
spawn = r2,{c2}
spawn = r3,{c3}
spawn = r4,{c4}
"""

FIELD = re.compile(r'(\w+)=("(?:[^"\\]|\\.)*"|\S+)')


def distributed_counts(crowd: int) -> list[int]:
    base, remainder = divmod(crowd, 5)
    return [base + (1 if i < remainder else 0) for i in range(5)]


def write_building(crowd: int) -> Path:
    counts = distributed_counts(crowd)
    path = BUILDINGS / f"benchmark_hall_{crowd}.building"
    path.write_text(
        BUILDING_TEMPLATE.format(
            crowd=crowd, c0=counts[0], c1=counts[1], c2=counts[2],
            c3=counts[3], c4=counts[4],
        ),
        encoding="utf-8",
    )
    return path


def write_config(crowd: int, steps: int) -> Path:
    path = RESULTS / "configs" / f"benchmark_{crowd}.cfg"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(CONFIG_TEXT.format(steps=steps), encoding="utf-8")
    return path


def parse_stdout(text: str) -> dict[str, str]:
    fields: dict[str, str] = {}
    for key, value in FIELD.findall(text):
        fields[key] = value[1:-1] if value.startswith('"') else value
    return fields


def run(command: list[str]) -> dict[str, str]:
    completed = subprocess.run(
        command, cwd=ROOT, text=True, capture_output=True, check=False,
    )
    if completed.returncode != 0:
        raise RuntimeError(
            f"command failed ({completed.returncode}): {' '.join(command)}\n"
            f"stdout:\n{completed.stdout}\nstderr:\n{completed.stderr}"
        )
    fields = parse_stdout(completed.stdout)
    fields["stdout"] = completed.stdout.strip()
    return fields


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sizes", type=int, nargs="+", default=DEFAULT_SIZES)
    parser.add_argument("--threads", type=int, nargs="+", default=DEFAULT_THREADS)
    parser.add_argument("--blocks", type=int, nargs="+", default=DEFAULT_BLOCKS)
    parser.add_argument("--no-cuda", action="store_true")
    args = parser.parse_args()

    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "runs").mkdir(parents=True, exist_ok=True)
    raw_rows: list[dict[str, object]] = []

    for crowd in args.sizes:
        steps = STEP_BUDGET.get(crowd, 300)
        repeats = REPEATS.get(crowd, 1)
        building = write_building(crowd)
        config = write_config(crowd, steps)
        print(f"\n=== crowd={crowd} steps={steps} repeats={repeats} ===", flush=True)

        # Each entry is (backend, threads, block, executable, extra arguments).
        # The output prefix comes before any optional thread/block argument.
        backends: list[tuple[str, int, int, str, list[str]]] = [
            ("sequential", 1, 0,
             str(BUILD_RELEASE / "pcap_building_sequential.exe"), []),
        ]
        for threads in args.threads:
            backends.append(
                ("openmp", threads, 0,
                 str(BUILD_RELEASE / "pcap_building_openmp.exe"), [str(threads)])
            )
        if not args.no_cuda:
            for block in args.blocks:
                backends.append(
                    ("cuda", 1, block,
                     str(BUILD_RELEASE / "pcap_building_cuda.exe"), [str(block)])
                )

        for backend, threads, block, executable, extra in backends:
            for repetition in range(1, repeats + 1):
                label = f"{backend}"
                if backend == "openmp":
                    label += f"_t{threads}"
                if backend == "cuda":
                    label += f"_b{block}"
                prefix = RESULTS / "runs" / str(crowd) / f"{label}_r{repetition}"
                prefix.parent.mkdir(parents=True, exist_ok=True)
                command = ([executable, str(building), str(config), str(prefix)] + extra)
                print(f"  running {label} rep {repetition} ...", end="", flush=True)
                fields = run(command)

                active = int(fields.get("active", crowd))
                exited = int(fields.get("exited", crowd - active))
                measured_steps = int(fields.get("steps", 0))
                total_ms = float(fields.get("total_ms", "nan"))
                if backend == "cuda":
                    kernel_ms = float(fields.get("kernel_ms", "nan"))
                    transfer_ms = float(fields.get("transfer_ms", "nan"))
                    run_ms = float(fields.get("run_ms", total_ms))
                else:
                    kernel_ms = total_ms
                    transfer_ms = 0.0
                    run_ms = total_ms

                updates = crowd * measured_steps
                row = {
                    "crowd": crowd,
                    "backend": backend,
                    "threads": threads,
                    "block_size": block,
                    "repetition": repetition,
                    "steps": measured_steps,
                    "exited": exited,
                    "active": active,
                    "completed": 1 if active == 0 else 0,
                    "run_ms": run_ms,
                    "total_ms": total_ms,
                    "kernel_ms": kernel_ms,
                    "transfer_ms": transfer_ms,
                    "throughput_run": updates / (run_ms / 1000.0) if run_ms > 0 else 0.0,
                    "throughput_kernel": updates / (kernel_ms / 1000.0)
                    if kernel_ms > 0 else 0.0,
                }
                raw_rows.append(row)
                print(f" steps={measured_steps} exited={exited} "
                      f"completed={row['completed']} run_ms={run_ms:.3f}", flush=True)

    raw_path = RESULTS / "raw_runs.csv"
    raw_fields = list(raw_rows[0].keys())
    with raw_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=raw_fields)
        writer.writeheader()
        writer.writerows(raw_rows)

    grouped: dict[tuple[int, str, int, int], list[dict[str, object]]] = {}
    for row in raw_rows:
        key = (int(row["crowd"]), str(row["backend"]), int(row["threads"]),
               int(row["block_size"]))
        grouped.setdefault(key, []).append(row)

    summary_rows: list[dict[str, object]] = []
    for (crowd, backend, threads, block), rows in sorted(grouped.items()):
        summary_rows.append({
            "crowd": crowd,
            "backend": backend,
            "threads": threads,
            "block_size": block,
            "repetitions": len(rows),
            "steps_median": int(statistics.median(r["steps"] for r in rows)),
            "exited_median": int(statistics.median(r["exited"] for r in rows)),
            "completed_all": int(all(int(r["completed"]) == 1 for r in rows)),
            "run_ms_median": statistics.median(r["run_ms"] for r in rows),
            "total_ms_median": statistics.median(r["total_ms"] for r in rows),
            "kernel_ms_median": statistics.median(r["kernel_ms"] for r in rows),
            "transfer_ms_median": statistics.median(r["transfer_ms"] for r in rows),
            "throughput_run_median": statistics.median(
                r["throughput_run"] for r in rows),
            "throughput_kernel_median": statistics.median(
                r["throughput_kernel"] for r in rows),
        })

    summary_path = RESULTS / "summary.csv"
    with summary_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(summary_rows[0].keys()))
        writer.writeheader()
        writer.writerows(summary_rows)

    print(f"\nwrote {raw_path}")
    print(f"wrote {summary_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
