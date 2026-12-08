#!/usr/bin/env python3
"""Run the benchmark building until every pedestrian has evacuated.

Large crowds are throughput-budgeted in benchmark_building.py; this script uses
a generous step cap and stop_when_empty so the smaller benchmark crowds can be
compared on time-to-evacuate as well as throughput.
"""

from __future__ import annotations

import argparse
import csv
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILD_RELEASE = ROOT / "build-all" / "Release"
RESULTS = ROOT / "results" / "phase1_completion"
BUILDINGS = ROOT / "buildings"

SIZES = [100, 500, 1000]
THREADS = [1, 2, 4, 8]
BLOCK = 256
MAX_STEPS = 12000

CONFIG_TEXT = f"""\
steps={MAX_STEPS}
snapshot_interval=1000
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

FIELD = re.compile(r'(\w+)=("(?:[^"\\]|\\.)*"|\S+)')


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
    parser.add_argument("--sizes", type=int, nargs="+", default=SIZES)
    parser.add_argument("--threads", type=int, nargs="+", default=THREADS)
    parser.add_argument("--no-cuda", action="store_true")
    args = parser.parse_args()

    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "runs").mkdir(parents=True, exist_ok=True)
    config = RESULTS / "completion.cfg"
    config.write_text(CONFIG_TEXT, encoding="utf-8")

    rows: list[dict[str, object]] = []
    for crowd in args.sizes:
        building = BUILDINGS / f"benchmark_hall_{crowd}.building"
        if not building.exists():
            raise SystemExit(f"missing building: {building}")

        backends: list[tuple[str, int, int, Path, list[str]]] = [
            ("sequential", 1, 0,
             BUILD_RELEASE / "pcap_building_sequential.exe", []),
        ]
        for threads in args.threads:
            backends.append(
                ("openmp", threads, 0,
                 BUILD_RELEASE / "pcap_building_openmp.exe", [str(threads)])
            )
        if not args.no_cuda:
            backends.append(
                ("cuda", 1, BLOCK,
                 BUILD_RELEASE / "pcap_building_cuda.exe", [str(BLOCK)])
            )

        for backend, threads, block, executable, extra in backends:
            label = backend
            if backend == "openmp":
                label += f"_t{threads}"
            if backend == "cuda":
                label += f"_b{block}"
            prefix = RESULTS / "runs" / str(crowd) / label
            prefix.parent.mkdir(parents=True, exist_ok=True)
            print(f"  crowd={crowd} {label} ...", end="", flush=True)
            fields = run([str(executable), str(building), str(config), str(prefix)] + extra)
            steps = int(fields.get("steps", 0))
            active = int(fields.get("active", crowd))
            exited = int(fields.get("exited", crowd - active))
            total_ms = float(fields.get("total_ms", "nan"))
            if backend == "cuda":
                kernel_ms = float(fields.get("kernel_ms", "nan"))
                transfer_ms = float(fields.get("transfer_ms", "nan"))
                run_ms = float(fields.get("run_ms", total_ms))
            else:
                kernel_ms = total_ms
                transfer_ms = 0.0
                run_ms = total_ms
            rows.append({
                "crowd": crowd,
                "backend": backend,
                "threads": threads,
                "block_size": block,
                "steps_to_empty": steps,
                "exited": exited,
                "active": active,
                "completed": 1 if active == 0 else 0,
                "run_ms": run_ms,
                "total_ms": total_ms,
                "kernel_ms": kernel_ms,
                "transfer_ms": transfer_ms,
                "throughput": crowd * steps / (run_ms / 1000.0) if run_ms > 0 else 0.0,
            })
            print(f" steps={steps} exited={exited} completed={rows[-1]['completed']} "
                  f"run_ms={run_ms:.1f}", flush=True)

    path = RESULTS / "completion.csv"
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(f"\nwrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
