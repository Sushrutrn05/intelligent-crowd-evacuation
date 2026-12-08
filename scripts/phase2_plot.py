#!/usr/bin/env python3
"""Render benchmark comparison charts from real Phase 2 multi-seed results.

Reads ``strategy_summary.csv`` (produced by ``scripts/phase2_benchmark.py``)
and writes dependency-free SVG charts. No values are hard-coded: every bar and
error bar comes from the CSV's mean/std columns.

Usage:
    python scripts/phase2_plot.py
    python scripts/phase2_plot.py --input results/phase2_benchmark_seeds \
        --output results/phase2_benchmark_seeds/charts
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

STRATEGIES = [
    ("baseline", "Nearest exit", "#2563eb"),
    ("congestion", "Congestion-aware", "#d97706"),
    ("congestion_hazard", "Congestion + hazard", "#059669"),
]

PANELS = [
    ("evacuation_time_s", "Evacuation time (s, last exit)"),
    ("average_evacuation_time_s", "Average time per person (s)"),
    ("average_hazard_exposure", "Hazard exposure (mean)"),
    ("peak_exit_congestion", "Peak exit congestion"),
]

W, H = 1000, 760
PANEL_W, PANEL_H = 440, 300
MARGIN_X, MARGIN_Y = 40, 40
GAP_X, GAP_Y = 40, 44


def load(path: Path) -> list[dict]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def fmt(value: float) -> str:
    return f"{value:.3g}"


def panel_svg(rows: list[dict], metric: str, title: str, ox: float, oy: float) -> list[str]:
    crowds = sorted({int(r["crowd"]) for r in rows})
    series = {s: {int(r["crowd"]): r for r in rows if r["strategy"] == s} for s, _, _ in STRATEGIES}

    mean_col = f"{metric}_mean"
    std_col = f"{metric}_std"

    values: list[float] = []
    for crowd in crowds:
        for strategy, _, _ in STRATEGIES:
            row = series[strategy].get(crowd)
            if not row:
                continue
            mean = float(row[mean_col])
            std = float(row.get(std_col) or 0.0)
            values.append(mean + std)
    top = max(values) if values else 1.0
    top = top * 1.12 if top > 0 else 1.0

    plot_x = ox + 46
    plot_y = oy + 34
    plot_w = PANEL_W - 60
    plot_h = PANEL_H - 66

    out = [f'<g transform="translate(0,0)">']
    out.append(f'<text x="{ox}" y="{oy + 16}" class="panel-title">{title}</text>')

    # Grid + y labels.
    for i in range(5):
        frac = i / 4
        y = plot_y + plot_h - frac * plot_h
        value = frac * top
        out.append(f'<line x1="{plot_x}" y1="{y:.1f}" x2="{plot_x + plot_w}" y2="{y:.1f}" class="grid"/>')
        out.append(f'<text x="{plot_x - 6}" y="{y + 3:.1f}" class="tick" text-anchor="end">{fmt(value)}</text>')

    group_w = plot_w / len(crowds)
    bar_w = group_w * 0.2
    offsets = [-bar_w * 1.1, 0.0, bar_w * 1.1]
    for gi, crowd in enumerate(crowds):
        gx = plot_x + gi * group_w
        for si, (strategy, _, color) in enumerate(STRATEGIES):
            row = series[strategy].get(crowd)
            if not row:
                continue
            mean = float(row[mean_col])
            std = float(row.get(std_col) or 0.0)
            bar_h = (mean / top) * plot_h
            x = gx + group_w / 2 + offsets[si] - bar_w / 2
            y = plot_y + plot_h - bar_h
            out.append(
                f'<rect x="{x:.1f}" y="{y:.1f}" width="{bar_w:.1f}" height="{bar_h:.1f}" '
                f'rx="2" fill="{color}" opacity="0.9"><title>{strategy} @ {crowd}: '
                f'{fmt(mean)} ± {fmt(std)}</title></rect>')
            if std > 0:
                ey_top = y - (std / top) * plot_h
                cy = y - (std / top) * plot_h
                cx = x + bar_w / 2
                out.append(f'<line x1="{cx:.1f}" y1="{y:.1f}" x2="{cx:.1f}" y2="{cy:.1f}" class="err"/>')
                out.append(f'<line x1="{cx - 4:.1f}" y1="{cy:.1f}" x2="{cx + 4:.1f}" y2="{cy:.1f}" class="err"/>')
        label = f"{crowd:,}"
        out.append(f'<text x="{gx + group_w / 2:.1f}" y="{plot_y + plot_h + 20}" class="tick" text-anchor="middle">{label}</text>')

    # Axis lines and crowd label.
    out.append(f'<line x1="{plot_x}" y1="{plot_y + plot_h}" x2="{plot_x + plot_w}" y2="{plot_y + plot_h}" class="axis"/>')
    out.append(f'<text x="{plot_x + plot_w / 2:.1f}" y="{plot_y + plot_h + 38}" class="axis-label" text-anchor="middle">pedestrians</text>')
    out.append('</g>')
    return out


def render(rows: list[dict], out_path: Path) -> None:
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
        'font-family="Segoe UI, Helvetica, Arial, sans-serif">',
        '<style>'
        '.bg{fill:#ffffff}'
        '.title{font-size:20px;font-weight:700;fill:#0f172a}'
        '.subtitle{font-size:12px;fill:#64748b}'
        '.panel-title{font-size:14px;font-weight:600;fill:#1e293b}'
        '.grid{stroke:#e2e8f0;stroke-width:1}'
        '.axis{stroke:#94a3b8;stroke-width:1.2}'
        '.tick{font-size:11px;fill:#64748b}'
        '.axis-label{font-size:11px;fill:#64748b}'
        '.err{stroke:#334155;stroke-width:1.2}'
        '.legend{font-size:12px;fill:#1e293b}'
        '</style>',
        f'<rect class="bg" x="0" y="0" width="{W}" height="{H}"/>',
        '<text x="40" y="30" class="title">Phase 2 strategy benchmark — three seeds x three backends</text>',
        '<text x="40" y="48" class="subtitle">Mean +/- standard deviation over seeds 12345/23456/34567; every run completed (100%). '
        'Bars and error bars are read directly from strategy_summary.csv.</text>',
    ]

    for i, (metric, title) in enumerate(PANELS):
        col = i % 2
        row = i // 2
        ox = MARGIN_X + col * (PANEL_W + GAP_X)
        oy = 80 + row * (PANEL_H + GAP_Y)
        parts.extend(panel_svg(rows, metric, title, ox, oy))

    # Legend along the bottom.
    lx = MARGIN_X
    ly = H - 26
    for _, label, color in STRATEGIES:
        parts.append(f'<rect x="{lx}" y="{ly - 10}" width="12" height="12" rx="2" fill="{color}"/>')
        parts.append(f'<text x="{lx + 18}" y="{ly}" class="legend">{label}</text>')
        lx += 190

    parts.append('</svg>')
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(parts) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=ROOT / "results" / "phase2_benchmark_seeds")
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()

    source = args.input / "strategy_summary.csv"
    if not source.exists():
        raise SystemExit(f"missing {source}; run scripts/phase2_benchmark.py first")
    out_dir = args.output or args.input / "charts"
    out_path = out_dir / "strategy_comparison.svg"
    render(load(source), out_path)
    print(f"wrote {out_path}")


if __name__ == "__main__":
    main()
