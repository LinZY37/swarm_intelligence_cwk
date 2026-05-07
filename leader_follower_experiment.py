from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from boids_evacuation import SimulationConfig, export_results, load_grid_map, simulate, simulate_multifloor
from scenario_analysis import render_bar_chart


def summarize_result(label: str, result: dict) -> dict[str, float | str]:
    summary = result["summary"]
    avg_exit_queue = sum(item["avg_queue"] for item in summary["exit_summary"]) / max(1, len(summary["exit_summary"]))
    max_exit_queue = max(item["max_queue"] for item in summary["exit_summary"])
    return {
        "mode": label,
        "student_count": summary["student_count"],
        "leader_count": summary.get("leader_count", 0),
        "total_time_seconds": summary["total_time_seconds"],
        "avg_speed": summary["avg_speed"],
        "avg_density": summary["avg_density"],
        "peak_density": summary["peak_density"],
        "avg_exit_queue": round(avg_exit_queue, 3),
        "max_exit_queue": max_exit_queue,
        "evacuation_rate": summary["evacuation_rate"],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Compare baseline Boids and leader-follower evacuation experiments.")
    parser.add_argument("--floor", default="both")
    parser.add_argument("--students", type=int, default=200)
    parser.add_argument("--min-speed", type=float, default=0.9)
    parser.add_argument("--max-speed", type=float, default=1.5)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--leader-ratio", type=float, default=0.08)
    parser.add_argument("--leader-radius", type=float, default=6.0)
    parser.add_argument("--leader-weight", type=float, default=1.55)
    parser.add_argument("--output-dir", default="leader_compare")
    args = parser.parse_args()

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    base_cfg = SimulationConfig(
        floor_name=args.floor,
        student_count=args.students,
        min_speed=args.min_speed,
        max_speed=args.max_speed,
        seed=args.seed,
    )
    leader_cfg = SimulationConfig(
        floor_name=args.floor,
        student_count=args.students,
        min_speed=args.min_speed,
        max_speed=args.max_speed,
        seed=args.seed,
        leader_ratio=max(0.0, min(1.0, args.leader_ratio)),
        leader_radius=max(0.0, args.leader_radius),
        leader_weight=max(0.0, args.leader_weight),
    )

    grid = None
    grids = None
    if args.floor == "both":
        grids = {"floor_1": load_grid_map("floor_1"), "floor_2": load_grid_map("floor_2")}
    else:
        grid = load_grid_map(args.floor)

    baseline_result = simulate_multifloor(grids, base_cfg) if grids else simulate(grid, base_cfg)
    leader_result = simulate_multifloor(grids, leader_cfg) if grids else simulate(grid, leader_cfg)

    export_results(baseline_result, out_dir / "baseline")
    export_results(leader_result, out_dir / "leader_follower")

    summary_rows = [
        summarize_result("baseline", baseline_result),
        summarize_result("leader_follower", leader_result),
    ]
    with (out_dir / "comparison_summary.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(summary_rows[0].keys()))
        writer.writeheader()
        writer.writerows(summary_rows)
    (out_dir / "comparison_summary.json").write_text(
        json.dumps(summary_rows, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    categories = [row["mode"] for row in summary_rows]
    render_bar_chart(
        "Leader-Follower Comparison - Evacuation Time",
        categories,
        [float(row["total_time_seconds"]) for row in summary_rows],
        out_dir / "compare_time.svg",
        "Seconds",
    )
    render_bar_chart(
        "Leader-Follower Comparison - Peak Density",
        categories,
        [float(row["peak_density"]) for row in summary_rows],
        out_dir / "compare_density.svg",
        "Students / Cell",
    )
    render_bar_chart(
        "Leader-Follower Comparison - Average Exit Queue",
        categories,
        [float(row["avg_exit_queue"]) for row in summary_rows],
        out_dir / "compare_queue.svg",
        "Students",
    )
    render_bar_chart(
        "Leader-Follower Comparison - Average Speed",
        categories,
        [float(row["avg_speed"]) for row in summary_rows],
        out_dir / "compare_speed.svg",
        "Cells / s",
    )
    print(f"Leader-follower comparison written to: {out_dir.resolve()}")


if __name__ == "__main__":
    main()
