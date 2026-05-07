from __future__ import annotations

import argparse
import csv
import html
import json
from pathlib import Path

from boids_evacuation import (
    SimulationConfig,
    export_results,
    load_grid_map,
    simulate,
    simulate_multifloor,
)


BAR_COLORS = ["#2d6cdf", "#db4f54", "#3a9c74", "#d78c2e", "#7a56c5", "#2f9fb8"]


def parse_speed_ranges(raw: str) -> list[tuple[float, float]]:
    ranges = []
    for part in raw.split(","):
        low, high = part.split(":")
        ranges.append((float(low), float(high)))
    return ranges


def parse_student_counts(raw: str) -> list[int]:
    return [int(part) for part in raw.split(",")]


def render_bar_chart(
    title: str,
    categories: list[str],
    values: list[float],
    output_path: Path,
    y_label: str,
) -> None:
    width = 980
    height = 460
    margin_left = 80
    margin_right = 20
    margin_top = 50
    margin_bottom = 80
    plot_width = width - margin_left - margin_right
    plot_height = height - margin_top - margin_bottom
    max_value = max(values, default=1.0) or 1.0
    slot_width = plot_width / max(1, len(values))
    bar_width = min(slot_width * 0.34, 88)

    def scale_y(value: float) -> float:
        return margin_top + plot_height - (value / max_value) * plot_height

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<text x="{width / 2}" y="30" text-anchor="middle" font-size="20" font-family="Arial" fill="#203041">{html.escape(title)}</text>',
        f'<line x1="{margin_left}" y1="{margin_top}" x2="{margin_left}" y2="{margin_top + plot_height}" stroke="#5d6b7a"/>',
        f'<line x1="{margin_left}" y1="{margin_top + plot_height}" x2="{margin_left + plot_width}" y2="{margin_top + plot_height}" stroke="#5d6b7a"/>',
        f'<text x="20" y="{height / 2}" transform="rotate(-90, 20, {height / 2})" text-anchor="middle" font-size="14" font-family="Arial" fill="#415263">{html.escape(y_label)}</text>',
    ]
    for tick in range(6):
        value = max_value * tick / 5
        y = scale_y(value)
        parts.append(f'<line x1="{margin_left}" y1="{y}" x2="{margin_left + plot_width}" y2="{y}" stroke="#dbe3ec" stroke-dasharray="3 3"/>')
        parts.append(f'<text x="{margin_left - 10}" y="{y + 4}" text-anchor="end" font-size="12" font-family="Arial" fill="#607182">{value:.2f}</text>')

    for idx, (category, value) in enumerate(zip(categories, values)):
        center_x = margin_left + (idx + 0.5) * (plot_width / max(1, len(values)))
        x = center_x - bar_width / 2
        y = scale_y(value)
        height_value = margin_top + plot_height - y
        color = BAR_COLORS[idx % len(BAR_COLORS)]
        parts.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{bar_width:.2f}" height="{height_value:.2f}" fill="{color}" rx="8"/>')
        parts.append(f'<text x="{center_x:.2f}" y="{y - 8:.2f}" text-anchor="middle" font-size="12" font-family="Arial" fill="#334455">{value:.2f}</text>')
        parts.append(f'<text x="{center_x:.2f}" y="{margin_top + plot_height + 20}" text-anchor="middle" font-size="11" font-family="Arial" fill="#506173">{html.escape(category)}</text>')
    parts.append("</svg>")
    output_path.write_text("".join(parts), encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Batch comparison for Boids evacuation scenarios.")
    parser.add_argument("--floor", default="both")
    parser.add_argument("--students-list", default="60,100,140", help="Comma separated student counts")
    parser.add_argument(
        "--speed-ranges",
        default="0.9:1.3,0.9:1.5,1.1:1.8",
        help="Comma separated min:max speed ranges",
    )
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output-dir", default="scenario_outputs")
    args = parser.parse_args()

    student_counts = parse_student_counts(args.students_list)
    speed_ranges = parse_speed_ranges(args.speed_ranges)
    if len(student_counts) != len(speed_ranges):
        raise ValueError("students-list and speed-ranges must have the same length.")

    base_dir = Path(args.output_dir)
    base_dir.mkdir(parents=True, exist_ok=True)
    grid = None
    grids = None
    if args.floor == "both":
        grids = {"floor_1": load_grid_map("floor_1"), "floor_2": load_grid_map("floor_2")}
    else:
        grid = load_grid_map(args.floor)
    summaries = []

    for index, (students, speed_range) in enumerate(zip(student_counts, speed_ranges), start=1):
        scenario_name = f"s{index}_n{students}_{speed_range[0]:.1f}-{speed_range[1]:.1f}"
        scenario_dir = base_dir / scenario_name
        cfg = SimulationConfig(
            floor_name=args.floor,
            student_count=students,
            min_speed=speed_range[0],
            max_speed=speed_range[1],
            seed=args.seed + index,
        )
        result = simulate_multifloor(grids, cfg) if grids else simulate(grid, cfg)
        export_results(result, scenario_dir)
        avg_queue = sum(item["avg_queue"] for item in result["summary"]["exit_summary"]) / max(
            1, len(result["summary"]["exit_summary"])
        )
        max_queue = max(item["max_queue"] for item in result["summary"]["exit_summary"])
        summaries.append(
            {
                "scenario": scenario_name,
                "students": students,
                "min_speed": speed_range[0],
                "max_speed": speed_range[1],
                "total_time_seconds": result["summary"]["total_time_seconds"],
                "peak_density": result["summary"]["peak_density"],
                "avg_speed": result["summary"]["avg_speed"],
                "avg_exit_queue": round(avg_queue, 3),
                "max_exit_queue": max_queue,
                "evacuation_rate": result["summary"]["evacuation_rate"],
            }
        )

    summary_csv = base_dir / "scenario_summary.csv"
    with summary_csv.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(summaries[0].keys()))
        writer.writeheader()
        writer.writerows(summaries)

    (base_dir / "scenario_summary.json").write_text(
        json.dumps(summaries, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    categories = [item["scenario"] for item in summaries]
    render_bar_chart(
        "Scenario Comparison - Evacuation Time",
        categories,
        [item["total_time_seconds"] for item in summaries],
        base_dir / "compare_time.svg",
        "Seconds",
    )
    render_bar_chart(
        "Scenario Comparison - Peak Density",
        categories,
        [item["peak_density"] for item in summaries],
        base_dir / "compare_density.svg",
        "Students / Cell",
    )
    render_bar_chart(
        "Scenario Comparison - Average Exit Queue",
        categories,
        [item["avg_exit_queue"] for item in summaries],
        base_dir / "compare_queue.svg",
        "Students",
    )
    render_bar_chart(
        "Scenario Comparison - Average Speed",
        categories,
        [item["avg_speed"] for item in summaries],
        base_dir / "compare_speed.svg",
        "Cells / s",
    )
    print(f"Scenario analysis written to: {base_dir.resolve()}")


if __name__ == "__main__":
    main()
