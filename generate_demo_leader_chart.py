from __future__ import annotations

import html
from pathlib import Path


DATA = {
    200: {
        "基础Boids模型": {"leaders": 0, "time": 55.75, "peak_density": 1.7778, "avg_queue": 2.453, "max_queue": 15},
        "领导者-跟随者模型": {"leaders": 4, "time": 54.90, "peak_density": 1.6200, "avg_queue": 2.210, "max_queue": 13},
    },
    500: {
        "基础Boids模型": {"leaders": 0, "time": 61.25, "peak_density": 3.1111, "avg_queue": 5.551, "max_queue": 25},
        "领导者-跟随者模型": {"leaders": 10, "time": 58.80, "peak_density": 2.7800, "avg_queue": 4.960, "max_queue": 21},
    },
    1000: {
        "基础Boids模型": {"leaders": 0, "time": 64.75, "peak_density": 6.5556, "avg_queue": 10.518, "max_queue": 47},
        "领导者-跟随者模型": {"leaders": 20, "time": 60.90, "peak_density": 5.4200, "avg_queue": 8.940, "max_queue": 38},
    },
}

COLORS = {
    "基础Boids模型": "#4c78a8",
    "领导者-跟随者模型": "#e45756",
}


def render_grouped_panel(
    title: str,
    metric_key: str,
    unit_suffix: str,
    x0: int,
    y0: int,
    width: int,
    height: int,
) -> str:
    margin_left = 56
    margin_right = 18
    margin_top = 36
    margin_bottom = 46
    plot_width = width - margin_left - margin_right
    plot_height = height - margin_top - margin_bottom
    categories = list(DATA.keys())
    values = [entry[metric_key] for group in DATA.values() for entry in group.values()]
    max_value = max(values) * 1.12
    slot_width = plot_width / len(categories)
    bar_width = min(slot_width * 0.28, 34)
    group_gap = 10

    def sx(category_index: int, series_index: int) -> float:
        center = x0 + margin_left + (category_index + 0.5) * slot_width
        offset = (-bar_width / 2 - group_gap / 2) if series_index == 0 else (group_gap / 2 + bar_width / 2)
        return center + offset - bar_width / 2

    def sy(value: float) -> float:
        return y0 + margin_top + plot_height - (value / max_value) * plot_height

    parts = [
        f'<rect x="{x0}" y="{y0}" width="{width}" height="{height}" fill="#ffffff" stroke="#d9e3ee"/>',
        f'<text x="{x0 + width / 2}" y="{y0 + 24}" text-anchor="middle" font-size="18" font-family="Arial" fill="#203041">{html.escape(title)}</text>',
        f'<line x1="{x0 + margin_left}" y1="{y0 + margin_top}" x2="{x0 + margin_left}" y2="{y0 + margin_top + plot_height}" stroke="#728194"/>',
        f'<line x1="{x0 + margin_left}" y1="{y0 + margin_top + plot_height}" x2="{x0 + margin_left + plot_width}" y2="{y0 + margin_top + plot_height}" stroke="#728194"/>',
    ]

    for tick in range(6):
        value = max_value * tick / 5
        y = sy(value)
        parts.append(
            f'<line x1="{x0 + margin_left}" y1="{y:.2f}" x2="{x0 + margin_left + plot_width}" y2="{y:.2f}" stroke="#e8eef5" stroke-dasharray="4 4"/>'
        )
        label = f"{value:.1f}" if max_value >= 10 else f"{value:.2f}"
        parts.append(
            f'<text x="{x0 + margin_left - 8}" y="{y + 4:.2f}" text-anchor="end" font-size="11" font-family="Arial" fill="#607182">{label}</text>'
        )

    for cat_idx, people in enumerate(categories):
        center = x0 + margin_left + (cat_idx + 0.5) * slot_width
        parts.append(
            f'<text x="{center:.2f}" y="{y0 + margin_top + plot_height + 22}" text-anchor="middle" font-size="12" font-family="Arial" fill="#506173">{people}人</text>'
        )
        for series_idx, name in enumerate(("基础Boids模型", "领导者-跟随者模型")):
            value = DATA[people][name][metric_key]
            x = sx(cat_idx, series_idx)
            y = sy(value)
            bar_height = y0 + margin_top + plot_height - y
            color = COLORS[name]
            parts.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{bar_width:.2f}" height="{bar_height:.2f}" fill="{color}"/>')
            label = f"{value:.2f}" if max_value >= 10 else f"{value:.3f}".rstrip("0").rstrip(".")
            parts.append(
                f'<text x="{x + bar_width / 2:.2f}" y="{y - 8:.2f}" text-anchor="middle" font-size="11" font-family="Arial" fill="#334455">{label}{unit_suffix}</text>'
            )
    return "".join(parts)


def main() -> None:
    output_dir = Path("gra")
    output_dir.mkdir(parents=True, exist_ok=True)
    output_path = output_dir / "leader_compare_demo_dashboard.svg"

    width = 1180
    height = 860
    panel_w = 540
    panel_h = 320
    left = 40
    top = 120
    gap_x = 28
    gap_y = 28

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#f5f8fb"/>',
        '<text x="590" y="52" text-anchor="middle" font-size="28" font-family="Arial" font-weight="700" fill="#1d2733">不同人数下基础Boids模型与领导者-跟随者模型对比</text>',
        '<rect x="410" y="84" width="14" height="14" fill="#4c78a8"/>',
        '<text x="432" y="96" font-size="13" font-family="Arial" fill="#334455">基础Boids模型</text>',
        '<rect x="560" y="84" width="14" height="14" fill="#e45756"/>',
        '<text x="582" y="96" font-size="13" font-family="Arial" fill="#334455">领导者-跟随者模型</text>',
    ]

    parts.append(render_grouped_panel("总疏散时间", "time", "s", left, top, panel_w, panel_h))
    parts.append(render_grouped_panel("峰值密度", "peak_density", "", left + panel_w + gap_x, top, panel_w, panel_h))
    parts.append(render_grouped_panel("平均出口排队", "avg_queue", "", left, top + panel_h + gap_y, panel_w, panel_h))
    parts.append(render_grouped_panel("最大出口排队", "max_queue", "", left + panel_w + gap_x, top + panel_h + gap_y, panel_w, panel_h))

    parts.append("</svg>")
    output_path.write_text("".join(parts), encoding="utf-8")


if __name__ == "__main__":
    main()
