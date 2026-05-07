from __future__ import annotations

import argparse
import csv
import html
import json
import math
import random
import statistics
from collections import Counter, deque
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import map as campus_map


PASSABLE_TILES = {".", "T", "E"}
OBSTACLE_TILES = {"#", "B", "K"}
TILE_COLORS = {
    "#": "#38424f",
    ".": "#f4f7fb",
    "B": "#9a6b39",
    "T": "#6d8cff",
    "E": "#3fbf7f",
    "K": "#f2c572",
}


def mean_value(values: list[float]) -> float:
    return statistics.mean(values) if values else 0.0


@dataclass
class Student:
    student_id: int
    floor_name: str
    is_leader: bool
    x: float
    y: float
    vx: float
    vy: float
    base_speed: float
    evacuated: bool = False
    evacuated_time: float | None = None
    exit_index: int | None = None
    stair_transfers: int = 0


@dataclass
class SimulationConfig:
    floor_name: str
    student_count: int
    min_speed: float
    max_speed: float
    neighbor_radius: float = 2.6
    separation_distance: float = 0.9
    obstacle_radius: float = 1.5
    exit_queue_radius: float = 2.0
    dt: float = 0.25
    max_steps: int = 1200
    frame_interval: int = 4
    seed: int = 42
    alignment_weight: float = 0.25
    cohesion_weight: float = 0.1
    separation_weight: float = 1.2
    exit_weight: float = 2.8
    obstacle_weight: float = 2.1
    inertia_weight: float = 0.15
    leader_ratio: float = 0.0
    leader_radius: float = 5.5
    leader_weight: float = 1.35
    leader_speed_boost: float = 1.1


class GridMap:
    def __init__(self, name: str, rows: list[str]) -> None:
        self.name = name
        self.height = len(rows)
        self.width = max((len(row) for row in rows), default=0)
        self.rows = [row.ljust(self.width, "#") for row in rows]
        self.walkable_cells = [
            (x, y)
            for y, row in enumerate(self.rows)
            for x, tile in enumerate(row)
            if tile in PASSABLE_TILES
        ]
        self.spawn_cells = [
            (x, y)
            for x, y in self.walkable_cells
            if self.tile_at(x, y) == "."
        ]
        self.exit_cells = [
            (x, y)
            for y, row in enumerate(self.rows)
            for x, tile in enumerate(row)
            if tile == "E"
        ]
        self.exit_groups = self._build_exit_groups()
        self.stair_cells = [
            (x, y)
            for y, row in enumerate(self.rows)
            for x, tile in enumerate(row)
            if tile == "T"
        ]
        self.obstacle_cells = [
            (x, y)
            for y, row in enumerate(self.rows)
            for x, tile in enumerate(row)
            if tile in OBSTACLE_TILES
        ]
        self.distance_field = self._build_distance_field(self.exit_cells)
        self.stair_distance_field = self._build_distance_field(self.stair_cells)

    def tile_at(self, x: int, y: int) -> str:
        return self.rows[y][x]

    def in_bounds(self, x: int, y: int) -> bool:
        return 0 <= x < self.width and 0 <= y < self.height

    def is_walkable(self, x: int, y: int) -> bool:
        return self.in_bounds(x, y) and self.tile_at(x, y) in PASSABLE_TILES

    def nearest_exit_index(self, x: float, y: float) -> int:
        return self.nearest_goal_index(x, y, self.exit_cells)

    def nearest_exit_group_index(self, x: float, y: float) -> int:
        best_idx = 0
        best_dist = float("inf")
        for idx, group in enumerate(self.exit_groups):
            dist = min(math.hypot(x - (gx + 0.5), y - (gy + 0.5)) for gx, gy in group)
            if dist < best_dist:
                best_idx = idx
                best_dist = dist
        return best_idx

    def exit_group_center(self, group_index: int) -> tuple[float, float]:
        group = self.exit_groups[group_index]
        avg_x = sum(x + 0.5 for x, _ in group) / len(group)
        avg_y = sum(y + 0.5 for _, y in group) / len(group)
        return avg_x, avg_y

    def nearest_goal_index(self, x: float, y: float, goal_cells: list[tuple[int, int]]) -> int:
        best_idx = 0
        best_dist = float("inf")
        for idx, (gx, gy) in enumerate(goal_cells):
            dist = math.hypot(x - (gx + 0.5), y - (gy + 0.5))
            if dist < best_dist:
                best_idx = idx
                best_dist = dist
        return best_idx

    def desired_exit_vector(self, x: float, y: float) -> tuple[float, float]:
        return self.desired_goal_vector(x, y, self.exit_cells, self.distance_field)

    def desired_goal_vector(
        self,
        x: float,
        y: float,
        goal_cells: list[tuple[int, int]],
        distance_field: dict[tuple[int, int], int],
    ) -> tuple[float, float]:
        gx = min(max(int(x), 0), self.width - 1)
        gy = min(max(int(y), 0), self.height - 1)
        current = distance_field.get((gx, gy), float("inf"))
        if math.isinf(current):
            target = goal_cells[self.nearest_goal_index(x, y, goal_cells)]
            return normalize((target[0] + 0.5 - x, target[1] + 0.5 - y))

        best = (gx, gy)
        best_score = current
        for nx, ny in iter_neighbors(gx, gy):
            if not self.is_walkable(nx, ny):
                continue
            score = distance_field.get((nx, ny), float("inf"))
            if score < best_score:
                best = (nx, ny)
                best_score = score
        if best == (gx, gy):
            goal_cell = goal_cells[self.nearest_goal_index(x, y, goal_cells)]
            return normalize((goal_cell[0] + 0.5 - x, goal_cell[1] + 0.5 - y))
        return normalize((best[0] + 0.5 - x, best[1] + 0.5 - y))

    def _build_distance_field(self, goals: list[tuple[int, int]]) -> dict[tuple[int, int], int]:
        distances: dict[tuple[int, int], int] = {}
        queue: deque[tuple[int, int]] = deque()
        for cell in goals:
            distances[cell] = 0
            queue.append(cell)

        while queue:
            x, y = queue.popleft()
            for nx, ny in iter_neighbors(x, y):
                if not self.is_walkable(nx, ny):
                    continue
                if (nx, ny) in distances:
                    continue
                distances[(nx, ny)] = distances[(x, y)] + 1
                queue.append((nx, ny))
        return distances

    def _build_exit_groups(self) -> list[list[tuple[int, int]]]:
        remaining = set(self.exit_cells)
        groups: list[list[tuple[int, int]]] = []
        while remaining:
            start = remaining.pop()
            stack = [start]
            group = [start]
            while stack:
                x, y = stack.pop()
                for nx, ny in iter_neighbors(x, y):
                    if (nx, ny) in remaining:
                        remaining.remove((nx, ny))
                        stack.append((nx, ny))
                        group.append((nx, ny))
            groups.append(sorted(group))
        groups.sort(key=lambda group: (min(y for _, y in group), min(x for x, _ in group)))
        return groups


def iter_neighbors(x: int, y: int) -> Iterable[tuple[int, int]]:
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        yield x + dx, y + dy


def normalize(vector: tuple[float, float]) -> tuple[float, float]:
    x, y = vector
    length = math.hypot(x, y)
    if length == 0:
        return 0.0, 0.0
    return x / length, y / length


def clamp_speed(vx: float, vy: float, target_speed: float) -> tuple[float, float]:
    length = math.hypot(vx, vy)
    if length == 0:
        return target_speed, 0.0
    scale = target_speed / length
    return vx * scale, vy * scale


def star_points(cx: float, cy: float, outer_radius: float, inner_radius: float, spikes: int = 5) -> str:
    points = []
    for index in range(spikes * 2):
        angle = -math.pi / 2 + index * math.pi / spikes
        radius = outer_radius if index % 2 == 0 else inner_radius
        px = cx + math.cos(angle) * radius
        py = cy + math.sin(angle) * radius
        points.append(f"{px:.2f},{py:.2f}")
    return " ".join(points)


def find_best_walkable_target(
    grid: GridMap,
    x: float,
    y: float,
    desired: tuple[float, float],
) -> tuple[float, float]:
    cx = min(max(int(x), 0), grid.width - 1)
    cy = min(max(int(y), 0), grid.height - 1)
    desired_x, desired_y = desired
    best_cell = (cx, cy)
    best_score = (
        grid.distance_field.get((cx, cy), float("inf")),
        math.hypot((cx + 0.5) - desired_x, (cy + 0.5) - desired_y),
    )
    for nx in range(max(0, cx - 1), min(grid.width, cx + 2)):
        for ny in range(max(0, cy - 1), min(grid.height, cy + 2)):
            if not grid.is_walkable(nx, ny):
                continue
            score = (
                grid.distance_field.get((nx, ny), float("inf")),
                math.hypot((nx + 0.5) - desired_x, (ny + 0.5) - desired_y),
            )
            if score < best_score:
                best_cell = (nx, ny)
                best_score = score
    return best_cell[0] + 0.5, best_cell[1] + 0.5


def parse_exit_positions(raw_values: list[str]) -> list[tuple[int, int]]:
    exits = []
    for raw in raw_values:
        col, row = raw.split(",")
        exits.append((int(col), int(row)))
    return exits


def load_grid_map(floor_name: str, override_exits: list[tuple[int, int]] | None = None) -> GridMap:
    rows = getattr(campus_map, floor_name)
    grid = GridMap(floor_name, rows)
    if override_exits:
        exit_set = set(override_exits)
        if not all(grid.in_bounds(x, y) for x, y in exit_set):
            raise ValueError("Custom exits contain coordinates outside the map.")
        patched_rows = []
        for y, row in enumerate(rows):
            chars = list(row)
            for x in range(grid.width):
                if (x, y) in exit_set:
                    chars[x] = "E"
            patched_rows.append("".join(chars))
        grid = GridMap(floor_name, patched_rows)
    if not grid.exit_cells:
        raise ValueError("No exits found in the selected map.")
    if not grid.spawn_cells:
        raise ValueError("No spawnable cells found in the selected map.")
    return grid


def initialize_students(
    grid: GridMap,
    cfg: SimulationConfig,
    *,
    floor_name: str | None = None,
    student_count: int | None = None,
    start_id: int = 0,
    rng: random.Random | None = None,
) -> list[Student]:
    rng = rng or random.Random(cfg.seed)
    student_count = student_count if student_count is not None else cfg.student_count
    floor_name = floor_name or grid.name
    if student_count > len(grid.spawn_cells):
        raise ValueError(
            f"student_count={student_count} exceeds spawnable cells={len(grid.spawn_cells)}"
        )
    chosen_cells = rng.sample(grid.spawn_cells, student_count)
    leader_count = min(student_count, max(0, int(round(student_count * cfg.leader_ratio))))
    leader_indices = set(rng.sample(range(student_count), leader_count)) if leader_count else set()
    students: list[Student] = []
    for offset, (x, y) in enumerate(chosen_cells):
        angle = rng.uniform(0, 2 * math.pi)
        base_speed = rng.uniform(cfg.min_speed, cfg.max_speed)
        is_leader = offset in leader_indices
        if is_leader:
            base_speed *= cfg.leader_speed_boost
        vx = math.cos(angle) * base_speed * 0.3
        vy = math.sin(angle) * base_speed * 0.3
        students.append(
            Student(
                student_id=start_id + offset,
                floor_name=floor_name,
                is_leader=is_leader,
                x=x + rng.uniform(0.2, 0.8),
                y=y + rng.uniform(0.2, 0.8),
                vx=vx,
                vy=vy,
                base_speed=base_speed,
            )
        )
    return students


def choose_next_target(
    grid: GridMap,
    student: Student,
    neighbors: list[Student],
    leaders: list[Student],
    cfg: SimulationConfig,
    goal_cells: list[tuple[int, int]],
    distance_field: dict[tuple[int, int], int],
) -> tuple[float, float, float, float, int, int]:
    sep_x = sep_y = 0.0
    ali_x = ali_y = 0.0
    coh_x = coh_y = 0.0
    if neighbors:
        avg_x = sum(other.x for other in neighbors) / len(neighbors)
        avg_y = sum(other.y for other in neighbors) / len(neighbors)
        avg_vx = sum(other.vx for other in neighbors) / len(neighbors)
        avg_vy = sum(other.vy for other in neighbors) / len(neighbors)
        coh_x, coh_y = normalize((avg_x - student.x, avg_y - student.y))
        ali_x, ali_y = normalize((avg_vx, avg_vy))
        for other in neighbors:
            dx = student.x - other.x
            dy = student.y - other.y
            dist = math.hypot(dx, dy)
            if 0 < dist < cfg.separation_distance:
                force = (cfg.separation_distance - dist) / cfg.separation_distance
                sep_x += (dx / dist) * force
                sep_y += (dy / dist) * force
    sep_x, sep_y = normalize((sep_x, sep_y))
    leader_x = leader_y = 0.0
    if leaders and not student.is_leader:
        nearest = min(
            leaders,
            key=lambda leader: math.hypot(student.x - leader.x, student.y - leader.y),
        )
        leader_x, leader_y = normalize((nearest.vx, nearest.vy))
        if leader_x == 0.0 and leader_y == 0.0:
            leader_x, leader_y = normalize((nearest.x - student.x, nearest.y - student.y))

    goal_x, goal_y = grid.desired_goal_vector(student.x, student.y, goal_cells, distance_field)
    obs_x = obs_y = 0.0
    for ox in range(max(0, int(student.x - cfg.obstacle_radius) - 1), min(grid.width, int(student.x + cfg.obstacle_radius) + 2)):
        for oy in range(max(0, int(student.y - cfg.obstacle_radius) - 1), min(grid.height, int(student.y + cfg.obstacle_radius) + 2)):
            if grid.tile_at(ox, oy) not in OBSTACLE_TILES:
                continue
            dx = student.x - (ox + 0.5)
            dy = student.y - (oy + 0.5)
            dist = math.hypot(dx, dy)
            if 0 < dist <= cfg.obstacle_radius:
                force = (cfg.obstacle_radius - dist) / cfg.obstacle_radius
                obs_x += (dx / dist) * force
                obs_y += (dy / dist) * force
    obs_x, obs_y = normalize((obs_x, obs_y))

    desired_vx = (
        student.vx * cfg.inertia_weight
        + sep_x * cfg.separation_weight
        + ali_x * cfg.alignment_weight
        + coh_x * cfg.cohesion_weight
        + goal_x * cfg.exit_weight
        + leader_x * cfg.leader_weight
        + obs_x * cfg.obstacle_weight
    )
    desired_vy = (
        student.vy * cfg.inertia_weight
        + sep_y * cfg.separation_weight
        + ali_y * cfg.alignment_weight
        + coh_y * cfg.cohesion_weight
        + goal_y * cfg.exit_weight
        + leader_y * cfg.leader_weight
        + obs_y * cfg.obstacle_weight
    )
    next_vx, next_vy = clamp_speed(desired_vx, desired_vy, student.base_speed)

    next_x = student.x + next_vx * cfg.dt
    next_y = student.y + next_vy * cfg.dt
    desired_anchor = (next_x, next_y)
    grid_x = min(max(int(next_x), 0), grid.width - 1)
    grid_y = min(max(int(next_y), 0), grid.height - 1)
    if not grid.is_walkable(grid_x, grid_y):
        target_x, target_y = find_best_walkable_target(grid, student.x, student.y, desired_anchor)
        dir_x, dir_y = normalize((target_x - student.x, target_y - student.y))
        next_x = student.x + dir_x * student.base_speed * cfg.dt
        next_y = student.y + dir_y * student.base_speed * cfg.dt
        grid_x = min(max(int(next_x), 0), grid.width - 1)
        grid_y = min(max(int(next_y), 0), grid.height - 1)
        if not grid.is_walkable(grid_x, grid_y):
            next_x = student.x
            next_y = student.y
            next_vx, next_vy = normalize((goal_x + obs_x * 0.3, goal_y + obs_y * 0.3))
            next_vx *= student.base_speed * 0.25
            next_vy *= student.base_speed * 0.25

    next_x = min(max(next_x, 0.05), grid.width - 0.05)
    next_y = min(max(next_y, 0.05), grid.height - 0.05)
    grid_x = min(max(int(next_x), 0), grid.width - 1)
    grid_y = min(max(int(next_y), 0), grid.height - 1)
    return next_x, next_y, next_vx, next_vy, grid_x, grid_y


def simulate(grid: GridMap, cfg: SimulationConfig) -> dict:
    students = initialize_students(grid, cfg)
    heatmap = Counter()
    frames: list[dict] = []
    times: list[float] = []
    evacuated_counts: list[int] = []
    active_counts: list[int] = []
    avg_speeds: list[float] = []
    avg_densities: list[float] = []
    peak_densities: list[float] = []
    exit_queue_series = {idx: [] for idx in range(len(grid.exit_groups))}
    exit_flow_series = {idx: [] for idx in range(len(grid.exit_groups))}
    evacuated_per_exit = Counter()
    leader_count = sum(1 for student in students if student.is_leader)

    for step in range(cfg.max_steps):
        current_time = step * cfg.dt
        active_students = [student for student in students if not student.evacuated]
        if not active_students:
            break

        queue_counts = Counter()
        previous_active = len(active_students)
        cell_occupancy = Counter((int(student.x), int(student.y)) for student in active_students)
        window_occupancy = Counter()
        for (cx, cy), count in cell_occupancy.items():
            for wx in range(max(0, cx - 1), min(grid.width, cx + 2)):
                for wy in range(max(0, cy - 1), min(grid.height, cy + 2)):
                    if grid.is_walkable(wx, wy):
                        window_occupancy[(wx, wy)] += count

        updated_positions: list[tuple[float, float, float, float]] = []
        for student in active_students:
            neighbors = [
                other
                for other in active_students
                if other.student_id != student.student_id
                and math.hypot(student.x - other.x, student.y - other.y) <= cfg.neighbor_radius
            ]
            leaders = [
                other
                for other in active_students
                if other.is_leader
                and other.student_id != student.student_id
                and math.hypot(student.x - other.x, student.y - other.y) <= cfg.leader_radius
            ]
            next_x, next_y, next_vx, next_vy, grid_x, grid_y = choose_next_target(
                grid,
                student,
                neighbors,
                leaders,
                cfg,
                grid.exit_cells,
                grid.distance_field,
            )
            exit_idx = grid.nearest_exit_index(next_x, next_y)
            exit_group_idx = grid.nearest_exit_group_index(next_x, next_y)
            exit_cell = grid.exit_cells[exit_idx]
            if (grid_x, grid_y) == exit_cell or math.hypot(next_x - (exit_cell[0] + 0.5), next_y - (exit_cell[1] + 0.5)) <= 0.72:
                student.evacuated = True
                student.evacuated_time = current_time + cfg.dt
                student.exit_index = exit_group_idx
                evacuated_per_exit[exit_group_idx] += 1
            else:
                updated_positions.append((student.student_id, next_x, next_y, next_vx, next_vy))
                for idx, group in enumerate(grid.exit_groups):
                    if min(math.hypot(next_x - (gx + 0.5), next_y - (gy + 0.5)) for gx, gy in group) <= cfg.exit_queue_radius:
                        queue_counts[idx] += 1
                heatmap[(int(next_x), int(next_y))] += 1

        for student_id, x, y, vx, vy in updated_positions:
            target = students[student_id]
            target.x = x
            target.y = y
            target.vx = vx
            target.vy = vy

        evacuated_now = previous_active - len(updated_positions)
        times.append(current_time + cfg.dt)
        evacuated_counts.append(sum(1 for student in students if student.evacuated))
        active_counts.append(len(updated_positions))
        speed_samples = [math.hypot(student.vx, student.vy) for student in students if not student.evacuated]
        avg_speeds.append(sum(speed_samples) / len(speed_samples) if speed_samples else 0.0)
        avg_densities.append(len(updated_positions) / len(grid.walkable_cells))
        peak_densities.append(max(window_occupancy.values(), default=0) / 9.0)
        for idx in range(len(grid.exit_groups)):
            exit_queue_series[idx].append(queue_counts[idx])
            exit_flow_series[idx].append(evacuated_per_exit[idx])

        if step % cfg.frame_interval == 0 or evacuated_now:
            frames.append(
                {
                    "time": round(current_time + cfg.dt, 2),
                    "active_students": [
                        {
                            "x": round(student.x, 3),
                            "y": round(student.y, 3),
                            "speed": round(math.hypot(student.vx, student.vy), 3),
                            "is_leader": student.is_leader,
                        }
                        for student in students
                        if not student.evacuated
                    ],
                    "evacuated": evacuated_counts[-1],
                    "avg_speed": round(avg_speeds[-1], 3),
                }
            )

    total_time = max((student.evacuated_time or 0.0) for student in students)
    evacuation_rate = sum(1 for student in students if student.evacuated) / len(students)
    per_exit_summary = []
    for idx, exit_group in enumerate(grid.exit_groups):
        queues = exit_queue_series[idx]
        center_x, center_y = grid.exit_group_center(idx)
        per_exit_summary.append(
            {
                "exit_index": idx,
                "position": {"x": round(center_x, 2), "y": round(center_y, 2)},
                "cells": [{"x": x, "y": y} for x, y in exit_group],
                "evacuated_count": evacuated_per_exit[idx],
                "max_queue": max(queues, default=0),
                "avg_queue": round(sum(queues) / len(queues), 3) if queues else 0.0,
                "utilization": round(evacuated_per_exit[idx] / max(1, len(students)), 3),
            }
        )

    summary = {
        "map": grid.name,
        "width": grid.width,
        "height": grid.height,
        "student_count": len(students),
        "total_time_seconds": round(total_time, 3),
        "fully_evacuated": evacuation_rate == 1.0,
        "evacuation_rate": round(evacuation_rate, 4),
        "avg_speed": round(mean_value(avg_speeds), 3),
        "avg_density": round(mean_value(avg_densities), 4),
        "peak_density": round(max(peak_densities, default=0.0), 4),
        "last_active_count": active_counts[-1] if active_counts else 0,
        "leader_count": leader_count,
        "leader_ratio": round(leader_count / max(1, len(students)), 4),
        "exit_summary": per_exit_summary,
    }

    return {
        "summary": summary,
        "frames": frames,
        "times": times,
        "evacuated_counts": evacuated_counts,
        "active_counts": active_counts,
        "avg_speeds": avg_speeds,
        "avg_densities": avg_densities,
        "peak_densities": peak_densities,
        "exit_queue_series": exit_queue_series,
        "exit_flow_series": exit_flow_series,
        "heatmap": heatmap,
        "grid": grid,
    }


def simulate_multifloor(grids: dict[str, GridMap], cfg: SimulationConfig) -> dict:
    if "floor_1" not in grids or "floor_2" not in grids:
        raise ValueError("simulate_multifloor requires floor_1 and floor_2.")
    floor_1 = grids["floor_1"]
    floor_2 = grids["floor_2"]
    rng = random.Random(cfg.seed)
    floor_2_count = cfg.student_count // 2
    floor_1_count = cfg.student_count - floor_2_count
    students = initialize_students(floor_1, cfg, floor_name="floor_1", student_count=floor_1_count, start_id=0, rng=rng)
    students.extend(
        initialize_students(
            floor_2,
            cfg,
            floor_name="floor_2",
            student_count=floor_2_count,
            start_id=floor_1_count,
            rng=rng,
        )
    )

    heatmaps = {"floor_1": Counter(), "floor_2": Counter()}
    frames: list[dict] = []
    times: list[float] = []
    evacuated_counts: list[int] = []
    active_counts: list[int] = []
    avg_speeds: list[float] = []
    avg_densities: list[float] = []
    peak_densities: list[float] = []
    exit_queue_series = {idx: [] for idx in range(len(floor_1.exit_groups))}
    evacuated_per_exit = Counter()
    stair_queue_series = {"floor_2": []}
    transfer_counts: list[int] = []
    leader_count = sum(1 for student in students if student.is_leader)

    total_walkable = len(floor_1.walkable_cells) + len(floor_2.walkable_cells)
    cumulative_transfers = 0

    for step in range(cfg.max_steps):
        current_time = step * cfg.dt
        active_by_floor = {
            floor_name: [student for student in students if (not student.evacuated and student.floor_name == floor_name)]
            for floor_name in ("floor_1", "floor_2")
        }
        if not active_by_floor["floor_1"] and not active_by_floor["floor_2"]:
            break

        floor_cell_windows: dict[str, Counter] = {}
        for floor_name, active_students in active_by_floor.items():
            grid = grids[floor_name]
            cell_occupancy = Counter((int(student.x), int(student.y)) for student in active_students)
            window_occupancy = Counter()
            for (cx, cy), count in cell_occupancy.items():
                for wx in range(max(0, cx - 1), min(grid.width, cx + 2)):
                    for wy in range(max(0, cy - 1), min(grid.height, cy + 2)):
                        if grid.is_walkable(wx, wy):
                            window_occupancy[(wx, wy)] += count
            floor_cell_windows[floor_name] = window_occupancy

        queue_counts = Counter()
        stair_queue = 0
        updates: list[tuple[int, str, float, float, float, float]] = []
        transferred: list[tuple[int, float, float, float, float]] = []

        for floor_name, active_students in active_by_floor.items():
            grid = grids[floor_name]
            goal_cells = grid.exit_cells if floor_name == "floor_1" else grid.stair_cells
            distance_field = grid.distance_field if floor_name == "floor_1" else grid.stair_distance_field
            for student in active_students:
                neighbors = [
                    other
                    for other in active_students
                    if other.student_id != student.student_id
                    and math.hypot(student.x - other.x, student.y - other.y) <= cfg.neighbor_radius
                ]
                leaders = [
                    other
                    for other in active_students
                    if other.is_leader
                    and other.student_id != student.student_id
                    and math.hypot(student.x - other.x, student.y - other.y) <= cfg.leader_radius
                ]
                next_x, next_y, next_vx, next_vy, grid_x, grid_y = choose_next_target(
                    grid,
                    student,
                    neighbors,
                    leaders,
                    cfg,
                    goal_cells,
                    distance_field,
                )
                if floor_name == "floor_1":
                    exit_idx = grid.nearest_exit_index(next_x, next_y)
                    exit_group_idx = grid.nearest_exit_group_index(next_x, next_y)
                    exit_cell = grid.exit_cells[exit_idx]
                    if (grid_x, grid_y) == exit_cell or math.hypot(next_x - (exit_cell[0] + 0.5), next_y - (exit_cell[1] + 0.5)) <= 0.72:
                        student.evacuated = True
                        student.evacuated_time = current_time + cfg.dt
                        student.exit_index = exit_group_idx
                        evacuated_per_exit[exit_group_idx] += 1
                    else:
                        updates.append((student.student_id, floor_name, next_x, next_y, next_vx, next_vy))
                        for idx, group in enumerate(grid.exit_groups):
                            if min(math.hypot(next_x - (gx + 0.5), next_y - (gy + 0.5)) for gx, gy in group) <= cfg.exit_queue_radius:
                                queue_counts[idx] += 1
                        heatmaps[floor_name][(int(next_x), int(next_y))] += 1
                else:
                    stair_idx = grid.nearest_goal_index(next_x, next_y, grid.stair_cells)
                    stair_cell = grid.stair_cells[stair_idx]
                    if (grid_x, grid_y) == stair_cell or math.hypot(next_x - (stair_cell[0] + 0.5), next_y - (stair_cell[1] + 0.5)) <= 0.75:
                        transferred.append((student.student_id, stair_cell[0] + 0.5, stair_cell[1] + 0.5, next_vx, next_vy))
                        cumulative_transfers += 1
                    else:
                        updates.append((student.student_id, floor_name, next_x, next_y, next_vx, next_vy))
                        if math.hypot(next_x - (stair_cell[0] + 0.5), next_y - (stair_cell[1] + 0.5)) <= cfg.exit_queue_radius:
                            stair_queue += 1
                        heatmaps[floor_name][(int(next_x), int(next_y))] += 1

        student_lookup = {student.student_id: student for student in students}
        for student_id, floor_name, x, y, vx, vy in updates:
            target = student_lookup[student_id]
            target.floor_name = floor_name
            target.x = x
            target.y = y
            target.vx = vx
            target.vy = vy
        for student_id, x, y, vx, vy in transferred:
            target = student_lookup[student_id]
            target.floor_name = "floor_1"
            target.x = x + rng.uniform(-0.18, 0.18)
            target.y = y + rng.uniform(-0.18, 0.18)
            target.vx = vx * 0.65
            target.vy = -abs(vy) * 0.65
            target.stair_transfers += 1

        current_active = [student for student in students if not student.evacuated]
        times.append(current_time + cfg.dt)
        evacuated_counts.append(sum(1 for student in students if student.evacuated))
        active_counts.append(len(current_active))
        speed_samples = [math.hypot(student.vx, student.vy) for student in current_active]
        avg_speeds.append(sum(speed_samples) / len(speed_samples) if speed_samples else 0.0)
        avg_densities.append(len(current_active) / total_walkable)
        peak_densities.append(
            max(
                max(floor_cell_windows["floor_1"].values(), default=0),
                max(floor_cell_windows["floor_2"].values(), default=0),
            )
            / 9.0
        )
        for idx in range(len(floor_1.exit_groups)):
            exit_queue_series[idx].append(queue_counts[idx])
        stair_queue_series["floor_2"].append(stair_queue)
        transfer_counts.append(cumulative_transfers)

        if step % cfg.frame_interval == 0 or transferred:
            frames.append(
                {
                    "time": round(current_time + cfg.dt, 2),
                    "active_students": [
                        {
                            "x": round(student.x, 3),
                            "y": round(student.y, 3),
                            "speed": round(math.hypot(student.vx, student.vy), 3),
                            "floor": student.floor_name,
                            "is_leader": student.is_leader,
                        }
                        for student in current_active
                    ],
                    "active_by_floor": {
                        floor_name: sum(1 for student in current_active if student.floor_name == floor_name)
                        for floor_name in ("floor_1", "floor_2")
                    },
                    "evacuated": evacuated_counts[-1],
                    "transferred": cumulative_transfers,
                    "avg_speed": round(avg_speeds[-1], 3),
                }
            )

    total_time = max((student.evacuated_time or 0.0) for student in students)
    evacuation_rate = sum(1 for student in students if student.evacuated) / len(students)
    per_exit_summary = []
    for idx, exit_group in enumerate(floor_1.exit_groups):
        queues = exit_queue_series[idx]
        center_x, center_y = floor_1.exit_group_center(idx)
        per_exit_summary.append(
            {
                "exit_index": idx,
                "position": {"x": round(center_x, 2), "y": round(center_y, 2)},
                "cells": [{"x": x, "y": y} for x, y in exit_group],
                "evacuated_count": evacuated_per_exit[idx],
                "max_queue": max(queues, default=0),
                "avg_queue": round(sum(queues) / len(queues), 3) if queues else 0.0,
                "utilization": round(evacuated_per_exit[idx] / max(1, len(students)), 3),
            }
        )

    summary = {
        "map": "building_floor_1_floor_2",
        "student_count": len(students),
        "initial_distribution": {"floor_1": floor_1_count, "floor_2": floor_2_count},
        "total_time_seconds": round(total_time, 3),
        "fully_evacuated": evacuation_rate == 1.0,
        "evacuation_rate": round(evacuation_rate, 4),
        "avg_speed": round(mean_value(avg_speeds), 3),
        "avg_density": round(mean_value(avg_densities), 4),
        "peak_density": round(max(peak_densities, default=0.0), 4),
        "last_active_count": active_counts[-1] if active_counts else 0,
        "stair_transfer_count": cumulative_transfers,
        "max_stair_queue": max(stair_queue_series["floor_2"], default=0),
        "leader_count": leader_count,
        "leader_ratio": round(leader_count / max(1, len(students)), 4),
        "exit_summary": per_exit_summary,
    }

    return {
        "summary": summary,
        "frames": frames,
        "times": times,
        "evacuated_counts": evacuated_counts,
        "active_counts": active_counts,
        "avg_speeds": avg_speeds,
        "avg_densities": avg_densities,
        "peak_densities": peak_densities,
        "exit_queue_series": exit_queue_series,
        "stair_queue_series": stair_queue_series,
        "transfer_counts": transfer_counts,
        "heatmap": heatmaps,
        "grid": floor_1,
        "grids": grids,
    }


def render_simulation_frame(grid: GridMap, frame: dict, scale: int = 16) -> str:
    width = grid.width * scale
    height = grid.height * scale
    svg_parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        f'<rect width="{width}" height="{height}" fill="#eef2f7"/>',
    ]
    for y, row in enumerate(grid.rows):
        for x, tile in enumerate(row):
            color = TILE_COLORS.get(tile, "#ffffff")
            svg_parts.append(
                f'<rect x="{x * scale}" y="{y * scale}" width="{scale}" height="{scale}" fill="{color}" stroke="#d4dde8" stroke-width="0.4"/>'
            )
    for student in frame["active_students"]:
        speed_ratio = min(student["speed"] / 2.0, 1.0)
        r = 0.2 + speed_ratio * 0.2
        if student.get("is_leader"):
            color = "#f2b134"
            points = star_points(student["x"] * scale, student["y"] * scale, r * scale * 1.65, r * scale * 0.78)
            svg_parts.append(
                f'<polygon points="{points}" fill="{color}" fill-opacity="0.95" stroke="#ffffff" stroke-width="1"/>'
            )
        else:
            color = "#db4f54" if speed_ratio > 0.75 else "#2d6cdf"
            svg_parts.append(
                f'<circle cx="{student["x"] * scale}" cy="{student["y"] * scale}" r="{r * scale}" fill="{color}" fill-opacity="0.88" stroke="#ffffff" stroke-width="1"/>'
            )
    svg_parts.append("</svg>")
    return "".join(svg_parts)


def render_floor_group(
    grid: GridMap,
    students: list[dict],
    *,
    scale: int,
    label: str,
    group_id: str,
) -> str:
    width = grid.width * scale
    height = grid.height * scale
    parts = [
        f'<g id="{group_id}">',
        f'<rect x="-6" y="-6" width="{width + 12}" height="{height + 12}" rx="10" fill="#ffffff" fill-opacity="0.82" stroke="#9eb0c2" stroke-width="2"/>',
        f'<text x="10" y="22" font-size="18" font-family="Arial" fill="#1f3245">{html.escape(label)}</text>',
    ]
    for y, row in enumerate(grid.rows):
        for x, tile in enumerate(row):
            color = TILE_COLORS.get(tile, "#ffffff")
            parts.append(
                f'<rect x="{x * scale}" y="{y * scale + 30}" width="{scale}" height="{scale}" fill="{color}" stroke="#d4dde8" stroke-width="0.35"/>'
            )
    for student in students:
        speed_ratio = min(student["speed"] / 2.0, 1.0)
        r = 0.22 + speed_ratio * 0.18
        if student.get("is_leader"):
            color = "#f2b134"
            points = star_points(student["x"] * scale, student["y"] * scale + 30, r * scale * 1.7, r * scale * 0.82)
            parts.append(
                f'<polygon points="{points}" fill="{color}" fill-opacity="0.96" stroke="#ffffff" stroke-width="0.9"/>'
            )
        else:
            color = "#db4f54" if speed_ratio > 0.75 else "#2d6cdf"
            parts.append(
                f'<circle cx="{student["x"] * scale}" cy="{student["y"] * scale + 30}" r="{r * scale}" fill="{color}" fill-opacity="0.9" stroke="#ffffff" stroke-width="0.9"/>'
            )
    parts.append("</g>")
    return "".join(parts)


def render_multifloor_frame(grids: dict[str, GridMap], frame: dict, scale: int = 12) -> str:
    floor_1 = grids["floor_1"]
    floor_2 = grids["floor_2"]
    panel_width = floor_1.width * scale
    panel_height = floor_1.height * scale + 30
    width = panel_width + 360
    height = panel_height * 2 + 180
    students_floor_1 = [student for student in frame["active_students"] if student["floor"] == "floor_1"]
    students_floor_2 = [student for student in frame["active_students"] if student["floor"] == "floor_2"]
    floor_1_group = render_floor_group(floor_1, students_floor_1, scale=scale, label="1F Main Hall", group_id="floor1")
    floor_2_group = render_floor_group(floor_2, students_floor_2, scale=scale, label="2F Upper Hall", group_id="floor2")
    return f"""<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">
<defs>
  <filter id="shadow" x="-20%" y="-20%" width="140%" height="140%">
    <feDropShadow dx="0" dy="10" stdDeviation="14" flood-color="#7f93a9" flood-opacity="0.28"/>
  </filter>
  <linearGradient id="bg" x1="0" y1="0" x2="1" y2="1">
    <stop offset="0%" stop-color="#eef5fb"/>
    <stop offset="100%" stop-color="#f8fbfe"/>
  </linearGradient>
</defs>
<rect width="100%" height="100%" fill="url(#bg)"/>
<text x="40" y="40" font-size="26" font-family="Arial" fill="#1d3145">Boids 双层校园疏散伪 3D 动画</text>
<text x="40" y="70" font-size="15" font-family="Arial" fill="#4d6378">时间 {frame["time"]}s | 已疏散 {frame["evacuated"]} | 楼梯转移 {frame.get("transferred", 0)}</text>
<g filter="url(#shadow)" transform="translate(220 360) skewX(-18) scale(1 0.74)">
  <polygon points="-20,{panel_height + 25} {panel_width + 20},{panel_height + 25} {panel_width + 48},{panel_height + 62} 8,{panel_height + 62}" fill="#cfd8e2"/>
  {floor_1_group}
</g>
<g filter="url(#shadow)" transform="translate(120 110) skewX(-18) scale(1 0.74)">
  <polygon points="-20,{panel_height + 25} {panel_width + 20},{panel_height + 25} {panel_width + 48},{panel_height + 62} 8,{panel_height + 62}" fill="#d8e1eb"/>
  {floor_2_group}
</g>
<line x1="{120 + 26 * scale - 10}" y1="{110 + (45 * scale) * 0.74}" x2="{220 + 26 * scale + 30}" y2="{360 + (45 * scale) * 0.74}" stroke="#6d8cff" stroke-width="5" stroke-dasharray="10 8" stroke-linecap="round"/>
<line x1="{120 + 27 * scale - 10}" y1="{110 + (44 * scale) * 0.74}" x2="{220 + 27 * scale + 30}" y2="{360 + (44 * scale) * 0.74}" stroke="#6d8cff" stroke-width="5" stroke-dasharray="10 8" stroke-linecap="round"/>
<rect x="{width - 230}" y="36" width="180" height="104" rx="16" fill="#ffffff" fill-opacity="0.92" stroke="#d5e0ea"/>
<text x="{width - 210}" y="66" font-size="15" font-family="Arial" fill="#23364a">当前在 1F: {frame.get("active_by_floor", {}).get("floor_1", 0)}</text>
<text x="{width - 210}" y="92" font-size="15" font-family="Arial" fill="#23364a">当前在 2F: {frame.get("active_by_floor", {}).get("floor_2", 0)}</text>
<text x="{width - 210}" y="118" font-size="15" font-family="Arial" fill="#23364a">平均速度: {frame.get("avg_speed", 0):.2f}</text>
</svg>"""


def render_chart_svg(
    title: str,
    x_values: list[float],
    series: list[tuple[str, list[float], str]],
    output_path: Path,
    x_label: str = "Time (s)",
    y_label: str = "Value",
) -> None:
    width = 960
    height = 420
    margin_left = 70
    margin_right = 20
    margin_top = 45
    margin_bottom = 55
    plot_width = width - margin_left - margin_right
    plot_height = height - margin_top - margin_bottom
    x_max = max(x_values, default=1.0)
    y_max = max((max(values, default=0.0) for _, values, _ in series), default=1.0)
    y_max = y_max if y_max > 0 else 1.0

    def scale_x(value: float) -> float:
        return margin_left + (value / x_max) * plot_width if x_max else margin_left

    def scale_y(value: float) -> float:
        return margin_top + plot_height - (value / y_max) * plot_height

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<text x="{width / 2}" y="28" text-anchor="middle" font-size="20" font-family="Arial" fill="#1d2733">{html.escape(title)}</text>',
        f'<line x1="{margin_left}" y1="{margin_top}" x2="{margin_left}" y2="{margin_top + plot_height}" stroke="#5d6b7a"/>',
        f'<line x1="{margin_left}" y1="{margin_top + plot_height}" x2="{margin_left + plot_width}" y2="{margin_top + plot_height}" stroke="#5d6b7a"/>',
        f'<text x="{width / 2}" y="{height - 14}" text-anchor="middle" font-size="14" font-family="Arial" fill="#415263">{html.escape(x_label)}</text>',
        f'<text x="18" y="{height / 2}" transform="rotate(-90, 18, {height / 2})" text-anchor="middle" font-size="14" font-family="Arial" fill="#415263">{html.escape(y_label)}</text>',
    ]
    for tick in range(6):
        y_value = y_max * tick / 5
        y_pos = scale_y(y_value)
        parts.append(f'<line x1="{margin_left}" y1="{y_pos}" x2="{margin_left + plot_width}" y2="{y_pos}" stroke="#dbe3ec" stroke-dasharray="3 3"/>')
        parts.append(f'<text x="{margin_left - 10}" y="{y_pos + 4}" text-anchor="end" font-size="12" font-family="Arial" fill="#607182">{y_value:.2f}</text>')
    for tick in range(6):
        x_value = x_max * tick / 5
        x_pos = scale_x(x_value)
        parts.append(f'<line x1="{x_pos}" y1="{margin_top}" x2="{x_pos}" y2="{margin_top + plot_height}" stroke="#eef3f8"/>')
        parts.append(f'<text x="{x_pos}" y="{margin_top + plot_height + 20}" text-anchor="middle" font-size="12" font-family="Arial" fill="#607182">{x_value:.1f}</text>')

    legend_x = margin_left + 10
    legend_y = margin_top + 10
    for idx, (label, values, color) in enumerate(series):
        if not values or not x_values:
            continue
        path_data = []
        for i, value in enumerate(values):
            x_pos = scale_x(x_values[i])
            y_pos = scale_y(value)
            path_data.append(("M" if i == 0 else "L") + f"{x_pos:.2f},{y_pos:.2f}")
        parts.append(
            f'<path d="{" ".join(path_data)}" fill="none" stroke="{color}" stroke-width="2.5" stroke-linejoin="round" stroke-linecap="round"/>'
        )
        parts.append(f'<rect x="{legend_x}" y="{legend_y + idx * 20 - 10}" width="14" height="4" fill="{color}"/>')
        parts.append(f'<text x="{legend_x + 20}" y="{legend_y + idx * 20 - 4}" font-size="12" font-family="Arial" fill="#334455">{html.escape(label)}</text>')

    parts.append("</svg>")
    output_path.write_text("".join(parts), encoding="utf-8")


def render_heatmap_svg(grid: GridMap, heatmap: Counter, output_path: Path, scale: int = 16) -> None:
    max_count = max(heatmap.values(), default=1)
    width = grid.width * scale
    height = grid.height * scale
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        f'<rect width="{width}" height="{height}" fill="#f9fbfd"/>',
    ]
    for y, row in enumerate(grid.rows):
        for x, tile in enumerate(row):
            base = TILE_COLORS.get(tile, "#ffffff")
            parts.append(
                f'<rect x="{x * scale}" y="{y * scale}" width="{scale}" height="{scale}" fill="{base}" stroke="#d9e3ee" stroke-width="0.35"/>'
            )
            count = heatmap.get((x, y), 0)
            if count and tile in PASSABLE_TILES:
                intensity = count / max_count
                color = f"rgba(219,79,84,{0.15 + intensity * 0.8:.3f})"
                parts.append(
                    f'<rect x="{x * scale}" y="{y * scale}" width="{scale}" height="{scale}" fill="{color}"/>'
                )
    parts.append("</svg>")
    output_path.write_text("".join(parts), encoding="utf-8")


def write_csv(output_path: Path, header: list[str], rows: Iterable[list[object]]) -> None:
    with output_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        writer.writerows(rows)


def render_animation_html(result: dict, output_path: Path) -> None:
    grids = result.get("grids")
    grid = result["grid"]
    frames = result["frames"]
    summary = result["summary"]
    if grids:
        frame_svgs = [render_multifloor_frame(grids, frame) for frame in frames]
    else:
        frame_svgs = [render_simulation_frame(grid, frame) for frame in frames]
    html_doc = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
  <meta charset="UTF-8" />
  <title>Boids 校园疏散仿真</title>
  <style>
    body {{
      margin: 0;
      font-family: Arial, sans-serif;
      background: linear-gradient(135deg, #eaf1f7, #f8fbfe);
      color: #223142;
    }}
    .wrap {{
      max-width: 1280px;
      margin: 0 auto;
      padding: 24px;
    }}
    .panel {{
      background: rgba(255,255,255,0.9);
      border: 1px solid #d7e1eb;
      border-radius: 16px;
      box-shadow: 0 12px 32px rgba(65, 81, 102, 0.08);
      padding: 18px;
      margin-bottom: 18px;
    }}
    .metrics {{
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
      gap: 12px;
    }}
    .metric {{
      background: #f7fbff;
      border-radius: 12px;
      padding: 12px;
      border: 1px solid #dce8f3;
    }}
    .metric strong {{
      display: block;
      font-size: 22px;
      margin-top: 6px;
    }}
    #frame {{
      overflow: auto;
      border-radius: 14px;
      border: 1px solid #d9e3ee;
      background: #fff;
      min-height: 360px;
    }}
    .controls {{
      display: flex;
      gap: 12px;
      align-items: center;
      margin-top: 14px;
      flex-wrap: wrap;
    }}
    button {{
      border: none;
      background: #2d6cdf;
      color: white;
      padding: 10px 16px;
      border-radius: 999px;
      cursor: pointer;
    }}
    input[type="range"] {{
      flex: 1;
      min-width: 240px;
    }}
  </style>
</head>
<body>
  <div class="wrap">
    <div class="panel">
      <h1>基于 Boids 模型的校园人群疏散仿真</h1>
      <div class="metrics">
        <div class="metric">总人数<strong>{summary["student_count"]}</strong></div>
        <div class="metric">总疏散时间<strong>{summary["total_time_seconds"]:.2f}s</strong></div>
        <div class="metric">平均速度<strong>{summary["avg_speed"]:.2f}</strong></div>
        <div class="metric">峰值密度<strong>{summary["peak_density"]:.2f}</strong></div>
        <div class="metric">领导者数量<strong>{summary.get("leader_count", 0)}</strong></div>
      </div>
    </div>
    <div class="panel">
      <div id="frame"></div>
      <div class="controls">
        <button id="play">播放</button>
        <input id="slider" type="range" min="0" max="{max(0, len(frame_svgs) - 1)}" value="0" />
        <div id="caption">0 / {max(0, len(frame_svgs) - 1)}</div>
      </div>
    </div>
  </div>
  <script>
    const frames = {json.dumps(frame_svgs, ensure_ascii=False)};
    const frameMeta = {json.dumps(frames, ensure_ascii=False)};
    const frameBox = document.getElementById("frame");
    const slider = document.getElementById("slider");
    const caption = document.getElementById("caption");
    const play = document.getElementById("play");
    let timer = null;

    function renderFrame(index) {{
      frameBox.innerHTML = frames[index] || "<p>无帧数据</p>";
      const meta = frameMeta[index] || {{ time: 0, evacuated: 0 }};
      caption.textContent = `帧 ${{index}} / ${{frames.length - 1}} | 时间 ${{meta.time}}s | 已疏散 ${{meta.evacuated}}`;
      slider.value = index;
    }}

    slider.addEventListener("input", () => renderFrame(Number(slider.value)));
    play.addEventListener("click", () => {{
      if (timer) {{
        clearInterval(timer);
        timer = null;
        play.textContent = "播放";
        return;
      }}
      play.textContent = "暂停";
      timer = setInterval(() => {{
        const next = Number(slider.value) + 1;
        if (next >= frames.length) {{
          clearInterval(timer);
          timer = null;
          play.textContent = "播放";
          return;
        }}
        renderFrame(next);
      }}, 180);
    }});
    renderFrame(0);
  </script>
</body>
</html>
"""
    output_path.write_text(html_doc, encoding="utf-8")


def export_results(result: dict, output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    summary_path = output_dir / "summary.json"
    metrics_path = output_dir / "metrics.csv"
    exits_path = output_dir / "exit_summary.csv"
    animation_path = output_dir / "animation.html"
    density_path = output_dir / "density_curve.svg"
    evacuation_path = output_dir / "evacuation_curve.svg"
    congestion_path = output_dir / "exit_congestion.svg"
    speed_path = output_dir / "speed_curve.svg"
    heatmap_path = output_dir / "heatmap.svg"

    summary_path.write_text(json.dumps(result["summary"], ensure_ascii=False, indent=2), encoding="utf-8")
    write_csv(
        metrics_path,
        ["time_s", "evacuated_count", "active_count", "avg_speed", "avg_density", "peak_density"],
        [
            [t, e, a, s, d, p]
            for t, e, a, s, d, p in zip(
                result["times"],
                result["evacuated_counts"],
                result["active_counts"],
                result["avg_speeds"],
                result["avg_densities"],
                result["peak_densities"],
            )
        ],
    )
    write_csv(
        exits_path,
        ["exit_index", "x", "y", "evacuated_count", "max_queue", "avg_queue", "utilization"],
        [
            [
                exit_info["exit_index"],
                exit_info["position"]["x"],
                exit_info["position"]["y"],
                exit_info["evacuated_count"],
                exit_info["max_queue"],
                exit_info["avg_queue"],
                exit_info["utilization"],
            ]
            for exit_info in result["summary"]["exit_summary"]
        ],
    )

    render_animation_html(result, animation_path)
    render_chart_svg(
        "Evacuation Progress",
        result["times"],
        [
            ("Evacuated", result["evacuated_counts"], "#2d6cdf"),
            ("Remaining", result["active_counts"], "#db4f54"),
        ],
        evacuation_path,
        y_label="Students",
    )
    render_chart_svg(
        "Crowd Density Evolution",
        result["times"],
        [
            ("Average Density", result["avg_densities"], "#3a9c74"),
            ("Peak Local Density", result["peak_densities"], "#d78c2e"),
        ],
        density_path,
        y_label="Students / Cell",
    )
    render_chart_svg(
        "Average Speed",
        result["times"],
        [("Speed", result["avg_speeds"], "#7a56c5")],
        speed_path,
        y_label="Cells / s",
    )
    render_chart_svg(
        "Exit Congestion",
        result["times"],
        (
            [
            (f"Exit {idx}", queues, ["#db4f54", "#2d6cdf", "#3a9c74", "#d78c2e", "#7a56c5", "#2f9fb8"][idx % 6])
            for idx, queues in result["exit_queue_series"].items()
            ]
            + (
                [("Stairs Queue", result["stair_queue_series"]["floor_2"], "#6d8cff")]
                if "stair_queue_series" in result
                else []
            )
        ),
        congestion_path,
        y_label="Queue Length",
    )
    if "grids" in result:
        for floor_name, grid in result["grids"].items():
            render_heatmap_svg(grid, result["heatmap"][floor_name], output_dir / f"heatmap_{floor_name}.svg")
    else:
        render_heatmap_svg(result["grid"], result["heatmap"], heatmap_path)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Boids-based campus crowd evacuation simulator.")
    parser.add_argument("--floor", default="both", help="Map name from map.py: floor_1, floor_2 or both")
    parser.add_argument("--students", type=int, default=200, help="Number of students")
    parser.add_argument("--min-speed", type=float, default=0.9, help="Minimum student speed")
    parser.add_argument("--max-speed", type=float, default=1.5, help="Maximum student speed")
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    parser.add_argument("--max-steps", type=int, default=1200, help="Maximum simulation steps")
    parser.add_argument("--dt", type=float, default=0.25, help="Time step length")
    parser.add_argument("--frame-interval", type=int, default=4, help="Export one frame every N steps")
    parser.add_argument("--leader-ratio", type=float, default=0.0, help="Fraction of students designated as leaders")
    parser.add_argument("--leader-radius", type=float, default=5.5, help="Follower perception radius for leaders")
    parser.add_argument("--leader-weight", type=float, default=1.35, help="Attraction weight toward leaders")
    parser.add_argument(
        "--exit",
        action="append",
        default=[],
        help="Custom exit position in 'x,y' format. Can be repeated.",
    )
    parser.add_argument(
        "--output-dir",
        default="outputs",
        help="Directory for summary, charts and animation",
    )
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()
    if args.min_speed <= 0 or args.max_speed <= 0 or args.min_speed > args.max_speed:
        raise ValueError("Invalid speed range.")
    if args.students <= 0:
        raise ValueError("students must be positive.")

    cfg = SimulationConfig(
        floor_name=args.floor,
        student_count=args.students,
        min_speed=args.min_speed,
        max_speed=args.max_speed,
        max_steps=args.max_steps,
        dt=args.dt,
        frame_interval=max(1, args.frame_interval),
        seed=args.seed,
        leader_ratio=max(0.0, min(1.0, args.leader_ratio)),
        leader_radius=max(0.0, args.leader_radius),
        leader_weight=max(0.0, args.leader_weight),
    )
    override_exits = parse_exit_positions(args.exit) if args.exit else None
    if args.floor == "both":
        grids = {
            "floor_1": load_grid_map("floor_1", override_exits=override_exits),
            "floor_2": load_grid_map("floor_2"),
        }
        result = simulate_multifloor(grids, cfg)
    else:
        grid = load_grid_map(args.floor, override_exits=override_exits)
        result = simulate(grid, cfg)
    export_results(result, Path(args.output_dir))

    print("Simulation finished.")
    print(json.dumps(result["summary"], ensure_ascii=False, indent=2))
    print(f"Artifacts written to: {Path(args.output_dir).resolve()}")


if __name__ == "__main__":
    main()
