"""Lidar occupancy grids.

A file starts with height and width, then that many rows of '.' and '#',
then start row, start column, goal row, goal column and a path cost.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

from simulator.config import CELL_M, MAPS_DIR, ROBOT_RADIUS_M


@dataclass
class GridMap:
    name: str
    height: int
    width: int
    occupied: np.ndarray
    start_row: int
    start_col: int
    goal_row: int
    goal_col: int
    recorded_cost: float
    clearance: np.ndarray

    @property
    def resolution(self) -> float:
        return CELL_M

    def world(self, row: int, col: int) -> tuple[float, float]:
        x = (col + 0.5) * CELL_M
        y = (self.height - row - 0.5) * CELL_M
        return x, y

    def cell(self, x: float, y: float) -> tuple[int, int]:
        col = int(np.floor(x / CELL_M))
        row = self.height - 1 - int(np.floor(y / CELL_M))
        return row, col

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    def nearest_free(self, row: int, col: int, margin: float) -> tuple[int, int]:
        row = int(np.clip(row, 0, self.height - 1))
        col = int(np.clip(col, 0, self.width - 1))
        if self.clearance[row, col] >= margin:
            return row, col
        best = None
        best_d = 1e18
        radius = int(np.ceil(max(margin, 0.4) / CELL_M)) + 8
        r0 = max(0, row - radius)
        r1 = min(self.height, row + radius + 1)
        c0 = max(0, col - radius)
        c1 = min(self.width, col + radius + 1)
        rows, cols = np.where(self.clearance[r0:r1, c0:c1] >= margin)
        if len(rows) == 0:
            rows, cols = np.where(self.clearance >= margin)
            if len(rows) == 0:
                return row, col
            d2 = (rows - row) ** 2 + (cols - col) ** 2
            i = int(np.argmin(d2))
            return int(rows[i]), int(cols[i])
        d2 = (rows + r0 - row) ** 2 + (cols + c0 - col) ** 2
        i = int(np.argmin(d2))
        best = (int(rows[i] + r0), int(cols[i] + c0))
        best_d = float(d2[i])
        del best_d
        return best


def list_maps() -> list[str]:
    return sorted(path.name for path in MAPS_DIR.glob("*.map"))


def load_map(name: str) -> GridMap:
    path = MAPS_DIR / name
    if not path.is_file():
        raise FileNotFoundError(path)
    lines = [line.rstrip("\r\n") for line in path.read_text().splitlines() if line.strip() != ""]
    height = int(lines[0])
    width = int(lines[1])
    rows = lines[2 : 2 + height]
    if len(rows) != height:
        raise ValueError(f"{name}: expected {height} grid rows, got {len(rows)}")
    occupied = np.zeros((height, width), dtype=bool)
    for r, row in enumerate(rows):
        if len(row) < width:
            row = row.ljust(width, "#")
        for c, char in enumerate(row[:width]):
            occupied[r, c] = char == "#"
    footer = lines[2 + height : 2 + height + 5]
    if len(footer) < 5:
        raise ValueError(f"{name}: missing start, goal and cost")
    start_row, start_col, goal_row, goal_col = (int(float(item)) for item in footer[:4])
    cost = float(footer[4])
    clearance = _clearance_cells(occupied)
    grid = GridMap(
        name=name,
        height=height,
        width=width,
        occupied=occupied,
        start_row=start_row,
        start_col=start_col,
        goal_row=goal_row,
        goal_col=goal_col,
        recorded_cost=cost,
        clearance=clearance,
    )
    margin = ROBOT_RADIUS_M / CELL_M
    grid.start_row, grid.start_col = grid.nearest_free(grid.start_row, grid.start_col, margin)
    grid.goal_row, grid.goal_col = grid.nearest_free(grid.goal_row, grid.goal_col, margin)
    return grid


def _clearance_cells(occupied: np.ndarray) -> np.ndarray:
    """Euclidean distance to the nearest occupied cell, in cells."""
    return distance_transform_edt(~occupied)


def grid_string(grid: GridMap) -> str:
    chars = np.where(grid.occupied, "#", ".")
    return "".join("".join(row) for row in chars)
