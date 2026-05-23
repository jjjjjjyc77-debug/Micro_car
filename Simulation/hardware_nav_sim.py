#!/usr/bin/env python3
"""Desktop simulator for the embedded SLAM, A*, and DWA navigation stack.

The constants and algorithms mirror FinalWork7.0/Core as closely as practical:
occupancy-grid SLAM with scan-to-map matching, 8-neighbour A*, and DWA local
velocity sampling.  It is intentionally dependency-free so it can run on the
STM32CubeIDE workstation with only Python/Tkinter installed.
"""

from __future__ import annotations

import argparse
import heapq
import math
import random
import tkinter as tk
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple


NAV_MAP_W = 80
NAV_MAP_H = 80
NAV_MAP_RES_MM = 50
NAV_MAP_ORIGIN_X_MM = (NAV_MAP_W * NAV_MAP_RES_MM) // 2
NAV_MAP_ORIGIN_Y_MM = (NAV_MAP_H * NAV_MAP_RES_MM) // 2

NAV_ASTAR_MAX_PATH = 64
NAV_ASTAR_INFLATE_RADIUS_CELLS = 2
NAV_ASTAR_COST_STRAIGHT = 10
NAV_ASTAR_COST_DIAGONAL = 14

NAV_SLAM_MIN_RANGE_MM = 150
NAV_SLAM_MAX_RANGE_MM = 3500
NAV_SLAM_HIT_INC = 4
NAV_SLAM_FREE_DEC = 1
NAV_SLAM_OCC_THRESHOLD = 64
NAV_SLAM_FREE_THRESHOLD = 24

NAV_MATCH_MIN_MAP_UPDATES = 3
NAV_MATCH_MIN_OCC_CELLS = 8
NAV_MATCH_MIN_USED_POINTS = 12
NAV_MATCH_DOWNSAMPLE = 5
NAV_MATCH_MIN_RANGE_MM = 150
NAV_MATCH_MAX_RANGE_MM = 3000
NAV_MATCH_XY_RANGE_MM = 100
NAV_MATCH_XY_COARSE_STEP_MM = 50
NAV_MATCH_XY_FINE_STEP_MM = 25
NAV_MATCH_THETA_RANGE_MRAD = 105
NAV_MATCH_THETA_COARSE_STEP_MRAD = 35
NAV_MATCH_THETA_FINE_STEP_MRAD = 17
NAV_MATCH_MIN_SCORE = 30
NAV_MATCH_MIN_SCORE_GAIN = 4
NAV_MATCH_OCC_SCORE = 10
NAV_MATCH_NEAR_OCC_SCORE = 3
NAV_MATCH_FREE_SCORE = -1
NAV_LIDAR_YAW_OFFSET_MRAD = 0
NAV_LIDAR_X_OFFSET_MM = 0
NAV_LIDAR_Y_OFFSET_MM = 0

NAV_DWA_MAX_OBS = 64
NAV_DWA_UPDATE_MS = 50
NAV_DWA_ASTAR_REPLAN_MS = 1500
NAV_DWA_V_MIN_MPS = -0.20
NAV_DWA_V_MAX_MPS = 0.25
NAV_DWA_W_MIN_RPS = -1.0
NAV_DWA_W_MAX_RPS = 1.0
NAV_DWA_V_ACCEL_MPS2 = 1.0
NAV_DWA_W_ACCEL_RPS2 = 1.22
NAV_DWA_V_RESO_MPS = 0.05
NAV_DWA_W_RESO_RPS = 0.174532925
NAV_DWA_PREDICT_TIME_S = 1.2
NAV_DWA_DT_S = 0.1
NAV_DWA_ROBOT_RADIUS_M = 0.11
NAV_DWA_OBS_RADIUS_M = 1.2
NAV_DWA_LOOK_AHEAD_M = 0.4
NAV_DWA_ALPHA = 6.0
NAV_DWA_BETA = 0.4
NAV_DWA_GAMMA = 7.0
NAV_DWA_MIN_V_ABS_MPS = 0.02
NAV_DWA_GOAL_REACH_M = 0.25

LIDAR_SCAN_POINTS_PER_SCAN = 500
LIDAR_SCAN_ANGLE_STEP_RAD = math.radians(0.72)

SLAM_UNKNOWN = 0
SLAM_FREE = 1
SLAM_OCC = 2
SLAM_LOG_ODDS_NEUTRAL = 40
SLAM_LOG_ODDS_MAX = 100


@dataclass
class Pose:
    x_mm: int = 0
    y_mm: int = 0
    theta_mrad: int = 0


@dataclass
class Twist:
    v_mps: float = 0.0
    w_rps: float = 0.0
    valid: bool = False
    score: float = 1.0e9


@dataclass
class MatchStats:
    best_score: int = -2_147_483_647
    odom_score: int = -2_147_483_647
    used_points: int = 0
    occupied_cells: int = 0
    dx_mm: int = 0
    dy_mm: int = 0
    dtheta_mrad: int = 0
    accepted: bool = False


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def norm_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def round_int(value: float) -> int:
    return int(value + 0.5) if value >= 0.0 else int(value - 0.5)


def index(gx: int, gy: int) -> int:
    return gy * NAV_MAP_W + gx


def inside(gx: int, gy: int) -> bool:
    return 0 <= gx < NAV_MAP_W and 0 <= gy < NAV_MAP_H


def world_to_grid(x_mm: int, y_mm: int) -> Optional[Tuple[int, int]]:
    x_rel = x_mm + NAV_MAP_ORIGIN_X_MM
    y_rel = y_mm + NAV_MAP_ORIGIN_Y_MM
    if x_rel < 0 or y_rel < 0:
        return None
    if x_rel >= NAV_MAP_W * NAV_MAP_RES_MM or y_rel >= NAV_MAP_H * NAV_MAP_RES_MM:
        return None
    return x_rel // NAV_MAP_RES_MM, y_rel // NAV_MAP_RES_MM


def grid_to_world(gx: int, gy: int) -> Tuple[int, int]:
    return (
        gx * NAV_MAP_RES_MM - NAV_MAP_ORIGIN_X_MM + NAV_MAP_RES_MM // 2,
        gy * NAV_MAP_RES_MM - NAV_MAP_ORIGIN_Y_MM + NAV_MAP_RES_MM // 2,
    )


class MazeWorld:
    def __init__(self, seed: Optional[int] = None, fixed_course: bool = True) -> None:
        self.seed = seed if seed is not None else random.randrange(1_000_000)
        self.rng = random.Random(self.seed)
        self.occ = [False] * (NAV_MAP_W * NAV_MAP_H)
        self.start_g = (0, 0)
        self.goal_g = (0, 0)
        self.fixed_course = fixed_course
        if fixed_course:
            self._generate_fixed_5x5_course()
        else:
            self._generate_random_tree()

    def _carve_rect(self, cx: int, cy: int, radius: int = 3) -> None:
        for gy in range(cy - radius, cy + radius + 1):
            for gx in range(cx - radius, cx + radius + 1):
                if inside(gx, gy):
                    self.occ[index(gx, gy)] = False

    def _carve_corridor(self, a: Tuple[int, int], b: Tuple[int, int], half_width: int = 3) -> None:
        ax, ay = a
        bx, by = b
        if ax == bx:
            for gy in range(min(ay, by), max(ay, by) + 1):
                self._carve_rect(ax, gy, half_width)
        else:
            for gx in range(min(ax, bx), max(ax, bx) + 1):
                self._carve_rect(gx, ay, half_width)

    def _draw_h_wall(self, x0: int, x1: int, y: int, thickness: int = 1) -> None:
        for gx in range(min(x0, x1), max(x0, x1) + 1):
            for off in range(thickness):
                gy = y + off
                if inside(gx, gy):
                    self.occ[index(gx, gy)] = True

    def _draw_v_wall(self, x: int, y0: int, y1: int, thickness: int = 1) -> None:
        for gy in range(min(y0, y1), max(y0, y1) + 1):
            for off in range(thickness):
                gx = x + off
                if inside(gx, gy):
                    self.occ[index(gx, gy)] = True

    def _generate_fixed_5x5_course(self) -> None:
        """Build the 5x5, 70 cm/cell benchmark maze from the supplied sketch."""
        self.occ = [False] * (NAV_MAP_W * NAV_MAP_H)

        margin = 5
        cell = 14
        x = [margin + i * cell for i in range(6)]
        y = [margin + i * cell for i in range(6)]

        for gy in range(NAV_MAP_H):
            for gx in range(NAV_MAP_W):
                if gx < x[0] or gx > x[5] or gy < y[0] or gy > y[5]:
                    self.occ[index(gx, gy)] = True

        self._draw_h_wall(x[0], x[5], y[0])
        self._draw_h_wall(x[0], x[5], y[5])
        self._draw_v_wall(x[0], y[0], y[5])
        self._draw_v_wall(x[5], y[0], y[5])

        self._draw_v_wall(x[1], y[2], y[4])
        self._draw_h_wall(x[1], x[2], y[3])
        self._draw_h_wall(x[1], x[3], y[2])
        self._draw_h_wall(x[2], x[3], y[4])
        self._draw_v_wall(x[3], y[2], y[4])

        self._draw_h_wall(x[4], x[5], y[4])
        self._draw_v_wall(x[4], y[3], y[4])
        self._draw_v_wall(x[4], y[1], y[2])
        self._draw_h_wall(x[2], x[4], y[1])
        self._draw_h_wall(x[0], x[1], y[1])

        self.goal_g = (x[1] + cell // 2, y[2] + cell // 2)
        self.start_g = (x[3] + cell // 2, y[0] + cell // 2)
        self._carve_rect(*self.start_g, radius=3)
        self._carve_rect(*self.goal_g, radius=3)

    def _generate_random_tree(self) -> None:
        self.occ = [True] * (NAV_MAP_W * NAV_MAP_H)
        cells_w = 7
        cells_h = 7
        pitch = 9
        margin = 10
        centers = {(x, y): (margin + x * pitch, margin + y * pitch) for y in range(cells_h) for x in range(cells_w)}
        visited = set()
        edges: List[Tuple[Tuple[int, int], Tuple[int, int]]] = []

        def visit(cell: Tuple[int, int]) -> None:
            visited.add(cell)
            dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)]
            self.rng.shuffle(dirs)
            for dx, dy in dirs:
                nxt = (cell[0] + dx, cell[1] + dy)
                if 0 <= nxt[0] < cells_w and 0 <= nxt[1] < cells_h and nxt not in visited:
                    edges.append((cell, nxt))
                    visit(nxt)

        visit((0, 0))

        for gy in range(NAV_MAP_H):
            for gx in range(NAV_MAP_W):
                if gx in (0, NAV_MAP_W - 1) or gy in (0, NAV_MAP_H - 1):
                    self.occ[index(gx, gy)] = True

        for center in centers.values():
            self._carve_rect(center[0], center[1], 3)
        for a, b in edges:
            self._carve_corridor(centers[a], centers[b], 3)

        self.start_g = centers[(0, 0)]
        self.goal_g = centers[(cells_w - 1, cells_h - 1)]
        self._carve_rect(*self.start_g, radius=4)
        self._carve_rect(*self.goal_g, radius=4)

    def is_occupied_grid(self, gx: int, gy: int) -> bool:
        if not inside(gx, gy):
            return True
        return self.occ[index(gx, gy)]

    def is_occupied_world(self, x_mm: float, y_mm: float) -> bool:
        cell = world_to_grid(round_int(x_mm), round_int(y_mm))
        if cell is None:
            return True
        return self.is_occupied_grid(*cell)

    def pose_collides(self, x_m: float, y_m: float) -> bool:
        radius_mm = NAV_DWA_ROBOT_RADIUS_M * 1000.0
        x_mm = x_m * 1000.0
        y_mm = y_m * 1000.0
        for a in range(0, 360, 30):
            px = x_mm + math.cos(math.radians(a)) * radius_mm
            py = y_mm + math.sin(math.radians(a)) * radius_mm
            if self.is_occupied_world(px, py):
                return True
        return self.is_occupied_world(x_mm, y_mm)

    def raycast_mm(self, x_mm: float, y_mm: float, angle_rad: float) -> Tuple[int, bool]:
        step = 25.0
        dist = float(NAV_SLAM_MIN_RANGE_MM)
        cos_a = math.cos(angle_rad)
        sin_a = math.sin(angle_rad)
        while dist <= NAV_SLAM_MAX_RANGE_MM:
            px = x_mm + cos_a * dist
            py = y_mm + sin_a * dist
            if self.is_occupied_world(px, py):
                return round_int(dist), True
            dist += step
        return NAV_SLAM_MAX_RANGE_MM, False


class Slam:
    def __init__(self, matching: bool = True) -> None:
        self.matching = matching
        self.log_odds = [SLAM_LOG_ODDS_NEUTRAL] * (NAV_MAP_W * NAV_MAP_H)
        self.pose = Pose()
        self.update_count = 0
        self.coverage_pct = 0
        self.match_stats = MatchStats()

    def cell(self, idx: int) -> int:
        value = self.log_odds[idx]
        if value >= NAV_SLAM_OCC_THRESHOLD:
            return SLAM_OCC
        if value <= NAV_SLAM_FREE_THRESHOLD:
            return SLAM_FREE
        return SLAM_UNKNOWN

    def mark_free(self, gx: int, gy: int) -> None:
        if inside(gx, gy):
            idx = index(gx, gy)
            self.log_odds[idx] = max(0, self.log_odds[idx] - NAV_SLAM_FREE_DEC)

    def mark_occ(self, gx: int, gy: int) -> None:
        if inside(gx, gy):
            idx = index(gx, gy)
            self.log_odds[idx] = min(SLAM_LOG_ODDS_MAX, self.log_odds[idx] + NAV_SLAM_HIT_INC)

    def raytrace_free(self, x0: int, y0: int, x1: int, y1: int) -> None:
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        x, y = x0, y0
        while x != x1 or y != y1:
            self.mark_free(x, y)
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy

    def clip_endpoint(self, x_mm: int, y_mm: int, angle: float, dist_mm: int) -> Optional[Tuple[int, int]]:
        max_t = float(dist_mm)
        cos_a = math.cos(angle)
        sin_a = math.sin(angle)
        x_min = -NAV_MAP_ORIGIN_X_MM
        y_min = -NAV_MAP_ORIGIN_Y_MM
        x_max = NAV_MAP_W * NAV_MAP_RES_MM - NAV_MAP_ORIGIN_X_MM - 1
        y_max = NAV_MAP_H * NAV_MAP_RES_MM - NAV_MAP_ORIGIN_Y_MM - 1
        if cos_a > 0.0001:
            max_t = min(max_t, max(0.0, (x_max - x_mm) / cos_a))
        elif cos_a < -0.0001:
            max_t = min(max_t, max(0.0, (x_min - x_mm) / cos_a))
        if sin_a > 0.0001:
            max_t = min(max_t, max(0.0, (y_max - y_mm) / sin_a))
        elif sin_a < -0.0001:
            max_t = min(max_t, max(0.0, (y_min - y_mm) / sin_a))
        return world_to_grid(x_mm + round_int(cos_a * max_t), y_mm + round_int(sin_a * max_t))

    def update_coverage(self) -> None:
        known = sum(1 for i in range(NAV_MAP_W * NAV_MAP_H) if self.cell(i) != SLAM_UNKNOWN)
        self.coverage_pct = (known * 100) // (NAV_MAP_W * NAV_MAP_H)

    def update_from_scan(self, scan: Sequence[Tuple[int, bool, bool]], odom: Pose) -> None:
        final_pose = Pose(odom.x_mm, odom.y_mm, odom.theta_mrad)
        self.match_stats = MatchStats()
        if self.matching and self.update_count >= NAV_MATCH_MIN_MAP_UPDATES:
            final_pose, self.match_stats = ScanMatcher(self).match(scan, odom)
        self.pose = final_pose

        theta = final_pose.theta_mrad / 1000.0
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        lidar_x = final_pose.x_mm + round_int(cos_t * NAV_LIDAR_X_OFFSET_MM - sin_t * NAV_LIDAR_Y_OFFSET_MM)
        lidar_y = final_pose.y_mm + round_int(sin_t * NAV_LIDAR_X_OFFSET_MM + cos_t * NAV_LIDAR_Y_OFFSET_MM)
        robot_cell = world_to_grid(lidar_x, lidar_y)
        if robot_cell is None:
            return

        for i, (dist_mm, present, valid) in enumerate(scan):
            if not present:
                continue
            has_hit = True
            if not valid or dist_mm == 0:
                dist_mm = NAV_SLAM_MAX_RANGE_MM
                has_hit = False
            elif dist_mm < NAV_SLAM_MIN_RANGE_MM:
                continue
            elif dist_mm > NAV_SLAM_MAX_RANGE_MM:
                dist_mm = NAV_SLAM_MAX_RANGE_MM
                has_hit = False

            angle = theta + NAV_LIDAR_YAW_OFFSET_MRAD / 1000.0 + i * LIDAR_SCAN_ANGLE_STEP_RAD
            end_x = lidar_x + round_int(math.cos(angle) * dist_mm)
            end_y = lidar_y + round_int(math.sin(angle) * dist_mm)
            end_cell = world_to_grid(end_x, end_y)
            if end_cell is None:
                end_cell = self.clip_endpoint(lidar_x, lidar_y, angle, dist_mm)
                has_hit = False
            if end_cell is None:
                continue
            self.raytrace_free(robot_cell[0], robot_cell[1], end_cell[0], end_cell[1])
            if has_hit:
                self.mark_occ(end_cell[0], end_cell[1])

        self.update_count += 1
        self.update_coverage()


class ScanMatcher:
    def __init__(self, slam: Slam) -> None:
        self.slam = slam

    def count_occ(self) -> int:
        return sum(1 for i in range(NAV_MAP_W * NAV_MAP_H) if self.slam.cell(i) == SLAM_OCC)

    def cell_score(self, gx: int, gy: int) -> int:
        if not inside(gx, gy):
            return 0
        if self.slam.cell(index(gx, gy)) == SLAM_OCC:
            return NAV_MATCH_OCC_SCORE
        for dy in range(-1, 2):
            for dx in range(-1, 2):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = gx + dx, gy + dy
                if inside(nx, ny) and self.slam.cell(index(nx, ny)) == SLAM_OCC:
                    return NAV_MATCH_NEAR_OCC_SCORE
        if self.slam.cell(index(gx, gy)) == SLAM_FREE:
            return NAV_MATCH_FREE_SCORE
        return 0

    def build_points(self, scan: Sequence[Tuple[int, bool, bool]]) -> List[Tuple[int, int]]:
        points: List[Tuple[int, int]] = []
        yaw = NAV_LIDAR_YAW_OFFSET_MRAD / 1000.0
        for i in range(0, min(len(scan), LIDAR_SCAN_POINTS_PER_SCAN), NAV_MATCH_DOWNSAMPLE):
            dist, present, valid = scan[i]
            if not present or not valid:
                continue
            if dist < NAV_MATCH_MIN_RANGE_MM or dist > NAV_MATCH_MAX_RANGE_MM:
                continue
            angle = yaw + i * LIDAR_SCAN_ANGLE_STEP_RAD
            points.append(
                (
                    NAV_LIDAR_X_OFFSET_MM + round_int(math.cos(angle) * dist),
                    NAV_LIDAR_Y_OFFSET_MM + round_int(math.sin(angle) * dist),
                )
            )
        return points

    def score_candidate(self, points: Sequence[Tuple[int, int]], x_mm: int, y_mm: int, theta_mrad: int) -> Tuple[int, int]:
        theta = theta_mrad / 1000.0
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        score = 0
        used = 0
        for px, py in points:
            wx = x_mm + round_int(cos_t * px - sin_t * py)
            wy = y_mm + round_int(sin_t * px + cos_t * py)
            cell = world_to_grid(wx, wy)
            if cell is None:
                continue
            score += self.cell_score(*cell)
            used += 1
        return score, used

    def search_window(
        self,
        points: Sequence[Tuple[int, int]],
        pred: Pose,
        center: Tuple[int, int, int],
        xy_radius: int,
        xy_step: int,
        theta_radius: int,
        theta_step: int,
        best: MatchStats,
    ) -> None:
        cdx, cdy, cdt = center
        for dx in range(cdx - xy_radius, cdx + xy_radius + 1, xy_step):
            for dy in range(cdy - xy_radius, cdy + xy_radius + 1, xy_step):
                for dt in range(cdt - theta_radius, cdt + theta_radius + 1, theta_step):
                    if abs(dx) > NAV_MATCH_XY_RANGE_MM or abs(dy) > NAV_MATCH_XY_RANGE_MM:
                        continue
                    if abs(dt) > NAV_MATCH_THETA_RANGE_MRAD:
                        continue
                    score, used = self.score_candidate(points, pred.x_mm + dx, pred.y_mm + dy, pred.theta_mrad + dt)
                    if used >= NAV_MATCH_MIN_USED_POINTS and (
                        best.used_points < NAV_MATCH_MIN_USED_POINTS or score > best.best_score
                    ):
                        best.best_score = score
                        best.used_points = used
                        best.dx_mm = dx
                        best.dy_mm = dy
                        best.dtheta_mrad = dt

    def match(self, scan: Sequence[Tuple[int, bool, bool]], pred: Pose) -> Tuple[Pose, MatchStats]:
        stats = MatchStats()
        stats.occupied_cells = self.count_occ()
        if stats.occupied_cells < NAV_MATCH_MIN_OCC_CELLS:
            return pred, stats
        points = self.build_points(scan)
        if len(points) < NAV_MATCH_MIN_USED_POINTS:
            return pred, stats
        stats.odom_score, stats.used_points = self.score_candidate(points, pred.x_mm, pred.y_mm, pred.theta_mrad)
        stats.best_score = stats.odom_score

        self.search_window(points, pred, (0, 0, 0), NAV_MATCH_XY_RANGE_MM, NAV_MATCH_XY_COARSE_STEP_MM,
                           NAV_MATCH_THETA_RANGE_MRAD, NAV_MATCH_THETA_COARSE_STEP_MRAD, stats)
        self.search_window(points, pred, (stats.dx_mm, stats.dy_mm, stats.dtheta_mrad),
                           NAV_MATCH_XY_COARSE_STEP_MM, NAV_MATCH_XY_FINE_STEP_MM,
                           NAV_MATCH_THETA_COARSE_STEP_MRAD, NAV_MATCH_THETA_FINE_STEP_MRAD, stats)

        corrected = Pose(pred.x_mm, pred.y_mm, pred.theta_mrad)
        if (
            stats.used_points >= NAV_MATCH_MIN_USED_POINTS
            and stats.best_score >= NAV_MATCH_MIN_SCORE
            and (stats.best_score >= stats.odom_score + NAV_MATCH_MIN_SCORE_GAIN
                 or (stats.dx_mm == 0 and stats.dy_mm == 0 and stats.dtheta_mrad == 0))
        ):
            corrected.x_mm += stats.dx_mm
            corrected.y_mm += stats.dy_mm
            corrected.theta_mrad += stats.dtheta_mrad
            stats.accepted = True
        return corrected, stats


class AStar:
    DX = (1, 1, 0, -1, -1, -1, 0, 1)
    DY = (0, 1, 1, 1, 0, -1, -1, -1)
    COST = (
        NAV_ASTAR_COST_STRAIGHT,
        NAV_ASTAR_COST_DIAGONAL,
        NAV_ASTAR_COST_STRAIGHT,
        NAV_ASTAR_COST_DIAGONAL,
        NAV_ASTAR_COST_STRAIGHT,
        NAV_ASTAR_COST_DIAGONAL,
        NAV_ASTAR_COST_STRAIGHT,
        NAV_ASTAR_COST_DIAGONAL,
    )

    def __init__(self, slam: Slam) -> None:
        self.slam = slam
        self.blocked = [False] * (NAV_MAP_W * NAV_MAP_H)
        self.inflated_cells = 0
        self.expanded_nodes = 0

    def rebuild_costmap(self, block_unknown: bool) -> None:
        self.blocked = [False] * (NAV_MAP_W * NAV_MAP_H)
        inflated = 0
        for idx in range(NAV_MAP_W * NAV_MAP_H):
            cell = self.slam.cell(idx)
            if cell == SLAM_UNKNOWN and block_unknown:
                self.blocked[idx] = True
            elif cell == SLAM_OCC:
                ox = idx % NAV_MAP_W
                oy = idx // NAV_MAP_W
                r = NAV_ASTAR_INFLATE_RADIUS_CELLS
                for dy in range(-r, r + 1):
                    for dx in range(-r, r + 1):
                        nx, ny = ox + dx, oy + dy
                        if inside(nx, ny) and dx * dx + dy * dy <= r * r:
                            nidx = index(nx, ny)
                            if not self.blocked[nidx]:
                                inflated += 1
                            self.blocked[nidx] = True
        self.inflated_cells = inflated

    def heuristic(self, gx: int, gy: int, goal: Tuple[int, int]) -> int:
        dx = abs(gx - goal[0])
        dy = abs(gy - goal[1])
        diag = min(dx, dy)
        straight = max(dx, dy) - diag
        return diag * NAV_ASTAR_COST_DIAGONAL + straight * NAV_ASTAR_COST_STRAIGHT

    def has_line_of_sight(self, a: Tuple[int, int], b: Tuple[int, int]) -> bool:
        x0, y0 = a
        x1, y1 = b
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        x, y = x0, y0
        while True:
            if not inside(x, y) or self.blocked[index(x, y)]:
                return False
            if x == x1 and y == y1:
                return True
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy

    def compress(self, raw: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
        if not raw:
            return []
        path = [raw[0]]
        pos = 0
        while pos + 1 < len(raw) and len(path) < NAV_ASTAR_MAX_PATH:
            best = pos + 1
            for cand in range(len(raw) - 1, best, -1):
                if self.has_line_of_sight(raw[pos], raw[cand]):
                    best = cand
                    break
            path.append(raw[best])
            pos = best
        return path

    def plan_world(self, start_mm: Tuple[int, int], goal_mm: Tuple[int, int], block_unknown: bool = False) -> List[Tuple[int, int]]:
        start = world_to_grid(*start_mm)
        goal = world_to_grid(*goal_mm)
        if start is None or goal is None:
            return []
        self.rebuild_costmap(block_unknown)
        if self.blocked[index(*start)] or self.blocked[index(*goal)]:
            return []

        open_heap: List[Tuple[int, int, Tuple[int, int]]] = []
        heapq.heappush(open_heap, (0, 0, start))
        g_cost = {start: 0}
        parent: dict[Tuple[int, int], Tuple[int, int]] = {}
        closed = set()
        self.expanded_nodes = 0

        while open_heap:
            _, _, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            closed.add(cur)
            self.expanded_nodes += 1
            if cur == goal:
                raw = [cur]
                while raw[-1] != start:
                    raw.append(parent[raw[-1]])
                raw.reverse()
                return [grid_to_world(gx, gy) for gx, gy in self.compress(raw)]

            for d in range(8):
                nx = cur[0] + self.DX[d]
                ny = cur[1] + self.DY[d]
                if not inside(nx, ny) or self.blocked[index(nx, ny)] or (nx, ny) in closed:
                    continue
                if self.DX[d] != 0 and self.DY[d] != 0:
                    if self.blocked[index(nx, cur[1])] or self.blocked[index(cur[0], ny)]:
                        continue
                tentative = g_cost[cur] + self.COST[d]
                if tentative >= g_cost.get((nx, ny), 1_000_000):
                    continue
                g_cost[(nx, ny)] = tentative
                parent[(nx, ny)] = cur
                f = tentative + self.heuristic(nx, ny, goal)
                heapq.heappush(open_heap, (f, -tentative, (nx, ny)))
        return []

    @staticmethod
    def select_local_goal(path: Sequence[Tuple[int, int]], cur_mm: Tuple[int, int], lookahead_mm: int) -> Tuple[int, int]:
        if not path:
            return cur_mm
        cur_x = cur_mm[0] / 1000.0
        cur_y = cur_mm[1] / 1000.0
        look = lookahead_mm / 1000.0
        for px, py in path:
            if math.hypot(px / 1000.0 - cur_x, py / 1000.0 - cur_y) >= look:
                return px, py
        return path[-1]


class DWA:
    def __init__(self, slam: Slam, astar: AStar) -> None:
        self.slam = slam
        self.astar = astar
        self.sub_goal = (0.0, 0.0)

    def extract_obstacles(self, robot_mm: Tuple[int, int]) -> List[Tuple[float, float]]:
        rx_m = robot_mm[0] / 1000.0
        ry_m = robot_mm[1] / 1000.0
        radius_mm = int(NAV_DWA_OBS_RADIUS_M * 1000.0)
        min_cell = world_to_grid(robot_mm[0] - radius_mm, robot_mm[1] - radius_mm)
        max_cell = world_to_grid(robot_mm[0] + radius_mm, robot_mm[1] + radius_mm)
        if min_cell is None or max_cell is None:
            return []
        obs: List[Tuple[float, float]] = []
        for gy in range(min_cell[1], max_cell[1] + 1):
            for gx in range(min_cell[0], max_cell[0] + 1):
                if self.slam.cell(index(gx, gy)) != SLAM_OCC:
                    continue
                wx, wy = grid_to_world(gx, gy)
                wx_m, wy_m = wx / 1000.0, wy / 1000.0
                if math.hypot(wx_m - rx_m, wy_m - ry_m) <= NAV_DWA_OBS_RADIUS_M:
                    obs.append((wx_m, wy_m))
                    if len(obs) >= NAV_DWA_MAX_OBS:
                        return obs
        return obs

    @staticmethod
    def motion(state: Tuple[float, float, float], v: float, w: float, dt: float) -> Tuple[float, float, float]:
        x, y, th = state
        return x + v * dt * math.cos(th), y + v * dt * math.sin(th), norm_angle(th + w * dt)

    def trajectory_obstacle_cost(self, state: Tuple[float, float, float], v: float, w: float, obstacles: Sequence[Tuple[float, float]]) -> float:
        sample = state
        min_d = 1.0e9
        t = 0.0
        while t <= NAV_DWA_PREDICT_TIME_S + 1.0e-9:
            sample = self.motion(sample, v, w, NAV_DWA_DT_S)
            for ox, oy in obstacles:
                d = math.hypot(sample[0] - ox, sample[1] - oy)
                if d < NAV_DWA_ROBOT_RADIUS_M:
                    return 1.0e9
                min_d = min(min_d, d)
            t += NAV_DWA_DT_S
        return 0.0 if min_d > 5.0e8 else 1.0 / min_d

    def compute(self, pose: Pose, prev: Twist, goal_mm: Tuple[int, int], path: Sequence[Tuple[int, int]]) -> Twist:
        state = (pose.x_mm / 1000.0, pose.y_mm / 1000.0, pose.theta_mrad / 1000.0)
        local_goal = AStar.select_local_goal(path, (pose.x_mm, pose.y_mm), int(NAV_DWA_LOOK_AHEAD_M * 1000.0))
        self.sub_goal = (local_goal[0] / 1000.0, local_goal[1] / 1000.0)
        obstacles = self.extract_obstacles((pose.x_mm, pose.y_mm))
        near = [o for o in obstacles if math.hypot(o[0] - state[0], o[1] - state[1]) <= NAV_DWA_OBS_RADIUS_M]

        v_min = clamp(prev.v_mps - NAV_DWA_V_ACCEL_MPS2 * NAV_DWA_DT_S, NAV_DWA_V_MIN_MPS, NAV_DWA_V_MAX_MPS)
        v_max = clamp(prev.v_mps + NAV_DWA_V_ACCEL_MPS2 * NAV_DWA_DT_S, NAV_DWA_V_MIN_MPS, NAV_DWA_V_MAX_MPS)
        w_min = clamp(prev.w_rps - NAV_DWA_W_ACCEL_RPS2 * NAV_DWA_DT_S, NAV_DWA_W_MIN_RPS, NAV_DWA_W_MAX_RPS)
        w_max = clamp(prev.w_rps + NAV_DWA_W_ACCEL_RPS2 * NAV_DWA_DT_S, NAV_DWA_W_MIN_RPS, NAV_DWA_W_MAX_RPS)

        best = Twist(0.0, 0.0, False, 1.0e9)
        v = v_min
        while v <= v_max + 1.0e-6:
            if -NAV_DWA_MIN_V_ABS_MPS < v < NAV_DWA_MIN_V_ABS_MPS:
                v += NAV_DWA_V_RESO_MPS
                continue
            w = w_min
            while w <= w_max + 1.0e-6:
                sample = state
                t = 0.0
                while t <= NAV_DWA_PREDICT_TIME_S + 1.0e-9:
                    sample = self.motion(sample, v, w, NAV_DWA_DT_S)
                    t += NAV_DWA_DT_S
                obs_cost = self.trajectory_obstacle_cost(state, v, w, near)
                if obs_cost < 1.0e9:
                    goal_cost = math.hypot(self.sub_goal[0] - sample[0], self.sub_goal[1] - sample[1])
                    vel_cost = NAV_DWA_V_MAX_MPS - v
                    score = NAV_DWA_ALPHA * goal_cost + NAV_DWA_BETA * vel_cost + NAV_DWA_GAMMA * obs_cost
                    if score < best.score:
                        best = Twist(v, w, True, score)
                w += NAV_DWA_W_RESO_RPS
            v += NAV_DWA_V_RESO_MPS
        return best


class Simulator:
    def __init__(
        self,
        seed: Optional[int] = None,
        matching: bool = True,
        warmup_steps: int = 8,
        fixed_course: bool = True,
    ) -> None:
        self.fixed_course = fixed_course
        self.world = MazeWorld(seed, fixed_course=fixed_course)
        self.slam = Slam(matching)
        self.astar = AStar(self.slam)
        self.dwa = DWA(self.slam, self.astar)
        sx, sy = grid_to_world(*self.world.start_g)
        gx, gy = grid_to_world(*self.world.goal_g)
        self.goal_mm = (gx, gy)
        self.true_x_m = sx / 1000.0
        self.true_y_m = sy / 1000.0
        self.true_th = 0.0
        self.odom = Pose(sx, sy, 0)
        self.odom_bias_dist = 1.018
        self.odom_bias_turn = 1.035
        self.odom_lat_bias = 0.002
        self.twist = Twist()
        self.path: List[Tuple[int, int]] = []
        self.step_count = 0
        self.warmup_steps = max(0, warmup_steps)
        self.done = False
        self.collision = False
        self.true_trace: List[Tuple[float, float]] = [(self.true_x_m, self.true_y_m)]
        self.slam_trace: List[Tuple[float, float]] = [(sx / 1000.0, sy / 1000.0)]

    def lidar_scan(self) -> List[Tuple[int, bool, bool]]:
        scan = []
        for i in range(LIDAR_SCAN_POINTS_PER_SCAN):
            angle = self.true_th + NAV_LIDAR_YAW_OFFSET_MRAD / 1000.0 + i * LIDAR_SCAN_ANGLE_STEP_RAD
            dist, hit = self.world.raycast_mm(self.true_x_m * 1000.0, self.true_y_m * 1000.0, angle)
            if hit:
                dist = max(0, dist + random.randint(-12, 12))
            valid = hit and random.random() > 0.01
            scan.append((dist, True, valid))
        return scan

    def update_odom(self, v: float, w: float, dt: float) -> None:
        theta = self.odom.theta_mrad / 1000.0
        odom_v = v * self.odom_bias_dist
        odom_w = w * self.odom_bias_turn + self.odom_lat_bias
        self.odom.x_mm += round_int(odom_v * dt * math.cos(theta) * 1000.0)
        self.odom.y_mm += round_int(odom_v * dt * math.sin(theta) * 1000.0)
        self.odom.theta_mrad = round_int(norm_angle(theta + odom_w * dt) * 1000.0)

    def move_true(self, v: float, w: float, dt: float) -> None:
        nx = self.true_x_m + v * dt * math.cos(self.true_th)
        ny = self.true_y_m + v * dt * math.sin(self.true_th)
        nth = norm_angle(self.true_th + w * dt)
        if self.world.pose_collides(nx, ny):
            self.collision = True
            self.twist = Twist()
            return
        self.true_x_m, self.true_y_m, self.true_th = nx, ny, nth

    def step(self) -> None:
        if self.done or self.collision:
            return
        scan = self.lidar_scan()
        self.slam.update_from_scan(scan, self.odom)

        if self.step_count < self.warmup_steps:
            self.twist = Twist()
            self.step_count += 1
            self.true_trace.append((self.true_x_m, self.true_y_m))
            self.slam_trace.append((self.slam.pose.x_mm / 1000.0, self.slam.pose.y_mm / 1000.0))
            return

        if (not self.path) or (self.step_count % max(1, NAV_DWA_ASTAR_REPLAN_MS // NAV_DWA_UPDATE_MS) == 0):
            self.path = self.astar.plan_world((self.slam.pose.x_mm, self.slam.pose.y_mm), self.goal_mm, block_unknown=False)

        self.twist = self.dwa.compute(self.slam.pose, self.twist, self.goal_mm, self.path)
        if not self.twist.valid:
            self.twist = Twist(0.05, 0.8, True, 0.0)

        dt = NAV_DWA_UPDATE_MS / 1000.0
        self.move_true(self.twist.v_mps, self.twist.w_rps, dt)
        self.update_odom(self.twist.v_mps, self.twist.w_rps, dt)
        self.step_count += 1
        if self.step_count % 2 == 0:
            self.true_trace.append((self.true_x_m, self.true_y_m))
            self.slam_trace.append((self.slam.pose.x_mm / 1000.0, self.slam.pose.y_mm / 1000.0))
            self.true_trace = self.true_trace[-600:]
            self.slam_trace = self.slam_trace[-600:]
        if math.hypot(self.true_x_m - self.goal_mm[0] / 1000.0, self.true_y_m - self.goal_mm[1] / 1000.0) <= NAV_DWA_GOAL_REACH_M:
            self.done = True


class App:
    SCALE = 7

    def __init__(self, sim: Simulator) -> None:
        self.sim = sim
        self.paused = False
        self.root = tk.Tk()
        self.root.title("FinalWork7.0 Hardware Algorithm Simulator")
        size = NAV_MAP_W * self.SCALE
        self.canvas = tk.Canvas(self.root, width=size, height=size, bg="#1e1f22", highlightthickness=0)
        self.canvas.grid(row=0, column=0, columnspan=4, padx=10, pady=10)
        self.info = tk.StringVar()
        tk.Label(self.root, textvariable=self.info, justify="left", font=("Consolas", 10)).grid(row=1, column=0, columnspan=4, sticky="w", padx=10)
        tk.Button(self.root, text="Pause/Resume", command=self.toggle).grid(row=2, column=0, sticky="ew", padx=4, pady=8)
        tk.Button(self.root, text="New Maze", command=self.reset).grid(row=2, column=1, sticky="ew", padx=4, pady=8)
        tk.Button(self.root, text="Toggle Matching", command=self.toggle_match).grid(row=2, column=2, sticky="ew", padx=4, pady=8)
        tk.Button(self.root, text="Quit", command=self.root.destroy).grid(row=2, column=3, sticky="ew", padx=4, pady=8)
        self.root.after(10, self.tick)

    def reset(self) -> None:
        self.sim = Simulator(
            seed=None,
            matching=self.sim.slam.matching,
            warmup_steps=self.sim.warmup_steps,
            fixed_course=self.sim.fixed_course,
        )

    def toggle(self) -> None:
        self.paused = not self.paused

    def toggle_match(self) -> None:
        self.sim.slam.matching = not self.sim.slam.matching

    def to_canvas(self, x_m: float, y_m: float) -> Tuple[float, float]:
        gx = (x_m * 1000.0 + NAV_MAP_ORIGIN_X_MM) / NAV_MAP_RES_MM
        gy = (y_m * 1000.0 + NAV_MAP_ORIGIN_Y_MM) / NAV_MAP_RES_MM
        return gx * self.SCALE, (NAV_MAP_H - gy) * self.SCALE

    def draw_polyline(self, pts: Iterable[Tuple[float, float]], color: str, width: int = 2) -> None:
        flat: List[float] = []
        for x, y in pts:
            cx, cy = self.to_canvas(x, y)
            flat.extend([cx, cy])
        if len(flat) >= 4:
            self.canvas.create_line(*flat, fill=color, width=width, smooth=True)

    def draw_robot(self, x_m: float, y_m: float, theta: float, color: str) -> None:
        cx, cy = self.to_canvas(x_m, y_m)
        r = NAV_DWA_ROBOT_RADIUS_M * 1000.0 / NAV_MAP_RES_MM * self.SCALE
        self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r, outline=color, width=2)
        hx = cx + math.cos(theta) * r * 1.5
        hy = cy - math.sin(theta) * r * 1.5
        self.canvas.create_line(cx, cy, hx, hy, fill=color, width=2)

    def redraw(self) -> None:
        c = self.canvas
        c.delete("all")
        s = self.SCALE
        for gy in range(NAV_MAP_H):
            for gx in range(NAV_MAP_W):
                x0 = gx * s
                y0 = (NAV_MAP_H - gy - 1) * s
                idx = index(gx, gy)
                if self.sim.world.occ[idx]:
                    c.create_rectangle(x0, y0, x0 + s, y0 + s, fill="#3a3d42", outline="")
                cell = self.sim.slam.cell(idx)
                if cell == SLAM_OCC:
                    c.create_rectangle(x0 + 1, y0 + 1, x0 + s - 1, y0 + s - 1, fill="#d86b63", outline="")
                elif cell == SLAM_FREE:
                    c.create_rectangle(x0 + 2, y0 + 2, x0 + s - 2, y0 + s - 2, fill="#f0ead6", outline="")

        if self.sim.path:
            self.draw_polyline([(x / 1000.0, y / 1000.0) for x, y in self.sim.path], "#2f80ed", 3)
        self.draw_polyline(self.sim.true_trace, "#32d583", 2)
        self.draw_polyline(self.sim.slam_trace, "#f7b955", 2)

        gx, gy = self.sim.goal_mm
        gcx, gcy = self.to_canvas(gx / 1000.0, gy / 1000.0)
        c.create_oval(gcx - 7, gcy - 7, gcx + 7, gcy + 7, fill="#2f80ed", outline="")
        sgx, sgy = self.sim.dwa.sub_goal
        scx, scy = self.to_canvas(sgx, sgy)
        c.create_oval(scx - 5, scy - 5, scx + 5, scy + 5, fill="#a855f7", outline="")
        self.draw_robot(self.sim.true_x_m, self.sim.true_y_m, self.sim.true_th, "#32d583")
        self.draw_robot(self.sim.slam.pose.x_mm / 1000.0, self.sim.slam.pose.y_mm / 1000.0, self.sim.slam.pose.theta_mrad / 1000.0, "#f7b955")

        err = math.hypot(self.sim.true_x_m - self.sim.slam.pose.x_mm / 1000.0, self.sim.true_y_m - self.sim.slam.pose.y_mm / 1000.0)
        goal_d = math.hypot(self.sim.true_x_m - gx / 1000.0, self.sim.true_y_m - gy / 1000.0)
        st = self.sim.slam.match_stats
        mode = "DONE" if self.sim.done else "COLLISION" if self.sim.collision else "WARMUP" if self.sim.step_count < self.sim.warmup_steps else "RUN" if not self.paused else "PAUSE"
        self.info.set(
            f"course={'5x5 fixed' if self.sim.fixed_course else 'random'}  seed={self.sim.world.seed}  "
            f"mode={mode}  matching={'ON' if self.sim.slam.matching else 'OFF'}  "
            f"step={self.sim.step_count}  warmup={self.sim.warmup_steps}  coverage={self.sim.slam.coverage_pct}%  goal={goal_d:.2f}m\n"
            f"pose_err={err:.2f}m  v={self.sim.twist.v_mps:.2f}m/s  w={self.sim.twist.w_rps:.2f}rad/s  "
            f"A*: points={len(self.sim.path)} expanded={self.sim.astar.expanded_nodes} inflated={self.sim.astar.inflated_cells}\n"
            f"match: accepted={int(st.accepted)} dx={st.dx_mm} dy={st.dy_mm} dtheta={st.dtheta_mrad}mrad "
            f"score={st.best_score} odom={st.odom_score} used={st.used_points} occ={st.occupied_cells}\n"
            "colors: gray=true maze, cream=SLAM free, red=SLAM occupied, green=true robot/path, yellow=SLAM pose/path, blue=A* goal/path, purple=DWA local goal"
        )

    def tick(self) -> None:
        if not self.paused:
            for _ in range(2):
                self.sim.step()
        self.redraw()
        self.root.after(80, self.tick)

    def run(self) -> None:
        self.root.mainloop()


def main() -> None:
    parser = argparse.ArgumentParser(description="Visual simulator for FinalWork7.0 SLAM/A*/DWA core algorithms.")
    parser.add_argument("--seed", type=int, default=None, help="random maze seed")
    parser.add_argument("--random-maze", action="store_true", help="use the old random non-looping maze instead of the fixed 5x5 course")
    parser.add_argument("--no-match", action="store_true", help="disable scan-to-map matching")
    parser.add_argument("--warmup", type=int, default=8, help="static scan frames before motion starts")
    args = parser.parse_args()
    App(
        Simulator(
            seed=args.seed,
            matching=not args.no_match,
            warmup_steps=args.warmup,
            fixed_course=not args.random_maze,
        )
    ).run()


if __name__ == "__main__":
    main()
