#!/usr/bin/env python3
"""
Stage 1: Layered 2D Costmap (loaded from floor_map.yaml/png) + Lazy Theta* + Receding Horizon.
"""
from collections import deque
import heapq
import math
import os
import time
import cv2
import numpy as np
import yaml

LETHAL = 100
NEIGHBORS_8 = [
    (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
    (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
]


class LayeredGridPlanner:
    def __init__(
        self,
        map_yaml_path: str,
        wp_spacing: float = 0.40,
        horizon_m: float = 6.0,
        switch_gain: float = 0.15,
        hits_add: int = 3,
        miss_clr: int = 5,
    ):
        with open(map_yaml_path, "r") as f:
            cfg = yaml.safe_load(f)

        base_dir = os.path.dirname(os.path.abspath(map_yaml_path))
        img_path = os.path.join(base_dir, cfg["image"])
        raw_img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
        if raw_img is None:
            raise FileNotFoundError(f"Could not read map image: {img_path}")

        # Flip vertically so row gy=0 matches origin_y (ROS OccupancyGrid convention)
        raw_img = np.flipud(raw_img)
        self.ny, self.nx = raw_img.shape
        self.res = float(cfg["resolution"])
        self.origin_x = float(cfg["origin"][0])
        self.origin_y = float(cfg["origin"][1])
        self.robot_radius = max(float(cfg.get("robot_radius", 0.24)), 0.36)
        self.soft_halo = float(cfg.get("soft_halo", 0.45))

        self.wp_spacing = wp_spacing
        self.horizon_m = horizon_m
        self.switch_gain = switch_gain
        self.hits_add = hits_add
        self.miss_clr = miss_clr

        self.static_layer = np.zeros((self.ny, self.nx), dtype=np.uint8)
        self.barricade_layer = np.zeros((self.ny, self.nx), dtype=np.uint8)
        self.coverage_layer = np.zeros((self.ny, self.nx), dtype=np.uint8)
        self.combined = np.zeros((self.ny, self.nx), dtype=np.uint8)

        self._barricades = {}
        self._active_path = []
        self._active_goal = None
        self._seq = 0

        self.raw_wall = (raw_img < 128)
        self._inflate_mask_into(self.raw_wall, self.static_layer)
        self._recompute_combined()

    def world_to_grid(self, x: float, y: float):
        gx = int(math.floor((x - self.origin_x) / self.res))
        gy = int(math.floor((y - self.origin_y) / self.res))
        return max(0, min(self.nx - 1, gx)), max(0, min(self.ny - 1, gy))

    def grid_to_world(self, gx: int, gy: int):
        return (
            self.origin_x + (gx + 0.5) * self.res,
            self.origin_y + (gy + 0.5) * self.res,
        )

    def _inflate_mask_into(self, obstacle_mask: np.ndarray, target_layer: np.ndarray):
        target_layer.fill(0)
        if not np.any(obstacle_mask):
            return
        free_u8 = (~obstacle_mask).astype(np.uint8)
        dist_m = cv2.distanceTransform(free_u8, cv2.DIST_L2, 5) * self.res
        target_layer[dist_m <= self.robot_radius] = LETHAL
        halo = (dist_m > self.robot_radius) & (dist_m <= self.robot_radius + self.soft_halo)
        target_layer[halo] = (
            60.0 - 50.0 * (dist_m[halo] - self.robot_radius) / max(self.soft_halo, 1e-3)
        ).astype(np.uint8)

    def update_barricades(self, detections: list):
        """detections: list of (key_str, x, y, radius_m) seen in the current cycle."""
        seen = set()
        for key, x, y, r in detections:
            seen.add(key)
            if key not in self._barricades:
                self._barricades[key] = {"xyr": (x, y, r), "hits": 1, "misses": 0, "active": False}
            else:
                e = self._barricades[key]
                e["xyr"] = (x, y, r)
                e["hits"] += 1
                e["misses"] = 0
                if e["hits"] >= self.hits_add:
                    e["active"] = True

        for key in list(self._barricades.keys()):
            if key not in seen:
                self._barricades[key]["misses"] += 1
                if self._barricades[key]["misses"] >= self.miss_clr:
                    del self._barricades[key]

        mask = np.zeros((self.ny, self.nx), dtype=bool)
        for e in self._barricades.values():
            if not e["active"]:
                continue
            bx, by, br = e["xyr"]
            gx, gy = self.world_to_grid(bx, by)
            rc = int(math.ceil(br / self.res))
            y0, y1 = max(0, gy - rc), min(self.ny, gy + rc + 1)
            x0, x1 = max(0, gx - rc), min(self.nx, gx + rc + 1)
            yy, xx = np.ogrid[y0:y1, x0:x1]
            mask[y0:y1, x0:x1] |= ((xx - gx) ** 2 + (yy - gy) ** 2) <= rc ** 2

        self._inflate_mask_into(mask, self.barricade_layer)
        self._recompute_combined()

    def set_camera_coverage(self, cameras, max_range_m: float = 13.0, hfov_rad: float = 1.05, blind_cost: int = 22):
        """cameras: list of (cx, cy, cyaw) in map frame. Adds soft cost to unmonitored floor cells."""
        covered = np.zeros((self.ny, self.nx), dtype=bool)
        max_steps = int(max_range_m / self.res)
        half_fov = 0.5 * hfov_rad
        n_rays = max(12, int(math.degrees(hfov_rad) / 1.5))
        for cx, cy, cyaw in cameras:
            for k in range(n_rays + 1):
                ang = (cyaw - half_fov) + (hfov_rad * k / n_rays)
                dx = math.cos(ang) * self.res * 0.75
                dy = math.sin(ang) * self.res * 0.75
                wx, wy = cx, cy
                for _ in range(int(max_steps * 1.35)):
                    wx += dx
                    wy += dy
                    gx = int(math.floor((wx - self.origin_x) / self.res))
                    gy = int(math.floor((wy - self.origin_y) / self.res))
                    if not (0 <= gx < self.nx and 0 <= gy < self.ny):
                        break
                    if self.raw_wall[gy, gx]:
                        break
                    covered[gy, gx] = True
        import cv2
        dist_m = cv2.distanceTransform((~covered).astype(np.uint8), cv2.DIST_L2, 5) * self.res
        depth_cost = np.clip(dist_m * 4.5, 0.0, 65.0)
        self.coverage_layer = np.where(covered, 0, depth_cost).astype(np.uint8)
        self._recompute_combined()

    def _recompute_combined(self):
        lethal = (self.static_layer >= LETHAL) | (self.barricade_layer >= LETHAL)
        soft = np.minimum(
            95,
            self.static_layer.astype(np.int16)
            + self.barricade_layer.astype(np.int16)
            + self.coverage_layer.astype(np.int16),
        )
        self.combined = np.where(lethal, LETHAL, soft).astype(np.uint8)

    def _nearest_free(self, gx: int, gy: int, max_r: int = 12):
        if self.combined[gy, gx] < LETHAL:
            return gx, gy
        # Wall-respecting BFS: never snap across a physical wall
        if not self.raw_wall[gy, gx]:
            q = deque([(gx, gy, 0)])
            visited = {(gx, gy)}
            while q:
                cx, cy, d = q.popleft()
                if d >= max_r:
                    continue
                for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    nx_, ny_ = cx + dx, cy + dy
                    if not (0 <= nx_ < self.nx and 0 <= ny_ < self.ny):
                        continue
                    if (nx_, ny_) in visited or self.raw_wall[ny_, nx_]:
                        continue
                    if self.combined[ny_, nx_] < LETHAL:
                        return nx_, ny_
                    visited.add((nx_, ny_))
                    q.append((nx_, ny_, d + 1))
        # Fallback only if the clicked point itself is inside a physical wall
        for r in range(1, max_r + 1):
            best, best_c = None, LETHAL
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if abs(dx) != r and abs(dy) != r:
                        continue
                    nx_, ny_ = gx + dx, gy + dy
                    if 0 <= nx_ < self.nx and 0 <= ny_ < self.ny:
                        c = int(self.combined[ny_, nx_])
                        if c < best_c:
                            best_c, best = c, (nx_, ny_)
            if best is not None:
                return best
        return None

    def _line_of_sight_cost(self, a, b):
        x0, y0 = a
        x1, y1 = b
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        grid = self.combined
        euclid = math.hypot(x1 - x0, y1 - y0)
        max_allowed = LETHAL - 1 if (euclid <= 1.5 or grid[y0, x0] >= 35 or grid[y1, x1] >= 35) else 34
        soft_sum, steps = 0.0, 0
        cx, cy = x0, y0
        while True:
            c = int(grid[cy, cx])
            if c >= LETHAL or c > max_allowed:
                return False, float("inf")
            soft_sum += c
            steps += 1
            if cx == x1 and cy == y1:
                break
            prev_x, prev_y = cx, cy
            e2 = 2 * err
            step_x = e2 > -dy
            step_y = e2 < dx
            if step_x:
                err -= dy
                cx += sx
            if step_y:
                err += dx
                cy += sy
            if step_x and step_y:
                if int(grid[prev_y, cx]) >= LETHAL or int(grid[cy, prev_x]) >= LETHAL:
                    return False, float("inf")
        return True, euclid * (1.0 + (soft_sum / max(steps, 1)) / 50.0)

    def _lazy_theta_star(self, start_xy, goal_xy):
        start = self._nearest_free(*self.world_to_grid(*start_xy))
        goal = self._nearest_free(*self.world_to_grid(*goal_xy))
        if start is None or goal is None:
            return [], float("inf")
        if start == goal:
            return [start_xy, goal_xy], 0.0

        g_score = {start: 0.0}
        parent = {start: start}
        closed = set()
        open_heap = [(math.hypot(goal[0] - start[0], goal[1] - start[1]), start)]
        grid = self.combined
        nx, ny = self.nx, self.ny

        while open_heap:
            _, s = heapq.heappop(open_heap)
            if s in closed:
                continue

            ps = parent[s]
            if ps != s:
                ok, _ = self._line_of_sight_cost(ps, s)
                if not ok:
                    best_g, best_p = float("inf"), None
                    sx, sy = s
                    for dx, dy, step_d in NEIGHBORS_8:
                        nb = (sx + dx, sy + dy)
                        if nb in closed:
                            c_nb = g_score[nb] + step_d * (1.0 + int(grid[sy, sx]) / 50.0)
                            if c_nb < best_g:
                                best_g, best_p = c_nb, nb
                    if best_p is None:
                        continue
                    parent[s], g_score[s] = best_p, best_g

            if s == goal:
                pts = []
                cur = s
                while cur != parent[cur]:
                    pts.append(self.grid_to_world(*cur))
                    cur = parent[cur]
                pts.append(start_xy)
                pts.reverse()
                gx_raw, gy_raw = self.world_to_grid(*goal_xy)
                if grid[gy_raw, gx_raw] < LETHAL:
                    pts[-1] = goal_xy
                return pts, g_score[goal] * self.res

            closed.add(s)
            ps = parent[s]
            g_ps = g_score[ps]
            sx, sy = s
            for dx, dy, _ in NEIGHBORS_8:
                nb = (sx + dx, sy + dy)
                if not (0 <= nb[0] < nx and 0 <= nb[1] < ny):
                    continue
                if nb in closed or grid[nb[1], nb[0]] >= LETHAL:
                    continue
                if dx != 0 and dy != 0:
                    if grid[sy, sx + dx] >= LETHAL or grid[sy + dy, sx] >= LETHAL:
                        continue
                est_c = g_ps + math.hypot(nb[0] - ps[0], nb[1] - ps[1]) * (
                    1.0 + int(grid[nb[1], nb[0]]) / 50.0
                )
                if est_c < g_score.get(nb, float("inf")):
                    g_score[nb] = est_c
                    parent[nb] = ps
                    heapq.heappush(open_heap, (est_c + math.hypot(goal[0] - nb[0], goal[1] - nb[1]), nb))

        return [], float("inf")

    def _resample(self, pts):
        if len(pts) < 2:
            return pts
        dense = [pts[0]]
        for i in range(len(pts) - 1):
            x0, y0 = pts[i]
            x1, y1 = pts[i + 1]
            dist = math.hypot(x1 - x0, y1 - y0)
            if dist < 1e-4:
                continue
            n = max(1, int(math.ceil(dist / self.wp_spacing)))
            for k in range(1, n + 1):
                t = k / n
                dense.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
        return dense

    def _path_is_clear_and_cost(self, start_xy, dense_pts):
        if not dense_pts:
            return False, float("inf")
        best_i = min(range(len(dense_pts)),
                     key=lambda i: (dense_pts[i][0] - start_xy[0]) ** 2 + (dense_pts[i][1] - start_xy[1]) ** 2)
        rem = [start_xy] + dense_pts[best_i + 1:]
        total = 0.0
        for i in range(len(rem) - 1):
            gx, gy = self.world_to_grid(*rem[i + 1])
            c = int(self.combined[gy, gx])
            if c >= LETHAL:
                return False, float("inf")
            total += math.hypot(rem[i + 1][0] - rem[i][0], rem[i + 1][1] - rem[i][1]) * (1.0 + c / 50.0)
        return True, total

    def _slice_horizon(self, start_xy, dense_pts):
        if not dense_pts:
            return []
        best_i = min(range(len(dense_pts)),
                     key=lambda i: (dense_pts[i][0] - start_xy[0]) ** 2 + (dense_pts[i][1] - start_xy[1]) ** 2)
        out = [dense_pts[best_i]]
        acc = 0.0
        for i in range(best_i, len(dense_pts) - 1):
            p0, p1 = dense_pts[i], dense_pts[i + 1]
            acc += math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            out.append(p1)
            if acc >= self.horizon_m:
                break
        return out

    def plan_receding_horizon(self, start_xy, goal_xy):
        self._seq += 1
        goal_changed = (
            self._active_goal is None
            or math.hypot(goal_xy[0] - self._active_goal[0], goal_xy[1] - self._active_goal[1]) > 0.35
        )
        new_sparse, new_cost = self._lazy_theta_star(start_xy, goal_xy)
        new_dense = self._resample(new_sparse)
        if not new_dense:
            self._active_path = []
            return {"seq": self._seq, "hold": True, "horizon": [], "full_path": []}

        if goal_changed or not self._active_path:
            self._active_path = new_dense
            self._active_goal = goal_xy
        else:
            old_ok, old_cost = self._path_is_clear_and_cost(start_xy, self._active_path)
            if (not old_ok) or (new_cost < (1.0 - self.switch_gain) * old_cost):
                self._active_path = new_dense
                self._active_goal = goal_xy

        return {
            "seq": self._seq,
            "hold": False,
            "horizon": self._slice_horizon(start_xy, self._active_path),
            "full_path": self._active_path,
        }

    def to_ros_occupancy_grid(self, stamp, frame_id="map"):
        from nav_msgs.msg import OccupancyGrid
        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.info.resolution = self.res
        msg.info.width = self.nx
        msg.info.height = self.ny
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = self.combined.astype(np.int8).ravel().tolist()
        return msg


if __name__ == "__main__":
    p = LayeredGridPlanner(os.path.expanduser("~/guide_robot_ws/benchmarks/floor_map.yaml"))
    for label, s, g in [
        ("Spawn -> East Lifts", (-20.0, 2.0), (42.0, 2.0)),
        ("Spawn -> Courtyard South", (-20.0, 2.0), (25.0, -17.0)),
        ("Spawn -> South Wing Lift", (-20.0, 2.0), (-38.0, -65.0)),
    ]:
        t0 = time.perf_counter()
        res = p.plan_receding_horizon(s, g)
        print(f"{label}: {len(res['full_path'])} pts, horizon={len(res['horizon'])} pts, {(time.perf_counter()-t0)*1e3:.1f} ms")
