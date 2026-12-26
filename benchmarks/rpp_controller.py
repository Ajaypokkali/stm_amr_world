#!/usr/bin/env python3
"""
Stage 2+: Regulated Pure Pursuit + 39-Sector Polar Fusion (d_hard vs d_soft) + Wall-Escape.
Pure scalar math -> 1:1 portable to C on STM32N6.
"""
import math


class RegulatedPurePursuit:
    def __init__(
        self,
        v_max: float = 0.38,
        v_min: float = 0.08,
        w_max: float = 1.10,
        lookahead_min: float = 0.50,
        lookahead_max: float = 0.90,
        lookahead_time: float = 1.8,
        min_turn_radius: float = 0.90,
        d_stop: float = 0.32,
        barrier_gain: float = 0.65,
        goal_tol: float = 0.28,
        rotate_enter_rad: float = math.radians(45.0),
        rotate_exit_rad: float = math.radians(20.0),
    ):
        self.v_max = v_max
        self.v_min = v_min
        self.w_max = w_max
        self.ld_min = lookahead_min
        self.ld_max = lookahead_max
        self.ld_time = lookahead_time
        self.r_min = min_turn_radius
        self.d_stop = d_stop
        self.k_barrier = barrier_gain
        self.goal_tol = goal_tol
        self.rot_enter = rotate_enter_rad
        self.rot_exit = rotate_exit_rad
        self._rotating = False
        self._last_v = 0.0

        # Stall / oscillation escape state (20 Hz ticks)
        self._progress_anchor = None
        self._stall_ticks = 0
        self._escape_ticks = 0
        self._escape_dir = 1.0

        # Early lane commitment hysteresis (-1.0 = right, 0.0 = none, +1.0 = left)
        self._lane_bias = 0.0
        self.last_left_clear = 4.0
        self.last_right_clear = 4.0

    def _find_lookahead(self, rx, ry, path, ld):
        if len(path) == 1:
            return path[0]

        best_seg = 0
        best_t = 0.0
        best_d2 = float("inf")
        for i in range(len(path) - 1):
            ax, ay = path[i]
            bx, by = path[i + 1]
            dx, dy = bx - ax, by - ay
            ab2 = dx * dx + dy * dy
            t = 0.0 if ab2 < 1e-9 else max(0.0, min(1.0, ((rx - ax) * dx + (ry - ay) * dy) / ab2))
            px, py = ax + t * dx, ay + t * dy
            d2 = (px - rx) ** 2 + (py - ry) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_seg = i
                best_t = t

        for i in range(best_seg, len(path) - 1):
            ax, ay = path[i]
            bx, by = path[i + 1]
            dx, dy = bx - ax, by - ay
            a = dx * dx + dy * dy
            if a < 1e-9:
                continue
            fx, fy = ax - rx, ay - ry
            b = 2.0 * (fx * dx + fy * dy)
            c = fx * fx + fy * fy - ld * ld
            disc = b * b - 4.0 * a * c
            if disc < 0.0:
                continue
            sqrt_d = math.sqrt(disc)
            t_min = best_t if i == best_seg else 0.0
            for t in ((-b + sqrt_d) / (2.0 * a), (-b - sqrt_d) / (2.0 * a)):
                if t_min <= t <= 1.0:
                    return ax + t * dx, ay + t * dy

        gx, gy = path[-1]
        if math.hypot(gx - rx, gy - ry) <= ld:
            return gx, gy
        ax, ay = path[best_seg]
        bx, by = path[best_seg + 1]
        seg_len = math.hypot(bx - ax, by - ay)
        t_adv = min(1.0, best_t + (ld / max(seg_len, 1e-3)))
        return ax + t_adv * (bx - ax), ay + t_adv * (by - ay)

    def _polar_fusion(
        self,
        scan_ranges,
        angle_min,
        angle_inc,
        vis_ranges=None,
        vis_angle_min=-0.759,
        vis_angle_inc=0.084,
    ):
        n_sec = 39
        sec_w = math.radians(5.0)
        sec_hard = [5.0] * n_sec
        sec_soft = [5.0] * n_sec
        front_hard = 5.0
        front_soft = 5.0

        # 1. Populate d_hard from physical ToF / ultrasonic ring
        if scan_ranges:
            for i, r in enumerate(scan_ranges):
                if not math.isfinite(r) or r <= 0.05:
                    continue
                ang = angle_min + i * angle_inc
                if abs(ang) <= math.radians(22.0) and r < front_hard:
                    front_hard = r
                idx = int((ang + math.radians(97.5)) / sec_w)
                if 0 <= idx < n_sec and r < sec_hard[idx]:
                    sec_hard[idx] = r

        for idx in range(n_sec):
            sec_soft[idx] = sec_hard[idx]
        front_soft = front_hard

        # 2. Fuse camera floor-vision into d_soft only (never into d_hard)
        if vis_ranges:
            for i, r in enumerate(vis_ranges):
                if not math.isfinite(r) or r <= 0.15 or r >= 3.95:
                    continue
                ang = vis_angle_min + i * vis_angle_inc
                if abs(ang) <= math.radians(20.0) and r < front_soft:
                    front_soft = r
                idx = int((ang + math.radians(97.5)) / sec_w)
                if 0 <= idx < n_sec and r < sec_soft[idx]:
                    sec_soft[idx] = r

        # 3. Compute side clearances (from d_soft) + two-tier VFH repulsion
        left_rep = 0.0
        right_rep = 0.0
        left_sum = 0.0
        right_sum = 0.0
        left_n = 0
        right_n = 0

        for idx in range(n_sec):
            ang = -math.radians(97.5) + (idx + 0.5) * sec_w
            dh = sec_hard[idx]
            ds = sec_soft[idx]

            if math.radians(15.0) <= ang <= math.radians(70.0):
                left_sum += min(ds, 4.0)
                left_n += 1
            elif -math.radians(70.0) <= ang <= -math.radians(15.0):
                right_sum += min(ds, 4.0)
                right_n += 1

            if abs(ang) > math.radians(55.0):
                continue

            # Close physical repulsion (d_hard < 1.15 m)
            if dh < 1.15:
                w_h = (1.15 - dh) / 1.15
                if ang > 0.0:
                    left_rep += 1.2 * w_h
                else:
                    right_rep += 1.2 * w_h

            # Early camera/soft repulsion (d_soft < 2.40 m)
            if ds < 2.40:
                w_s = (2.40 - ds) / 2.40
                if ang > 0.0:
                    left_rep += 0.55 * w_s
                else:
                    right_rep += 0.55 * w_s

        left_clear = left_sum / max(left_n, 1)
        right_clear = right_sum / max(right_n, 1)
        self.last_left_clear = left_clear
        self.last_right_clear = right_clear

        nudge = max(-0.45, min(0.45, 0.14 * (right_rep - left_rep)))
        return front_hard, front_soft, nudge, left_clear, right_clear

    def _reset_escape(self):
        self._progress_anchor = None
        self._stall_ticks = 0
        self._escape_ticks = 0
        self._lane_bias = 0.0

    def compute(
        self,
        rx: float,
        ry: float,
        ryaw: float,
        path: list,
        scan_ranges=None,
        angle_min: float = -1.70,
        angle_inc: float = 0.01745,
        vis_ranges=None,
        vis_angle_min: float = -0.759,
        vis_angle_inc: float = 0.084,
        ped_speed_scale: float = 1.0,
        ped_lat_offset: float = 0.0,
        hold: bool = False,
    ):
        if hold or not path:
            self._last_v = 0.0
            self._reset_escape()
            return 0.0, 0.0, "HOLD"

        gx, gy = path[-1]
        dist_goal = math.hypot(gx - rx, gy - ry)
        if dist_goal <= self.goal_tol:
            self._last_v = 0.0
            self._rotating = False
            self._reset_escape()
            return 0.0, 0.0, "GOAL_REACHED"

        front_hard, front_soft, vfh_nudge, left_clear, right_clear = self._polar_fusion(
            scan_ranges, angle_min, angle_inc, vis_ranges, vis_angle_min, vis_angle_inc
        )

        # Committed wall-escape maneuver (driven only by physical stalls / d_hard)
        if self._escape_ticks > 0:
            self._escape_ticks -= 1
            if self._escape_ticks >= 10:
                v_esc, w_esc = -0.22, 0.25 * self._escape_dir
            else:
                v_esc, w_esc = 0.0, 0.90 * self._escape_dir
            self._last_v = 0.0
            if self._escape_ticks == 0:
                self._rotating = False
                self._progress_anchor = (rx, ry)
                self._stall_ticks = 0
            return v_esc, w_esc, "ESCAPE_WALL"

        # Progress / oscillation monitor
        if ped_speed_scale <= 0.01:
            self._stall_ticks = 0
            self._progress_anchor = (rx, ry)
        else:
            if self._progress_anchor is None or math.hypot(
                rx - self._progress_anchor[0], ry - self._progress_anchor[1]
            ) > 0.15:
                self._progress_anchor = (rx, ry)
                self._stall_ticks = 0
            else:
                self._stall_ticks += 2 if front_hard <= (self.d_stop + 0.08) else 1
                if self._stall_ticks >= 44:
                    self._escape_dir = 1.0 if left_clear >= right_clear else -1.0
                    self._escape_ticks = 24
                    self._stall_ticks = 0
                    self._rotating = False
                    self._last_v = 0.0
                    return -0.22, 0.25 * self._escape_dir, "ESCAPE_WALL"

        # Early lane commitment from d_soft with hysteresis (prevents center-box wobble)
        if front_soft < 2.25:
            if self._lane_bias == 0.0:
                self._lane_bias = 1.0 if left_clear >= right_clear else -1.0
        elif front_soft > 2.65:
            self._lane_bias = 0.0

        lane_offset = 0.0
        if self._lane_bias != 0.0 and front_soft < 2.40:
            strength = max(0.0, min(1.0, (2.40 - front_soft) / 1.40))
            lane_offset = 0.55 * self._lane_bias * strength

        # Combine lane commitment and pedestrian dodge cleanly (cap total lateral offset)
        total_lat_offset = max(-0.85, min(0.85, ped_lat_offset + (0.0 if abs(ped_lat_offset) > 0.1 else lane_offset)))

        ld = max(self.ld_min, min(self.ld_max, max(self._last_v, 0.25) * self.ld_time))
        tx, ty = self._find_lookahead(rx, ry, path, ld)

        dx, dy = tx - rx, ty - ry
        c, s = math.cos(ryaw), math.sin(ryaw)
        x_l = c * dx + s * dy
        y_l = -s * dx + c * dy + total_lat_offset
        heading_err = math.atan2(y_l, x_l)

        if self._rotating:
            if abs(heading_err) < self.rot_exit:
                self._rotating = False
        elif abs(heading_err) > self.rot_enter:
            self._rotating = True

        if self._rotating:
            w = max(-self.w_max, min(self.w_max, 1.4 * heading_err))
            self._last_v = 0.0
            return 0.0, w, "ROTATE_TO_HEADING"

        l2 = max(x_l * x_l + y_l * y_l, 0.09)
        kappa = (2.0 * y_l) / l2

        v = self.v_max
        abs_k = abs(kappa)
        if abs_k > (1.0 / self.r_min):
            v = min(v, self.v_max * (1.0 / (self.r_min * abs_k)))
        if dist_goal < 0.80:
            v = min(v, max(self.v_min, self.v_max * (dist_goal / 0.80)))

        # Soft speed cap from camera d_soft (slows down smoothly, NEVER stops)
        if front_soft < 1.90:
            soft_scale = max(0.45, min(1.0, (front_soft - 0.40) / 1.50))
            v = min(v, self.v_max * soft_scale)

        # Hard safety barrier from physical d_hard ONLY
        v_barrier = max(0.0, self.k_barrier * (front_hard - self.d_stop))
        v = min(v, v_barrier) * max(0.0, min(1.0, ped_speed_scale))

        if v > 0.0 and v_barrier > 0.0 and ped_speed_scale > 0.0:
            v = max(v, min(self.v_min, v_barrier))

        w = max(-self.w_max, min(self.w_max, v * kappa + vfh_nudge))
        self._last_v = v
        status = "BARRIER_STOP" if v_barrier <= 0.01 else "RPP_TRACK"
        return v, w, status
