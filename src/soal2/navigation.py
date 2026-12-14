"""Algoritma navigasi penghindaran rintangan (APF & Bug2/Wall-Following).

Murni perhitungan matematika (tanpa memanggil simulator).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Sequence, Tuple

import numpy as np

from src.soal2.controller import (
    DiffDriveGeometry,
    clamp_wheel_pair,
    vw_to_wheels,
    wheels_to_vw,
)
from src.soal2.perception import SonarPoint, min_obstacle_clearance


@dataclass(frozen=True)
class APFConfig:
    """Parameter Artificial Potential Field (APF)."""

    k_att: float = 1.20
    d_att_thresh_m: float = 0.35
    k_rep: float = 0.045
    d0_rep_m: float = 0.55
    k_alpha: float = 2.80
    v_max_m_s: float = 0.62
    omega_max_rad_s: float = 2.30
    wheel_max_rad_s: float = 8.8
    turn_only_deg: float = 70.0
    goal_tolerance_m: float = 0.10


def apf_step(
    pose: Tuple[float, float, float],
    goal_xy: Tuple[float, float],
    sonar_points: Sequence[SonarPoint],
    geom: DiffDriveGeometry,
    cfg: APFConfig,
) -> Tuple[float, float, float, float, float, float, bool]:
    """Hitung satu langkah kendali APF.

    Mengembalikan (v, omega, w_l, w_r, jarak_goal_m, min_clearance_m, sampai).
    """
    x, y, theta = pose
    gx, gy = goal_xy
    dx_w = gx - x
    dy_w = gy - y
    rho = math.hypot(dx_w, dy_w)
    min_clr = min_obstacle_clearance(sonar_points, default_m=1.0)

    if rho <= cfg.goal_tolerance_m:
        return 0.0, 0.0, 0.0, 0.0, rho, min_clr, True

    # Transformasi vektor target ke frame robot
    c = math.cos(theta)
    s = math.sin(theta)
    gx_r = c * dx_w + s * dy_w
    gy_r = -s * dx_w + c * dy_w

    # Gaya tarik (conic saat jauh, linear saat dekat)
    denom = max(rho, cfg.d_att_thresh_m)
    f_att = np.array([cfg.k_att * gx_r / denom, cfg.k_att * gy_r / denom], dtype=float)

    # Gaya tolak dari seluruh titik sonar dalam radius d0_rep_m
    f_rep = np.zeros(2, dtype=float)
    active_cnt = 0
    for pt in sonar_points:
        clr = pt.clearance_m
        if clr < cfg.d0_rep_m:
            c_safe = max(clr, 0.04)
            mag = cfg.k_rep * ((1.0 / c_safe) - (1.0 / cfg.d0_rep_m)) / (c_safe**2)
            norm_p = max(math.hypot(pt.x_robot_m, pt.y_robot_m), 1e-6)
            # Arah menjauhi titik rintangan
            f_rep[0] += mag * (-pt.x_robot_m / norm_p)
            f_rep[1] += mag * (-pt.y_robot_m / norm_p)
            active_cnt += 1

    if active_cnt > 1:
        f_rep /= math.sqrt(float(active_cnt))

    f_tot = f_att + f_rep
    if float(np.linalg.norm(f_tot)) < 1e-6:
        f_tot = f_att

    alpha_cmd = math.atan2(float(f_tot[1]), float(f_tot[0]))
    omega = max(-cfg.omega_max_rad_s, min(cfg.omega_max_rad_s, cfg.k_alpha * alpha_cmd))

    if abs(math.degrees(alpha_cmd)) > cfg.turn_only_deg:
        v = 0.0
    else:
        clr_scale = min(1.0, max(0.25, min_clr / 0.35))
        goal_scale = min(1.0, rho / 0.30)
        v = cfg.v_max_m_s * max(0.0, math.cos(alpha_cmd)) * clr_scale * goal_scale

    w_l, w_r = vw_to_wheels(v, omega, geom)
    w_l, w_r = clamp_wheel_pair(w_l, w_r, cfg.wheel_max_rad_s)
    v_eff, omega_eff = wheels_to_vw(w_l, w_r, geom)
    return v_eff, omega_eff, w_l, w_r, rho, min_clr, False


@dataclass(frozen=True)
class HybridConfig:
    """Parameter Hybrid APF + Wall-Following (Bug2)."""

    apf: APFConfig = APFConfig()
    stuck_window_steps: int = 55
    min_progress_m: float = 0.06
    wall_desired_dist_m: float = 0.28
    wall_k_p: float = 2.60
    wall_v_m_s: float = 0.34
    wall_front_thresh_m: float = 0.24
    wall_min_steps: int = 30


class HybridNavigator:
    """Navigasi Hybrid APF + Wall-Following (gaya Bug2) untuk lolos jalan buntu."""

    def __init__(self, geom: DiffDriveGeometry, cfg: HybridConfig | None = None) -> None:
        self.geom = geom
        self.cfg = cfg or HybridConfig()
        self.mode = "APF"
        self.follow_side = 1  # +1 = ikuti dinding di kiri, -1 = di kanan
        self.hit_dist_m = float("inf")
        self.wf_steps = 0
        self._rho_hist: Deque[float] = deque(maxlen=self.cfg.stuck_window_steps)

    def reset_for_goal(self) -> None:
        self.mode = "APF"
        self.hit_dist_m = float("inf")
        self.wf_steps = 0
        self._rho_hist.clear()

    @staticmethod
    def _sector_min_clearance(
        readings: Sequence[Tuple[bool, float]], indices: Sequence[int], default_m: float = 1.0
    ) -> float:
        vals = [readings[i][1] for i in indices if readings[i][0]]
        return min(vals) if vals else default_m

    def step(
        self,
        pose: Tuple[float, float, float],
        goal_xy: Tuple[float, float],
        readings: Sequence[Tuple[bool, float]],
        sonar_points: Sequence[SonarPoint],
    ) -> Tuple[float, float, float, float, float, float, str, bool]:
        """Hitung satu langkah kendali Hybrid APF + Wall-Following."""
        x, y, theta = pose
        gx, gy = goal_xy
        rho = math.hypot(gx - x, gy - y)
        min_clr = min_obstacle_clearance(sonar_points, default_m=1.0)

        if rho <= self.cfg.apf.goal_tolerance_m:
            return 0.0, 0.0, 0.0, 0.0, rho, min_clr, self.mode, True

        # Baca jarak sektor depan (sonar 2,3,4,5), kiri (0,1,15), kanan (6,7,8)
        front_d = self._sector_min_clearance(readings, (2, 3, 4, 5))
        left_d = self._sector_min_clearance(readings, (0, 1, 2))
        right_d = self._sector_min_clearance(readings, (5, 6, 7))

        if self.mode == "APF":
            self._rho_hist.append(rho)
            v, w, wl, wr, _, _, _ = apf_step(pose, goal_xy, sonar_points, self.geom, self.cfg.apf)

            stuck_progress = (
                rho > 0.30
                and len(self._rho_hist) == self.cfg.stuck_window_steps
                and (self._rho_hist[0] - rho) < self.cfg.min_progress_m
            )
            if stuck_progress:
                self.mode = "WALL_FOLLOW"
                self.hit_dist_m = rho
                self.wf_steps = 0
                self._rho_hist.clear()
                # Pilih sisi dinding yang lebih dekat untuk diikuti (belok menjauh ke sisi lebih lapang)
                self.follow_side = 1 if left_d <= right_d else -1
            return v, w, wl, wr, rho, min_clr, self.mode, False

        # Mode WALL_FOLLOW (gaya Bug2)
        self.wf_steps += 1
        side_d = left_d if self.follow_side == 1 else right_d

        # Cek syarat keluar kembali ke APF: lebih dekat ke target & jalur ke target lapang,
        # atau batas waktu wall-follow agar tidak mengitari rintangan bulat kecil selamanya
        alpha_goal = math.atan2(gy - y, gx - x) - theta
        alpha_goal = math.atan2(math.sin(alpha_goal), math.cos(alpha_goal))
        if (
            (
                self.wf_steps >= self.cfg.wall_min_steps
                and rho < self.hit_dist_m - 0.25
                and abs(math.degrees(alpha_goal)) < 50.0
                and front_d > 0.42
            )
            or self.wf_steps >= 220
        ):
            self.mode = "APF"
            v, w, wl, wr, _, _, _ = apf_step(pose, goal_xy, sonar_points, self.geom, self.cfg.apf)
            return v, w, wl, wr, rho, min_clr, self.mode, False

        if front_d < self.cfg.wall_front_thresh_m:
            # Rintangan tepat di depan: putar menjauh dari dinding yang diikuti
            v_cmd = 0.04
            w_cmd = -self.follow_side * 1.40
        else:
            # Jaga jarak sisi ke dinding dengan pembatasan belok agar halus di sudut
            err_side = side_d - self.cfg.wall_desired_dist_m
            err_side = max(-0.25, min(0.35, err_side))
            w_cmd = self.follow_side * self.cfg.wall_k_p * err_side
            w_cmd = max(-1.30, min(1.30, w_cmd))
            v_cmd = self.cfg.wall_v_m_s * max(0.35, 1.0 - 0.45 * abs(w_cmd))

        w_l, w_r = vw_to_wheels(v_cmd, w_cmd, self.geom)
        w_l, w_r = clamp_wheel_pair(w_l, w_r, self.cfg.apf.wheel_max_rad_s)
        v_eff, w_eff = wheels_to_vw(w_l, w_r, self.geom)
        return v_eff, w_eff, w_l, w_r, rho, min_clr, self.mode, False
