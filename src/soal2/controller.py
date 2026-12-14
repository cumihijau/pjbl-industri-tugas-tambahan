"""Kinematika diferensial dan pengendali go-to-goal Pioneer P3DX (tanpa simulator)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Tuple


def wrap_to_pi(angle_rad: float) -> float:
    """Normalisasi sudut ke rentang [-pi, pi]."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


@dataclass(frozen=True)
class DiffDriveGeometry:
    """Parameter kinematika diferensial yang dibaca dari scene."""

    wheel_radius_m: float
    wheelbase_m: float
    robot_radius_m: float

    @classmethod
    def from_robot(cls, robot: object) -> "DiffDriveGeometry":
        g: Dict[str, float] = robot.get_geometry()
        return cls(
            wheel_radius_m=float(g["wheel_radius_m"]),
            wheelbase_m=float(g["wheelbase_m"]),
            robot_radius_m=float(g["robot_bounding_radius_m"]),
        )


@dataclass(frozen=True)
class GoToGoalConfig:
    """Parameter penalaan pengendali go-to-goal."""

    k_rho: float = 1.10
    k_alpha: float = 2.80
    v_max_m_s: float = 0.55
    omega_max_rad_s: float = 2.20
    wheel_max_rad_s: float = 8.0
    turn_only_deg: float = 65.0
    goal_tolerance_m: float = 0.05


def vw_to_wheels(
    v_m_s: float, omega_rad_s: float, geom: DiffDriveGeometry
) -> Tuple[float, float]:
    """Konversi kecepatan linear & angular (v, omega) -> (omega_L, omega_R)."""
    r = geom.wheel_radius_m
    half_l = 0.5 * geom.wheelbase_m
    w_l = (v_m_s - half_l * omega_rad_s) / r
    w_r = (v_m_s + half_l * omega_rad_s) / r
    return w_l, w_r


def wheels_to_vw(
    w_l: float, w_r: float, geom: DiffDriveGeometry
) -> Tuple[float, float]:
    """Konversi (omega_L, omega_R) -> (v, omega)."""
    r = geom.wheel_radius_m
    v = 0.5 * r * (w_r + w_l)
    omega = (r / geom.wheelbase_m) * (w_r - w_l)
    return v, omega


def clamp_wheel_pair(
    w_l: float, w_r: float, max_wheel_rad_s: float
) -> Tuple[float, float]:
    """Skalakan pasangan kecepatan roda secara proporsional bila melebihi batas."""
    peak = max(abs(w_l), abs(w_r))
    if peak > max_wheel_rad_s and peak > 1e-9:
        scale = max_wheel_rad_s / peak
        return w_l * scale, w_r * scale
    return w_l, w_r


def go_to_goal_step(
    pose: Tuple[float, float, float],
    goal_xy: Tuple[float, float],
    geom: DiffDriveGeometry,
    cfg: GoToGoalConfig,
) -> Tuple[float, float, float, float, float, bool]:
    """Hitung satu langkah kendali go-to-goal.

    Mengembalikan (v, omega, w_l, w_r, jarak_m, sampai).
    """
    x, y, theta = pose
    gx, gy = goal_xy
    dx = gx - x
    dy = gy - y
    rho = math.hypot(dx, dy)

    if rho <= cfg.goal_tolerance_m:
        return 0.0, 0.0, 0.0, 0.0, rho, True

    theta_goal = math.atan2(dy, dx)
    alpha = wrap_to_pi(theta_goal - theta)

    omega = max(-cfg.omega_max_rad_s, min(cfg.omega_max_rad_s, cfg.k_alpha * alpha))
    if abs(math.degrees(alpha)) > cfg.turn_only_deg:
        v = 0.0
    else:
        v = min(cfg.v_max_m_s, cfg.k_rho * rho) * max(0.0, math.cos(alpha))

    w_l, w_r = vw_to_wheels(v, omega, geom)
    w_l, w_r = clamp_wheel_pair(w_l, w_r, cfg.wheel_max_rad_s)
    v_eff, omega_eff = wheels_to_vw(w_l, w_r, geom)
    return v_eff, omega_eff, w_l, w_r, rho, False
