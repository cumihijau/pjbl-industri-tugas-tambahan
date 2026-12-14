"""Persepsi sonar Pioneer P3DX: transformasi 16 bacaan sonar ke frame robot & dunia.

Menggunakan matriks transformasi homogen 2D (MP1), tanpa memanggil simulator.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np

from src.soal2.robot import SonarMount


@dataclass(frozen=True)
class SonarPoint:
    """Satu titik rintangan hasil konversi bacaan sonar."""

    sonar_idx: int
    dist_m: float
    x_robot_m: float
    y_robot_m: float
    clearance_m: float


def transform_sensor_to_robot(mount: SonarMount, dist_m: float) -> Tuple[float, float]:
    """Transformasi titik deteksi sonar (jarak d di sumbu +x_sensor) ke frame robot."""
    c = math.cos(mount.angle_rad)
    s = math.sin(mount.angle_rad)
    t_rs = np.array(
        [
            [c, -s, mount.x_m],
            [s, c, mount.y_m],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
    p_r = t_rs @ np.array([dist_m, 0.0, 1.0], dtype=float)
    return float(p_r[0]), float(p_r[1])


def robot_to_world_point(
    pose: Tuple[float, float, float], x_robot: float, y_robot: float
) -> Tuple[float, float]:
    """Transformasi titik di frame robot ke frame dunia pada pose (x, y, theta)."""
    px, py, theta = pose
    c = math.cos(theta)
    s = math.sin(theta)
    t_wr = np.array(
        [
            [c, -s, px],
            [s, c, py],
            [0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
    p_w = t_wr @ np.array([x_robot, y_robot, 1.0], dtype=float)
    return float(p_w[0]), float(p_w[1])


def chassis_clearance(
    x_robot: float, y_robot: float, half_length_m: float, half_width_m: float
) -> float:
    """Jarak terdekat dari kotak bodi robot ke titik rintangan (meter)."""
    dx = max(0.0, abs(x_robot) - half_length_m)
    dy = max(0.0, abs(y_robot) - half_width_m)
    return math.hypot(dx, dy)


def sonars_to_obstacle_points(
    readings: Sequence[Tuple[bool, float]],
    mounts: Sequence[SonarMount],
    chassis_length_m: float,
    chassis_width_m: float,
    max_usable_range_m: float = 0.99,
) -> List[SonarPoint]:
    """Konversi 16 bacaan sonar terdeteksi menjadi daftar SonarPoint di frame robot."""
    half_l = 0.5 * chassis_length_m
    half_w = 0.5 * chassis_width_m
    points: List[SonarPoint] = []
    for (detected, dist), m in zip(readings, mounts):
        if not detected or dist > max_usable_range_m:
            continue
        xr, yr = transform_sensor_to_robot(m, dist)
        clr = chassis_clearance(xr, yr, half_l, half_w)
        points.append(
            SonarPoint(
                sonar_idx=m.index,
                dist_m=float(dist),
                x_robot_m=xr,
                y_robot_m=yr,
                clearance_m=clr,
            )
        )
    return points


def min_obstacle_clearance(points: Sequence[SonarPoint], default_m: float = 1.0) -> float:
    """Ambil jarak aman minimum dari tepi bodi robot ke rintangan terdeteksi."""
    if not points:
        return default_m
    return min(p.clearance_m for p in points)
