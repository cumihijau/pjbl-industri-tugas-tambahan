"""Kinematika Forward (FK) dan Inverse (IK) geometrik Dobot Magician.

Modul ini murni perhitungan matematika (tanpa memanggil simulator).
Seluruh dimensi link dan batas sendi diterima dari pembacaan scene via kelas Robot.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class DobotGeometry:
    """Parameter geometri dan batas sendi Dobot yang dibaca dari scene."""

    r_shoulder: float
    z_shoulder: float
    L2: float
    L3: float
    tool_offset_r: float
    tool_offset_z: float
    joint_limits_deg: Tuple[Tuple[float, float], ...]

    @classmethod
    def from_robot(cls, robot: object) -> "DobotGeometry":
        """Bangun DobotGeometry langsung dari hasil pengukuran scene kelas Robot."""
        g: Dict[str, object] = robot.get_geometry()
        limits = tuple(
            (float(lo), float(hi)) for lo, hi in robot.get_joint_limits(deg=True)
        )
        return cls(
            r_shoulder=float(g["r_shoulder"]),
            z_shoulder=float(g["z_shoulder"]),
            L2=float(g["L2"]),
            L3=float(g["L3"]),
            tool_offset_r=float(g["tool_offset_r"]),
            tool_offset_z=float(g["tool_offset_z"]),
            joint_limits_deg=limits,
        )


class DobotKinematics:
    """Forward Kinematics dan Inverse Kinematics geometrik Dobot 3+1 DOF."""

    def __init__(self, geom: DobotGeometry) -> None:
        self.geom = geom

    def within_limits(self, q_deg: Sequence[float], tol_deg: float = 1e-6) -> bool:
        """Periksa apakah sudut sendi berada dalam batas sendi dari scene."""
        for val, (lo, hi) in zip(q_deg, self.geom.joint_limits_deg):
            if val < lo - tol_deg or val > hi + tol_deg:
                return False
        return True

    def fk(self, q: Sequence[float], deg: bool = True) -> np.ndarray:
        """Hitung posisi TCP [x, y, z] (meter) di frame robot dari sudut sendi.

        Konvensi sudut (terverifikasi dari scene):
        - q1: yaw base terhadap +Z_robot (rad atau deg)
        - q2: pitch lengan atas dari vertikal (+Z_robot) ke arah depan (+r)
        - q3: pitch lengan bawah absolut dari horizontal (+r) ke bawah (-Z_robot)
        """
        q_rad = np.radians(q[:3]) if deg else np.asarray(q[:3], dtype=float)
        q1, q2, q3 = float(q_rad[0]), float(q_rad[1]), float(q_rad[2])

        g = self.geom
        r = (
            g.r_shoulder
            + g.L2 * math.sin(q2)
            + g.L3 * math.cos(q3)
            + g.tool_offset_r
        )
        z = (
            g.z_shoulder
            + g.L2 * math.cos(q2)
            - g.L3 * math.sin(q3)
            + g.tool_offset_z
        )
        x = r * math.cos(q1)
        y = r * math.sin(q1)
        return np.array([x, y, z], dtype=float)

    def ik(
        self,
        target_robot: Sequence[float],
        deg: bool = True,
        check_limits: bool = True,
    ) -> np.ndarray:
        """Hitung sudut sendi (q1, q2, q3) secara geometrik (closed-form).

        Menggunakan hukum kosinus pada bidang vertikal (r_w, z_w) dengan
        konfigurasi standar Dobot (elbow-up).
        """
        x, y, z = float(target_robot[0]), float(target_robot[1]), float(target_robot[2])
        g = self.geom

        r = math.hypot(x, y)
        if r < 1e-9:
            raise ValueError("Target tepat di sumbu pusat base (singularitas q1).")
        q1 = math.atan2(y, x)

        rw = r - g.r_shoulder - g.tool_offset_r
        zw = z - g.z_shoulder - g.tool_offset_z
        d = math.hypot(rw, zw)

        d_max = g.L2 + g.L3
        d_min = abs(g.L2 - g.L3)
        if d > d_max + 1e-9 or d < d_min - 1e-9 or d < 1e-9:
            raise ValueError(
                f"Target di luar jangkauan mekanis: d={d:.5f} m, rentang=[{d_min:.5f}, {d_max:.5f}] m."
            )

        cos_alpha = (g.L2**2 + d**2 - g.L3**2) / (2.0 * g.L2 * d)
        cos_alpha = min(1.0, max(-1.0, cos_alpha))
        alpha = math.acos(cos_alpha)
        psi = math.atan2(zw, rw)

        # Cabang utama: elbow-up (q2 = pi/2 - psi - alpha), alternatif: elbow-down
        candidates = []
        for sign in (1.0, -1.0):
            q2 = (math.pi / 2.0) - psi - sign * alpha
            q3 = math.atan2(
                g.L2 * math.cos(q2) - zw,
                rw - g.L2 * math.sin(q2),
            )
            q_deg = np.degrees([q1, q2, q3])
            if not check_limits or self.within_limits(q_deg):
                return q_deg if deg else np.array([q1, q2, q3], dtype=float)
            candidates.append(q_deg)

        raise ValueError(
            f"Target {target_robot} menghasilkan sudut di luar batas sendi scene: "
            f"kandidat={[np.round(c, 2).tolist() for c in candidates]}"
        )
