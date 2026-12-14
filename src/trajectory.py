"""Perencanaan trajektori MoveJ (ruang sendi) dan MoveL (garis lurus Kartesian).

Modul ini murni matematika (tanpa memanggil simulator) dengan profil waktu
quintic dan trapesium buatan sendiri.
"""

from __future__ import annotations

import math
from typing import Literal, Optional, Sequence, Tuple

import numpy as np

from src.kinematics import DobotKinematics

ProfileType = Literal["quintic", "trapezoid"]


def time_scale_quintic(t: np.ndarray, duration: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Profil waktu polinomial quintic s(t) in [0, 1] dengan v(0)=v(T)=a(0)=a(T)=0.

    Mengembalikan (s, s_dot, s_ddot).
    """
    if duration <= 0.0:
        raise ValueError("Durasi trajektori harus > 0.")
    tau = np.clip(t / duration, 0.0, 1.0)
    s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
    s_dot = (30.0 * tau**2 - 60.0 * tau**3 + 30.0 * tau**4) / duration
    s_ddot = (60.0 * tau - 180.0 * tau**2 + 120.0 * tau**3) / (duration**2)
    return s, s_dot, s_ddot


def _trapezoid_params(distance: float, v_max: float, a_max: float) -> Tuple[float, float, float, float]:
    """Hitung parameter profil trapesium (T, ta, v_peak, a_eff)."""
    if distance <= 1e-12:
        return 0.0, 0.0, 0.0, 0.0
    if v_max <= 0.0 or a_max <= 0.0:
        raise ValueError("v_max dan a_max harus > 0.")
    d_accel = (v_max**2) / a_max
    if d_accel >= distance:
        # Profil segitiga (tidak sempat mencapai v_max penuh)
        ta = math.sqrt(distance / a_max)
        total_t = 2.0 * ta
        v_peak = a_max * ta
    else:
        ta = v_max / a_max
        total_t = (distance / v_max) + ta
        v_peak = v_max
    return total_t, ta, v_peak, a_max


def time_scale_trapezoid(
    t: np.ndarray, distance: float, v_max: float, a_max: float
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Profil waktu trapesium (LSPB) untuk jarak skalar > 0.

    Mengembalikan (s, s_dot, s_ddot, total_duration).
    """
    total_t, ta, v_peak, a_eff = _trapezoid_params(distance, v_max, a_max)
    if total_t <= 0.0:
        zeros = np.zeros_like(t, dtype=float)
        return np.ones_like(t, dtype=float), zeros, zeros, 0.0

    t_arr = np.clip(t, 0.0, total_t)
    s = np.empty_like(t_arr, dtype=float)
    s_dot = np.empty_like(t_arr, dtype=float)
    s_ddot = np.empty_like(t_arr, dtype=float)

    for i, ti in enumerate(t_arr):
        if ti < ta:
            pos = 0.5 * a_eff * (ti**2)
            vel = a_eff * ti
            acc = a_eff
        elif ti <= total_t - ta:
            pos = 0.5 * a_eff * (ta**2) + v_peak * (ti - ta)
            vel = v_peak
            acc = 0.0
        else:
            rem = total_t - ti
            pos = distance - 0.5 * a_eff * (rem**2)
            vel = a_eff * rem
            acc = -a_eff
        s[i] = pos / distance
        s_dot[i] = vel / distance
        s_ddot[i] = acc / distance
    return s, s_dot, s_ddot, total_t


def _build_time_grid(duration: float, dt: float) -> Tuple[np.ndarray, float]:
    """Susun grid waktu kelipatan dt yang berakhir tepat pada durasi >= 2*dt."""
    n_steps = max(2, int(math.ceil(duration / dt)))
    total_t = n_steps * dt
    t = np.linspace(0.0, total_t, n_steps + 1)
    return t, total_t


def _compute_quintic_duration(distance: float, v_max: float, a_max: float) -> float:
    if distance <= 1e-12:
        return 0.0
    if v_max <= 0.0 or a_max <= 0.0:
        raise ValueError("v_max dan a_max harus > 0.")
    t_v = (15.0 * distance) / (8.0 * v_max)
    t_a = math.sqrt((10.0 / math.sqrt(3.0)) * distance / a_max)
    return max(t_v, t_a)


def plan_move_j(
    q_start_deg: Sequence[float],
    q_end_deg: Sequence[float],
    kin: DobotKinematics,
    dt: float = 0.05,
    v_max_deg_s: float = 90.0,
    a_max_deg_s2: float = 180.0,
    duration: Optional[float] = None,
    profile: ProfileType = "quintic",
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Rencanakan trajektori MoveJ antar dua konfigurasi sendi (derajat).

    Mengembalikan (t_arr, q_traj_deg [N x M], qd_traj_deg_s [N x M]).
    """
    q0 = np.asarray(q_start_deg, dtype=float)
    q1 = np.asarray(q_end_deg, dtype=float)
    if q0.shape != q1.shape:
        raise ValueError("Dimensi q_start dan q_end harus sama.")

    if not kin.within_limits(q0[:3]) or not kin.within_limits(q1[:3]):
        raise ValueError("Titik awal atau akhir MoveJ di luar batas sendi scene.")

    dq = q1 - q0
    max_delta = float(np.max(np.abs(dq)))
    if max_delta < 1e-6:
        t = np.array([0.0, dt], dtype=float)
        q_traj = np.vstack([q1, q1])
        qd_traj = np.zeros_like(q_traj)
        return t, q_traj, qd_traj

    if duration is None:
        if profile == "quintic":
            t_req = _compute_quintic_duration(max_delta, v_max_deg_s, a_max_deg_s2)
        elif profile == "trapezoid":
            t_req, _, _, _ = _trapezoid_params(max_delta, v_max_deg_s, a_max_deg_s2)
        else:
            raise ValueError(f"Profil tidak dikenal: {profile}")
    else:
        t_req = float(duration)

    t, total_t = _build_time_grid(t_req, dt)
    if profile == "quintic":
        s, s_dot, _ = time_scale_quintic(t, total_t)
    elif profile == "trapezoid":
        s, s_dot, _, _ = time_scale_trapezoid(t, max_delta, v_max_deg_s, a_max_deg_s2)
    else:
        raise ValueError(f"Profil tidak dikenal: {profile}")

    q_traj = q0[None, :] + s[:, None] * dq[None, :]
    qd_traj = s_dot[:, None] * dq[None, :]

    for row in q_traj:
        if not kin.within_limits(row[:3]):
            raise ValueError(f"Waypoint MoveJ {row[:3]} melanggar batas sendi.")

    return t, q_traj, qd_traj


def plan_move_l(
    p_start_robot: Sequence[float],
    p_end_robot: Sequence[float],
    kin: DobotKinematics,
    dt: float = 0.05,
    v_max_m_s: float = 0.05,
    a_max_m_s2: float = 0.15,
    duration: Optional[float] = None,
    profile: ProfileType = "quintic",
    q4_start_deg: float = 0.0,
    q4_end_deg: float = 0.0,
    v_joint_max_deg_s: Optional[float] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Rencanakan trajektori MoveL garis lurus di ruang Kartesian (frame robot).

    Setiap titik garis lurus dikonversi ke sudut sendi melalui IK geometrik.
    Jika v_joint_max_deg_s diisi, durasi otomatis disesuaikan agar kecepatan sendi tidak jenuh.
    Mengembalikan (t_arr, q_traj_deg [N x 4], p_ref_robot [N x 3]).
    """
    p0 = np.asarray(p_start_robot, dtype=float)
    p1 = np.asarray(p_end_robot, dtype=float)
    dp = p1 - p0
    dist = float(np.linalg.norm(dp))

    if dist < 1e-6:
        q_fixed = kin.ik(p1, deg=True)
        q4 = np.array([q4_end_deg, q4_end_deg], dtype=float)
        q_traj = np.column_stack([np.vstack([q_fixed, q_fixed]), q4])
        return np.array([0.0, dt], dtype=float), q_traj, np.vstack([p1, p1])

    v_cart = float(v_max_m_s)
    for _ in range(5):
        if duration is None:
            if profile == "quintic":
                t_req = _compute_quintic_duration(dist, v_cart, a_max_m_s2)
            elif profile == "trapezoid":
                t_req, _, _, _ = _trapezoid_params(dist, v_cart, a_max_m_s2)
            else:
                raise ValueError(f"Profil tidak dikenal: {profile}")
        else:
            t_req = float(duration)

        t, total_t = _build_time_grid(t_req, dt)
        if profile == "quintic":
            s, _, _ = time_scale_quintic(t, total_t)
        else:
            s, _, _, _ = time_scale_trapezoid(t, dist, v_cart, a_max_m_s2)

        p_ref = p0[None, :] + s[:, None] * dp[None, :]
        q_list = []
        for i, pt in enumerate(p_ref):
            q3 = kin.ik(pt, deg=True, check_limits=True)
            q4 = q4_start_deg + s[i] * (q4_end_deg - q4_start_deg)
            q_list.append([q3[0], q3[1], q3[2], q4])
        q_arr = np.asarray(q_list, dtype=float)

        if v_joint_max_deg_s is not None and duration is None and len(q_arr) > 1:
            peak_qd = float(np.max(np.abs(np.diff(q_arr[:, :3], axis=0)) / dt))
            if peak_qd > v_joint_max_deg_s:
                v_cart *= (v_joint_max_deg_s / peak_qd) * 0.90
                continue
        break

    return t, q_arr, p_ref
