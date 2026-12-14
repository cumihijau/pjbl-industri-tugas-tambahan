"""Tahap 3: Uji trajektori halus MoveJ dan MoveL (quintic & trapesium) di CoppeliaSim.

Menjalankan lintasan sinkron (stepping mode) menggunakan kelas Robot,
lalu mengukur galat pelacakan sendi, galat kelurusan garis MoveL,
dan kelancaran kecepatan ke logs/tahap3_trajectory_test.csv.
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.kinematics import DobotGeometry, DobotKinematics
from src.robot import Robot
from src.trajectory import plan_move_j, plan_move_l


def line_deviation_mm(p: np.ndarray, p0: np.ndarray, p1: np.ndarray) -> float:
    """Hitung jarak tegak lurus titik p terhadap segmen garis lurus p0->p1 (mm)."""
    v = p1 - p0
    norm_v = float(np.linalg.norm(v))
    if norm_v < 1e-9:
        return float(np.linalg.norm(p - p0) * 1000.0)
    u = v / norm_v
    proj = p0 + float(np.dot(p - p0, u)) * u
    return float(np.linalg.norm(p - proj) * 1000.0)


def execute_trajectory(
    rb: Robot,
    kin: DobotKinematics,
    seg_name: str,
    t_arr: np.ndarray,
    q_traj: np.ndarray,
    p_ref: np.ndarray | None,
    log_rows: list,
    dt: float,
) -> dict:
    """Eksekusi trajektori dalam stepping mode dan kumpulkan metrik."""
    q_errs = []
    tcp_errs_mm = []
    line_devs_mm = []
    q_acts = []

    p0 = p_ref[0] if p_ref is not None else None
    p1 = p_ref[-1] if p_ref is not None else None

    for idx in range(len(t_arr)):
        q_cmd = q_traj[idx]
        rb.set_joint_targets(q_cmd, deg=True)
        rb.step()
        q_act = rb.get_joint_positions(deg=True)
        p_sim = rb.get_tcp_robot_frame()

        q_err = float(np.max(np.abs(q_act[:3] - q_cmd[:3])))
        p_fk_cmd = kin.fk(q_cmd[:3], deg=True)
        tcp_err = float(np.linalg.norm(p_sim - p_fk_cmd) * 1000.0)
        line_dev = line_deviation_mm(p_sim, p0, p1) if (p0 is not None and p1 is not None) else 0.0

        q_errs.append(q_err)
        tcp_errs_mm.append(tcp_err)
        line_devs_mm.append(line_dev)
        q_acts.append(q_act[:3].copy())

        log_rows.append(
            [
                seg_name,
                idx,
                round(float(t_arr[idx]), 4),
                round(float(q_cmd[0]), 3),
                round(float(q_cmd[1]), 3),
                round(float(q_cmd[2]), 3),
                round(float(q_act[0]), 3),
                round(float(q_act[1]), 3),
                round(float(q_act[2]), 3),
                round(float(p_sim[0]), 5),
                round(float(p_sim[1]), 5),
                round(float(p_sim[2]), 5),
                round(q_err, 3),
                round(tcp_err, 3),
                round(line_dev, 3),
            ]
        )

    # Tunggu 3 step ekstra di akhir segmen untuk cek overshoot akhir
    for _ in range(3):
        rb.step()
    q_end_act = rb.get_joint_positions(deg=True)[:3]
    end_err_deg = float(np.max(np.abs(q_end_act - q_traj[-1, :3])))
    p_end_sim = rb.get_tcp_robot_frame()
    end_pos_err_mm = float(np.linalg.norm(p_end_sim - kin.fk(q_traj[-1, :3], deg=True)) * 1000.0)

    q_arr = np.asarray(q_acts)
    max_qd = float(np.max(np.abs(np.diff(q_arr, axis=0) / dt))) if len(q_arr) > 1 else 0.0

    return {
        "seg": seg_name,
        "steps": len(t_arr),
        "dur_s": float(t_arr[-1]),
        "max_q_err_deg": max(q_errs),
        "end_q_err_deg": end_err_deg,
        "end_pos_err_mm": end_pos_err_mm,
        "max_line_dev_mm": max(line_devs_mm),
        "max_qd_deg_s": max_qd,
    }


def main() -> None:
    rb = Robot()
    geom = DobotGeometry.from_robot(rb)
    kin = DobotKinematics(geom)
    dt = rb.get_timestep()
    vel_acc = rb.get_joint_vel_accel_limits(deg=True)
    v_joint_safe = min(v for v, _ in vel_acc[:3]) * 0.90
    a_joint_safe = min(a for _, a in vel_acc[:3]) * 0.50
    print(f"Timestep simulator dt = {dt:.4f} s | Batas vel sendi scene = {min(v for v, _ in vel_acc[:3]):.1f} deg/s (dipakai {v_joint_safe:.1f} deg/s)")

    # Titik uji dari Balok2 (di lantai) ke DropZone (di konveyor) dan kembali ke HOME
    b2_w = rb.get_object_position("/Balok2")
    b2_sz = rb.get_shape_size("/Balok2")
    # Uji turun sampai +5 mm di atas balok agar belum menyentuh balok sebelum tahap pick-and-place
    p_b2_hover = rb.world_to_robot_frame(np.array([b2_w[0], b2_w[1], b2_w[2] + b2_sz[2] / 2.0 + 0.005]))
    p_b2_app = p_b2_hover + np.array([0.0, 0.0, 0.06])
    p_drop_hover = rb.world_to_robot_frame(np.array([-0.300, 0.160, 0.1357 + 0.040]))
    p_drop_app = p_drop_hover + np.array([0.0, 0.0, 0.030])

    q_home = np.array([0.0, 15.0, 0.0, 0.0])
    q_b2_app = np.append(kin.ik(p_b2_app), 0.0)
    q_drop_app = np.append(kin.ik(p_drop_app), 0.0)

    log_rows = []
    summaries = []

    rb.set_stepping(True)
    rb.start_simulation(wait_s=0.0)
    try:
        # Step 1x inisialisasi
        rb.step()
        q_start = rb.get_joint_positions(deg=True)

        # 1. MoveJ quintic: HOME -> Balok2_approach (via q1 berputar dulu di tinggi aman)
        q_b2_safe = np.array([q_b2_app[0], 15.0, 0.0, 0.0])
        t, qt, _ = plan_move_j(q_start, q_b2_safe, kin, dt=dt, v_max_deg_s=v_joint_safe, a_max_deg_s2=a_joint_safe, profile="quintic")
        summaries.append(execute_trajectory(rb, kin, "MoveJ_quintic_to_B2_yaw", t, qt, None, log_rows, dt))

        t, qt, _ = plan_move_j(qt[-1], q_b2_app, kin, dt=dt, v_max_deg_s=v_joint_safe, a_max_deg_s2=a_joint_safe, profile="quintic")
        summaries.append(execute_trajectory(rb, kin, "MoveJ_quintic_to_B2_app", t, qt, None, log_rows, dt))

        # 2. MoveL quintic: turun vertikal di atas Balok2
        t, qt, pref = plan_move_l(p_b2_app, p_b2_hover, kin, dt=dt, v_max_m_s=0.05, a_max_m_s2=0.15, profile="quintic", v_joint_max_deg_s=v_joint_safe)
        summaries.append(execute_trajectory(rb, kin, "MoveL_quintic_down", t, qt, pref, log_rows, dt))

        # 3. MoveL trapesium: naik vertikal kembali ke Balok2_approach
        t, qt, pref = plan_move_l(p_b2_hover, p_b2_app, kin, dt=dt, v_max_m_s=0.05, a_max_m_s2=0.15, profile="trapezoid", v_joint_max_deg_s=v_joint_safe)
        summaries.append(execute_trajectory(rb, kin, "MoveL_trapezoid_up", t, qt, pref, log_rows, dt))

        # 4. MoveJ trapesium: angkat aman -> DropZone_approach
        t, qt, _ = plan_move_j(qt[-1], q_b2_safe, kin, dt=dt, v_max_deg_s=v_joint_safe, a_max_deg_s2=a_joint_safe, profile="trapezoid")
        summaries.append(execute_trajectory(rb, kin, "MoveJ_trapezoid_lift", t, qt, None, log_rows, dt))

        t, qt, _ = plan_move_j(qt[-1], q_drop_app, kin, dt=dt, v_max_deg_s=v_joint_safe, a_max_deg_s2=a_joint_safe, profile="quintic")
        summaries.append(execute_trajectory(rb, kin, "MoveJ_quintic_to_Drop", t, qt, None, log_rows, dt))

        # 5. MoveL quintic: turun & naik di DropZone
        t, qt, pref = plan_move_l(p_drop_app, p_drop_hover, kin, dt=dt, v_max_m_s=0.04, a_max_m_s2=0.12, profile="quintic", v_joint_max_deg_s=v_joint_safe)
        summaries.append(execute_trajectory(rb, kin, "MoveL_quintic_Drop_down", t, qt, pref, log_rows, dt))

        t, qt, pref = plan_move_l(p_drop_hover, p_drop_app, kin, dt=dt, v_max_m_s=0.04, a_max_m_s2=0.12, profile="quintic", v_joint_max_deg_s=v_joint_safe)
        summaries.append(execute_trajectory(rb, kin, "MoveL_quintic_Drop_up", t, qt, pref, log_rows, dt))

        # 6. Kembali ke HOME
        t, qt, _ = plan_move_j(qt[-1], q_home, kin, dt=dt, v_max_deg_s=v_joint_safe, a_max_deg_s2=a_joint_safe, profile="quintic")
        summaries.append(execute_trajectory(rb, kin, "MoveJ_quintic_HOME", t, qt, None, log_rows, dt))
    finally:
        rb.set_stepping(False)
        rb.stop_simulation()

    log_path = PROJECT_ROOT / "logs" / "tahap3_trajectory_test.csv"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with open(log_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "segmen",
                "step",
                "t_s",
                "q1_cmd",
                "q2_cmd",
                "q3_cmd",
                "q1_act",
                "q2_act",
                "q3_act",
                "sim_x_m",
                "sim_y_m",
                "sim_z_m",
                "q_err_deg",
                "tcp_err_mm",
                "line_dev_mm",
            ]
        )
        w.writerows(log_rows)

    print("\n=== RINGKASAN UJI TRAJEKTORI TAHAP 3 ===")
    for s in summaries:
        print(
            f"  {s['seg']:26s} | T={s['dur_s']:.2f}s ({s['steps']:2d} step) | "
            f"end_q_err={s['end_q_err_deg']:.3f} deg | end_pos_err={s['end_pos_err_mm']:.3f} mm | "
            f"max_line_dev={s['max_line_dev_mm']:.3f} mm | max_qd={s['max_qd_deg_s']:.1f} deg/s"
        )
    print(f"\nLog tersimpan: {log_path}")


if __name__ == "__main__":
    main()
