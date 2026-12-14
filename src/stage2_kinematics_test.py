"""Tahap 2: Uji FK & IK geometrik Dobot serta validasi terhadap simulator.

Menguji:
1. Konsistensi matematis fk(ik(p)) = p pada titik kerja Soal 1.
2. Galat posisi FK terhadap posisi ujung (TCP) di CoppeliaSim <= 1 mm.
Seluruh hasil uji dicatat ke logs/tahap2_kinematics_test.csv.
"""

from __future__ import annotations

import csv
import sys
import time
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.kinematics import DobotGeometry, DobotKinematics
from src.robot import Robot


def move_and_settle(
    rb: Robot, q3_deg: list[float], tol_deg: float = 0.15, timeout_s: float = 4.0
) -> tuple[np.ndarray, np.ndarray]:
    """Kirim target sendi dan tunggu hingga sendi berhenti stabil di simulator."""
    q_cmd = np.array([q3_deg[0], q3_deg[1], q3_deg[2], 0.0], dtype=float)
    rb.set_joint_targets(q_cmd, deg=True)
    t0 = time.time()
    prev = rb.get_joint_positions(deg=True)[:3]
    stable_cnt = 0
    while time.time() - t0 < timeout_s:
        time.sleep(0.08)
        cur = rb.get_joint_positions(deg=True)[:3]
        err = float(np.max(np.abs(cur - q_cmd[:3])))
        vel = float(np.max(np.abs(cur - prev)))
        prev = cur
        if err < tol_deg and vel < 0.03:
            stable_cnt += 1
            if stable_cnt >= 3:
                break
        else:
            stable_cnt = 0
    q_act = rb.get_joint_positions(deg=True)
    p_sim = rb.get_tcp_robot_frame()
    return q_act, p_sim


def main() -> None:
    rb = Robot()
    geom = DobotGeometry.from_robot(rb)
    kin = DobotKinematics(geom)

    print("=== PARAMETER GEOMETRI DARI SCENE ===")
    print(
        f"r_sh={geom.r_shoulder:.6f} m, z_sh={geom.z_shoulder:.6f} m, "
        f"L2={geom.L2:.6f} m, L3={geom.L3:.6f} m, "
        f"dr={geom.tool_offset_r:.6f} m, dz={geom.tool_offset_z:.6f} m"
    )
    print(f"Batas sendi (deg): {geom.joint_limits_deg}")

    # 1. Uji fk(ik(p)) = p pada titik kerja (termasuk posisi Balok1..3 dan zona letak konveyor)
    balok_points = []
    for bname in ("/Balok1", "/Balok2", "/Balok3"):
        pw = rb.get_object_position(bname)
        sz = rb.get_shape_size(bname)
        pr_top = rb.world_to_robot_frame(np.array([pw[0], pw[1], pw[2] + sz[2] / 2.0]))
        balok_points.append((f"{bname}_pick", pr_top))
        balok_points.append((f"{bname}_approach", pr_top + np.array([0.0, 0.0, 0.06])))

    drop_w = np.array([-0.300, 0.160, 0.1357 + 0.035])
    drop_r = rb.world_to_robot_frame(drop_w)

    test_points = balok_points + [
        ("DropZone_place", drop_r),
        ("DropZone_approach", drop_r + np.array([0.0, 0.0, 0.035])),
        ("Grid_1", np.array([0.25, 0.00, 0.12])),
        ("Grid_2", np.array([0.24, 0.08, 0.12])),
        ("Grid_3", np.array([0.22, -0.08, 0.12])),
        ("Grid_4", np.array([0.16, 0.16, 0.05])),
        ("Grid_5", np.array([0.18, -0.15, 0.08])),
    ]

    log_rows = []
    print("\n=== UJI 1: KONSISTENSI fk(ik(p)) = p ===")
    max_ik_err_mm = 0.0
    for name, p in test_points:
        q = kin.ik(p, deg=True)
        p_rec = kin.fk(q, deg=True)
        err_mm = float(np.linalg.norm(p_rec - p) * 1000.0)
        max_ik_err_mm = max(max_ik_err_mm, err_mm)
        ok = err_mm <= 1e-4
        print(
            f"  {name:18s} | p={[round(float(v),4) for v in p]} -> "
            f"q={[round(float(v),2) for v in q]} deg | err={err_mm:.2e} mm"
        )
        log_rows.append(
            [
                "fk_ik_roundtrip",
                name,
                round(float(q[0]), 3),
                round(float(q[1]), 3),
                round(float(q[2]), 3),
                round(float(p[0]), 5),
                round(float(p[1]), 5),
                round(float(p[2]), 5),
                round(float(p_rec[0]), 5),
                round(float(p_rec[1]), 5),
                round(float(p_rec[2]), 5),
                f"{err_mm:.6e}",
                "PASS" if ok else "FAIL",
            ]
        )

    # 2. Uji FK vs posisi ujung (TCP) di simulator CoppeliaSim (<= 1 mm)
    # Catatan keselamatan tabrakan: konveyor berada di x_robot >= 0.14 m dengan tinggi atas z_robot ~ 0.111 m,
    # sehingga pose di atas konveyor menjaga z_robot >= 0.13 m dan perpindahan antar sisi lewat HOME.
    sim_poses_deg = [
        ("HOME", [0.0, 15.0, 0.0], False),
        ("Konveyor_atas", [0.0, 22.0, -5.0], False),
        ("DropZone_atas", list(kin.ik(drop_r + np.array([0.0, 0.0, 0.035]), deg=True)), False),
        ("DropZone_place", list(kin.ik(drop_r, deg=True)), False),
        ("Kiri_tinggi", [-30.0, 25.0, 5.0], True),
        ("Kanan_tinggi", [30.0, 25.0, 5.0], True),
        ("Balok1_atas", list(kin.ik(balok_points[1][1], deg=True)), True),
        ("Balok2_atas", list(kin.ik(balok_points[3][1], deg=True)), False),
        ("Balok3_atas", list(kin.ik(balok_points[5][1], deg=True)), True),
        ("Balok3_pick", list(kin.ik(balok_points[4][1], deg=True)), False),
    ]

    print("\n=== UJI 2: FK vs POSISI TCP SIMULATOR (target <= 1.0 mm) ===")
    max_sim_err_mm = 0.0
    all_pass = True
    rb.start_simulation(wait_s=0.4)
    try:
        for name, q_cmd, via_home in sim_poses_deg:
            if via_home:
                # Angkat dulu ke aman lalu putar q1 ke sisi tujuan sebelum turun
                move_and_settle(rb, [q_cmd[0], 15.0, 0.0], timeout_s=3.0)
            q_act, p_sim = move_and_settle(rb, q_cmd)
            p_fk = kin.fk(q_act[:3], deg=True)
            err_mm = float(np.linalg.norm(p_fk - p_sim) * 1000.0)
            max_sim_err_mm = max(max_sim_err_mm, err_mm)
            ok = err_mm <= 1.0
            all_pass = all_pass and ok
            print(
                f"  {name:16s} | q_act={[round(float(v),2) for v in q_act[:3]]} | "
                f"FK={[round(float(v),5) for v in p_fk]} | SIM={[round(float(v),5) for v in p_sim]} | "
                f"err={err_mm:.3f} mm ({'PASS' if ok else 'FAIL'})"
            )
            log_rows.append(
                [
                    "fk_vs_sim",
                    name,
                    round(float(q_act[0]), 3),
                    round(float(q_act[1]), 3),
                    round(float(q_act[2]), 3),
                    round(float(p_sim[0]), 5),
                    round(float(p_sim[1]), 5),
                    round(float(p_sim[2]), 5),
                    round(float(p_fk[0]), 5),
                    round(float(p_fk[1]), 5),
                    round(float(p_fk[2]), 5),
                    f"{err_mm:.4f}",
                    "PASS" if ok else "FAIL",
                ]
            )
    finally:
        rb.stop_simulation()

    log_path = PROJECT_ROOT / "logs" / "tahap2_kinematics_test.csv"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with open(log_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "uji",
                "nama",
                "q1_deg",
                "q2_deg",
                "q3_deg",
                "ref_x_m",
                "ref_y_m",
                "ref_z_m",
                "fk_x_m",
                "fk_y_m",
                "fk_z_m",
                "galat_mm",
                "status",
            ]
        )
        w.writerows(log_rows)

    print("\n=== RINGKASAN TAHAP 2 ===")
    print(f"  Maks galat fk(ik(p)) vs p : {max_ik_err_mm:.6e} mm")
    print(f"  Maks galat FK vs Sim      : {max_sim_err_mm:.4f} mm (target <= 1.0000 mm)")
    print(f"  Semua pose simulator PASS : {all_pass}")
    print(f"  Log tersimpan             : {log_path}")


if __name__ == "__main__":
    main()
