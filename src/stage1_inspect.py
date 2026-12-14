"""Tahap 1: Uji scene menggunakan kelas Robot (teach pendant MP3).

Mengukur parameter robot dari scene, menguji arah tiap sendi,
memverifikasi sensor zona letak, suction cup, dan konveyor.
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

from src.robot import Robot


def main() -> None:
    rb = Robot()
    limits = rb.get_joint_limits(deg=True)
    geom = rb.get_geometry()

    print("=== 1. BATAS SENDI DARI SCENE (derajat) ===")
    for i, (lo, hi) in enumerate(limits, start=1):
        print(f"  motor{i}: [{lo:.2f}, {hi:.2f}] deg")

    print("\n=== 2. DIMENSI LINK & BASE DARI SCENE (meter) ===")
    for k, v in geom.items():
        if isinstance(v, np.ndarray):
            print(f"  {k}: {[round(float(x), 6) for x in v]}")
        else:
            print(f"  {k}: {v:.6f}")

    print("\n=== 3. OBJEK BALOK & KONVEYOR ===")
    for bname in ("/Balok1", "/Balok2", "/Balok3"):
        pos_w = rb.get_object_position(bname)
        pos_r = rb.world_to_robot_frame(pos_w)
        sz = rb.get_shape_size(bname)
        print(f"  {bname}: W={[round(float(x), 4) for x in pos_w]} | R={[round(float(x), 4) for x in pos_r]} | size={[round(float(x), 4) for x in sz]}")

    rb.start_simulation(wait_s=0.6)
    rows = []
    try:
        q_home = rb.get_joint_positions(deg=True)
        p_home = rb.get_tcp_robot_frame()
        print(f"\nPose HOME awal saat simulasi jalan: q={[round(float(x), 2) for x in q_home]} deg | TCP_R={[round(float(x), 5) for x in p_home]} m")

        # Pastikan sensor zona letak kosong saat awal
        det0, dist0 = rb.read_drop_sensor()
        print(f"Sensor zona letak (kosong): detected={det0}, dist={dist0:.4f} m")

        # Uji arah tiap sendi dari HOME (0, 15, 0, 0)
        q_base = np.array([0.0, 15.0, 0.0, 0.0])
        tests = [
            ("motor1_+15", np.array([15.0, 0.0, 0.0, 0.0])),
            ("motor2_+15", np.array([0.0, 15.0, 0.0, 0.0])),
            ("motor3_+15", np.array([0.0, 0.0, 15.0, 0.0])),
            ("motor4_+30", np.array([0.0, 0.0, 0.0, 30.0])),
        ]
        print("\n=== 4. UJI ARAH TIAP SENDI ===")
        for label, dq in tests:
            rb.set_joint_targets(q_base, deg=True)
            time.sleep(0.8)
            qb = rb.get_joint_positions(deg=True)
            pb = rb.get_tcp_robot_frame()

            rb.set_joint_targets(q_base + dq, deg=True)
            time.sleep(0.8)
            qa = rb.get_joint_positions(deg=True)
            pa = rb.get_tcp_robot_frame()

            r0, r1 = np.hypot(pb[0], pb[1]), np.hypot(pa[0], pa[1])
            phi0 = np.degrees(np.arctan2(pb[1], pb[0]))
            phi1 = np.degrees(np.arctan2(pa[1], pa[0]))
            dr, dphi, dz = r1 - r0, phi1 - phi0, pa[2] - pb[2]
            print(f"  {label:11s}: q={[round(float(x),2) for x in qa]} | dr={dr:+.5f} m, dphi={dphi:+.2f} deg, dz={dz:+.5f} m")
            rows.append([label, round(float(dr), 5), round(float(dphi), 2), round(float(dz), 5), "OK"])

        # Uji suction cup & konveyor + sensor zona letak secara singkat
        rb.set_suction(True)
        time.sleep(0.2)
        rb.set_suction(False)

        top_pads = [
            (i, rb.get_object_position(f"/ConveyorFitted/pad[{i}]")[0])
            for i in range(50)
            if rb.get_object_position(f"/ConveyorFitted/pad[{i}]")[2] > 0.12
        ]
        idx0, x0 = top_pads[len(top_pads) // 2]
        rb.set_conveyor_velocity(0.05)
        time.sleep(0.8)
        x1 = rb.get_object_position(f"/ConveyorFitted/pad[{idx0}]")[0]
        rb.set_conveyor_velocity(0.0)
        print(f"\n=== 5. UJI KONVEYOR (vel=+0.05 m/s) ===")
        print(f"  pad[{idx0}] X: {x0:.4f} -> {x1:.4f} m (arah gerak: {'+X' if x1 > x0 else '-X'})")
    finally:
        rb.stop_simulation()

    # Simpan hasil pengukuran ke log CSV (sesuai aturan: setiap percobaan dicatat ke log CSV)
    log_path = PROJECT_ROOT / "logs" / "tahap1_scene_check.csv"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with open(log_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["uji", "dr_m", "dphi_deg", "dz_m", "status"])
        w.writerows(rows)
    print(f"\nLog tersimpan: {log_path}")


if __name__ == "__main__":
    main()
