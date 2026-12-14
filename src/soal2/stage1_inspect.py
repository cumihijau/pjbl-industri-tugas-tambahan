"""Tahap 1 Soal 2: Pelajari scene Pioneer P3DX menggunakan kelas Robot.

Membaca jari-jari roda, jarak antar-roda, posisi & arah 16 sonar langsung dari scene,
lalu menguji arah gerak roda dan deteksi sonar/dinding tanpa menyentuh simulator langsung.
"""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.soal2.robot import Robot


def main() -> None:
    rb = Robot()
    geom = rb.get_geometry()
    sonars = rb.get_sonar_mounts()
    dt = rb.get_timestep()

    print("=== 1. DIMENSI PIONEER P3DX DARI SCENE ===")
    print(f"  Jari-jari roda (r)     : {geom['wheel_radius_m']:.5f} m (kiri={geom['wheel_radius_left_m']:.5f}, kanan={geom['wheel_radius_right_m']:.5f})")
    print(f"  Jarak antar-roda (L)   : {geom['wheelbase_m']:.5f} m")
    print(f"  Ukuran bodi (P x L)    : {geom['chassis_length_m']:.4f} m x {geom['chassis_width_m']:.4f} m")
    print(f"  Timestep simulator     : {dt:.4f} s")

    print("\n=== 2. POSISI & ARAH 16 SONAR (FRAME ROBOT) ===")
    for s in sonars:
        print(
            f"  sonar[{s.index:2d}] | x={s.x_m:+.4f} m, y={s.y_m:+.4f} m, "
            f"z={s.z_m:+.4f} m | sudut={math.degrees(s.angle_rad):+7.2f} deg | range={s.max_range_m:.2f} m"
        )

    obstacles = ("/Wall_North", "/Wall_South", "/Wall_East", "/Wall_West", "/Obstacle_Plant1", "/Obstacle_Plant2")
    rb.set_stepping(True)
    rb.start_simulation(wait_s=0.0)
    try:
        rb.step()
        x0, y0, th0 = rb.get_pose()
        sonar_init = rb.read_sonars()
        coll0 = rb.check_collision(obstacles)
        print(f"\nPose awal: x={x0:.4f}, y={y0:.4f}, theta={math.degrees(th0):.2f} deg | tabrakan={coll0}")
        print("Bacaan sonar awal yang mendeteksi rintangan/dinding:")
        for idx, (det, dist) in enumerate(sonar_init):
            if det:
                print(f"  sonar[{idx:2d}] ({math.degrees(sonars[idx].angle_rad):+6.1f} deg): dist={dist:.4f} m")

        # Uji 1: Maju lurus (+3.0 rad/s pada kedua roda selama 1.0 s)
        rb.set_wheel_velocities(3.0, 3.0)
        for _ in range(20):
            rb.step()
        x1, y1, th1 = rb.get_pose()
        d_fwd = math.hypot(x1 - x0, y1 - y0)
        d_theory = geom["wheel_radius_m"] * 3.0 * 1.0
        print(f"\nUji Maju (wL=+3, wR=+3 rad/s, 1.0 s): ds={d_fwd:.4f} m (teori r*w*t={d_theory:.4f} m), dtheta={math.degrees(th1-th0):+.2f} deg")

        # Uji 2: Putar kiri (wL=-2.0, wR=+2.0 rad/s selama 1.0 s)
        rb.set_wheel_velocities(-2.0, 2.0)
        for _ in range(20):
            rb.step()
        x2, y2, th2 = rb.get_pose()
        dth_left = math.degrees(math.atan2(math.sin(th2 - th1), math.cos(th2 - th1)))
        dth_theory = math.degrees((geom["wheel_radius_m"] / geom["wheelbase_m"]) * (2.0 - (-2.0)) * 1.0)
        print(f"Uji Belok Kiri (wL=-2, wR=+2 rad/s, 1.0 s): dtheta={dth_left:+.2f} deg (teori=+{dth_theory:.2f} deg)")

        # Uji 3: Putar kanan (wL=+2.0, wR=-2.0 rad/s selama 1.0 s)
        rb.set_wheel_velocities(2.0, -2.0)
        for _ in range(20):
            rb.step()
        x3, y3, th3 = rb.get_pose()
        dth_right = math.degrees(math.atan2(math.sin(th3 - th2), math.cos(th3 - th2)))
        print(f"Uji Belok Kanan (wL=+2, wR=-2 rad/s, 1.0 s): dtheta={dth_right:+.2f} deg (teori=-{dth_theory:.2f} deg)")

        rb.set_wheel_velocities(0.0, 0.0)
    finally:
        rb.set_stepping(False)
        rb.stop_simulation()

    out_csv = PROJECT_ROOT / "logs" / "soal2" / "tahap1_p3dx_params.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["sonar_idx", "x_m", "y_m", "z_m", "angle_deg", "max_range_m", "wheel_radius_m", "wheelbase_m"])
        for s in sonars:
            w.writerow(
                [
                    s.index,
                    round(s.x_m, 5),
                    round(s.y_m, 5),
                    round(s.z_m, 5),
                    round(math.degrees(s.angle_rad), 2),
                    round(s.max_range_m, 3),
                    round(geom["wheel_radius_m"], 5),
                    round(geom["wheelbase_m"], 5),
                ]
            )
    print(f"\nLog parameter tersimpan: {out_csv}")


if __name__ == "__main__":
    main()
