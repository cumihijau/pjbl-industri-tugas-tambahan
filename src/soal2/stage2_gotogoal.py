"""Tahap 2 Soal 2: Uji go-to-goal ke 3 target berurutan tanpa rintangan.

Menggeser rintangan tanaman ke sudut aman secara sementara selama simulasi,
menggerakkan Pioneer P3DX ke /Target1 -> /Target2 -> /Target3, dan mencatat
seluruh lintasan serta metrik kinerja ke logs/soal2/tahap2_gotogoal.csv.
"""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.soal2.controller import DiffDriveGeometry, GoToGoalConfig, go_to_goal_step
from src.soal2.robot import Robot


def main() -> None:
    rb = Robot()
    geom = DiffDriveGeometry.from_robot(rb)
    cfg = GoToGoalConfig()

    target_names = ("/Target1", "/Target2", "/Target3")
    targets_xy = [(t, tuple(float(v) for v in rb.get_object_xy(t))) for t in target_names]
    walls = ("/Wall_North", "/Wall_South", "/Wall_East", "/Wall_West")

    log_rows = []
    target_summaries = []
    collisions = 0
    total_path_len = 0.0

    rb.set_stepping(True)
    rb.start_simulation(wait_s=0.0)
    try:
        # Parkir sementara kedua rintangan tanaman di sudut jauh untuk uji bebas rintangan
        rb.set_object_xy("/Obstacle_Plant1", -1.70, 1.70)
        rb.set_object_xy("/Obstacle_Plant2", -1.30, 1.70)
        rb.step()

        x_prev, y_prev, _ = rb.get_pose()
        t0 = rb.get_sim_time()

        for t_idx, (t_name, t_xy) in enumerate(targets_xy, start=1):
            t_seg_start = rb.get_sim_time()
            seg_len = 0.0
            reached = False
            final_dist = 999.0

            for _ in range(800):  # maks 40 detik waktu simulasi per target
                pose = rb.get_pose()
                step_ds = math.hypot(pose[0] - x_prev, pose[1] - y_prev)
                seg_len += step_ds
                total_path_len += step_ds
                x_prev, y_prev = pose[0], pose[1]

                coll = rb.check_collision(walls)
                if coll is not None:
                    collisions += 1

                v, w, wl, wr, dist, done = go_to_goal_step(pose, t_xy, geom, cfg)
                t_now = rb.get_sim_time() - t0
                log_rows.append(
                    [
                        round(t_now, 3),
                        t_idx,
                        t_name,
                        round(pose[0], 5),
                        round(pose[1], 5),
                        round(math.degrees(pose[2]), 2),
                        round(v, 4),
                        round(w, 4),
                        round(wl, 4),
                        round(wr, 4),
                        round(dist, 4),
                        1 if coll else 0,
                    ]
                )
                rb.set_wheel_velocities(wl, wr)
                rb.step()
                final_dist = dist
                if done:
                    reached = True
                    break

            t_seg_end = rb.get_sim_time()
            target_summaries.append(
                {
                    "name": t_name,
                    "xy": t_xy,
                    "reached": reached,
                    "time_s": t_seg_end - t_seg_start,
                    "path_m": seg_len,
                    "err_mm": final_dist * 1000.0,
                }
            )
            print(
                f"  {t_name} ({t_xy[0]:+.2f}, {t_xy[1]:+.2f}) | "
                f"tercapai={reached} | waktu={t_seg_end - t_seg_start:5.2f} s | "
                f"lintasan={seg_len:5.3f} m | galat={final_dist*1000.0:5.2f} mm",
                flush=True,
            )

        rb.set_wheel_velocities(0.0, 0.0)
        rb.step()
        total_time = rb.get_sim_time() - t0
    finally:
        rb.set_wheel_velocities(0.0, 0.0)
        rb.set_stepping(False)
        rb.stop_simulation()

    out_csv = PROJECT_ROOT / "logs" / "soal2" / "tahap2_gotogoal.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "t_s",
                "target_idx",
                "target_nama",
                "x_m",
                "y_m",
                "theta_deg",
                "v_m_s",
                "omega_rad_s",
                "w_left_rad_s",
                "w_right_rad_s",
                "jarak_target_m",
                "tabrakan",
            ]
        )
        w.writerows(log_rows)

    print("\n=== RINGKASAN TAHAP 2 (GO-TO-GOAL TANPA RINTANGAN) ===")
    print(f"  Target tercapai  : {sum(1 for s in target_summaries if s['reached'])}/{len(target_summaries)}")
    print(f"  Total waktu      : {total_time:.2f} s")
    print(f"  Total lintasan   : {total_path_len:.3f} m")
    print(f"  Jumlah tabrakan  : {collisions}")
    print(f"  Log CSV tersimpan: {out_csv}")


if __name__ == "__main__":
    main()
