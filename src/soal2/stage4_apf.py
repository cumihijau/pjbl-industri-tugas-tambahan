"""Tahap 4 Soal 2: Uji penghindaran rintangan Artificial Potential Field (APF).

Menempatkan kedua rintangan tanaman memotong jalur antar-target selama simulasi,
menjalankan P3DX menuju /Target1 -> /Target2 -> /Target3 menggunakan APF,
dan mencatat lintasan serta jarak aman minimum ke logs/soal2/tahap4_apf.csv.
"""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.soal2.controller import DiffDriveGeometry
from src.soal2.navigation import APFConfig, apf_step
from src.soal2.perception import sonars_to_obstacle_points
from src.soal2.robot import Robot


def main() -> None:
    rb = Robot()
    geom = DiffDriveGeometry.from_robot(rb)
    rob_geom = rb.get_geometry()
    mounts = rb.get_sonar_mounts()
    cfg = APFConfig()

    target_names = ("/Target1", "/Target2", "/Target3")
    targets_xy = [(t, tuple(float(v) for v in rb.get_object_xy(t))) for t in target_names]
    obstacles = (
        "/Wall_North",
        "/Wall_South",
        "/Wall_East",
        "/Wall_West",
        "/Obstacle_Plant1",
        "/Obstacle_Plant2",
    )

    log_rows = []
    summaries = []
    collisions = 0
    global_min_clr = 999.0
    total_path_len = 0.0

    rb.set_stepping(True)
    rb.start_simulation(wait_s=0.0)
    try:
        # Tempatkan tanaman memotong jalur T1->T2 dan T2->T3 selama simulasi
        rb.set_object_xy("/Obstacle_Plant1", 0.40, -0.70)
        rb.set_object_xy("/Obstacle_Plant2", 0.90, 0.45)
        rb.step()

        x_prev, y_prev, _ = rb.get_pose()
        t0 = rb.get_sim_time()

        for t_idx, (t_name, t_xy) in enumerate(targets_xy, start=1):
            t_seg_start = rb.get_sim_time()
            seg_len = 0.0
            seg_min_clr = 999.0
            reached = False
            final_dist = 999.0

            for _ in range(1200):  # maks 60 s per target
                pose = rb.get_pose()
                ds = math.hypot(pose[0] - x_prev, pose[1] - y_prev)
                seg_len += ds
                total_path_len += ds
                x_prev, y_prev = pose[0], pose[1]

                coll = rb.check_collision(obstacles)
                if coll is not None:
                    collisions += 1

                readings = rb.read_sonars()
                pts = sonars_to_obstacle_points(
                    readings,
                    mounts,
                    rob_geom["chassis_length_m"],
                    rob_geom["chassis_width_m"],
                )
                v, w, wl, wr, dist, min_clr, done = apf_step(pose, t_xy, pts, geom, cfg)
                seg_min_clr = min(seg_min_clr, min_clr)
                global_min_clr = min(global_min_clr, min_clr)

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
                        round(dist, 4),
                        round(min_clr, 4),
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
            summaries.append(
                {
                    "name": t_name,
                    "reached": reached,
                    "time_s": t_seg_end - t_seg_start,
                    "path_m": seg_len,
                    "min_clr_m": seg_min_clr,
                    "err_mm": final_dist * 1000.0,
                }
            )
            print(
                f"  {t_name} | tercapai={reached} | waktu={t_seg_end - t_seg_start:5.2f} s | "
                f"lintasan={seg_len:5.3f} m | min_clr={seg_min_clr:.3f} m | galat={final_dist*1000.0:5.2f} mm",
                flush=True,
            )

        rb.set_wheel_velocities(0.0, 0.0)
        rb.step()
        total_time = rb.get_sim_time() - t0
    finally:
        rb.set_wheel_velocities(0.0, 0.0)
        rb.set_stepping(False)
        rb.stop_simulation()

    out_csv = PROJECT_ROOT / "logs" / "soal2" / "tahap4_apf.csv"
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
                "jarak_target_m",
                "min_clearance_m",
                "tabrakan",
            ]
        )
        w.writerows(log_rows)

    print("\n=== RINGKASAN TAHAP 4 (APF) ===")
    print(f"  Target tercapai     : {sum(1 for s in summaries if s['reached'])}/{len(summaries)}")
    print(f"  Total waktu         : {total_time:.2f} s")
    print(f"  Total lintasan      : {total_path_len:.3f} m")
    print(f"  Jarak aman minimum  : {global_min_clr:.4f} m")
    print(f"  Jumlah tabrakan     : {collisions}")
    print(f"  Log CSV tersimpan   : {out_csv}")


if __name__ == "__main__":
    main()
