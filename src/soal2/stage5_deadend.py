"""Tahap 5 Soal 2: Uji lolos jalan buntu (rintangan berbentuk U) dengan Hybrid APF + Bug2."""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.soal2.controller import DiffDriveGeometry
from src.soal2.navigation import HybridNavigator
from src.soal2.perception import sonars_to_obstacle_points
from src.soal2.robot import Robot


def main() -> None:
    rb = Robot()
    geom = DiffDriveGeometry.from_robot(rb)
    rob_geom = rb.get_geometry()
    mounts = rb.get_sonar_mounts()
    nav = HybridNavigator(geom)

    base_walls = ["/Wall_North", "/Wall_South", "/Wall_East", "/Wall_West"]
    goal_xy = (1.20, -0.50)

    log_rows = []
    collisions = 0
    min_clr_all = 999.0
    path_len = 0.0
    reached = False

    rb.set_stepping(True)
    rb.start_simulation(wait_s=0.0)
    try:
        # Parkir sementara tanaman di sudut agar fokus pada uji jalan buntu bentuk-U
        rb.set_object_xy("/Obstacle_Plant1", -1.70, 1.70)
        rb.set_object_xy("/Obstacle_Plant2", -1.30, 1.70)

        # Bangun rintangan bentuk-U menghadap -X di sekitar (0.0, -0.50)
        u_walls = [
            rb.spawn_temp_wall("U_Back", 0.35, -0.50, 0.08, 1.10),
            rb.spawn_temp_wall("U_Top", -0.15, 0.01, 1.00, 0.08),
            rb.spawn_temp_wall("U_Bot", -0.15, -1.01, 1.00, 0.08),
        ]
        obstacles = base_walls + u_walls

        rb.set_pose(-1.20, -0.50, 0.0)
        rb.set_wheel_velocities(0.0, 0.0)
        rb.step()

        nav.reset_for_goal()
        x_prev, y_prev, _ = rb.get_pose()
        t0 = rb.get_sim_time()
        wf_count = 0

        for _ in range(1800):  # maks 90 detik simulasi
            pose = rb.get_pose()
            path_len += math.hypot(pose[0] - x_prev, pose[1] - y_prev)
            x_prev, y_prev = pose[0], pose[1]

            coll = rb.check_collision(obstacles)
            if coll is not None:
                collisions += 1

            readings = rb.read_sonars()
            pts = sonars_to_obstacle_points(
                readings, mounts, rob_geom["chassis_length_m"], rob_geom["chassis_width_m"]
            )
            v, w, wl, wr, dist, min_clr, mode, done = nav.step(pose, goal_xy, readings, pts)
            min_clr_all = min(min_clr_all, min_clr)
            if mode == "WALL_FOLLOW":
                wf_count += 1

            t_now = rb.get_sim_time() - t0
            log_rows.append(
                [
                    round(t_now, 3),
                    mode,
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
            if done:
                reached = True
                break

        rb.set_wheel_velocities(0.0, 0.0)
        rb.step()
        total_time = rb.get_sim_time() - t0
    finally:
        rb.set_wheel_velocities(0.0, 0.0)
        rb.set_stepping(False)
        rb.stop_simulation()

    out_csv = PROJECT_ROOT / "logs" / "soal2" / "tahap5_deadend.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(
            ["t_s", "mode", "x_m", "y_m", "theta_deg", "v_m_s", "omega_rad_s", "jarak_target_m", "min_clearance_m", "tabrakan"]
        )
        w.writerows(log_rows)

    print("=== RINGKASAN TAHAP 5 (LOLOS JALAN BUNTU BENTUK-U) ===")
    print(f"  Target tercapai     : {reached}")
    print(f"  Waktu tempuh        : {total_time:.2f} s")
    print(f"  Panjang lintasan    : {path_len:.3f} m")
    print(f"  Step WALL_FOLLOW    : {wf_count}/{len(log_rows)}")
    print(f"  Jarak aman minimum  : {min_clr_all:.4f} m")
    print(f"  Jumlah tabrakan     : {collisions}")
    print(f"  Log CSV tersimpan   : {out_csv}")


if __name__ == "__main__":
    main()
