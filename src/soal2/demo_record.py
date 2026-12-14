"""Skrip sesi rekaman video demo Soal 2 (render 3D aktif).

Mendukung dua mode demo:
  --mode 4target : navigasi 4 titik target (/Target1 -> /Target4) dengan rintangan tanaman
  --mode deadend : skenario lolos jalan buntu bentuk-U dengan Hybrid APF + Bug2
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.soal2.controller import DiffDriveGeometry
from src.soal2.navigation import HybridNavigator
from src.soal2.perception import sonars_to_obstacle_points
from src.soal2.robot import Robot


def main() -> None:
    parser = argparse.ArgumentParser(description="Sesi rekaman video demo Soal 2")
    parser.add_argument(
        "--mode",
        choices=("4target", "deadend"),
        default="4target",
        help="Mode demo: 4target (default) atau deadend (jalan buntu U)",
    )
    parser.add_argument("--hold", type=float, default=4.0, help="Jeda tampilan akhir (detik)")
    parser.add_argument("--countdown", type=int, default=0, help="Hitung mundur sebelum mulai (detik)")
    args = parser.parse_args()

    if args.countdown > 0:
        for sec in range(args.countdown, 0, -1):
            print(f"Simulasi mulai dalam {sec}...", flush=True)
            time.sleep(1.0)

    rb = Robot()
    geom = DiffDriveGeometry.from_robot(rb)
    rob_geom = rb.get_geometry()
    mounts = rb.get_sonar_mounts()
    nav = HybridNavigator(geom)

    base_obs = ["/Wall_North", "/Wall_South", "/Wall_East", "/Wall_West", "/Obstacle_Plant1", "/Obstacle_Plant2"]

    rb.set_display_enabled(True)
    rb.set_stepping(True)
    rb.start_simulation(wait_s=0.0)

    collisions = 0
    path_len = 0.0
    min_clr_all = 999.0
    goals_ok = 0
    log_rows = []

    try:
        if args.mode == "4target":
            targets = [
                (t, tuple(float(v) for v in rb.get_object_xy(t)))
                for t in ("/Target1", "/Target2", "/Target3", "/Target4")
            ]
            obstacles = base_obs
            rb.set_pose(-1.20, -1.20, 0.0)
        else:
            rb.set_object_xy("/Obstacle_Plant1", -1.70, 1.70)
            rb.set_object_xy("/Obstacle_Plant2", -1.30, 1.70)
            u_walls = [
                rb.spawn_temp_wall("U_Back", 0.35, -0.50, 0.08, 1.10),
                rb.spawn_temp_wall("U_Top", -0.15, 0.01, 1.00, 0.08),
                rb.spawn_temp_wall("U_Bot", -0.15, -1.01, 1.00, 0.08),
            ]
            targets = [("JalanBuntu_Target", (1.20, -0.50))]
            obstacles = base_obs + u_walls
            rb.set_pose(-1.20, -0.50, 0.0)

        rb.set_wheel_velocities(0.0, 0.0)
        rb.step()

        x_prev, y_prev, _ = rb.get_pose()
        t0 = rb.get_sim_time()
        last_mode = ""

        print(f"=== DEMO SOAL 2 ({args.mode.upper()}) ===", flush=True)
        for g_name, g_xy in targets:
            nav.reset_for_goal()
            reached = False
            for _ in range(1600):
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
                v, w, wl, wr, dist, min_clr, mode, done = nav.step(pose, g_xy, readings, pts)
                min_clr_all = min(min_clr_all, min_clr)
                if mode != last_mode:
                    print(f"  [MODE] {mode} (menuju {g_name})", flush=True)
                    last_mode = mode

                log_rows.append(
                    [
                        round(rb.get_sim_time() - t0, 3),
                        mode,
                        g_name,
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
                    goals_ok += 1
                    print(f"  [TERCAPAI] {g_name} ({g_xy[0]:+.2f}, {g_xy[1]:+.2f})", flush=True)
                    break
            if not reached:
                print(f"  [TIMEOUT] {g_name}", flush=True)
                break

        rb.set_wheel_velocities(0.0, 0.0)
        rb.step()
        total_time = rb.get_sim_time() - t0
        print(
            f"\n=== RINGKASAN DEMO ===\n"
            f"  Target tercapai: {goals_ok}/{len(targets)} | Waktu: {total_time:.2f} s | "
            f"Lintasan: {path_len:.3f} m | Tabrakan: {collisions}",
            flush=True,
        )
        if args.hold > 0:
            print(f"Menahan tampilan akhir {args.hold:.1f} detik...", flush=True)
            time.sleep(args.hold)
    finally:
        rb.set_wheel_velocities(0.0, 0.0)
        rb.set_display_enabled(True)
        rb.set_stepping(False)
        rb.stop_simulation()

    out_csv = PROJECT_ROOT / "logs" / "soal2" / f"demo_{args.mode}.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        wr_csv = csv.writer(f)
        wr_csv.writerow(
            ["t_s", "mode", "target_nama", "x_m", "y_m", "theta_deg", "v_m_s", "omega_rad_s", "jarak_target_m", "min_clearance_m", "tabrakan"]
        )
        wr_csv.writerows(log_rows)
    print(f"Log CSV tersimpan: {out_csv}", flush=True)


if __name__ == "__main__":
    main()
