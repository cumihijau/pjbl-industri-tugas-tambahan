"""Tahap 3 Soal 2: Uji transformasi 16 sonar ke titik-titik rintangan.

Menguji konversi bacaan sonar ke frame robot (MP1) dan frame dunia pada
beberapa pose uji di dalam arena, memverifikasi kesesuaiannya terhadap dinding
arena (+/-2.0 m) dan kedua tanaman, lalu menyimpan ke CSV.
"""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.soal2.perception import (
    min_obstacle_clearance,
    robot_to_world_point,
    sonars_to_obstacle_points,
)
from src.soal2.robot import Robot


def dist_to_known_scene(xw: float, yw: float, plants_xy: list[tuple[float, float]]) -> tuple[str, float]:
    """Hitung jarak titik hasil transformasi dunia ke permukaan dinding/tanaman terdekat."""
    candidates = [
        ("Wall_North", abs(2.0 - yw)),
        ("Wall_South", abs(yw - (-2.0))),
        ("Wall_East", abs(2.0 - xw)),
        ("Wall_West", abs(xw - (-2.0))),
    ]
    for idx, (px, py) in enumerate(plants_xy, start=1):
        # Jari-jari pot/tanaman indoorPlant ~0.15 m
        candidates.append((f"Plant{idx}", abs(math.hypot(xw - px, yw - py) - 0.15)))
    return min(candidates, key=lambda item: item[1])


def main() -> None:
    rb = Robot()
    geom = rb.get_geometry()
    mounts = rb.get_sonar_mounts()
    plants_xy = [
        tuple(float(v) for v in rb.get_object_xy("/Obstacle_Plant1")),
        tuple(float(v) for v in rb.get_object_xy("/Obstacle_Plant2")),
    ]

    test_poses = [
        ("Pose1_awal", (-1.20, -1.20, 0.0)),
        ("Pose2_dekat_Plant1", (-0.85, -0.55, math.radians(35.0))),
        ("Pose3_tengah_arena", (0.15, 0.05, math.radians(25.0))),
        ("Pose4_sudut_timur_laut", (1.35, 1.35, math.radians(-135.0))),
    ]

    log_rows = []
    all_surface_errs_mm = []

    rb.set_stepping(True)
    rb.start_simulation(wait_s=0.0)
    try:
        for pose_name, (px, py, pth) in test_poses:
            rb.set_pose(px, py, pth)
            rb.set_wheel_velocities(0.0, 0.0)
            for _ in range(4):
                rb.step()

            pose = rb.get_pose()
            readings = rb.read_sonars()
            pts = sonars_to_obstacle_points(
                readings,
                mounts,
                geom["chassis_length_m"],
                geom["chassis_width_m"],
            )
            min_clr = min_obstacle_clearance(pts)

            print(
                f"\n[{pose_name}] pose=({pose[0]:+.3f}, {pose[1]:+.3f}, {math.degrees(pose[2]):+.1f} deg) | "
                f"hits={len(pts)}/16 | min_clearance={min_clr:.4f} m"
            )
            for pt in pts:
                xw, yw = robot_to_world_point(pose, pt.x_robot_m, pt.y_robot_m)
                nearest_obj, surf_err = dist_to_known_scene(xw, yw, plants_xy)
                all_surface_errs_mm.append(surf_err * 1000.0)
                print(
                    f"  sonar[{pt.sonar_idx:2d}] d={pt.dist_m:.3f}m -> "
                    f"R=({pt.x_robot_m:+.3f}, {pt.y_robot_m:+.3f}) | "
                    f"W=({xw:+.3f}, {yw:+.3f}) | dekat={nearest_obj:10s} (selisih={surf_err*1000.0:4.1f} mm)"
                )
                log_rows.append(
                    [
                        pose_name,
                        round(pose[0], 4),
                        round(pose[1], 4),
                        round(math.degrees(pose[2]), 2),
                        pt.sonar_idx,
                        round(pt.dist_m, 4),
                        round(pt.x_robot_m, 4),
                        round(pt.y_robot_m, 4),
                        round(xw, 4),
                        round(yw, 4),
                        round(pt.clearance_m, 4),
                        nearest_obj,
                        round(surf_err * 1000.0, 2),
                    ]
                )
    finally:
        rb.set_stepping(False)
        rb.stop_simulation()

    out_csv = PROJECT_ROOT / "logs" / "soal2" / "tahap3_sonar_points.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "pose_nama",
                "pose_x_m",
                "pose_y_m",
                "pose_theta_deg",
                "sonar_idx",
                "dist_m",
                "x_robot_m",
                "y_robot_m",
                "x_world_m",
                "y_world_m",
                "clearance_m",
                "objek_terdekat",
                "selisih_permukaan_mm",
            ]
        )
        w.writerows(log_rows)

    print("\n=== RINGKASAN TAHAP 3 (TRANSFORMASI SONAR) ===")
    print(f"  Total titik rintangan terpetakan : {len(log_rows)}")
    if all_surface_errs_mm:
        print(
            f"  Selisih terhadap permukaan scene : rata2={sum(all_surface_errs_mm)/len(all_surface_errs_mm):.1f} mm, "
            f"maks={max(all_surface_errs_mm):.1f} mm"
        )
    print(f"  Log CSV tersimpan                : {out_csv}")


if __name__ == "__main__":
    main()
