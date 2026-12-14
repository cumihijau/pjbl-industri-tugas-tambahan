"""Tahap 7 Soal 2: Benchmark 10 skenario (termasuk jalan buntu) membandingkan 2 algoritma.

Algoritma 1: APF Murni
Algoritma 2: Hybrid APF + Wall-Following (Bug2)
"""

from __future__ import annotations

import csv
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Sequence, Tuple

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.soal2.controller import DiffDriveGeometry
from src.soal2.navigation import APFConfig, HybridNavigator, apf_step
from src.soal2.perception import sonars_to_obstacle_points
from src.soal2.robot import Robot


@dataclass(frozen=True)
class Scenario:
    name: str
    start_pose: Tuple[float, float, float]  # x, y, theta_deg
    goals: Tuple[Tuple[float, float], ...]
    plant1_xy: Tuple[float, float]
    plant2_xy: Tuple[float, float]
    extra_walls: Tuple[Tuple[str, float, float, float, float], ...]  # name, x, y, sx, sy
    max_steps_per_goal: int = 1000


def build_scenarios() -> List[Scenario]:
    return [
        Scenario("S01_Bebas_1Target", (-1.20, -1.20, 0.0), ((1.00, 1.00),), (-1.70, 1.70), (-1.30, 1.70), ()),
        Scenario("S02_Plant1_Memotong", (-1.20, -1.20, 0.0), ((0.80, 0.50),), (-0.20, -0.30), (-1.30, 1.70), ()),
        Scenario("S03_Dua_Plant_Diagonal", (-1.30, -1.30, 45.0), ((1.20, 1.20),), (-0.30, -0.30), (0.50, 0.50), ()),
        Scenario(
            "S04_Koridor_Sempit",
            (-1.30, 0.00, 0.0),
            ((1.30, 0.00),),
            (-1.70, 1.70),
            (-1.30, 1.70),
            (("Corr_Top", 0.0, 0.45, 1.40, 0.08), ("Corr_Bot", 0.0, -0.45, 1.40, 0.08)),
        ),
        Scenario(
            "S05_MultiTarget_Bebas",
            (-1.20, -1.20, 0.0),
            ((-0.20, -1.20), (1.00, -0.20), (0.80, 1.10)),
            (-1.70, 1.70),
            (-1.30, 1.70),
            (),
        ),
        Scenario(
            "S06_MultiTarget_Rintangan",
            (-1.20, -1.20, 0.0),
            ((-0.20, -1.20), (1.00, -0.20), (0.80, 1.10)),
            (0.40, -0.70),
            (0.90, 0.45),
            (),
        ),
        Scenario(
            "S07_Slalom_3_Rintangan",
            (-1.30, -0.80, 0.0),
            ((1.30, 0.80),),
            (-0.45, -0.35),
            (0.45, 0.35),
            (("Mid_Wall", 0.0, 0.0, 0.08, 0.65),),
        ),
        Scenario(
            "S08_Dinding_Lebar",
            (-1.20, 0.20, 0.0),
            ((1.20, 0.20),),
            (-1.70, 1.70),
            (-1.30, 1.70),
            (("Wide_Wall", 0.0, 0.20, 0.08, 1.20),),
        ),
        Scenario(
            "S09_JalanBuntu_U_Kiri",
            (-1.20, -0.50, 0.0),
            ((1.20, -0.50),),
            (-1.70, 1.70),
            (-1.30, 1.70),
            (
                ("U_Back", 0.35, -0.50, 0.08, 1.10),
                ("U_Top", -0.15, 0.01, 1.00, 0.08),
                ("U_Bot", -0.15, -1.01, 1.00, 0.08),
            ),
            max_steps_per_goal=1600,
        ),
        Scenario(
            "S10_JalanBuntu_U_Bawah",
            (0.00, -1.30, 90.0),
            ((0.00, 1.20),),
            (-1.70, 1.70),
            (-1.30, 1.70),
            (
                ("U2_Back", 0.00, 0.35, 1.10, 0.08),
                ("U2_Left", -0.51, -0.15, 0.08, 1.00),
                ("U2_Right", 0.51, -0.15, 0.08, 1.00),
            ),
            max_steps_per_goal=1600,
        ),
    ]


def run_one(rb: Robot, geom: DiffDriveGeometry, rob_geom: dict, mounts: list, sc: Scenario, algo: str) -> dict:
    base_obs = ["/Wall_North", "/Wall_South", "/Wall_East", "/Wall_West", "/Obstacle_Plant1", "/Obstacle_Plant2"]
    apf_cfg = APFConfig()
    nav = HybridNavigator(geom) if algo == "Hybrid_APF_Bug2" else None

    rb.set_stepping(True)
    rb.set_display_enabled(False)
    rb.start_simulation(wait_s=0.0)

    collisions = 0
    min_clr_all = 999.0
    path_len = 0.0
    goals_ok = 0
    total_time = 0.0

    try:
        rb.set_object_xy("/Obstacle_Plant1", sc.plant1_xy[0], sc.plant1_xy[1])
        rb.set_object_xy("/Obstacle_Plant2", sc.plant2_xy[0], sc.plant2_xy[1])
        extra_paths = [rb.spawn_temp_wall(n, x, y, sx, sy) for n, x, y, sx, sy in sc.extra_walls]
        obstacles = base_obs + extra_paths

        rb.set_pose(sc.start_pose[0], sc.start_pose[1], math.radians(sc.start_pose[2]))
        rb.set_wheel_velocities(0.0, 0.0)
        rb.step()

        x_prev, y_prev, _ = rb.get_pose()
        t0 = rb.get_sim_time()

        for g_xy in sc.goals:
            if nav is not None:
                nav.reset_for_goal()
            reached = False
            for _ in range(sc.max_steps_per_goal):
                pose = rb.get_pose()
                path_len += math.hypot(pose[0] - x_prev, pose[1] - y_prev)
                x_prev, y_prev = pose[0], pose[1]

                if rb.check_collision(obstacles) is not None:
                    collisions += 1

                readings = rb.read_sonars()
                pts = sonars_to_obstacle_points(
                    readings, mounts, rob_geom["chassis_length_m"], rob_geom["chassis_width_m"]
                )
                if nav is not None:
                    _, _, wl, wr, _, min_clr, _, done = nav.step(pose, g_xy, readings, pts)
                else:
                    _, _, wl, wr, _, min_clr, done = apf_step(pose, g_xy, pts, geom, apf_cfg)

                min_clr_all = min(min_clr_all, min_clr)
                rb.set_wheel_velocities(wl, wr)
                rb.step()
                if done:
                    reached = True
                    goals_ok += 1
                    break
            if not reached:
                break

        rb.set_wheel_velocities(0.0, 0.0)
        rb.step()
        total_time = rb.get_sim_time() - t0
    finally:
        rb.set_wheel_velocities(0.0, 0.0)
        rb.set_display_enabled(True)
        rb.set_stepping(False)
        rb.stop_simulation()

    tuntas = (goals_ok == len(sc.goals)) and (collisions == 0)
    return {
        "algoritma": algo,
        "skenario": sc.name,
        "tuntas": tuntas,
        "target_tercapai": f"{goals_ok}/{len(sc.goals)}",
        "waktu_s": round(total_time, 2),
        "lintasan_m": round(path_len, 3),
        "min_clearance_m": round(min_clr_all, 4),
        "tabrakan": collisions,
    }


def main() -> None:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--algo", choices=("all", "APF_Murni", "Hybrid_APF_Bug2"), default="all")
    args = parser.parse_args()

    rb = Robot()
    geom = DiffDriveGeometry.from_robot(rb)
    rob_geom = rb.get_geometry()
    mounts = rb.get_sonar_mounts()
    scenarios = build_scenarios()

    out_csv = PROJECT_ROOT / "logs" / "soal2" / "tahap7_10skenario.csv"
    out_csv.parent.mkdir(parents=True, exist_ok=True)

    algos = ("APF_Murni", "Hybrid_APF_Bug2") if args.algo == "all" else (args.algo,)
    existing_rows = []
    if args.algo != "all" and out_csv.is_file():
        with open(out_csv, newline="", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                if row["algoritma"] != args.algo:
                    row["tuntas"] = row["tuntas"] == "True"
                    row["waktu_s"] = float(row["waktu_s"])
                    row["lintasan_m"] = float(row["lintasan_m"])
                    row["min_clearance_m"] = float(row["min_clearance_m"])
                    row["tabrakan"] = int(row["tabrakan"])
                    existing_rows.append(row)

    all_rows = list(existing_rows)
    wall_t0 = time.time()

    for algo in algos:
        print(f"\n=== BENCHMARK 10 SKENARIO: {algo} ===", flush=True)
        for idx, sc in enumerate(scenarios, start=1):
            r = run_one(rb, geom, rob_geom, mounts, sc, algo)
            all_rows.append(r)
            print(
                f"  [{idx:2d}/10] {r['skenario']:24s} | tuntas={str(r['tuntas']):5s} ({r['target_tercapai']}) | "
                f"t={r['waktu_s']:5.2f}s | L={r['lintasan_m']:5.2f}m | clr={r['min_clearance_m']:.3f}m | "
                f"tabrakan={r['tabrakan']}",
                flush=True,
            )

    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(
            f,
            fieldnames=["algoritma", "skenario", "tuntas", "target_tercapai", "waktu_s", "lintasan_m", "min_clearance_m", "tabrakan"],
        )
        w.writeheader()
        w.writerows(all_rows)

    print("\n=== RINGKASAN PERBANDINGAN 10 SKENARIO ===", flush=True)
    for algo in ("APF_Murni", "Hybrid_APF_Bug2"):
        sub = [r for r in all_rows if r["algoritma"] == algo]
        n_ok = sum(1 for r in sub if r["tuntas"])
        tot_coll = sum(r["tabrakan"] for r in sub)
        avg_t = float(np.mean([r["waktu_s"] for r in sub]))
        avg_l = float(np.mean([r["lintasan_m"] for r in sub]))
        min_c = min(r["min_clearance_m"] for r in sub)
        print(
            f"  {algo:16s} | Tuntas={n_ok}/10 (target >=8) | Tabrakan={tot_coll} | "
            f"Rata2 t={avg_t:.2f}s | Rata2 L={avg_l:.2f}m | MinClr={min_c:.3f}m"
        )
    print(f"  Waktu eksekusi nyata: {time.time() - wall_t0:.1f} s | Log: {out_csv}", flush=True)


if __name__ == "__main__":
    main()
