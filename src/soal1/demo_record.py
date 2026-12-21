"""Skrip sesi rekaman video demo Soal 1 (render 3D aktif).

Menjalankan 1 putaran penuh (3 balok) untuk mode teroptimasi atau baseline,
menampilkan status state dan KPI secara real-time, lalu menahan tampilan akhir
selama beberapa detik sebelum menghentikan simulasi agar posisi balok di
konveyor terekam jelas.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.kinematics import DobotGeometry, DobotKinematics
from src.robot import Robot
from src.stage7_optimize import make_optimized_config
from src.state_machine import CycleConfig, PickPlaceState, PickPlaceStateMachine


def main() -> None:
    parser = argparse.ArgumentParser(description="Sesi rekaman video demo CoppeliaSim")
    parser.add_argument(
        "--mode",
        choices=("optimized", "baseline"),
        default="optimized",
        help="Pilih mode demo: optimized (default) atau baseline",
    )
    parser.add_argument(
        "--hold",
        type=float,
        default=5.0,
        help="Durasi jeda menahan tampilan akhir sebelum simulasi berhenti (detik)",
    )
    parser.add_argument(
        "--countdown",
        type=int,
        default=0,
        help="Hitung mundur sebelum simulasi mulai (detik)",
    )
    args = parser.parse_args()

    if args.countdown > 0:
        for sec in range(args.countdown, 0, -1):
            print(f"Simulasi mulai dalam {sec}...", flush=True)
            time.sleep(1.0)

    rb = Robot()
    geom = DobotGeometry.from_robot(rb)
    kin = DobotKinematics(geom)

    if args.mode == "optimized":
        cfg = make_optimized_config()
        order = ("/Balok2", "/Balok1", "/Balok3")
    else:
        cfg = CycleConfig(profile="quintic")
        order = ("/Balok1", "/Balok2", "/Balok3")

    def on_state(st: PickPlaceState, detail: str) -> None:
        print(f"  [STATE] {st.name:16s} | {detail}", flush=True)

    sm = PickPlaceStateMachine(rb, kin, config=cfg, on_state=on_state)

    rb.set_display_enabled(True)
    rb.set_stepping(True)
    rb.start_simulation(wait_s=0.0)
    try:
        rb.step()
        print(f"=== DEMO REKAMAN ({args.mode.upper()}) | Urutan: {' -> '.join(order)} ===", flush=True)
        results = sm.run_cycle(order, cycle_idx=1, belt_clear_after_last=False)

        print("\n=== POSISI AKHIR BALOK DI KONVEYOR ===", flush=True)
        for bname in order:
            pw = rb.get_object_position(bname)
            ow = rb.get_object_orientation(bname)
            print(
                f"  {bname:7s} | W={[round(float(v), 4) for v in pw]} | "
                f"ori_deg={[round(float(v * 57.2958), 1) for v in ow]}",
                flush=True,
            )

        print("\n=== RINGKASAN KPI DEMO ===", flush=True)
        for r in results:
            print(
                f"  {r.block_name:7s} | sukses={r.success} | galat={r.drop_error_mm:.3f} mm | waktu={r.cycle_time_s:.2f} s",
                flush=True,
            )
        avg_t = float(np.mean([r.cycle_time_s for r in results]))
        print(f"  Rata-rata waktu siklus: {avg_t:.2f} s/balok", flush=True)

        if args.hold > 0:
            print(f"\nMenahan tampilan akhir selama {args.hold:.1f} detik untuk rekaman...", flush=True)
            time.sleep(args.hold)
    finally:
        rb.set_conveyor_velocity(0.0)
        rb.set_suction(False)
        rb.set_display_enabled(True)
        rb.set_stepping(False)
        rb.stop_simulation()


if __name__ == "__main__":
    main()
