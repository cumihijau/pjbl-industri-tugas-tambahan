"""Tahap 6: Uji ketahanan baseline >= 30 siklus pick-and-place tanpa intervensi manusia.

Secara default menjalankan 10 putaran x 3 balok = 30 siklus pemindahan balok
secara kontinu, me-reset posisi balok antar-putaran tanpa menghentikan simulasi,
serta mencatat seluruh hasil (termasuk yang gagal) ke logs/tahap6_baseline_30siklus.csv.
"""

from __future__ import annotations

import argparse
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
from src.state_machine import BlockResult, CycleConfig, PickPlaceStateMachine


def main() -> None:
    parser = argparse.ArgumentParser(description="Benchmark baseline Tahap 6 (>= 30 siklus)")
    parser.add_argument("--rounds", type=int, default=10, help="Jumlah putaran (3 balok per putaran)")
    parser.add_argument("--render", action="store_true", help="Tetap aktifkan render 3D saat benchmark")
    parser.add_argument(
        "--out",
        type=str,
        default=str(PROJECT_ROOT / "logs" / "tahap6_baseline_30siklus.csv"),
        help="Path output log CSV",
    )
    args = parser.parse_args()

    rb = Robot()
    geom = DobotGeometry.from_robot(rb)
    kin = DobotKinematics(geom)
    cfg = CycleConfig(profile="quintic")
    sm = PickPlaceStateMachine(rb, kin, config=cfg)

    blocks = ("/Balok1", "/Balok2", "/Balok3")
    saved_poses = rb.capture_objects_pose(blocks)

    all_results: list[BlockResult] = []
    wall_t0 = time.time()
    total_blocks = args.rounds * len(blocks)

    def handle_block(res: BlockResult) -> None:
        all_results.append(res)
        global_idx = len(all_results)
        elapsed = time.time() - wall_t0
        print(
            f"  [Siklus {global_idx:2d}/{total_blocks} | Putaran {res.cycle_idx:2d}] "
            f"{res.block_name:7s} | sukses={str(res.success):5s} | grasp={str(res.grasp_ok):5s} | "
            f"galat={res.drop_error_mm:5.3f} mm | t_siklus={res.cycle_time_s:5.2f} s | "
            f"wall={elapsed:6.1f} s | {res.note}",
            flush=True,
        )

    rb.set_stepping(True)
    if not args.render:
        rb.set_display_enabled(False)
    rb.start_simulation(wait_s=0.0)
    try:
        rb.step()
        print(
            f"=== MULAI BENCHMARK TAHAP 6: {args.rounds} putaran x {len(blocks)} balok = {total_blocks} siklus ===",
            flush=True,
        )

        for r_idx in range(1, args.rounds + 1):
            if r_idx > 1:
                rb.set_suction(False)
                rb.set_conveyor_velocity(0.0)
                rb.restore_objects_pose(saved_poses)
                for _ in range(4):
                    rb.step()

            sm.run_cycle(blocks, cycle_idx=r_idx, belt_clear_after_last=False, on_block=handle_block)
    finally:
        rb.set_conveyor_velocity(0.0)
        rb.set_suction(False)
        rb.set_display_enabled(True)
        rb.set_stepping(False)
        rb.stop_simulation()

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(
            ["siklus_global", "putaran", "balok", "sukses", "grasp_ok", "galat_balok_mm", "waktu_siklus_s", "catatan"]
        )
        for i, res in enumerate(all_results, start=1):
            w.writerow(
                [
                    i,
                    res.cycle_idx,
                    res.block_name,
                    int(res.success),
                    int(res.grasp_ok),
                    round(res.drop_error_mm, 3),
                    round(res.cycle_time_s, 3),
                    res.note,
                ]
            )

    n_total = len(all_results)
    n_ok = sum(1 for r in all_results if r.success)
    pct_ok = 100.0 * n_ok / max(1, n_total)
    errs = [r.drop_error_mm for r in all_results if r.grasp_ok]
    times = [r.cycle_time_s for r in all_results]

    print("\n=== RINGKASAN KPI BASELINE TAHAP 6 ===", flush=True)
    print(f"  Total siklus balok   : {n_total} (target >= 30)")
    print(f"  Keberhasilan         : {n_ok}/{n_total} ({pct_ok:.2f}%, target >= 95%)")
    if errs:
        print(f"  Galat posisi balok   : rata2={np.mean(errs):.3f} mm, maks={np.max(errs):.3f} mm (target <= 5.0 mm)")
    print(f"  Waktu siklus/balok   : rata2={np.mean(times):.2f} s, min={np.min(times):.2f} s, maks={np.max(times):.2f} s")
    print(f"  Waktu eksekusi nyata : {time.time() - wall_t0:.1f} s")
    print(f"  Log CSV tersimpan    : {out_path}", flush=True)


if __name__ == "__main__":
    main()
