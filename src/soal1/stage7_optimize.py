"""Tahap 7: Optimasi kecepatan, tinggi approach, konveyor paralel, dan urutan ambil.

Membandingkan beberapa urutan ambil balok pada 1 putaran (3 balok), memilih
urutan tercepat yang tetap 100% sukses dan lurus, lalu menjalankan uji penuh
>= 30 siklus dan membandingkannya dengan baseline Tahap 6.
"""

from __future__ import annotations

import argparse
import csv
import sys
import time
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.kinematics import DobotGeometry, DobotKinematics
from src.robot import Robot
from src.state_machine import BlockResult, CycleConfig, PickPlaceStateMachine


def make_optimized_config() -> CycleConfig:
    return CycleConfig(
        v_joint_ratio=0.98,
        a_joint_ratio=0.90,
        v_cart_m_s=0.12,
        a_cart_m_s2=0.45,
        pick_approach_m=0.040,
        pick_contact_offset_m=-0.001,
        drop_approach_m=0.025,
        drop_release_offset_m=0.001,
        conveyor_vel_m_s=0.12,
        conveyor_clear_steps=40,
        safe_q2_deg=0.5,
        safe_q3_deg=-9.5,
        release_settle_steps=2,
        skip_home_between_blocks=True,
        parallel_conveyor=True,
        profile="quintic",
    )


def compare_orders(
    rb: Robot,
    kin: DobotKinematics,
    cfg: CycleConfig,
    saved_poses: Dict[str, Tuple[List[float], List[float]]],
    render: bool,
) -> Tuple[Tuple[str, ...], List[list]]:
    candidates: List[Tuple[str, Tuple[str, ...]]] = [
        ("Urutan_123_awal", ("/Balok1", "/Balok2", "/Balok3")),
        ("Urutan_213_terdekat_kanan", ("/Balok2", "/Balok1", "/Balok3")),
        ("Urutan_231_bolak_balik", ("/Balok2", "/Balok3", "/Balok1")),
    ]

    comp_rows: List[list] = []
    best_order = candidates[0][1]
    best_time = float("inf")

    rb.set_stepping(True)
    if not render:
        rb.set_display_enabled(False)
    rb.start_simulation(wait_s=0.0)
    try:
        rb.step()
        sm = PickPlaceStateMachine(rb, kin, config=cfg)

        for idx, (label, order) in enumerate(candidates, start=1):
            if idx > 1:
                rb.set_suction(False)
                rb.set_conveyor_velocity(0.0)
                rb.restore_objects_pose(saved_poses)
                for _ in range(4):
                    rb.step()

            res = sm.run_cycle(order, cycle_idx=idx, belt_clear_after_last=False)
            n_ok = sum(1 for r in res if r.success)
            avg_t = float(np.mean([r.cycle_time_s for r in res]))
            tot_t = float(np.sum([r.cycle_time_s for r in res]))
            max_err = float(np.max([r.drop_error_mm for r in res]))

            # Cek kemiringan akhir balok di konveyor
            max_tilt = 0.0
            for b in order:
                ow = rb.get_object_orientation(b)
                max_tilt = max(max_tilt, float(np.max(np.abs(np.degrees(ow)))))

            print(
                f"  [Urutan {label:24s}] sukses={n_ok}/{len(order)} | "
                f"rata2={avg_t:.2f} s/balok (total {tot_t:.2f} s) | "
                f"max_err={max_err:.3f} mm | max_ori={max_tilt:.2f} deg",
                flush=True,
            )
            comp_rows.append(
                [label, "->".join(order), n_ok, len(order), round(avg_t, 3), round(tot_t, 3), round(max_err, 3), round(max_tilt, 2)]
            )

            if n_ok == len(order) and max_err <= 5.0 and avg_t < best_time:
                best_time = avg_t
                best_order = order
    finally:
        rb.set_conveyor_velocity(0.0)
        rb.set_suction(False)
        rb.set_display_enabled(True)
        rb.set_stepping(False)
        rb.stop_simulation()

    return best_order, comp_rows


def run_benchmark(
    rb: Robot,
    kin: DobotKinematics,
    cfg: CycleConfig,
    order: Sequence[str],
    rounds: int,
    saved_poses: Dict[str, Tuple[List[float], List[float]]],
    render: bool,
) -> List[BlockResult]:
    sm = PickPlaceStateMachine(rb, kin, config=cfg)
    all_results: List[BlockResult] = []
    wall_t0 = time.time()
    total_blocks = rounds * len(order)

    def handle_block(res: BlockResult) -> None:
        all_results.append(res)
        g_idx = len(all_results)
        elapsed = time.time() - wall_t0
        print(
            f"  [Siklus {g_idx:2d}/{total_blocks} | Putaran {res.cycle_idx:2d}] "
            f"{res.block_name:7s} | sukses={str(res.success):5s} | grasp={str(res.grasp_ok):5s} | "
            f"galat={res.drop_error_mm:5.3f} mm | t_siklus={res.cycle_time_s:5.2f} s | "
            f"wall={elapsed:6.1f} s | {res.note}",
            flush=True,
        )

    rb.set_stepping(True)
    if not render:
        rb.set_display_enabled(False)
    rb.start_simulation(wait_s=0.0)
    try:
        rb.step()
        for r_idx in range(1, rounds + 1):
            if r_idx > 1:
                rb.set_suction(False)
                rb.set_conveyor_velocity(0.0)
                rb.restore_objects_pose(saved_poses)
                for _ in range(4):
                    rb.step()
            sm.run_cycle(order, cycle_idx=r_idx, belt_clear_after_last=False, on_block=handle_block)
    finally:
        rb.set_conveyor_velocity(0.0)
        rb.set_suction(False)
        rb.set_display_enabled(True)
        rb.set_stepping(False)
        rb.stop_simulation()

    return all_results


def load_baseline_stats(csv_path: Path) -> Tuple[float, float, float]:
    if not csv_path.is_file():
        return 0.0, 0.0, 0.0
    times, errs, oks = [], [], []
    with open(csv_path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            oks.append(int(row["sukses"]))
            errs.append(float(row["galat_balok_mm"]))
            times.append(float(row["waktu_siklus_s"]))
    return 100.0 * float(np.mean(oks)), float(np.mean(errs)), float(np.mean(times))


def main() -> None:
    parser = argparse.ArgumentParser(description="Optimasi Tahap 7")
    parser.add_argument("--rounds", type=int, default=10, help="Jumlah putaran uji penuh (3 balok/putaran)")
    parser.add_argument("--compare-only", action="store_true", help="Hanya bandingkan urutan ambil (1 putaran/urutan)")
    parser.add_argument("--order", type=str, default="", help="Gunakan urutan tetap (pisah koma), lewati compare_orders")
    parser.add_argument("--render", action="store_true", help="Tetap aktifkan render 3D")
    args = parser.parse_args()

    rb = Robot()
    geom = DobotGeometry.from_robot(rb)
    kin = DobotKinematics(geom)
    cfg = make_optimized_config()
    saved_poses = rb.capture_objects_pose(("/Balok1", "/Balok2", "/Balok3"))

    if args.order:
        best_order = tuple(s.strip() for s in args.order.split(",") if s.strip())
        print(f"Menggunakan urutan terpilih: {' -> '.join(best_order)}", flush=True)
    else:
        print("=== TAHAP 7A: PERBANDINGAN URUTAN AMBIL (PARAMETER TEROPTIMASI) ===", flush=True)
        best_order, comp_rows = compare_orders(rb, kin, cfg, saved_poses, args.render)

        order_csv = PROJECT_ROOT / "logs" / "tahap7_order_comparison.csv"
        with open(order_csv, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["label", "urutan", "sukses", "total", "rata2_s", "total_s", "max_galat_mm", "max_ori_deg"])
            w.writerows(comp_rows)
        print(f"Urutan terpilih: {' -> '.join(best_order)} (log: {order_csv})", flush=True)

        if args.compare_only:
            return

    print(
        f"\n=== TAHAP 7B: UJI TEROPTIMASI {args.rounds} PUTARAN x {len(best_order)} BALOK = {args.rounds * len(best_order)} SIKLUS ===",
        flush=True,
    )
    wall_t0 = time.time()
    all_results = run_benchmark(rb, kin, cfg, best_order, args.rounds, saved_poses, args.render)

    opt_csv = PROJECT_ROOT / "logs" / "tahap7_optimized_30siklus.csv"
    with open(opt_csv, "w", newline="", encoding="utf-8") as f:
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

    base_ok, base_err, base_t = load_baseline_stats(PROJECT_ROOT / "logs" / "tahap6_baseline_30siklus.csv")
    opt_t = float(np.mean(times))
    speedup_pct = 100.0 * (base_t - opt_t) / base_t if base_t > 0 else 0.0

    print("\n=== PERBANDINGAN SEBELUM vs SESUDAH OPTIMASI (30 SIKLUS) ===", flush=True)
    print(f"  Keberhasilan         : {base_ok:.2f}% -> {pct_ok:.2f}% ({n_ok}/{n_total}, target >= 95%)")
    if errs:
        print(f"  Galat posisi balok   : {base_err:.3f} mm -> {np.mean(errs):.3f} mm (maks {np.max(errs):.3f} mm, target <= 5.0 mm)")
    print(f"  Waktu siklus/balok   : {base_t:.2f} s -> {opt_t:.2f} s (turun {base_t - opt_t:.2f} s / {speedup_pct:.1f}%)")
    print(f"  Waktu eksekusi nyata : {time.time() - wall_t0:.1f} s")
    print(f"  Log CSV tersimpan    : {opt_csv}", flush=True)


if __name__ == "__main__":
    main()
