"""Tahap 4: Uji state machine pick-and-place penuh (1 siklus = 3 balok) di CoppeliaSim."""

from __future__ import annotations

import csv
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from src.kinematics import DobotGeometry, DobotKinematics
from src.robot import Robot
from src.state_machine import CycleConfig, PickPlaceState, PickPlaceStateMachine


def main() -> None:
    rb = Robot()
    geom = DobotGeometry.from_robot(rb)
    kin = DobotKinematics(geom)

    def log_state(state: PickPlaceState, detail: str) -> None:
        print(f"  [STATE] {state.name:16s} | {detail}")

    cfg = CycleConfig(profile="quintic")
    sm = PickPlaceStateMachine(rb, kin, config=cfg, on_state=log_state)
    blocks = ("/Balok1", "/Balok2", "/Balok3")

    rb.set_stepping(True)
    rb.start_simulation(wait_s=0.0)
    try:
        rb.step()
        print("=== MULAI UJI STATE MACHINE TAHAP 4 (3 BALOK) ===")
        results = sm.run_cycle(blocks, cycle_idx=1, belt_clear_after_last=False)
        print("\n=== POSISI AKHIR BALOK DI KONVEYOR ===")
        for bname in blocks:
            pw = rb.get_object_position(bname)
            ow = rb.get_object_orientation(bname)
            print(
                f"  {bname:8s} | W={[round(float(v), 4) for v in pw]} | "
                f"ori_deg={[round(float(v * 57.2958), 1) for v in ow]}"
            )
    finally:
        rb.set_stepping(False)
        rb.stop_simulation()

    log_path = PROJECT_ROOT / "logs" / "tahap4_state_machine.csv"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with open(log_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["siklus", "balok", "sukses", "grasp_ok", "galat_balok_mm", "waktu_s", "catatan"])
        for r in results:
            w.writerow(
                [
                    r.cycle_idx,
                    r.block_name,
                    int(r.success),
                    int(r.grasp_ok),
                    round(r.drop_error_mm, 3),
                    round(r.cycle_time_s, 3),
                    r.note,
                ]
            )

    print("\n=== HASIL UJI TAHAP 4 ===")
    sukses_cnt = sum(1 for r in results if r.success)
    for r in results:
        print(
            f"  {r.block_name:8s} | sukses={r.success} | grasp={r.grasp_ok} | "
            f"galat={r.drop_error_mm:.3f} mm | waktu={r.cycle_time_s:.2f} s | {r.note}"
        )
    print(f"  Total sukses: {sukses_cnt}/{len(results)} ({100.0*sukses_cnt/len(results):.1f}%)")
    print(f"  Log tersimpan: {log_path}")


if __name__ == "__main__":
    main()
