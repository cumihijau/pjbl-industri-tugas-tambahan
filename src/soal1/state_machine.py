"""State machine pick-and-place otomatis Dobot Magician (Soal 1).

Alur state:
HOME -> PICK_APPROACH -> PICK_DOWN -> GRASP -> PICK_LIFT ->
SAFE_TRANSIT -> WAIT_DROP_CLEAR -> PLACE_APPROACH -> PLACE_DOWN ->
RELEASE -> PLACE_LIFT -> (ulangi seluruh balok) -> HOME.

Tidak memanggil simulator secara langsung; hanya berinteraksi lewat kelas Robot.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from typing import Callable, List, Optional, Sequence

import numpy as np

from src.kinematics import DobotKinematics
from src.robot import Robot
from src.trajectory import ProfileType, plan_move_j, plan_move_l


class PickPlaceState(Enum):
    HOME = auto()
    PICK_APPROACH = auto()
    PICK_DOWN = auto()
    GRASP = auto()
    PICK_LIFT = auto()
    SAFE_TRANSIT = auto()
    WAIT_DROP_CLEAR = auto()
    PLACE_APPROACH = auto()
    PLACE_DOWN = auto()
    RELEASE = auto()
    PLACE_LIFT = auto()
    DONE = auto()


@dataclass
class CycleConfig:
    """Parameter gerak dan keselamatan untuk satu siklus pick-and-place."""

    v_joint_ratio: float = 0.90
    a_joint_ratio: float = 0.50
    v_cart_m_s: float = 0.05
    a_cart_m_s2: float = 0.15
    pick_approach_m: float = 0.060
    pick_contact_offset_m: float = -0.001
    drop_approach_m: float = 0.035
    drop_release_offset_m: float = 0.001
    belt_top_world_z: float = 0.1357
    drop_zone_world_xy: tuple[float, float] = (-0.300, 0.160)
    conveyor_vel_m_s: float = 0.12
    conveyor_clear_steps: int = 40
    safe_q2_deg: float = 0.5
    safe_q3_deg: float = -9.5
    release_settle_steps: int = 5
    skip_home_between_blocks: bool = False
    parallel_conveyor: bool = False
    profile: ProfileType = "quintic"


@dataclass
class BlockResult:
    """Hasil pemindahan satu balok."""

    cycle_idx: int
    block_name: str
    success: bool
    grasp_ok: bool
    drop_error_mm: float
    cycle_time_s: float
    note: str = ""


class PickPlaceStateMachine:
    """State machine pick-and-place otomatis tanpa intervensi manusia."""

    def __init__(
        self,
        robot: Robot,
        kinematics: DobotKinematics,
        config: Optional[CycleConfig] = None,
        on_state: Optional[Callable[[PickPlaceState, str], None]] = None,
    ) -> None:
        self.rb = robot
        self.kin = kinematics
        self.cfg = config or CycleConfig()
        self.on_state = on_state
        self.state = PickPlaceState.HOME

        self.dt = self.rb.get_timestep()
        vel_acc = self.rb.get_joint_vel_accel_limits(deg=True)
        self.v_joint_max = min(v for v, _ in vel_acc[:3]) * self.cfg.v_joint_ratio
        self.a_joint_max = min(a for _, a in vel_acc[:3]) * self.cfg.a_joint_ratio
        self.q_home = np.array([0.0, self.cfg.safe_q2_deg, self.cfg.safe_q3_deg, 0.0], dtype=float)
        self._conv_steps_remaining = 0

    def _set_state(self, new_state: PickPlaceState, detail: str = "") -> None:
        self.state = new_state
        if self.on_state is not None:
            self.on_state(new_state, detail)

    def _step_once(self) -> None:
        """Majukan 1 step simulasi sambil mengelola timer konveyor paralel."""
        self.rb.step()
        if self._conv_steps_remaining > 0:
            self._conv_steps_remaining -= 1
            if self._conv_steps_remaining == 0:
                self.rb.set_conveyor_velocity(0.0)

    def _run_traj(self, q_traj: np.ndarray) -> None:
        for row in q_traj:
            self.rb.set_joint_targets(row, deg=True)
            self._step_once()

    def _step_wait(self, steps: int) -> None:
        for _ in range(steps):
            self._step_once()

    def move_j(self, q_start: np.ndarray, q_end: np.ndarray) -> np.ndarray:
        _, q_traj, _ = plan_move_j(
            q_start,
            q_end,
            self.kin,
            dt=self.dt,
            v_max_deg_s=self.v_joint_max,
            a_max_deg_s2=self.a_joint_max,
            profile=self.cfg.profile,
        )
        self._run_traj(q_traj)
        return q_traj[-1]

    def move_l(self, p_start: np.ndarray, p_end: np.ndarray, q4_deg: float = 0.0) -> np.ndarray:
        _, q_traj, _ = plan_move_l(
            p_start,
            p_end,
            self.kin,
            dt=self.dt,
            v_max_m_s=self.cfg.v_cart_m_s,
            a_max_m_s2=self.cfg.a_cart_m_s2,
            profile=self.cfg.profile,
            v_joint_max_deg_s=self.v_joint_max,
            q4_start_deg=q4_deg,
            q4_end_deg=q4_deg,
        )
        self._run_traj(q_traj)
        return q_traj[-1]

    def _wait_drop_zone_clear(self, min_extra_steps: int = 4, max_steps: int = 200) -> bool:
        """Pastikan zona letak konveyor kosong via proximity sensor."""
        # Selesaikan sisa langkah konveyor paralel jika masih berjalan
        while self._conv_steps_remaining > 0:
            self._step_once()

        detected, _ = self.rb.read_drop_sensor()
        if not detected:
            return True

        self.rb.set_conveyor_velocity(self.cfg.conveyor_vel_m_s)
        cleared = False
        for _ in range(max_steps):
            self._step_once()
            det, _ = self.rb.read_drop_sensor()
            if not det:
                self._step_wait(min_extra_steps)
                cleared = True
                break
        self.rb.set_conveyor_velocity(0.0)
        return cleared

    def _clear_belt_stepwise(self, steps: int) -> None:
        """Jalankan konveyor agar balok yang baru diletakkan menjauh dari zona letak."""
        self.rb.set_conveyor_velocity(self.cfg.conveyor_vel_m_s)
        self._step_wait(steps)
        self.rb.set_conveyor_velocity(0.0)

    def _start_belt_parallel(self, steps: int) -> None:
        """Mulai konveyor paralel sementara robot kembali mengambil balok berikutnya."""
        if steps <= 0:
            return
        self._conv_steps_remaining = steps
        self.rb.set_conveyor_velocity(self.cfg.conveyor_vel_m_s)

    def run_cycle(
        self,
        block_names: Sequence[str],
        cycle_idx: int = 1,
        belt_clear_after_last: bool = True,
        on_block: Optional[Callable[[BlockResult], None]] = None,
    ) -> List[BlockResult]:
        """Jalankan 1 siklus penuh memindahkan seluruh balok ke konveyor."""
        results: List[BlockResult] = []
        drop_xy = self.cfg.drop_zone_world_xy
        results_start_q = self.rb.get_joint_positions(deg=True)

        # Pastikan mulai dari HOME aman dan konveyor berhenti
        self._set_state(PickPlaceState.HOME, f"Siklus {cycle_idx}")
        self._conv_steps_remaining = 0
        self.rb.set_conveyor_velocity(0.0)
        q_cur = self.move_j(results_start_q, self.q_home)

        for idx, bname in enumerate(block_names):
            t_block_start = self.rb.get_sim_time()
            pw = self.rb.get_object_position(bname)
            sz = self.rb.get_shape_size(bname)

            # Koordinat target ambil (ujung suction cup menyentuh sisi atas balok)
            p_pick_w = np.array([pw[0], pw[1], pw[2] + sz[2] / 2.0 + self.cfg.pick_contact_offset_m])
            p_pick = self.rb.world_to_robot_frame(p_pick_w)
            p_pick_app = p_pick + np.array([0.0, 0.0, self.cfg.pick_approach_m])
            q_pick_app = np.append(self.kin.ik(p_pick_app, deg=True), 0.0)
            q_pick_safe_yaw = np.array(
                [q_pick_app[0], self.cfg.safe_q2_deg, self.cfg.safe_q3_deg, 0.0], dtype=float
            )

            # Kompensasi motor4 agar balok tetap lurus (yaw = 0 deg) saat diletakkan di konveyor
            q4_lo, q4_hi = self.kin.geom.joint_limits_deg[3]
            q4_place = float(np.clip(q_pick_app[0], q4_lo, q4_hi))

            # Koordinat target letak di konveyor
            p_place_w = np.array(
                [
                    drop_xy[0],
                    drop_xy[1],
                    self.cfg.belt_top_world_z + sz[2] + self.cfg.drop_release_offset_m,
                ]
            )
            p_place = self.rb.world_to_robot_frame(p_place_w)
            p_place_app = p_place + np.array([0.0, 0.0, self.cfg.drop_approach_m])
            q_place_app = np.append(self.kin.ik(p_place_app, deg=True), q4_place)
            q_transit_drop = np.array(
                [0.0, self.cfg.safe_q2_deg, self.cfg.safe_q3_deg, q4_place], dtype=float
            )

            # 1. PICK_APPROACH: putar yaw di tinggi aman, lalu turun ke approach
            self._set_state(PickPlaceState.PICK_APPROACH, bname)
            q_cur = self.move_j(q_cur, q_pick_safe_yaw)
            q_cur = self.move_j(q_cur, q_pick_app)

            # 2. PICK_DOWN (MoveL)
            self._set_state(PickPlaceState.PICK_DOWN, bname)
            q_cur = self.move_l(p_pick_app, p_pick, q4_deg=0.0)

            # 3. GRASP: aktifkan suction cup dan verifikasi terhisap
            self._set_state(PickPlaceState.GRASP, bname)
            self.rb.set_suction(True)
            grasp_ok = False
            for _ in range(10):
                self._step_once()
                if self.rb.is_suction_attached():
                    grasp_ok = True
                    break

            # 4. PICK_LIFT (MoveL naik vertikal)
            self._set_state(PickPlaceState.PICK_LIFT, bname)
            q_cur = self.move_l(p_pick, p_pick_app, q4_deg=0.0)
            if not self.rb.is_suction_attached():
                grasp_ok = False

            # 5. SAFE_TRANSIT: angkat ke ketinggian aman maksimum, putar q1 ke 0 deg sambil kompensasi motor4
            self._set_state(PickPlaceState.SAFE_TRANSIT, bname)
            q_cur = self.move_j(q_cur, q_pick_safe_yaw)
            q_cur = self.move_j(q_cur, q_transit_drop)

            # 6. WAIT_DROP_CLEAR: cek sensor zona letak kosong sebelum mendekati zona letak
            self._set_state(PickPlaceState.WAIT_DROP_CLEAR, bname)
            zone_clear = self._wait_drop_zone_clear()
            if not zone_clear:
                self.rb.set_suction(False)
                t_end = self.rb.get_sim_time()
                res_fail = BlockResult(
                    cycle_idx, bname, False, grasp_ok, 999.0, t_end - t_block_start, "Zona letak tidak kosong"
                )
                results.append(res_fail)
                if on_block is not None:
                    on_block(res_fail)
                continue

            # 7. PLACE_APPROACH -> PLACE_DOWN (MoveL)
            self._set_state(PickPlaceState.PLACE_APPROACH, bname)
            q_cur = self.move_j(q_cur, q_place_app)
            self._set_state(PickPlaceState.PLACE_DOWN, bname)
            q_cur = self.move_l(p_place_app, p_place, q4_deg=q4_place)

            # 8. RELEASE: matikan suction, beri waktu balok menapak di belt, lalu ukur galat XY
            self._set_state(PickPlaceState.RELEASE, bname)
            self.rb.set_suction(False)
            self._step_wait(self.cfg.release_settle_steps)

            placed_w = self.rb.get_object_position(bname)
            drop_err_mm = float(
                np.hypot(placed_w[0] - drop_xy[0], placed_w[1] - drop_xy[1]) * 1000.0
            )
            on_belt_z = abs(float(placed_w[2]) - (self.cfg.belt_top_world_z + sz[2] / 2.0)) <= 0.010

            # 9. PLACE_LIFT (MoveL naik vertikal)
            self._set_state(PickPlaceState.PLACE_LIFT, bname)
            q_cur = self.move_l(p_place, p_place_app, q4_deg=q4_place)

            has_next = idx < len(block_names) - 1
            if not (self.cfg.skip_home_between_blocks and has_next):
                q_cur = self.move_j(q_cur, self.q_home)

            # Geser balok di konveyor agar slot kosong untuk balok berikutnya
            if has_next or belt_clear_after_last:
                if self.cfg.parallel_conveyor and has_next:
                    self._start_belt_parallel(self.cfg.conveyor_clear_steps)
                else:
                    self._clear_belt_stepwise(self.cfg.conveyor_clear_steps)

            t_block_end = self.rb.get_sim_time()
            ok = bool(grasp_ok and on_belt_z and drop_err_mm <= 5.0)
            note = "OK" if ok else f"grasp={grasp_ok}, on_belt_z={on_belt_z}, err={drop_err_mm:.2f}mm"
            res_ok = BlockResult(
                cycle_idx=cycle_idx,
                block_name=bname,
                success=ok,
                grasp_ok=grasp_ok,
                drop_error_mm=drop_err_mm,
                cycle_time_s=t_block_end - t_block_start,
                note=note,
            )
            results.append(res_ok)
            if on_block is not None:
                on_block(res_ok)

        # Kembali ke HOME setelah semua balok dipindahkan
        self._set_state(PickPlaceState.HOME, "Selesai siklus")
        q_cur = self.move_j(q_cur, self.q_home)
        self._set_state(PickPlaceState.DONE, f"Siklus {cycle_idx} selesai")
        return results
