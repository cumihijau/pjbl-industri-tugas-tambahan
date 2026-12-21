"""Kelas Robot (arsitektur teach pendant MP3).

Satu-satunya modul/kelas yang berkomunikasi langsung dengan CoppeliaSim
melalui ZMQ Remote API. Seluruh dimensi robot dan batas sendi dibaca
langsung dari scene.
"""

from __future__ import annotations

import math
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


class Robot:
    """Antarmuka tunggal ke simulator CoppeliaSim untuk Dobot Magician + sel kerja."""

    def __init__(
        self,
        dobot_path: str = "/Dobot",
        conveyor_path: str = "/ConveyorFitted",
        drop_sensor_path: str = "/DropZoneSensor",
        host: str = "127.0.0.1",
        port: int = 23000,
    ) -> None:
        self._client = RemoteAPIClient(host, port)
        self._sim = self._client.require("sim")

        self._dobot = self._sim.getObject(dobot_path)
        self._tree_by_alias: Dict[str, int] = {}
        for h in self._sim.getObjectsInTree(self._dobot):
            try:
                self._tree_by_alias.setdefault(self._sim.getObjectAlias(h), h)
            except Exception:
                pass

        self._joints: List[int] = [
            self._sim.getObject(f"{dobot_path}/motor{i}") for i in range(1, 5)
        ]
        self._aux_motor1 = self._sim.getObject(f"{dobot_path}/auxMotor1")
        self._aux_motor2 = self._sim.getObject(f"{dobot_path}/auxMotor2")
        self._suction = self._sim.getObject(f"{dobot_path}/suctionCup")
        self._suction_link2 = self._sim.getObject(
            f"{dobot_path}/suctionCup/suctionCup_link2"
        )
        self._suction_dummy_a = self._sim.getObject(f"{dobot_path}/suctionCup/DummyA")
        self._tcp = self._sim.getObject(f"{dobot_path}/suctionCup/connection")

        self._conveyor = self._try_get_object(conveyor_path)
        self._drop_sensor = self._try_get_object(drop_sensor_path)

        # Baca batas sendi langsung dari scene: getJointInterval mengembalikan [min, range]
        self._joint_limits_rad: List[Tuple[float, float]] = []
        self._joint_max_vel_rad: List[float] = []
        self._joint_max_acc_rad: List[float] = []
        for jh in self._joints:
            cyclic, iv = self._sim.getJointInterval(jh)
            if cyclic:
                self._joint_limits_rad.append((-math.pi, math.pi))
            else:
                self._joint_limits_rad.append((float(iv[0]), float(iv[0] + iv[1])))
            vaj = self._sim.getProperty(jh, "maxVelAccelJerk", {"noError": True})
            if vaj and len(vaj) >= 2:
                self._joint_max_vel_rad.append(float(vaj[0]))
                self._joint_max_acc_rad.append(float(vaj[1]))
            else:
                self._joint_max_vel_rad.append(math.radians(22.0))
                self._joint_max_acc_rad.append(math.radians(360.0))

        # Baca geometri link langsung dari posisi objek di scene
        self._geometry = self._measure_geometry_from_scene()

    def _try_get_object(self, path: str) -> Optional[int]:
        try:
            return self._sim.getObject(path)
        except Exception:
            return None

    def _measure_geometry_from_scene(self) -> Dict[str, object]:
        """Ukur dimensi link dan posisi base langsung dari scene."""
        base_w = np.array(self._sim.getObjectPosition(self._dobot, -1), dtype=float)
        base_ori_w = np.array(
            self._sim.getObjectOrientation(self._dobot, -1), dtype=float
        )
        m1_w = np.array(self._sim.getObjectPosition(self._joints[0], -1), dtype=float)
        m2_w = np.array(self._sim.getObjectPosition(self._joints[1], -1), dtype=float)
        elbow_w = np.array(self._sim.getObjectPosition(self._aux_motor1, -1), dtype=float)
        wrist_w = np.array(self._sim.getObjectPosition(self._aux_motor2, -1), dtype=float)
        tcp_w = np.array(self._sim.getObjectPosition(self._tcp, -1), dtype=float)

        # Hitung sumbu lengan saat ini di bidang horizontal (XY dunia) dari motor1 -> elbow
        v_arm_xy = elbow_w[:2] - m1_w[:2]
        norm_xy = float(np.linalg.norm(v_arm_xy))
        if norm_xy > 1e-6:
            u_r = v_arm_xy / norm_xy
        else:
            # Fallback jika lengan lurus vertikal penuh: gunakan arah -Y dari orientasi base
            u_r = np.array([0.0, -1.0], dtype=float)

        def to_rz(p_w: np.ndarray) -> np.ndarray:
            dp = p_w - m1_w
            r = float(np.dot(dp[:2], u_r))
            z = float(p_w[2] - base_w[2])
            return np.array([r, z], dtype=float)

        # Proyeksi titik sendi bahu (motor2 berada pada r_shoulder, z_shoulder; offset lateral diabaikan)
        p_sh = to_rz(m2_w)
        p_el = to_rz(elbow_w)
        p_wr = to_rz(wrist_w)
        p_tcp = to_rz(tcp_w)

        l2 = float(np.linalg.norm(p_el - p_sh))
        l3 = float(np.linalg.norm(p_wr - p_el))
        d_tool_r = float(p_tcp[0] - p_wr[0])
        d_tool_z = float(p_tcp[1] - p_wr[1])

        return {
            "base_pos_world": base_w,
            "base_ori_world": base_ori_w,
            "r_shoulder": float(p_sh[0]),
            "z_shoulder": float(p_sh[1]),
            "L2": l2,
            "L3": l3,
            "tool_offset_r": d_tool_r,
            "tool_offset_z": d_tool_z,
        }

    # ------------------------------------------------------------------
    # Kontrol simulasi
    # ------------------------------------------------------------------
    def start_simulation(self, wait_s: float = 0.5) -> None:
        if self._sim.getSimulationState() == self._sim.simulation_stopped:
            self._sim.startSimulation()
            t0 = time.time()
            while self._sim.getSimulationState() == self._sim.simulation_stopped:
                if time.time() - t0 > 5.0:
                    raise TimeoutError("Simulasi gagal mulai.")
                time.sleep(0.05)
        if wait_s > 0:
            time.sleep(wait_s)

    def stop_simulation(self) -> None:
        if self._sim.getSimulationState() != self._sim.simulation_stopped:
            self._sim.stopSimulation()
            t0 = time.time()
            while self._sim.getSimulationState() != self._sim.simulation_stopped:
                if time.time() - t0 > 5.0:
                    raise TimeoutError("Simulasi gagal berhenti.")
                time.sleep(0.05)

    def set_stepping(self, enabled: bool) -> None:
        self._sim.setStepping(enabled)

    def step(self) -> None:
        self._sim.step()

    def get_sim_time(self) -> float:
        return float(self._sim.getSimulationTime())

    def get_timestep(self) -> float:
        return float(self._sim.getSimulationTimeStep())

    # ------------------------------------------------------------------
    # Pembacaan parameter dari scene
    # ------------------------------------------------------------------
    def get_joint_limits(self, deg: bool = True) -> List[Tuple[float, float]]:
        if deg:
            return [
                (math.degrees(lo), math.degrees(hi))
                for lo, hi in self._joint_limits_rad
            ]
        return list(self._joint_limits_rad)

    def get_joint_vel_accel_limits(self, deg: bool = True) -> List[Tuple[float, float]]:
        if deg:
            return [
                (math.degrees(v), math.degrees(a))
                for v, a in zip(self._joint_max_vel_rad, self._joint_max_acc_rad)
            ]
        return list(zip(self._joint_max_vel_rad, self._joint_max_acc_rad))

    def get_geometry(self) -> Dict[str, object]:
        return dict(self._geometry)

    def get_shape_size(self, path: str) -> np.ndarray:
        h = self._sim.getObject(path)
        mn = np.array(
            [
                self._sim.getObjectFloatParam(h, self._sim.objfloatparam_objbbox_min_x),
                self._sim.getObjectFloatParam(h, self._sim.objfloatparam_objbbox_min_y),
                self._sim.getObjectFloatParam(h, self._sim.objfloatparam_objbbox_min_z),
            ],
            dtype=float,
        )
        mx = np.array(
            [
                self._sim.getObjectFloatParam(h, self._sim.objfloatparam_objbbox_max_x),
                self._sim.getObjectFloatParam(h, self._sim.objfloatparam_objbbox_max_y),
                self._sim.getObjectFloatParam(h, self._sim.objfloatparam_objbbox_max_z),
            ],
            dtype=float,
        )
        return mx - mn

    def get_object_position(self, path: str, relative_to_base: bool = False) -> np.ndarray:
        h = self._sim.getObject(path)
        ref = self._dobot if relative_to_base else -1
        return np.array(self._sim.getObjectPosition(h, ref), dtype=float)

    def get_object_orientation(self, path: str, relative_to_base: bool = False) -> np.ndarray:
        h = self._sim.getObject(path)
        ref = self._dobot if relative_to_base else -1
        return np.array(self._sim.getObjectOrientation(h, ref), dtype=float)

    # ------------------------------------------------------------------
    # Teach pendant: baca & perintah sendi / TCP
    # ------------------------------------------------------------------
    def clamp_joints(self, q: np.ndarray, deg: bool = True) -> np.ndarray:
        q_rad = np.radians(q) if deg else np.asarray(q, dtype=float)
        clamped = np.array(
            [
                min(max(float(val), lo), hi)
                for val, (lo, hi) in zip(q_rad, self._joint_limits_rad)
            ],
            dtype=float,
        )
        return np.degrees(clamped) if deg else clamped

    def get_joint_positions(self, deg: bool = True) -> np.ndarray:
        q_rad = np.array(
            [self._sim.getJointPosition(jh) for jh in self._joints], dtype=float
        )
        return np.degrees(q_rad) if deg else q_rad

    def set_joint_targets(self, q: np.ndarray, deg: bool = True) -> np.ndarray:
        q_rad = np.radians(q) if deg else np.asarray(q, dtype=float)
        n = min(len(q_rad), len(self._joints))
        out_rad = []
        for i in range(n):
            lo, hi = self._joint_limits_rad[i]
            val = min(max(float(q_rad[i]), lo), hi)
            self._sim.setJointTargetPosition(self._joints[i], val)
            out_rad.append(val)
        res = np.array(out_rad, dtype=float)
        return np.degrees(res) if deg else res

    def set_joint_max_velocity(self, vel_deg_s: float) -> None:
        vel_rad = math.radians(vel_deg_s)
        for jh in self._joints:
            self._sim.setJointTargetVelocity(jh, vel_rad)

    def get_tcp_world(self) -> np.ndarray:
        return np.array(self._sim.getObjectPosition(self._tcp, -1), dtype=float)

    def get_tcp_robot_frame(self) -> np.ndarray:
        """Posisi TCP dalam frame robot konvensi standar:
        +X = maju (saat q1=0, arah -Y dunia), +Y = kiri (+X dunia), +Z = atas (+Z dunia),
        asal (0,0,0) pada pusat base /Dobot di bidang dasar.
        """
        tcp_w = self.get_tcp_world()
        base_w = self._geometry["base_pos_world"]
        dp = tcp_w - base_w
        return np.array([-dp[1], dp[0], dp[2]], dtype=float)

    def world_to_robot_frame(self, p_world: np.ndarray) -> np.ndarray:
        base_w = self._geometry["base_pos_world"]
        dp = np.asarray(p_world, dtype=float) - base_w
        return np.array([-dp[1], dp[0], dp[2]], dtype=float)

    def robot_to_world_frame(self, p_robot: np.ndarray) -> np.ndarray:
        base_w = self._geometry["base_pos_world"]
        pr = np.asarray(p_robot, dtype=float)
        return np.array(
            [base_w[0] + pr[1], base_w[1] - pr[0], base_w[2] + pr[2]], dtype=float
        )

    # ------------------------------------------------------------------
    # End-effector (Suction Cup), Konveyor, dan Sensor Zona Letak
    # ------------------------------------------------------------------
    def set_suction(self, on: bool) -> None:
        # /Dobot/suctionCup/Script merupakan child dari suctionCup_link2,
        # sehingga modelBase ('..') di skrip tersebut adalah suctionCup_link2.
        self._sim.writeCustomStringData(
            self._suction_link2, "activity", "on" if on else "off"
        )

    def is_suction_attached(self) -> bool:
        return self._sim.getObjectParent(self._suction_dummy_a) != self._suction_link2

    def set_conveyor_velocity(self, vel_m_s: float) -> None:
        if self._conveyor is None:
            raise RuntimeError("Objek konveyor tidak ditemukan di scene.")
        self._sim.setBufferProperty(
            self._conveyor, "customData.__ctrl__", self._sim.packTable({"vel": float(vel_m_s)})
        )

    def read_drop_sensor(self) -> Tuple[bool, float]:
        if self._drop_sensor is None:
            raise RuntimeError("Objek /DropZoneSensor tidak ditemukan di scene.")
        res, dist, *_ = self._sim.readProximitySensor(self._drop_sensor)
        return bool(res > 0), float(dist)

    def set_display_enabled(self, enabled: bool) -> None:
        """Aktifkan/nonaktifkan render 3D saat benchmark panjang."""
        self._sim.setBoolParam(self._sim.boolparam_display_enabled, bool(enabled))

    def capture_objects_pose(
        self, paths: Sequence[str]
    ) -> Dict[str, Tuple[List[float], List[float]]]:
        """Simpan posisi dan orientasi awal objek untuk reset antar-putaran."""
        saved: Dict[str, Tuple[List[float], List[float]]] = {}
        for p in paths:
            h = self._sim.getObject(p)
            pos = list(self._sim.getObjectPosition(h, -1))
            ori = list(self._sim.getObjectOrientation(h, -1))
            saved[p] = (pos, ori)
        return saved

    def restore_objects_pose(
        self, saved: Dict[str, Tuple[Sequence[float], Sequence[float]]]
    ) -> None:
        """Kembalikan objek dinamis ke posisi awal tanpa menghentikan simulasi."""
        for p, (pos, ori) in saved.items():
            h = self._sim.getObject(p)
            self._sim.resetDynamicObject(h)
            self._sim.setObjectPosition(h, -1, list(pos))
            self._sim.setObjectOrientation(h, -1, list(ori))
