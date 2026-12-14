"""Kelas Robot Pioneer P3DX (arsitektur teach pendant MP3) untuk Soal 2.

Satu-satunya modul/kelas di Soal 2 yang berkomunikasi langsung dengan
CoppeliaSim melalui ZMQ Remote API. Seluruh parameter roda dan 16 sonar
dibaca langsung dari scene.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


@dataclass(frozen=True)
class SonarMount:
    """Posisi dan arah satu sensor sonar di frame lokal Pioneer P3DX."""

    index: int
    x_m: float
    y_m: float
    z_m: float
    angle_rad: float
    max_range_m: float


class Robot:
    """Antarmuka tunggal CoppeliaSim untuk Pioneer P3DX + 16 sonar."""

    def __init__(
        self,
        robot_path: str = "/PioneerP3DX",
        host: str = "127.0.0.1",
        port: int = 23000,
    ) -> None:
        self._client = RemoteAPIClient(host, port)
        self._sim = self._client.require("sim")

        self._base = self._sim.getObject(robot_path)
        self._left_motor = self._sim.getObject(f"{robot_path}/leftMotor")
        self._right_motor = self._sim.getObject(f"{robot_path}/rightMotor")
        self._left_wheel = self._sim.getObject(f"{robot_path}/leftWheel")
        self._right_wheel = self._sim.getObject(f"{robot_path}/rightWheel")

        self._sonars: List[int] = [
            self._sim.getObject(f"{robot_path}/ultrasonicSensor", {"index": i})
            for i in range(16)
        ]

        # Koleksi robot vs seluruh rintangan luar untuk deteksi tabrakan
        self._robot_tree = list(self._sim.getObjectsInTree(self._base))
        self._robot_shapes = [
            h
            for h in self._robot_tree
            if self._sim.getObjectType(h) == self._sim.sceneobject_shape
            and self._sim.getObjectInt32Param(h, self._sim.shapeintparam_respondable) != 0
        ]

        # Ukur dimensi roda & jarak antar-roda langsung dari scene
        self._geometry = self._measure_geometry_from_scene()
        self._sonar_mounts = self._measure_sonars_from_scene()

    def _shape_bbox_size(self, handle: int) -> np.ndarray:
        mn = np.array(
            [
                self._sim.getObjectFloatParam(handle, self._sim.objfloatparam_objbbox_min_x),
                self._sim.getObjectFloatParam(handle, self._sim.objfloatparam_objbbox_min_y),
                self._sim.getObjectFloatParam(handle, self._sim.objfloatparam_objbbox_min_z),
            ],
            dtype=float,
        )
        mx = np.array(
            [
                self._sim.getObjectFloatParam(handle, self._sim.objfloatparam_objbbox_max_x),
                self._sim.getObjectFloatParam(handle, self._sim.objfloatparam_objbbox_max_y),
                self._sim.getObjectFloatParam(handle, self._sim.objfloatparam_objbbox_max_z),
            ],
            dtype=float,
        )
        return mx - mn

    def _measure_geometry_from_scene(self) -> Dict[str, float]:
        lw_sz = self._shape_bbox_size(self._left_wheel)
        rw_sz = self._shape_bbox_size(self._right_wheel)
        r_left = float(np.max(lw_sz)) / 2.0
        r_right = float(np.max(rw_sz)) / 2.0
        wheel_radius = 0.5 * (r_left + r_right)

        p_left = np.array(self._sim.getObjectPosition(self._left_motor, self._base), dtype=float)
        p_right = np.array(self._sim.getObjectPosition(self._right_motor, self._base), dtype=float)
        wheelbase = float(np.linalg.norm(p_left[:2] - p_right[:2]))

        base_sz = self._shape_bbox_size(self._base)
        robot_radius = 0.5 * float(math.hypot(base_sz[0], base_sz[1]))

        return {
            "wheel_radius_m": wheel_radius,
            "wheel_radius_left_m": r_left,
            "wheel_radius_right_m": r_right,
            "wheelbase_m": wheelbase,
            "chassis_length_m": float(base_sz[0]),
            "chassis_width_m": float(base_sz[1]),
            "robot_bounding_radius_m": robot_radius,
        }

    def _measure_sonars_from_scene(self) -> List[SonarMount]:
        mounts: List[SonarMount] = []
        for idx, sh in enumerate(self._sonars):
            pos_b = self._sim.getObjectPosition(sh, self._base)
            mat_b = self._sim.getObjectMatrix(sh, self._base)
            # Sumbu +Z sensor di frame robot adalah kolom ke-3 matriks rotasi: (mat_b[2], mat_b[6])
            ang = math.atan2(float(mat_b[6]), float(mat_b[2]))
            max_rng = self._sim.getFloatProperty(sh, "volume.range", {"noError": True})
            if max_rng is None:
                # Fallback jika properti volume.range tidak tersedia langsung
                max_rng = 1.0
            mounts.append(
                SonarMount(
                    index=idx,
                    x_m=float(pos_b[0]),
                    y_m=float(pos_b[1]),
                    z_m=float(pos_b[2]),
                    angle_rad=ang,
                    max_range_m=float(max_rng),
                )
            )
        return mounts

    # ------------------------------------------------------------------
    # Kontrol simulasi
    # ------------------------------------------------------------------
    def start_simulation(self, wait_s: float = 0.2) -> None:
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

    def set_display_enabled(self, enabled: bool) -> None:
        self._sim.setBoolParam(self._sim.boolparam_display_enabled, bool(enabled))

    # ------------------------------------------------------------------
    # Pembacaan parameter dari scene
    # ------------------------------------------------------------------
    def get_geometry(self) -> Dict[str, float]:
        return dict(self._geometry)

    def get_sonar_mounts(self) -> List[SonarMount]:
        return list(self._sonar_mounts)

    def get_object_xy(self, path: str) -> np.ndarray:
        h = self._sim.getObject(path)
        p = self._sim.getObjectPosition(h, -1)
        return np.array([float(p[0]), float(p[1])], dtype=float)

    def set_object_xy(self, path: str, x: float, y: float) -> None:
        """Geser objek sementara saat simulasi (tanpa mengubah file scene)."""
        h = self._sim.getObject(path)
        for ch in self._sim.getObjectsInTree(h):
            if self._sim.getObjectType(ch) == self._sim.sceneobject_shape:
                self._sim.resetDynamicObject(ch)
        p = self._sim.getObjectPosition(h, -1)
        self._sim.setObjectPosition(h, -1, [float(x), float(y), float(p[2])])

    def spawn_temp_wall(
        self, name: str, x: float, y: float, sx: float, sy: float, sz: float = 0.40
    ) -> str:
        """Buat dinding rintangan sementara saat simulasi (terhapus saat stop)."""
        w = self._sim.createPrimitiveShape(self._sim.primitiveshape_cuboid, [sx, sy, sz], 0)
        self._sim.setObjectAlias(w, name)
        self._sim.setObjectPosition(w, -1, [float(x), float(y), float(sz) / 2.0])
        self._sim.setObjectInt32Param(w, self._sim.shapeintparam_static, 1)
        self._sim.setObjectInt32Param(w, self._sim.shapeintparam_respondable, 1)
        self._sim.setObjectSpecialProperty(w, self._sim.objectspecialproperty_detectable_all)
        self._sim.setShapeColor(w, None, self._sim.colorcomponent_ambient_diffuse, [0.85, 0.45, 0.25])
        return f"/{name}"

    # ------------------------------------------------------------------
    # Pose, roda, sonar, dan tabrakan
    # ------------------------------------------------------------------
    def get_pose(self) -> Tuple[float, float, float]:
        """Baca pose (x, y, theta_rad) Pioneer P3DX di frame dunia."""
        p = self._sim.getObjectPosition(self._base, -1)
        m = self._sim.getObjectMatrix(self._base, -1)
        # Sumbu +X robot di dunia = kolom ke-1 matriks rotasi: (m[0], m[4])
        theta = math.atan2(float(m[4]), float(m[0]))
        return float(p[0]), float(p[1]), theta

    def set_pose(self, x: float, y: float, theta_rad: float) -> None:
        """Atur pose awal Pioneer P3DX dan reset dinamika internalnya."""
        for h in self._robot_tree:
            if self._sim.getObjectType(h) == self._sim.sceneobject_shape:
                self._sim.resetDynamicObject(h)
        p = self._sim.getObjectPosition(self._base, -1)
        self._sim.setObjectPosition(self._base, -1, [float(x), float(y), float(p[2])])
        self._sim.setObjectOrientation(self._base, -1, [0.0, 0.0, float(theta_rad)])

    def set_wheel_velocities(self, omega_left_rad_s: float, omega_right_rad_s: float) -> None:
        """Perintahkan kecepatan sudut roda kiri dan kanan (rad/s)."""
        self._sim.setJointTargetVelocity(self._left_motor, float(omega_left_rad_s))
        self._sim.setJointTargetVelocity(self._right_motor, float(omega_right_rad_s))

    def get_wheel_velocities(self) -> Tuple[float, float]:
        wl = self._sim.getJointVelocity(self._left_motor)
        wr = self._sim.getJointVelocity(self._right_motor)
        return float(wl), float(wr)

    def read_sonars(self) -> List[Tuple[bool, float]]:
        """Baca seluruh 16 sensor sonar: daftar (terdeteksi, jarak_meter)."""
        readings: List[Tuple[bool, float]] = []
        for idx, sh in enumerate(self._sonars):
            res, dist, *_ = self._sim.readProximitySensor(sh)
            if res > 0:
                readings.append((True, float(dist)))
            else:
                readings.append((False, self._sonar_mounts[idx].max_range_m))
        return readings

    def check_collision(self, obstacle_paths: Sequence[str]) -> Optional[str]:
        """Periksa tabrakan antara badan robot dengan daftar rintangan/dinding."""
        for op in obstacle_paths:
            oh = self._sim.getObject(op)
            obs_shapes = [
                h
                for h in self._sim.getObjectsInTree(oh)
                if self._sim.getObjectType(h) == self._sim.sceneobject_shape
                and self._sim.getObjectInt32Param(h, self._sim.shapeintparam_respondable) != 0
            ]
            for rs in self._robot_shapes:
                for os_h in obs_shapes:
                    coll, _ = self._sim.checkCollision(rs, os_h)
                    if coll > 0:
                        return op
        return None
