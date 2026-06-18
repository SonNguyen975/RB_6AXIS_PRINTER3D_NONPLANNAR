"""
orientation_mapper.py
=================================================
Bản viết lại cho Doosan A0509.

Mục tiêu:
- RX và RY cùng tạo độ nghiêng theo surface normal
- RZ được giữ ổn định để giảm xoắn cáp
- Có tilt clamp theo Z để tránh va chạm phôi
- Có unwrap / giới hạn bước yaw nếu bạn muốn cho RZ thay đổi rất ít

Quaternion/Euler convention:
- Dùng Euler ZYX theo scipy:
    R = Rz(rz) * Ry(ry) * Rx(rx)
- Khi áp dụng lên trục tool mặc định [0, 0, 1]:
    normal = R.apply([0, 0, 1])
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Optional, List, Tuple

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

logger = logging.getLogger(__name__)


@dataclass
class ToolOrientation:
    rx: float
    ry: float
    rz: float
    tilt_angle: float
    was_clamped: bool


class OrientationMapper:
    """
    Map surface normal -> Doosan orientation (Rx, Ry, Rz).

    Ý tưởng của bản này:
    - Không dùng RZ để bám normal nữa
    - RZ chỉ dùng như yaw ổn định
    - RX và RY sẽ tạo ra hướng tool theo normal
    """

    def __init__(
        self,
        max_tilt_angle: float = 45.0,
        min_tilt_limit: float = 20.0,
        z_max_height: float = 50.0,
        yaw_mode: str = "fixed",   # "fixed" | "path" | "normal_azimuth"
        max_yaw_step_deg: float = 0.0,
        max_rx_ry_angle: float = 45.0,  # MAX rotation per axis
        max_angle_jump: float = 15.0,   # MAX change between consecutive points
    ):
        self.max_tilt_angle = max_tilt_angle
        self.min_tilt_limit = min_tilt_limit
        self.z_max_height = z_max_height
        self.yaw_mode = yaw_mode
        self.max_yaw_step_deg = max_yaw_step_deg
        self.max_rx_ry_angle = max_rx_ry_angle  # FIX: Clamp RX, RY to prevent wild swings
        self.max_angle_jump = max_angle_jump    # FIX: Smooth large jumps

        # trục tool mặc định
        self.tool_default = np.array([0.0, 0.0, 1.0], dtype=float)
        
        # Track previous orientation để smooth
        self.prev_ori: Optional[ToolOrientation] = None

    # ------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------
    @staticmethod
    def _wrap_deg(angle: float) -> float:
        return (angle + 180.0) % 360.0 - 180.0

    @classmethod
    def _shortest_angle_diff(cls, new: float, prev: float) -> float:
        return cls._wrap_deg(new - prev)

    @staticmethod
    def _normalize_vec(v: np.ndarray) -> np.ndarray:
        n = np.linalg.norm(v)
        if n < 1e-12:
            return np.array([0.0, 0.0, 1.0], dtype=float)
        return v / n

    def _get_tilt_limit(self, current_z: float) -> float:
        """
        Z thấp -> tilt limit nhỏ hơn.  FIX: Tránh clamp quá nhỏ
        """
        z_clamped = np.clip(current_z, 0.0, self.z_max_height)
        t = z_clamped / self.z_max_height if self.z_max_height > 1e-12 else 1.0
        limit = float(self.min_tilt_limit + t * (self.max_tilt_angle - self.min_tilt_limit))
        # FIX: Không return limit < 10° để tránh eliminate non-planar
        return float(max(limit, 10.0))

    def _clamp_normal_tilt(
        self,
        normal: np.ndarray,
        tilt_limit_deg: float
    ) -> Tuple[np.ndarray, float, bool]:
        """
        Giữ azimuth, giảm tilt nếu vượt quá ngưỡng.
        """
        normal = self._normalize_vec(normal)
        nz = float(np.clip(normal[2], -1.0, 1.0))
        tilt = float(np.degrees(np.arccos(nz)))

        if tilt <= tilt_limit_deg:
            return normal, tilt, False

        r_xy = float(np.hypot(normal[0], normal[1]))
        if r_xy < 1e-12:
            return np.array([0.0, 0.0, 1.0], dtype=float), 0.0, True

        tilt_rad = np.radians(tilt_limit_deg)
        scale = np.sin(tilt_rad) / r_xy

        normal_new = np.array(
            [
                normal[0] * scale,
                normal[1] * scale,
                np.cos(tilt_rad),
            ],
            dtype=float,
        )
        return self._normalize_vec(normal_new), tilt_limit_deg, True

    def _desired_yaw(
        self,
        normal: np.ndarray,
        prev_rz: Optional[float] = None,
        path_heading: Optional[float] = None,
    ) -> float:
        """
        Chọn yaw mong muốn.
        Mặc định nên dùng fixed để giảm xoắn dây.
        """
        if self.yaw_mode == "fixed":
            return 0.0 if prev_rz is None else float(prev_rz)

        if self.yaw_mode == "path":
            if path_heading is not None:
                return float(path_heading)
            return 0.0 if prev_rz is None else float(prev_rz)

        # normal_azimuth
        nx, ny = float(normal[0]), float(normal[1])
        if abs(nx) < 1e-12 and abs(ny) < 1e-12:
            return 0.0 if prev_rz is None else float(prev_rz)
        return float(np.degrees(np.arctan2(ny, nx)))

    def _validate_and_smooth_orientation(
        self,
        rx_raw: float,
        ry_raw: float,
        rz_raw: float,
    ) -> Tuple[float, float, float]:
        """
        FIX: Validate + smooth orientation để tránh wild swings.
        
        1. Clamp RX, RY tối đa (e.g., ±45°)
        2. Nếu jump từ previous > threshold → smooth linear interpolation
        3. Update prev_ori cho lần tiếp theo
        """
        # Bước 1: Clamp RX, RY
        rx = float(np.clip(rx_raw, -self.max_rx_ry_angle, self.max_rx_ry_angle))
        ry = float(np.clip(ry_raw, -self.max_rx_ry_angle, self.max_rx_ry_angle))
        rz = float(rz_raw)
        
        # Bước 2: So sánh với previous, nếu jump lớn → smooth
        if self.prev_ori is not None:
            dx_rx = abs(rx - self.prev_ori.rx)
            dx_ry = abs(ry - self.prev_ori.ry)
            
            if dx_rx > self.max_angle_jump or dx_ry > self.max_angle_jump:
                # Smooth: blend giữa previous và current
                alpha = 0.5  # Conservative blend
                rx = self.prev_ori.rx + alpha * (rx - self.prev_ori.rx)
                ry = self.prev_ori.ry + alpha * (ry - self.prev_ori.ry)
                logger.warning(
                    f"Large angle jump detected: dRX={dx_rx:.1f}° dRY={dx_ry:.1f}° "
                    f"→ smoothed to RX={rx:.2f}° RY={ry:.2f}°"
                )
        
        return rx, ry, rz

    def _stabilize_yaw(self, desired_rz: float, prev_rz: Optional[float]) -> float:
        """
        Unwrap + giới hạn bước quay yaw.
        """
        if prev_rz is None:
            return float(self._wrap_deg(desired_rz))

        delta = self._shortest_angle_diff(desired_rz, prev_rz)

        if self.max_yaw_step_deg and self.max_yaw_step_deg > 0:
            delta = float(np.clip(delta, -self.max_yaw_step_deg, self.max_yaw_step_deg))

        return float(self._wrap_deg(prev_rz + delta))

    # ------------------------------------------------------------
    # Main mapping
    # ------------------------------------------------------------
    def normal_to_orientation(
        self,
        nx: float,
        ny: float,
        nz: float,
        current_z: Optional[float] = None,
        prev_rz: Optional[float] = None,
        path_heading: Optional[float] = None,
    ) -> ToolOrientation:
        """
        Surface normal -> orientation.

        Điểm khác bản cũ:
        - RX và RY cùng tham gia tạo độ nghiêng
        - RZ không còn bám normal trực tiếp
        """
        normal = np.array([nx, ny, nz], dtype=float)
        normal = self._normalize_vec(normal)

        # tilt ban đầu
        tilt = float(np.degrees(np.arccos(np.clip(normal[2], -1.0, 1.0))))

        # clamp tilt theo Z
        tilt_limit = self.max_tilt_angle if current_z is None else self._get_tilt_limit(current_z)
        normal, tilt, was_clamped = self._clamp_normal_tilt(normal, tilt_limit)

        # gần như thẳng đứng -> chỉ fix RZ, nhưng vẫn tính RX/RY
        # (không early return để non-planar hoạt động!)

        # yaw ổn định
        desired_rz = self._desired_yaw(normal, prev_rz=prev_rz, path_heading=path_heading)
        rz = self._stabilize_yaw(desired_rz, prev_rz)

        # --------------------------------------------------------
        # Tính RX, RY sao cho:
        #   normal = Rz(rz) * Ry(ry) * Rx(rx) * [0,0,1]
        #
        # Đưa normal về frame sau khi bỏ yaw:
        #   n_local = Rz(-rz) * normal
        #
        # Với n_local = [x, y, z]:
        #   rx = -asin(y)
        #   ry = atan2(x, z)
        # --------------------------------------------------------
        Rz_inv = Rotation.from_euler("Z", -rz, degrees=True)
        n_local = Rz_inv.apply(normal)

        y_local = float(np.clip(n_local[1], -1.0, 1.0))
        rx = float(-np.degrees(np.arcsin(y_local)))

        # sau khi lấy rx, dùng atan2 để có ry ổn định
        ry = float(np.degrees(np.arctan2(n_local[0], n_local[2])))

        # làm sạch số rất nhỏ
        if abs(rx) < 1e-6:
            rx = 0.0
        if abs(ry) < 1e-6:
            ry = 0.0

        # FIX: Validate & smooth để tránh wild swings
        rx, ry, rz = self._validate_and_smooth_orientation(rx, ry, rz)

        logger.debug(
            "normal=(%.3f, %.3f, %.3f) -> local=(%.3f, %.3f, %.3f) -> Rx=%.2f Ry=%.2f Rz=%.2f",
            normal[0], normal[1], normal[2],
            n_local[0], n_local[1], n_local[2],
            rx, ry, rz
        )

        # Update tracking untuk smooth berikutnya
        ori = ToolOrientation(
            rx=rx,
            ry=ry,
            rz=rz,
            tilt_angle=tilt,
            was_clamped=was_clamped,
        )
        self.prev_ori = ori
        
        return ori

    # ------------------------------------------------------------
    # Verify helpers
    # ------------------------------------------------------------
    def euler_to_normal(self, rx: float, ry: float, rz: float) -> np.ndarray:
        """
        Euler ZYX -> normal vector.
        """
        R = Rotation.from_euler("ZYX", [rz, ry, rx], degrees=True)
        return R.apply(self.tool_default)

    def interpolate_orientations(
        self,
        ori_start: ToolOrientation,
        ori_end: ToolOrientation,
        t: float
    ) -> ToolOrientation:
        """
        SLERP giữa 2 orientation.
        """
        t = float(np.clip(t, 0.0, 1.0))

        rots = Rotation.from_euler(
            "ZYX",
            [
                [ori_start.rz, ori_start.ry, ori_start.rx],
                [ori_end.rz, ori_end.ry, ori_end.rx],
            ],
            degrees=True,
        )
        slerp = Slerp([0.0, 1.0], rots)
        R_interp = slerp([t])[0]

        rz, ry, rx = R_interp.as_euler("ZYX", degrees=True)
        normal = R_interp.apply(self.tool_default)
        tilt = float(np.degrees(np.arccos(np.clip(normal[2], -1.0, 1.0))))

        return ToolOrientation(
            rx=float(rx),
            ry=float(ry),
            rz=float(rz),
            tilt_angle=tilt,
            was_clamped=False,
        )

    def is_reachable(self, rx: float, ry: float, rz: float) -> bool:
        """
        Kiểm tra an toàn cơ bản.
        """
        if not np.isfinite(rx) or not np.isfinite(ry) or not np.isfinite(rz):
            return False

        normal = self.euler_to_normal(rx, ry, rz)
        tilt = float(np.degrees(np.arccos(np.clip(normal[2], -1.0, 1.0))))

        if tilt > self.max_tilt_angle:
            return False

        if abs(rx) > 180.0 or abs(ry) > 180.0 or abs(rz) > 3600.0:
            return False

        return True

    def compute_orientations(
        self,
        normals: List[Tuple[float, float, float]],
        z_heights: Optional[List[float]] = None,
        path_headings: Optional[List[float]] = None,
    ) -> List[ToolOrientation]:
        """
        Tính orientation cho cả danh sách normals.
        """
        results: List[ToolOrientation] = []
        prev_rz: Optional[float] = None

        for i, (nx, ny, nz) in enumerate(normals):
            z = z_heights[i] if z_heights is not None else None
            heading = path_headings[i] if path_headings is not None else None

            ori = self.normal_to_orientation(
                nx, ny, nz,
                current_z=z,
                prev_rz=prev_rz,
                path_heading=heading,
            )
            results.append(ori)
            prev_rz = ori.rz

        clamped_count = sum(1 for o in results if o.was_clamped)
        if clamped_count > 0:
            logger.info("Đã clamp %d/%d orientations", clamped_count, len(results))

        return results