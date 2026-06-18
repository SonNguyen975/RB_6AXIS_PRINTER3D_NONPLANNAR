

import numpy as np
import logging
from typing import List
from dataclasses import dataclass, field

logger = logging.getLogger(__name__)


@dataclass
class UnwindEvent:
    """Thông tin một sự kiện unwind."""
    waypoint_index: int
    cumulative_angle: float
    x: float
    y: float
    z: float


@dataclass
class Waypoint:
    """Một điểm trong toolpath với đầy đủ thông tin."""
    x: float
    y: float
    z: float
    rx: float
    ry: float
    rz: float
    e: float        
    f: float       
    is_print: bool  
    comment: str = ""


class J6Unwinder:
  
    def __init__(self,
                 threshold: float = 270.0,
                 safe_lift_height: float = 10.0,
                 retract_distance: float = 1.0):
        self.threshold = threshold
        self.safe_lift_height = safe_lift_height
        self.retract_distance = retract_distance
        self.cumulative_rz = 0.0
        self.prev_rz = 0.0
        self.unwind_events: List[UnwindEvent] = []

    def reset(self) -> None:
        self.cumulative_rz = 0.0
        self.prev_rz = 0.0
        self.unwind_events = []

    # ------------------------------------------------------------------ #
    #  THUẬT TOÁN: Shortest Angular Distance (tránh wrap-around)          #
    # ------------------------------------------------------------------ #
    def _angle_diff(self, angle_new: float, angle_prev: float) -> float:
       
        diff = angle_new - angle_prev
        # Normalize về [-180, 180] với công thức giữ nguyên CHIỀU xoay:
        # - Nếu diff > 180:  J6 xoay theo chiều +, nhưng đường ngắn hơn là 360-diff (vẫn +)
        # - Nếu diff < -180: J6 xoay theo chiều -, đường ngắn hơn là -(360+diff) (vẫn -)
        # Ví dụ: prev=170, new=-170 → diff=-340 < -180 → -(360-340)=-20 ✓
        #        prev=-170, new=170  → diff=340 > 180  → 360-340=20 ✓
        if diff > 180.0:
            diff = 360.0 - diff    # rút ngắn, giữ dấu dương
        elif diff < -180.0:
            diff = -(360.0 + diff) # rút ngắn, giữ dấu âm
        return diff

    def _should_unwind(self) -> bool:
        """True nếu |cumulative_rz| > threshold."""
        return abs(self.cumulative_rz) > self.threshold

    # ------------------------------------------------------------------ #
    #  Tạo chuỗi 4 bước unwind                                            #
    # ------------------------------------------------------------------ #
    def _create_unwind_sequence(self, current_waypoint: Waypoint) -> List[Waypoint]:
        """
        Tạo 4 waypoints để thực hiện unwind an toàn.

        Bước 1 — RETRACT: rút filament, đứng tại chỗ
        Bước 2 — LIFT:    nâng Z lên safe_lift_height
        Bước 3 — UNWIND:  xoay Rz về 0° (giữ XYZ)
        Bước 4 — LOWER:   hạ Z về vị trí cũ
        """
        wp = current_waypoint

        # Bước 1: RETRACT — rút filament vào
        retract = Waypoint(
            x=wp.x, y=wp.y, z=wp.z,
            rx=wp.rx, ry=wp.ry, rz=wp.rz,
            e=wp.e - self.retract_distance,
            f=1500.0,
            is_print=False,
            comment="J6_UNWIND:retract"
        )

        # Bước 2: LIFT — nâng Z lên để an toàn
        lift = Waypoint(
            x=wp.x, y=wp.y,
            z=wp.z + self.safe_lift_height,
            rx=wp.rx, ry=wp.ry, rz=wp.rz,
            e=retract.e,
            f=3000.0,
            is_print=False,
            comment="J6_UNWIND:lift"
        )

        # Bước 3: UNWIND — xoay Rz về 0°, giữ XYZ
        # Tốc độ chậm để an toàn
        unwind = Waypoint(
            x=wp.x, y=wp.y,
            z=wp.z + self.safe_lift_height,
            rx=wp.rx, ry=wp.ry, rz=0.0,   # ← reset Rz về 0
            e=retract.e,
            f=1000.0,
            is_print=False,
            comment="J6_UNWIND:rotate_j6_to_zero"
        )

        # Bước 4: LOWER — hạ Z về vị trí cũ
        lower = Waypoint(
            x=wp.x, y=wp.y, z=wp.z,
            rx=wp.rx, ry=wp.ry, rz=0.0,
            e=retract.e,
            f=3000.0,
            is_print=False,
            comment="J6_UNWIND:lower"
        )

        logger.info(
            f"Unwind sequence tại X={wp.x:.1f} Y={wp.y:.1f} Z={wp.z:.1f} "
            f"cumulative_rz={self.cumulative_rz:.1f}°"
        )

        return [retract, lift, unwind, lower]

    # ------------------------------------------------------------------ #
    #  Update state với waypoint mới                                       #
    # ------------------------------------------------------------------ #
    def update(self, waypoint: Waypoint, waypoint_index: int = 0) -> List[Waypoint]:
        """
        Xử lý 1 waypoint.
        - Cập nhật cumulative_rz
        - Nếu vượt threshold → chèn unwind sequence trước waypoint

        Returns:
            [waypoint]                        nếu không cần unwind
            [retract, lift, unwind, lower, waypoint]  nếu cần unwind
        """
        # Tính delta Rz (góc ngắn nhất)
        delta = self._angle_diff(waypoint.rz, self.prev_rz)
        self.cumulative_rz += delta
        self.prev_rz = waypoint.rz

        if self._should_unwind():
            # Ghi lại sự kiện
            event = UnwindEvent(
                waypoint_index=waypoint_index,
                cumulative_angle=self.cumulative_rz,
                x=waypoint.x, y=waypoint.y, z=waypoint.z
            )
            self.unwind_events.append(event)

            # Tạo unwind sequence
            unwind_seq = self._create_unwind_sequence(waypoint)

            # Reset tích lũy về 0:
            # - J6 đã được xoay về 0° trong bước UNWIND
            # - waypoint tiếp theo bắt đầu từ rz=0 → cumulative bắt đầu lại
            self.cumulative_rz = 0.0
            self.prev_rz = 0.0

            return unwind_seq + [waypoint]

        return [waypoint]

    # ------------------------------------------------------------------ #
    #  Xử lý toàn bộ danh sách waypoints                                  #
    # ------------------------------------------------------------------ #
    def process(self, waypoints: List[Waypoint]) -> List[Waypoint]:
        """
        Duyệt qua tất cả waypoints, chèn unwind sequences nếu cần.

        Returns:
            List waypoints mới (có thể dài hơn input)
        """
        self.reset()
        result = []
        for i, wp in enumerate(waypoints):
            result.extend(self.update(wp, waypoint_index=i))

        if self.unwind_events:
            logger.info(f"Tổng unwind events: {len(self.unwind_events)}")
        else:
            logger.info("Không cần unwind — J6 an toàn.")

        return result

    # ------------------------------------------------------------------ #
    #  Thống kê                                                            #
    # ------------------------------------------------------------------ #
    def get_stats(self) -> dict:
        """Trả về thống kê sau khi process()."""
        return {
            'unwind_count': len(self.unwind_events),
            'final_cumulative_rz': self.cumulative_rz,
            'unwind_positions': [(e.x, e.y, e.z) for e in self.unwind_events],
        }
