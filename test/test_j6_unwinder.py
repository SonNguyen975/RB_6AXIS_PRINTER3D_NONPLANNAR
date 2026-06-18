"""Tests cho J6Unwinder."""
import pytest
import sys
sys.path.insert(0, '../src/postprocessor')

from j6_unwinder import J6Unwinder, Waypoint


def make_wp(rz: float, is_print: bool = True) -> Waypoint:
    """Helper tạo waypoint đơn giản."""
    return Waypoint(x=0, y=0, z=5, rx=0, ry=0, rz=rz,
                    e=10.0, f=3000, is_print=is_print)


class TestAngleDiff:

    def setup_method(self):
        self.uw = J6Unwinder(threshold=270.0)

    def test_small_positive(self):
        assert self.uw._angle_diff(20, 10) == pytest.approx(10.0)

    def test_small_negative(self):
        assert self.uw._angle_diff(10, 20) == pytest.approx(-10.0)

    def test_wrap_around(self):
        """170° → -170° = delta -20° (không phải -340°)"""
        assert self.uw._angle_diff(-170, 170) == pytest.approx(-20.0, abs=1e-3)

    def test_wrap_around_pos(self):
        """-170° → 170° = delta +20°"""
        assert self.uw._angle_diff(170, -170) == pytest.approx(20.0, abs=1e-3)


class TestUnwindTrigger:

    def test_no_unwind_below_threshold(self):
        """Xoay 260° → không trigger unwind."""
        uw = J6Unwinder(threshold=270.0)
        waypoints = [make_wp(rz=i * 26.0) for i in range(10)]  # 0°, 26°, ..., 234°
        result = uw.process(waypoints)
        assert len(uw.unwind_events) == 0

    def test_unwind_triggered(self):
        """Xoay liên tục > 270° → phải trigger unwind."""
        uw = J6Unwinder(threshold=270.0)
        # Xoay 30° mỗi bước × 10 bước = 300° → phải unwind
        waypoints = [make_wp(rz=i * 30.0) for i in range(11)]
        result = uw.process(waypoints)
        assert len(uw.unwind_events) >= 1

    def test_unwind_resets_accumulator(self):
        """Sau khi unwind, tích lũy phải reset về gần 0."""
        uw = J6Unwinder(threshold=270.0)
        waypoints = [make_wp(rz=i * 30.0) for i in range(20)]
        uw.process(waypoints)
        # Không nên có nhiều hơn 2 unwind events cho 600° tổng
        assert len(uw.unwind_events) <= 2
