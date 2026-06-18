"""Tests cho OrientationMapper."""
import pytest
import numpy as np
import sys
sys.path.insert(0, '../src/postprocessor')

from orientation_mapper import OrientationMapper


class TestNormalToOrientation:

    def setup_method(self):
        self.mapper = OrientationMapper(max_tilt_angle=45.0)

    def test_vertical_normal(self):
        """Normal thẳng đứng [0,0,1] → orientation = 0,0,0."""
        ori = self.mapper.normal_to_orientation(0.0, 0.0, 1.0)
        assert ori.rx == pytest.approx(0.0, abs=1e-3)
        assert ori.ry == pytest.approx(0.0, abs=1e-3)
        assert ori.tilt_angle == pytest.approx(0.0, abs=1e-3)
        assert ori.was_clamped is False

    def test_tilted_x(self):
        """Normal nghiêng 30° về phía X."""
        import math
        nx = math.sin(math.radians(30))
        nz = math.cos(math.radians(30))
        ori = self.mapper.normal_to_orientation(nx, 0.0, nz)
        assert ori.tilt_angle == pytest.approx(30.0, abs=1.0)
        assert ori.was_clamped is False

    def test_clamp_over_max(self):
        """Normal nghiêng 60° > max_tilt(45°) → phải bị clamp."""
        import math
        nx = math.sin(math.radians(60))
        nz = math.cos(math.radians(60))
        ori = self.mapper.normal_to_orientation(nx, 0.0, nz)
        assert ori.was_clamped is True
        assert ori.tilt_angle <= 45.0 + 1e-3

    def test_roundtrip(self):
        """normal → euler → normal phải trả về xấp xỉ giá trị ban đầu."""
        nx, ny, nz = 0.3, 0.2, 0.93  # gần thẳng đứng
        norm = np.sqrt(nx**2 + ny**2 + nz**2)
        nx, ny, nz = nx/norm, ny/norm, nz/norm

        ori = self.mapper.normal_to_orientation(nx, ny, nz)
        normal_back = self.mapper.euler_to_normal(ori.rx, ori.ry, ori.rz)

        assert np.allclose([nx, ny, nz], normal_back, atol=1e-3)

    def test_j6_angle_tracking(self):
        """Rz (J6) thay đổi đúng khi normal xoay quanh Z."""
        import math
        # Normal hướng ra +X (Rz = 0)
        ori1 = self.mapper.normal_to_orientation(0.5, 0.0, 0.866)
        # Normal hướng ra +Y (Rz = 90°)
        ori2 = self.mapper.normal_to_orientation(0.0, 0.5, 0.866)
        assert abs(ori2.rz - ori1.rz) == pytest.approx(90.0, abs=5.0)
