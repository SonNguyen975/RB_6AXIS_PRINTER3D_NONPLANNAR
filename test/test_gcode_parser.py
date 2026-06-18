"""Tests cho GcodeParser."""
import pytest
import sys
sys.path.insert(0, '../src/postprocessor')

from gcode_parser import GcodeParser, GcodeCommand


class TestParseLine:
    """Test hàm _parse_line."""

    def setup_method(self):
        self.parser = GcodeParser()

    def test_parse_g1_full(self):
        """G1 đầy đủ tham số."""
        cmd = self.parser._parse_line("G1 X10.5 Y20.3 Z0.2 E1.5 F3000", 1)
        assert cmd is not None
        assert cmd.type == 'G1'
        assert cmd.X == pytest.approx(10.5)
        assert cmd.Y == pytest.approx(20.3)
        assert cmd.Z == pytest.approx(0.2)
        assert cmd.E == pytest.approx(1.5)
        assert cmd.F == pytest.approx(3000)

    def test_parse_g0_travel(self):
        """G0 không có E."""
        cmd = self.parser._parse_line("G0 X5.0 Y10.0", 2)
        assert cmd.type == 'G0'
        assert cmd.E is None

    def test_parse_m104(self):
        """Lệnh nhiệt độ."""
        cmd = self.parser._parse_line("M104 S200", 3)
        assert cmd.type == 'M104'
        assert cmd.S == pytest.approx(200)

    def test_empty_line(self):
        """Dòng rỗng → trả về None."""
        cmd = self.parser._parse_line("", 4)
        assert cmd is None

    def test_comment_only(self):
        """Chỉ có comment → trả về None."""
        cmd = self.parser._parse_line("; just a comment", 5)
        assert cmd is None

    def test_comment_preserved(self):
        """Comment được giữ lại."""
        cmd = self.parser._parse_line("G1 X1.0 ; move to start", 6)
        assert "move to start" in cmd.comment

    def test_negative_values(self):
        """Tham số âm."""
        cmd = self.parser._parse_line("G1 X-5.0 E-0.5", 7)
        assert cmd.X == pytest.approx(-5.0)
        assert cmd.E == pytest.approx(-0.5)


class TestIsMove:
    """Test is_print_move và is_travel_move."""

    def test_print_move(self):
        cmd = GcodeCommand(type='G1', X=1.0, Y=2.0, Z=0.2, E=1.5)
        assert cmd.is_print_move() is True
        assert cmd.is_travel_move() is False

    def test_travel_g0(self):
        cmd = GcodeCommand(type='G0', X=1.0, Y=2.0)
        assert cmd.is_travel_move() is True
        assert cmd.is_print_move() is False

    def test_travel_g1_no_e(self):
        cmd = GcodeCommand(type='G1', X=1.0, Y=2.0)
        assert cmd.is_travel_move() is True


class TestLayerGrouping:
    """Test get_layers."""

    def test_layer_grouping(self, tmp_path):
        gcode = """; START
G28
;LAYER:0
G1 X1 Y1 Z0.2 E1.0 F3000
;LAYER:1
G1 X2 Y2 Z0.4 E2.0 F3000
"""
        f = tmp_path / "test.gcode"
        f.write_text(gcode)
        parser = GcodeParser()
        commands = parser.parse_file(str(f))
        layers = parser.get_layers(commands)
        assert 0 in layers
        assert 1 in layers
