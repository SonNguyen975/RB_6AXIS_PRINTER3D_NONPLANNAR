"""
gcode_parser.py
===============
MODULE 1: Parse G-code Cura thành danh sách lệnh có cấu trúc.

Đã kiểm tra với file thực tế: CFFFP_Tru.gcode (Cura 5.12.0, Marlin flavor)

NHỮNG ĐẶC ĐIỂM CỦA FILE CURA THỰC TẾ:
  1. Line endings là \\r\\n (Windows) → phải strip() để loại bỏ
  2. Feedrate trên cùng dòng với tọa độ: "G1 F1800 X10 Y20 E1.5"
  3. Retract move: "G1 F1500 E-6.5" — chỉ có E, không có XYZ
  4. Reset extrusion: "G92 E0" — reset về 0
  5. Layer marker:      ";LAYER:0"       (bắt đầu từ 0)
  6. Layer count info:  ";LAYER_COUNT:498" (KHÔNG phải layer marker, bỏ qua)
  7. Mesh marker:       ";MESH:Tru.stl"
  8. Type marker:       ";TYPE:WALL-INNER", ";TYPE:WALL-OUTER", ";TYPE:SKIN", ";TYPE:SKIRT"
  9. Time elapsed:      ";TIME_ELAPSED:15473.477386"
  10. End marker:       ";End of Gcode"
  11. Lệnh không tham số: M107 (fan off), M82 (absolute extrusion)

VÍ DỤ DÒNG TRONG FILE THỰC TẾ:
  ;FLAVOR:Marlin
  M104 S200
  G92 E0
  G1 F1500 E-6.5        ← retract (không có XYZ)
  ;LAYER_COUNT:498       ← KHÔNG phải layer marker
  ;LAYER:0               ← Đây mới là layer marker
  G0 F3600 X226.799 Y226.83 Z0.3
  ;TYPE:SKIRT
  G1 F1500 E0            ← prime/recover
  G1 F1800 X230.346 Y223.763 E0.0882    ← print move
  G1 X235.666 Y220.51 E0.2055           ← print move (feedrate giữ nguyên)
  G1 X231.302 Y264.677                  ← travel (không có E)
  G1 F1500 E61.95761     ← retract
  ;MESH:Tru.stl
  ;TIME_ELAPSED:15473.477386
  M104 S0
  ;End of Gcode
"""

import re
import logging
from typing import List, Dict, Optional
from dataclasses import dataclass, field
from pathlib import Path

logger = logging.getLogger(__name__)


@dataclass
class GcodeCommand:
    """Đại diện cho một lệnh G-code đã parse."""
    type: str              # Loại lệnh: 'G0', 'G1', 'G92', 'M104', ...
    X: Optional[float] = None
    Y: Optional[float] = None
    Z: Optional[float] = None
    E: Optional[float] = None
    F: Optional[float] = None
    S: Optional[float] = None    # Dùng cho M104, M109, M140 (nhiệt độ)
    comment: str = ""
    layer: int = -1              # -1 = setup trước khi in (home, preheat...)
    segment_type: str = ""       # 'WALL-OUTER', 'WALL-INNER', 'SKIN', 'SKIRT', ...
    line_num: int = 0
    raw: str = ""

    def is_print_move(self) -> bool:
        """
        Trả về True nếu đây là lệnh IN (G1 có E > 0).

        Ví dụ từ file thực:
          G1 F1800 X230.346 Y223.763 E0.0882  → True
          G1 X235.666 Y220.51 E0.2055         → True
          G1 F1500 E-6.5                       → False (retract)
          G0 F3600 X226.799 Y226.83 Z0.3      → False (G0)
        """
        return (
            self.type == 'G1'
            and self.E is not None
            and self.E > 0
        )

    def is_travel_move(self) -> bool:
        """
        Trả về True nếu là travel (di chuyển không in).

        Ví dụ từ file thực:
          G0 F3600 X226.799 Y226.83 Z0.3   → True (G0 luôn là travel)
          G1 X231.302 Y264.677              → True (G1 không có E)
        """
        if self.type == 'G0':
            return True
        if self.type == 'G1':
            # Không có E hoặc E <= 0 (retract không phải travel)
            return self.E is None
        return False

    def is_retract(self) -> bool:
        """
        Trả về True nếu đây là lệnh rút filament (E âm).

        Ví dụ:
          G1 F1500 E-6.5   → True
          G1 F1500 E0      → False (prime/recover)
        """
        return (
            self.type == 'G1'
            and self.E is not None
            and self.E < 0
            and self.X is None
            and self.Y is None
        )

    def is_position_reset(self) -> bool:
        """
        G92 E0 — reset extrusion position về 0.
        Cura dùng cái này ở đầu file và đôi khi sau retract lớn.
        """
        return self.type == 'G92'

    def has_position(self) -> bool:
        """Trả về True nếu command này có ít nhất một tọa độ XYZ."""
        return any(v is not None for v in [self.X, self.Y, self.Z])


class GcodeParser:
    """
    Parser cho Cura G-code (Marlin flavor).
    Đã test với Cura 5.12.0 — CFFFP_Tru.gcode

    Cách dùng:
        parser = GcodeParser()
        commands = parser.parse_file('path/to/file.gcode')
        layers   = parser.get_layers(commands)
        bounds   = parser.get_print_bounds(commands)
    """

    # Regex tìm tham số dạng "X10.5", "E-0.5", "F3600"
    # Ký tự tham số có thể là: X Y Z E F S (và T cho tool, nhưng hiếm gặp)
    PARAM_PATTERN = re.compile(r'([XYZEFSTxyzefs])(-?\d+\.?\d*)')

    # Các lệnh cần track vị trí (để update current_x/y/z/e)
    MOVE_COMMANDS = {'G0', 'G1'}

    def __init__(self):
        # Vị trí hiện tại của tool
        self.current_layer = -1
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.current_e = 0.0
        self.current_f = 0.0      # Feedrate hiện tại (Cura hay bỏ F ở những dòng sau)
        self.current_type = ""    # ;TYPE hiện tại (WALL-OUTER, SKIN, ...)

    # ------------------------------------------------------------------ #
    #  PARSE MỘT DÒNG                                                      #
    # ------------------------------------------------------------------ #
    def _parse_line(self, line: str, line_num: int) -> Optional[GcodeCommand]:
        """
        Parse một dòng G-code thành GcodeCommand.

        Xử lý đúng với file Cura thực tế:
          - Strip \\r\\n (Windows line endings)
          - Không crash khi gặp dòng chỉ có lệnh không có tham số (M107, M82)
          - Handle "G1 F1500 E-6.5" (retract)
          - Handle "G1 X10 Y20" (không có E = travel)

        Returns:
            GcodeCommand hoặc None nếu dòng rỗng / chỉ là comment
        """

        # Bước 1: Strip whitespace VÀ \\r (Windows line endings)
        line = line.strip()

        # Bước 2: Bỏ qua dòng rỗng
        if not line:
            return None

        # Bước 3: Lưu dòng gốc
        raw = line

        # Bước 4: Tách lệnh và comment
        # Ví dụ: "M82 ;absolute extrusion mode" → ["M82 ", "absolute extrusion mode"]
        # Ví dụ: "G1 X10 Y20"                   → ["G1 X10 Y20"]  (không có comment)
        if ';' in line:
            parts = line.split(';', maxsplit=1)
            command_part = parts[0].strip()
            comment_part = parts[1].strip()
        else:
            command_part = line
            comment_part = ""

        # Bước 5: Nếu phần lệnh rỗng → dòng comment thuần túy (xử lý ngoài)
        if not command_part:
            return None

        # Bước 6: Lấy loại lệnh từ token đầu tiên
        # "G1 F1800 X10 Y20" → tokens[0] = "G1"
        # "M107"             → tokens[0] = "M107"
        tokens = command_part.split()
        cmd_type = tokens[0].upper()

        # Bước 7: Extract tất cả tham số bằng regex
        # PARAM_PATTERN.findall("G1 F1800 X10.5 Y20.3 E1.5")
        # → [('F','1800'), ('X','10.5'), ('Y','20.3'), ('E','1.5')]
        params = {}
        for letter, value in self.PARAM_PATTERN.findall(command_part):
            params[letter.upper()] = float(value)

        # Bước 8: Build GcodeCommand
        cmd = GcodeCommand(
            type=cmd_type,
            X=params.get('X'),
            Y=params.get('Y'),
            Z=params.get('Z'),
            E=params.get('E'),
            F=params.get('F'),
            S=params.get('S'),
            comment=comment_part,
            layer=self.current_layer,
            segment_type=self.current_type,
            line_num=line_num,
            raw=raw,
        )

        return cmd

    # ------------------------------------------------------------------ #
    #  KIỂM TRA COMMENT ĐẶC BIỆT CỦA CURA                                 #
    # ------------------------------------------------------------------ #
    def _check_layer_comment(self, comment: str) -> Optional[int]:
        """
        Kiểm tra comment có phải LAYER marker không.

        Phân biệt:
          "LAYER:0"       → layer 0  ✓
          "LAYER:3"       → layer 3  ✓
          "LAYER_COUNT:498" → None  ✗ (đây là tổng số layer, không phải số layer)

        Lưu ý: PHẢI dùng '^LAYER:\\d+$' để tránh match LAYER_COUNT
        """
        comment = comment.strip()
        match = re.match(r'^LAYER:(\d+)$', comment)
        if match:
            return int(match.group(1))
        return None

    def _check_type_comment(self, comment: str) -> Optional[str]:
        """
        Kiểm tra comment có phải TYPE marker không.

        Ví dụ:
          "TYPE:WALL-OUTER" → "WALL-OUTER"
          "TYPE:SKIN"       → "SKIN"
          "TYPE:SKIRT"      → "SKIRT"
          "just a comment"  → None
        """
        comment = comment.strip()
        match = re.match(r'^TYPE:(.+)$', comment)
        if match:
            return match.group(1).strip()
        return None

    def _check_mesh_comment(self, comment: str) -> Optional[str]:
        """
        Trả về tên mesh nếu là ;MESH:... marker.
        Ví dụ: "MESH:Tru.stl" → "Tru.stl"
        """
        match = re.match(r'^MESH:(.+)$', comment.strip())
        if match:
            return match.group(1).strip()
        return None

    # ------------------------------------------------------------------ #
    #  PARSE TOÀN BỘ FILE                                                  #
    # ------------------------------------------------------------------ #
    def parse_file(self, filepath: str) -> List[GcodeCommand]:
        """
        Parse toàn bộ file G-code từ Cura.

        Args:
            filepath: Đường dẫn đến file .gcode

        Returns:
            List[GcodeCommand] — danh sách tất cả lệnh theo thứ tự trong file

        Luồng xử lý:
          1. Mỗi dòng: strip \\r\\n
          2. Nếu dòng bắt đầu bằng ';' → kiểm tra LAYER/TYPE/MESH markers
          3. Nếu không → parse thành GcodeCommand
          4. Update state (current_layer, current_x/y/z/e, current_f)
        """
        filepath = Path(filepath).resolve()  # luôn dùng absolute path
        if not filepath.exists():
            raise FileNotFoundError(f"Không tìm thấy file: {filepath}")

        # Reset state
        self.current_layer = -1
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.current_e = 0.0
        self.current_f = 0.0
        self.current_type = ""

        commands: List[GcodeCommand] = []

        logger.info(f"Bắt đầu parse: {filepath.name}")

        with open(filepath, 'r', encoding='utf-8', errors='replace') as f:
            for line_num, line in enumerate(f, start=1):

                # Strip whitespace + \r\n (Windows)
                stripped = line.strip()

                # --- Xử lý dòng comment ';...' ---
                if stripped.startswith(';'):
                    comment_content = stripped[1:].strip()  # Bỏ ';'

                    # Kiểm tra LAYER marker
                    layer_num = self._check_layer_comment(comment_content)
                    if layer_num is not None:
                        self.current_layer = layer_num
                        logger.debug(f"  → Layer {layer_num} tại dòng {line_num}")
                        continue

                    # Kiểm tra TYPE marker (WALL-OUTER, SKIN, ...)
                    seg_type = self._check_type_comment(comment_content)
                    if seg_type is not None:
                        self.current_type = seg_type
                        logger.debug(f"  → Segment type: {seg_type}")
                        continue

                    # Kiểm tra MESH marker
                    mesh_name = self._check_mesh_comment(comment_content)
                    if mesh_name is not None:
                        logger.debug(f"  → Mesh: {mesh_name}")
                        continue

                    # Comment khác (FLAVOR, TIME, MINX, ...) → bỏ qua
                    continue

                # --- Dòng rỗng → bỏ qua ---
                if not stripped:
                    continue

                # --- Parse dòng lệnh ---
                cmd = self._parse_line(stripped, line_num)
                if cmd is None:
                    continue

                # --- Cập nhật feedrate hiện tại ---
                # Cura hay bỏ F ở các dòng sau, feedrate giữ nguyên
                # Nhưng chúng ta chỉ lưu F khi tường minh trong dòng đó
                # (không cần điền F thiếu vì robot sẽ dùng F trước đó)

                # --- Update vị trí hiện tại (cho G0/G1) ---
                if cmd.type in self.MOVE_COMMANDS:
                    # G-code là "modal": trục nào không ghi = giữ nguyên giá trị cũ
                    # Điền giá trị còn thiếu từ state trước TRƯỚC KHI update
                    if cmd.X is None: cmd.X = self.current_x
                    if cmd.Y is None: cmd.Y = self.current_y
                    if cmd.Z is None: cmd.Z = self.current_z
                    if cmd.F is None: cmd.F = self.current_f

                    # Sau đó update state với giá trị mới
                    self.current_x = cmd.X
                    self.current_y = cmd.Y
                    self.current_z = cmd.Z
                    if cmd.E is not None:
                        self.current_e = cmd.E
                    self.current_f = cmd.F

                # --- Update extrusion reset (G92 E0) ---
                elif cmd.type == 'G92' and cmd.E is not None:
                    # Cura reset E về 0 → ta cũng reset
                    self.current_e = cmd.E
                    logger.debug(f"  → G92: reset E về {cmd.E} tại dòng {line_num}")

                commands.append(cmd)

        logger.info(
            f"Parse xong: {len(commands)} lệnh | "
            f"Layer cao nhất: {self.current_layer} | "
            f"File: {filepath.name}"
        )
        return commands

    # ------------------------------------------------------------------ #
    #  NHÓM LỆNH THEO LAYER                                                #
    # ------------------------------------------------------------------ #
    def get_layers(self, commands: List[GcodeCommand]) -> Dict[int, List[GcodeCommand]]:
        """
        Nhóm các lệnh theo layer number.

        Returns:
            Dict {layer_number: [commands]}
            Layer -1  = setup trước khi in (M104, G28, G92, ...)
            Layer 0   = layer đầu tiên (skirt + part)
            Layer N   = layer N

        Ví dụ với CFFFP_Tru.gcode:
            {
              -1: [M104 S200, M105, M109 S200, M82, G92 E0, G1 E-6.5, ...],
               0: [G0 Z0.3, G1 X226 Y226 E0.088, ...],   # 109802 dòng chia cho 498 layers
               1: [...],
               ...
             497: [...]
            }
        """
        layers: Dict[int, List[GcodeCommand]] = {}

        for cmd in commands:
            n = cmd.layer
            if n not in layers:
                layers[n] = []
            layers[n].append(cmd)

        # Log thống kê
        total_layers = len([k for k in layers if k >= 0])
        setup_count  = len(layers.get(-1, []))
        logger.info(f"Tổng layers in: {total_layers} | Lệnh setup (layer -1): {setup_count}")

        return layers

    # ------------------------------------------------------------------ #
    #  TÍNH BOUNDING BOX                                                    #
    # ------------------------------------------------------------------ #
    def get_print_bounds(self, commands: List[GcodeCommand]) -> Dict[str, float]:
        """
        Tính bounding box của toàn bộ toolpath (chỉ tính lệnh in, không tính setup).

        Returns:
            {
              'x_min': 217.22, 'x_max': 282.78,  ← từ file header: MINX/MAXX
              'y_min': 217.22, 'y_max': 282.78,
              'z_min': 0.3,    'z_max': 50.0,
              'total_layers': 498,
              'total_commands': 109802,
              'print_moves': 95000,               ← số lệnh in thực sự
            }
        """
        x_vals, y_vals, z_vals = [], [], []
        print_move_count = 0

        for cmd in commands:
            # Chỉ xét G0/G1 có vị trí, bỏ qua setup (layer -1)
            if cmd.type in ('G0', 'G1') and cmd.has_position() and cmd.layer >= 0:
                if cmd.X is not None:
                    x_vals.append(cmd.X)
                if cmd.Y is not None:
                    y_vals.append(cmd.Y)
                if cmd.Z is not None:
                    z_vals.append(cmd.Z)
                if cmd.is_print_move():
                    print_move_count += 1

        all_layers = [cmd.layer for cmd in commands if cmd.layer >= 0]
        total_layers = max(all_layers) + 1 if all_layers else 0

        result = {
            'x_min': min(x_vals) if x_vals else 0.0,
            'x_max': max(x_vals) if x_vals else 0.0,
            'y_min': min(y_vals) if y_vals else 0.0,
            'y_max': max(y_vals) if y_vals else 0.0,
            'z_min': min(z_vals) if z_vals else 0.0,
            'z_max': max(z_vals) if z_vals else 0.0,
            'total_layers': total_layers,
            'total_commands': len(commands),
            'print_moves': print_move_count,
        }

        logger.info(
            f"Bounds: X[{result['x_min']:.1f}~{result['x_max']:.1f}] "
            f"Y[{result['y_min']:.1f}~{result['y_max']:.1f}] "
            f"Z[{result['z_min']:.1f}~{result['z_max']:.1f}] "
            f"| {total_layers} layers | {print_move_count} print moves"
        )

        return result

    # ------------------------------------------------------------------ #
    #  TIỆN ÍCH: LỌC LỆNH IN THEO LAYER                                   #
    # ------------------------------------------------------------------ #
    def get_print_moves(self, commands: List[GcodeCommand]) -> List[GcodeCommand]:
        """Trả về chỉ các lệnh in thực sự (G1 có E > 0)."""
        return [cmd for cmd in commands if cmd.is_print_move()]

    def get_layer_range(self,
                        commands: List[GcodeCommand],
                        start_layer: int,
                        end_layer: int) -> List[GcodeCommand]:
        """
        Lọc lệnh trong khoảng layer [start_layer, end_layer].
        Hữu ích khi chỉ muốn xử lý một phần của model.
        """
        return [cmd for cmd in commands if start_layer <= cmd.layer <= end_layer]

    # ------------------------------------------------------------------ #
    #  TIỆN ÍCH: CHỈ GIỮ DÒNG CÓ Z                                        #
    # ------------------------------------------------------------------ #
    def get_z_waypoints(self, commands: List[GcodeCommand]) -> List[GcodeCommand]:
        """
        Lọc: chỉ giữ lại dòng G0/G1 có Z tường minh.
        Bỏ qua mọi dòng không có Z (M104, retract, XY-only moves...).

        Ý tưởng:
          - Trong Cura, Z chỉ xuất hiện khi tool thực sự thay đổi độ cao
          - Những dòng có Z = điểm nâng đầu in lên layer mới
          - Dùng để biết robot đang ở độ cao nào

        Xử lý đặc biệt:
          Nhiều dòng chỉ có Z mà không có X, Y:
            "G0 F600 Z0.5"  → X=None, Y=None
          → Lúc này ta dùng X, Y của dòng trước (vị trí tool trước đó)

        Ví dụ luồng thực tế:
          G0 F3600 X226.8 Y226.8 Z0.3   → GIỮ: X=226.8, Y=226.8, Z=0.3
          G1 F1800 X230.3 Y223.7 E0.088 → BỎ  (không có Z)
          G1 X235.6 Y220.5 E0.205       → BỎ  (không có Z)
          G0 F600 Z0.4                  → GIỮ: X=226.8(*), Y=226.8(*), Z=0.4
                                                (*) kế thừa từ vị trí trước

        Returns:
            List[GcodeCommand] — chỉ các dòng có Z, X/Y luôn có giá trị
        """
        result = []

        # Track vị trí X, Y cuối cùng đã biết
        last_x: float = 0.0
        last_y: float = 0.0

        for cmd in commands:
            # Cập nhật last_x, last_y liên tục kể cả dòng không có Z
            if cmd.type in ('G0', 'G1'):
                if cmd.X is not None:
                    last_x = cmd.X
                if cmd.Y is not None:
                    last_y = cmd.Y

            # Chỉ xét G0 và G1
            if cmd.type not in ('G0', 'G1'):
                continue

            # BỎ QUA nếu không có Z
            if cmd.Z is None:
                continue

            # GIỮ LẠI — điền X, Y nếu dòng này không có
            if cmd.X is None:
                cmd.X = last_x   # kế thừa vị trí trước
            if cmd.Y is None:
                cmd.Y = last_y

            result.append(cmd)

        logger.info(f"Z waypoints: {len(result)} / {len(commands)} dòng")
        return result

    def parse_z_only(self, filepath: str) -> List[GcodeCommand]:
        """
        Parse file và chỉ trả về dòng G0/G1 có Z.
        Phiên bản nhanh hơn: không cần gọi parse_file() rồi get_z_waypoints().

        Cách dùng:
            waypoints = parser.parse_z_only('model.gcode')
            for wp in waypoints:
                print(f"Layer {wp.layer}: X={wp.X} Y={wp.Y} Z={wp.Z}")
        """
        commands = self.parse_file(filepath)
        return self.get_z_waypoints(commands)
