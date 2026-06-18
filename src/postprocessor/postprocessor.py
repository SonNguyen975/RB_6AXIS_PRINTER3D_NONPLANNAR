

import argparse
import logging
import math
import yaml
from pathlib import Path
from typing import List, Optional

import sys
import os
sys.path.insert(0, os.path.dirname(__file__))

from gcode_parser import GcodeParser, GcodeCommand
from surface_analyzer import SurfaceAnalyzer
from orientation_mapper import OrientationMapper
from j6_unwinder import J6Unwinder, Waypoint

logging.basicConfig(level=logging.INFO, format='%(levelname)s: %(message)s')
logger = logging.getLogger(__name__)


class PostProcessor:
    """
    Post-processor chính: Cura G-code + STL → Enhanced G-code cho robot 6-DOF.

    Cách dùng:
        pp = PostProcessor('config/robot_config.yaml', 'config/printer_config.yaml')
        pp.process('model.stl', 'cura_output.gcode', 'enhanced.gcode')
    """

    def __init__(self, robot_config_path: str, printer_config_path: str = None):
        # Load robot config
        with open(robot_config_path) as f:
            self.robot_cfg = yaml.safe_load(f)

        # printer_config tùy chọn (thông số extruder)
        self.printer_cfg = {}
        if printer_config_path and Path(printer_config_path).exists():
            with open(printer_config_path) as f:
                self.printer_cfg = yaml.safe_load(f) or {}

        # Lấy thông số từ config
        max_tilt      = self.robot_cfg['printing']['max_tilt_angle']
        j6_limit      = self.robot_cfg['robot']['j6_angle_limit']
        self.layer_height        = self.robot_cfg['printing']['layer_height']
        self.nonplanar_top_layers = self.robot_cfg['printing']['nonplanar_top_layers']
        self.blend_layers         = self.robot_cfg['printing'].get('blend_layers', 2)
        self.tilt_start_z         = self.robot_cfg['printing'].get('tilt_start_z', 0.3)
        self.tilt_ramp_height     = self.robot_cfg['printing'].get('tilt_ramp_height', 2.0)
        self.max_orientation_step = self.robot_cfg['printing'].get('max_orientation_step', 2.0)
        self.nonplanar_z_enabled  = self.robot_cfg['printing'].get('nonplanar_z_enabled', True)
        self.max_z_offset         = self.robot_cfg['printing'].get('max_z_offset', 2.0)
        self.max_z_step           = self.robot_cfg['printing'].get('max_z_step', 0.25)
        self.surface_z_reference  = None

        # Khởi tạo 4 sub-modules
        self.parser   = GcodeParser()
        self.analyzer = SurfaceAnalyzer(max_tilt_angle=max_tilt)
        self.mapper   = OrientationMapper(
            max_tilt_angle=max_tilt,
            z_max_height=50.0   # TODO: lấy từ STL bounds sau khi load
        )
        self.unwinder = J6Unwinder(
            threshold=j6_limit,
            safe_lift_height=self.robot_cfg['robot'].get('safe_lift', 10.0),
            retract_distance=1.0
        )

        logger.info(
            f"PostProcessor init: max_tilt={max_tilt}° | "
            f"j6_limit={j6_limit}° | nonplanar_top={self.nonplanar_top_layers} layers"
        )
    def _resample_commands(self, commands: List[GcodeCommand], max_length=1.0) -> List[GcodeCommand]:
        import copy
        resampled = []
        last_x, last_y, last_z, last_e = 0.0, 0.0, 0.0, 0.0

        for cmd in commands:
            cx = cmd.X if cmd.X is not None else last_x
            cy = cmd.Y if cmd.Y is not None else last_y
            cz = cmd.Z if cmd.Z is not None else last_z
            ce = cmd.E if cmd.E is not None else last_e

            if cmd.type not in ('G0', 'G1') or not cmd.has_position():
                resampled.append(cmd)
                last_x, last_y, last_z, last_e = cx, cy, cz, ce
                continue

            dist = math.hypot(cx - last_x, cy - last_y)

            # Băm nhỏ nếu là lệnh in dài hơn max_length
            if cmd.is_print_move() and dist > max_length:
                num_steps = math.ceil(dist / max_length)
                for i in range(1, num_steps + 1):
                    ratio = i / num_steps
                    new_cmd = copy.copy(cmd)
                    new_cmd.X = last_x + (cx - last_x) * ratio
                    new_cmd.Y = last_y + (cy - last_y) * ratio
                    new_cmd.Z = last_z + (cz - last_z) * ratio
                    if cmd.E is not None:
                        new_cmd.E = last_e + (ce - last_e) * ratio
                    resampled.append(new_cmd)
            else:
                resampled.append(cmd)

            last_x, last_y, last_z, last_e = cx, cy, cz, ce

        return resampled
    # ------------------------------------------------------------------ #
    #  PIPELINE CHÍNH                                                      #
    # ------------------------------------------------------------------ #
    def process(self, stl_path: str, gcode_in_path: str, gcode_out_path: str) -> None:
        """Chạy toàn bộ pipeline 5 bước."""

        logger.info("=" * 55)
        logger.info("RB_6AXIS POSTPROCESSOR")
        logger.info(f"  STL:    {stl_path}")
        logger.info(f"  Input:  {gcode_in_path}")
        logger.info(f"  Output: {gcode_out_path}")
        logger.info("=" * 55)

     # ── BƯỚC 1: Phân tích STL ─────────────────────────────────────
        logger.info("Step 1/5: Analyzing STL mesh...")
        self.analyzer.load_mesh(stl_path)

        # ── BƯỚC 2: Parse G-code ──────────────────────────────────────
        logger.info("Step 2/5: Parsing Cura G-code...")
        raw_commands = self.parser.parse_file(gcode_in_path)
        
        # 🔥 THÊM ĐOẠN NÀY ĐỂ BĂM NHỎ ĐƯỜNG IN DÀI:
        logger.info("  -> Resampling long G-code segments...")
        commands = self._resample_commands(raw_commands, max_length=1.0)

        print_bounds = self.parser.get_print_bounds(commands)
        total_layers = print_bounds['total_layers']

        # === BƯỚC FIX LỆCH TỌA ĐỘ: ĐỒNG BỘ TÂM STL VÀ GCODE ===
        logger.info("  -> Căn chỉnh tọa độ STL khớp với bàn in G-code...")
        
        stl_min = self.analyzer.mesh.bounds[0]
        stl_max = self.analyzer.mesh.bounds[1]
        stl_cx = (stl_min[0] + stl_max[0]) / 2.0
        stl_cy = (stl_min[1] + stl_max[1]) / 2.0
        stl_min_z = stl_min[2]  # Lấy tọa độ đáy của STL

        x_coords = [c.X for c in commands if c.type in ('G0','G1') and c.X is not None]
        y_coords = [c.Y for c in commands if c.type in ('G0','G1') and c.Y is not None]
        
        if x_coords and y_coords:
            gcode_cx = (max(x_coords) + min(x_coords)) / 2.0
            gcode_cy = (max(y_coords) + min(y_coords)) / 2.0
            
            # Tính độ lệch X, Y và nhấc đáy STL lên mặt bàn (Z=0)
            dx = gcode_cx - stl_cx
            dy = gcode_cy - stl_cy
            dz = 0.0 - stl_min_z 
            
            self.analyzer.mesh.apply_translation([dx, dy, dz])
            logger.info(f"  -> Đã dịch chuyển STL đi X:{dx:.2f}, Y:{dy:.2f}, Z:{dz:.2f}")

        # Xây dựng bản đồ độ cao sau khi đã đồng bộ tâm
        self.analyzer.build_height_map(resolution=0.5)
        bounds = self.analyzer.mesh.bounds
        self.mapper.z_max_height = float(bounds[1][2])
        self.surface_z_reference = self._compute_surface_z_reference(commands)
        # ====================================================

        logger.info(
            f"  {len(commands)} commands | {total_layers} layers | "
            f"{print_bounds['print_moves']} print moves"
        )

        # ── BƯỚC 3: Xác định layers cần non-planar ───────────────────
        first_nonplanar = max(0, total_layers - self.nonplanar_top_layers)
        nonplanar_layers = set(range(first_nonplanar, total_layers))

        logger.info(
            f"Step 3/5: Non-planar layers: {first_nonplanar}–{total_layers-1} "
            f"({len(nonplanar_layers)} layers)"
        )

        # ── BƯỚC 4: Transform từng command ────────────────────────────
        logger.info("Step 4/5: Transforming waypoints...")
        waypoints = self._transform_commands(commands, nonplanar_layers, first_nonplanar, total_layers)
        logger.info(f"  {len(waypoints)} waypoints generated")

        # ── BƯỚC 5: J6 Unwinding ──────────────────────────────────────
        logger.info("Step 5/5: J6 unwind check...")
        waypoints_safe = self.unwinder.process(waypoints)
        stats = self.unwinder.get_stats()
        logger.info(
            f"  Unwind events: {stats['unwind_count']} | "
            f"Final cumulative J6: {stats['final_cumulative_rz']:.1f}°"
        )

        # ── BƯỚC 6: Xuất file ─────────────────────────────────────────
        self._write_output(commands, waypoints_safe, gcode_out_path)

        logger.info("=" * 55)
        logger.info(f"DONE → {gcode_out_path}")
        logger.info("=" * 55)

    # ------------------------------------------------------------------ #
    #  TRANSFORM: GcodeCommand → Waypoint                                 #
    # ------------------------------------------------------------------ #
    def _nonplanar_factor(self, cmd, z, nonplanar_layers, first_nonplanar, total_layers):
        if cmd.layer not in nonplanar_layers:
            return 0.0

        if self.blend_layers > 0:
            layer_factor = (cmd.layer - first_nonplanar + 1) / float(self.blend_layers)
        else:
            layer_factor = 1.0

        if self.tilt_ramp_height > 0.0:
            z_factor = (z - self.tilt_start_z) / float(self.tilt_ramp_height)
        else:
            z_factor = 1.0

        return max(0.0, min(1.0, layer_factor, z_factor))

    def _limit_orientation_step(self, rx, ry, rz, last_rx, last_ry, last_rz):
        if self.max_orientation_step <= 0.0:
            return rx, ry, rz

        drx = rx - last_rx
        dry = ry - last_ry
        drz = rz - last_rz
        step = math.sqrt(drx**2 + dry**2 + drz**2)

        if step <= self.max_orientation_step:
            return rx, ry, rz

        scale = self.max_orientation_step / step
        return (
            last_rx + drx * scale,
            last_ry + dry * scale,
            last_rz + drz * scale,
        )

    def _compute_surface_z_reference(self, commands):
        samples = []
        for cmd in commands:
            if cmd.type not in ('G0', 'G1') or not cmd.has_position():
                continue
            if not cmd.is_print_move():
                continue

            info = self.analyzer.get_surface_info(cmd.X, cmd.Y)
            if info is not None:
                samples.append(info.z_surface)

        if not samples:
            bounds = self.analyzer.mesh.bounds
            ref = (float(bounds[0][2]) + float(bounds[1][2])) / 2.0
        else:
            samples.sort()
            ref = float(samples[len(samples) // 2])

        logger.info(f"  -> Surface Z reference for non-planar deviation: {ref:.3f}mm")
        return ref

    def _compute_nonplanar_z(self, z, surface_info, nonplanar_factor, last_z_new):
        if not self.nonplanar_z_enabled or surface_info is None or nonplanar_factor <= 0.0:
            target_z = z
        else:
            deviation = surface_info.z_surface - self.surface_z_reference
            deviation = max(-self.max_z_offset, min(self.max_z_offset, deviation))
            target_z = z + deviation * nonplanar_factor

        if last_z_new is None or self.max_z_step <= 0.0:
            return target_z

        dz = target_z - last_z_new
        if abs(dz) <= self.max_z_step:
            return target_z

        return last_z_new + math.copysign(self.max_z_step, dz)

    def _transform_commands(self, commands, nonplanar_layers, first_nonplanar, total_layers):
        waypoints = []
        last_x, last_y, last_z, last_e = 0.0, 0.0, 0.0, 0.0
        last_rx, last_ry, last_rz = 0.0, 0.0, 0.0
        last_tilt = 0.0
        last_z_new = None

        for cmd in commands:
            if cmd.type not in ('G0', 'G1') or not cmd.has_position():
                continue

            x = cmd.X if cmd.X is not None else last_x  
            y = cmd.Y if cmd.Y is not None else last_y  
            z = cmd.Z if cmd.Z is not None else last_z  
            e = cmd.E if cmd.E is not None else last_e
            f = cmd.F or 1800.0
            is_print = cmd.is_print_move()
            nonplanar_factor = self._nonplanar_factor(
                cmd, z, nonplanar_layers, first_nonplanar, total_layers
            )
            surface_info = None
            if nonplanar_factor > 0.0:
                surface_info = self.analyzer.get_surface_info(x, y)

            z_new = self._compute_nonplanar_z(
                z, surface_info, nonplanar_factor, last_z_new
            )

            if nonplanar_factor <= 0.0:
                rx, ry, rz = 0.0, 0.0, 0.0
                tilt_angle = 0.0
            else:
                if is_print:
                    if surface_info is not None:
                        nx, ny, nz = surface_info.normal
                        # 👉 SỬA LỖI Ở ĐÂY: Hàm gốc chỉ nhận (nx, ny, nz)
                        orientation = self.mapper.normal_to_orientation(nx, ny, nz)
                        rx = orientation.rx * nonplanar_factor
                        ry = orientation.ry * nonplanar_factor
                        rz = orientation.rz * nonplanar_factor
                        tilt_angle = orientation.tilt_angle * nonplanar_factor

                        # Giữ bộ nhớ smoothing của mapper theo góc đã blend thật sự.
                        orientation.rx = rx
                        orientation.ry = ry
                        orientation.rz = rz
                        orientation.tilt_angle = tilt_angle
                    else:
                        rx, ry, rz = last_rx, last_ry, last_rz
                        tilt_angle = last_tilt
                else:
                    rx, ry, rz = last_rx, last_ry, last_rz
                    tilt_angle = last_tilt

            rx, ry, rz = self._limit_orientation_step(
                rx, ry, rz, last_rx, last_ry, last_rz
            )

            wp = Waypoint(
                x=x, y=y, z=z_new, rx=rx, ry=ry, rz=rz, e=e, f=f,
                is_print=is_print, comment=cmd.raw
            )
            waypoints.append(wp)
            
            last_x, last_y, last_z, last_e = x, y, z, e
            last_z_new = z_new
            last_rx, last_ry, last_rz = rx, ry, rz
            last_tilt = tilt_angle

        return waypoints
    # ------------------------------------------------------------------ #
    #  Scale extrusion E theo góc nghiêng                                 #
    # ------------------------------------------------------------------ #
    def _scale_extrusion(self, e_value: float, tilt_angle_deg: float) -> float:
        """
        Scale giá trị E để lượng vật liệu không thay đổi khi tool nghiêng.

        Khi tool nghiêng θ°, layer height thực tế tăng lên (h/cos θ).
        Để giữ volume vật liệu: E_scaled = E * cos(θ).

        Thực tế: Cura tính E dựa trên volume, không phải chiều dài.
        → Cần xác nhận lại với thực nghiệm.
        """
        if tilt_angle_deg < 1.0:
            return e_value  # hầu như thẳng đứng → không scale
        cos_theta = math.cos(math.radians(tilt_angle_deg))
        return e_value * cos_theta

    # ------------------------------------------------------------------ #
    #  XUẤT FILE ENHANCED G-CODE                                          #
    # ------------------------------------------------------------------ #
    # ------------------------------------------------------------------ #
    #  XUẤT FILE ĐỊNH DẠNG SỐ (CSV/ARRAY) CHO ROBOT                       #
    # ------------------------------------------------------------------ #
    def _write_output(self, original_commands, waypoints, output_path):
        output_path = Path(output_path)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        setup_cmds = [c for c in original_commands if c.layer < 0 and c.type not in ('G0', 'G1')]

        with open(output_path, 'w', encoding='utf-8') as f:
            # Ghi các lệnh setup nhiệt độ (Bắt đầu bằng dấu ; để code Robot biết mà bỏ qua)
            f.write("; --- SETUP COMMANDS ---\n")
            for cmd in setup_cmds: 
                f.write(";" + cmd.raw + "\n")
            
            # Ghi dòng tiêu đề cột để dễ đối chiếu
            f.write("; X, Y, Z, RX, RY, RZ, E, F\n")
            
            # Xuất toàn bộ Waypoints thành định dạng số phẩy nhau
            for wp in waypoints:
                # Format: 4.000, 6.000, 7.000, 8.000, 9.000, 65.000, 1.25000, 1800
                line = f"{wp.x:.3f},{wp.y:.3f},{wp.z:.3f},{wp.rx:.3f},{wp.ry:.3f},{wp.rz:.3f},{wp.e:.5f},{wp.f:.0f}"
                f.write(line + "\n")

        logger.info(f"Đã xuất file tọa độ Robot: {output_path}")

# (Xóa hoàn toàn hàm _format_move ở dưới cùng đi vì chúng ta không dùng chữ G1 nữa)


# ------------------------------------------------------------------ #
#  HELPER: Format một Waypoint thành dòng G-code                      #
# ------------------------------------------------------------------ #
def _format_move(wp: Waypoint) -> str:
    """
    Chuyển Waypoint thành dòng G-code.

    Ví dụ output:
      G1 X230.346 Y223.763 Z0.300 E0.088 F1800
      G0 X226.799 Y226.830 Z0.300 F3600
    """
    cmd = 'G1' if wp.is_print else 'G0'
    parts = [cmd]
    parts.append(f"X{wp.x:.3f}")
    parts.append(f"Y{wp.y:.3f}")
    parts.append(f"Z{wp.z:.3f}")
    if wp.is_print and wp.e != 0.0:
        parts.append(f"E{wp.e:.5f}")
    if wp.f:
        parts.append(f"F{wp.f:.0f}")
    return " ".join(parts)


# ------------------------------------------------------------------ #
#  COMMAND LINE INTERFACE                                              #
# ------------------------------------------------------------------ #
def main():
    parser = argparse.ArgumentParser(
        description='Post-processor: Cura G-code + STL → Robot Enhanced G-code'
    )
    parser.add_argument('--stl',            required=True,  help='Path to STL file')
    parser.add_argument('--gcode',          required=True,  help='Cura G-code input')
    parser.add_argument('--out',            required=True,  help='Enhanced G-code output')
    parser.add_argument('--robot-config',   default='../../config/robot_config.yaml')
    parser.add_argument('--printer-config', default='../../config/printer_config.yaml')
    parser.add_argument('--verbose',        action='store_true', help='Debug logging')
    args = parser.parse_args()

    if args.verbose:
        logging.getLogger().setLevel(logging.DEBUG)

    pp = PostProcessor(args.robot_config, args.printer_config)
    pp.process(args.stl, args.gcode, args.out)
    logger.info("Done!")


if __name__ == '__main__':
    main()
