"""
visualization_node.py
=====================
ROS2 Node: Đọc G-code và publish toolpath markers lên RViz.

Hiển thị:
  - LINE_STRIP xanh   = đường in (print moves)
  - LINE_STRIP xám    = đường travel
  - ARROW đỏ          = tool orientation tại vị trí hiện tại
  - SPHERE vàng       = đầu print hiện tại (animated)
  - TEXT              = layer number / progress

Topic publish:
  /toolpath_markers  (visualization_msgs/MarkerArray)
  /print_head_pose   (geometry_msgs/PoseStamped) — để robot_state_publisher follow

Cách chạy:
  ros2 run rb_6axis_printer3d visualization_node \\
    --ros-args -p gcode_file:=path/to/enhanced.gcode -p playback_speed:=10.0
"""

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import PoseStamped, Point, Vector3, Quaternion
from std_msgs.msg import ColorRGBA, Header
import math
import re
import sys
import os
import time
from typing import List, Optional, Tuple
from dataclasses import dataclass

# Thêm postprocessor vào path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'postprocessor'))
from postprocessor.gcode_parser import GcodeParser, GcodeCommand


# ------------------------------------------------------------------ #
#  Data: Parsed waypoint từ enhanced G-code (hoặc plain gcode)        #
# ------------------------------------------------------------------ #
@dataclass
class SimWaypoint:
    x: float
    y: float
    z: float
    rx: float = 0.0
    ry: float = 0.0
    rz: float = 0.0
    is_print: bool = False
    layer: int = 0
    f: float = 3000.0


# ------------------------------------------------------------------ #
#  NODE                                                                #
# ------------------------------------------------------------------ #
class VisualizationNode(Node):
    """
    Parse G-code và publish markers lên RViz theo thời gian thực.

    Parameters:
      gcode_file     (str)   : Đường dẫn G-code (Cura hoặc enhanced)
      playback_speed (float) : Tốc độ phát lại (bội số so với thật, default 10x)
      frame_id       (str)   : TF frame của robot base (default 'base_link')
      scale_mm_to_m  (bool)  : True = tọa độ G-code là mm → chia 1000 (default True)
    """

    def __init__(self):
        super().__init__('visualization_node')

        # ── Parameters ────────────────────────────────────────────
        self.declare_parameter('gcode_file',     '')
        self.declare_parameter('playback_speed', 10.0)
        self.declare_parameter('frame_id',       'base_link')
        self.declare_parameter('scale_mm_to_m',  True)
        self.declare_parameter('loop',           False)   # lặp lại sau khi xong

        # ── Publishers ────────────────────────────────────────────
        self.marker_pub = self.create_publisher(
            MarkerArray, '/toolpath_markers', 10
        )
        self.pose_pub = self.create_publisher(
            PoseStamped, '/print_head_pose', 10
        )

        # ── State ──────────────────────────────────────────────────
        self.waypoints: List[SimWaypoint] = []
        self.current_idx = 0
        self.is_done = False

        # ── Load G-code ───────────────────────────────────────────
        gcode_file = self.get_parameter('gcode_file').value
        if gcode_file:
            self.waypoints = self._load_gcode(gcode_file)
            self.get_logger().info(
                f"Loaded {len(self.waypoints)} waypoints from {gcode_file}"
            )
        else:
            self.get_logger().error("No gcode_file parameter set!")
            return

        # ── Publish full toolpath markers (static, 1 lần) ─────────
        self._publish_full_toolpath()

        # ── Timer để animate print head ───────────────────────────
        # Tính delay giữa các waypoints dựa trên tốc độ và playback_speed
        self.timer = self.create_timer(0.05, self._animate_step)  # 20 Hz

    # ------------------------------------------------------------------ #
    #  PARSE G-CODE                                                        #
    # ------------------------------------------------------------------ #
    # ------------------------------------------------------------------ #
    #  PARSE G-CODE (ĐÃ SỬA ĐỂ ĐỌC ĐỊNH DẠNG MỚI)                          #
    # ------------------------------------------------------------------ #
    # ------------------------------------------------------------------ #
    #  PARSE G-CODE (ĐÃ SỬA ĐỂ ĐỌC ĐỊNH DẠNG MỚI)                          #
    # ------------------------------------------------------------------ #
    def _load_gcode(self, filepath: str) -> List[SimWaypoint]:
        """Đọc G-code định dạng CSV (X,Y,Z,RX,RY,RZ,E,F) cho RViz."""
        waypoints = []
        scale = self.get_parameter('scale_mm_to_m').value
        factor = 1.0 / 1000.0 if scale else 1.0

        with open(filepath, encoding='utf-8', errors='replace') as f:
            for line in f:
                line = line.strip()
                # Bỏ qua dòng trống và dòng comment (Bắt đầu bằng ;)
                if not line or line.startswith(';'):
                    continue

                parts = line.split(',')
                # File chuẩn xuất ra có 8 cột
                if len(parts) >= 8:
                    x = float(parts[0])
                    y = float(parts[1])
                    z = float(parts[2])
                    rx = float(parts[3])
                    ry = float(parts[4])
                    rz = float(parts[5])
                    e_val = float(parts[6])
                    f_val = float(parts[7])

                    # Nếu E > 0 thì là đang in (màu đỏ/xanh lá), = 0 là Travel (màu xám)
                    is_print = e_val > 0.0

                    wp = SimWaypoint(
                        x=x * factor,
                        y=y * factor,
                        z=z * factor,
                        rx=rx, ry=ry, rz=rz,
                        is_print=is_print,
                        layer=0,  # File mới không còn lưu layer, để mặc định 0
                        f=f_val
                    )
                    waypoints.append(wp)

        return waypoints
    # ------------------------------------------------------------------ #
    #  HELPER: Euler ZYX → Quaternion                                      #
    # ------------------------------------------------------------------ #
    @staticmethod
    def _euler_to_q(rx_deg: float, ry_deg: float,
                    rz_deg: float) -> Quaternion:
        rx = math.radians(rx_deg)
        ry = math.radians(ry_deg)
        rz = math.radians(rz_deg)

        cy, sy = math.cos(rz * 0.5), math.sin(rz * 0.5)
        cp, sp = math.cos(ry * 0.5), math.sin(ry * 0.5)
        cr, sr = math.cos(rx * 0.5), math.sin(rx * 0.5)

        return Quaternion(
            x=sr * cp * cy - cr * sp * sy,
            y=cr * sp * cy + sr * cp * sy,
            z=cr * cp * sy - sr * sp * cy,
            w=cr * cp * cy + sr * sp * sy,
        )

    # ------------------------------------------------------------------ #
    #  PUBLISH TOÀN BỘ TOOLPATH (1 lần ở đầu)                            #
    # ------------------------------------------------------------------ #
    def _publish_full_toolpath(self) -> None:
        """
        Publish toàn bộ toolpath là LINE_STRIP markers.
        - Print moves: đường xanh lá
        - Travel moves: đường xám mờ
        """
        marker_array = MarkerArray()
        frame = self.get_parameter('frame_id').value

        # ── Tách print và travel segments ─────────────────────────
        print_points: List[Point]  = []
        travel_points: List[Point] = []

        for_print_segments: List[List[Point]] = []
        for_travel_segments: List[List[Point]] = []

        cur_print_seg: List[Point] = []
        cur_travel_seg: List[Point] = []
        prev_is_print = None

        for wp in self.waypoints:
            pt = Point(x=wp.x, y=wp.y, z=wp.z)
            if wp.is_print:
                if prev_is_print is False and cur_travel_seg:
                    for_travel_segments.append(cur_travel_seg)
                    cur_travel_seg = []
                    cur_print_seg = [pt]
                else:
                    cur_print_seg.append(pt)
            else:
                if prev_is_print is True and cur_print_seg:
                    for_print_segments.append(cur_print_seg)
                    cur_print_seg = []
                    cur_travel_seg = [pt]
                else:
                    cur_travel_seg.append(pt)
            prev_is_print = wp.is_print

        if cur_print_seg:
            for_print_segments.append(cur_print_seg)
        if cur_travel_seg:
            for_travel_segments.append(cur_travel_seg)

        # ── Marker 0: Print path (xanh lá) ────────────────────────
        all_print_pts = [p for seg in for_print_segments for p in seg]
        if all_print_pts:
            m = Marker()
            m.header = Header(frame_id=frame)
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns    = 'toolpath'
            m.id    = 0
            m.type  = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale = Vector3(x=0.001, y=0.0, z=0.0)  # 1mm line
            m.color = ColorRGBA(r=0.0, g=1.0, b=0.2, a=0.9)
            m.pose.orientation.w = 1.0
            m.points = all_print_pts
            m.lifetime.sec = 0  # permanent
            marker_array.markers.append(m)

        # ── Marker 1: Travel path (xám, mờ) ───────────────────────
        all_travel_pts = [p for seg in for_travel_segments for p in seg]
        if all_travel_pts:
            m = Marker()
            m.header = Header(frame_id=frame)
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns    = 'toolpath'
            m.id    = 1
            m.type  = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale = Vector3(x=0.0005, y=0.0, z=0.0)  # 0.5mm mỏng hơn
            m.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.3)
            m.pose.orientation.w = 1.0
            m.points = all_travel_pts
            marker_array.markers.append(m)

        self.marker_pub.publish(marker_array)
        self.get_logger().info(
            f"Published toolpath: {len(all_print_pts)} print pts, "
            f"{len(all_travel_pts)} travel pts"
        )

    # ------------------------------------------------------------------ #
    #  ANIMATE: Di chuyển print head từng bước                            #
    # ------------------------------------------------------------------ #
    def _animate_step(self) -> None:
        """Timer callback: publish print head marker tại waypoint hiện tại."""
        if not self.waypoints or self.is_done:
            return

        wp = self.waypoints[self.current_idx]
        frame = self.get_parameter('frame_id').value
        now   = self.get_clock().now().to_msg()
        q     = self._euler_to_q(wp.rx, wp.ry, wp.rz)

        # ── Publish PoseStamped (có thể dùng với RViz Axes display) ──
        pose_msg = PoseStamped()
        pose_msg.header = Header(frame_id=frame)
        pose_msg.header.stamp = now
        pose_msg.pose.position.x = wp.x
        pose_msg.pose.position.y = wp.y
        pose_msg.pose.position.z = wp.z
        pose_msg.pose.orientation = q
        self.pose_pub.publish(pose_msg)

        # ── Publish print head markers ─────────────────────────────
        marker_array = MarkerArray()

        # Sphere: vị trí đầu print (màu đỏ khi in, xanh khi travel)
        sphere = Marker()
        sphere.header = Header(frame_id=frame)
        sphere.header.stamp = now
        sphere.ns    = 'print_head'
        sphere.id    = 10
        sphere.type  = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = wp.x
        sphere.pose.position.y = wp.y
        sphere.pose.position.z = wp.z
        sphere.pose.orientation.w = 1.0
        sphere.scale = Vector3(x=0.008, y=0.008, z=0.008)  # 8mm sphere
        if wp.is_print:
            sphere.color = ColorRGBA(r=1.0, g=0.2, b=0.0, a=1.0)  # đỏ
        else:
            sphere.color = ColorRGBA(r=0.2, g=0.6, b=1.0, a=0.7)  # xanh
        marker_array.markers.append(sphere)

        # Arrow: hướng tool (orientation)
        arrow = Marker()
        arrow.header = Header(frame_id=frame)
        arrow.header.stamp = now
        arrow.ns    = 'print_head'
        arrow.id    = 11
        arrow.type  = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose.position.x = wp.x
        arrow.pose.position.y = wp.y
        arrow.pose.position.z = wp.z
        arrow.pose.orientation = q
        arrow.scale = Vector3(x=0.03, y=0.003, z=0.003)  # mũi tên 30mm
        arrow.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=0.9)  # vàng
        marker_array.markers.append(arrow)

        # Text: layer + progress
        total = len(self.waypoints)
        pct   = 100 * self.current_idx // total
        text_marker = Marker()
        text_marker.header = Header(frame_id=frame)
        text_marker.header.stamp = now
        text_marker.ns    = 'print_head'
        text_marker.id    = 12
        text_marker.type  = Marker.TEXT_VIEW_FACING
        text_marker.action = Marker.ADD
        text_marker.pose.position.x = wp.x
        text_marker.pose.position.y = wp.y
        text_marker.pose.position.z = wp.z + 0.05  # 50mm trên đầu in
        text_marker.pose.orientation.w = 1.0
        text_marker.scale.z = 0.015  # font size
        text_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        text_marker.text = f"Layer {wp.layer} | {pct}%"
        marker_array.markers.append(text_marker)

        self.marker_pub.publish(marker_array)

        # ── Log progress ───────────────────────────────────────────
        if self.current_idx % 500 == 0:
            self.get_logger().info(
                f"Simulating: {self.current_idx}/{total} ({pct}%) "
                f"Layer {wp.layer} Z={wp.z*1000:.1f}mm"
            )

        # ── Tính delay đến waypoint tiếp theo ─────────────────────
        # Thực tế: timer cố định 50ms (20Hz)
        # TODO: implement variable delay dựa trên F value nếu cần

        self.current_idx += 1
        if self.current_idx >= len(self.waypoints):
            loop = self.get_parameter('loop').value
            if loop:
                self.current_idx = 0
                self.get_logger().info("Looping back to start...")
            else:
                self.is_done = True
                self.get_logger().info("Simulation complete!")


# ------------------------------------------------------------------ #
#  MAIN                                                                #
# ------------------------------------------------------------------ #
def main(args=None):
    rclpy.init(args=args)
    node = VisualizationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
