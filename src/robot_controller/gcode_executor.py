import rclpy
from rclpy.node import Node
import re
import time
import math
from dsr_msgs2.srv import MoveLine, MoveWait, MoveJoint
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

from robot_controller.extrusion_controller import ExtrusionController

class Cmd:
    def __init__(self):
        self.x, self.y, self.z = 0.0, 0.0, 0.0
        self.e, self.f = 0.0, 0.0
        self.rx, self.ry, self.rz = 0.0, 0.0, 0.0
        self.type = ""
        
class Executor(Node):
    def __init__(self):
        super().__init__("executor")
        self.declare_parameter("gcode_file", "")
        self.declare_parameter("start_line", 0)
        self.declare_parameter("speed_factor", 0.3)
        self.declare_parameter("min_segment_time", 0.15)
        self.declare_parameter("blend_radius", 0.15)
        self.declare_parameter("min_move_distance", 0.3)
        self.declare_parameter("queue_lead_time", 0.02)
        self.declare_parameter("log_every", 25)

        self.move_cli = self.create_client(MoveLine, "/dsr01/motion/move_line")
        self.wait_cli = self.create_client(MoveWait, "/dsr01/motion/move_wait")
        self.joint_cli = self.create_client(MoveJoint, "/dsr01/motion/move_joint")
        self.marker_pub = self.create_publisher(Marker, '/toolpath_marker', 10)

        # KHỞI TẠO ĐẦU ĐÙN NHỰA (Nhớ sửa cổng COM cho đúng với Arduino của bạn)
        try:
            # Nếu dùng Linux/Jetson, thường là '/dev/ttyUSB0' hoặc '/dev/ttyACM0'
            # Nếu chạy giả lập hoặc test không cần đùn nhựa thì tạm comment 2 dòng dưới lại
            self.extruder = ExtrusionController('/dev/ttyUSB0', 115200) 
            self.extruder.connect()
        except Exception as e:
            self.get_logger().error(f"Không kết nối được Extruder: {e}")
            self.extruder = None

        # KHỞI TẠO SỢI DÂY RViz
        self.path_marker = Marker()
        self.path_marker.header.frame_id = "world"
        self.path_marker.ns = "gcode_path"
        self.path_marker.id = 0
        self.path_marker.type = Marker.LINE_STRIP
        self.path_marker.action = Marker.ADD
        self.path_marker.scale.x = 0.005
        self.path_marker.color.r = 1.0
        self.path_marker.color.g = 0.0
        self.path_marker.color.b = 0.0
        self.path_marker.color.a = 1.0
        self.path_marker.points = []

        self.get_logger().info("Đang tìm dịch vụ kết nối Doosan...")
        while not self.move_cli.wait_for_service(timeout_sec=1.0): pass
        while not self.wait_cli.wait_for_service(timeout_sec=1.0): pass
        while not self.joint_cli.wait_for_service(timeout_sec=1.0): pass

        self.get_logger().info("ĐÃ KẾT NỐI DOOSAN!")

        self.offset_pos = [-400.90, 16.91, 250.0]
        self.offset_rot = [180.0, 180.0, 180.0]

        self.speed_factor = float(self.get_parameter("speed_factor").value)
        self.min_segment_time = float(self.get_parameter("min_segment_time").value)
        self.blend_radius = float(self.get_parameter("blend_radius").value)
        self.min_move_distance = float(self.get_parameter("min_move_distance").value)
        self.queue_lead_time = float(self.get_parameter("queue_lead_time").value)
        self.log_every = max(1, int(self.get_parameter("log_every").value))

    def draw_marker(self, x, y, z):
        p = Point()
        p.x = x / 1000.0
        p.y = y / 1000.0
        p.z = z / 1000.0
        self.path_marker.points.append(p)
        self.path_marker.header.stamp = self.get_clock().now().to_msg()
        self.marker_pub.publish(self.path_marker)

    def go_home(self):
        self.get_logger().info(">>> BƯỚC 1: Gập tay robot về tư thế Home...")
        req = MoveJoint.Request()
        req.pos = [176.0, -2.31, 91.11, 3.57, 89.45, 0.0]
        req.vel = 50.0
        req.acc = 50.0
        req.time = 0.0
        req.radius = 0.0
        req.mode = 0
        req.blend_type = 0
        req.sync_type = 0

        future = self.joint_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        wait_req = MoveWait.Request()
        future_wait = self.wait_cli.call_async(wait_req)
        rclpy.spin_until_future_complete(self, future_wait)
        
        self.get_logger().info(">>> ĐÃ VỀ TƯ THẾ SẴN SÀNG!")
        time.sleep(1.0)

    def parse(self, path, start_line):
        cmds = []
        line_count = 0

        with open(path, 'r') as f:
            for line in f:
                line_count += 1
                line = line.strip()

                if not line or line.startswith(';'):
                    continue

                parts = line.split(',')
                if len(parts) >= 8 and line_count >= start_line:
                    c = Cmd()
                    c.type = "G1"
                    c.x, c.y, c.z = float(parts[0]), float(parts[1]), float(parts[2])
                    c.rx, c.ry, c.rz = float(parts[3]), float(parts[4]), float(parts[5])
                    c.e, c.f = float(parts[6]), float(parts[7])
                    cmds.append(c)

        self.get_logger().info(f"Phân tích xong. Có {len(cmds)} lệnh.")
        return cmds

    def distance(self, a, b):
        dx = b.x - a.x
        dy = b.y - a.y
        dz = b.z - a.z
        return math.sqrt(dx**2 + dy**2 + dz**2)

    def smooth_commands(self, cmds):
        if not cmds:
            return cmds

        filtered = [cmds[0]]
        skipped = 0

        for c in cmds[1:]:
            dist = self.distance(filtered[-1], c)
            if dist < self.min_move_distance:
                skipped += 1
                continue
            filtered.append(c)

        if skipped:
            self.get_logger().info(
                f"Lọc bỏ {skipped} điểm quá sát nhau (< {self.min_move_distance:.3f} mm). "
                f"Còn {len(filtered)} lệnh."
            )

        return filtered

    def dynamic_radius(self, prev_dist, dist):
        if self.blend_radius <= 0.0:
            return 0.0

        segment_limit = 0.40 * min(prev_dist, dist)
        if segment_limit <= 0.0:
            return 0.0

        return max(0.0, min(self.blend_radius, segment_limit))

    def move_startup(self, c):
        # ĐIỂM ĐẦU TIÊN: Chờ tới nơi để mồi vị trí an toàn
        

        pos = [
            float((c.x or 0.0) + self.offset_pos[0]), float((c.y or 0.0) + self.offset_pos[1]), float((c.z or 0.0) + self.offset_pos[2]),
            float((c.rx or 0.0) + self.offset_rot[0]), float((c.ry or 0.0) + self.offset_rot[1]), float((c.rz or 0.0) + self.offset_rot[2])
        ]
        
        self.draw_marker(pos[0], pos[1], pos[2])
        
        req = MoveLine.Request()
        req.pos = pos
        req.vel = [50.0, 50.0]
        req.acc = [100.0, 50.0]
        req.time = 0.0
        req.radius = 0.0
        req.sync_type = 0 # 0 = CHỜ TỚI NƠI MỚI CHẠY TIẾP

        future = self.move_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        wait_req = MoveWait.Request()
        future_wait = self.wait_cli.call_async(wait_req)
        rclpy.spin_until_future_complete(self, future_wait)

    def run(self, path, start_line):
        self.go_home()
        cmds = self.parse(path, start_line)
        cmds = self.smooth_commands(cmds)
        total_cmds = len(cmds)

        if not cmds:
            return

        # 1. Chạy điểm đầu tiên chậm rãi và chờ
        self.move_startup(cmds[0])
        last_cmd = cmds[0]

        self.get_logger().info(
            "BẮT ĐẦU IN: "
            f"speed_factor={self.speed_factor:.2f}, "
            f"min_segment_time={self.min_segment_time:.3f}s, "
            f"blend_radius={self.blend_radius:.3f}mm"
        )

        # 2. Vòng lặp nội suy mượt (Bắn lệnh ASYNC)
        last_dist = 0.0
        for i, c in enumerate(cmds[1:]):
            current_idx = i + 2
            
            # Tính quãng đường
            dist = self.distance(last_cmd, c)
            
            # --- ÁP DỤNG HỆ SỐ TỐC ĐỘ ---
            original_feedrate = (c.f / 60.0) if c.f > 0.0 else 25.0
            feedrate_mm_s = original_feedrate * self.speed_factor
            
            # Tính thời gian (dt)
            dt = dist / feedrate_mm_s if feedrate_mm_s > 0 else 0.1
            if dt < self.min_segment_time:
                dt = self.min_segment_time

            # --- OFFSET ---
            pos = [
                float((c.x or 0.0) + self.offset_pos[0]), float((c.y or 0.0) + self.offset_pos[1]), float((c.z or 0.0) + self.offset_pos[2]),
                float((c.rx or 0.0) + self.offset_rot[0]), float((c.ry or 0.0) + self.offset_rot[1]), float((c.rz or 0.0) + self.offset_rot[2])
            ]

            
            
            self.draw_marker(pos[0], pos[1], pos[2])
            
            req = MoveLine.Request()
            req.pos = pos
            req.vel = [feedrate_mm_s, 50.0]
            req.acc = [100.0, 30.0]
            req.time = dt       
            req.radius = self.dynamic_radius(last_dist, dist)
            req.ref = 0        
            req.mode = 0       
            req.blend_type = 0
            req.sync_type = 1   # 🔥 ASYNC: Bắn lệnh đi luôn, KHÔNG CHỜ!

            # Gửi tọa độ cho tay máy Doosan
            self.move_cli.call_async(req)

            # 🔥 GỬI LỆNH BƠM NHỰA CHO ARDUINO EXTRUDER
            if self.extruder is not None and c.e is not None:
                self.extruder.sync_from_gcode_e(c.e, dt=dt)

            # In log ra terminal
            if current_idx % self.log_every == 0 or current_idx == total_cmds:
                msg = (
                    f"L:{current_idx:05d}/{total_cmds:05d} | "
                    f"X:{c.x:6.2f} Y:{c.y:6.2f} Z:{c.z:5.2f} | "
                    f"RX:{c.rx:5.2f} RY:{c.ry:5.2f} RZ:{c.rz:4.2f} | "
                    f"F:{feedrate_mm_s:4.1f} dt:{dt:.3f} r:{req.radius:.3f}"
                )
                print(msg.ljust(110), end='\r')

            # Gửi lệnh kế tiếp sớm hơn một chút để controller luôn có hàng đợi blend.
            time.sleep(max(0.0, dt - self.queue_lead_time))
            last_dist = dist
            last_cmd = c
        
        print("\n>>> IN HOÀN TẤT! <<<")
        if self.extruder:
            self.extruder.disconnect()

def main():
    rclpy.init()
    node = Executor()
    file = node.get_parameter("gcode_file").value
    start_line = node.get_parameter("start_line").value

    if not file:
        node.get_logger().error("Chưa cấp file G-code!")
        return

    node.run(file, start_line)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
