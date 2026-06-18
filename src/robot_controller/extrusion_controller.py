import serial
import time
import logging
from typing import Optional

logger = logging.getLogger(__name__)

class ExtrusionController:

    def __init__(self, port: str, baud_rate: int = 115200):
        self.port = port
        self.baud_rate = baud_rate
        self.serial: Optional[serial.Serial] = None

        self.current_e = 0.0      # extruder thực tế
        self.last_gcode_e = 0.0   # E từ file G-code

    def connect(self):
        self.serial = serial.Serial(self.port, self.baud_rate, timeout=2)
        time.sleep(2)

        self.serial.reset_input_buffer()
        self.serial.reset_output_buffer()

        self._send("M110 N0")
        self._send("M82")

        self.current_e = 0.0
        self.last_gcode_e = 0.0

        print("Extruder connected!")

    def _send(self, gcode: str):
        self.serial.write((gcode + "\n").encode())

        # Đợi Arduino phản hồi "ok" để không bị tràn bộ đệm
        while True:
            line = self.serial.readline().decode().strip()
            if line.startswith("ok"):
                break

    def extrude(self, delta_e: float, duration_s: float):
        """Đùn nhựa đồng bộ thời gian với tay máy robot"""
        self.current_e += delta_e
        
        # Nếu thời gian quá nhỏ, ép về 0.01s để tránh lỗi chia cho 0
        if duration_s <= 0.01: 
            duration_s = 0.01
            
        # Tính Feedrate cho Arduino (F = mm/phút)
        # Bằng cách chia lượng nhựa (delta_e) cho thời gian tay máy chạy (duration_s)
        speed_mm_min = (abs(delta_e) / duration_s) * 60.0
        
        # Gửi lệnh xuống Arduino
        self._send(f"G1 E{self.current_e:.4f} F{speed_mm_min:.1f}")

    def sync_from_gcode_e(self, e_absolute: float, dt: float):
        delta = e_absolute - self.last_gcode_e
        self.last_gcode_e = e_absolute

        # Chỉ gửi lệnh khi có sự thay đổi về E (Đùn hoặc Rút nhựa)
        if abs(delta) > 0.0001:
            self.extrude(delta, duration_s=dt)

    def set_temperature(self, hotend=0, wait=False):
        # ĐÃ XÓA NHIỆT BÀN CHỈ CÒN ĐẦU IN
        if wait:
            self._send(f"M109 S{hotend}")
        else:
            self._send(f"M104 S{hotend}")

    def disconnect(self):
        if self.serial:
            self.serial.close()