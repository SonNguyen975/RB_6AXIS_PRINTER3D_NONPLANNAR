#!/usr/bin/env python3
"""
Export Robot-ready CSV coordinates to visualizer CSV: type, x, y, z, rx, ry, rz
"""

import sys
from pathlib import Path

def export_gcode_to_csv(gcode_file, csv_output):
    """Đọc file G-code định dạng phẩy (X,Y,Z,RX,RY,RZ,E,F) → Xuất CSV"""
    
    gcode_file = Path(gcode_file)
    csv_output = Path(csv_output)
    csv_output.parent.mkdir(parents=True, exist_ok=True)
    
    moves = []
    
    with open(gcode_file, 'r') as f:
        for line in f:
            line = line.strip()
            
            # Bỏ qua các dòng trống hoặc comment (dòng bắt đầu bằng ;)
            if not line or line.startswith(';'):
                continue
            
            parts = line.split(',')
            
            # File chuẩn của mình xuất ra có 8 cột
            if len(parts) >= 8:
                x = float(parts[0])
                y = float(parts[1])
                z = float(parts[2])
                rx = float(parts[3])
                ry = float(parts[4])
                rz = float(parts[5])
                e = float(parts[6])
                
                # Nếu đang đùn nhựa (E > 0) thì là G1, nếu không thì là G0 (Travel)
                g_type = 'G1' if e > 0.0 else 'G0'
                
                moves.append({
                    'type': g_type,
                    'x': x,
                    'y': y,
                    'z': z,
                    'rx': rx,
                    'ry': ry,
                    'rz': rz,
                })
    
    # Ghi ra CSV
    with open(csv_output, 'w') as f:
        f.write('type,x,y,z,rx,ry,rz\n')
        for move in moves:
            f.write(
                f"{move['type']},{move['x']:.3f},{move['y']:.3f},{move['z']:.3f},"
                f"{move['rx']:.3f},{move['ry']:.3f},{move['rz']:.3f}\n"
            )
    
    print(f"✓ Đã trích xuất thành công {len(moves)} điểm tọa độ ra file {csv_output}")
    print(f"  Số điểm nghiêng RX != 0: {sum(1 for m in moves if abs(m['rx']) > 0.01)}")
    print(f"  Số điểm nghiêng RY != 0: {sum(1 for m in moves if abs(m['ry']) > 0.01)}")
    
    # Preview
    print("\n10 lệnh đầu tiên:")
    for i, m in enumerate(moves[:10]):
        print(f"  {m['type']} X={m['x']:.2f} Y={m['y']:.2f} Z={m['z']:.2f} "
              f"RX={m['rx']:.1f} RY={m['ry']:.1f} RZ={m['rz']:.1f}")

if __name__ == '__main__':
    # Đổi tên file ở đây thành file G-code bạn vừa xuất ra nhé
    gcode_file = '../../gcode_samples/model_enhanced.gcode' 
    csv_output = '/tmp/nonplanarnew_coords.csv'
    
    export_gcode_to_csv(gcode_file, csv_output)