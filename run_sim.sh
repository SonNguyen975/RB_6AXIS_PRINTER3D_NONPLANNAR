#!/bin/bash
# run_sim.sh — Chạy mô phỏng in 3D nhanh
# Cách dùng:
#   ./run_sim.sh                          ← dùng file mặc định
#   ./run_sim.sh enhanced.gcode           ← dùng file khác
#   ./run_sim.sh enhanced.gcode 0.3       ← tốc độ 30%

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_GCODE="$SCRIPT_DIR/gcode_samples/enhanced.gcode"

GCODE="${1:-$DEFAULT_GCODE}"
SPEED="${2:-0.5}"

source ~/ros2_ws/install/setup.bash

echo "========================================"
echo " RB 6-Axis Printer Simulation"  
echo "  G-code: $GCODE"
echo "  Speed : ${SPEED} ($(echo "$SPEED * 100" | bc -l | cut -d. -f1)%)"
echo "========================================"

ros2 run rb_6axis_printer3d gcode_executor \
    --ros-args \
    -p gcode_file:="$GCODE" \
    -p dry_run:=true \
    -p robot_speed_factor:="$SPEED"
