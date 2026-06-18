<div align="center">

<h1>🤖 RB_6axis_printer3D</h1>

<p align="center">
  <strong>Non-Planar FDM 3D Printing with Doosan A0509 6-DOF Robot Arm</strong><br>
  <em>ROS2 · Python · Non-Planar Slicing · Intelligent J6 Cable Management</em>
</p>

<p align="center">
  <a href="https://www.ros.org/"><img src="https://img.shields.io/badge/ROS2-Humble-blue?logo=ros&logoColor=white" alt="ROS2 Humble"/></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.8%2B-3776AB?logo=python&logoColor=white" alt="Python 3.8+"/></a>
  <img src="https://img.shields.io/badge/License-MIT-green.svg" alt="MIT License"/>
  <img src="https://img.shields.io/badge/Status-Active%20Development-brightgreen" alt="Status"/>
  <img src="https://img.shields.io/badge/Robot-Doosan%20A0509-orange" alt="Doosan A0509"/>
  <img src="https://img.shields.io/badge/Slicer-Cura%20Compatible-blueviolet" alt="Cura"/>
</p>

<p align="center">
  <a href="#-overview">Overview</a> •
  <a href="#-features">Features</a> •
  <a href="#-installation">Installation</a> •
  <a href="#-quick-start">Quick Start</a> •
  <a href="#-architecture">Architecture</a> •
  <a href="#-usage">Usage</a> •
  <a href="#-configuration">Configuration</a> •
  <a href="#-troubleshooting">Troubleshooting</a>
</p>

---

</div>

## 📖 Overview

**RB_6axis_printer3D** is a **ROS2-based post-processing pipeline** that converts standard Cura-sliced G-code into full 6-DOF motion instructions for the **Doosan A0509 collaborative robot arm**, enabling **non-planar FDM 3D printing**.

Unlike traditional 3-axis 3D printers, this system tilts the print head to follow the curvature of the model's surface, resulting in dramatically improved print quality and new geometric possibilities.

```
┌──────────────┐     ┌────────────────────┐     ┌─────────────────────────┐
│  Cura Slicer │────▶│  Post-Processor    │────▶│  Doosan A0509 Robot     │
│  + STL Model │     │  (offline)         │     │  (via ROS2 at runtime)  │
│              │     │  • Surface Analyze │     │                         │
│  .gcode      │     │  • Orient Mapping  │     │  Non-Planar FDM Print   │
│  .stl        │     │  • J6 Unwinding    │     │  ✅ Running             │
└──────────────┘     └────────────────────┘     └─────────────────────────┘
```

---

## ✨ Features

| Feature | Description |
|---|---|
| 🏔️ **Non-Planar Printing** | Tilts print head up to ±45° to follow curved surfaces |
| 🔄 **J6 Auto-Unwind** | Prevents cable damage via intelligent wrist rotation management |
| 📐 **Surface Analysis** | Ray-cast STL mesh to compute precise surface normals at each point |
| 🎮 **RViz Simulation** | Full robot motion preview before committing to real hardware |
| ⚙️ **YAML Configuration** | All robot & printer parameters externally configurable |
| 🧪 **Unit Test Suite** | 15+ tests covering parsing, orientation, and unwinding logic |
| 📡 **ROS2 Native** | Built on ROS2 Humble with full `dsr_msgs2` integration |

---

## 🏗️ Architecture

### System Pipeline

```
                         ┌─────────────────────────────────────┐
                         │        OFFLINE POST-PROCESSING        │
  ┌───────────┐          │                                       │
  │  .stl     │──────────▶  [1] surface_analyzer.py             │
  │  Model    │          │       STL mesh → XY height map        │
  └───────────┘          │              │                        │
                         │              ▼                        │
  ┌───────────┐          │  [2] gcode_parser.py                  │
  │  .gcode   │──────────▶       Cura G-code → Move commands    │
  │  (Cura)   │          │              │                        │
  └───────────┘          │              ▼                        │
                         │  [3] orientation_mapper.py            │
                         │       Surface normal → Rx, Ry, Rz    │
                         │       (max tilt ±45°)                 │
                         │              │                        │
                         │              ▼                        │
                         │  [4] j6_unwinder.py                   │
                         │       Track cumulative RZ rotation    │
                         │       Auto-insert UNWIND sequences    │
                         │       when |ΣRZ| > 120°              │
                         │              │                        │
                         │              ▼                        │
                         │  [5] export_coords.py                 │
                         │       Write enhanced G-code + CSV     │
                         └──────────────┬──────────────────────-─┘
                                        │
                                        ▼
                         ┌─────────────────────────────────────┐
                         │          ONLINE EXECUTION (ROS2)    │
                         │                                       │
                         │  gcode_executor.py (ROS2 Node)       │
                         │    ├─ go_home() → [0,0,90,0,90,0]   │
                         │    ├─ parse enhanced G-code          │
                         │    ├─ Apply workspace offsets        │
                         │    │    X+450, Y+50, Z+50 mm        │
                         │    └─ MoveLine([x,y,z,rx,ry,rz])    │
                         │                                       │
                         │  extrusion_controller.py             │
                         │    └─ Serial control /dev/ttyUSB*    │
                         └──────────────────────────────────────┘
```

### J6 Auto-Unwind Mechanism

The Doosan A0509's J6 joint has **physical cables** running through it. Continuous rotation causes cable twisting and potential damage. This system tracks **cumulative rotation** and automatically inserts an unwind sequence when the 120° threshold is exceeded:

```
Normal print →→→→→→→→→ [ΣRZ > 120°] ──▶ UNWIND SEQUENCE
                                          1. RETRACT  (E -= 1mm)
                                          2. LIFT     (Z += 10mm)
                                          3. ROTATE   (RZ → 0°)
                                          4. LOWER    (Z back)
                                          └──▶ Resume printing
```

---

## 📁 Project Structure

```
RB_6axis_printer3D/
│
├── 📂 src/
│   ├── 📂 postprocessor/            # Offline processing pipeline
│   │   ├── postprocessor.py         # ⭐ Main entry point
│   │   ├── gcode_parser.py          # Parse Cura G-code
│   │   ├── surface_analyzer.py      # STL ray-cast height mapping
│   │   ├── orientation_mapper.py    # Surface normal → Rx, Ry, Rz
│   │   ├── j6_unwinder.py           # ⭐ J6 cable management
│   │   └── export_coords.py         # CSV export
│   │
│   ├── 📂 robot_controller/         # ROS2 runtime nodes
│   │   ├── gcode_executor.py        # Robot motion executor
│   │   └── extrusion_controller.py  # Filament drive (serial)
│   │
│   └── 📂 visualization/            # RViz utilities
│
├── 📂 config/
│   ├── robot_config.yaml            # Robot kinematics & J6 limits
│   ├── printer_config.yaml          # Extruder & hotend settings
│   └── print_simulation.rviz        # RViz visualization config
│
├── 📂 launch/
│   ├── print.launch.py              # Real robot execution
│   └── print_simulation.launch.py   # Simulation mode
│
├── 📂 test/                         # Unit test suite (15+ tests)
├── 📂 gcode_samples/                # Sample G-code files
├── 📂 stl_samples/                  # Sample STL models
├── 📂 urdf/                         # Robot URDF definitions
│
├── package.xml                      # ROS2 package config
├── requirements.txt                 # Python dependencies
├── setup.py / setup.cfg             # Python package setup
└── run_sim.sh                       # One-click simulation launcher
```

---

## ⚙️ Installation

### Prerequisites

| Requirement | Version | Notes |
|---|---|---|
| Ubuntu | 22.04 LTS | Recommended |
| ROS2 | Humble | For robot execution |
| Python | 3.8+ | |
| Doosan ROS2 Driver | Latest | `dsr_msgs2`, `dsr_robot2` |

### Step 1 — Clone the Repository

```bash
git clone https://github.com/<your-username>/RB_6axis_printer3D.git
cd RB_6axis_printer3D
```

### Step 2 — Install Python Dependencies

```bash
pip install -r requirements.txt
```

<details>
<summary>📦 Dependencies breakdown</summary>

| Package | Version | Purpose |
|---|---|---|
| `trimesh` | ≥ 3.23.0 | STL mesh loading & ray casting |
| `numpy` | ≥ 1.24.0 | Numerical computation |
| `scipy` | ≥ 1.11.0 | Spatial transforms & interpolation |
| `pyyaml` | ≥ 6.0 | Config file parsing |
| `pyserial` | ≥ 3.5 | Extruder serial communication |
| `matplotlib` | ≥ 3.7.0 | Debug height map visualization |

</details>

### Step 3 — Setup ROS2 Workspace

```bash
# Source ROS2
source /opt/ros/humble/setup.bash

# Build the package
colcon build --packages-select rb_6axis_printer3d

# Source the workspace
source install/local_setup.bash
```

### Step 4 — Verify Installation

```bash
# Test Python modules
pytest test/ -v

# Check ROS2 node availability
ros2 pkg list | grep rb_6axis
```

---

## 🚀 Quick Start

### 🖥️ Simulation Mode (No Robot Required)

```bash
# Launch full simulation in RViz
./run_sim.sh

# Or manually
ros2 launch rb_6axis_printer3d print_simulation.launch.py
```

### 🤖 Real Robot Mode (3 Terminals)

**Terminal 1 — Start Doosan Driver**

```bash
# Virtual (simulation driver)
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \
  mode:=virtual model:=a0509 host:=127.0.0.1

# Real hardware
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \
  mode:=real host:=192.168.137.100 port:=12345 \
  model:=a0509 gui:=true name:=dsr01 color:=white
```

**Terminal 2 — Run Post-Processor**

```bash
python3 src/postprocessor/postprocessor.py \
  --stl   stl_samples/Wave_BigPhase.stl \
  --gcode gcode_samples/Wave_BigPhase.gcode \
  --out   gcode_samples/transformed.gcode \
  --robot-config   config/robot_config.yaml \
  --printer-config config/printer_config.yaml
```

**Terminal 3 — Execute on Robot**

```bash
ros2 run rb_6axis_printer3d gcode_executor \
  --ros-args -p gcode_file:=gcode_samples/transformed.gcode

# Resume from specific line (after interruption)
ros2 run rb_6axis_printer3d gcode_executor \
  --ros-args -p gcode_file:=gcode_samples/transformed.gcode \
             -p start_line:=5000
```

---

## 🔧 Usage

### Post-Processor — Full Reference

```bash
python3 src/postprocessor/postprocessor.py \
  --stl            <path/to/model.stl>           # Required: STL model
  --gcode          <path/to/input.gcode>          # Required: Cura G-code input
  --out            <path/to/output.gcode>         # Required: Enhanced output
  --robot-config   <path/robot_config.yaml>       # Default: config/robot_config.yaml
  --printer-config <path/printer_config.yaml>     # Default: config/printer_config.yaml
  --start-line     <N>                            # Start from line N (default: 0)
  --debug                                         # Enable verbose output
```

### ROS2 Nodes — Parameter Reference

<details>
<summary>gcode_executor — Parameters</summary>

```bash
ros2 run rb_6axis_printer3d gcode_executor --ros-args \
  -p gcode_file:=<path/to/file.gcode> \   # G-code file to execute
  -p start_line:=0 \                      # Line to start from (resume support)
  -p speed_factor:=1.0                    # Speed multiplier (0.1–2.0)
```

</details>

<details>
<summary>extrusion_controller — Parameters</summary>

```bash
ros2 run rb_6axis_printer3d extrusion_controller --ros-args \
  -p serial_port:=/dev/ttyUSB0 \          # Serial port for extruder
  -p baud_rate:=115200                    # Serial baud rate
```

</details>

---

## ⚙️ Configuration

### `config/robot_config.yaml`

```yaml
robot:
  model: "A0509"
  tcp_offset: [0.0, 0.0, 0.05]      # Tool center point (50mm nozzle offset)
  j6_angle_limit: 120.0             # ⚠️ Unwind threshold in degrees
  travel_speed: 100.0               # Travel speed mm/s
  print_speed_default: 50.0         # Default print speed mm/s

printing:
  max_tilt_angle: 45.0              # Max Rx/Ry deviation from vertical (°)
  nonplanar_top_layers: 100000      # Number of layers with surface following
  blend_layers: 2                   # Transition zone between planar/non-planar

workspace:
  x_range: [-0.5, 0.5]             # Reachable X range (meters)
  y_range: [-0.5, 0.5]             # Reachable Y range (meters)
  z_range: [0.0,  0.6]             # Reachable Z range (meters)
  bed_height: 0.0                   # Print bed Z position
```

### `config/printer_config.yaml`

```yaml
extruder:
  diameter: 0.4                    # Nozzle diameter (mm)
  filament_diameter: 1.75          # Filament diameter (mm)
  retraction_dist: 5               # Retraction distance (mm)
  retraction_speed: 50             # Retraction speed (mm/s)
```

### Joint Configuration

| Joint | Role | Home Position | Status |
|---|---|---|---|
| J1 | Base rotation | 0° | Controlled |
| J2 | Shoulder lift | 0° | Controlled |
| J3 | Elbow | **90°** | Fixed (upright) |
| J4 | Wrist swing | 0° | Controlled |
| J5 | Wrist pitch | **90°** | Fixed (safe config) |
| J6 | Tool rotation | 0° | ⚠️ Managed (cable limit) |

---

## 🧪 Testing

```bash
# Run all unit tests
pytest test/ -v

# Run specific test module
pytest test/test_gcode_parser.py -v
pytest test/test_orientation_mapper.py -v
pytest test/test_j6_unwinder.py -v

# Run with coverage report
pytest test/ --cov=src --cov-report=html
open htmlcov/index.html
```

| Test File | Tests | What it covers |
|---|---|---|
| `test_gcode_parser.py` | 7 | G-code line parsing, edge cases |
| `test_orientation_mapper.py` | 5 | Normal vector → angle mapping |
| `test_j6_unwinder.py` | 3 | Cumulative tracking, unwind insertion |

---

## 🐛 Troubleshooting

### Post-Processor Issues

| Problem | Cause | Solution |
|---|---|---|
| `STL file not found` | Wrong path | Check file path and permissions |
| `G-code parse error at line X` | Non-Cura format | Verify G-code is from Cura only |
| Memory error with large mesh | Mesh too dense | Use mesh decimation (Blender / Meshmixer) |
| Orientation angles look wrong | Inverted normals | Check surface normal direction in STL |

### ROS2 Runtime Issues

| Problem | Cause | Solution |
|---|---|---|
| `Cannot connect to robot` | Network issue | Check IP `192.168.137.100`, ping the controller |
| J6 wraps around 360° | Unwinder disabled | Set `j6_angle_limit: 120.0` in config |
| Extrusion not working | Wrong serial port | Check with `ls /dev/ttyUSB*` |
| `dsr_msgs2` not found | Driver not built | Rebuild Doosan ROS2 driver workspace |

### Debug Tips

```bash
# Enable verbose post-processor output
python3 src/postprocessor/postprocessor.py ... --debug

# View Python module docs
python -m pydoc src.postprocessor.gcode_parser

# Monitor ROS2 topics
ros2 topic list
ros2 topic echo /dsr01/state
```

---

## 📚 Key Dependencies & References

- **[Doosan Robotics ROS2](https://github.com/doosan-robotics/doosan-robot2)** — Official Doosan A0509 ROS2 driver (`dsr_msgs2`, `dsr_robot2`)
- **[trimesh](https://trimesh.org/)** — Robust Python library for 3D mesh analysis
- **[ROS2 Humble](https://docs.ros.org/en/humble/)** — Robot Operating System 2

---

## 🤝 Contributing

Contributions are welcome! Here's how to get started:

1. **Fork** the repository
2. **Create a feature branch**: `git checkout -b feature/add-new-slicer-support`
3. **Add tests** for your changes in `test/`
4. **Ensure all tests pass**: `pytest test/ -v`
5. **Submit a Pull Request**

### Development Guidelines

- Add unit tests for all new pipeline modules
- Follow the existing module interface pattern (see `postprocessor.py`)
- Update configuration docs when adding new YAML parameters

---

## 📄 License

This project is licensed under the **MIT License** — see the [LICENSE](LICENSE) file for details.

---

## 📞 Contact & Support

- 🐛 **Bug Reports**: [Open an Issue](../../issues)
- 💡 **Feature Requests**: [Open a Discussion](../../discussions)
- 📧 **Email**: your@email.com

---

<div align="center">

**Made with ❤️ for open-source robotics and advanced manufacturing**

*If this project helped you, please consider giving it a ⭐ star!*

![Last Updated](https://img.shields.io/badge/Last%20Updated-June%202026-lightgrey)
![Version](https://img.shields.io/badge/Version-0.1.0-blue)

</div>
