<div align="center">
  <h1>🚁 Autonomous Drone Emergency Landing System</h1>
  <p><strong>AI-Powered Vision-Based Landing for PX4 Autopilots</strong></p>

  [![Python](https://img.shields.io/badge/Python-3.8%2B-blue.svg)](https://www.python.org/)
  [![PX4](https://img.shields.io/badge/PX4-Autopilot-1A2B3C.svg)](https://px4.io/)
  [![ONNX](https://img.shields.io/badge/ONNX-Runtime-005C97.svg)](https://onnxruntime.ai/)
  [![OpenCV](https://img.shields.io/badge/OpenCV-Vision-5C3EE8.svg)](https://opencv.org/)
</div>

<br>

## 🌟 Overview

The **Autonomous Emergency Landing System** is a robust software stack designed to save drones during critical failures. When an emergency is triggered, the drone uses a downward-facing camera and a **DeepLabV3+ Neural Network** (via ONNX) to find a safe landing zone in real-time (e.g., grass, clear fields). 

The system completely bypasses GPS and relies entirely on **visual servoing**, sending precise `SET_POSITION_TARGET_LOCAL_NED` velocity commands to the PX4 flight controller via MAVLink until the drone safely touches the ground.

### ✨ Key Features
* **AI Vision (DeepLabV3+)**: Real-time semantic segmentation optimized for Edge devices (Raspberry Pi 4).
* **Smart Decision Engine**: Uses OpenCV Distance Transforms and Connected Components to find the absolute safest center of the largest clear zone.
* **EMA Stabilization**: An Exponential Moving Average filter prevents the drone from chasing "ghosts" caused by AI noise or gimbal pitch/roll.
* **Gimbal Nadir Lock**: Automatically points the camera 90 degrees downward for perfect geometric projection.
* **Visual Descent Logic**: Descends dynamically based on normalized pixel error (`dist_norm < 0.20`), making landing immune to altitude calculation errors.

---

## 🏗️ System Architecture

The pipeline runs at a targeted **5 to 10 Hz** on an edge computer (like a Raspberry Pi 4) connected to the Pixhawk flight controller via telemetry.

```mermaid
graph TD
    A[Camera / UDP Stream] -->|BGR Frame| B(Decision Module)
    B -->|DeepLabV3+ ONNX| C{Safe Zone Mask}
    C -->|Distance Transform| D[Landing Point Extraction]
    D -->|Target px, py| E(Guidance Controller)
    E -->|dx, dy, heading| F{Flight State Machine}
    F -->|SEARCHING| G(MAVLink Interface)
    F -->|GUIDING| G
    F -->|LANDING| G
    G -->|Velocity Commands| H[PX4 Flight Controller]
```

---

## 📂 Project Structure

```text
├── src/
│   ├── main_pipeline.py          # Main entry point and orchestrator
│   ├── decision_module.py        # ONNX AI Inference & safe zone processing
│   ├── guidance_controller.py    # Pixel-to-Metric geometric calculations
│   ├── flight_state_machine.py   # State transitions & safety aborts
│   └── flight_controller.py      # Safety constraints and PID bounds
├── docs/                         # Additional documentation
├── outputs_optimized/            # Contains ONNX models (e.g., INT8 / FP32)
├── requirements.txt              # Python dependencies
└── README.md                     # This file
```

---

## 🚀 Getting Started

### 1. Prerequisites
* **OS:** Ubuntu 20.04/22.04 or Windows (via WSL2).
* **Python:** 3.8 or higher.
* **PX4 SITL** (Gazebo Classic) for simulation.
* **QGroundControl** (Optional, for monitoring).

### 2. Installation
Clone the repository and install dependencies:
```bash
git clone https://github.com/your-username/Emergency-Drone-Landing.git
cd Emergency-Drone-Landing
pip install -r requirements.txt
```

### 3. WSL2 Windows Setup Guide (Complete Simulation Environment)
If you are running this project on Windows using WSL2 (Ubuntu), you need to set up PX4, Gazebo, and route the MAVLink traffic back to Windows for QGroundControl.

**Step A: Install PX4 and Gazebo Classic in WSL2**
```bash
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
bash ./Tools/setup/ubuntu.sh
# Restart your WSL terminal after the script finishes
```

**Step B: Install MAVProxy**
MAVProxy is required to bridge the network between WSL2 (Linux) and your Windows host.
```bash
sudo apt-get update
sudo apt-get install python3-pip
pip install MAVProxy
```

**Step C: Install Python Dependencies (in WSL2)**
Before running the AI pipeline, you must install its required Python libraries inside WSL2.
```bash
cd /path/to/Emergency-Drone-Landing
pip install -r requirements.txt
```

**Step D: Launch the Simulation**
You will need 3 separate terminal tabs in WSL2:

*Terminal 1: Start Gazebo (PX4 SITL)*
```bash
cd /path/to/PX4-Autopilot
PX4_SITL_WORLD=baylands make px4_sitl gazebo-classic_typhoon_h480
```

*Terminal 2: MAVProxy Bridge (Route to Windows QGroundControl)*
Find your Windows host IP and bridge the MAVLink UDP traffic:
```bash
WINDOWS_IP=$(ip route show default | awk '{print $3}')
mavproxy.py --master=udp:127.0.0.1:14550 --out=udp:$WINDOWS_IP:14550
```
> *Open QGroundControl on Windows, it will automatically connect!*

*Terminal 3: Run the AI Pipeline*
```bash
cd /path/to/Emergency-Drone-Landing
python src/main_pipeline.py --udp --mavlink
```
> *Note: `--udp` tells the script to intercept the Gazebo GStreamer video feed (port 5600). `--mavlink` connects to PX4 on `127.0.0.1:14540`.*

---

## ⚙️ Flight States Explained

1. **`SEARCHING`**: The drone spins slowly on its Z-axis (Yaw) to scan the environment until the AI detects a zone with a high safety confidence.
2. **`GUIDING`**: The drone calculates a velocity vector to align the safe zone perfectly in the center of the camera frame.
3. **`LANDING`**: Once the target is perfectly centered (`dist_norm < 0.20`), the drone begins a vertical descent at `0.8 m/s`. 
   * *Safety Abort:* If wind or AI noise pushes the safe zone out of the camera's center (`dist_norm > 0.60`), the FSM instantly aborts the descent, reverts to `GUIDING` to re-center, and resumes landing. This creates a highly safe "staircase" descent.

---

## 🛠️ Hardware Deployment (Raspberry Pi 4)

When moving from simulation to a real drone:
1. Connect the Pi 4 to the Pixhawk `TELEM2` port via a UART-to-USB FTDI cable.
2. Plug in a USB Webcam pointing straight down.
3. Run the pipeline targeting the serial port:
```bash
python src/main_pipeline.py --camera --mavlink --mavlink-addr serial:/dev/ttyUSB0:57600
```

## 📝 License
This project is licensed under the MIT License.
