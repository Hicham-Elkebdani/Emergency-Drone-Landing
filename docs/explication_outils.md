<div align="center">
  <h1>🛸 Toolchain Explanation</h1>
  <p><strong>A Deep Dive into the Software Stack and Interactions</strong></p>
</div>

<br>

## 🎯 The Global Objective

The goal of this project is to test an **Autonomous Emergency Landing System** for drones.  
Your Python pipeline must:
1. Analyze a live camera feed.
2. Identify a safe landing zone using AI.
3. Guide the drone precisely toward this zone.
4. Send MAVLink flight commands to land safely.

Since testing experimental code on real hardware is dangerous, we use a **Simulator** (Gazebo + PX4) that mimics real-world drone physics and provides simulated camera feeds to the Python pipeline.

---

## 🗺️ System Overview

```mermaid
graph TD
    subgraph Windows PC
        A[Python Pipeline]
        QGC[QGroundControl]
    end

    subgraph WSL2 Ubuntu Environment
        PX4[PX4 Autopilot SITL]
        G[Gazebo 3D World]
        MAV[MAVProxy]
    end

    A <-->|MAVLink UDP 14540| PX4
    PX4 <-->|Simulated Physics| G
    MAV <-->|MAVLink Bridge| PX4
    MAV <-->|MAVLink UDP 14550| QGC
```

---

## 🔧 Component Breakdown

### 1. 🐍 Python Ecosystem
**What it is:** The programming language driving the AI and logic.
**Key Packages:**
- `opencv-python`: Reads and processes GStreamer camera frames.
- `numpy`: Handles matrix math and geometric projections.
- `onnxruntime`: Runs the `DeepLabV3+` neural network efficiently on the CPU.
- `pymavlink`: Packages and sends binary MAVLink flight commands.

---

### 2. 🪟 WSL2 (Windows Subsystem for Linux)
**What it is:** A lightweight Linux kernel running inside Windows.
**Why we need it:**
- PX4 Autopilot and Gazebo Classic are built natively for Linux.
- WSL2 allows you to run these complex robotics frameworks directly on your Windows machine without dual-booting.

---

### 3. ✈️ PX4 SITL (Software In The Loop)
**What it is:** The virtual autopilot.
**Why we need it:**
- PX4 is the actual industry-standard flight controller software used in enterprise drones.
- In SITL mode, it runs on your PC instead of a Pixhawk microcontroller.
- It receives high-level commands (e.g., "Fly North at 2 m/s") and translates them into low-level rotor RPMs.

---

### 4. 🌍 Gazebo
**What it is:** A 3D physics simulator.
**Why we need it:**
- Creates a virtual world (terrain, wind, lighting, buildings).
- Simulates drone aerodynamics, gravity, and collisions.
- Provides a simulated downward-facing camera (GStreamer UDP feed) that exactly matches real-world optics.

---

### 5. 📡 MAVLink Protocol
**What it is:** The communication standard for drones.
**Why we need it:**
- MAVLink is the "language" your Python code uses to talk to PX4.
- Your code sends velocity commands (`SET_POSITION_TARGET_LOCAL_NED`) via UDP.
- PX4 replies with telemetry (altitude, battery, GPS) via UDP.

**Key UDP Ports:**
- `14550` → Used by QGroundControl to monitor the drone.
- `14540` → Used by your Python Pipeline (Companion Computer) to command the drone.

---

### 6. 🗺️ QGroundControl
**What it is:** A Ground Control Station UI.
**Why we need it:**
- Allows you to see the simulated drone on a map in real-time.
- Provides manual overrides (Takeoff, Go To Location, Arm/Disarm).

---

### 7. 🛠️ MAVProxy
**What it is:** A command-line Ground Control Station.
**Why we need it:**
- We use it primarily as a network bridge to route MAVLink packets from the WSL2 subnet to the Windows Host subnet, allowing QGroundControl on Windows to see the drone inside WSL2.

---

> [!NOTE]
> **Summary:**
> - Python Code = The Brain 🧠
> - PX4 = The Autopilot ✈️
> - Gazebo = The Physical World 🌍
> - MAVLink = The Language 📡
> - WSL2 = The Environment 🐧
> - QGroundControl = The Dashboard 👁️
