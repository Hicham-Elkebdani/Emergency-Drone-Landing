<div align="center">
  <h1>🧠 System Architecture</h1>
  <p><strong>Emergency Landing System Component Flow & Interaction</strong></p>
</div>

<br>

This document explains the role of each Python module within the project and how they communicate to pilot the drone autonomously in the PX4 SITL (Software In The Loop) simulator.

---

## 📂 Core Modules

The architecture is highly modular. Data flows continuously from the downward-facing camera all the way to the drone's virtual propellers.

### 1. `main_pipeline.py` (The Orchestrator)
This is the main entry point of the software stack.
* **Role:** It initializes all modules, establishes the UDP camera stream, connects to the PX4 flight controller via MAVLink, and runs the **Main Control Loop** at 5 Hz (5 times per second).
* **Execution:** During each cycle, it grabs a camera frame, passes it to the AI for inference, retrieves the target trajectory, and sends the computed velocity vector to the drone.

### 2. `decision_module.py` (The AI Engine)
The computer vision and artificial intelligence module.
* **Role:** It receives a raw BGR image frame and passes it through the optimized ONNX neural network (`DeepLabV3+`) to generate a semantic segmentation mask (identifying safe zones like grass).
* **Logic:** It utilizes OpenCV (`cv2.distanceTransform`) combined with an Exponential Moving Average (EMA) and Center Gravity Bias to find the absolute safest landing coordinate, returning a `LandingPoint` object.

### 3. `guidance_controller.py` (The Navigator)
The geometric and kinetic calculation module.
* **Role:** It translates 2D pixel coordinates into 3D metric distances. By utilizing the camera's FOV and the drone's current altitude (from telemetry), it calculates how many meters away the safe zone is on the physical ground.
* **Logic:** It applies Proportional-Derivative (PD) control limits to prevent aggressive maneuvers, outputting a precise distance and heading angle.

### 4. `flight_state_machine.py` (The Tactical Brain)
The Finite State Machine (FSM) that dictates the drone's behavior.
* **Role:** Based on the AI's confidence and the navigator's distance, it transitions between flight states:
  * 🔍 **`SEARCHING`**: Explores the environment if no safe zone is detected.
  * 🎯 **`GUIDING`**: Flies horizontally towards the center of the safe zone.
  * ⬇️ **`LANDING`**: Descends vertically when the target is perfectly centered.
  * ⚠️ **`ABORT`**: Reverts to `GUIDING` if wind or noise pushes the safe zone out of the camera's center.
* **Output:** Generates the final mathematically safe velocity vector (`vx, vy, vz, yaw`).

### 5. `flight_controller.py` (The Safety Enforcer)
The module that acts as the final safety layer before commands are sent to the drone.
* **Role:** It takes the raw velocity vectors requested by the State Machine and ensures they do not exceed the drone's physical limits or cause sudden jerks.
* **Logic:** It applies absolute speed clamping (e.g., capping horizontal speed at 2.0 m/s and vertical descent at 1.0 m/s) and smooths out the acceleration, ensuring the generated MAVLink commands are perfectly safe for the flight controller to execute.

---

## 📡 PX4 SITL Communication Architecture

Your Python script does not communicate directly with the Gazebo 3D world. Instead, it communicates with **PX4**, the virtual autopilot.

Communication is handled via **two parallel UDP networks**:

### 📷 1. Video Stream (UDP Port 5600)
Gazebo simulates the Typhoon H480's downward-facing camera and broadcasts the live video feed over the local network via UDP port 5600. The Python code uses `GStreamer` and `OpenCV` to intercept this stream with zero latency.

### 🚁 2. MAVLink Flight Commands (UDP Port 14540)
This is the core control link. The pipeline uses `pymavlink` to establish a bidirectional connection with PX4.

```mermaid
sequenceDiagram
    participant P as Python Pipeline
    participant PX4 as PX4 Autopilot
    participant G as Gazebo 3D World

    loop 5 Hz
        PX4-->>P: Telemetry (Altitude, Heading, Position)
        P->>P: AI Inference & State Machine
        P->>PX4: OFFBOARD Mode Heartbeat
        P->>PX4: SET_POSITION_TARGET_LOCAL_NED (vx, vy, vz)
        PX4->>PX4: PID Motor Mixing
        PX4->>G: Rotor RPM Signals
        G-->>PX4: Simulated Physics Updates
    end
```

#### The MAVLink Workflow:
1. **Telemetry (Drone → Python):** A background thread continuously listens to `LOCAL_POSITION_NED` and `ATTITUDE` messages to update the drone's state.
2. **OFFBOARD Control (Python → Drone):** The script commands PX4 to enter `OFFBOARD` mode, overriding manual RC control and granting the companion computer full authority.
3. **Velocity Setpoints (Python → Drone):** 5 times per second, the pipeline sends a `SET_POSITION_TARGET_LOCAL_NED` message containing the exact velocity calculated by the State Machine.
4. **Physical Actuation (PX4 → Gazebo):** PX4 receives the velocity setpoint, calculates the required rotor RPMs using its internal PID controllers, and sends these signals to Gazebo to simulate the physical movement.
