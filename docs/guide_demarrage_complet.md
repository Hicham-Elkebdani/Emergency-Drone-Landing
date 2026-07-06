<div align="center">
  <h1>🚀 Simulation Quick Start Guide</h1>
  <p><strong>Cheat Sheet for running the Gazebo SITL Pipeline</strong></p>
</div>

<br>

This is a concise reference guide to launch the complete simulation environment using Windows and WSL2.

> [!IMPORTANT]
> You must open **3 separate Ubuntu (WSL2) terminals** for this workflow.

---

### 🟢 TERMINAL 1: Launch Gazebo SITL
Always navigate to your PX4 directory first:
```bash
cd ~/PX4-Autopilot
```

Choose **ONE** of the following worlds to test the AI. (Note: We use the `typhoon_h480` model because it includes a downward-facing camera gimbal).

*   **Empty World (Default):**
    ```bash
    make px4_sitl gazebo-classic_typhoon_h480
    ```
*   **Baylands Park (Water & Roads):**
    ```bash
    PX4_SITL_WORLD=baylands make px4_sitl gazebo-classic_typhoon_h480
    ```
*   **KSQL Airport Runway:**
    ```bash
    PX4_SITL_WORLD=ksql_airport make px4_sitl gazebo-classic_typhoon_h480
    ```

---

### 🔵 TERMINAL 2: MAVProxy Network Bridge
To connect the WSL2 drone to QGroundControl running natively on Windows, you must bridge the UDP traffic. Copy and paste this exact block:

```bash
WINDOWS_IP=$(ip route show default | awk '{print $3}')
mavproxy.py --master=udp:127.0.0.1:14550 --out=udp:$WINDOWS_IP:14550
```
> [!TIP]
> Once this command is running, open **QGroundControl** on your Windows PC. It will connect to the drone automatically!

---

### 🎮 QGroundControl (Windows) - Pre-flight
Before triggering the autonomous AI landing, position the drone manually in the simulated world:
1. In QGroundControl, click **Takeoff**, set the altitude to **30m**, and slide to confirm.
2. Click anywhere on the map, then select **Go to Location**.
3. Watch the drone move in the Gazebo window. Once it is hovering over your desired test area, proceed to the final step.

---

### 🔴 TERMINAL 3: Launch the AI Pipeline
Once the drone is hovering, launch the AI Brain to take control and execute the emergency landing.

Navigate to your project directory and run the pipeline:
```bash
cd "/mnt/c/Users/hp elitebbok 840/Downloads/Emergency-Drone-Landing"
python3 src/main_pipeline.py --udp --mavlink
```

> **✅ Success!** You will see the AI take over (`OFFBOARD` mode enabled), locate a safe zone, and automatically land the drone.
