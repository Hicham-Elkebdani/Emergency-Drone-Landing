<div align="center">
  <h1>🛸 Complete Installation Guide (Windows WSL2)</h1>
  <p><strong>Drone Emergency Landing Pipeline - Gazebo SITL Environment</strong></p>
</div>

<br>

> [!IMPORTANT]
> **PX4 and Gazebo do not run natively on Windows.**
> You must use **WSL2** (Windows Subsystem for Linux), which is integrated into Windows 10/11. The entire AI Pipeline will run inside this Linux environment.

---

## 🗂️ Step Overview

1. Enable WSL2 (Linux on Windows)
2. Install PX4 SITL + Gazebo (in WSL2)
3. Install Python & Dependencies (in WSL2)
4. Install QGroundControl (Windows)
5. Setup MAVProxy Bridge (WSL2)
6. Final System Test

---

## STEP 1 — WSL2 (Windows Subsystem for Linux)

### 1a. Enable WSL2
Open PowerShell as **Administrator** on your Windows PC and run:
```powershell
wsl --install
```
> *Restart your PC if prompted.*

### 1b. Install Ubuntu 22.04
```powershell
wsl --install -d Ubuntu-22.04
```
> *Follow the prompts to create a Linux username and password.*

---

## STEP 2 — PX4 SITL & Gazebo (Inside WSL2)

Open your **Ubuntu** terminal from the Windows Start Menu.

### 2a. Update Ubuntu & Install Core Dependencies
```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y git curl python3-pip python3-dev
```

### 2b. Clone PX4 (Takes 10-20 mins)
```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
```

### 2c. Run PX4 Setup Script
```bash
bash ./Tools/setup/ubuntu.sh
```
> *Answer **Yes** to all prompts. Restart your Ubuntu terminal afterward.*

### 2d. Compile Gazebo
```bash
cd ~/PX4-Autopilot
make px4_sitl gazebo-classic_typhoon_h480
```
> [!NOTE]
> If Gazebo fails to open a graphical window on Windows, you must install an X11 server like **VcXsrv** (https://sourceforge.net/projects/vcxsrv/). Launch it with "Disable access control" checked.

---

## STEP 3 — Python & AI Dependencies (Inside WSL2)

Because the AI Pipeline intercepts the GStreamer video feed from Gazebo, it must run **inside WSL2 (Linux)**, not on Windows.

In your Ubuntu terminal, navigate to the project directory and install the required modules:

```bash
cd /mnt/c/Users/"hp elitebbok 840"/Downloads/Emergency-Drone-Landing
pip3 install -r requirements.txt
```

Verify the packages:
```bash
python3 -c "import cv2, numpy, onnxruntime, pymavlink; print('All AI modules installed successfully in WSL2')"
```

---

## STEP 4 — QGroundControl (Windows Native)

1. Download the Windows installer from 👉 https://docs.qgroundcontrol.com
2. Install with default settings and launch the app.
3. It will automatically listen for MAVLink traffic on UDP port `14550`.

---

## STEP 5 — MAVProxy (Inside WSL2)

MAVProxy acts as our network bridge to route traffic from WSL2 to Windows.

In your Ubuntu terminal:
```bash
sudo pip3 install MAVProxy
```

---

## STEP 6 — Launching the Full System

You are now ready to run the system. You will need **3 WSL2 Terminals** running simultaneously.

### Terminal 1: Launch Simulator
```bash
cd ~/PX4-Autopilot
PX4_SITL_WORLD=baylands make px4_sitl gazebo-classic_typhoon_h480
```

### Terminal 2: MAVProxy Bridge
Find your Windows Host IP and bridge the MAVLink traffic:
```bash
WINDOWS_IP=$(ip route show default | awk '{print $3}')
mavproxy.py --master=udp:127.0.0.1:14550 --out=udp:$WINDOWS_IP:14550
```
> *QGroundControl on Windows should immediately announce "Connected".*

### Terminal 3: Launch AI Pipeline
Run the main script:
```bash
cd /mnt/c/Users/"hp elitebbok 840"/Downloads/Emergency-Drone-Landing
python3 src/main_pipeline.py --udp --mavlink
```

---

> [!TIP]
> **Simulation Troubleshooting:** 
> If the Python script cannot connect to PX4, ensure no firewall is blocking UDP port 14540 on WSL2.
