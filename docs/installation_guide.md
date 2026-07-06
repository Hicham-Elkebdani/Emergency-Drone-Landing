# 🛸 Guide d'installation complet — Windows
## Drone Emergency Landing Pipeline (Test SITL + Gazebo)

---

## 🗂️ Vue d'ensemble des étapes

```
ÉTAPE 1 → Python 3.10+
ÉTAPE 2 → Packages Python (pip)
ÉTAPE 3 → WSL2 (Linux dans Windows)
ÉTAPE 4 → PX4 SITL + Gazebo (dans WSL2)
ÉTAPE 5 → QGroundControl (Windows natif)
ÉTAPE 6 → MAVProxy (dans WSL2)
ÉTAPE 7 → Ton modèle ONNX
ÉTAPE 8 → Test mode MOCK (sans matériel)
ÉTAPE 9 → Test complet SITL + Gazebo
```

> [!IMPORTANT]
> **PX4 + Gazebo ne fonctionne pas nativement sur Windows.**
> Il faut obligatoirement **WSL2** (sous-système Linux). C'est gratuit et intégré à Windows 10/11.

---

## ÉTAPE 1 — Python 3.10 ou 3.11

### Télécharger
👉 https://www.python.org/downloads/

- Choisir **Python 3.11.x** (recommandé)
- Cocher **"Add Python to PATH"** ✅ avant d'installer

### Vérifier l'installation
```powershell
python --version
# Doit afficher : Python 3.11.x

pip --version
# Doit afficher : pip 24.x
```

---

## ÉTAPE 2 — Packages Python (sur Windows, dans PowerShell)

Ouvre **PowerShell** et tape ces commandes une par une :

### 2a. Packages de base (obligatoires pour le mode mock)
```powershell
pip install opencv-python-headless numpy onnxruntime
```

### 2b. Packages MAVLink (obligatoires pour connexion PX4)
```powershell
pip install pymavlink mavsdk
```

### 2c. Vérification
```powershell
python -c "import cv2, numpy, onnxruntime, pymavlink; print('OK tout installé')"
```

> [!TIP]
> Si tu as une erreur `Microsoft Visual C++ required`, installe d'abord :
> 👉 https://aka.ms/vs/17/release/vc_redist.x64.exe

---

## ÉTAPE 3 — WSL2 (Windows Subsystem for Linux)

> Nécessaire pour faire tourner PX4 + Gazebo.

### 3a. Activer WSL2 (PowerShell en Administrateur)
```powershell
wsl --install
```
→ Redémarre le PC si demandé.

### 3b. Installer Ubuntu 22.04
```powershell
wsl --install -d Ubuntu-22.04
```
→ Crée un nom d'utilisateur Linux + mot de passe quand demandé.

### 3c. Vérifier WSL2
```powershell
wsl --list --verbose
# Doit afficher Ubuntu-22.04 avec VERSION 2
```

---

## ÉTAPE 4 — PX4 SITL + Gazebo (dans WSL2 Ubuntu)

Lance **Ubuntu** depuis le menu Démarrer, puis tape dans le terminal Ubuntu :

### 4a. Installer les dépendances Ubuntu
```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y git curl python3-pip python3-dev
```

### 4b. Cloner PX4 (⚠️ prend 10-20 min selon connexion)
```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
```

### 4c. Installer les outils PX4 automatiquement
```bash
bash ./Tools/setup/ubuntu.sh
```
→ Répondre **Yes** à tout. Redémarre le terminal Ubuntu après.

### 4d. Compiler et lancer Gazebo (1ère fois = 15-30 min)
```bash
cd ~/PX4-Autopilot
make px4_sitl gazebo-classic_iris
```
→ Une fenêtre **Gazebo** s'ouvre avec un drone quadrotor (iris).

> [!NOTE]
> Si Gazebo ne s'affiche pas sur Windows, installe **VcXsrv** (serveur X11) :
> 👉 https://sourceforge.net/projects/vcxsrv/
> Lance-le avec "Disable access control" coché, puis dans Ubuntu ajoute :
> ```bash
> export DISPLAY=$(cat /etc/resolv.conf | grep nameserver | awk '{print $2}'):0
> ```

---

## ÉTAPE 5 — QGroundControl (Windows natif)

### Télécharger
👉 https://docs.qgroundcontrol.com/master/en/getting_started/download_and_install.html

- Télécharger **QGroundControl-installer.exe**
- Lancer l'installateur, tout par défaut

### Utilisation
- Lance QGroundControl
- Il se connecte automatiquement à PX4 SITL sur **UDP 14550**
- Tu verras le drone virtuel sur la carte

---

## ÉTAPE 6 — MAVProxy (dans WSL2 Ubuntu)

MAVProxy permet d'armer le drone et de donner les commandes de décollage.

```bash
pip3 install MAVProxy
```

### Vérification
```bash
mavproxy.py --version
```

---

## ÉTAPE 7 — Modèle ONNX

Ton pipeline cherche le fichier :
```
c:\Users\hp elitebbok 840\Downloads\files (1)\outputs_optimized\model_optimized_int8.onnx
```

### Si tu n'as pas encore le modèle exporté :
Le pipeline passe **automatiquement en mode MOCK** (simulation sans ONNX).  
Tu peux tester tout le reste sans ce fichier. ✅

### Si tu as le modèle :
Crée le dossier et place le fichier :
```powershell
mkdir "c:\Users\hp elitebbok 840\Downloads\files (1)\outputs_optimized"
# Copier ton fichier .onnx dedans
```

---

## ÉTAPE 8 — Test MODE MOCK (sans rien de plus)

> ✅ **Tu peux faire ce test maintenant, dès l'étape 2 terminée.**

Dans PowerShell, va dans ton dossier projet :
```powershell
cd "c:\Users\hp elitebbok 840\Downloads\files (1)"
python main_pipeline.py --cycles 30
```

**Résultat attendu :**
```
DRONE EMERGENCY LANDING SYSTEM — Init
[Camera] Mode MOCK — images synthétiques
[MAVLink] Mode MOCK
[MockDecisionModule] Actif (sans ONNX)
[Pipeline] Tous les modules initialisés — prêt

BOUCLE PRINCIPALE  (5 Hz, max=30 cycles)
[Cycle 001] Alt=10.0m  FSM=SEARCHING
  Decision  : SAFE_FOUND  safe=XX.X%  infer=45ms
  ...
```

---

## ÉTAPE 9 — Test complet PX4 SITL + Gazebo

> Nécessite les étapes 3, 4, 5, 6 terminées.

### Terminal 1 — WSL2 Ubuntu : lancer Gazebo
```bash
cd ~/PX4-Autopilot
make px4_sitl gazebo-classic_iris
```

### Terminal 2 — WSL2 Ubuntu : armer le drone
```bash
mavproxy.py --master=udp:127.0.0.1:14550
```
Puis dans MAVProxy, taper :
```
mode guided
arm throttle
takeoff 10
```

### Terminal 3 — PowerShell Windows : lancer le pipeline
```powershell
cd "c:\Users\hp elitebbok 840\Downloads\files (1)"
python main_pipeline.py --model outputs_optimized/model_optimized_int8.onnx --camera --mavlink
```

> [!WARNING]
> **Port UDP entre WSL2 et Windows :** Si la connexion MAVLink échoue,
> il faut rediriger le port UDP depuis WSL2 vers Windows.
> Dans PowerShell (Administrateur) :
> ```powershell
> netsh interface portproxy add v4tov4 listenport=14540 listenaddress=127.0.0.1 connectport=14540 connectaddress=(wsl hostname -I)
> ```

---

## 📦 Récapitulatif de tout ce qu'il faut télécharger

| # | Logiciel | Lien | Obligatoire |
|---|----------|------|-------------|
| 1 | **Python 3.11** | https://python.org/downloads | ✅ Oui |
| 2 | **pip packages** (opencv, numpy, onnxruntime, pymavlink, mavsdk) | via `pip install` | ✅ Oui |
| 3 | **WSL2 + Ubuntu 22.04** | `wsl --install` (intégré Windows) | ✅ Pour SITL |
| 4 | **PX4-Autopilot** (git clone) | https://github.com/PX4/PX4-Autopilot | ✅ Pour SITL |
| 5 | **QGroundControl** | https://qgroundcontrol.com | ✅ Pour visualiser |
| 6 | **MAVProxy** | via `pip3 install MAVProxy` (WSL2) | ✅ Pour SITL |
| 7 | **VcXsrv** (affichage Gazebo sur Windows) | https://sourceforge.net/projects/vcxsrv/ | ⚠️ Si Gazebo ne s'affiche pas |
| 8 | **VC++ Redistributable** | https://aka.ms/vs/17/release/vc_redist.x64.exe | ⚠️ Si erreur pip |

---

## ⏱️ Temps estimé d'installation

| Étape | Durée estimée |
|-------|---------------|
| Python + pip packages | ~5 min |
| WSL2 + Ubuntu | ~10 min |
| PX4 clone + dépendances | ~20-30 min |
| 1ère compilation Gazebo | ~20-30 min |
| QGroundControl | ~5 min |
| **Total** | **~1h à 1h30** |

---

> [!TIP]
> **Commence par l'étape 8 (mode mock)** pour valider que ton code Python fonctionne,
> pendant que PX4/Gazebo se compile en arrière-plan !
