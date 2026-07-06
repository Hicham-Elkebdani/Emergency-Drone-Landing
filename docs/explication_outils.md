# 🛸 Explication complète — Chaque outil et son rôle

---

## 🎯 L'objectif global

Tu veux tester un **système d'atterrissage d'urgence automatique** pour drone.  
Ton code Python (les 4 fichiers) doit :
1. Analyser une image de caméra
2. Trouver une zone sûre pour atterrir
3. Guider le drone vers cette zone
4. Envoyer des commandes de vol au drone

Le problème : **tu n'as pas de vrai drone**. Alors on utilise un **simulateur** (Gazebo + PX4) qui fait croire à ton code qu'il y a un vrai drone.

---

## 🗺️ Vue d'ensemble — Qui parle à qui ?

```
┌─────────────────────────────────────────────────────────┐
│                    TON PC WINDOWS                        │
│                                                          │
│  ┌──────────────────┐         ┌────────────────────┐    │
│  │   ton code       │◄───────►│  QGroundControl    │    │
│  │   Python         │ MAVLink │  (visualiser le    │    │
│  │  main_pipeline   │  UDP    │   drone sur carte) │    │
│  └────────┬─────────┘         └────────────────────┘    │
│           │ MAVLink UDP                                  │
│           │ (port 14540)                                 │
│  ─────────┼──────────────────────────────────────────   │
│           │           WSL2 (Linux intégré)               │
│           │                                              │
│  ┌────────▼──────────────────────────────────────────┐  │
│  │                   PX4 SITL                        │  │
│  │   (pilote automatique simulé)                     │  │
│  │              │                                    │  │
│  │    ┌─────────▼──────────┐                        │  │
│  │    │      Gazebo        │                        │  │
│  │    │  (monde 3D + drone │                        │  │
│  │    │   virtuel + caméra)│                        │  │
│  │    └────────────────────┘                        │  │
│  └───────────────────────────────────────────────────┘  │
└─────────────────────────────────────────────────────────┘
```

---

## 🔧 Rôle de chaque outil

---

### 1. 🐍 Python + pip packages
**Ce que c'est :** Le langage de programmation de ton code.

**Pourquoi :**
- `opencv-python` → lire et traiter les images de la caméra
- `numpy` → calculs mathématiques (matrices, vecteurs)
- `onnxruntime` → faire tourner ton modèle IA (DeepLabV3+) pour détecter les zones sûres
- `pymavlink` → parler au drone via le protocole MAVLink
- `mavsdk` → alternative plus moderne à pymavlink

**Sans lui :** Rien ne fonctionne. C'est la base de tout.

---

### 2. 🤖 Tes 4 fichiers Python

| Fichier | Rôle |
|---|---|
| `decision_module.py` | Lance le modèle IA sur l'image → trouve la zone sûre |
| `guidance_controller.py` | Calcule la direction à prendre (dx, dy, cap) |
| `flight_state_machine.py` | Décide l'état du drone : chercher / guider / atterrir |
| `main_pipeline.py` | Orchestre tout + communique avec PX4 via MAVLink |

**Analogie :** C'est comme le **cerveau** du drone. Il voit (caméra), réfléchit (IA), décide (FSM), et agit (MAVLink).

---

### 3. 🪟 WSL2 (Windows Subsystem for Linux)

**Ce que c'est :** Un Linux (Ubuntu) qui tourne dans Windows.

**Pourquoi :**
- PX4 et Gazebo sont faits **uniquement pour Linux**
- Ils ne fonctionnent pas sur Windows
- WSL2 = solution gratuite, intégrée à Windows 10/11

**Analogie :** C'est comme avoir un **deuxième PC Linux** à l'intérieur de ton PC Windows.

**Sans lui :** Impossible de lancer PX4 + Gazebo sur Windows.

---

### 4. ✈️ PX4 SITL (Software In The Loop)

**Ce que c'est :** Le **pilote automatique** du drone, mais en simulation.

**Pourquoi :**
- PX4 = le vrai logiciel qui vole dans des drones professionnels (DJI, etc.)
- SITL = version simulation (tourne sur PC, pas sur un vrai drone)
- Il reçoit des commandes MAVLink et répond comme un vrai drone
- Il gère : stabilité, altitude, vitesse, modes de vol

**Analogie :** C'est comme un **pilote automatique virtuel**. Ton code lui dit "va à droite", il calcule comment bouger les 4 moteurs pour y aller.

**Sans lui :** Impossible de tester la connexion MAVLink et les commandes de vol.

---

### 5. 🌍 Gazebo

**Ce que c'est :** Un simulateur de monde physique en 3D.

**Pourquoi :**
- Crée un **monde virtuel** (terrain, bâtiments, lumière)
- Simule la **physique** du drone (gravité, aérodynamique, collisions)
- Simule la **caméra** embarquée (envoie de vraies images à ton code)
- PX4 s'y connecte pour savoir où est le drone virtuellement

**Analogie :** C'est comme un **jeu vidéo** de simulation de drone, mais connecté au vrai code PX4.

**Sans lui :** PX4 tourne dans le vide, pas de monde physique ni de caméra.

---

### 6. 📡 MAVLink (protocole de communication)

**Ce que c'est :** La **langue** que ton code Python et PX4 utilisent pour se parler.

**Pourquoi :**
- Standard industriel universel pour les drones
- Ton code envoie des commandes (vitesse, direction) via MAVLink
- PX4 envoie de la télémétrie (altitude, cap, position) via MAVLink
- Fonctionne via UDP (réseau local) → port 14540

**Analogie :** C'est comme le **protocole HTTP** pour les sites web. C'est une langue standard que tout le monde comprend.

**Ports :**
```
14550 → QGroundControl ↔ PX4
14540 → Ton code Python ↔ PX4  (le plus important pour toi)
```

---

### 7. 🗺️ QGroundControl

**Ce que c'est :** Une interface graphique pour visualiser et contrôler le drone.

**Pourquoi :**
- Voir le drone sur une carte en temps réel
- Vérifier l'altitude, la vitesse, la batterie
- Armer/désarmer le drone
- Voir si PX4 est bien lancé

**Analogie :** C'est comme une **télécommande avec écran** pour ton drone virtuel.

**Sans lui :** Tu peux quand même tester, mais tu ne vois rien visuellement.

---

### 8. 🛠️ MAVProxy

**Ce que c'est :** Un terminal de contrôle pour drone via MAVLink.

**Pourquoi :**
- Envoyer des commandes textuelles au drone simulé
- Armer les moteurs : `arm throttle`
- Changer le mode de vol : `mode guided`
- Décollage : `takeoff 10`

**Analogie :** C'est comme une **ligne de commande pour drone** — tu tapes des ordres directement.

---

### 9. 📦 OpenCV (libgazebo-dev, libopencv-dev)

**Ce que c'est :** Librairie de traitement d'images.

**Pourquoi deux versions ?**

| Version | Où | Rôle |
|---|---|---|
| `opencv-python` (pip) | Windows | Ton code Python traite les images |
| `libopencv-dev` (apt) | WSL2 Linux | Gazebo compile avec support caméra |

**Ce sont deux choses différentes** — l'une pour ton code, l'autre pour Gazebo.

---

## 🔄 Le flux complet d'un test

```
1. Gazebo crée le monde 3D + drone virtuel
        ↓
2. PX4 contrôle le drone dans Gazebo (physique)
        ↓
3. La caméra Gazebo capture une image du sol
        ↓
4. Ton code Python (decision_module) analyse l'image avec l'IA
        ↓
5. guidance_controller calcule la direction (dx, dy)
        ↓
6. flight_state_machine décide : SEARCHING / GUIDING / LANDING
        ↓
7. main_pipeline envoie la commande via MAVLink à PX4
        ↓
8. PX4 bouge le drone dans Gazebo
        ↓
9. Retour à l'étape 3 (5 fois par seconde)
```

---

## 📋 Pourquoi tout installer dans cet ordre ?

```
Python + pip          → base obligatoire pour ton code
WSL2 + Ubuntu         → environnement Linux pour PX4
libopencv-dev         → Gazebo a besoin d'OpenCV pour compiler
libgazebo-dev         → headers pour que PX4 puisse compiler avec Gazebo
PX4 (compilation)     → le pilote automatique simulé
QGroundControl        → visualisation (optionnel mais utile)
MAVProxy              → contrôle manuel du drone simulé
```

---

> [!NOTE]
> **En résumé simple :**
> Ton code Python = le cerveau 🧠
> PX4 = le pilote automatique ✈️
> Gazebo = le monde virtuel 🌍
> MAVLink = la langue commune 📡
> WSL2 = le container Linux dans Windows 🐧
> QGroundControl = les yeux (interface visuelle) 👁️
> MAVProxy = la télécommande textuelle 🎮

