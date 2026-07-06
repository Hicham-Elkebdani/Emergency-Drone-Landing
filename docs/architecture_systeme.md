# 🧠 Architecture du Système d'Atterrissage d'Urgence

Ce document explique le rôle de chaque fichier Python de votre projet et la façon dont ils communiquent ensemble pour piloter le drone dans le simulateur PX4 (SITL).

---

## 📂 Rôle des fichiers de code

L'architecture est construite de façon modulaire. Les informations circulent de la caméra jusqu'aux hélices du drone étape par étape.

### 1. `main_pipeline.py` (Le Chef d'Orchestre)
C'est le point d'entrée du programme. C'est lui que vous lancez dans le terminal.
* **Son rôle :** Il charge tous les autres modules, ouvre la caméra, se connecte au drone, et fait tourner la **Boucle Principale** (à 5 Hz, soit 5 fois par seconde). 
* À chaque boucle, il prend une image, l'envoie à l'IA, récupère la trajectoire, et l'envoie au drone.

### 2. `decision_module.py` (Les Yeux de l'IA)
C'est le module de traitement d'image et d'intelligence artificielle.
* **Son rôle :** Il reçoit une image brute, la donne au réseau de neurones (`model_optimized_fp32.onnx`), et récupère un masque qui indique où est l'herbe/la route.
* **Le calcul :** Il utilise OpenCV (`distanceTransform`) pour trouver le point le plus profond et le plus éloigné des obstacles au sein de la zone sûre. Il renvoie un objet `LandingPoint` (ex: "Le meilleur point est au pixel X=150, Y=160").

### 3. `guidance_controller.py` (Le Navigateur)
C'est le module qui traduit des pixels en mètres.
* **Son rôle :** Il prend le `LandingPoint` (en pixels) et l'altitude actuelle du drone. Grâce aux mathématiques (trigonométrie et angle de vue de la caméra), il calcule à combien de mètres réels se trouve la cible sur le sol.
* **Le calcul :** Il applique un correcteur (PD) pour éviter que le drone ne réagisse trop violemment. Il renvoie une distance (ex: "La cible est à 7.35m devant et à gauche").

### 4. `flight_state_machine.py` (Le Cerveau Tactique)
C'est la "Machine à États" qui décide du comportement global du drone.
* **Son rôle :** Selon la distance calculée par le navigateur, il décide dans quel état doit être le drone :
  * `SEARCHING` (Recherche) : Si aucune zone n'est vue, il avance pour explorer.
  * `GUIDING` (Approche) : Il vole vers la cible à vitesse modérée.
  * `LANDING` (Descente) : S'il est parfaitement au-dessus (et s'il n'y a pas trop de vent), il descend à la verticale.
  * `ABORT` (Sécurité) : Si l'IA perd le signal ou s'il ne trouve rien pendant 5 minutes.
* **La sortie :** Il génère une commande mathématique de vitesse (`vx, vy, vz`).

---

## 📡 Comment le code communique-t-il avec PX4 (SITL) ?

Votre script Python ne parle pas directement à Gazebo (le monde 3D). Il parle à **PX4**, qui est le pilote automatique virtuel du drone.

La communication se fait via **2 Canaux Réseau (UDP)** :

### 📷 1. La Vidéo (Port UDP 5600)
Gazebo simule la caméra du Typhoon et diffuse la vidéo en direct sur le réseau interne de votre ordinateur via le port UDP 5600.
Votre code utilise la bibliothèque `GStreamer` et OpenCV pour "capter" ce flux vidéo comme s'il s'agissait d'une vraie caméra branchée en USB.

### 🚁 2. Les Ordres de Vol (Port UDP 14540 via MAVLink)
C'est le cœur du système. Votre code utilise la bibliothèque `pymavlink` pour parler au drone sur le port 14540.
Voici comment le dialogue s'organise :

1. **La Télémétrie (Drone → Python) :**
   PX4 envoie sa position en direct. Votre script écoute un "Thread" (tâche de fond) qui lit l'altitude du drone et son cap (la boussole) en permanence.
2. **Le Mode OFFBOARD (Python → Drone) :**
   Le Python envoie une commande très spéciale exigeant le mode `OFFBOARD`. C'est la façon de dire à PX4 : *"C'est moi l'ordinateur de bord, obéis à mes commandes, désactive la télécommande manuelle"*.
3. **Les Consignes de Vitesse (Python → Drone) :**
   5 fois par seconde, le fichier `main_pipeline.py` envoie un message MAVLink `SET_POSITION_TARGET_LOCAL_NED`. Ce message contient la vitesse exacte calculée par la Machine à États (ex: `vx=1.2, vy=0.8, vz=0.4`).
4. **L'Action Physique (PX4 → Gazebo) :**
   PX4 reçoit la vitesse, calcule à quelle vitesse il doit faire tourner ses 6 moteurs virtuels pour l'atteindre, et envoie le signal des moteurs à Gazebo. Gazebo simule la physique, et le drone se déplace sur l'écran !
