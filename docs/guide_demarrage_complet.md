# 🚀 Guide de Démarrage Parfait (Cheat Sheet)

Voici le résumé de toutes les commandes finales et corrigées pour faire fonctionner votre projet du premier coup, avec la connexion QGroundControl sur Windows et le choix des environnements.

Ouvrez **3 terminaux Ubuntu (WSL)**.

---

### 🟢 TERMINAL 1 : Lancer le Simulateur Gazebo
Placez-vous toujours dans le dossier PX4 en premier :
```bash
cd ~/PX4-Autopilot
```

Choisissez **UNE** de ces commandes selon le terrain que vous voulez tester avec l'IA (n'oubliez pas, il faut le modèle `typhoon_h480` pour avoir la caméra !) :

*   **Monde Vide (par défaut) :**
    ```bash
    make px4_sitl gazebo-classic_typhoon_h480
    ```
*   **Parc avec de l'eau et des routes (Baylands) :**
    ```bash
    PX4_SITL_WORLD=baylands make px4_sitl gazebo-classic_typhoon_h480
    ```
*   **Piste d'Aéroport (KSQL) :**
    ```bash
    PX4_SITL_WORLD=ksql_airport make px4_sitl gazebo-classic_typhoon_h480
    ```

---

### 🔵 TERMINAL 2 : Le Pont réseau MAVProxy
C'est ici que l'on relie le drone Linux à votre QGroundControl sous Windows. Copiez-collez l'ensemble de ce bloc de code :

```bash
WINDOWS_IP=$(ip route show default | awk '{print $3}')
mavproxy.py --master=udp:127.0.0.1:14550 --out=udp:$WINDOWS_IP:14550
```
> Dès que cette commande tourne, vous pouvez ouvrir **QGroundControl** sur votre PC Windows. Il va se connecter immédiatement !

---

### 🎮 QGroundControl (Sur Windows)
Avant de lancer l'IA, placez votre drone manuellement au-dessus du terrain de Gazebo :
1. Sur QGroundControl, cliquez sur **Takeoff**, mettez **20m** ou **30m**, et validez.
2. Cliquez n'importe où sur la carte, puis sur **Go to Location**.
3. Observez le drone se déplacer dans Gazebo. Une fois bien placé, passez à la dernière étape.

---

### 🔴 TERMINAL 3 : Lancer votre Code Python (L'atterrissage d'urgence)
Une fois que le drone vole, on lance le Cerveau IA pour prendre le contrôle.
Placez-vous dans votre dossier projet et lancez le script (qui a été corrigé avec le "Warmup") :

```bash
cd "/mnt/c/Users/hp elitebbok 840/Downloads/files (1)"
python3 main_pipeline.py --model outputs_optimized/model_optimized_fp32.onnx --udp --mavlink
```

**✅ Fin ! Vous verrez le drone s'arrêter et atterrir tout seul en évitant les obstacles !**
