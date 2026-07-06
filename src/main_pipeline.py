# =========================================================
# MAIN PIPELINE — Emergency Landing System
# Orchestration complète conforme au diagramme de séquence
#
# PX4 → Caméra → Raspberry Pi 4
#   → DecisionModule (inference + analyse)
#   → GuidanceController (dx, dy, dist, heading)
#   → FlightStateMachine (SEARCHING/GUIDING/LANDING)
#   → MAVLink Offboard → PX4
# =========================================================

import cv2
import time
import argparse
import threading
import numpy as np
from pathlib import Path

from decision_module    import DecisionModule
from guidance_controller import GuidanceController, DroneState
from flight_state_machine import FlightStateMachine, FlightState, NavigationCommand
from flight_controller import FlightController

# =========================================================
# CONFIG
# =========================================================

BASE_DIR = Path(__file__).resolve().parent.parent
ONNX_MODEL_PATH = str(BASE_DIR / "outputs_optimized" / "model_optimized_fp32.onnx")  # FP32 — changer si nom différent
CAMERA_INDEX    = 0          # 0 = caméra par défaut
LOOP_HZ         = 5           # fréquence de la boucle principale (Hz)
DEMO_MODE       = True       # True = utilise une caméra mock

# =========================================================
# CAMERA INTERFACE (abstraction Pi 4 / Mock)
# =========================================================

class CameraInterface:
    """Interface caméra — OpenCV ou mock pour tests."""

    def __init__(self, source=0, mock: bool = False, use_udp: bool = False):
        self.mock = mock
        if not mock:
            if use_udp:
                # GStreamer pipeline to capture Gazebo SITL UDP stream (port 5600)
                gstreamer_str = "udpsrc port=5600 ! application/x-rtp, payload=96 ! rtph264depay ! avdec_h264 ! videoconvert ! appsink"
                self.cap = cv2.VideoCapture(gstreamer_str, cv2.CAP_GSTREAMER)
                print(f"[Camera] Ouverture flux vidéo Gazebo (UDP 5600)")
            else:
                self.cap = cv2.VideoCapture(source)
                print(f"[Camera] Ouverture source {source}")
        else:
            print("[Camera] Mode MOCK — images synthétiques")

    def acquire(self) -> np.ndarray:
        """Retourne une image BGR."""
        if self.mock:
            # Générer une image synthétique basique (l'IA va de toute façon être forcée)
            img = np.random.randint(30, 80, (480, 640, 3), dtype=np.uint8)
            img[150:350, 150:490] = [30, 100, 30]
            
            # Ajouter un petit décalage aléatoire pour simuler le mouvement
            offset_x = np.random.randint(-5, 5)
            offset_y = np.random.randint(-5, 5)
            M = np.float32([[1, 0, offset_x], [0, 1, offset_y]])
            img = cv2.warpAffine(img, M, (img.shape[1], img.shape[0]))
            return img

        ret, frame = self.cap.read()
        if not ret:
            raise RuntimeError("[Camera] Erreur acquisition")
        return frame

    def release(self):
        if not self.mock:
            self.cap.release()


# =========================================================
# MAVLINK INTERFACE (abstraction / mock)
# =========================================================

class MAVLinkInterface:
    """
    Interface MAVLink vers PX4 (pymavlink).
    Connexion SITL WSL2 : udpin:0.0.0.0:14540  (mode écoute — PX4 se connecte à nous)
    Connexion directe   : udp:<IP>:14580       (mode client)
    Connexion série     : serial:/dev/ttyUSB0:57600
    """

    def __init__(self, connection_str: str = "udpin:0.0.0.0:14540",
                 mock: bool = True):
        self.mock = mock
        self._mavutil = None  # référence au module mavutil (chargé si non-mock)

        if not mock:
            try:
                import pymavlink.mavutil as mavutil
                self._mavutil = mavutil

                # ── Connexion UDP vers PX4 SITL ──────────────────────────
                self.mav = mavutil.mavlink_connection(connection_str)
                self.mav.wait_heartbeat()
                print(f"[MAVLink] Heartbeat reçu — système {self.mav.target_system}  "
                      f"composant {self.mav.target_component}")

                # ── Rotation de la caméra (Gimbal) vers le bas (-90 degrés) ──
                print("[MAVLink] Orientation de la caméra vers le sol (Nadir)...")
                self.mav.mav.command_long_send(
                    self.mav.target_system,
                    self.mav.target_component,
                    mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
                    1,               # confirmation
                    -90.0,           # pitch (degrés, -90 = vers le bas)
                    0.0,             # roll
                    0.0,             # yaw
                    0.0, 0.0, 0.0,   # ignorés
                    mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING  # mode de contrôle (2)
                )
                time.sleep(1.0)

                # ── Sécurité PX4 : Envoyer des commandes AVANT de passer en OFFBOARD
                print("[MAVLink] Envoi de commandes préalables (Requis par PX4)...")
                for _ in range(10):
                    self.mav.mav.set_position_target_local_ned_send(
                        0, self.mav.target_system, self.mav.target_component,
                        mavutil.mavlink.MAV_FRAME_BODY_NED,
                        0b0000111111000111,  # velocity only
                        0, 0, 0,
                        0, 0, 0,             # vx=0, vy=0, vz=0
                        0, 0, 0,
                        0, 0
                    )
                    time.sleep(0.05)

                # ── Passage en mode OFFBOARD ──────────────────────────────
                # MAV_CMD_DO_SET_MODE  param2=6 → OFFBOARD
                self.mav.mav.command_long_send(
                    self.mav.target_system,
                    self.mav.target_component,
                    mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                    0,      # confirmation
                    1,      # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    6,      # custom_mode = 6 (OFFBOARD sur PX4)
                    0, 0, 0, 0, 0
                )
                print("[MAVLink] Mode OFFBOARD activé avec succès")

            except ImportError:
                print("[MAVLink] pymavlink non installé — pip install pymavlink")
                print("[MAVLink] Fallback mode MOCK activé")
                self.mock = True
            except Exception as exc:
                print(f"[MAVLink] Erreur connexion ({exc}) — mode MOCK activé")
                self.mock = True
        else:
            print("[MAVLink] Mode MOCK")

    def send_offboard(self, cmd: NavigationCommand):
        """
        Envoie SET_POSITION_TARGET_LOCAL_NED en mode vitesses (body NED).
        Type mask 0b0000111111000111 = ignorer position + accélération,
        envoyer uniquement vx, vy, vz.
        """
        if self.mock:
            print(f"  [MAVLink TX] {cmd}")
            return

        mavutil = self._mavutil
        # type_mask : bits à 1 = champs ignorés
        # 0b0000111111000111 → position ignorée, accél ignorée, vitesses actives
        TYPE_MASK_VEL_ONLY = 0b0000111111000111

        self.mav.mav.set_position_target_local_ned_send(
            0,                                          # time_boot_ms (ignoré)
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED,         # repère body NED
            TYPE_MASK_VEL_ONLY,
            0, 0, 0,                                    # position (ignorée)
            cmd.vx, cmd.vy, cmd.vz,                    # vitesses (m/s)
            0, 0, 0,                                    # accélérations (ignorées)
            cmd.yaw, 0                                  # yaw (rad), yaw_rate
        )


# =========================================================
# PIPELINE PRINCIPALE
# =========================================================

class EmergencyLandingPipeline:
    """
    Orchestre l'intégralité du pipeline d'urgence.
    Correspond au flow complet du diagramme de séquence.
    """

    def __init__(self,
                 onnx_path: str,
                 camera_mock: bool = True,
                 use_udp: bool = False,
                 mavlink_mock: bool = True):

        print("\n" + "="*60)
        print("DRONE EMERGENCY LANDING SYSTEM — Init")
        print("="*60 + "\n")

        # ── Modules ──────────────────────────────────────────
        if Path(onnx_path).exists():
            self.decision   = DecisionModule(onnx_path, num_threads=4)
        else:
            print(f"[Pipeline] ONNX introuvable ({onnx_path}) — mode MOCK")
            self.decision   = _MockDecisionModule()

        self.guidance   = GuidanceController()
        self.fsm        = FlightStateMachine()
        self.camera     = CameraInterface(source=CAMERA_INDEX, mock=camera_mock, use_udp=use_udp)

        # Chauffage de l'IA (Warmup) pour éviter un Cycle 1 trop long
        print("[Pipeline] Warmup de l'IA en cours...")
        self.decision.process(np.zeros((480, 640, 3), dtype=np.uint8))

        self.mavlink    = MAVLinkInterface(mock=mavlink_mock)

        # Instancier le FlightController et l'enregistrer dans le FSM
        self.fc = FlightController(mavlink_interface=self.mavlink)
        self.fsm.set_mavlink_callback(self.fc.process_and_send)

        # Télémétrie drone (mis à jour via thread MAVLink en production)
        self.drone_state = DroneState(altitude_m=10.0, yaw_rad=0.0)

        self._loop_count = 0
        self._start_time = time.time()

        # ── Thread télémétrie (uniquement si MAVLink réel) ────
        if not mavlink_mock and not self.mavlink.mock:
            self._start_telemetry_thread()

        print("\n[Pipeline] Tous les modules initialisés — prêt\n")

    # --------------------------------------------------
    # MISE À JOUR TÉLÉMÉTRIE (appelée par thread MAVLink)
    # --------------------------------------------------

    def update_telemetry(self, altitude_m: float,
                         yaw_rad: float = 0.0,
                         vx: float = 0.0, vy: float = 0.0, vz: float = 0.0):
        """Met à jour la télémétrie drone depuis MAVLink."""
        self.drone_state.altitude_m = altitude_m
        self.drone_state.yaw_rad    = yaw_rad
        self.drone_state.velocity_x = vx
        self.drone_state.velocity_y = vy
        self.drone_state.velocity_z = vz
        self.drone_state.timestamp  = time.time()

    # --------------------------------------------------
    # THREAD TÉLÉMÉTRIE MAVLink
    # --------------------------------------------------

    def _start_telemetry_thread(self):
        """
        Lance un thread daemon qui lit en continu les messages MAVLink
        LOCAL_POSITION_NED (altitude) et ATTITUDE (yaw) depuis PX4 SITL.
        """
        mav = self.mavlink.mav

        def _telemetry_loop(pipeline, mav):
            print("[Telemetry] Thread démarré — écoute LOCAL_POSITION_NED + ATTITUDE")
            while True:
                try:
                    msg = mav.recv_match(
                        type=["LOCAL_POSITION_NED", "ATTITUDE"],
                        blocking=True,
                        timeout=1
                    )
                    if msg is None:
                        continue

                    msg_type = msg.get_type()

                    if msg_type == "LOCAL_POSITION_NED":
                        # z NED est négatif vers le haut → on inverse pour AGL
                        altitude_m = float(-msg.z)
                        pipeline.update_telemetry(
                            altitude_m=max(0.0, altitude_m),
                            vx=float(msg.vx),
                            vy=float(msg.vy),
                            vz=float(msg.vz),
                        )

                    elif msg_type == "ATTITUDE":
                        pipeline.drone_state.yaw_rad = float(msg.yaw)

                except Exception as exc:
                    print(f"[Telemetry] Erreur réception : {exc}")

        t = threading.Thread(
            target=_telemetry_loop,
            args=(self, mav),
            daemon=True,
            name="mavlink-telemetry"
        )
        t.start()
        print("[Pipeline] Thread télémétrie MAVLink démarré")

    # --------------------------------------------------
    # UN CYCLE COMPLET
    # --------------------------------------------------

    def step(self) -> NavigationCommand:
        """
        Exécute un cycle complet conforme au diagramme de séquence :
        1. Acquisition image (Caméra → Pi 4)
        2. Demande d'analyse (Pi 4 → DecisionModule)
        3. Inférence DeepLabV3+ (DecisionModule → ONNX)
        4. Analyse zones sures (CC → Distance Transform → Landing Point)
        5. Point optimal → GuidanceController
        6. dx, dy, distance, heading → FlightStateMachine
        7. NavigationCommand → MAVLink → PX4
        """
        self._loop_count += 1
        t_cycle = time.time()

        # ── ÉTAPE 1 : Acquisition image ───────────────────────
        image_bgr = self.camera.acquire()

        # ── ÉTAPE 2-4 : Analyse zones sures ──────────────────
        decision_result = self.decision.process(image_bgr)

        # ── ÉTAPE 5 : Point optimal → GuidanceController ─────
        guidance_output = self.guidance.compute(
            decision_result.landing_point,
            self.drone_state,
        )

        # ── ÉTAPE 6-7 : FSM → NavigationCommand → MAVLink ───
        nav_cmd = self.fsm.update(guidance_output, self.drone_state)

        # Log
        cycle_ms = (time.time() - t_cycle) * 1000
        self._log_cycle(decision_result, guidance_output, nav_cmd, cycle_ms)

        return nav_cmd

    # --------------------------------------------------
    # BOUCLE PRINCIPALE
    # --------------------------------------------------

    def run(self, max_cycles: int = 20):
        """
        Lance la boucle principale à LOOP_HZ Hz.
        S'arrête si état LANDED ou ABORT, ou après max_cycles.
        """
        print("="*60)
        print(f"BOUCLE PRINCIPALE  ({LOOP_HZ} Hz, max={max_cycles} cycles)")
        print("="*60 + "\n")

        period = 1.0 / LOOP_HZ
        try:
            for i in range(max_cycles):
                t0 = time.time()

                # Simuler descente lente en démo
                if self.fsm.current_state == FlightState.LANDING:
                    self.drone_state.altitude_m = max(
                        0.3, self.drone_state.altitude_m - 0.2
                    )

                cmd = self.step()

                # Vérifier état terminal
                if self.fsm.current_state in (FlightState.LANDED, FlightState.ABORT):
                    print(f"\n[Pipeline] État terminal : {self.fsm.current_state.name}")
                    break

                # Maintenir la fréquence
                elapsed = time.time() - t0
                sleep_t = max(0.0, period - elapsed)
                time.sleep(sleep_t)

        except KeyboardInterrupt:
            print("\n[Pipeline] Interruption manuelle")
        finally:
            self.camera.release()
            print(f"\n{self.fsm.status_summary()}")
            elapsed_total = time.time() - self._start_time
            print(f"[Pipeline] Durée totale : {elapsed_total:.1f}s  "
                  f"Cycles : {self._loop_count}")

    # --------------------------------------------------
    # LOG
    # --------------------------------------------------

    def _log_cycle(self, decision, guidance, cmd, cycle_ms):
        print(f"\n[Cycle {self._loop_count:03d}] "
              f"Alt={self.drone_state.altitude_m:.1f}m  "
              f"FSM={self.fsm.current_state.name}")
        print(f"  Decision  : {decision.status}  "
              f"safe={decision.total_safe_ratio*100:.1f}%  "
              f"infer={decision.inference_time_ms:.0f}ms")
        if decision.landing_point and decision.landing_point.valid:
            lp = decision.landing_point
            print(f"  LandPoint : norm=({lp.x_norm:+.3f},{lp.y_norm:+.3f})  "
                  f"clearance={lp.clearance_radius:.1f}px  "
                  f"conf={lp.confidence:.2f}")
        print(f"  Guidance  : dx={guidance.dx:+.3f}m  dy={guidance.dy:+.3f}m  "
              f"dist={guidance.distance:.3f}m  "
              f"hdg={guidance.heading*57.3:+.1f}°")
        print(f"  NavCmd    : {cmd}")
        print(f"  CycleTime : {cycle_ms:.1f}ms")


# =========================================================
# MOCK DECISION MODULE (sans fichier ONNX)
# =========================================================

class _MockDecisionModule:
    """Simule le DecisionModule avec un masque synthétique évolutif."""

    def __init__(self):
        from decision_module import SafeZoneAnalyzer, DecisionOutput, LandingPoint
        self.analyzer = SafeZoneAnalyzer()
        self._cycle   = 0
        print("[MockDecisionModule] Actif (sans ONNX)")

    def process(self, image_bgr):
        from decision_module import DecisionOutput
        import time
        self._cycle += 1

        # Zone safe qui grossit progressivement
        h, w = 320, 320
        safe_mask = np.zeros((h, w), dtype=np.uint8)
        margin = max(20, 120 - self._cycle * 5)
        safe_mask[margin:h-margin, margin:w-margin] = 1

        t0 = time.time()
        landing_point, analysis_ms = self.analyzer.analyze(safe_mask)
        infer_ms = 45.0  # simulé Pi 4 INT8

        status = ("SAFE_FOUND"
                  if (landing_point and landing_point.valid)
                  else "NO_SAFE_ZONE")

        return DecisionOutput(
            landing_point=landing_point,
            safe_mask=safe_mask,
            inference_time_ms=infer_ms,
            analysis_time_ms=analysis_ms,
            total_safe_ratio=float(safe_mask.sum()) / safe_mask.size,
            status=status,
        )


# =========================================================
# ENTRY POINT
# =========================================================

if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Drone Emergency Landing Pipeline — PX4 SITL / Real Hardware",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Exemples :
  Mode mock (sans matériel) :
    python main_pipeline.py --model outputs_optimized/model_optimized_int8.onnx --cycles 30

  Avec caméra USB réelle :
    python main_pipeline.py --model outputs_optimized/model_optimized_int8.onnx --camera

  Avec PX4 SITL (Gazebo) + caméra :
    python main_pipeline.py --model outputs_optimized/model_optimized_int8.onnx --camera --mavlink

  Connexion MAVLink personnalisée :
    python main_pipeline.py --mavlink --mavlink-addr udp:192.168.1.10:14540
    """
    )
    parser.add_argument("--model",
                        default=ONNX_MODEL_PATH,
                        help="Chemin vers le modèle ONNX INT8 ")
    parser.add_argument("--cycles",
                        type=int, default=1000,
                        help="Nombre max de cycles (défaut: 1000)")
    parser.add_argument("--camera",
                        action="store_true",
                        help="Utiliser la vraie caméra USB (désactive le mock caméra)")
    parser.add_argument("--mavlink",
                        action="store_true",
                        help="Activer MAVLink réel vers PX4 SITL (udp:127.0.0.1:14540)")
    parser.add_argument("--mavlink-addr",
                        default="udp:127.0.0.1:14540",
                        metavar="ADDR",
                        help="Adresse de connexion MAVLink (défaut: udp:127.0.0.1:14540)")
    parser.add_argument("--udp", action="store_true",
                        help="Utiliser le flux vidéo Gazebo (GStreamer UDP 5600) au lieu de la webcam locale")
    args = parser.parse_args()

    # Logique d'initialisation
    camera_mock  = not (args.camera or args.udp)
    mavlink_mock = not args.mavlink

    # Instanciation du pipeline
    pipeline = EmergencyLandingPipeline(
        onnx_path     = args.model,
        camera_mock   = camera_mock,
        use_udp       = args.udp,
        mavlink_mock  = mavlink_mock,
    )

    # Si MAVLink réel avec adresse personnalisée, réinitialiser la connexion
    if args.mavlink and args.mavlink_addr != "udp:127.0.0.1:14540":
        print(f"[Main] Reconnexion MAVLink vers {args.mavlink_addr}")
        pipeline.mavlink = MAVLinkInterface(
            connection_str=args.mavlink_addr,
            mock=False
        )
        pipeline.fc = FlightController(mavlink_interface=pipeline.mavlink)
        pipeline.fsm.set_mavlink_callback(pipeline.fc.process_and_send)

    pipeline.run(max_cycles=args.cycles)
