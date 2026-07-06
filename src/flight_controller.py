# =========================================================
# FLIGHT CONTROLLER LOGIC
# Drone Emergency Landing System
# =========================================================

import time
from flight_state_machine import NavigationCommand, FlightState, OffboardMode

class FlightController:
    """
    Modèle de Flight Controller Logiciel.
    Sert d'interface entre la Flight State Machine (FSM) et MAVLink (PX4).
    Respecte les étapes du diagramme de séquence :
    - Analyse d'état
    - Analyse géométrique
    - Calcul de trajectoire sécurisée
    """

    def __init__(self, mavlink_interface):
        self.mavlink = mavlink_interface
        self.max_horizontal_velocity = 2.0  # m/s max (limite de sécurité)
        self.max_descent_velocity = 1.5     # m/s max (descente)
        self.last_cmd_time = time.time()
        print("[FlightController] Initialisé")

    def process_and_send(self, nav_cmd: NavigationCommand):
        """
        Point d'entrée principal appelé par la FSM avec la commande brute.
        """
        # 1. Analyse d'état
        self._analyse_etat(nav_cmd)

        # 2. Analyse géométrique
        self._analyse_geometrique(nav_cmd)

        # 3. Calcul de trajectoire sécurisée
        safe_cmd = self._calcul_trajectoire_securisee(nav_cmd)

        # 4. Envoi MAVLink Offboard
        self.mavlink.send_offboard(safe_cmd)

    def _analyse_etat(self, nav_cmd: NavigationCommand):
        """
        Vérifie l'état actuel et impose des contraintes physiques selon l'état.
        """
        # En mode LANDED ou ABORT, forcer les vitesses à 0
        if nav_cmd.state in (FlightState.LANDED, FlightState.ABORT):
            if nav_cmd.mode == OffboardMode.VELOCITY:
                nav_cmd.vx = 0.0
                nav_cmd.vy = 0.0
                nav_cmd.vz = 0.0

    def _analyse_geometrique(self, nav_cmd: NavigationCommand):
        """
        Analyse la faisabilité géométrique des commandes.
        (Peut inclure des vérifications de bounding box ou d'évitement d'obstacles)
        """
        # Placeholder pour l'analyse géométrique
        # (Dans un système complet, on vérifierait si le vecteur vitesse ne nous emmène pas hors de la zone safe)
        pass

    def _calcul_trajectoire_securisee(self, nav_cmd: NavigationCommand) -> NavigationCommand:
        """
        Lisse la trajectoire et écrête les vitesses pour s'assurer que
        le drone ne bascule pas (limitation des accélérations).
        """
        if nav_cmd.mode == OffboardMode.VELOCITY:
            # Écrêtage (clipping) des vitesses horizontales
            nav_cmd.vx = max(-self.max_horizontal_velocity, min(self.max_horizontal_velocity, nav_cmd.vx))
            nav_cmd.vy = max(-self.max_horizontal_velocity, min(self.max_horizontal_velocity, nav_cmd.vy))
            
            # Écrêtage de la vitesse de descente (vz positif en NED = descente)
            nav_cmd.vz = max(-self.max_descent_velocity, min(self.max_descent_velocity, nav_cmd.vz))

        return nav_cmd
