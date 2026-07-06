# =========================================================
# FLIGHT STATE MACHINE
# Drone Emergency Landing System
# States : SEARCHING → GUIDING → LANDING
# Output : MAVLink Offboard commandes (Mode / Position / Vitesse)
# =========================================================

import math
import time
import numpy as np
from enum import Enum, auto
from dataclasses import dataclass, field
from typing import Optional, Callable
from guidance_controller import GuidanceOutput, DroneState

# =========================================================
# CONFIG
# =========================================================

# Vitesses maximales (m/s) par état
VEL_SEARCH_HORIZONTAL = 1.0    # vitesse de recherche latérale
VEL_GUIDE_HORIZONTAL  = 1.5    # vitesse de guidage vers cible
VEL_LAND_DESCENT      = 0.8    # vitesse de descente (accélérée pour ne pas stagner à 30m)

# Distances de transition (m)
DIST_ENTER_GUIDING    = 2.0    # distance < X → passage GUIDING
DIST_ENTER_LANDING    = 0.50   # distance < X → passage LANDING
                                # (0.50 m recommandé en SITL / Gazebo,
                                #  réduire à 0.30 m sur matériel réel)
DIST_TOUCHDOWN        = 0.05   # distance < X → atterrissage effectif

# Altitude minimale pour atterrissage (m)
ALT_MIN_LAND          = 0.5

# Timeout SEARCHING sans zone trouvée (s)
SEARCH_TIMEOUT_S      = 300.0

# Pattern de recherche (spirale carrée)
SEARCH_STEP_M         = 3.0    # pas de spirale (m)
SEARCH_MAX_STEPS      = 8      # nombre de steps max

# =========================================================
# ENUMS & STRUCTS
# =========================================================

class FlightState(Enum):
    SEARCHING = auto()
    GUIDING   = auto()
    LANDING   = auto()
    LANDED    = auto()
    ABORT     = auto()

class OffboardMode(Enum):
    POSITION = "POSITION"    # MAVLink SET_POSITION_TARGET
    VELOCITY = "VELOCITY"    # MAVLink SET_ATTITUDE_TARGET

@dataclass
class NavigationCommand:
    """
    Commande de navigation → PX4 via MAVLink Offboard.
    Correspond à la flèche "Commande de navigation" du diagramme.
    """
    mode: OffboardMode

    # POSITION mode
    target_x: float = 0.0       # NED East (m)
    target_y: float = 0.0       # NED North (m)
    target_z: float = 0.0       # NED Down (m) — négatif = monter

    # VELOCITY mode
    vx: float = 0.0             # m/s NED
    vy: float = 0.0
    vz: float = 0.0

    # Commun
    yaw: float = 0.0            # rad
    state: FlightState = FlightState.SEARCHING
    timestamp: float = field(default_factory=time.time)

    def __str__(self):
        if self.mode == OffboardMode.VELOCITY:
            return (f"NavCmd[{self.state.name}|VEL "
                    f"vx={self.vx:+.2f} vy={self.vy:+.2f} vz={self.vz:+.2f} "
                    f"yaw={math.degrees(self.yaw):+.1f}°]")
        else:
            return (f"NavCmd[{self.state.name}|POS "
                    f"x={self.target_x:+.2f} y={self.target_y:+.2f} "
                    f"z={self.target_z:+.2f}]")

# =========================================================
# SEARCH PATTERN (spirale carrée)
# =========================================================

class SearchPattern:
    """
    Génère une spirale carrée de waypoints de recherche.
    Le drone balaye la zone si aucune zone safe n'est trouvée.
    """

    def __init__(self, step_m: float = SEARCH_STEP_M,
                 max_steps: int = SEARCH_MAX_STEPS):
        self.step_m    = step_m
        self.max_steps = max_steps
        self._waypoints = self._generate()
        self._idx = 0

    def _generate(self):
        """Génère la séquence de waypoints en spirale carrée (NED)"""
        wps = [(0.0, 0.0)]
        x, y = 0.0, 0.0
        directions = [(1, 0), (0, 1), (-1, 0), (0, -1)]   # E N W S
        steps = 1
        d_idx = 0
        count = 0

        while count < self.max_steps:
            for _ in range(2):
                dx, dy = directions[d_idx % 4]
                for _ in range(steps):
                    x += dx * self.step_m
                    y += dy * self.step_m
                    wps.append((x, y))
                    count += 1
                    if count >= self.max_steps:
                        return wps
                d_idx += 1
            steps += 1

        return wps

    def next_waypoint(self):
        if self._idx < len(self._waypoints):
            wp = self._waypoints[self._idx]
            self._idx += 1
            return wp
        return None  # épuisé

    def reset(self):
        self._idx = 0

# =========================================================
# FLIGHT STATE MACHINE
# =========================================================

class FlightStateMachine:
    """
    Machine à états du vol d'urgence.

    SEARCHING ──(zone safe trouvée)──→ GUIDING
    SEARCHING ──(timeout)────────────→ ABORT
    GUIDING   ──(distance < seuil)──→ LANDING
    GUIDING   ──(perte de zone)──────→ SEARCHING
    LANDING   ──(altitude ≤ min)─────→ LANDED
    * → ABORT  sur erreur critique

    Usage :
        fsm = FlightStateMachine()
        fsm.set_mavlink_callback(my_send_fn)
        cmd = fsm.update(guidance_output, drone_state)
    """

    def __init__(self,
                 dist_guiding: float  = DIST_ENTER_GUIDING,
                 dist_landing: float  = DIST_ENTER_LANDING,
                 dist_touch:   float  = DIST_TOUCHDOWN,
                 search_timeout: float = SEARCH_TIMEOUT_S):

        self.state          = FlightState.SEARCHING
        self.dist_guiding   = dist_guiding
        self.dist_landing   = dist_landing
        self.dist_touch     = dist_touch
        self.search_timeout = search_timeout

        self._search_pattern = SearchPattern()
        self._search_start   = time.time()
        self._current_wp     = self._search_pattern.next_waypoint()

        # Callback optionnel → envoi MAVLink réel
        self._mavlink_cb: Optional[Callable] = None

        # Log
        self._state_history = [(FlightState.SEARCHING, time.time())]

        print(f"[FlightStateMachine] Init — état initial : {self.state.name}")

    # --------------------------------------------------
    # PUBLIC API
    # --------------------------------------------------

    def set_mavlink_callback(self, cb: Callable):
        """Enregistre la fonction d'envoi MAVLink Offboard."""
        self._mavlink_cb = cb
        print("[FlightStateMachine] MAVLink callback enregistré")

    def update(self,
               guidance: GuidanceOutput,
               drone_state: DroneState) -> NavigationCommand:
        """
        Appelé à chaque cycle.
        Retourne une NavigationCommand à envoyer via MAVLink.
        """
        cmd = self._dispatch(guidance, drone_state)

        # Envoi MAVLink si callback enregistré
        if self._mavlink_cb is not None:
            self._mavlink_cb(cmd)

        return cmd

    @property
    def current_state(self) -> FlightState:
        return self.state

    def force_abort(self, reason: str = "Manual"):
        print(f"[FSM] ABORT forcé — raison : {reason}")
        self._transition(FlightState.ABORT)

    # --------------------------------------------------
    # DISPATCH PAR ÉTAT
    # --------------------------------------------------

    def _dispatch(self, guidance: GuidanceOutput,
                  drone_state: DroneState) -> NavigationCommand:

        if self.state == FlightState.SEARCHING:
            return self._state_searching(guidance, drone_state)

        elif self.state == FlightState.GUIDING:
            return self._state_guiding(guidance, drone_state)

        elif self.state == FlightState.LANDING:
            return self._state_landing(guidance, drone_state)

        elif self.state == FlightState.LANDED:
            return self._cmd_hold(drone_state)

        else:  # ABORT
            return self._cmd_hold(drone_state)

    # --------------------------------------------------
    # ÉTAT SEARCHING
    # --------------------------------------------------

    def _state_searching(self, guidance: GuidanceOutput,
                         drone_state: DroneState) -> NavigationCommand:
        """
        Le drone exécute son pattern de recherche.
        Dès qu'un point valide est trouvé → GUIDING.
        """
        # Timeout
        if time.time() - self._search_start > self.search_timeout:
            print("[FSM] SEARCHING timeout → ABORT")
            self._transition(FlightState.ABORT)
            return self._cmd_hold(drone_state)

        # Zone safe trouvée ?
        if guidance.target_valid and guidance.distance < float("inf"):
            print(f"[FSM] Zone safe détectée (dist={guidance.distance:.2f}m) -> GUIDING")
            self._transition(FlightState.GUIDING)
            return self._state_guiding(guidance, drone_state)

        # Continuer la spirale de recherche
        if self._current_wp is None:
            # Pattern épuisé sans résultat → ABORT
            print("[FSM] Pattern de recherche épuisé → ABORT")
            self._transition(FlightState.ABORT)
            return self._cmd_hold(drone_state)

        wp_x, wp_y = self._current_wp
        # Arrivée au waypoint courant ?
        err_x = abs(wp_x - 0.0)   # simplifié (utiliser position GPS réelle)
        err_y = abs(wp_y - 0.0)
        if err_x < 0.5 and err_y < 0.5:
            self._current_wp = self._search_pattern.next_waypoint()

        return NavigationCommand(
            mode=OffboardMode.VELOCITY,
            vx=VEL_SEARCH_HORIZONTAL * math.cos(drone_state.yaw_rad),
            vy=VEL_SEARCH_HORIZONTAL * math.sin(drone_state.yaw_rad),
            vz=0.0,
            yaw=drone_state.yaw_rad,
            state=self.state,
        )

    # --------------------------------------------------
    # ÉTAT GUIDING
    # --------------------------------------------------

    def _state_guiding(self, guidance: GuidanceOutput,
                       drone_state: DroneState) -> NavigationCommand:
        """
        Le drone se dirige vers le point d'atterrissage.
        Transitions :
          distance < dist_landing → LANDING
          perte de zone          → SEARCHING
        """
        # Perte de zone safe
        if not guidance.target_valid:
            print("[FSM] Zone perdue en GUIDING → SEARCHING")
            self._transition(FlightState.SEARCHING)
            return self._state_searching(guidance, drone_state)

        # Transition vers LANDING (on utilise l'erreur visuelle plutôt que la distance en mètres)
        # Si la cible est dans le cercle central (20% de l'image), on commence la descente.
        dist_norm = math.sqrt(guidance.dx_norm**2 + guidance.dy_norm**2)
        if dist_norm < 0.20:
            print(f"[FSM] Cible centrée (dist_norm={dist_norm:.2f}) -> LANDING")
            self._transition(FlightState.LANDING)
            return self._state_landing(guidance, drone_state)

        # Vitesse proportionnelle à la distance (ralentir en approche)
        speed_factor = min(1.0, guidance.distance / self.dist_guiding)
        vh = VEL_GUIDE_HORIZONTAL * speed_factor

        # Décomposition en composantes NED
        heading = guidance.heading
        vx = vh * math.sin(heading)    # NED East
        vy = vh * math.cos(heading)    # NED North

        return NavigationCommand(
            mode=OffboardMode.VELOCITY,
            vx=round(vx, 3),
            vy=round(vy, 3),
            vz=0.0,                    # pas de descente en GUIDING
            yaw=guidance.heading,
            state=self.state,
        )

    # --------------------------------------------------
    # ÉTAT LANDING
    # --------------------------------------------------

    def _state_landing(self, guidance: GuidanceOutput,
                       drone_state: DroneState) -> NavigationCommand:
        """
        Descente contrôlée sur le point cible.
        Corrections latérales fines pendant la descente.
        Transition → LANDED si altitude ≤ ALT_MIN_LAND.
        """
        # Touchdown détecté
        if drone_state.altitude_m <= ALT_MIN_LAND:
            print(f"[FSM] Touchdown détecté (alt={drone_state.altitude_m:.2f}m) -> LANDED")
            self._transition(FlightState.LANDED)
            return self._cmd_hold(drone_state)

        # Sécurité : Si le point s'éloigne trop pendant la descente (vent, imprécision IA),
        # on stoppe la descente et on retourne en mode approche (GUIDING)
        dist_norm = math.sqrt(guidance.dx_norm**2 + guidance.dy_norm**2)
        if not guidance.target_valid or dist_norm > 0.60:
            print(f"[FSM] Cible décentrée (dist_norm={dist_norm:.2f}) pendant descente -> retour GUIDING")
            self._transition(FlightState.GUIDING)
            return self._state_guiding(guidance, drone_state)

        # Corrections latérales fines
        vx_corr = 0.0
        vy_corr = 0.0
        if guidance.target_valid and guidance.distance > self.dist_touch:
            scale = 0.3                              # corrections douces
            vx_corr = scale * guidance.dx_norm
            vy_corr = scale * guidance.dy_norm

        return NavigationCommand(
            mode=OffboardMode.VELOCITY,
            vx=round(vx_corr, 3),
            vy=round(vy_corr, 3),
            vz=VEL_LAND_DESCENT,     # descente constante (positif = bas NED)
            yaw=drone_state.yaw_rad,
            state=self.state,
        )

    # --------------------------------------------------
    # COMMANDE HOLD (hover sur place)
    # --------------------------------------------------

    def _cmd_hold(self, drone_state: DroneState) -> NavigationCommand:
        return NavigationCommand(
            mode=OffboardMode.VELOCITY,
            vx=0.0, vy=0.0, vz=0.0,
            yaw=drone_state.yaw_rad,
            state=self.state,
        )

    # --------------------------------------------------
    # TRANSITION D'ÉTAT
    # --------------------------------------------------

    def _transition(self, new_state: FlightState):
        old = self.state
        self.state = new_state
        self._state_history.append((new_state, time.time()))
        print(f"[FSM] {old.name} -> {new_state.name}")

        if new_state == FlightState.SEARCHING:
            self._search_start   = time.time()
            self._search_pattern.reset()
            self._current_wp     = self._search_pattern.next_waypoint()

    # --------------------------------------------------
    # DEBUG
    # --------------------------------------------------

    def status_summary(self) -> str:
        history_str = " -> ".join(s.name for s, _ in self._state_history)
        return f"FSM Status : {self.state.name} | History : {history_str}"


# =========================================================
# STANDALONE TEST
# =========================================================
if __name__ == "__main__":
    print("=== TEST FlightStateMachine ===\n")
    from guidance_controller import GuidanceOutput, DroneState

    fsm = FlightStateMachine(
        dist_guiding=2.0,
        dist_landing=0.3,
        dist_touch=0.05,
    )

    # Mock MAVLink callback
    def mock_mavlink_send(cmd: NavigationCommand):
        print(f"  >> MAVLink : {cmd}")

    fsm.set_mavlink_callback(mock_mavlink_send)

    drone = DroneState(altitude_m=10.0, yaw_rad=0.0)

    print("\n--- Cycle 1 : SEARCHING (pas de zone) ---")
    g_none = GuidanceOutput(dx=0, dy=0, distance=float("inf"),
                            heading=0, dx_norm=0, dy_norm=0,
                            altitude=10.0, target_valid=False)
    cmd = fsm.update(g_none, drone)

    print("\n--- Cycle 2 : Zone détectée (dist=1.5m) → GUIDING ---")
    g_found = GuidanceOutput(dx=1.0, dy=1.1, distance=1.5,
                             heading=0.78, dx_norm=0.3, dy_norm=0.35,
                             altitude=10.0, target_valid=True)
    cmd = fsm.update(g_found, drone)

    print("\n--- Cycle 3 : Approche finale (dist=0.2m) → LANDING ---")
    g_close = GuidanceOutput(dx=0.1, dy=0.1, distance=0.2,
                             heading=0.1, dx_norm=0.02, dy_norm=0.02,
                             altitude=10.0, target_valid=True)
    cmd = fsm.update(g_close, drone)

    print("\n--- Cycle 4 : Descent (alt=0.4m) → LANDED ---")
    drone.altitude_m = 0.4
    cmd = fsm.update(g_close, drone)

    print(f"\n{fsm.status_summary()}")
