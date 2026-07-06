# =========================================================
# GUIDANCE CONTROLLER
# Drone Emergency Landing System
# Input  : LandingPoint (x_norm, y_norm) + telemetry
# Output : dx, dy, distance, heading → FlightStateMachine
# =========================================================

import math
import time
import numpy as np
from dataclasses import dataclass, field
from typing import Optional
from decision_module import LandingPoint

# =========================================================
# CONFIG
# =========================================================

# Caméra — Field of View (degrés → radians en interne)
# Adapter selon le modèle de caméra utilisé :
#   - Caméra USB réelle       : HFOV=90°, VFOV=67.5° (valeurs ci-dessous)
#   - Caméra Gazebo (iris)    : HFOV=80°, VFOV=60°  (typical Gazebo camera plugin)
#   - Pi Camera v2            : HFOV=62°, VFOV=48.8°
CAM_HFOV_DEG = 90.0        # FOV horizontal caméra
CAM_VFOV_DEG = 67.5        # FOV vertical caméra

# Gains PD pour le calcul de dx, dy
KP_XY     = 1.0            # gain proportionnel position XY
KD_XY     = 0.05           # gain dérivé (amortissement)

# Seuils de transition d'état
DIST_THRESHOLD_GUIDING  = 0.15   # m : en-dessous → GUIDING → LANDING
DIST_THRESHOLD_LANDING  = 0.05   # m : en-dessous → LANDING

# Altitude de référence (m) — typique pour estimation métrique
DEFAULT_ALTITUDE = 10.0

# =========================================================
# DATA STRUCTURES
# =========================================================

@dataclass
class DroneState:
    """Télémétrie drone (MAVLink / PX4)"""
    altitude_m: float = DEFAULT_ALTITUDE   # altitude AGL (m)
    velocity_x: float = 0.0               # vitesse body frame (m/s)
    velocity_y: float = 0.0
    velocity_z: float = 0.0
    yaw_rad: float    = 0.0               # cap actuel (rad)
    timestamp: float  = field(default_factory=time.time)

@dataclass
class GuidanceOutput:
    """
    Données de guidage envoyées à la FlightStateMachine.
    Toutes les distances en mètres, angles en radians.
    """
    dx: float          # erreur latérale (m)  positif = droite caméra
    dy: float          # erreur longitudinale (m)  positif = avant caméra
    distance: float    # distance euclidienne au point cible (m)
    heading: float     # cap requis (rad, référence Nord ou body frame)

    # Extras utiles pour le FSM
    dx_norm: float     # erreur normalisée [-1, 1]
    dy_norm: float     # erreur normalisée [-1, 1]
    altitude: float    # altitude courante
    target_valid: bool # point cible valide
    timestamp: float = field(default_factory=time.time)

    def __str__(self):
        return (
            f"GuidanceOutput("
            f"dx={self.dx:+.3f}m  dy={self.dy:+.3f}m  "
            f"dist={self.distance:.3f}m  hdg={math.degrees(self.heading):+.1f}°  "
            f"valid={self.target_valid})"
        )

# =========================================================
# GUIDANCE CONTROLLER
# =========================================================

class GuidanceController:
    """
    Reçoit le LandingPoint (coordonnées image normalisées)
    et la télémétrie drone, calcule dx, dy, distance, heading.

    Architecture :
        1. Projection image → distance métrique (FOV + altitude)
        2. Calcul d'erreur PD (avec historique dérivé)
        3. Calcul du cap (heading) vers le point cible
        4. Émission GuidanceOutput
    """

    def __init__(self,
                 cam_hfov_deg: float = CAM_HFOV_DEG,
                 cam_vfov_deg: float = CAM_VFOV_DEG,
                 kp: float = KP_XY,
                 kd: float = KD_XY):

        self.cam_hfov = math.radians(cam_hfov_deg)
        self.cam_vfov = math.radians(cam_vfov_deg)
        self.kp       = kp
        self.kd       = kd

        # Historique pour dérivée
        self._prev_dx_norm: float = 0.0
        self._prev_dy_norm: float = 0.0
        self._prev_time: float    = time.time()

        print(f"[GuidanceController] Init  FOV=({cam_hfov_deg}°, {cam_vfov_deg}°)  "
              f"Kp={kp}  Kd={kd}")

    # --------------------------------------------------
    # STEP 1 — Projection image → mètres
    # --------------------------------------------------
    def _project_to_metric(self,
                           x_norm: float,
                           y_norm: float,
                           altitude: float) -> tuple:
        """
        Convertit les coordonnées image normalisées [-1, 1]
        en erreur métrique (dx, dy) via la géométrie pinhole.

        x_norm > 0  → cible à droite  → dx > 0
        y_norm > 0  → cible en bas    → dy > 0 (avant en vue caméra nadir)

        dx = altitude * tan(x_norm * HFOV/2)
        dy = altitude * tan(y_norm * VFOV/2)
        """
        dx = altitude * math.tan(x_norm * self.cam_hfov / 2.0)
        dy = altitude * math.tan(y_norm * self.cam_vfov / 2.0)
        return dx, dy

    # --------------------------------------------------
    # STEP 2 — Calcul dx, dy (avec PD)
    # --------------------------------------------------
    def _compute_dx_dy(self,
                       x_norm: float,
                       y_norm: float,
                       altitude: float) -> tuple:
        """
        Applique un correcteur PD sur les erreurs normalisées
        avant de projeter en mètres.
        """
        now = time.time()
        dt  = max(now - self._prev_time, 1e-3)

        # Dérivée (amortit les oscillations)
        d_dx_norm = (x_norm - self._prev_dx_norm) / dt
        d_dy_norm = (y_norm - self._prev_dy_norm) / dt

        # PD en espace normalisé
        x_cmd = self.kp * x_norm + self.kd * d_dx_norm
        y_cmd = self.kp * y_norm + self.kd * d_dy_norm

        # Saturation [-1, 1]
        x_cmd = float(np.clip(x_cmd, -1.0, 1.0))
        y_cmd = float(np.clip(y_cmd, -1.0, 1.0))

        # Historique
        self._prev_dx_norm = x_norm
        self._prev_dy_norm = y_norm
        self._prev_time    = now

        # Projection métrique
        dx, dy = self._project_to_metric(x_cmd, y_cmd, altitude)
        return dx, dy, x_cmd, y_cmd

    # --------------------------------------------------
    # STEP 3 — Distance euclidienne
    # --------------------------------------------------
    def _compute_distance(self, dx: float, dy: float) -> float:
        return math.sqrt(dx**2 + dy**2)

    # --------------------------------------------------
    # STEP 4 — Heading vers le point cible
    # --------------------------------------------------
    def _compute_heading(self, dx: float, dy: float,
                         current_yaw: float) -> float:
        """
        Calcule le cap requis (rad) vers le point cible
        dans le repère body frame (relatif au yaw actuel).

        heading = atan2(dx, dy)  (convention NED : avant = +Y)
        heading_abs = heading_rel + yaw_actuel
        """
        heading_rel = math.atan2(dx, dy)           # relatif caméra
        heading_abs = heading_rel + current_yaw    # absolu (NED)

        # Normalisation [-π, π]
        heading_abs = (heading_abs + math.pi) % (2 * math.pi) - math.pi
        return heading_abs

    # --------------------------------------------------
    # MAIN COMPUTE
    # --------------------------------------------------
    def compute(self,
                landing_point: Optional[LandingPoint],
                drone_state: DroneState) -> GuidanceOutput:
        """
        Calcule et retourne les données de guidage.

        Args:
            landing_point : sortie du DecisionModule (peut être None)
            drone_state   : télémétrie courante du drone

        Returns:
            GuidanceOutput avec dx, dy, distance, heading
        """
        if landing_point is None or not landing_point.valid:
            # Pas de point valide → rester sur place (dx=dy=0)
            return GuidanceOutput(
                dx=0.0, dy=0.0,
                distance=float("inf"),
                heading=drone_state.yaw_rad,
                dx_norm=0.0, dy_norm=0.0,
                altitude=drone_state.altitude_m,
                target_valid=False,
            )

        # ── Calcul dx, dy (PD projeté en mètres) ──────────
        dx, dy, x_cmd, y_cmd = self._compute_dx_dy(
            landing_point.x_norm,
            landing_point.y_norm,
            drone_state.altitude_m,
        )

        # ── Distance ───────────────────────────────────────
        distance = self._compute_distance(dx, dy)

        # ── Heading ────────────────────────────────────────
        heading = self._compute_heading(dx, dy, drone_state.yaw_rad)

        output = GuidanceOutput(
            dx=round(dx, 4),
            dy=round(dy, 4),
            distance=round(distance, 4),
            heading=round(heading, 4),
            dx_norm=round(x_cmd, 4),
            dy_norm=round(y_cmd, 4),
            altitude=drone_state.altitude_m,
            target_valid=True,
        )

        return output

    def reset(self):
        """Réinitialise l'historique dérivé"""
        self._prev_dx_norm = 0.0
        self._prev_dy_norm = 0.0
        self._prev_time    = time.time()
        print("[GuidanceController] Reset")


# =========================================================
# STANDALONE TEST
# =========================================================
if __name__ == "__main__":
    print("=== TEST GuidanceController ===\n")
    from decision_module import LandingPoint

    gc = GuidanceController()

    # Simuler un point d'atterrissage légèrement à droite et devant
    lp = LandingPoint(
        x_norm=0.3, y_norm=0.2,
        x_px=208, y_px=192,
        confidence=0.82,
        safe_area_px=25000,
        clearance_radius=45.0,
        valid=True
    )

    state = DroneState(altitude_m=8.0, yaw_rad=0.0)

    print(f"Landing Point normalisé : ({lp.x_norm}, {lp.y_norm})")
    print(f"Altitude                : {state.altitude_m} m\n")

    for i in range(3):
        out = gc.compute(lp, state)
        print(f"[t={i}] {out}")
        time.sleep(0.1)
        # Simuler réduction de l'erreur
        lp.x_norm *= 0.5
        lp.y_norm *= 0.5

    print("\nTest point invalide :")
    out_inv = gc.compute(None, state)
    print(f"  {out_inv}")
