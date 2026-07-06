# =========================================================
# DECISION MODULE — Safe Zone Analysis
# Drone Emergency Landing System
# Pipeline: ONNX Inference → CC Analysis → Landing Point
# =========================================================

import cv2
import time
import numpy as np
import onnxruntime as ort
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple
import math

# =========================================================
# CONFIG
# =========================================================

IMG_SIZE = 320
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD  = np.array([0.229, 0.224, 0.225], dtype=np.float32)

SIGMOID_THRESHOLD = 0.5       # seuil de binarisation
MIN_SAFE_AREA_PX  = 500       # surface min zone safe (pixels)
MARGIN_RATIO      = 0.05      # marge bord image (5%)

# =========================================================
# DATA STRUCTURES
# =========================================================

@dataclass
class LandingPoint:
    """Point d'atterrissage optimal en coordonnées normalisées [-1, 1]"""
    x_norm: float          # position X normalisée [-1, 1]
    y_norm: float          # position Y normalisée [-1, 1]
    x_px: int              # position X en pixels (image 320x320)
    y_px: int              # position Y en pixels
    confidence: float      # score de confiance [0, 1]
    safe_area_px: int      # surface zone safe (pixels)
    clearance_radius: float  # rayon dégagé autour du point (pixels)
    valid: bool            # point valide pour atterrissage

@dataclass
class DecisionOutput:
    """Sortie complète du module de décision"""
    landing_point: Optional[LandingPoint]
    safe_mask: np.ndarray          # masque binaire [H, W]
    inference_time_ms: float
    analysis_time_ms: float
    total_safe_ratio: float        # % pixels safe
    status: str                    # "SAFE_FOUND" | "NO_SAFE_ZONE" | "ERROR"

# =========================================================
# INFERENCE ENGINE  (ONNX INT8)
# =========================================================

class InferenceEngine:
    """Wrapper ONNX Runtime — optimisé CPU (Pi 4 : 4 cores)"""

    def __init__(self, model_path: str, num_threads: int = 4):
        self.model_path = model_path
        sess_options = ort.SessionOptions()
        sess_options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        sess_options.intra_op_num_threads = num_threads

        self.session = ort.InferenceSession(
            model_path,
            sess_options=sess_options,
            providers=["CPUExecutionProvider"],
        )
        print(f"[InferenceEngine] Modele charge : {model_path}")

    def preprocess(self, image_bgr: np.ndarray) -> np.ndarray:
        """BGR image → normalized tensor [1, 3, H, W]"""
        img_rgb = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)
        img_resized = cv2.resize(img_rgb, (IMG_SIZE, IMG_SIZE))
        img_f32 = img_resized.astype(np.float32) / 255.0
        img_norm = (img_f32 - MEAN) / STD
        return img_norm.transpose(2, 0, 1)[np.newaxis].astype(np.float32)

    def infer(self, image_bgr: np.ndarray) -> Tuple[np.ndarray, float]:
        """
        Retourne :
            safe_mask : np.ndarray bool [H, W]
            elapsed_ms : float
        """
        tensor = self.preprocess(image_bgr)

        t0 = time.time()
        logits = self.session.run(None, {"input": tensor})[0]  # [1, 1, H, W]
        elapsed_ms = (time.time() - t0) * 1000

        prob = 1.0 / (1.0 + np.exp(-logits[0, 0]))            # sigmoid
        safe_mask = prob > SIGMOID_THRESHOLD

        return safe_mask.astype(np.uint8), elapsed_ms

# =========================================================
# SAFE ZONE ANALYZER
# Pipeline: Connected Components → Largest Region
#           → Distance Transform → Landing Point Selection
#           → Validation
# =========================================================

class SafeZoneAnalyzer:

    def __init__(self,
                 min_area: int = MIN_SAFE_AREA_PX,
                 margin_ratio: float = MARGIN_RATIO):
        self.min_area     = min_area
        self.margin_ratio = margin_ratio

    # --------------------------------------------------
    # STEP 1 — Connected Components
    # --------------------------------------------------
    def _connected_components(self, safe_mask: np.ndarray):
        """Analyse les composantes connexes du masque binaire"""
        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(
            safe_mask, connectivity=8
        )
        return num_labels, labels, stats, centroids

    # --------------------------------------------------
    # STEP 2 — Largest Safe Region
    # --------------------------------------------------
    def _largest_safe_region(self, num_labels, labels, stats):
        """
        Retourne l'indice de la plus grande composante connexe
        (index 0 = background, exclu)
        """
        if num_labels <= 1:
            return None, 0

        # stats[:, cv2.CC_STAT_AREA] = surface de chaque composante
        areas = stats[1:, cv2.CC_STAT_AREA]          # exclure background
        best_idx = int(np.argmax(areas)) + 1          # +1 car on a exclu 0
        best_area = int(areas[best_idx - 1])

        if best_area < self.min_area:
            return None, best_area

        return best_idx, best_area

    # --------------------------------------------------
    # STEP 3 — Distance Transform
    # --------------------------------------------------
    def _distance_transform(self, labels: np.ndarray, region_idx: int) -> np.ndarray:
        """
        Calcule la distance transform sur la région sélectionnée.
        Le maximum correspond au point le plus éloigné des bords (plus sûr).
        """
        region_mask = (labels == region_idx).astype(np.uint8)
        h, w = region_mask.shape
        pad = 1
        
        # Ajout d'une bordure noire pour que la distance soit calculée
        # par rapport aux vrais bords de l'image (évite que le point tombe sur la bordure)
        padded_mask = cv2.copyMakeBorder(region_mask, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=0)
        
        # Step 3 — Distance Transform (trouver le point le plus éloigné des obstacles)
        dist_map = cv2.distanceTransform(padded_mask, cv2.DIST_L2, 5)
        # Enlever le padding pour revenir à la taille originale
        dist_map = dist_map[pad:h+pad, pad:w+pad]

        # ── NOUVEAU : Gravité vers le centre ──
        # L'IA peut "halluciner" des obstacles sur les textures répétitives de Gazebo.
        # On ajoute un bonus mathématique (+30 pixels) au centre de l'image.
        # Ainsi, le drone préfère rester là où il est plutôt que de fuir vers un bord
        # juste parce que la zone y semble "légèrement" plus grande.
        y_grid, x_grid = np.ogrid[:h, :w]
        cy, cx = h // 2, w // 2
        dist_from_center = np.sqrt((x_grid - cx)**2 + (y_grid - cy)**2)
        max_dist = math.sqrt(cx**2 + cy**2)
        
        # Bonus allant de 30 (au centre) à 0 (aux coins)
        center_bias = 30.0 * (1.0 - (dist_from_center / max_dist))
        # On ajoute le bonus uniquement dans les zones sûres (dist_map > 0)
        dist_map[dist_map > 0] += center_bias[dist_map > 0].astype(np.float32)
        
        return dist_map

    # --------------------------------------------------
    # STEP 4 — Landing Point Selection
    # --------------------------------------------------
    def _select_landing_point(self, dist_map: np.ndarray) -> Tuple[int, int, float]:
        """
        Sélectionne le point d'atterrissage = maximum de la distance transform.
        Retourne (x_px, y_px, clearance_radius)
        """
        # Step 4 — Find Maximum Inscribed Circle
        min_val, max_val, min_loc, max_loc = cv2.minMaxLoc(dist_map)
        x_raw, y_raw = max_loc
        clearance_radius = float(max_val)

        # Lissage (EMA - Exponential Moving Average) pour éviter les sauts brutaux
        if not hasattr(self, 'ema_x') or self.ema_x is None:
            self.ema_x = float(x_raw)
            self.ema_y = float(y_raw)
        else:
            # Si le point saute de plus de 100 pixels d'un coup, on reset l'EMA
            if abs(x_raw - self.ema_x) > 100 or abs(y_raw - self.ema_y) > 100:
                self.ema_x = float(x_raw)
                self.ema_y = float(y_raw)
            else:
                alpha = 0.4  # 40% nouveau, 60% historique
                self.ema_x = alpha * x_raw + (1.0 - alpha) * self.ema_x
                self.ema_y = alpha * y_raw + (1.0 - alpha) * self.ema_y

        x_px = int(self.ema_x)
        y_px = int(self.ema_y)
        return x_px, y_px, clearance_radius

    # --------------------------------------------------
    # STEP 5 — Validation du point
    # --------------------------------------------------
    def _validate_point(self, x_px: int, y_px: int,
                        clearance_radius: float,
                        h: int, w: int) -> bool:
        """
        Valide le point si :
        - clearance_radius suffisant (> 10px)
        - pas en bord d'image (marge margin_ratio)
        """
        margin_x = int(w * self.margin_ratio)
        margin_y = int(h * self.margin_ratio)

        in_bounds = (
            x_px > margin_x and x_px < (w - margin_x) and
            y_px > margin_y and y_px < (h - margin_y)
        )
        sufficient_clearance = clearance_radius > 10.0

        return in_bounds and sufficient_clearance

    # --------------------------------------------------
    # MAIN ANALYSIS — appelée par DecisionModule
    # --------------------------------------------------
    def analyze(self, safe_mask: np.ndarray) -> Tuple[Optional[LandingPoint], float]:
        """
        Lance toute la pipeline d'analyse.
        Retourne (LandingPoint | None, elapsed_ms)
        """
        t0 = time.time()
        h, w = safe_mask.shape
        
        # Step 1 — Connected Components
        num_labels, labels, stats, centroids = self._connected_components(safe_mask)

        # Step 2 — Largest Safe Region
        region_idx, best_area = self._largest_safe_region(num_labels, labels, stats)

        if region_idx is None:
            elapsed_ms = (time.time() - t0) * 1000
            return None, elapsed_ms

        # Step 3 — Distance Transform
        dist_map = self._distance_transform(labels, region_idx)

        # Step 4 — Landing Point Selection
        x_px, y_px, clearance_radius = self._select_landing_point(dist_map)

        # Normalisation [-1, 1]
        x_norm = (x_px / w) * 2.0 - 1.0
        y_norm = (y_px / h) * 2.0 - 1.0

        # Step 5 — Validation
        valid = self._validate_point(x_px, y_px, clearance_radius, h, w)

        # Confiance proportionnelle à la clearance et à la surface
        max_possible_radius = min(h, w) / 2.0
        confidence = min(1.0, clearance_radius / max_possible_radius) * (
            min(1.0, best_area / (h * w))
        )

        landing_point = LandingPoint(
            x_norm=round(x_norm, 4),
            y_norm=round(y_norm, 4),
            x_px=x_px,
            y_px=y_px,
            confidence=round(confidence, 4),
            safe_area_px=best_area,
            clearance_radius=round(clearance_radius, 2),
            valid=valid,
        )

        elapsed_ms = (time.time() - t0) * 1000
        return landing_point, elapsed_ms

# =========================================================
# DECISION MODULE  (orchestrateur principal)
# Reçoit image BGR → retourne DecisionOutput
# =========================================================

class DecisionModule:
    """
    Interface principale du module de décision.

    Usage :
        dm = DecisionModule("model_optimized_int8.onnx")
        result = dm.process(image_bgr)
        if result.landing_point and result.landing_point.valid:
            # envoyer au GuidanceController
    """

    def __init__(self, onnx_model_path: str, num_threads: int = 4):
        self.engine   = InferenceEngine(onnx_model_path, num_threads)
        self.analyzer = SafeZoneAnalyzer()
        print("[DecisionModule] Pret\n")

    def process(self, image_bgr: np.ndarray) -> DecisionOutput:
        """Pipeline complète sur une image BGR."""
        try:
            # ── Inférence ──────────────────────────────────────
            safe_mask, infer_ms = self.engine.infer(image_bgr)
            total_safe_ratio = float(safe_mask.sum()) / safe_mask.size
            
            # ── Analyse du masque ──────────────────────────────
            t0 = time.time()
            landing_point, analysis_ms = self.analyzer.analyze(safe_mask)
            
            status = "SAFE_FOUND" if (landing_point and landing_point.valid) else "NO_SAFE_ZONE"

            return DecisionOutput(
                landing_point=landing_point,
                safe_mask=safe_mask,
                inference_time_ms=round(infer_ms, 2),
                analysis_time_ms=round(analysis_ms, 2),
                total_safe_ratio=round(total_safe_ratio, 4),
                status=status,
            )

        except Exception as e:
            print(f"[DecisionModule] ERROR: {e}")
            h, w = IMG_SIZE, IMG_SIZE
            return DecisionOutput(
                landing_point=None,
                safe_mask=np.zeros((h, w), dtype=np.uint8),
                inference_time_ms=0.0,
                analysis_time_ms=0.0,
                total_safe_ratio=0.0,
                status="ERROR",
            )

    def visualize(self, image_bgr: np.ndarray, result: DecisionOutput) -> np.ndarray:
        """Overlay de debug : masque safe + point d'atterrissage"""
        img_vis = cv2.resize(image_bgr, (IMG_SIZE, IMG_SIZE)).copy()
        overlay = img_vis.copy()

        # Masque safe en vert semi-transparent
        green = np.zeros_like(overlay)
        green[result.safe_mask == 1] = (0, 200, 0)
        img_vis = cv2.addWeighted(overlay, 0.6, green, 0.4, 0)

        # Point d'atterrissage
        if result.landing_point and result.landing_point.valid:
            lp = result.landing_point
            cv2.circle(img_vis, (lp.x_px, lp.y_px),
                       int(lp.clearance_radius), (0, 255, 255), 2)
            cv2.circle(img_vis, (lp.x_px, lp.y_px), 5, (0, 0, 255), -1)
            cv2.putText(img_vis,
                        f"LAND ({lp.x_norm:.2f},{lp.y_norm:.2f})",
                        (lp.x_px + 8, lp.y_px - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)

        # Status
        color = (0, 220, 0) if result.status == "SAFE_FOUND" else (0, 0, 220)
        cv2.putText(img_vis, result.status, (5, 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
        cv2.putText(img_vis,
                    f"Infer:{result.inference_time_ms:.0f}ms "
                    f"Safe:{result.total_safe_ratio*100:.1f}%",
                    (5, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)

        return img_vis


# =========================================================
# STANDALONE TEST (sans modèle — mock inference)
# =========================================================
if __name__ == "__main__":
    print("=== TEST DecisionModule (mock) ===\n")

    # Mock de l'engine pour tester sans fichier ONNX
    class MockDecisionModule(DecisionModule):
        def __init__(self):
            self.analyzer = SafeZoneAnalyzer()
            print("[MockDecisionModule] Mode test sans ONNX\n")

        def process(self, image_bgr):
            # Masque synthétique : zone safe au centre
            h, w = IMG_SIZE, IMG_SIZE
            safe_mask = np.zeros((h, w), dtype=np.uint8)
            safe_mask[80:240, 80:240] = 1      # carré central safe

            t0 = time.time()
            landing_point, analysis_ms = self.analyzer.analyze(safe_mask)
            infer_ms = 45.0  # simulé

            status = "SAFE_FOUND" if (landing_point and landing_point.valid) else "NO_SAFE_ZONE"
            return DecisionOutput(
                landing_point=landing_point,
                safe_mask=safe_mask,
                inference_time_ms=infer_ms,
                analysis_time_ms=analysis_ms,
                total_safe_ratio=float(safe_mask.sum()) / safe_mask.size,
                status=status,
            )

    dm = MockDecisionModule()
    fake_image = np.random.randint(0, 255, (480, 640, 3), dtype=np.uint8)
    result = dm.process(fake_image)

    print(f"Status           : {result.status}")
    print(f"Inference time   : {result.inference_time_ms:.1f} ms")
    print(f"Analysis time    : {result.analysis_time_ms:.1f} ms")
    print(f"Safe ratio       : {result.total_safe_ratio*100:.1f}%")
    if result.landing_point:
        lp = result.landing_point
        print(f"\nLanding Point:")
        print(f"  Position norm  : ({lp.x_norm}, {lp.y_norm})")
        print(f"  Position px    : ({lp.x_px}, {lp.y_px})")
        print(f"  Clearance      : {lp.clearance_radius:.1f} px")
        print(f"  Confidence     : {lp.confidence:.3f}")
        print(f"  Valid          : {lp.valid}")
