"""
person_tracker.py
=================
Rastreador con Identidad Persistente optimizado para Corta y Larga Distancia
en el modo "Sigueme" del DJI Mavic Mini 1.

Mejoras v2 (Largo Alcance):
- Soporta personas muy lejanas (desde 4% de la altura de pantalla, ~25-30 metros reales!).
- Emparejamiento adaptativo por escala: cuando la persona esta lejos y su caja es chica,
  un paso lateral ya no tumba el score porque pondera distancia cinematica normalizada
  en lugar de depender solo de IoU estricto.
"""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np
import cv2


@dataclass
class DetectionBox:
    """Caja normalizada [0.0 .. 1.0] devuelta por YOLO11n."""
    label: str           # 'person', 'smoke', 'fire'
    confidence: float
    cx: float            # Centro X [0..1]
    cy: float            # Centro Y [0..1]
    w: float             # Ancho [0..1]
    h: float             # Alto [0..1]

    @property
    def x1(self) -> float:
        return max(0.0, self.cx - self.w * 0.5)

    @property
    def y1(self) -> float:
        return max(0.0, self.cy - self.h * 0.5)

    @property
    def x2(self) -> float:
        return min(1.0, self.cx + self.w * 0.5)

    @property
    def y2(self) -> float:
        return min(1.0, self.cy + self.h * 0.5)


@dataclass
class TrackedTarget:
    target_id: int
    cx: float
    cy: float
    w: float
    h: float
    vx: float
    vy: float
    confidence: float
    is_coasting: bool  # True si esta prediciendo posicion durante una oclusion breve


def compute_iou(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b

    ix1 = max(ax1, bx1)
    iy1 = max(ay1, by1)
    ix2 = min(ax2, bx2)
    iy2 = min(ay2, by2)

    iw = max(0.0, ix2 - ix1)
    ih = max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0

    area_a = max(1e-6, (ax2 - ax1) * (ay2 - ay1))
    area_b = max(1e-6, (bx2 - bx1) * (by2 - by1))
    return inter / (area_a + area_b - inter)


class TargetPersonTracker:
    """
    Engancha a una persona especifica (incluso a larga distancia) al activar 'Sigueme'
    y mantiene su ID frente a distractores u oclusiones breves.
    """

    def __init__(self, max_coast_seconds: float = 1.4) -> None:
        self.max_coast_seconds = max_coast_seconds
        self._locked: bool = False
        self._target_id: int = 0
        self._cx: float = 0.5
        self._cy: float = 0.5
        self._w: float = 0.10
        self._h: float = 0.20
        self._vx: float = 0.0
        self._vy: float = 0.0
        self._lost_time: float = 0.0
        self._ref_hist: np.ndarray | None = None

    @property
    def is_locked(self) -> bool:
        return self._locked

    def reset(self) -> None:
        self._locked = False
        self._vx = 0.0
        self._vy = 0.0
        self._lost_time = 0.0
        self._ref_hist = None

    def _extract_torso_histogram(self, frame_bgr: np.ndarray | None, box: DetectionBox) -> np.ndarray | None:
        if frame_bgr is None or frame_bgr.size == 0:
            return None
        fh, fw = frame_bgr.shape[:2]
        tx1 = int(max(0, (box.cx - box.w * 0.30) * fw))
        tx2 = int(min(fw, (box.cx + box.w * 0.30) * fw))
        ty1 = int(max(0, (box.y1 + box.h * 0.16) * fh))
        ty2 = int(min(fh, (box.y1 + box.h * 0.58) * fh))

        # Soportar personas muy lejanas (recortes desde 5x5 pixeles!)
        if (tx2 - tx1) < 5 or (ty2 - ty1) < 5:
            return None

        roi_hsv = cv2.cvtColor(frame_bgr[ty1:ty2, tx1:tx2], cv2.COLOR_BGR2HSV)
        hist = cv2.calcHist([roi_hsv], [0, 1], None, [16, 16], [0, 180, 0, 256])
        cv2.normalize(hist, hist, alpha=0, beta=1, norm_type=cv2.NORM_MINMAX)
        return hist

    def update(
        self,
        person_detections: list[DetectionBox],
        dt: float,
        frame_bgr: np.ndarray | None = None,
    ) -> TrackedTarget | None:
        dt = max(1e-3, dt)

        # Caso 1: Enganchar por primera vez -> prioriza cercania a la mira central sin discriminar lejanos!
        if not self._locked:
            if not person_detections:
                return None
            best = min(
                person_detections,
                key=lambda d: ((d.cx - 0.5) ** 2 + (d.cy - 0.5) ** 2) - 0.08 * d.confidence,
            )
            self._locked = True
            self._target_id += 1
            self._cx, self._cy, self._w, self._h = best.cx, best.cy, best.w, best.h
            self._vx, self._vy = 0.0, 0.0
            self._lost_time = 0.0
            self._ref_hist = self._extract_torso_histogram(frame_bgr, best)
            return TrackedTarget(
                target_id=self._target_id,
                cx=self._cx,
                cy=self._cy,
                w=self._w,
                h=self._h,
                vx=0.0,
                vy=0.0,
                confidence=best.confidence,
                is_coasting=False,
            )

        # Caso 2: Predecir posicion actual
        pred_cx = max(0.03, min(0.97, self._cx + self._vx * dt))
        pred_cy = max(0.03, min(0.97, self._cy + self._vy * dt))
        pred_rect = (
            pred_cx - self._w * 0.5,
            pred_cy - self._h * 0.5,
            pred_cx + self._w * 0.5,
            pred_cy + self._h * 0.5,
        )

        best_match: DetectionBox | None = None
        best_score = -1.0

        # Si el objetivo es pequeno/lejano (h < 0.16), IoU cae rapido con poco movimiento;
        # damos mas peso a cercania espacial + apariencia + consistencia de escala
        is_far_target = self._h < 0.16
        w_iou = 0.20 if is_far_target else 0.42
        w_spatial = 0.50 if is_far_target else 0.33
        w_app = 0.30 if is_far_target else 0.25

        for cand in person_detections:
            cand_rect = (cand.x1, cand.y1, cand.x2, cand.y2)
            iou = compute_iou(pred_rect, cand_rect)
            center_dist = ((cand.cx - pred_cx) ** 2 + (cand.cy - pred_cy) ** 2) ** 0.5
            spatial_score = max(0.0, 1.0 - center_dist * 2.4)

            if iou < 0.02 and center_dist > 0.34:
                continue

            # Consistencia de tamano (evita saltar de una persona a 15m a otra pegada a 2m)
            size_ratio = min(cand.h, self._h) / max(1e-4, max(cand.h, self._h))
            if size_ratio < 0.35 and iou < 0.05:
                continue

            appearance_score = 0.55
            if self._ref_hist is not None and frame_bgr is not None:
                cand_hist = self._extract_torso_histogram(frame_bgr, cand)
                if cand_hist is not None:
                    corr = cv2.compareHist(self._ref_hist, cand_hist, cv2.HISTCMP_CORREL)
                    appearance_score = max(0.0, min(1.0, (corr + 1.0) * 0.5))

            total_score = (w_iou * iou) + (w_spatial * spatial_score) + (w_app * appearance_score)
            if total_score > best_score:
                best_score = total_score
                best_match = cand

        if best_match is not None and best_score >= 0.22:
            inst_vx = (best_match.cx - self._cx) / dt
            inst_vy = (best_match.cy - self._cy) / dt
            self._vx = 0.70 * self._vx + 0.30 * inst_vx
            self._vy = 0.70 * self._vy + 0.30 * inst_vy
            # Suavizar posicion y caja para evitar micro-vibraciones en los joysticks
            self._cx = 0.35 * self._cx + 0.65 * best_match.cx
            self._cy = 0.35 * self._cy + 0.65 * best_match.cy
            self._w = 0.72 * self._w + 0.28 * best_match.w
            self._h = 0.72 * self._h + 0.28 * best_match.h
            self._lost_time = 0.0

            new_hist = self._extract_torso_histogram(frame_bgr, best_match)
            if new_hist is not None:
                if self._ref_hist is None:
                    self._ref_hist = new_hist
                else:
                    self._ref_hist = 0.92 * self._ref_hist + 0.08 * new_hist

            return TrackedTarget(
                target_id=self._target_id,
                cx=self._cx,
                cy=self._cy,
                w=self._w,
                h=self._h,
                vx=self._vx,
                vy=self._vy,
                confidence=best_match.confidence,
                is_coasting=False,
            )

        # Caso 3: Coasting ante oclusion breve o parpadeo a larga distancia
        self._lost_time += dt
        if self._lost_time <= self.max_coast_seconds:
            self._vx *= 0.85
            self._vy *= 0.85
            self._cx = pred_cx
            self._cy = pred_cy
            return TrackedTarget(
                target_id=self._target_id,
                cx=self._cx,
                cy=self._cy,
                w=self._w,
                h=self._h,
                vx=self._vx,
                vy=self._vy,
                confidence=0.35,
                is_coasting=True,
            )

        self.reset()
        return None
