"""
vision_pipeline.py
==================
Pipeline Escalonado de Vision Artificial de Largo Alcance (Staggered HD + Smart 2x Zoom).

Mejoras v2 (Deteccion Lejana):
1. Inferencia panoramica en HD 16:9 (960x544) con umbral sensible (conf=0.22) para captar
   personas alejadas que antes se perdian a 640x384.
2. Teleobjetivo Digital Inteligente 2x (Smart Far-Crop): cuando estas en modo Sigueme y
   no hay nadie cerca o la persona esta muy lejos (h < 0.20), recorta la region central/objetivo
   en resolucion nativa sin comprimir y corre una pasada enfocada, duplicando el alcance real
   de reconocimiento (detecta personas de hasta 4-5% de la altura de imagen, ~25-30m!).
"""

from __future__ import annotations

import os
import time
import cv2
import numpy as np

from person_tracker import DetectionBox, compute_iou


class StaggeredVisionPipeline:
    """
    Ejecuta YOLO11n con soporte de largo alcance + escudo frontal de flujo optico TTC.
    """

    def __init__(
        self,
        person_model_path: str = "yolo11n.pt",
        fire_model_path: str = "yolo11n_fire_smoke.pt",
        yolo_target_fps: float = 15.0,
        depth_target_fps: float = 6.0,
        enable_heuristic_fire_demo: bool = True,
        enable_far_zoom: bool = True,
    ) -> None:
        self.yolo_interval = 1.0 / max(1.0, yolo_target_fps)
        self.depth_interval = 1.0 / max(1.0, depth_target_fps)
        self.enable_heuristic_fire_demo = enable_heuristic_fire_demo
        self.enable_far_zoom = enable_far_zoom
        self.far_zoom_active_last_frame = False

        self._last_yolo_ts: float = 0.0
        self._last_depth_ts: float = 0.0

        self._cached_detections: list[DetectionBox] = []
        self._cached_hazard_score: float = 0.0
        self._cached_depth_heatmap: np.ndarray | None = None
        self._prev_gray_small: np.ndarray | None = None

        self._person_model = None
        self._fire_model = None
        self.yolo_ready = False

        self._try_load_models(person_model_path, fire_model_path)

    def _try_load_models(self, person_model_path: str, fire_model_path: str) -> None:
        try:
            from ultralytics import YOLO

            self._person_model = YOLO(person_model_path)
            self.yolo_ready = True
            if os.path.exists(fire_model_path):
                self._fire_model = YOLO(fire_model_path)
        except Exception as exc:
            print(f"[VisionPipeline] Modo ligero sin pesos YOLO locales ({exc}). Usando detector de respaldo.")
            self.yolo_ready = False

    def _run_person_yolo_wide(self, frame_bgr: np.ndarray) -> list[DetectionBox]:
        fh, fw = frame_bgr.shape[:2]
        dets: list[DetectionBox] = []
        if not self.yolo_ready or self._person_model is None:
            return dets

        # 960x544 (16:9 HD) detecta objetos lejanos con el doble de definicion que 640x384
        results = self._person_model.predict(
            frame_bgr,
            imgsz=(544, 960),
            conf=0.22,
            classes=[0],
            verbose=False,
        )
        for r in results:
            if r.boxes is None:
                continue
            for b in r.boxes:
                x1, y1, x2, y2 = b.xyxy[0].tolist()
                dets.append(
                    DetectionBox(
                        label="person",
                        confidence=float(b.conf[0].item()),
                        cx=((x1 + x2) * 0.5) / fw,
                        cy=((y1 + y2) * 0.5) / fh,
                        w=(x2 - x1) / fw,
                        h=(y2 - y1) / fh,
                    )
                )
        return dets

    def _run_person_telephoto_crop(
        self,
        frame_bgr: np.ndarray,
        focus_cx: float = 0.5,
        focus_cy: float = 0.5,
    ) -> list[DetectionBox]:
        """
        Recorta una ventana 2x alrededor del foco (centro de la camara o ultima posicion lejana)
        y corre YOLO sin perdida por submuestreo, remapeando las cajas al frame completo.
        """
        fh, fw = frame_bgr.shape[:2]
        if not self.yolo_ready or self._person_model is None or fw < 320 or fh < 240:
            return []

        crop_w = fw // 2
        crop_h = fh // 2
        cx_px = int(np.clip(focus_cx * fw, crop_w // 2, fw - crop_w // 2))
        cy_px = int(np.clip(focus_cy * fh, crop_h // 2, fh - crop_h // 2))

        x0 = cx_px - crop_w // 2
        y0 = cy_px - crop_h // 2
        crop_bgr = frame_bgr[y0 : y0 + crop_h, x0 : x0 + crop_w]

        results = self._person_model.predict(
            crop_bgr,
            imgsz=(384, 640),
            conf=0.20,
            classes=[0],
            verbose=False,
        )

        zoom_dets: list[DetectionBox] = []
        for r in results:
            if r.boxes is None:
                continue
            for b in r.boxes:
                lx1, ly1, lx2, ly2 = b.xyxy[0].tolist()
                # Ignorar cajas truncadas justo en el borde del recorte
                if lx1 <= 2 or ly1 <= 2 or lx2 >= (crop_w - 2) or ly2 >= (crop_h - 2):
                    continue
                gx1, gy1 = x0 + lx1, y0 + ly1
                gx2, gy2 = x0 + lx2, y0 + ly2
                zoom_dets.append(
                    DetectionBox(
                        label="person",
                        confidence=float(b.conf[0].item()),
                        cx=((gx1 + gx2) * 0.5) / fw,
                        cy=((gy1 + gy2) * 0.5) / fh,
                        w=(gx2 - gx1) / fw,
                        h=(gy2 - gy1) / fh,
                    )
                )
        return zoom_dets

    @staticmethod
    def _merge_person_detections(
        wide_dets: list[DetectionBox], zoom_dets: list[DetectionBox]
    ) -> list[DetectionBox]:
        if not zoom_dets:
            return wide_dets
        merged = list(wide_dets)
        for zd in zoom_dets:
            z_rect = (zd.x1, zd.y1, zd.x2, zd.y2)
            duplicate = False
            for i, wd in enumerate(merged):
                if wd.label != "person":
                    continue
                w_rect = (wd.x1, wd.y1, wd.x2, wd.y2)
                if compute_iou(z_rect, w_rect) > 0.40:
                    # Conservar la de mayor confianza/precision (usualmente el teleobjetivo 2x)
                    if zd.confidence > wd.confidence:
                        merged[i] = zd
                    duplicate = True
                    break
            if not duplicate:
                merged.append(zd)
        return merged

    def process_frame(
        self,
        frame_bgr: np.ndarray,
        drone_is_advancing: bool = True,
        long_range_person_focus: tuple[float, float] | None = (0.5, 0.5),
        extra_synthetic_boxes: list[DetectionBox] | None = None,
        synthetic_wall_proximity: float = 0.0,
    ) -> tuple[list[DetectionBox], float, np.ndarray]:
        now = time.perf_counter()
        fh, fw = frame_bgr.shape[:2]

        if (now - self._last_yolo_ts) >= self.yolo_interval:
            self._last_yolo_ts = now
            dets = self._run_person_yolo_wide(frame_bgr)

            # Activar Teleobjetivo Digital 2x si buscamos persona lejana y no hay nadie grande en pantalla
            max_person_h = max((d.h for d in dets), default=0.0)
            if (
                self.enable_far_zoom
                and long_range_person_focus is not None
                and max_person_h < 0.22
            ):
                fx, fy = long_range_person_focus
                zoom_dets = self._run_person_telephoto_crop(frame_bgr, fx, fy)
                dets = self._merge_person_detections(dets, zoom_dets)
                self.far_zoom_active_last_frame = True
            else:
                self.far_zoom_active_last_frame = False

            # Modelo de fuego/humo si existe o detector auxiliar de llama
            if self._fire_model is not None:
                f_results = self._fire_model.predict(
                    frame_bgr, imgsz=(544, 960), conf=0.38, verbose=False
                )
                for r in f_results:
                    if r.boxes is None:
                        continue
                    names = r.names
                    for b in r.boxes:
                        x1, y1, x2, y2 = b.xyxy[0].tolist()
                        cls_id = int(b.cls[0].item())
                        raw_name = str(names.get(cls_id, "smoke")).lower()
                        lbl = "fire" if "fire" in raw_name or "flame" in raw_name else "smoke"
                        conf_val = float(b.conf[0].item())
                        box_y1 = y1 / fh
                        box_cy = ((y1 + y2) * 0.5) / fh
                        # Filtro Anti-Nubes de Horizonte: descartar 'smoke' pegado al borde superior del cielo
                        if lbl == "smoke" and box_y1 < 0.03 and box_cy < 0.22 and conf_val < 0.75:
                            continue
                        dets.append(
                            DetectionBox(
                                label=lbl,
                                confidence=conf_val,
                                cx=((x1 + x2) * 0.5) / fw,
                                cy=box_cy,
                                w=(x2 - x1) / fw,
                                h=(y2 - y1) / fh,
                            )
                        )
            elif self.enable_heuristic_fire_demo:
                flame_box = self._detect_bright_flame_candidate(frame_bgr)
                if flame_box is not None:
                    dets.append(flame_box)

            self._cached_detections = dets

        all_detections = list(self._cached_detections)
        if extra_synthetic_boxes:
            all_detections.extend(extra_synthetic_boxes)

        effective_depth_interval = (
            self.depth_interval if drone_is_advancing else self.depth_interval * 2.5
        )
        if (now - self._last_depth_ts) >= effective_depth_interval or self._cached_depth_heatmap is None:
            self._last_depth_ts = now
            hazard, heatmap = self._compute_frontal_shield(frame_bgr, synthetic_wall_proximity)
            self._cached_hazard_score = hazard
            self._cached_depth_heatmap = heatmap
        elif synthetic_wall_proximity > 0.0:
            self._cached_hazard_score = max(self._cached_hazard_score, synthetic_wall_proximity)

        return all_detections, self._cached_hazard_score, self._cached_depth_heatmap

    def _detect_bright_flame_candidate(self, frame_bgr: np.ndarray) -> DetectionBox | None:
        fh, fw = frame_bgr.shape[:2]
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (8, 175, 225), (32, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        largest = max(contours, key=cv2.contourArea)
        area_ratio = cv2.contourArea(largest) / float(fw * fh)
        if area_ratio < 0.004 or area_ratio > 0.25:
            return None

        x, y, w, h = cv2.boundingRect(largest)
        return DetectionBox(
            label="fire",
            confidence=0.78,
            cx=(x + w * 0.5) / fw,
            cy=(y + h * 0.5) / fh,
            w=w / fw,
            h=h / fh,
        )

    def _compute_frontal_shield(
        self, frame_bgr: np.ndarray, synthetic_wall_proximity: float = 0.0
    ) -> tuple[float, np.ndarray]:
        small_w, small_h = 160, 90
        small_bgr = cv2.resize(frame_bgr, (small_w, small_h), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(small_bgr, cv2.COLOR_BGR2GRAY)

        expansion_score = 0.0
        flow_mag_map = np.zeros((small_h, small_w), dtype=np.float32)

        if self._prev_gray_small is not None:
            flow = cv2.calcOpticalFlowFarneback(
                self._prev_gray_small,
                gray,
                None,
                pyr_scale=0.5,
                levels=2,
                winsize=13,
                iterations=2,
                poly_n=5,
                poly_sigma=1.1,
                flags=0,
            )
            rx1, rx2 = int(small_w * 0.28), int(small_w * 0.72)
            ry1, ry2 = int(small_h * 0.22), int(small_h * 0.78)
            sub_flow = flow[ry1:ry2, rx1:rx2]

            yy, xx = np.mgrid[ry1:ry2, rx1:rx2]
            dx = (xx - small_w * 0.5).astype(np.float32)
            dy = (yy - small_h * 0.5).astype(np.float32)
            norm = np.sqrt(dx * dx + dy * dy) + 1e-4
            ux, uy = dx / norm, dy / norm

            radial_outward = sub_flow[..., 0] * ux + sub_flow[..., 1] * uy
            positive_div = np.mean(np.clip(radial_outward, 0.0, 8.0))
            expansion_score = float(np.clip(positive_div / 2.2, 0.0, 1.0))

            mag = np.sqrt(flow[..., 0] ** 2 + flow[..., 1] ** 2)
            flow_mag_map = np.clip(mag / 6.0, 0.0, 1.0)

        self._prev_gray_small = gray

        y_grad = np.linspace(0.15, 0.65, small_h, dtype=np.float32)[:, None]
        prox_map = np.clip(0.35 * y_grad + 0.65 * flow_mag_map, 0.0, 1.0)

        if synthetic_wall_proximity > 0.0:
            cx1, cx2 = int(small_w * 0.25), int(small_w * 0.75)
            cy1, cy2 = int(small_h * 0.18), int(small_h * 0.82)
            prox_map[cy1:cy2, cx1:cx2] = np.maximum(
                prox_map[cy1:cy2, cx1:cx2], synthetic_wall_proximity
            )

        raw_hazard = max(expansion_score, synthetic_wall_proximity)
        smoothed_hazard = 0.55 * raw_hazard + 0.45 * self._cached_hazard_score

        heatmap_u8 = np.uint8(prox_map * 255)
        heatmap_bgr = cv2.applyColorMap(heatmap_u8, cv2.COLORMAP_TURBO)
        return float(round(smoothed_hazard, 3)), heatmap_bgr
