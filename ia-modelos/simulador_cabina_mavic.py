"""
simulador_cabina_mavic.py
=========================
Simulador Tactico de Cabina HUD v2 (estilo DJI Fly + Joysticks Interactivos Modo 2)
para calibrar y probar todos los movimientos del DJI Mavic Mini 1 antes de volar.

Novedades v2:
1. Joysticks Interactivos de Doble Via (Modo 2 estandar DJI):
   - ARRASTRA cualquiera de los dos joysticks directamente con el MOUSE en la pantalla!
   - O vuela con teclado sin lag de repeticion:
       Stick Izquierdo: [W / S] Subir/Bajar (Throttle) | [A / D] Girar Izq/Der (Yaw)
       Stick Derecho:   [Flechas Arriba/Abajo o I/K] Avanzar/Retroceder (Pitch)
                        [Flechas Izq/Der o J/L] Desplazar Izq/Der (Roll)
   - Retorno por resorte amortiguado + Curva Expo suave cuando sueltas las palancas,
     y toma de control manual instantanea si tocas los sticks mientras la IA vuela!
2. Reconocimiento de Largo Alcance en "Sigueme":
   - Captura webcam forzada a HD real (1280x720) + Teleobjetivo Digital 2x automatico.
   - Ajusta en vivo la distancia de seguimiento con [-] (mas lejos, hasta ~25m) y [+] (mas cerca).

Modos rapidos:
  [1] Patrulla 5x5m   [2] Busca Humo 360   [3] Sigueme (Largo Alcance)   [0] Hover Manual
  [-] Alejar Sigueme  [+] Acercar Sigueme  [Z] Test Humo  [X] Test Pared [V] Webcam/Arena
  [ESPACIO] Boton Rojo de Panico           [ESC] Salir
"""

from __future__ import annotations

import argparse
from collections import deque
import ctypes
import math
import sys
import time
import cv2
import numpy as np

from flight_controller_pid import VirtualStickCommand, apply_dji_expo
from person_tracker import DetectionBox
from state_machine import (
    DroneStateMachine,
    DroneTelemetry,
    FlightMode,
    ManualStickInput,
    StateMachineSnapshot,
)
from vision_pipeline import StaggeredVisionPipeline

WINDOW_TITLE = "DJI Mavic Mini 1 - Cabina Tactica IA v2 (Joysticks Modo 2)"
LEFT_STICK_CENTER = (125, 595)
RIGHT_STICK_CENTER = (1280 - 125, 595)
STICK_RADIUS = 78


class InteractiveDualJoystickRig:
    """
    Controlador fisico simulado Modo 2 DJI con:
    - Arrastre directo con el Mouse sobre cualquiera de los dos sticks en pantalla.
    - Lectura simultanea de teclas en Windows (GetAsyncKeyState) sin retardo del sistema.
    - Fisica de resorte centrado suave y suavizado visual a 60 FPS para ambos modos (IA y Manual).
    """

    # Codigos Virtual-Key estandar de Windows
    VK_W, VK_A, VK_S, VK_D = 0x57, 0x41, 0x53, 0x44
    VK_I, VK_J, VK_K, VK_L = 0x49, 0x4A, 0x4B, 0x4C
    VK_UP, VK_DOWN, VK_LEFT, VK_RIGHT = 0x26, 0x28, 0x25, 0x27

    def __init__(self) -> None:
        self._user32 = ctypes.windll.user32 if sys.platform == "win32" else None

        # Posicion actual de las palancas manuales [-1..1]
        self.manual_lx = 0.0  # Yaw
        self.manual_ly = 0.0  # Throttle
        self.manual_rx = 0.0  # Roll
        self.manual_ry = 0.0  # Pitch

        # Arrastre con mouse
        self._dragging_left = False
        self._dragging_right = False
        self._mouse_lx = 0.0
        self._mouse_ly = 0.0
        self._mouse_rx = 0.0
        self._mouse_ry = 0.0

        # Posicion visual interpolada en pantalla (para suavidad 60 FPS tanto en IA como en Manual)
        self.vis_lx = 0.0
        self.vis_ly = 0.0
        self.vis_rx = 0.0
        self.vis_ry = 0.0
        self.left_trail: deque[tuple[int, int]] = deque(maxlen=14)
        self.right_trail: deque[tuple[int, int]] = deque(maxlen=14)

    def on_mouse(self, event: int, x: int, y: int, flags: int, param) -> None:
        if event == cv2.EVENT_LBUTTONDOWN:
            if math.hypot(x - LEFT_STICK_CENTER[0], y - LEFT_STICK_CENTER[1]) <= STICK_RADIUS + 18:
                self._dragging_left = True
                self._update_mouse_stick(x, y, is_left=True)
            elif math.hypot(x - RIGHT_STICK_CENTER[0], y - RIGHT_STICK_CENTER[1]) <= STICK_RADIUS + 18:
                self._dragging_right = True
                self._update_mouse_stick(x, y, is_left=False)

        elif event == cv2.EVENT_MOUSEMOVE:
            if self._dragging_left:
                self._update_mouse_stick(x, y, is_left=True)
            if self._dragging_right:
                self._update_mouse_stick(x, y, is_left=False)

        elif event == cv2.EVENT_LBUTTONUP:
            self._dragging_left = False
            self._dragging_right = False
            self._mouse_lx = 0.0
            self._mouse_ly = 0.0
            self._mouse_rx = 0.0
            self._mouse_ry = 0.0

    def _update_mouse_stick(self, x: int, y: int, is_left: bool) -> None:
        cx, cy = LEFT_STICK_CENTER if is_left else RIGHT_STICK_CENTER
        eff_r = float(STICK_RADIUS - 14)
        dx = (x - cx) / eff_r
        dy = (cy - y) / eff_r  # Arriba es positivo
        mag = math.hypot(dx, dy)
        if mag > 1.0:
            dx /= mag
            dy /= mag
        if is_left:
            self._mouse_lx, self._mouse_ly = dx, dy
        else:
            self._mouse_rx, self._mouse_ry = dx, dy

    def _is_window_focused(self) -> bool:
        if self._user32 is None:
            return False
        hwnd = self._user32.FindWindowW(None, WINDOW_TITLE)
        return bool(hwnd and self._user32.GetForegroundWindow() == hwnd)

    def _key_down(self, vk: int) -> bool:
        if self._user32 is None:
            return False
        return bool(self._user32.GetAsyncKeyState(vk) & 0x8000)

    @staticmethod
    def _approach(current: float, target: float, rate: float, dt: float) -> float:
        diff = target - current
        step = rate * dt
        if abs(diff) <= step:
            return target
        return current + math.copysign(step, diff)

    def poll_manual_sticks(self, dt: float) -> ManualStickInput:
        target_lx, target_ly = 0.0, 0.0
        target_rx, target_ry = 0.0, 0.0

        if self._is_window_focused():
            if self._key_down(self.VK_D):
                target_lx += 1.0
            if self._key_down(self.VK_A):
                target_lx -= 1.0
            if self._key_down(self.VK_W):
                target_ly += 1.0
            if self._key_down(self.VK_S):
                target_ly -= 1.0

            if self._key_down(self.VK_RIGHT) or self._key_down(self.VK_L):
                target_rx += 1.0
            if self._key_down(self.VK_LEFT) or self._key_down(self.VK_J):
                target_rx -= 1.0
            if self._key_down(self.VK_UP) or self._key_down(self.VK_I):
                target_ry += 1.0
            if self._key_down(self.VK_DOWN) or self._key_down(self.VK_K):
                target_ry -= 1.0

        if self._dragging_left:
            target_lx, target_ly = self._mouse_lx, self._mouse_ly
        if self._dragging_right:
            target_rx, target_ry = self._mouse_rx, self._mouse_ry

        # Rampa progresiva al presionar (4.2/s) y retorno de resorte rapido pero suave al soltar (6.5/s)
        rate_lx = 9.0 if self._dragging_left else (4.2 if target_lx != 0.0 else 6.5)
        rate_ly = 9.0 if self._dragging_left else (4.2 if target_ly != 0.0 else 6.5)
        rate_rx = 9.0 if self._dragging_right else (4.2 if target_rx != 0.0 else 6.5)
        rate_ry = 9.0 if self._dragging_right else (4.2 if target_ry != 0.0 else 6.5)

        self.manual_lx = self._approach(self.manual_lx, target_lx, rate_lx, dt)
        self.manual_ly = self._approach(self.manual_ly, target_ly, rate_ly, dt)
        self.manual_rx = self._approach(self.manual_rx, target_rx, rate_rx, dt)
        self.manual_ry = self._approach(self.manual_ry, target_ry, rate_ry, dt)

        # Aplicar curva Expo tipo DJI RC para control fino milimetrico cerca del centro
        return ManualStickInput(
            yaw=apply_dji_expo(self.manual_lx, 0.35),
            throttle=apply_dji_expo(self.manual_ly, 0.30),
            roll=apply_dji_expo(self.manual_rx, 0.35),
            pitch=apply_dji_expo(self.manual_ry, 0.35),
        )

    def update_visual_needles(self, cmd: VirtualStickCommand, dt: float) -> None:
        target_lx = float(np.clip(cmd.yaw_visual_rate_norm, -1.0, 1.0))
        target_ly = float(np.clip(cmd.throttle / 0.60, -1.0, 1.0))
        target_rx = float(np.clip(cmd.roll / 0.85, -1.0, 1.0))
        target_ry = float(np.clip(cmd.pitch / 0.85, -1.0, 1.0))

        blend = 1.0 - math.pow(0.001, dt)  # Suavizado fluido independiente de FPS
        self.vis_lx += blend * (target_lx - self.vis_lx)
        self.vis_ly += blend * (target_ly - self.vis_ly)
        self.vis_rx += blend * (target_rx - self.vis_rx)
        self.vis_ry += blend * (target_ry - self.vis_ry)

        eff_r = STICK_RADIUS - 14
        lkx = int(LEFT_STICK_CENTER[0] + self.vis_lx * eff_r)
        lky = int(LEFT_STICK_CENTER[1] - self.vis_ly * eff_r)
        rkx = int(RIGHT_STICK_CENTER[0] + self.vis_rx * eff_r)
        rky = int(RIGHT_STICK_CENTER[1] - self.vis_ry * eff_r)
        self.left_trail.append((lkx, lky))
        self.right_trail.append((rkx, rky))


class VirtualAerialArena:
    """
    Escenario sintetico aereo 1280x720 calibrado con distancias reales lejanas
    (~8m a ~18m) que responde a los 4 ejes (Pitch, Roll, Yaw, Throttle).
    """

    def __init__(self, width: int = 1280, height: int = 720) -> None:
        self.w = width
        self.h = height
        self.t = 0.0
        self.drone_x = 0.0
        self.drone_y = -11.0  # Empieza a ~11 metros detras de la persona!
        self.altitude_m = 12.0
        self.heading_deg = 0.0
        self.person_x = 0.0
        self.person_y = 0.0

    def render_and_step(
        self,
        dt: float,
        cmd: VirtualStickCommand,
        inject_smoke: bool,
        inject_wall: bool,
    ) -> tuple[np.ndarray, DroneTelemetry, list[DetectionBox]]:
        self.t += dt

        # Fisica de 4 ejes del Mavic Mini 1
        if cmd.yaw_is_angle_mode:
            diff = (cmd.yaw - self.heading_deg + 180.0) % 360.0 - 180.0
            max_step = 55.0 * dt
            self.heading_deg = (self.heading_deg + max(-max_step, min(max_step, diff))) % 360.0
        else:
            self.heading_deg = (self.heading_deg + cmd.yaw * dt) % 360.0

        self.altitude_m = float(np.clip(self.altitude_m + cmd.throttle * dt * 2.5, 2.5, 50.0))

        rad = math.radians(self.heading_deg)
        # Pitch mueve hacia adelante del rumbo; Roll desplaza perpendicularmente a la derecha
        self.drone_x += (cmd.pitch * math.sin(rad) + cmd.roll * math.cos(rad)) * dt * 2.2
        self.drone_y += (cmd.pitch * math.cos(rad) - cmd.roll * math.sin(rad)) * dt * 2.2

        # Persona principal caminando por el campo aereo a larga distancia
        self.person_x = 4.2 * math.sin(self.t * 0.38)
        self.person_y = self.t * 0.45

        canvas = np.full((self.h, self.w, 3), (38, 58, 42), dtype=np.uint8)
        grid_step = int(np.clip(900.0 / self.altitude_m, 36, 120))
        grid_ox = int((-self.drone_x * 28.0 - self.heading_deg * 6.0) % grid_step)
        grid_oy = int((self.drone_y * 28.0) % grid_step)

        for gx in range(grid_ox, self.w, grid_step):
            cv2.line(canvas, (gx, 0), (gx, self.h), (48, 72, 52), 1)
        for gy in range(grid_oy, self.h, grid_step):
            cv2.line(canvas, (0, gy), (self.w, gy), (48, 72, 52), 1)

        synth_boxes: list[DetectionBox] = []

        # Proyectar posicion relativa dron -> persona en la camara 16:9 (permite verla de 4m hasta 30m!)
        rel_dx = self.person_x - self.drone_x
        rel_dy = self.person_y - self.drone_y
        ground_dist = max(2.2, math.hypot(rel_dx, rel_dy))
        bearing_to_person = math.degrees(math.atan2(rel_dx, rel_dy)) % 360.0
        angle_offset_h = (bearing_to_person - self.heading_deg + 180.0) % 360.0 - 180.0

        if abs(angle_offset_h) < 42.0:
            p1_cx = float(np.clip(0.5 + (angle_offset_h / 73.7), 0.05, 0.95))
            p1_cy = float(np.clip(0.52 + (11.0 - ground_dist) * 0.012, 0.25, 0.78))
            # Altura aparente real segun distancia (a 11m -> h ~ 0.18; a 22m -> h ~ 0.09!)
            p1_h = float(np.clip(2.05 / ground_dist, 0.055, 0.48))
            p1_w = p1_h * 0.38

            self._draw_avatar(canvas, p1_cx, p1_cy, p1_w, p1_h, shirt_bgr=(215, 95, 30))
            synth_boxes.append(
                DetectionBox(label="person", confidence=0.89, cx=p1_cx, cy=p1_cy, w=p1_w, h=p1_h)
            )

        # Persona distractora (camisa roja) cruzando a lo lejos cada cierto tiempo
        distractor_phase = (self.t * 0.18) % 1.0
        if 0.30 < distractor_phase < 0.70:
            p2_cx = (distractor_phase - 0.30) * 2.5
            p2_cy = 0.46
            self._draw_avatar(canvas, p2_cx, p2_cy, 0.06, 0.15, shirt_bgr=(45, 50, 210))
            synth_boxes.append(
                DetectionBox(label="person", confidence=0.82, cx=p2_cx, cy=p2_cy, w=0.06, h=0.15)
            )

        if inject_smoke:
            yaw_shift = ((self.heading_deg + 180.0) % 360.0 - 180.0) / 75.0
            fx = float(np.clip(0.64 - yaw_shift * 0.45, 0.15, 0.85))
            fy = 0.44
            px, py = int(fx * self.w), int(fy * self.h)
            for i in range(4):
                puff_r = int(26 + i * 13 + 5 * math.sin(self.t * 4.0 + i))
                puff_x = px + int(i * 10 * math.sin(self.t * 1.5))
                puff_y = py - i * 22
                cv2.circle(canvas, (puff_x, puff_y), puff_r, (165, 165, 170), -1)
            cv2.circle(canvas, (px, py + 12), 20, (0, 110, 255), -1)
            cv2.circle(canvas, (px, py + 14), 11, (0, 215, 255), -1)
            synth_boxes.append(
                DetectionBox(label="smoke", confidence=0.84, cx=fx, cy=fy - 0.03, w=0.13, h=0.17)
            )

        if inject_wall:
            wx1, wy1 = int(self.w * 0.26), int(self.h * 0.18)
            wx2, wy2 = int(self.w * 0.74), int(self.h * 0.82)
            overlay = canvas.copy()
            cv2.rectangle(overlay, (wx1, wy1), (wx2, wy2), (55, 60, 145), -1)
            cv2.addWeighted(overlay, 0.65, canvas, 0.35, 0, canvas)
            cv2.rectangle(canvas, (wx1, wy1), (wx2, wy2), (80, 90, 255), 3)
            cv2.putText(
                canvas,
                "OBSTACULO / PARED FRONTAL SIMULADA",
                (wx1 + 25, (wy1 + wy2) // 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.78,
                (220, 220, 255),
                2,
            )

        telemetry = DroneTelemetry(
            latitude=19.432608 + (self.drone_y / 111_320.0),
            longitude=-99.133209 + (self.drone_x / 105_000.0),
            altitude_m=round(self.altitude_m, 1),
            heading_deg=self.heading_deg,
            velocity_forward_ms=max(0.0, cmd.pitch),
            velocity_right_ms=cmd.roll,
            battery_pct=max(15, int(94 - self.t * 0.04)),
        )
        return canvas, telemetry, synth_boxes

    @staticmethod
    def _draw_avatar(
        img: np.ndarray,
        cx: float,
        cy: float,
        w: float,
        h: float,
        shirt_bgr: tuple[int, int, int],
    ) -> None:
        ih, iw = img.shape[:2]
        px, py = int(cx * iw), int(cy * ih)
        bw, bh = max(8, int(w * iw)), max(18, int(h * ih))
        cv2.rectangle(
            img,
            (px - bw // 3, py - bh // 4),
            (px + bw // 3, py + bh // 4),
            shirt_bgr,
            -1,
        )
        cv2.circle(img, (px, py - bh // 3), max(4, bw // 4), (190, 205, 225), -1)
        cv2.rectangle(
            img,
            (px - bw // 4, py + bh // 4),
            (px + bw // 4, py + bh // 2),
            (50, 50, 60),
            -1,
        )


def draw_pro_joystick_gauge(
    hud: np.ndarray,
    center: tuple[int, int],
    radius: int,
    norm_x: float,
    norm_y: float,
    trail: deque[tuple[int, int]],
    is_manual: bool,
    title: str,
    keys_hint: str,
    axis_text: str,
) -> None:
    """Dibuja un joystick interactivo de alta precision con anillo graduado y estela."""
    cx, cy = center
    overlay = hud.copy()
    cv2.circle(overlay, (cx, cy), radius, (18, 22, 26), -1)
    cv2.addWeighted(overlay, 0.78, hud, 0.22, 0, hud)

    ring_color = (255, 190, 60) if is_manual else (130, 210, 160)
    cv2.circle(hud, (cx, cy), radius, ring_color, 2)
    cv2.circle(hud, (cx, cy), int(radius * 0.5), (55, 65, 72), 1)
    cv2.line(hud, (cx - radius + 8, cy), (cx + radius - 8, cy), (65, 75, 82), 1)
    cv2.line(hud, (cx, cy - radius + 8), (cx, cy + radius - 8), (65, 75, 82), 1)

    # Estela suave del movimiento de la palanca
    pts = list(trail)
    for i in range(1, len(pts)):
        alpha_c = int(70 + (160 * i) / len(pts))
        col = (40, alpha_c, 255) if is_manual else (alpha_c, 230, 80)
        cv2.line(hud, pts[i - 1], pts[i], col, 2)

    eff_r = radius - 14
    knob_x = int(cx + np.clip(norm_x, -1.0, 1.0) * eff_r)
    knob_y = int(cy - np.clip(norm_y, -1.0, 1.0) * eff_r)

    cv2.line(hud, (cx, cy), (knob_x, knob_y), (220, 220, 220), 2)
    knob_fill = (0, 185, 255) if is_manual else (0, 235, 125)
    cv2.circle(hud, (knob_x, knob_y), 13, knob_fill, -1)
    cv2.circle(hud, (knob_x, knob_y), 13, (255, 255, 255), 2)

    cv2.putText(
        hud, title, (cx - radius, cy - radius - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 245, 250), 1
    )
    cv2.putText(
        hud, keys_hint, (cx - radius, cy - radius - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.40, ring_color, 1
    )
    cv2.putText(
        hud, axis_text, (cx - radius - 12, cy + radius + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (200, 230, 255), 1
    )


def render_tactical_hud(
    frame: np.ndarray,
    snap: StateMachineSnapshot,
    telemetry: DroneTelemetry,
    detections: list[DetectionBox],
    depth_heatmap: np.ndarray,
    rig: InteractiveDualJoystickRig,
    far_zoom_active: bool,
    fps: float,
    using_arena: bool,
) -> np.ndarray:
    hud = frame.copy()
    fh, fw = hud.shape[:2]
    cx, cy = fw // 2, fh // 2

    # Si el Teleobjetivo Digital 2x de largo alcance esta activo, mostrar marco sutil de enfoque
    if far_zoom_active and snap.mode == FlightMode.FOLLOW_ME:
        zx1, zy1 = fw // 4, fh // 4
        zx2, zy2 = (fw * 3) // 4, (fh * 3) // 4
        cv2.rectangle(hud, (zx1, zy1), (zx2, zy2), (120, 160, 80), 1)
        cv2.putText(
            hud,
            "ZOOM IA 2X LARGO ALCANCE ACTIVO",
            (zx1 + 8, zy1 + 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            (160, 230, 120),
            1,
        )

    # Reticula central + Zona Muerta PID
    dz_w, dz_h = int(fw * 0.038), int(fh * 0.045)
    cv2.rectangle(hud, (cx - dz_w, cy - dz_h), (cx + dz_w, cy + dz_h), (110, 185, 110), 1)
    cv2.drawMarker(hud, (cx, cy), (180, 255, 180), cv2.MARKER_CROSS, 18, 1)

    # Cajas de deteccion
    for d in detections:
        x1, y1 = int(d.x1 * fw), int(d.y1 * fh)
        x2, y2 = int(d.x2 * fw), int(d.y2 * fh)
        if d.label in ("fire", "smoke"):
            color = (0, 80, 255)
            tag = f"{d.label.upper()} {d.confidence*100:.0f}%"
        else:
            color = (190, 190, 60)
            tag = f"Persona {d.confidence*100:.0f}%"
        cv2.rectangle(hud, (x1, y1), (x2, y2), color, 2)
        cv2.putText(hud, tag, (x1, max(22, y1 - 7)), cv2.FONT_HERSHEY_SIMPLEX, 0.50, color, 2)

    if snap.tracked_person is not None:
        tp = snap.tracked_person
        tx1 = int((tp.cx - tp.w * 0.5) * fw)
        ty1 = int((tp.cy - tp.h * 0.5) * fh)
        tx2 = int((tp.cx + tp.w * 0.5) * fw)
        ty2 = int((tp.cy + tp.h * 0.5) * fh)
        lock_color = (0, 200, 255) if tp.is_coasting else (0, 255, 110)
        cv2.rectangle(hud, (tx1, ty1), (tx2, ty2), lock_color, 3)
        cv2.line(hud, (cx, cy), (int(tp.cx * fw), int(tp.cy * fh)), lock_color, 2)
        dist_tag = (
            f"LOCK #{tp.target_id} (~{snap.estimated_person_dist_m:.1f}m)"
            if snap.estimated_person_dist_m is not None
            else f"LOCK #{tp.target_id}"
        )
        cv2.putText(
            hud, dist_tag, (tx1, min(fh - 14, ty2 + 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.56, lock_color, 2
        )

    # Barra superior
    top_bar = hud.copy()
    banner_bg = (22, 28, 34)
    if snap.mode == FlightMode.EMERGENCY_STOP:
        banner_bg = (0, 0, 170)
    elif snap.mode == FlightMode.FIRE_CONFIRMED:
        banner_bg = (0, 65, 200)
    elif snap.command.active_brake:
        banner_bg = (0, 95, 190)

    cv2.rectangle(top_bar, (0, 0), (fw, 56), banner_bg, -1)
    cv2.addWeighted(top_bar, 0.84, hud, 0.16, 0, hud)

    cv2.putText(
        hud, f"MODO: {snap.mode.value}", (16, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2
    )
    cv2.putText(
        hud, snap.status_banner, (16, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (200, 240, 255), 1
    )

    src_label = "ARENA LEJANA" if using_arena else "CAMARA HD"
    tele_str = (
        f"{src_label} | META SIGUEME: ~{snap.target_follow_dist_m:.1f}m [-/+] | "
        f"ALT: {telemetry.altitude_m:.1f}m | HDG: {telemetry.heading_deg:05.1f}d | "
        f"GIMBAL: {snap.command.gimbal_pitch_deg:+.0f}d | {fps:.0f} FPS"
    )
    cv2.putText(
        hud, tele_str, (fw - 755, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (190, 255, 200), 1
    )

    if snap.mode == FlightMode.FIRE_VERIFY:
        bw = 340
        bx, by = cx - bw // 2, 72
        cv2.rectangle(hud, (bx, by), (bx + bw, by + 22), (30, 30, 30), -1)
        cv2.rectangle(
            hud, (bx, by), (bx + int(bw * snap.fire_verify_progress), by + 22), (0, 140, 255), -1
        )
        cv2.rectangle(hud, (bx, by), (bx + bw, by + 22), (255, 255, 255), 1)
        cv2.putText(
            hud,
            "ANALIZANDO PERSISTENCIA DE HUMO (3.5s)...",
            (bx + 12, by + 16),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (255, 255, 255),
            1,
        )

    # Escudo Frontal
    hm_h, hm_w = depth_heatmap.shape[:2]
    hx, hy = fw - hm_w - 18, 68
    hud[hy : hy + hm_h, hx : hx + hm_w] = depth_heatmap
    border_col = (0, 0, 255) if snap.command.active_brake else (200, 200, 200)
    cv2.rectangle(hud, (hx, hy), (hx + hm_w, hy + hm_h), border_col, 2)
    cv2.putText(
        hud,
        f"ESCUDO FRONTAL: {snap.frontal_hazard_score*100:.0f}%",
        (hx, hy + hm_h + 16),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        border_col,
        1,
    )

    # Joysticks Interactivos Pro (Modo 2 DJI)
    is_manual = snap.mode == FlightMode.MANUAL_IDLE
    draw_pro_joystick_gauge(
        hud,
        center=LEFT_STICK_CENTER,
        radius=STICK_RADIUS,
        norm_x=rig.vis_lx,
        norm_y=rig.vis_ly,
        trail=rig.left_trail,
        is_manual=is_manual,
        title="STICK IZQ (Yaw / Altura)",
        keys_hint="Mouse o [W/S] Altura [A/D] Giro",
        axis_text=(
            f"Rumbo: {snap.command.yaw:+.0f}d"
            if snap.command.yaw_is_angle_mode
            else f"Yaw: {snap.command.yaw:+.1f}d/s | Thr: {snap.command.throttle:+.2f}"
        ),
    )

    draw_pro_joystick_gauge(
        hud,
        center=RIGHT_STICK_CENTER,
        radius=STICK_RADIUS,
        norm_x=rig.vis_rx,
        norm_y=rig.vis_ry,
        trail=rig.right_trail,
        is_manual=is_manual,
        title="STICK DER (Pitch / Roll)",
        keys_hint="Mouse o [Flechas / IJKL]",
        axis_text=f"Pitch: {snap.command.pitch:+.2f}m/s | Roll: {snap.command.roll:+.2f}m/s",
    )

    help_txt = (
        "[1] Patrulla 5x5  [2] Busca Humo  [3] Sigueme Lejano  [0] Manual  "
        "[-/+] Dist. Sigueme  [Z] Humo  [X] Pared  [V] Camara/Arena  [ESPACIO] PANICO"
    )
    cv2.putText(
        hud, help_txt, (cx - 475, fh - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (225, 235, 225), 1
    )

    return hud


def _open_hd_camera(source) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(source)
    if cap.isOpened() and isinstance(source, int):
        # Forzar captura HD 1280x720 real en la webcam para duplicar alcance de reconocimiento lejano!
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    return cap


def main() -> None:
    parser = argparse.ArgumentParser(description="Simulador Tactico HUD v2 - DJI Mavic Mini 1 AI")
    parser.add_argument(
        "--source",
        default="auto",
        help="'0' para Webcam HD, ruta a un archivo .mp4 de tu dron, o 'demo' para la Arena Virtual.",
    )
    args = parser.parse_args()

    using_arena = False
    cap = None

    if args.source.lower() == "demo":
        using_arena = True
    elif args.source.lower() == "auto":
        cap = _open_hd_camera(0)
        if not cap.isOpened():
            print("[Simulador] No se detecto webcam abierta -> Iniciando en ARENA VIRTUAL LEJANA.")
            using_arena = True
    else:
        src = int(args.source) if args.source.isdigit() else args.source
        cap = _open_hd_camera(src)
        if not cap.isOpened():
            print(f"[Simulador] No se pudo abrir '{args.source}' -> Iniciando en ARENA VIRTUAL.")
            using_arena = True

    arena = VirtualAerialArena(1280, 720)
    vision = StaggeredVisionPipeline()
    fsm = DroneStateMachine(patrol_side_meters=5.0, target_person_height_ratio=0.18)
    rig = InteractiveDualJoystickRig()
    telemetry = DroneTelemetry()

    cv2.namedWindow(WINDOW_TITLE, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_TITLE, 1280, 720)
    cv2.setMouseCallback(WINDOW_TITLE, rig.on_mouse)

    inject_smoke = False
    inject_wall = False
    last_cmd = VirtualStickCommand()
    prev_ts = time.perf_counter()
    fps_ema = 30.0

    print("\n=== CABINA TACTICA v2 DJI MAVIC MINI 1 LISTA ===")
    print("- Arrastra los Joysticks con el MOUSE o usa [WASD] + [Flechas / IJKL] para volar manual!")
    print("- Modos IA: [1] Patrulla 5x5 | [2] Busca Humo | [3] Sigueme Lejano | [-/+] Ajustar distancia")
    print("- Pruebas:  [Z] Inyectar Humo | [X] Pared Frontal | [V] Camara/Arena | [ESPACIO] Panico | [ESC] Salir\n")

    while True:
        now = time.perf_counter()
        dt = max(1e-3, min(0.10, now - prev_ts))
        prev_ts = now
        fps_ema = 0.9 * fps_ema + 0.1 * (1.0 / dt)

        manual_sticks = rig.poll_manual_sticks(dt)

        synth_boxes: list[DetectionBox] = []
        if using_arena:
            frame, telemetry, synth_boxes = arena.render_and_step(
                dt, last_cmd, inject_smoke=inject_smoke, inject_wall=inject_wall
            )
        else:
            ok, raw_frame = cap.read() if cap is not None else (False, None)
            if not ok or raw_frame is None:
                if cap is not None and not str(args.source).isdigit():
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                using_arena = True
                continue
            frame = cv2.resize(raw_frame, (1280, 720))
            if last_cmd.yaw_is_angle_mode:
                diff = (last_cmd.yaw - telemetry.heading_deg + 180.0) % 360.0 - 180.0
                telemetry.heading_deg = (telemetry.heading_deg + max(-55.0 * dt, min(55.0 * dt, diff))) % 360.0
            else:
                telemetry.heading_deg = (telemetry.heading_deg + last_cmd.yaw * dt) % 360.0
            telemetry.altitude_m = float(np.clip(telemetry.altitude_m + last_cmd.throttle * dt * 2.0, 1.5, 50.0))
            telemetry.velocity_forward_ms = max(0.0, last_cmd.pitch)

            if inject_smoke:
                synth_boxes.append(
                    DetectionBox(label="smoke", confidence=0.85, cx=0.62, cy=0.42, w=0.15, h=0.20)
                )
                sx, sy = int(0.62 * 1280), int(0.42 * 720)
                cv2.circle(frame, (sx, sy), 38, (175, 175, 180), -1)
                cv2.circle(frame, (sx, sy + 18), 18, (0, 120, 255), -1)

        wall_prox = 0.85 if inject_wall else 0.0
        detections, hazard_score, depth_heatmap = vision.process_frame(
            frame,
            drone_is_advancing=(last_cmd.pitch > 0.02),
            long_range_person_focus=fsm.long_range_focus_point,
            extra_synthetic_boxes=synth_boxes,
            synthetic_wall_proximity=wall_prox,
        )

        snap = fsm.step(
            dt=dt,
            telemetry=telemetry,
            detections=detections,
            frontal_hazard_score=hazard_score,
            frame_bgr=frame,
            manual_sticks=manual_sticks,
        )
        last_cmd = snap.command
        rig.update_visual_needles(last_cmd, dt)

        hud = render_tactical_hud(
            frame=frame,
            snap=snap,
            telemetry=telemetry,
            detections=detections,
            depth_heatmap=depth_heatmap,
            rig=rig,
            far_zoom_active=vision.far_zoom_active_last_frame,
            fps=fps_ema,
            using_arena=using_arena,
        )

        cv2.imshow(WINDOW_TITLE, hud)
        key = cv2.waitKey(1) & 0xFF

        if key == 27:  # ESC
            break
        elif key == ord(" "):
            fsm.trigger_emergency_stop("Boton Rojo de Panico presionado!")
        elif key == ord("0"):
            fsm.set_mode(FlightMode.MANUAL_IDLE, telemetry.heading_deg)
        elif key == ord("1"):
            fsm.set_mode(FlightMode.PATROL_5X5, telemetry.heading_deg)
        elif key == ord("2"):
            fsm.set_mode(FlightMode.SCAN_SMOKE, telemetry.heading_deg)
        elif key == ord("3"):
            fsm.set_mode(FlightMode.FOLLOW_ME, telemetry.heading_deg)
        elif key == ord("-"):
            fsm.adjust_follow_distance(make_farther=True)
        elif key in (ord("+"), ord("=")):
            fsm.adjust_follow_distance(make_farther=False)
        elif key in (ord("z"), ord("Z")):
            inject_smoke = not inject_smoke
        elif key in (ord("x"), ord("X")):
            inject_wall = not inject_wall
        elif key in (ord("v"), ord("V")):
            if not using_arena:
                using_arena = True
            else:
                if cap is None:
                    cap = _open_hd_camera(0)
                if cap.isOpened():
                    using_arena = False

    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
