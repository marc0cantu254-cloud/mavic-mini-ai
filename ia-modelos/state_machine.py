"""
state_machine.py
================
Maquina de Estados Jerarquica v2 para el vuelo autonomo y manual asistido
del DJI Mavic Mini 1.

Mejoras v2:
- Deteccion de personas lejanas desde conf >= 0.22 y distancia meta por defecto ~11m
  (ajustable en vivo entre ~5.5m y ~25m con teclas [+] / [-]).
- Transicion fluida a PILOTO MANUAL (RC) cuando el usuario mueve los joysticks (WASD,
  Flechas o Mouse), devolviendo el control inmediato sin trabar el dron en bloqueo rojo,
  mientras [ESPACIO] se mantiene como Boton Rojo de Panico duro.
- Deflexion visual real del joystick de Yaw incluso en Angle Mode durante Patrulla 5x5m.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum

from flight_controller_pid import (
    MAX_SAFE_AUTONOMOUS_SPEED_MS,
    MAX_SAFE_YAW_RATE_DEGS,
    DroneFlightController,
    GeoPointEstimate,
    VirtualStickCommand,
    estimate_fire_gps,
    estimate_person_distance_meters,
)
from person_tracker import DetectionBox, TargetPersonTracker, TrackedTarget


class FlightMode(str, Enum):
    MANUAL_IDLE = "MANUAL / HOVER (PILOTO)"
    PATROL_5X5 = "PATRULLA 5x5m"
    SCAN_SMOKE = "BUSCA HUMO 360"
    FIRE_VERIFY = "VERIFICANDO INCENDIO"
    FIRE_CONFIRMED = "ALERTA INCENDIO!"
    FOLLOW_ME = "SIGUEME (LARGO ALCANCE)"
    EMERGENCY_STOP = "PARADA EMERGENCIA"


@dataclass
class ManualStickInput:
    """Entrada manual Modo 2 DJI [-1.0 .. +1.0] con resorte al centro."""
    throttle: float = 0.0   # Stick Izq Y: Subir (+) / Bajar (-)
    yaw: float = 0.0        # Stick Izq X: Giro Der (+) / Izq (-)
    pitch: float = 0.0      # Stick Der Y: Avanzar (+) / Retroceder (-)
    roll: float = 0.0       # Stick Der X: Derecha (+) / Izquierda (-)

    @property
    def max_deflection(self) -> float:
        return max(abs(self.throttle), abs(self.yaw), abs(self.pitch), abs(self.roll))


@dataclass
class DroneTelemetry:
    """Telemetria recibida de DJIFlightControllerState + DJIRemoteController."""
    latitude: float = 19.432608
    longitude: float = -99.133209
    altitude_m: float = 12.0
    heading_deg: float = 0.0
    velocity_forward_ms: float = 0.0
    velocity_right_ms: float = 0.0
    battery_pct: int = 88
    rc_physical_stick_deflection: float = 0.0


@dataclass
class FireAlertEvent:
    label: str
    confidence: float
    persistence_ratio: float
    geo_estimate: GeoPointEstimate
    drone_altitude_m: float
    gimbal_pitch_deg: float


@dataclass
class StateMachineSnapshot:
    mode: FlightMode
    command: VirtualStickCommand
    status_banner: str
    tracked_person: TrackedTarget | None = None
    estimated_person_dist_m: float | None = None
    target_follow_dist_m: float = 11.4
    fire_verify_progress: float = 0.0
    confirmed_fire_alert: FireAlertEvent | None = None
    frontal_hazard_score: float = 0.0
    patrol_leg_index: int = 0
    patrol_leg_distance_m: float = 0.0


def _shortest_angle_diff_deg(target_deg: float, current_deg: float) -> float:
    return (target_deg - current_deg + 180.0) % 360.0 - 180.0


def _normalize_dji_angle_deg(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


class DroneStateMachine:
    """
    Cerebro de decisiones de vuelo autonomo y manual asistido a 20-60 Hz.
    """

    RC_OVERRIDE_STICK_THRESHOLD = 0.06
    OBSTACLE_BRAKE_THRESHOLD = 0.65
    OBSTACLE_CLEAR_THRESHOLD = 0.48
    PERSON_MIN_CONFIDENCE = 0.22        # Sensibilidad de largo alcance (hasta ~25-30m!)
    FIRE_TRIGGER_CONFIDENCE = 0.45
    FIRE_VERIFY_DURATION_S = 3.5
    FIRE_PERSISTENCE_MIN_RATIO = 0.70

    def __init__(
        self,
        patrol_side_meters: float = 5.0,
        target_person_height_ratio: float = 0.18,
    ) -> None:
        self.patrol_side_meters = patrol_side_meters
        self.mode: FlightMode = FlightMode.MANUAL_IDLE
        self._resume_mode_after_verify: FlightMode = FlightMode.MANUAL_IDLE

        # target_person_height_ratio = 0.18 mantiene al dron mucho mas lejos (~11m reales!)
        self.controller = DroneFlightController(target_person_height_ratio=target_person_height_ratio)
        self.person_tracker = TargetPersonTracker(max_coast_seconds=1.4)

        self._patrol_origin_heading_deg: float = 0.0
        self._patrol_leg_idx: int = 0
        self._patrol_leg_dist_m: float = 0.0
        self._patrol_turning: bool = False
        self._patrol_speed_ms: float = 0.75

        self._verify_elapsed_s: float = 0.0
        self._verify_history: deque[bool] = deque(maxlen=90)
        self._last_fire_box: DetectionBox | None = None
        self._confirmed_alert: FireAlertEvent | None = None

        self._brake_latched: bool = False
        self._emergency_reason: str = "Boton Rojo de Panico activado"

    @property
    def long_range_focus_point(self) -> tuple[float, float] | None:
        """Indica al pipeline de vision hacia donde apuntar el Teleobjetivo Digital 2x."""
        if self.mode != FlightMode.FOLLOW_ME:
            return None
        if self.person_tracker.is_locked:
            return (self.person_tracker._cx, self.person_tracker._cy)
        return (0.5, 0.5)

    def adjust_follow_distance(self, make_farther: bool) -> float:
        return self.controller.adjust_follow_distance(make_farther)

    def set_mode(self, new_mode: FlightMode, current_heading_deg: float = 0.0) -> None:
        if new_mode == FlightMode.EMERGENCY_STOP:
            self.trigger_emergency_stop("Boton Rojo de Panico activado")
            return

        self.controller.reset_all()
        self._brake_latched = False

        if new_mode != FlightMode.FOLLOW_ME:
            self.person_tracker.reset()

        if new_mode == FlightMode.PATROL_5X5:
            self._patrol_origin_heading_deg = current_heading_deg
            self._patrol_leg_idx = 0
            self._patrol_leg_dist_m = 0.0
            self._patrol_turning = False
            self.controller.current_gimbal_pitch_deg = -26.0
        elif new_mode == FlightMode.SCAN_SMOKE:
            self.controller.current_gimbal_pitch_deg = -18.0
        elif new_mode == FlightMode.FOLLOW_ME:
            self.controller.current_gimbal_pitch_deg = -12.0

        self._verify_elapsed_s = 0.0
        self._verify_history.clear()
        if new_mode != FlightMode.FIRE_CONFIRMED:
            self._confirmed_alert = None

        self.mode = new_mode

    def trigger_emergency_stop(self, reason: str = "Parada de emergencia") -> None:
        self.mode = FlightMode.EMERGENCY_STOP
        self.controller.reset_all()
        self.person_tracker.reset()
        self._emergency_reason = reason

    def handle_voice_command(self, phrase: str, current_heading_deg: float = 0.0) -> str:
        clean = phrase.lower().strip()
        if any(w in clean for w in ("detente", "para", "emergencia", "alto", "stop")):
            self.set_mode(FlightMode.MANUAL_IDLE, current_heading_deg)
            return "Voz -> Hover seguro (Detenido)"
        if "sigueme" in clean or "sígueme" in clean:
            self.set_mode(FlightMode.FOLLOW_ME, current_heading_deg)
            return "Voz -> Modo Sigueme de largo alcance activado"
        if "patrulla" in clean:
            self.set_mode(FlightMode.PATROL_5X5, current_heading_deg)
            return f"Voz -> Patrulla {self.patrol_side_meters:.0f}x{self.patrol_side_meters:.0f}m iniciada"
        if "humo" in clean or "fuego" in clean or "incendio" in clean:
            self.set_mode(FlightMode.SCAN_SMOKE, current_heading_deg)
            return "Voz -> Escaneo 360 de humo/fuego activado"
        return f"Comando no reconocido: '{phrase}'"

    def step(
        self,
        dt: float,
        telemetry: DroneTelemetry,
        detections: list[DetectionBox],
        frontal_hazard_score: float,
        frame_bgr=None,
        manual_sticks: ManualStickInput | None = None,
    ) -> StateMachineSnapshot:
        dt = max(1e-3, min(0.25, dt))

        # 1A. Override duro de hardware RC cuando no vienen sticks interactivos (compatibilidad SDK real)
        if telemetry.rc_physical_stick_deflection >= self.RC_OVERRIDE_STICK_THRESHOLD and manual_sticks is None:
            self.trigger_emergency_stop("Override Manual: Palanca fisica RC detectada!")

        # 1B. Si el piloto mueve los joysticks interactivos (WASD / Flechas / Mouse),
        #     apaga cualquier modo de IA al instante y pasa a control manual fluido!
        if manual_sticks is not None and manual_sticks.max_deflection >= self.RC_OVERRIDE_STICK_THRESHOLD:
            if self.mode not in (FlightMode.MANUAL_IDLE, FlightMode.EMERGENCY_STOP):
                self.set_mode(FlightMode.MANUAL_IDLE, telemetry.heading_deg)
            elif self.mode == FlightMode.EMERGENCY_STOP:
                # Mover deliberadamente los sticks permite recuperar el vuelo manual tras un freno
                self.mode = FlightMode.MANUAL_IDLE

        if self.mode == FlightMode.EMERGENCY_STOP:
            return StateMachineSnapshot(
                mode=self.mode,
                command=VirtualStickCommand(
                    pitch=0.0,
                    roll=0.0,
                    yaw=0.0,
                    throttle=0.0,
                    gimbal_pitch_deg=self.controller.current_gimbal_pitch_deg,
                ),
                status_banner=f"EMERGENCIA: {self._emergency_reason} (Mueve un joystick o pulsa [0] para desbloquear)",
                target_follow_dist_m=self.controller.target_distance_meters_approx,
                frontal_hazard_score=frontal_hazard_score,
            )

        person_boxes = [
            d for d in detections
            if d.label == "person" and d.confidence >= self.PERSON_MIN_CONFIDENCE
        ]
        fire_boxes = [
            d for d in detections
            if d.label in ("smoke", "fire") and d.confidence >= self.FIRE_TRIGGER_CONFIDENCE
        ]
        best_fire = max(fire_boxes, key=lambda d: d.confidence) if fire_boxes else None

        if frontal_hazard_score >= self.OBSTACLE_BRAKE_THRESHOLD:
            self._brake_latched = True
        elif frontal_hazard_score <= self.OBSTACLE_CLEAR_THRESHOLD:
            self._brake_latched = False

        if (
            self.mode in (FlightMode.PATROL_5X5, FlightMode.SCAN_SMOKE)
            and best_fire is not None
        ):
            self._resume_mode_after_verify = self.mode
            self.mode = FlightMode.FIRE_VERIFY
            self._verify_elapsed_s = 0.0
            self._verify_history.clear()
            self._last_fire_box = best_fire
            self.controller.reset_all()

        cmd = VirtualStickCommand(gimbal_pitch_deg=self.controller.current_gimbal_pitch_deg)
        banner = "En espera (Hover)"
        tracked_person: TrackedTarget | None = None
        est_person_dist_m: float | None = None
        verify_progress = 0.0

        # ---------------------------------------------------------------------
        # MODO MANUAL FLUIDO (Joysticks controlados por ti con Mouse o WASD/Flechas)
        # ---------------------------------------------------------------------
        if self.mode == FlightMode.MANUAL_IDLE:
            if manual_sticks is not None and manual_sticks.max_deflection > 0.01:
                yaw_rate = manual_sticks.yaw * MAX_SAFE_YAW_RATE_DEGS
                cmd = VirtualStickCommand(
                    pitch=round(manual_sticks.pitch * MAX_SAFE_AUTONOMOUS_SPEED_MS, 3),
                    roll=round(manual_sticks.roll * MAX_SAFE_AUTONOMOUS_SPEED_MS, 3),
                    yaw=round(yaw_rate, 2),
                    throttle=round(manual_sticks.throttle * 0.60, 3),
                    yaw_is_angle_mode=False,
                    yaw_visual_rate_norm=round(manual_sticks.yaw, 3),
                    gimbal_pitch_deg=self.controller.current_gimbal_pitch_deg,
                )
                banner = (
                    f"PILOTO MANUAL ACTIVO -> Pitch {cmd.pitch:+.2f}m/s | "
                    f"Roll {cmd.roll:+.2f}m/s | Yaw {cmd.yaw:+.1f}d/s | Thr {cmd.throttle:+.2f}m/s"
                )
            else:
                banner = "HOVER ESTABLE - Usa Mouse sobre Joysticks o WASD + Flechas, o pulsa [1][2][3]"

        elif self.mode == FlightMode.SCAN_SMOKE:
            cmd = VirtualStickCommand(
                pitch=0.0,
                roll=0.0,
                yaw=16.0,
                throttle=0.0,
                yaw_is_angle_mode=False,
                yaw_visual_rate_norm=round(16.0 / MAX_SAFE_YAW_RATE_DEGS, 3),
                gimbal_pitch_deg=-18.0,
            )
            banner = "ESCANEANDO HORIZONTE (360) EN BUSCA DE HUMO..."

        elif self.mode == FlightMode.PATROL_5X5:
            cmd, banner = self._step_patrol_square(dt, telemetry)

        elif self.mode == FlightMode.FIRE_VERIFY:
            cmd, banner, verify_progress = self._step_fire_verification(
                dt, telemetry, best_fire
            )

        elif self.mode == FlightMode.FIRE_CONFIRMED:
            if best_fire is not None:
                cmd = self.controller.compute_center_target_hover(best_fire.cx, best_fire.cy, dt)
            if self._confirmed_alert is not None:
                geo = self._confirmed_alert.geo_estimate
                banner = (
                    f"INCENDIO CONFIRMADO! GPS: {geo.latitude:.5f}, {geo.longitude:.5f} "
                    f"(a {geo.ground_distance_m:.1f}m)"
                )
            else:
                banner = "INCENDIO CONFIRMADO - Manteniendo posicion"

        elif self.mode == FlightMode.FOLLOW_ME:
            tracked_person = self.person_tracker.update(person_boxes, dt, frame_bgr)
            target_m = self.controller.target_distance_meters_approx
            if tracked_person is not None:
                est_person_dist_m = estimate_person_distance_meters(tracked_person.h)
                cmd = self.controller.compute_follow_person(
                    tracked_person.cx,
                    tracked_person.cy,
                    tracked_person.h,
                    dt,
                )
                if tracked_person.is_coasting:
                    cmd.pitch = min(0.0, cmd.pitch)
                    banner = (
                        f"SIGUEME [ID #{tracked_person.target_id}] (~{est_person_dist_m:.1f}m) - "
                        f"Oclusion breve (Prediciendo...)"
                    )
                else:
                    banner = (
                        f"SIGUEME [ID #{tracked_person.target_id}] Dist: ~{est_person_dist_m:.1f}m "
                        f"(Meta: ~{target_m:.1f}m con [-]/[+]) | Pitch {cmd.pitch:+.2f}m/s"
                    )
            else:
                cmd = VirtualStickCommand(
                    pitch=0.0,
                    roll=0.0,
                    yaw=0.0,
                    throttle=0.0,
                    gimbal_pitch_deg=self.controller.current_gimbal_pitch_deg,
                )
                banner = f"SIGUEME (Meta ~{target_m:.1f}m) - Buscando persona incluso a larga distancia..."

        # Escudo Frontal anticolision (protege tanto a la IA como al vuelo manual asistido!)
        if self._brake_latched and cmd.pitch > 0.0:
            cmd.pitch = 0.0
            cmd.active_brake = True
            banner = f"FRENO FRONTAL ACTIVO (Riesgo {frontal_hazard_score*100:.0f}%) - Avance bloqueado!"

        cmd.pitch = max(-MAX_SAFE_AUTONOMOUS_SPEED_MS, min(MAX_SAFE_AUTONOMOUS_SPEED_MS, cmd.pitch))
        cmd.roll = max(-MAX_SAFE_AUTONOMOUS_SPEED_MS, min(MAX_SAFE_AUTONOMOUS_SPEED_MS, cmd.roll))
        cmd.throttle = max(-0.6, min(0.6, cmd.throttle))

        return StateMachineSnapshot(
            mode=self.mode,
            command=cmd,
            status_banner=banner,
            tracked_person=tracked_person,
            estimated_person_dist_m=est_person_dist_m,
            target_follow_dist_m=self.controller.target_distance_meters_approx,
            fire_verify_progress=verify_progress,
            confirmed_fire_alert=self._confirmed_alert,
            frontal_hazard_score=frontal_hazard_score,
            patrol_leg_index=self._patrol_leg_idx,
            patrol_leg_distance_m=self._patrol_leg_dist_m,
        )

    def _step_patrol_square(
        self, dt: float, telemetry: DroneTelemetry
    ) -> tuple[VirtualStickCommand, str]:
        target_heading = _normalize_dji_angle_deg(
            self._patrol_origin_heading_deg + (self._patrol_leg_idx * 90.0)
        )
        signed_err = _shortest_angle_diff_deg(target_heading, telemetry.heading_deg)
        heading_err = abs(signed_err)
        # Deflexion visual proporcional al giro real para que el joystick izquierdo refleje el giro!
        visual_yaw = max(-1.0, min(1.0, signed_err / 45.0))

        if self._patrol_turning:
            if heading_err <= 3.5:
                self._patrol_turning = False
                self._patrol_leg_dist_m = 0.0
            else:
                return (
                    VirtualStickCommand(
                        pitch=0.0,
                        roll=0.0,
                        yaw=round(target_heading, 1),
                        throttle=0.0,
                        yaw_is_angle_mode=True,
                        yaw_visual_rate_norm=round(visual_yaw, 3),
                        gimbal_pitch_deg=-26.0,
                    ),
                    f"PATRULLA Lado {self._patrol_leg_idx + 1}/4: Girando a {target_heading:+.0f} deg",
                )

        actual_speed = (
            telemetry.velocity_forward_ms
            if telemetry.velocity_forward_ms > 0.05
            else self._patrol_speed_ms
        )
        if not self._brake_latched:
            self._patrol_leg_dist_m += actual_speed * dt

        remaining_m = max(0.0, self.patrol_side_meters - self._patrol_leg_dist_m)
        speed_cmd = min(self._patrol_speed_ms, max(0.25, remaining_m * 0.85))

        if self._patrol_leg_dist_m >= self.patrol_side_meters:
            self._patrol_leg_idx = (self._patrol_leg_idx + 1) % 4
            self._patrol_turning = True
            next_heading = _normalize_dji_angle_deg(
                self._patrol_origin_heading_deg + (self._patrol_leg_idx * 90.0)
            )
            next_err = _shortest_angle_diff_deg(next_heading, telemetry.heading_deg)
            return (
                VirtualStickCommand(
                    pitch=0.0,
                    roll=0.0,
                    yaw=round(next_heading, 1),
                    throttle=0.0,
                    yaw_is_angle_mode=True,
                    yaw_visual_rate_norm=round(max(-1.0, min(1.0, next_err / 45.0)), 3),
                    gimbal_pitch_deg=-26.0,
                ),
                "PATRULLA Esquina alcanzada -> Girando 90 deg",
            )

        return (
            VirtualStickCommand(
                pitch=round(speed_cmd, 2),
                roll=0.0,
                yaw=round(target_heading, 1),
                throttle=0.0,
                yaw_is_angle_mode=True,
                yaw_visual_rate_norm=round(visual_yaw, 3),
                gimbal_pitch_deg=-26.0,
            ),
            f"PATRULLA Lado {self._patrol_leg_idx + 1}/4: {self._patrol_leg_dist_m:.1f}m / {self.patrol_side_meters:.1f}m",
        )

    def _step_fire_verification(
        self,
        dt: float,
        telemetry: DroneTelemetry,
        best_fire: DetectionBox | None,
    ) -> tuple[VirtualStickCommand, str, float]:
        self._verify_elapsed_s += dt
        self._verify_history.append(best_fire is not None)

        if best_fire is not None:
            self._last_fire_box = best_fire
            cmd = self.controller.compute_center_target_hover(best_fire.cx, best_fire.cy, dt)
        elif self._last_fire_box is not None:
            cmd = self.controller.compute_center_target_hover(
                self._last_fire_box.cx, self._last_fire_box.cy, dt
            )
        else:
            cmd = VirtualStickCommand(gimbal_pitch_deg=self.controller.current_gimbal_pitch_deg)

        progress = min(1.0, self._verify_elapsed_s / self.FIRE_VERIFY_DURATION_S)
        hit_ratio = (
            sum(1 for x in self._verify_history if x) / len(self._verify_history)
            if self._verify_history
            else 0.0
        )

        if self._verify_elapsed_s >= self.FIRE_VERIFY_DURATION_S:
            if hit_ratio >= self.FIRE_PERSISTENCE_MIN_RATIO and self._last_fire_box is not None:
                geo = estimate_fire_gps(
                    drone_lat=telemetry.latitude,
                    drone_lon=telemetry.longitude,
                    altitude_m=telemetry.altitude_m,
                    heading_deg=telemetry.heading_deg,
                    gimbal_pitch_deg=cmd.gimbal_pitch_deg,
                    target_cx=self._last_fire_box.cx,
                    target_cy=self._last_fire_box.cy,
                )
                self._confirmed_alert = FireAlertEvent(
                    label=self._last_fire_box.label,
                    confidence=self._last_fire_box.confidence,
                    persistence_ratio=round(hit_ratio, 2),
                    geo_estimate=geo,
                    drone_altitude_m=telemetry.altitude_m,
                    gimbal_pitch_deg=cmd.gimbal_pitch_deg,
                )
                self.mode = FlightMode.FIRE_CONFIRMED
                return (
                    cmd,
                    f"INCENDIO CONFIRMADO ({hit_ratio*100:.0f}% persistencia) -> Enviando GPS!",
                    1.0,
                )

            self.mode = self._resume_mode_after_verify
            self._verify_elapsed_s = 0.0
            self._verify_history.clear()
            return (
                VirtualStickCommand(gimbal_pitch_deg=-26.0),
                "Falsa alarma descartada -> Reanudando patrullaje",
                0.0,
            )

        return (
            cmd,
            f"VERIFICANDO HUMO/FUEGO ({self._verify_elapsed_s:.1f}/{self.FIRE_VERIFY_DURATION_S:.1f}s | Persistencia {hit_ratio*100:.0f}%)",
            progress,
        )
