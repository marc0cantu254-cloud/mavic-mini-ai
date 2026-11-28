"""
flight_controller_pid.py
========================
Piloto matematico (Controlador PID con Derivada Filtrada + Curva Expo DJI + Raycasting GPS)
disenado especificamente para el modo Virtual Stick del DJI Mavic Mini 1 (MSDK v4).

Mejoras v2:
- Eliminacion total del "escalonamiento" (stair-stepping) cuando YOLO corre a 15 FPS
  y el bucle de control corre a 20-60 Hz mediante derivada filtrada (Low-Pass D-term)
  e interpolacion continua de salida.
- Curva Expo estilo DJI Fly para que los joysticks se muevan suaves cerca del centro.
- Seguimiento en 4 ejes coordinados (Yaw + Pitch + Roll fino + Gimbal) y distancia
  objetivo lejana configurable (~4m a ~18m reales, por defecto ~8.5m).
"""

from __future__ import annotations

import math
from dataclasses import dataclass


# Especificaciones opticas reales de la camara del DJI Mavic Mini 1 (modo video 16:9)
# FOV diagonal = 83 grados -> HFOV ~ 73.7 deg, VFOV ~ 45.7 deg
MAVIC_MINI_HFOV_DEG = 73.7
MAVIC_MINI_VFOV_DEG = 45.7

# Restriccion de seguridad obligatoria (#1 en especificacion):
# Velocidad autonoma maxima topada estrictamente entre 0.5 y 1.0 m/s
MAX_SAFE_AUTONOMOUS_SPEED_MS = 0.85
MAX_SAFE_YAW_RATE_DEGS = 45.0


def apply_dji_expo(norm_val: float, expo: float = 0.32) -> float:
    """
    Aplica una curva exponencial suave tipo DJI RC sobre un valor [-1.0, +1.0]:
    suaviza los micro-movimientos cerca del centro manteniendo respuesta total en los extremos.
    """
    x = max(-1.0, min(1.0, norm_val))
    return (1.0 - expo) * x + expo * (x * x * x)


def estimate_person_distance_meters(bbox_h_ratio: float, person_real_height_m: float = 1.72) -> float:
    """
    Estima a cuantos metros reales esta una persona del Mavic Mini 1 segun la fraccion
    vertical que ocupa en el encuadre 16:9 (VFOV = 45.7 grados).
    Ejemplos:
      bbox_h = 0.42 -> ~2.4 m (muy cerca)
      bbox_h = 0.18 -> ~5.6 m - 8.5 m (media-lejana ideal)
      bbox_h = 0.08 -> ~13 m - 22 m (lejos)
    """
    safe_h = max(0.025, min(0.95, bbox_h_ratio))
    vfov_rad = math.radians(MAVIC_MINI_VFOV_DEG)
    focal_norm = 0.5 / math.tan(vfov_rad * 0.5)  # ~ 1.193
    return round((person_real_height_m * focal_norm) / safe_h, 1)


@dataclass
class VirtualStickCommand:
    """
    Representa el paquete exacto que se envia entre 10 y 20 Hz a
    DJIVirtualStickFlightControlData + DJIGimbalRotation en el Mavic Mini 1.
    """
    pitch: float = 0.0               # Avanzar (+) / Retroceder (-) en m/s [-1.0, +1.0]
    roll: float = 0.0                # Derecha (+) / Izquierda (-) en m/s [-1.0, +1.0]
    yaw: float = 0.0                 # Giro (+ horario / - antihorario) en deg/s o angulo deg
    throttle: float = 0.0            # Subir (+) / Bajar (-) en m/s [-1.0, +1.0]
    yaw_is_angle_mode: bool = False  # False = AngularVelocity (deg/s), True = Angle (-180..180 deg)
    yaw_visual_rate_norm: float = 0.0  # Deflexion visual normalizada [-1..1] del stick Izq incluso en Angle Mode
    gimbal_pitch_deg: float = -15.0  # Inclinacion vertical camara [-90.0 abajo .. 0.0 frente]
    active_brake: bool = False       # Bandera cuando el escudo frontal bloqueo el avance


@dataclass
class GeoPointEstimate:
    """Resultado de geolocalizacion remota de incendio por raycasting trigonometrico."""
    latitude: float
    longitude: float
    ground_distance_m: float
    bearing_deg: float


class PIDAxisController:
    """
    Controlador PID de grado aeronautico discreto con:
    1. Doble filtro EMA (en error y en derivada) para eliminar saltos cuando la IA corre a menos FPS que el stick.
    2. Zona Muerta (Deadband) continua sin escalon.
    3. Curva Expo opcional para tacto organico en los joysticks.
    4. Slew-rate limiter y amortiguacion suave hacia cero.
    """

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        deadband: float = 0.04,
        output_min: float = -1.0,
        output_max: float = 1.0,
        ema_alpha: float = 0.28,
        d_alpha: float = 0.22,
        expo: float = 0.28,
        max_slew_per_sec: float = 1.6,
        integral_limit: float = 0.30,
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.deadband = deadband
        self.output_min = output_min
        self.output_max = output_max
        self.ema_alpha = ema_alpha
        self.d_alpha = d_alpha
        self.expo = expo
        self.max_slew_per_sec = max_slew_per_sec
        self.integral_limit = integral_limit

        self._filtered_error: float | None = None
        self._prev_filtered_error: float = 0.0
        self._filtered_derivative: float = 0.0
        self._integral: float = 0.0
        self._prev_output: float = 0.0

    def reset(self) -> None:
        self._filtered_error = None
        self._prev_filtered_error = 0.0
        self._filtered_derivative = 0.0
        self._integral = 0.0
        self._prev_output = 0.0

    def update(self, raw_error: float, dt: float) -> float:
        if dt <= 1e-4:
            return self._prev_output

        # 1. Suavizado continuo de la medicion (interpola frames intermedios entre inferencias YOLO)
        if self._filtered_error is None:
            self._filtered_error = raw_error
            self._prev_filtered_error = raw_error
        else:
            # Escalar alpha con dt respecto a 20 Hz base para que sea independiente de los FPS de pantalla
            alpha_dt = 1.0 - math.pow(1.0 - self.ema_alpha, dt * 20.0)
            self._filtered_error += alpha_dt * (raw_error - self._filtered_error)

        err = self._filtered_error

        # 2. Zona muerta central continua
        if abs(err) <= self.deadband:
            effective_err = 0.0
            self._integral *= 0.88
        else:
            sign = 1.0 if err > 0.0 else -1.0
            effective_err = err - sign * self.deadband

        # 3. Derivada filtrada (Low-Pass D-term) sobre el error suavizado -> CERO picos bruscos!
        raw_deriv = (self._filtered_error - self._prev_filtered_error) / dt
        self._prev_filtered_error = self._filtered_error
        d_alpha_dt = 1.0 - math.pow(1.0 - self.d_alpha, dt * 20.0)
        self._filtered_derivative += d_alpha_dt * (raw_deriv - self._filtered_derivative)

        # 4. Termino Integral con anti-windup
        self._integral += effective_err * dt
        self._integral = max(-self.integral_limit, min(self.integral_limit, self._integral))

        raw_out = (
            (self.kp * effective_err)
            + (self.ki * self._integral)
            + (self.kd * self._filtered_derivative)
        )

        # 5. Normalizar temporalmente para aplicar curva Expo suave y re-escalar
        span = max(1e-6, max(abs(self.output_min), abs(self.output_max)))
        norm_out = max(-1.0, min(1.0, raw_out / span))
        if self.expo > 0.0:
            norm_out = apply_dji_expo(norm_out, self.expo)
        shaped_out = max(self.output_min, min(self.output_max, norm_out * span))

        # 6. Limitador de rampa de aceleracion (Slew Rate)
        max_delta = self.max_slew_per_sec * dt
        delta = shaped_out - self._prev_output
        if abs(delta) > max_delta:
            shaped_out = self._prev_output + math.copysign(max_delta, delta)

        if abs(shaped_out) < 1e-3 and effective_err == 0.0:
            shaped_out = 0.0

        self._prev_output = shaped_out
        return shaped_out


class DroneFlightController:
    """
    Coordina los 4 ejes del Virtual Stick (Yaw, Pitch, Roll, Throttle) + Gimbal.
    Por defecto usa target_person_height_ratio = 0.18 (~11 metros reales, mucho mas lejano y seguro!).
    """

    MIN_TARGET_HEIGHT_RATIO = 0.08  # Muy lejos (~25 metros)
    MAX_TARGET_HEIGHT_RATIO = 0.36  # Cerca (~5.5 metros)

    def __init__(self, target_person_height_ratio: float = 0.18) -> None:
        self.target_person_height_ratio = max(
            self.MIN_TARGET_HEIGHT_RATIO,
            min(self.MAX_TARGET_HEIGHT_RATIO, target_person_height_ratio),
        )
        self.current_gimbal_pitch_deg = -14.0

        # Yaw en deg/s: giro mantequilla con derivada filtrada + Expo
        self.yaw_pid = PIDAxisController(
            kp=78.0,
            ki=1.8,
            kd=12.0,
            deadband=0.038,
            output_min=-MAX_SAFE_YAW_RATE_DEGS,
            output_max=MAX_SAFE_YAW_RATE_DEGS,
            ema_alpha=0.32,
            d_alpha=0.22,
            expo=0.28,
            max_slew_per_sec=75.0,
        )

        # Pitch en m/s: adaptado para distancias lejanas (sensible incluso cuando bbox_h es 0.08..0.25)
        self.pitch_pid = PIDAxisController(
            kp=3.4,
            ki=0.10,
            kd=0.55,
            deadband=0.022,
            output_min=-0.60,
            output_max=MAX_SAFE_AUTONOMOUS_SPEED_MS,
            ema_alpha=0.26,
            d_alpha=0.20,
            expo=0.22,
            max_slew_per_sec=0.95,
        )

        # Roll lateral suave en m/s: ayuda a encuadrar lateralmente sin depender 100% de latigazos de Yaw
        self.roll_pid = PIDAxisController(
            kp=0.95,
            ki=0.0,
            kd=0.18,
            deadband=0.055,
            output_min=-0.45,
            output_max=0.45,
            ema_alpha=0.25,
            d_alpha=0.20,
            expo=0.35,
            max_slew_per_sec=0.75,
        )

        # Gimbal vertical: mantiene al objetivo comodamente encuadrado
        self.gimbal_pid = PIDAxisController(
            kp=26.0,
            ki=0.0,
            kd=4.5,
            deadband=0.045,
            output_min=-20.0,
            output_max=20.0,
            ema_alpha=0.30,
            d_alpha=0.25,
            expo=0.20,
            max_slew_per_sec=38.0,
        )

    @property
    def target_distance_meters_approx(self) -> float:
        return estimate_person_distance_meters(self.target_person_height_ratio)

    def adjust_follow_distance(self, make_farther: bool) -> float:
        """
        Ajusta la distancia deseada en modo Sigueme:
        - make_farther=True  -> reduce el tamano meta del recuadro (dron se mantiene mas lejos).
        - make_farther=False -> aumenta el tamano meta del recuadro (dron se acerca mas).
        Devuelve la nueva distancia aproximada en metros.
        """
        step = -0.03 if make_farther else +0.03
        self.target_person_height_ratio = round(
            max(
                self.MIN_TARGET_HEIGHT_RATIO,
                min(self.MAX_TARGET_HEIGHT_RATIO, self.target_person_height_ratio + step),
            ),
            3,
        )
        return self.target_distance_meters_approx

    def reset_all(self) -> None:
        self.yaw_pid.reset()
        self.pitch_pid.reset()
        self.roll_pid.reset()
        self.gimbal_pid.reset()

    def compute_follow_person(
        self,
        cx: float,
        cy: float,
        bbox_h: float,
        dt: float,
    ) -> VirtualStickCommand:
        """
        Calcula movimiento coordinado en 4 ejes estilo ActiveTrack:
        - Yaw gira suave hacia la persona.
        - Roll acompana ligeramente el desplazamiento lateral para curvas fluidas de cine.
        - Pitch regula la distancia usando error relativo normalizado (funciona igual de bien a 4m que a 20m!).
        - Gimbal mantiene a la persona centrada verticalmente.
        """
        error_x = cx - 0.5
        yaw_cmd = self.yaw_pid.update(error_x, dt)
        roll_cmd = self.roll_pid.update(error_x, dt)

        # Error relativo de escala: si meta=0.18 y mide 0.09 (esta al doble de distancia),
        # amplifica suavemente la respuesta sin saturar cuando ya esta cerca
        scale_ref = max(0.12, self.target_person_height_ratio)
        normalized_size_error = (self.target_person_height_ratio - bbox_h) / scale_ref
        # Escalar a rango equivalente para el PID de Pitch
        pitch_cmd = self.pitch_pid.update(normalized_size_error * 0.22, dt)

        # Si el objetivo esta muy al borde lateral (>30%), priorizar giro antes de acelerar al frente
        if abs(error_x) > 0.30 and pitch_cmd > 0.0:
            pitch_cmd *= 0.40

        error_y = 0.52 - cy
        gimbal_rate = self.gimbal_pid.update(error_y, dt)
        self.current_gimbal_pitch_deg = max(
            -80.0, min(0.0, self.current_gimbal_pitch_deg + gimbal_rate * dt)
        )

        return VirtualStickCommand(
            pitch=round(pitch_cmd, 3),
            roll=round(roll_cmd, 3),
            yaw=round(yaw_cmd, 2),
            throttle=0.0,
            yaw_is_angle_mode=False,
            yaw_visual_rate_norm=round(yaw_cmd / MAX_SAFE_YAW_RATE_DEGS, 3),
            gimbal_pitch_deg=round(self.current_gimbal_pitch_deg, 1),
        )

    def compute_center_target_hover(
        self,
        cx: float,
        cy: float,
        dt: float,
    ) -> VirtualStickCommand:
        """
        Frena el desplazamiento (Pitch=0, Roll=0) y solo gira Yaw + Gimbal
        para clavar un posible foco de humo/fuego en el centro de la camara.
        """
        error_x = cx - 0.5
        yaw_cmd = self.yaw_pid.update(error_x, dt)

        error_y = 0.50 - cy
        gimbal_rate = self.gimbal_pid.update(error_y, dt)
        self.current_gimbal_pitch_deg = max(
            -85.0, min(0.0, self.current_gimbal_pitch_deg + gimbal_rate * dt)
        )

        return VirtualStickCommand(
            pitch=0.0,
            roll=0.0,
            yaw=round(yaw_cmd, 2),
            throttle=0.0,
            yaw_is_angle_mode=False,
            yaw_visual_rate_norm=round(yaw_cmd / MAX_SAFE_YAW_RATE_DEGS, 3),
            gimbal_pitch_deg=round(self.current_gimbal_pitch_deg, 1),
        )


def estimate_fire_gps(
    drone_lat: float,
    drone_lon: float,
    altitude_m: float,
    heading_deg: float,
    gimbal_pitch_deg: float,
    target_cx: float = 0.5,
    target_cy: float = 0.5,
) -> GeoPointEstimate:
    """
    Calcula la coordenada GPS estimada del foco de incendio a distancia usando
    trigonometria esferica local (Raycasting camara -> plano terrestre).
    """
    safe_alt = max(1.5, altitude_m)

    pixel_offset_v = (target_cy - 0.5) * MAVIC_MINI_VFOV_DEG
    depression_deg = abs(gimbal_pitch_deg) + pixel_offset_v
    depression_deg = max(4.0, min(89.5, depression_deg))

    ground_dist_m = safe_alt / math.tan(math.radians(depression_deg))
    ground_dist_m = min(600.0, ground_dist_m)

    pixel_offset_h = (target_cx - 0.5) * MAVIC_MINI_HFOV_DEG
    bearing_deg = (heading_deg + pixel_offset_h) % 360.0
    bearing_rad = math.radians(bearing_deg)

    delta_north_m = ground_dist_m * math.cos(bearing_rad)
    delta_east_m = ground_dist_m * math.sin(bearing_rad)

    meters_per_deg_lat = 111_320.0
    meters_per_deg_lon = max(1e-5, 111_320.0 * math.cos(math.radians(drone_lat)))

    est_lat = drone_lat + (delta_north_m / meters_per_deg_lat)
    est_lon = drone_lon + (delta_east_m / meters_per_deg_lon)

    return GeoPointEstimate(
        latitude=round(est_lat, 6),
        longitude=round(est_lon, 6),
        ground_distance_m=round(ground_dist_m, 1),
        bearing_deg=round(bearing_deg, 1),
    )
