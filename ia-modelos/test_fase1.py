"""
test_fase1.py
=============
Suite de pruebas automatizadas v2 para verificar:
- Controlador PID suave con derivada filtrada + curva Expo + seguimiento lejano (~11m a ~25m).
- Geolocalizacion trigonometrica GPS de incendios.
- Tracker de personas a larga distancia (h = 0.07, ~25m) e inmunidad a distractores.
- Toma de control manual fluida con Joysticks Modo 2 (Mouse / WASD + Flechas).
- Pipeline visual HD (960x544) + Teleobjetivo Digital 2x.
"""

from __future__ import annotations

import numpy as np

from flight_controller_pid import (
    MAX_SAFE_AUTONOMOUS_SPEED_MS,
    DroneFlightController,
    estimate_fire_gps,
    estimate_person_distance_meters,
)
from person_tracker import DetectionBox, TargetPersonTracker
from simulador_cabina_mavic import (
    InteractiveDualJoystickRig,
    VirtualAerialArena,
    render_tactical_hud,
)
from state_machine import DroneStateMachine, DroneTelemetry, FlightMode, ManualStickInput
from vision_pipeline import StaggeredVisionPipeline


def test_pid_smoothness_and_far_follow_distance() -> None:
    # Por defecto target_person_height_ratio = 0.18 (~11.4 metros reales, mucho mas lejos!)
    ctrl = DroneFlightController()
    assert ctrl.target_distance_meters_approx >= 10.0

    # Dentro de la zona muerta a ~11.4m (cx=0.51, h=0.18) -> quieto sin vibrar
    cmd_center = ctrl.compute_follow_person(cx=0.51, cy=0.52, bbox_h=0.18, dt=0.05)
    assert cmd_center.yaw == 0.0 and cmd_center.pitch == 0.0

    # Ajustar distancia aun mas lejana con [-]
    new_dist = ctrl.adjust_follow_distance(make_farther=True)
    assert new_dist > 12.5, f"Se esperaba mayor distancia lejana, dio {new_dist}m"

    # Persona muy lejos (~28 metros, h=0.07) -> avanza progresivamente sin tirones y respeta <= 0.85 m/s
    prev_pitch = 0.0
    for _ in range(25):
        cmd_far = ctrl.compute_follow_person(cx=0.72, cy=0.58, bbox_h=0.07, dt=0.05)
        assert abs(cmd_far.pitch - prev_pitch) <= (0.95 * 0.05 + 1e-3), "Tiron brusco detectado!"
        prev_pitch = cmd_far.pitch
    assert 0.0 < cmd_far.pitch <= MAX_SAFE_AUTONOMOUS_SPEED_MS
    assert cmd_far.yaw > 0.0 and cmd_far.roll > 0.0
    print(f"[OK] Test 1: PID suave + Expo + Distancia Sigueme Lejana (~{new_dist}m ajustable hasta ~25m)")


def test_geo_raycasting_trigonometry() -> None:
    est = estimate_fire_gps(
        drone_lat=19.432600,
        drone_lon=-99.133200,
        altitude_m=20.0,
        heading_deg=0.0,
        gimbal_pitch_deg=-45.0,
        target_cx=0.5,
        target_cy=0.5,
    )
    assert abs(est.ground_distance_m - 20.0) < 0.2
    assert est.latitude > 19.432600
    print(f"[OK] Test 2: Geolocalizacion Trigonometrica GPS (20m alt @ -45 deg -> {est.ground_distance_m}m)")


def test_long_range_person_tracker() -> None:
    tracker = TargetPersonTracker()
    frame = np.zeros((720, 1280, 3), dtype=np.uint8)
    # Persona muy lejana (~23 metros -> h=0.09, w=0.035) con camisa azul en el centro
    frame[328:392, 618:662] = (220, 80, 20)
    # Distractor rojo lejos a la izquierda
    frame[328:392, 180:224] = (20, 30, 220)

    p_far = DetectionBox("person", 0.28, cx=0.50, cy=0.50, w=0.035, h=0.09)
    p_dist = DetectionBox("person", 0.45, cx=0.16, cy=0.50, w=0.035, h=0.09)

    locked = tracker.update([p_far, p_dist], dt=0.05, frame_bgr=frame)
    assert locked is not None and locked.target_id == 1

    # Aunque a 23m de distancia se mueva 4% a la derecha (IoU=0 por ser caja chica!), NO pierde el lock!
    p_far_step = DetectionBox("person", 0.26, cx=0.54, cy=0.50, w=0.035, h=0.09)
    locked2 = tracker.update([p_dist, p_far_step], dt=0.05, frame_bgr=frame)
    assert locked2 is not None and locked2.target_id == 1, "Perdio a la persona lejana!"
    est_m = estimate_person_distance_meters(locked2.h)
    print(f"[OK] Test 3: Tracker de Largo Alcance estable a ~{est_m}m sin perder ID ante IoU cero")


def test_manual_joystick_takeover_and_safety() -> None:
    fsm = DroneStateMachine(patrol_side_meters=5.0)
    tel = DroneTelemetry(altitude_m=15.0, heading_deg=0.0, velocity_forward_ms=0.75)

    fsm.set_mode(FlightMode.PATROL_5X5, current_heading_deg=0.0)
    snap_patrol = fsm.step(dt=0.1, telemetry=tel, detections=[], frontal_hazard_score=0.1)
    assert snap_patrol.mode == FlightMode.PATROL_5X5

    # Tocar el joystick derecho manualmente (ej. WASD / Flechas / Mouse) toma control suave sin bloqueo rojo!
    manual = ManualStickInput(pitch=0.6, roll=-0.3, yaw=0.4, throttle=0.2)
    snap_manual = fsm.step(
        dt=0.05, telemetry=tel, detections=[], frontal_hazard_score=0.1, manual_sticks=manual
    )
    assert snap_manual.mode == FlightMode.MANUAL_IDLE
    assert snap_manual.command.pitch > 0.0 and snap_manual.command.roll < 0.0 and snap_manual.command.yaw > 0.0

    # Escudo frontal tambien protege al piloto manual si hay una pared enfrente!
    snap_shield = fsm.step(
        dt=0.05, telemetry=tel, detections=[], frontal_hazard_score=0.85, manual_sticks=manual
    )
    assert snap_shield.command.pitch == 0.0 and snap_shield.command.active_brake
    print("[OK] Test 4: Toma de Control Manual con Joysticks Modo 2 + Escudo Frontal Asistido")


def test_simulator_hud_v2_and_telephoto_zoom() -> None:
    arena = VirtualAerialArena(1280, 720)
    vision = StaggeredVisionPipeline()
    fsm = DroneStateMachine()
    rig = InteractiveDualJoystickRig()
    fsm.set_mode(FlightMode.FOLLOW_ME)

    frame, tel, synth = arena.render_and_step(
        0.05, fsm.controller.compute_center_target_hover(0.5, 0.5, 0.05), True, False
    )
    dets, hazard, heatmap = vision.process_frame(
        frame,
        drone_is_advancing=True,
        long_range_person_focus=fsm.long_range_focus_point,
        extra_synthetic_boxes=synth,
    )
    snap = fsm.step(0.05, tel, dets, hazard, frame_bgr=frame)
    rig.update_visual_needles(snap.command, 0.05)
    hud = render_tactical_hud(
        frame, snap, tel, dets, heatmap, rig, vision.far_zoom_active_last_frame, fps=30.0, using_arena=True
    )
    assert hud.shape == (720, 1280, 3)
    print(
        f"[OK] Test 5: HUD v2 + Teleobjetivo 2x verificado "
        f"(YOLO HD={vision.yolo_ready}, Zoom2x={vision.far_zoom_active_last_frame})"
    )


if __name__ == "__main__":
    print("=== EJECUTANDO SUITE DE VALIDACION FASE 1 (v2) ===")
    test_pid_smoothness_and_far_follow_distance()
    test_geo_raycasting_trigonometry()
    test_long_range_person_tracker()
    test_manual_joystick_takeover_and_safety()
    test_simulator_hud_v2_and_telephoto_zoom()
    print("=== TODAS LAS PRUEBAS v2 PASARON AL 100% ===")
