//
//  DroneStateMachine.swift
//  MavicMiniAI
//
//  Maquina de Estados Jerarquica en Swift para el DJI Mavic Mini 1.
//  Sincronizada 1-a-1 con la Fase 1 v2:
//  - Prioridad 1: EMERGENCY_STOP (Boton Rojo de Panico) y Toma de Control Manual con Joysticks Modo 2.
//  - Prioridad 2: OBSTACLE_BRAKE (Escudo Frontal de Profundidad + Flujo Optico TTC bloquea Pitch > 0).
//  - Prioridad 3: FIRE_VERIFY (Ventana anti-nubes de 3.5s con >= 70% persistencia + GPS por trigonometria).
//  - Prioridad 4: Modos activos (PATROL_5X5 con Angle Mode, SCAN_SMOKE 360, FOLLOW_ME Largo Alcance ~11.4m..25m).
//

import Foundation
import Combine

public final class DroneStateMachine: ObservableObject {
    // Umbrales calibrados
    public static let rcOverrideStickThreshold: Double = 0.06
    public static let obstacleBrakeThreshold: Double = 0.65
    public static let obstacleClearThreshold: Double = 0.48
    public static let personMinConfidence: Double = 0.22
    public static let fireTriggerConfidence: Double = 0.45
    public static let fireVerifyDurationSec: Double = 3.5
    public static let firePersistenceMinRatio: Double = 0.70

    @Published public private(set) var mode: FlightMode = .manualIdle
    @Published public private(set) var latestSnapshot: StateMachineSnapshot
    @Published public private(set) var speedProfile: FlightSpeedProfile = .cine
    @Published public private(set) var maxSpeedMS: Double = 0.35
    @Published public private(set) var gazeOnlyFollow: Bool = true
    @Published public private(set) var invertPitchAxis: Bool = false
    @Published public private(set) var invertYawRollAxis: Bool = false

    public let patrolSideMeters: Double
    public let controller: DroneFlightController
    public let personTracker: TargetPersonTracker
    public let safetyWatchdog: SafetyWatchdog
    public let virtualStickManager: VirtualStickManager

    private var resumeModeAfterVerify: FlightMode = .manualIdle
    private var patrolOriginHeadingDeg: Double = 0.0
    private var patrolLegIdx: Int = 0
    private var patrolLegDistM: Double = 0.0
    private var patrolTurning: Bool = false
    private var patrolSpeedMS: Double { min(0.55, maxSpeedMS) }

    private var verifyElapsedSec: Double = 0.0
    private var verifyHistory: [Bool] = []
    private let maxVerifyHistoryCount: Int = 90
    private var lastFireBox: DetectionBox?
    private var confirmedAlert: FireAlertEvent?

    private var brakeLatched: Bool = false
    private var emergencyReason: String = "Boton Rojo de Panico activado"
    private var modeTransitionElapsedSec: Double = 1.0
    private var searchElapsedSec: Double = 0.0

    public init(
        patrolSideMeters: Double = 5.0,
        targetDistanceMeters: Double = 1.00,
        safetyWatchdog: SafetyWatchdog = SafetyWatchdog()
    ) {
        self.patrolSideMeters = patrolSideMeters
        self.controller = DroneFlightController(targetDistanceMeters: targetDistanceMeters)
        self.personTracker = TargetPersonTracker(maxCoastSeconds: 3.0)
        self.safetyWatchdog = safetyWatchdog
        self.virtualStickManager = VirtualStickManager(safetyWatchdog: safetyWatchdog)

        self.latestSnapshot = StateMachineSnapshot(
            mode: .manualIdle,
            command: .zeroHover,
            statusBanner: "HOVER ESTABLE - Listo",
            trackedPerson: nil,
            estimatedPersonDistM: nil,
            targetFollowDistM: targetDistanceMeters,
            fireVerifyProgress: 0.0,
            confirmedFireAlert: nil,
            frontalHazardScore: 0.0,
            patrolLegIndex: 0,
            patrolLegDistanceM: 0.0
        )

        self.safetyWatchdog.delegate = self
        self.syncSpeedTuning()
    }

    /// Punto focal para activar el Teleobjetivo Digital 2x en VisionPipeline cuando estamos en Sigueme Lejano
    public var longRangeFocusPoint: (cx: Double, cy: Double)? {
        guard mode == .followMe else { return nil }
        if personTracker.isLocked {
            return (personTracker.currentCX, personTracker.currentCY)
        }
        return (0.5, 0.5)
    }

    @discardableResult
    public func adjustFollowDistance(makeFarther: Bool) -> Double {
        let newDist = controller.adjustFollowDistance(makeFarther: makeFarther)
        return newDist
    }

    @discardableResult
    public func calibrateFollowDistanceToCurrentPerson() -> Double? {
        guard personTracker.isLocked else { return nil }
        return controller.lockTargetDistance(personTracker.estimatedDistanceM)
    }

    public func cycleSpeedProfile() {
        switch speedProfile {
        case .cine:   setSpeedProfile(.normal)
        case .normal: setSpeedProfile(.sport)
        case .sport:  setSpeedProfile(.cine)
        }
    }

    public func setSpeedProfile(_ profile: FlightSpeedProfile) {
        speedProfile = profile
        maxSpeedMS = profile.defaultSpeedMS
        syncSpeedTuning()
    }

    public func toggleGazeOnlyFollow() {
        gazeOnlyFollow.toggle()
        controller.gazeOnlyMode = gazeOnlyFollow
    }

    public func adjustSpeedLimit(makeFaster: Bool) {
        let step = makeFaster ? 0.15 : -0.15
        maxSpeedMS = ((max(0.20, min(MavicMiniConstants.maxSafeAutonomousSpeedMS, maxSpeedMS + step))) * 100).rounded() / 100
        if maxSpeedMS <= 0.55 {
            speedProfile = .cine
        } else if maxSpeedMS <= 1.35 {
            speedProfile = .normal
        } else {
            speedProfile = .sport
        }
        syncSpeedTuning(customSpeedOverride: maxSpeedMS)
    }

    private func syncSpeedTuning(customSpeedOverride: Double? = nil) {
        let spd = customSpeedOverride ?? speedProfile.defaultSpeedMS
        // Escalar tambien la velocidad de mirada proporcionalmente si el usuario sube/baja con Vel + / Vel -
        let yawLimit: Double
        switch speedProfile {
        case .cine:
            yawLimit = max(18.0, min(34.0, 24.0 * (spd / 0.35)))
            virtualStickManager.maxPitchStepPerTick = 0.035  // 0.70 m/s^2 (suave Cine)
            virtualStickManager.maxYawStepPerTick = 2.2      // 44 deg/s^2
        case .normal:
            yawLimit = max(38.0, min(65.0, 52.0 * (spd / 1.05)))
            virtualStickManager.maxPitchStepPerTick = 0.068  // 1.36 m/s^2 (progresivo Normal)
            virtualStickManager.maxYawStepPerTick = 4.8      // 96 deg/s^2
        case .sport:
            yawLimit = max(65.0, min(85.0, 82.0 * (spd / 1.85)))
            virtualStickManager.maxPitchStepPerTick = 0.095  // 1.90 m/s^2 (potente y progresivo Sport)
            virtualStickManager.maxYawStepPerTick = 7.5      // 150 deg/s^2
        }
        controller.applyTuningForSpeed(maxSpeed: spd, maxYaw: yawLimit, profile: speedProfile)
    }

    public func toggleInvertPitch() {
        invertPitchAxis.toggle()
        controller.invertPitchAxis = invertPitchAxis
    }

    public func toggleInvertYawRoll() {
        invertYawRollAxis.toggle()
        controller.invertYawRollAxis = invertYawRollAxis
    }

    public func setMode(_ newMode: FlightMode, currentHeadingDeg: Double = 0.0) {
        if newMode == .emergencyStop {
            triggerEmergencyStop(reason: "Boton Rojo de Panico activado")
            return
        }

        safetyWatchdog.clearEmergencyLatch()
        controller.resetAll()
        brakeLatched = false
        modeTransitionElapsedSec = 0.0
        searchElapsedSec = 0.0

        if newMode != .followMe {
            personTracker.reset()
        }

        switch newMode {
        case .patrol5x5:
            patrolOriginHeadingDeg = currentHeadingDeg
            patrolLegIdx = 0
            patrolLegDistM = 0.0
            patrolTurning = false
            controller.currentGimbalPitchDeg = -24.0
        case .scanSmoke:
            controller.currentGimbalPitchDeg = -16.0
        case .followMe:
            controller.currentGimbalPitchDeg = -10.0
        default:
            break
        }

        verifyElapsedSec = 0.0
        verifyHistory.removeAll()
        if newMode != .fireConfirmed {
            confirmedAlert = nil
        }

        mode = newMode
    }

    public func triggerEmergencyStop(reason: String = "Parada de emergencia") {
        mode = .emergencyStop
        emergencyReason = reason
        controller.resetAll()
        personTracker.reset()
        virtualStickManager.updateDesiredCommand(.zeroHover)
    }

    @discardableResult
    public func handleVoiceCommand(_ phrase: String, currentHeadingDeg: Double = 0.0) -> String {
        let clean = phrase.lowercased().trimmingCharacters(in: .whitespacesAndNewlines)
        if ["detente", "para", "emergencia", "alto", "stop"].contains(where: { clean.contains($0) }) {
            setMode(.manualIdle, currentHeadingDeg: currentHeadingDeg)
            return "Voz -> Hover seguro (Detenido)"
        }
        if clean.contains("sigueme") || clean.contains("sígueme") {
            setMode(.followMe, currentHeadingDeg: currentHeadingDeg)
            return "Voz -> Modo Sigueme de largo alcance activado"
        }
        if clean.contains("patrulla") {
            setMode(.patrol5x5, currentHeadingDeg: currentHeadingDeg)
            return "Voz -> Patrulla \(Int(patrolSideMeters))x\(Int(patrolSideMeters))m iniciada"
        }
        if clean.contains("humo") || clean.contains("fuego") || clean.contains("incendio") {
            setMode(.scanSmoke, currentHeadingDeg: currentHeadingDeg)
            return "Voz -> Escaneo 360 de humo/fuego activado"
        }
        return "Comando no reconocido: '\(phrase)'"
    }

    // MARK: - Bucle Principal de Decision (20 Hz)

    @discardableResult
    public func step(
        dt: Double,
        telemetry: DroneTelemetry,
        detections: [DetectionBox],
        visionSequence: UInt64 = 0,
        visionTimestamp: TimeInterval = 0,
        frontalHazardScore: Double,
        manualSticks: ManualStickInput? = nil
    ) -> StateMachineSnapshot {
        let safeDt = max(1e-3, min(0.25, dt))

        // 1. En modo SIGUEME, NO desactivar el seguimiento aunque se toquen los sticks
        //    (solo Hover, Panico o cambiar de modo lo desactiva, como pidio el piloto).
        if let sticks = manualSticks, sticks.maxDeflection >= Self.rcOverrideStickThreshold {
            if mode == .emergencyStop {
                safetyWatchdog.clearEmergencyLatch()
                mode = .manualIdle
            } else if mode != .manualIdle && mode != .followMe {
                setMode(.manualIdle, currentHeadingDeg: telemetry.headingDeg)
            }
        }

        if mode == .emergencyStop {
            let snap = StateMachineSnapshot(
                mode: .emergencyStop,
                command: VirtualStickCommand(gimbalPitchDeg: controller.currentGimbalPitchDeg),
                statusBanner: "EMERGENCIA: \(emergencyReason) (Mueve un joystick o toca Hover para desbloquear)",
                trackedPerson: nil,
                estimatedPersonDistM: nil,
                targetFollowDistM: controller.targetDistanceMetersApprox,
                fireVerifyProgress: 0.0,
                confirmedFireAlert: confirmedAlert,
                frontalHazardScore: frontalHazardScore,
                patrolLegIndex: patrolLegIdx,
                patrolLegDistanceM: patrolLegDistM
            )
            latestSnapshot = snap
            virtualStickManager.updateDesiredCommand(snap.command)
            return snap
        }

        let personBoxes = detections.filter {
            $0.label == "person" && $0.confidence >= Self.personMinConfidence
        }
        let fireBoxes = detections.filter {
            ($0.label == "smoke" || $0.label == "fire") && $0.confidence >= Self.fireTriggerConfidence
        }
        let bestFire = fireBoxes.max(by: { $0.confidence < $1.confidence })

        if frontalHazardScore >= Self.obstacleBrakeThreshold {
            brakeLatched = true
        } else if frontalHazardScore <= Self.obstacleClearThreshold {
            brakeLatched = false
        }

        if (mode == .patrol5x5 || mode == .scanSmoke), let fireCandidate = bestFire {
            resumeModeAfterVerify = mode
            mode = .fireVerify
            verifyElapsedSec = 0.0
            verifyHistory.removeAll()
            lastFireBox = fireCandidate
            controller.resetAll()
        }

        var cmd = VirtualStickCommand(gimbalPitchDeg: controller.currentGimbalPitchDeg)
        var banner = "En espera (Hover)"
        var trackedPerson: TrackedTarget?
        var estPersonDistM: Double?
        var verifyProgress: Double = 0.0

        switch mode {
        case .manualIdle:
            if let sticks = manualSticks, sticks.maxDeflection > 0.01 {
                let pitchSign = invertPitchAxis ? -1.0 : 1.0
                let yawRollSign = invertYawRollAxis ? -1.0 : 1.0
                let yawRate = sticks.yaw * controller.maxYawLimitDegS * yawRollSign
                cmd = VirtualStickCommand(
                    pitch: (sticks.pitch * maxSpeedMS * pitchSign * 1000).rounded() / 1000,
                    roll: (sticks.roll * maxSpeedMS * yawRollSign * 1000).rounded() / 1000,
                    yaw: (yawRate * 100).rounded() / 100,
                    throttle: (sticks.throttle * MavicMiniConstants.maxSafeVerticalSpeedMS * 1000).rounded() / 1000,
                    yawIsAngleMode: false,
                    yawVisualRateNorm: sticks.yaw,
                    gimbalPitchDeg: controller.currentGimbalPitchDeg
                )
                banner = String(
                    format: "MANUAL [%@ %.2fm/s] -> Pitch %+.2f | Roll %+.2f | Yaw %+.1f",
                    speedProfile.rawValue, maxSpeedMS, cmd.pitch, cmd.roll, cmd.yaw
                )
            } else {
                banner = String(
                    format: "HOVER ESTABLE | Modo: %@ (VelMax %.2fm/s)",
                    speedProfile.rawValue, maxSpeedMS
                )
            }

        case .scanSmoke:
            cmd = VirtualStickCommand(
                pitch: 0.0,
                roll: 0.0,
                yaw: 16.0,
                throttle: 0.0,
                yawIsAngleMode: false,
                yawVisualRateNorm: 16.0 / MavicMiniConstants.maxSafeYawRateDegS,
                gimbalPitchDeg: -18.0
            )
            banner = "ESCANEANDO HORIZONTE (360) EN BUSCA DE HUMO..."

        case .patrol5x5:
            let res = stepPatrolSquare(dt: safeDt, telemetry: telemetry)
            cmd = res.0
            banner = res.1

        case .fireVerify:
            let res = stepFireVerification(dt: safeDt, telemetry: telemetry, bestFire: bestFire)
            cmd = res.0
            banner = res.1
            verifyProgress = res.2

        case .fireConfirmed:
            if let fire = bestFire {
                cmd = controller.computeCenterTargetHover(cx: fire.cx, cy: fire.cy, dt: safeDt)
            }
            if let alert = confirmedAlert {
                let g = alert.geoEstimate
                banner = String(
                    format: "INCENDIO CONFIRMADO! GPS: %.5f, %.5f (a %.1fm)",
                    g.latitude, g.longitude, g.groundDistanceM
                )
            } else {
                banner = "INCENDIO CONFIRMADO - Manteniendo posicion"
            }

        case .followMe:
            let currentYawRate = virtualStickManager.lastSentCommand.yawIsAngleMode
                ? 0.0 : virtualStickManager.lastSentCommand.yaw
            trackedPerson = personTracker.update(
                personDetections: personBoxes,
                frameSequence: visionSequence,
                frameTimestamp: visionTimestamp,
                controlDt: safeDt,
                droneYawRateDegS: currentYawRate
            )
            let targetM = controller.targetDistanceMetersApprox
            if let sticks = manualSticks, sticks.maxDeflection > 0.08 {
                let pitchSign = invertPitchAxis ? -1.0 : 1.0
                let yawRollSign = invertYawRollAxis ? -1.0 : 1.0
                cmd = VirtualStickCommand(
                    pitch: sticks.pitch * maxSpeedMS * pitchSign,
                    roll: sticks.roll * maxSpeedMS * yawRollSign,
                    yaw: sticks.yaw * controller.maxYawLimitDegS * yawRollSign,
                    throttle: sticks.throttle * MavicMiniConstants.maxSafeVerticalSpeedMS,
                    yawIsAngleMode: false,
                    yawVisualRateNorm: sticks.yaw,
                    gimbalPitchDeg: controller.currentGimbalPitchDeg
                )
                banner = "SIGUEME ACTIVO (Ajuste manual temporal - Suelta el stick para continuar)"
            } else if let tp = trackedPerson {
                searchElapsedSec = 0.0
                estPersonDistM = tp.estimatedDistanceM
                cmd = controller.computeFollowPerson(
                    cx: tp.cx,
                    cy: tp.cy,
                    estimatedDistM: tp.estimatedDistanceM,
                    vx: tp.vx,
                    vy: tp.vy,
                    radialVelocityMS: tp.radialVelocityMS,
                    droneAltitudeM: telemetry.altitudeM,
                    dt: safeDt
                )
                if tp.isCoasting {
                    // En coasting solo amortiguar el giro suavemente sin moverse jamas de sitio
                    let coastDecay = max(0.0, 1.0 - tp.coastProgress * 1.6)
                    cmd.pitch = 0.0
                    cmd.roll = 0.0
                    cmd.yaw = (cmd.yaw * coastDecay * 100).rounded() / 100
                    banner = String(
                        format: "SIGUIENDO CON LA MIRADA [ID #%d] (~%.2fm) - Manteniendo posicion...",
                        tp.targetID, tp.estimatedDistanceM
                    )
                } else if cmd.pitch == 0.0 && abs(cmd.yaw) < 0.5 {
                    banner = String(
                        format: "FIJO EN SU SITIO (~%.2fm) - Mirada centrada y estable",
                        tp.estimatedDistanceM
                    )
                } else {
                    banner = gazeOnlyFollow
                        ? String(
                            format: "SIGUIENDO CON LA MIRADA [ID #%d] (~%.2fm) | Giro %+.1fd/s (Posicion fija)",
                            tp.targetID, tp.estimatedDistanceM, cmd.yaw
                        )
                        : String(
                            format: "SIGUEME 1.0m [ID #%d] %.2fm -> %.2fm | Avance %+.2fm/s | Giro %+.1fd/s",
                            tp.targetID, tp.estimatedDistanceM, targetM, cmd.pitch, cmd.yaw
                        )
                }
            } else {
                // Si saliste de camara, girar en tu busqueda a velocidad acorde al modo (Cine 12, Normal 22, Sport 32 d/s)
                searchElapsedSec += safeDt
                let dirSign = invertYawRollAxis ? -1.0 : 1.0
                let searchRate: Double = (speedProfile == .cine) ? 12.0 : ((speedProfile == .normal) ? 22.0 : 32.0)
                let searchYaw: Double
                if personTracker.lastExitDirectionX != 0.0 && searchElapsedSec <= 3.5 {
                    searchYaw = personTracker.lastExitDirectionX * searchRate * dirSign
                } else {
                    searchYaw = 0.0
                }
                cmd = VirtualStickCommand(
                    pitch: 0.0,
                    roll: 0.0,
                    yaw: searchYaw,
                    throttle: 0.0,
                    yawIsAngleMode: false,
                    yawVisualRateNorm: searchYaw / MavicMiniConstants.maxSafeYawRateDegS,
                    gimbalPitchDeg: controller.currentGimbalPitchDeg
                )
                banner = searchYaw == 0.0
                    ? "SIGUEME (Posicion fija) - Esperando verte en camara..."
                    : "SIGUEME (Posicion fija) - Girando vista suave para buscarte..."
            }

        case .emergencyStop:
            break
        }

        // Rampa suave de entrada al cambiar de modo (0.75 segundos de fade-in sin tirones ni tambaleo!)
        modeTransitionElapsedSec += safeDt
        if modeTransitionElapsedSec < 0.75 && !cmd.yawIsAngleMode {
            let ramp = min(1.0, modeTransitionElapsedSec / 0.75)
            cmd.pitch = (cmd.pitch * ramp * 1000).rounded() / 1000
            cmd.roll = (cmd.roll * ramp * 1000).rounded() / 1000
            cmd.yaw = (cmd.yaw * ramp * 100).rounded() / 100
            cmd.throttle = (cmd.throttle * ramp * 1000).rounded() / 1000
        }

        // Prioridad #2: Escudo Frontal SOLO fuera de Sigueme
        if mode != .followMe && brakeLatched && cmd.pitch > 0.0 {
            cmd.pitch = 0.0
            cmd.activeBrake = true
            banner = String(
                format: "FRENO FRONTAL ACTIVO (Riesgo %.0f%%) - Avance bloqueado!",
                frontalHazardScore * 100.0
            )
        }

        let safeCmd = safetyWatchdog.sanitizeCommand(cmd, telemetry: telemetry, enforceVisionHeartbeat: false)
        virtualStickManager.updateDesiredCommand(safeCmd)

        let snapshot = StateMachineSnapshot(
            mode: mode,
            command: safeCmd,
            statusBanner: banner,
            trackedPerson: trackedPerson,
            estimatedPersonDistM: estPersonDistM,
            targetFollowDistM: controller.targetDistanceMetersApprox,
            fireVerifyProgress: verifyProgress,
            confirmedFireAlert: confirmedAlert,
            frontalHazardScore: frontalHazardScore,
            patrolLegIndex: patrolLegIdx,
            patrolLegDistanceM: patrolLegDistM
        )
        latestSnapshot = snapshot
        return snapshot
    }

    // MARK: - Subrutinas de Patrulla 5x5 y Verificacion de Incendio

    private static func shortestAngleDiffDeg(target: Double, current: Double) -> Double {
        var diff = (target - current + 180.0).truncatingRemainder(dividingBy: 360.0)
        if diff < 0 { diff += 360.0 }
        return diff - 180.0
    }

    private static func normalizeDJIAngleDeg(_ angle: Double) -> Double {
        var norm = (angle + 180.0).truncatingRemainder(dividingBy: 360.0)
        if norm < 0 { norm += 360.0 }
        return norm - 180.0
    }

    private func stepPatrolSquare(
        dt: Double,
        telemetry: DroneTelemetry
    ) -> (VirtualStickCommand, String) {
        let targetHeading = Self.normalizeDJIAngleDeg(patrolOriginHeadingDeg + Double(patrolLegIdx) * 90.0)
        let signedErr = Self.shortestAngleDiffDeg(target: targetHeading, current: telemetry.headingDeg)
        let headingErr = abs(signedErr)
        let visualYaw = max(-1.0, min(1.0, signedErr / 45.0))

        if patrolTurning {
            if headingErr <= 3.5 {
                patrolTurning = false
                patrolLegDistM = 0.0
            } else {
                return (
                    VirtualStickCommand(
                        pitch: 0.0,
                        roll: 0.0,
                        yaw: (targetHeading * 10).rounded() / 10,
                        throttle: 0.0,
                        yawIsAngleMode: true,
                        yawVisualRateNorm: visualYaw,
                        gimbalPitchDeg: -26.0
                    ),
                    String(format: "PATRULLA Lado %d/4: Girando a %+.0f deg", patrolLegIdx + 1, targetHeading)
                )
            }
        }

        let actualSpeed = telemetry.velocityForwardMS > 0.05 ? telemetry.velocityForwardMS : patrolSpeedMS
        if !brakeLatched {
            patrolLegDistM += actualSpeed * dt
        }

        let remainingM = max(0.0, patrolSideMeters - patrolLegDistM)
        let speedCmd = min(patrolSpeedMS, max(0.25, remainingM * 0.85))

        if patrolLegDistM >= patrolSideMeters {
            patrolLegIdx = (patrolLegIdx + 1) % 4
            patrolTurning = true
            let nextHeading = Self.normalizeDJIAngleDeg(patrolOriginHeadingDeg + Double(patrolLegIdx) * 90.0)
            let nextErr = Self.shortestAngleDiffDeg(target: nextHeading, current: telemetry.headingDeg)
            return (
                VirtualStickCommand(
                    pitch: 0.0,
                    roll: 0.0,
                    yaw: (nextHeading * 10).rounded() / 10,
                    throttle: 0.0,
                    yawIsAngleMode: true,
                    yawVisualRateNorm: max(-1.0, min(1.0, nextErr / 45.0)),
                    gimbalPitchDeg: -26.0
                ),
                "PATRULLA Esquina alcanzada -> Girando 90 deg"
            )
        }

        return (
            VirtualStickCommand(
                pitch: (speedCmd * 100).rounded() / 100,
                roll: 0.0,
                yaw: (targetHeading * 10).rounded() / 10,
                throttle: 0.0,
                yawIsAngleMode: true,
                yawVisualRateNorm: visualYaw,
                gimbalPitchDeg: -26.0
            ),
            String(format: "PATRULLA Lado %d/4: %.1fm / %.1fm", patrolLegIdx + 1, patrolLegDistM, patrolSideMeters)
        )
    }

    private func stepFireVerification(
        dt: Double,
        telemetry: DroneTelemetry,
        bestFire: DetectionBox?
    ) -> (VirtualStickCommand, String, Double) {
        verifyElapsedSec += dt
        verifyHistory.append(bestFire != nil)
        if verifyHistory.count > maxVerifyHistoryCount {
            verifyHistory.removeFirst()
        }

        let cmd: VirtualStickCommand
        if let fire = bestFire {
            lastFireBox = fire
            cmd = controller.computeCenterTargetHover(cx: fire.cx, cy: fire.cy, dt: dt)
        } else if let last = lastFireBox {
            cmd = controller.computeCenterTargetHover(cx: last.cx, cy: last.cy, dt: dt)
        } else {
            cmd = VirtualStickCommand(gimbalPitchDeg: controller.currentGimbalPitchDeg)
        }

        let progress = min(1.0, verifyElapsedSec / Self.fireVerifyDurationSec)
        let hits = verifyHistory.filter { $0 }.count
        let hitRatio = verifyHistory.isEmpty ? 0.0 : Double(hits) / Double(verifyHistory.count)

        if verifyElapsedSec >= Self.fireVerifyDurationSec {
            if hitRatio >= Self.firePersistenceMinRatio, let confirmedBox = lastFireBox {
                let geo = FlightMath.estimateFireGPS(
                    droneLat: telemetry.latitude,
                    droneLon: telemetry.longitude,
                    altitudeM: telemetry.altitudeM,
                    headingDeg: telemetry.headingDeg,
                    gimbalPitchDeg: cmd.gimbalPitchDeg,
                    targetCX: confirmedBox.cx,
                    targetCY: confirmedBox.cy
                )
                confirmedAlert = FireAlertEvent(
                    label: confirmedBox.label,
                    confidence: confirmedBox.confidence,
                    persistenceRatio: (hitRatio * 100).rounded() / 100,
                    geoEstimate: geo,
                    droneAltitudeM: telemetry.altitudeM,
                    gimbalPitchDeg: cmd.gimbalPitchDeg
                )
                mode = .fireConfirmed
                return (
                    cmd,
                    String(format: "INCENDIO CONFIRMADO (%.0f%% persistencia) -> GPS listo!", hitRatio * 100),
                    1.0
                )
            }

            mode = resumeModeAfterVerify
            verifyElapsedSec = 0.0
            verifyHistory.removeAll()
            return (
                VirtualStickCommand(gimbalPitchDeg: -26.0),
                "Falsa alarma descartada -> Reanudando patrullaje",
                0.0
            )
        }

        return (
            cmd,
            String(
                format: "VERIFICANDO HUMO/FUEGO (%.1f/%.1fs | Persistencia %.0f%%)",
                verifyElapsedSec, Self.fireVerifyDurationSec, hitRatio * 100
            ),
            progress
        )
    }
}

extension DroneStateMachine: SafetyWatchdogDelegate {
    public func safetyWatchdogDidDetectPhysicalStickInput(_ sticks: ManualStickInput, maxDeflection: Double) {
        // En modo Sigueme NO apagar la funcion a menos que el piloto empuje la palanca fisica a fondo (>65%)
        if mode == .followMe && maxDeflection < 0.65 {
            return
        }
        if virtualStickManager.isVirtualStickActive {
            virtualStickManager.stopVirtualStickLoop()
        }
        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            if self.mode != .manualIdle {
                self.setMode(.manualIdle, currentHeadingDeg: self.virtualStickManager.latestTelemetry.headingDeg)
            }
        }
    }

    public func safetyWatchdogDidTriggerEmergencyStop(reason: String) {
        DispatchQueue.main.async { [weak self] in
            self?.triggerEmergencyStop(reason: reason)
        }
    }
}
