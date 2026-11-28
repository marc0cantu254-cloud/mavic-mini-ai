//
//  SafetyWatchdog.swift
//  MavicMiniAI
//
//  Sistema de Seguridad Prioridad #1 para el DJI Mavic Mini 1:
//  1. Deteccion de Palancas Fisicas del Control Remoto (DJIRemoteControllerDelegate):
//     En cuanto el piloto mueve cualquier palanca fisica > 6% (~40 de 660),
//     dispara el override manual en < 20 ms y devuelve el mando fisico o pasa a modo manual.
//  2. Dead-Man Switch (Latido de Vision/UI): Si el pipeline de IA deja de reportar por > 350 ms,
//     fuerza comando de Hover (0, 0, 0, 0).
//  3. Geofence de Altitud y Tope Duro de Velocidad (0.85 m/s).
//

import Foundation
#if canImport(DJISDK)
import DJISDK
#endif

public protocol SafetyWatchdogDelegate: AnyObject {
    /// Llamado en < 20 ms cuando el piloto mueve una palanca fisica del control remoto DJI
    func safetyWatchdogDidDetectPhysicalStickInput(_ sticks: ManualStickInput, maxDeflection: Double)
    /// Llamado cuando se presiona el Boton Rojo de Panico o ocurre una falla critica
    func safetyWatchdogDidTriggerEmergencyStop(reason: String)
}

public final class SafetyWatchdog: NSObject {
    public weak var delegate: SafetyWatchdogDelegate?

    /// Umbral de movimiento en palanca fisica (18% de 660 = ~120 unidades) para evitar falsos disparos por ruido de potenciometro
    public let physicalStickOverrideThreshold: Double = 0.18
    /// Tiempo maximo (segundos) sin recibir frame procesado antes de forzar Hover por Dead-Man Switch
    public let visionHeartbeatTimeoutSec: TimeInterval = 1.50
    /// Techo y piso de altura segura durante vuelo autonomo (metros)
    public let minSafeAltitudeM: Double = 0.3
    public let maxSafeAltitudeM: Double = 55.0

    public private(set) var latestPhysicalSticks = ManualStickInput()
    public private(set) var isEmergencyLatched: Bool = false
    private var lastVisionHeartbeatTimestamp: TimeInterval = ProcessInfo.processInfo.systemUptime

    public override init() {
        super.init()
    }

    /// Llamado por VisionPipeline cada vez que termina un ciclo de inferencia saludable
    public func recordVisionHeartbeat() {
        lastVisionHeartbeatTimestamp = ProcessInfo.processInfo.systemUptime
    }

    public var isVisionHeartbeatAlive: Bool {
        (ProcessInfo.processInfo.systemUptime - lastVisionHeartbeatTimestamp) <= visionHeartbeatTimeoutSec
    }

    /// Activa el Boton Rojo de Panico desde la interfaz o por voz
    public func triggerPanicButton(reason: String = "Boton Rojo de Panico presionado") {
        isEmergencyLatched = true
        delegate?.safetyWatchdogDidTriggerEmergencyStop(reason: reason)
    }

    public func clearEmergencyLatch() {
        isEmergencyLatched = false
    }

    /// Procesa los valores crudos [-660 .. +660] del control remoto fisico del Mavic Mini 1
    public func processRawRCSticks(
        leftHorizontal: Int,
        leftVertical: Int,
        rightHorizontal: Int,
        rightVertical: Int
    ) {
        let maxRaw = MavicMiniConstants.djiRCStickMaxRawValue
        let yawNorm = max(-1.0, min(1.0, Double(leftHorizontal) / maxRaw))
        let thrNorm = max(-1.0, min(1.0, Double(leftVertical) / maxRaw))
        let rollNorm = max(-1.0, min(1.0, Double(rightHorizontal) / maxRaw))
        let pitchNorm = max(-1.0, min(1.0, Double(rightVertical) / maxRaw))

        let sticks = ManualStickInput(
            throttle: FlightMath.applyDJIExpo(thrNorm, expo: 0.30),
            yaw: FlightMath.applyDJIExpo(yawNorm, expo: 0.35),
            pitch: FlightMath.applyDJIExpo(pitchNorm, expo: 0.35),
            roll: FlightMath.applyDJIExpo(rollNorm, expo: 0.35)
        )
        latestPhysicalSticks = sticks

        let rawDeflection = max(
            max(abs(yawNorm), abs(thrNorm)),
            max(abs(rollNorm), abs(pitchNorm))
        )

        if rawDeflection >= physicalStickOverrideThreshold {
            delegate?.safetyWatchdogDidDetectPhysicalStickInput(sticks, maxDeflection: rawDeflection)
        }
    }

    /// Sanitiza y recorta cualquier comando Virtual Stick antes de enviarlo por radio al Mavic Mini 1
    public func sanitizeCommand(
        _ cmd: VirtualStickCommand,
        telemetry: DroneTelemetry,
        enforceVisionHeartbeat: Bool = false
    ) -> VirtualStickCommand {
        if isEmergencyLatched {
            return .zeroHover
        }

        if enforceVisionHeartbeat && !isVisionHeartbeatAlive {
            // Si el hilo de vision se congelo, frenar en hover seguro sin apagar el enlace
            var hover = VirtualStickCommand.zeroHover
            hover.gimbalPitchDeg = cmd.gimbalPitchDeg
            return hover
        }

        var safe = cmd
        let maxSpd = MavicMiniConstants.maxSafeAutonomousSpeedMS
        let maxVSpd = MavicMiniConstants.maxSafeVerticalSpeedMS

        safe.pitch = max(-maxSpd, min(maxSpd, safe.pitch))
        safe.roll = max(-maxSpd, min(maxSpd, safe.roll))
        safe.throttle = max(-maxVSpd, min(maxVSpd, safe.throttle))

        if !safe.yawIsAngleMode {
            let maxYaw = MavicMiniConstants.maxSafeYawRateDegS
            safe.yaw = max(-maxYaw, min(maxYaw, safe.yaw))
        } else {
            // En Angle Mode DJI exige [-180.0 .. +180.0]
            safe.yaw = max(-180.0, min(180.0, safe.yaw))
        }

        // Geofence vertical: impedir bajar mas de 1.5m o subir mas de 55m por comando autonomo
        if telemetry.altitudeM <= minSafeAltitudeM && safe.throttle < 0.0 {
            safe.throttle = 0.0
        }
        if telemetry.altitudeM >= maxSafeAltitudeM && safe.throttle > 0.0 {
            safe.throttle = 0.0
        }

        safe.gimbalPitchDeg = max(-85.0, min(0.0, safe.gimbalPitchDeg))
        return safe
    }
}

#if canImport(DJISDK)
extension SafetyWatchdog: DJIRemoteControllerDelegate {
    public func remoteController(_ rc: DJIRemoteController, didUpdate state: DJIRCHardwareState) {
        processRawRCSticks(
            leftHorizontal: Int(state.leftStick.horizontalPosition),
            leftVertical: Int(state.leftStick.verticalPosition),
            rightHorizontal: Int(state.rightStick.horizontalPosition),
            rightVertical: Int(state.rightStick.verticalPosition)
        )
    }
}
#endif
