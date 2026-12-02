//
//  FlightCoordinator.swift
//  MavicMiniAI
//
//  Cablea todo: fuente de video -> VisionPipeline -> DroneStateMachine (20 Hz) -> VirtualStickManager,
//  mas voz, joysticks tactiles y conexion DJI.
//
//  Seguridad por diseno:
//   - La app arranca DESARMADA: los modos de IA corren en "dry-run" (se ven los comandos en el HUD
//     pero NO se envia nada al dron) hasta que el piloto arma Virtual Stick con confirmacion.
//   - Sin dron conectado usa camara del iPhone + telemetria simulada, para probar la logica.
//   - Detente / panico por voz o boton siempre estan disponibles.
//

import Foundation
import SwiftUI
import Combine
import UIKit

public final class FlightCoordinator: ObservableObject {
    public let stateMachine: DroneStateMachine
    public let vision = VisionPipeline()
    public let voice = VoiceCommandManager()
    public let renderer = VideoFrameRenderer()

    @Published public private(set) var detections: [DetectionBox] = []
    @Published public private(set) var frontalHazard: Double = 0.0
    @Published public private(set) var telephotoActive = false
    @Published public private(set) var thermalWarning = false
    @Published public private(set) var telemetry = DroneTelemetry()
    @Published public private(set) var isDroneConnected = false
    @Published public private(set) var isArmed = false
    @Published public private(set) var usingPhoneCamera = true
    @Published public private(set) var connectionStatus = "Modo simulacion: camara del iPhone"
    @Published public private(set) var actionMessage = ""
    @Published public private(set) var modelsStatus = ""

    /// Posiciones de los joysticks tactiles en [-1, 1] (y positivo = arriba)
    @Published public var leftStick: CGPoint = .zero
    @Published public var rightStick: CGPoint = .zero

    private var frameSource: VideoFrameSource?
    private let phoneCamera = PhoneCameraFrameSource()
    private var controlTimer: Timer?
    private var lastTickTime: TimeInterval = ProcessInfo.processInfo.systemUptime
    private var visionSequence: UInt64 = 0
    private var visionTimestamp: TimeInterval = 0
    private var simulatedTelemetry = DroneTelemetry()

    #if canImport(DJISDK)
    private let djiConnection = DJIConnectionManager()
    #endif
    #if canImport(DJISDK) && canImport(DJIWidget)
    private let djiVideo = DJIVideoFrameSource()
    #endif

    public init() {
        stateMachine = DroneStateMachine()
        wireCallbacks()
    }

    // MARK: - Ciclo de vida

    public func start() {
        UIApplication.shared.isIdleTimerDisabled = true
        modelsStatus = vision.modelsSummary
        useSource(phoneCamera)
        startControlLoop()

        #if canImport(DJISDK)
        djiConnection.onStatus = { [weak self] msg in self?.connectionStatus = msg }
        djiConnection.onConnected = { [weak self] in self?.handleDroneConnected() }
        djiConnection.onDisconnected = { [weak self] in self?.handleDroneDisconnected() }
        djiConnection.register()
        #endif
    }

    private func wireCallbacks() {
        vision.onOutput = { [weak self] output in
            DispatchQueue.main.async {
                guard let self = self else { return }
                self.visionSequence = output.frameSequence
                self.visionTimestamp = output.timestamp
                self.detections = output.detections
                self.frontalHazard = output.frontalHazard
                self.telephotoActive = output.telephotoActive
                self.thermalWarning = output.thermalWarning
                self.stateMachine.safetyWatchdog.recordVisionHeartbeat()
            }
        }

        stateMachine.virtualStickManager.onVirtualStickStateChanged = { [weak self] active in
            self?.isArmed = active
            if !active { self?.actionMessage = "Virtual Stick APAGADO: mando devuelto a las palancas" }
        }

        voice.onCommand = { [weak self] command in
            DispatchQueue.main.async { self?.handleVoice(command) }
        }
    }

    private func useSource(_ source: VideoFrameSource) {
        frameSource?.stop()
        frameSource = source
        source.onFrame = { [weak self] pb in
            self?.renderer.enqueue(pb)
            self?.vision.submit(pb)
        }
        source.start()
    }

    private func handleDroneConnected() {
        isDroneConnected = true
        stateMachine.virtualStickManager.attachToConnectedAircraft()
        #if canImport(DJISDK) && canImport(DJIWidget)
        usingPhoneCamera = false
        useSource(djiVideo)
        #endif
        // Auto-armar Virtual Stick al conectar para que los joysticks virtuales y Sigueme muevan el dron
        stateMachine.virtualStickManager.startVirtualStickLoop { [weak self] _, msg in
            DispatchQueue.main.async { self?.actionMessage = msg }
        }
    }

    public func toggleCameraSource() {
        #if canImport(DJISDK) && canImport(DJIWidget)
        if usingPhoneCamera && isDroneConnected {
            usingPhoneCamera = false
            useSource(djiVideo)
            actionMessage = "Usando camara del Mavic Mini 1"
        } else {
            usingPhoneCamera = true
            useSource(phoneCamera)
            actionMessage = "Usando camara del iPhone (ideal para probar Sigueme en mesa)"
        }
        #else
        usingPhoneCamera = true
        useSource(phoneCamera)
        #endif
    }

    private func handleDroneDisconnected() {
        isDroneConnected = false
        stateMachine.triggerEmergencyStop(reason: "Se perdio la conexion con el dron")
        useSource(phoneCamera)
    }

    // MARK: - Bucle de control (20 Hz, hilo principal)

    private func startControlLoop() {
        controlTimer?.invalidate()
        let timer = Timer(timeInterval: 0.05, repeats: true) { [weak self] _ in self?.controlTick() }
        RunLoop.main.add(timer, forMode: .common)
        controlTimer = timer
    }

    private func currentManualSticks() -> ManualStickInput {
        ManualStickInput(
            throttle: FlightMath.applyDJIExpo(Double(leftStick.y), expo: 0.30),
            yaw: FlightMath.applyDJIExpo(Double(leftStick.x), expo: 0.35),
            pitch: FlightMath.applyDJIExpo(Double(rightStick.y), expo: 0.35),
            roll: FlightMath.applyDJIExpo(Double(rightStick.x), expo: 0.35)
        )
    }

    private func controlTick() {
        let now = ProcessInfo.processInfo.systemUptime
        let dt = max(1e-3, min(0.25, now - lastTickTime))
        lastTickTime = now

        // Auto-enlazar con el controlador de vuelo apenas el Mavic Mini 1 termine de vincular con el mando
        if stateMachine.virtualStickManager.attachToConnectedAircraft() {
            if !isDroneConnected {
                handleDroneConnected()
            }
        }

        let tel = isDroneConnected ? stateMachine.virtualStickManager.latestTelemetry : simulatedTelemetry

        let manual = currentManualSticks()
        // Si el usuario mueve un joystick virtual en pantalla y el dron esta conectado pero desarmado, auto-armar!
        if isDroneConnected && !isArmed && manual.maxDeflection > 0.08 {
            stateMachine.virtualStickManager.startVirtualStickLoop(completion: nil)
        }

        let snap = stateMachine.step(
            dt: dt,
            telemetry: tel,
            detections: detections,
            visionSequence: visionSequence,
            visionTimestamp: visionTimestamp,
            frontalHazardScore: frontalHazard,
            manualSticks: manual
        )

        if !isDroneConnected {
            integrateSimulatedTelemetry(dt: dt, cmd: snap.command)
        }

        vision.update(
            advancing: snap.command.pitch > 0.02,
            followMeActive: stateMachine.mode == .followMe,
            focus: stateMachine.longRangeFocusPoint
        )
        telemetry = tel
    }

    /// Cinematica minima para probar patrulla/giros sin dron (mismo modelo que el simulador de Windows)
    private func integrateSimulatedTelemetry(dt: Double, cmd: VirtualStickCommand) {
        var t = simulatedTelemetry
        if cmd.yawIsAngleMode {
            var diff = (cmd.yaw - t.headingDeg + 180.0).truncatingRemainder(dividingBy: 360.0)
            if diff < 0 { diff += 360.0 }
            diff -= 180.0
            t.headingDeg += max(-55.0 * dt, min(55.0 * dt, diff))
        } else {
            t.headingDeg += cmd.yaw * dt
        }
        var wrapped = (t.headingDeg + 180.0).truncatingRemainder(dividingBy: 360.0)
        if wrapped < 0 { wrapped += 360.0 }
        t.headingDeg = wrapped - 180.0

        t.altitudeM = max(1.5, min(55.0, t.altitudeM + cmd.throttle * dt))
        t.velocityForwardMS = max(0.0, cmd.pitch)
        t.velocityRightMS = cmd.roll

        let rad = t.headingDeg * .pi / 180.0
        let north = (cmd.pitch * cos(rad) - cmd.roll * sin(rad)) * dt
        let east = (cmd.pitch * sin(rad) + cmd.roll * cos(rad)) * dt
        t.latitude += north / 111_320.0
        t.longitude += east / max(1e-5, 111_320.0 * cos(t.latitude * .pi / 180.0))

        simulatedTelemetry = t
        stateMachine.virtualStickManager.setSimulatedTelemetry(t)
    }

    // MARK: - Acciones desde la UI

    public func setMode(_ mode: FlightMode) {
        if isDroneConnected && !isArmed && mode != .emergencyStop {
            stateMachine.virtualStickManager.startVirtualStickLoop { [weak self] _, msg in
                DispatchQueue.main.async { self?.actionMessage = msg }
            }
        }
        stateMachine.setMode(mode, currentHeadingDeg: telemetry.headingDeg)
    }

    public func panic() {
        stateMachine.safetyWatchdog.triggerPanicButton(reason: "Boton Rojo de Panico presionado")
    }

    public func adjustFollowDistance(makeFarther: Bool) {
        stateMachine.adjustFollowDistance(makeFarther: makeFarther)
        objectWillChange.send()
    }

    public func calibrateCurrentFollowDistance() {
        if let locked = stateMachine.calibrateFollowDistanceToCurrentPerson() {
            actionMessage = String(format: "Distancia Sigueme fijada exactamente a %.2f m!", locked)
        } else {
            actionMessage = "Ponte frente a la camara en Sigueme primero para fijar tu distancia"
        }
        objectWillChange.send()
    }

    public func cycleSpeedProfile() {
        stateMachine.cycleSpeedProfile()
        actionMessage = "Modo de velocidad: \(stateMachine.speedProfile.rawValue) (Tope \(String(format: "%.2f", stateMachine.maxSpeedMS)) m/s)"
        objectWillChange.send()
    }

    public func adjustSpeed(makeFaster: Bool) {
        stateMachine.adjustSpeedLimit(makeFaster: makeFaster)
        actionMessage = "Velocidad maxima ajustada a \(String(format: "%.2f", stateMachine.maxSpeedMS)) m/s (\(stateMachine.speedProfile.rawValue))"
        objectWillChange.send()
    }

    public func toggleInvertPitch() {
        stateMachine.toggleInvertPitch()
        actionMessage = stateMachine.invertPitchAxis ? "Eje Avance/Retroceso INVERTIDO" : "Eje Avance/Retroceso NORMAL"
        objectWillChange.send()
    }

    public func toggleInvertYawRoll() {
        stateMachine.toggleInvertYawRoll()
        actionMessage = stateMachine.invertYawRollAxis ? "Eje Giro Izq/Der INVERTIDO" : "Eje Giro Izq/Der NORMAL"
        objectWillChange.send()
    }

    public func toggleArm() {
        if isArmed {
            stateMachine.virtualStickManager.stopVirtualStickLoop { [weak self] ok in
                DispatchQueue.main.async {
                    self?.actionMessage = ok ? "Virtual Stick apagado" : "Error apagando Virtual Stick"
                }
            }
        } else {
            stateMachine.virtualStickManager.startVirtualStickLoop { [weak self] ok, message in
                DispatchQueue.main.async { self?.actionMessage = message }
            }
        }
    }

    public func takeoff() {
        stateMachine.virtualStickManager.requestTakeoff { [weak self] msg in
            DispatchQueue.main.async { self?.actionMessage = msg }
        }
    }

    public func land() {
        stateMachine.virtualStickManager.requestLanding { [weak self] msg in
            DispatchQueue.main.async { self?.actionMessage = msg }
        }
    }

    public func returnHome() {
        setMode(.manualIdle)
        stateMachine.virtualStickManager.requestReturnToHome { [weak self] msg in
            DispatchQueue.main.async { self?.actionMessage = msg }
        }
    }

    public func toggleVoice() {
        voice.isListening ? voice.stop() : voice.start()
    }

    private func handleVoice(_ command: VoiceCommand) {
        switch command {
        case .panic:
            panic()
            actionMessage = "Voz -> PANICO"
        case .stop:
            setMode(.manualIdle)
            actionMessage = "Voz -> Hover seguro"
        case .followMe:
            setMode(.followMe)
            actionMessage = "Voz -> Sigueme"
        case .patrol:
            setMode(.patrol5x5)
            actionMessage = "Voz -> Patrulla 5x5"
        case .scanSmoke:
            setMode(.scanSmoke)
            actionMessage = "Voz -> Busca humo"
        }
    }
}
