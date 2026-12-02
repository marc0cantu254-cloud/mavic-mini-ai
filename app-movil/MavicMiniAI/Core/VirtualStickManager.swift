//
//  VirtualStickManager.swift
//  MavicMiniAI
//
//  Puente de tiempo real (20 Hz = cada 50 ms) entre la Maquina de Estados en Swift
//  y el controlador de vuelo del DJI Mavic Mini 1 mediante DJI Mobile SDK v4.
//
//  Detalle critico de ingenieria DJI MSDK v4:
//  Cuando rollPitchCoordinateSystem == .body y rollPitchControlMode == .velocity,
//  en DJIVirtualStickFlightControlData los campos .pitch y .roll estan intercambiados
//  en la convencion interna de DJI (roll mueve el eje X Longitudinal [Avanzar/Retroceder]
//  y pitch mueve el eje Y Lateral [Derecha/Izquierda]).
//  La propiedad `useDJIBodyVelocityAxisSwap` (activada por defecto) corrige esto
//  transparentemente para que `cmd.pitch` siempre sea Avanzar y `cmd.roll` sea Derecha.
//

import Foundation
#if canImport(DJISDK)
import DJISDK
#endif

public final class VirtualStickManager: NSObject {
    /// Frecuencia del bucle Virtual Stick (20 Hz recomendado por DJI, dentro del rango 5-25 Hz)
    public let loopFrequencyHz: Double = 20.0
    /// Corrige el intercambio de ejes Pitch/Roll de DJI MSDK v4 en modo Body + Velocity
    public var useDJIBodyVelocityAxisSwap: Bool = true

    /// Notifica (en main) cada vez que Virtual Stick se activa o se apaga (p.ej. por override de palanca fisica)
    public var onVirtualStickStateChanged: ((Bool) -> Void)?

    public private(set) var isVirtualStickActive: Bool = false {
        didSet {
            guard oldValue != isVirtualStickActive else { return }
            let value = isVirtualStickActive
            DispatchQueue.main.async { [weak self] in self?.onVirtualStickStateChanged?(value) }
        }
    }

    /// Si la maquina de estados deja de actualizar el comando por mas de este tiempo (app congelada),
    /// el bucle de 20 Hz fuerza Hover en lugar de repetir el ultimo comando indefinidamente.
    public let commandStalenessLimitSec: TimeInterval = 0.30
    private var pendingCommandTimestamp: TimeInterval = 0
    public private(set) var latestTelemetry = DroneTelemetry()
    public private(set) var lastSentCommand = VirtualStickCommand.zeroHover

    private let safetyWatchdog: SafetyWatchdog
    private let controlQueue = DispatchQueue(label: "com.mavicminiai.virtualstick.20hz", qos: .userInteractive)
    private var timer: DispatchSourceTimer?
    private var pendingCommand = VirtualStickCommand.zeroHover
    private var gimbalTickCounter: Int = 0
    private var lastAppliedGimbalDeg: Double = -14.0

    // Amortiguador fisico progresivo a 20 Hz (escala con el modo CINE / NORMAL / SPORT sin dejar cabecear al dron)
    private var dampedPitch: Double = 0.0
    private var dampedRoll: Double = 0.0
    private var dampedYawRate: Double = 0.0
    private var dampedThrottle: Double = 0.0
    public var maxPitchStepPerTick: Double = 0.035   // CINE: 0.70 m/s^2 | NORMAL: 1.35 m/s^2 | SPORT: 1.90 m/s^2
    public var maxYawStepPerTick: Double = 2.2       // CINE: 44 d/s^2   | NORMAL: 95 d/s^2   | SPORT: 150 d/s^2
    private var yawModeSwitchCooldownTicks: Int = 0

    public init(safetyWatchdog: SafetyWatchdog) {
        self.safetyWatchdog = safetyWatchdog
        super.init()
    }

    deinit {
        stopVirtualStickLoop()
    }

    // MARK: - Actualizacion de Comandos desde la Maquina de Estados

    public func updateDesiredCommand(_ command: VirtualStickCommand) {
        controlQueue.async { [weak self] in
            guard let self = self else { return }
            self.pendingCommand = self.safetyWatchdog.sanitizeCommand(
                command,
                telemetry: self.latestTelemetry
            )
            self.pendingCommandTimestamp = ProcessInfo.processInfo.systemUptime
        }
    }

    /// Solo para pruebas sin dron conectado: inyecta telemetria simulada.
    public func setSimulatedTelemetry(_ telemetry: DroneTelemetry) {
        controlQueue.async { [weak self] in self?.latestTelemetry = telemetry }
    }

    // MARK: - Acciones de vuelo del SDK (despegue / aterrizaje / regreso a casa)

    public func requestTakeoff(completion: ((String) -> Void)? = nil) {
        #if canImport(DJISDK)
        guard let fc = (DJISDKManager.product() as? DJIAircraft)?.flightController else {
            completion?("Dron no conectado"); return
        }
        fc.startTakeoff { error in completion?(error?.localizedDescription ?? "Despegue iniciado") }
        #else
        completion?("Simulacion: despegue no disponible sin SDK")
        #endif
    }

    public func requestLanding(completion: ((String) -> Void)? = nil) {
        #if canImport(DJISDK)
        guard let fc = (DJISDKManager.product() as? DJIAircraft)?.flightController else {
            completion?("Dron no conectado"); return
        }
        fc.startLanding { error in completion?(error?.localizedDescription ?? "Aterrizaje iniciado") }
        #else
        completion?("Simulacion: aterrizaje no disponible sin SDK")
        #endif
    }

    /// RTH: apaga Virtual Stick primero para que el firmware tome el mando del regreso.
    public func requestReturnToHome(completion: ((String) -> Void)? = nil) {
        stopVirtualStickLoop { _ in
            #if canImport(DJISDK)
            guard let fc = (DJISDKManager.product() as? DJIAircraft)?.flightController else {
                completion?("Dron no conectado"); return
            }
            fc.startGoHome { error in completion?(error?.localizedDescription ?? "Regreso a casa iniciado") }
            #else
            completion?("Simulacion: RTH no disponible sin SDK")
            #endif
        }
    }

    // MARK: - Conexion inicial de delegados de telemetria y Inicio / Parada del Bucle de 20 Hz

    @discardableResult
    public func attachToConnectedAircraft() -> Bool {
        #if canImport(DJISDK)
        guard let aircraft = DJISDKManager.product() as? DJIAircraft,
              let fc = aircraft.flightController else { return false }
        if aircraft.remoteController?.delegate == nil {
            aircraft.remoteController?.delegate = safetyWatchdog
        }
        if fc.delegate == nil {
            fc.delegate = self
        }
        return true
        #else
        return false
        #endif
    }

    public func startVirtualStickLoop(completion: ((Bool, String) -> Void)? = nil) {
        #if canImport(DJISDK)
        guard let aircraft = DJISDKManager.product() as? DJIAircraft,
              let fc = aircraft.flightController else {
            completion?(false, "Mavic Mini 1 no detectado en DJISDKManager")
            return
        }

        aircraft.remoteController?.delegate = safetyWatchdog
        fc.delegate = self

        // Configuracion oficial de ejes para navegacion por vision en Mavic Mini 1
        fc.isVirtualStickAdvancedModeEnabled = true
        fc.rollPitchCoordinateSystem = .body
        fc.rollPitchControlMode = .velocity
        fc.verticalControlMode = .velocity
        fc.yawControlMode = .angularVelocity

        fc.setVirtualStickModeEnabled(true) { [weak self] error in
            guard let self = self else { return }
            if let error = error {
                self.isVirtualStickActive = false
                completion?(false, "Error activando Virtual Stick: \(error.localizedDescription)")
                return
            }
            self.isVirtualStickActive = true
            self.launch20HzTimer()
            completion?(true, "Virtual Stick 20 Hz ACTIVO en Mavic Mini 1")
        }
        #else
        // Modo Simulador en Xcode sin el dron fisico conectado por cable
        isVirtualStickActive = true
        launch20HzTimer()
        completion?(true, "Virtual Stick 20 Hz ACTIVO (Modo Simulador Local)")
        #endif
    }

    /// Apaga Virtual Stick de inmediato (< 20 ms) y devuelve el control 100% a las palancas fisicas
    public func stopVirtualStickLoop(completion: ((Bool) -> Void)? = nil) {
        timer?.cancel()
        timer = nil
        pendingCommand = .zeroHover
        lastSentCommand = .zeroHover
        dampedPitch = 0.0
        dampedRoll = 0.0
        dampedYawRate = 0.0
        dampedThrottle = 0.0
        isVirtualStickActive = false

        #if canImport(DJISDK)
        guard let aircraft = DJISDKManager.product() as? DJIAircraft,
              let fc = aircraft.flightController else {
            completion?(true)
            return
        }
        fc.setVirtualStickModeEnabled(false) { error in
            completion?(error == nil)
        }
        #else
        completion?(true)
        #endif
    }

    private func launch20HzTimer() {
        timer?.cancel()
        let newTimer = DispatchSource.makeTimerSource(flags: .strict, queue: controlQueue)
        let interval = 1.0 / loopFrequencyHz // 0.050s (50 ms)
        newTimer.schedule(deadline: .now(), repeating: interval, leeway: .milliseconds(2))
        newTimer.setEventHandler { [weak self] in
            self?.tick20Hz()
        }
        timer = newTimer
        newTimer.resume()
    }

    private static func approach(_ current: Double, target: Double, maxDelta: Double) -> Double {
        let diff = target - current
        if abs(diff) <= maxDelta { return target }
        return current + (diff > 0 ? maxDelta : -maxDelta)
    }

    private func tick20Hz() {
        guard isVirtualStickActive else { return }

        var source = pendingCommand
        let age = ProcessInfo.processInfo.systemUptime - pendingCommandTimestamp
        if age > commandStalenessLimitSec {
            source = .zeroHover
            source.gimbalPitchDeg = pendingCommand.gimbalPitchDeg
        }
        let targetCmd = safetyWatchdog.sanitizeCommand(source, telemetry: latestTelemetry)

        // Rampa anti-tambaleo a 20 Hz (dt = 0.05s):
        // Limita aceleracion maxima a 0.70 m/s^2 (0.035 m/s por tick) y giro a 40 deg/s^2 (2.0 deg/s por tick)
        // para que el Mavic Mini 1 JAMAS cabecee bruscamente al frenar o cambiar de modo!
        if safetyWatchdog.isEmergencyLatched {
            dampedPitch = 0.0
            dampedRoll = 0.0
            dampedYawRate = 0.0
            dampedThrottle = 0.0
        } else {
            // Al frenar (volver hacia 0), limitar desaceleracion maxima a 0.068 por tick (1.36 m/s^2)
            // para que incluso viniendo rapido en modo Sport el dron frene nivelado sin desequilibrarse!
            let isBrakingPitch = abs(targetCmd.pitch) < abs(dampedPitch)
            let effPitchStep = isBrakingPitch ? min(maxPitchStepPerTick, 0.068) : maxPitchStepPerTick
            let isBrakingRoll = abs(targetCmd.roll) < abs(dampedRoll)
            let effRollStep = isBrakingRoll ? min(maxPitchStepPerTick, 0.068) : maxPitchStepPerTick

            dampedPitch = Self.approach(dampedPitch, target: targetCmd.pitch, maxDelta: effPitchStep)
            dampedRoll = Self.approach(dampedRoll, target: targetCmd.roll, maxDelta: effRollStep)
            dampedThrottle = Self.approach(dampedThrottle, target: targetCmd.throttle, maxDelta: 0.035)
            if !targetCmd.yawIsAngleMode {
                dampedYawRate = Self.approach(dampedYawRate, target: targetCmd.yaw, maxDelta: maxYawStepPerTick)
            } else {
                dampedYawRate = 0.0
            }
        }

        var safeCmd = targetCmd
        safeCmd.pitch = dampedPitch
        safeCmd.roll = dampedRoll
        safeCmd.throttle = dampedThrottle
        if !safeCmd.yawIsAngleMode {
            safeCmd.yaw = dampedYawRate
        }
        lastSentCommand = safeCmd

        #if canImport(DJISDK)
        guard let aircraft = DJISDKManager.product() as? DJIAircraft,
              let fc = aircraft.flightController else { return }

        // Proteccion al cambiar entre Angle Mode (Patrulla) y AngularVelocity (Hover / Sigueme):
        // envia 2 ciclos neutros (100 ms) para evitar latigazos del controlador interno de DJI!
        let desiredYawMode: DJIVirtualStickYawControlMode = safeCmd.yawIsAngleMode ? .angle : .angularVelocity
        if fc.yawControlMode != desiredYawMode {
            fc.yawControlMode = desiredYawMode
            yawModeSwitchCooldownTicks = 2
            dampedPitch = 0.0
            dampedRoll = 0.0
            dampedYawRate = 0.0
        }

        if yawModeSwitchCooldownTicks > 0 {
            yawModeSwitchCooldownTicks -= 1
            var neutral = DJIVirtualStickFlightControlData()
            neutral.pitch = 0
            neutral.roll = 0
            neutral.yaw = Float(safeCmd.yawIsAngleMode ? latestTelemetry.headingDeg : 0.0)
            neutral.verticalThrottle = 0
            fc.send(neutral, withCompletion: nil)
            return
        }

        var ctrlData = DJIVirtualStickFlightControlData()
        if useDJIBodyVelocityAxisSwap {
            // Convencion DJI MSDK v4 en Body + Velocity:
            // roll = velocidad longitudinal (Avanzar/Retroceder), pitch = velocidad lateral (Der/Izq)
            ctrlData.roll = Float(safeCmd.pitch)
            ctrlData.pitch = Float(safeCmd.roll)
        } else {
            ctrlData.pitch = Float(safeCmd.pitch)
            ctrlData.roll = Float(safeCmd.roll)
        }
        ctrlData.yaw = Float(safeCmd.yaw)
        ctrlData.verticalThrottle = Float(safeCmd.throttle)

        fc.send(ctrlData) { error in
            if error != nil {
                // Si el firmware desactivo VirtualStick momentaneamente, re-habilitarlo
                fc.setVirtualStickModeEnabled(true, withCompletion: nil)
            }
        }

        // Actualizar Gimbal a 10 Hz (1 de cada 2 ciclos) si el angulo cambio > 0.4 deg
        gimbalTickCounter += 1
        if gimbalTickCounter % 2 == 0,
           abs(safeCmd.gimbalPitchDeg - lastAppliedGimbalDeg) >= 0.4,
           let gimbal = aircraft.gimbal {
            lastAppliedGimbalDeg = safeCmd.gimbalPitchDeg
            let rotation = DJIGimbalRotation(
                pitchValue: NSNumber(value: safeCmd.gimbalPitchDeg),
                rollValue: nil,
                yawValue: nil,
                time: 0.10,
                mode: .absoluteAngle,
                ignore: false
            )
            gimbal.rotate(with: rotation, completion: nil)
        }
        #endif
    }
}

#if canImport(DJISDK)
extension VirtualStickManager: DJIFlightControllerDelegate {
    public func flightController(_ fc: DJIFlightController, didUpdate state: DJIFlightControllerState) {
        var tel = latestTelemetry
        tel.isConnected = true
        tel.isFlying = state.isFlying
        tel.altitudeM = Double(state.altitude)
        tel.headingDeg = state.attitude.yaw

        if let loc = state.aircraftLocation {
            tel.latitude = loc.coordinate.latitude
            tel.longitude = loc.coordinate.longitude
        }

        // Proyectar velocidades NED (North-East-Down) al marco del cuerpo del dron (Forward / Right)
        let yawRad = state.attitude.yaw * .pi / 180.0
        let vNorth = Double(state.velocityX)
        let vEast = Double(state.velocityY)
        tel.velocityForwardMS = vNorth * cos(yawRad) + vEast * sin(yawRad)
        tel.velocityRightMS = -vNorth * sin(yawRad) + vEast * cos(yawRad)

        latestTelemetry = tel
    }
}
#endif
