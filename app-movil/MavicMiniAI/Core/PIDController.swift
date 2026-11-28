//
//  PIDController.swift
//  MavicMiniAI
//
//  Traduccion 1-a-1 en Swift del controlador matematico calibrado en la Fase 1 v2:
//  - Doble filtro EMA (en error y en derivada) para eliminar vibraciones cuando Core ML
//    corre a 15 FPS y el Virtual Stick transmite a 20 Hz.
//  - Curva Expo estilo DJI RC + Zona Muerta continua + Limitador de aceleracion (Slew Rate).
//  - Seguimiento de largo alcance (~11.4m por defecto, regulable de ~5.5m a ~25m).
//  - Geolocalizacion remota de incendios por raycasting trigonometrico.
//

import Foundation

public enum FlightMath {
    /// Curva exponencial suave tipo DJI RC sobre un valor normalizado [-1.0 .. +1.0]
    public static func applyDJIExpo(_ normVal: Double, expo: Double = 0.32) -> Double {
        let x = max(-1.0, min(1.0, normVal))
        return (1.0 - expo) * x + expo * (x * x * x)
    }

    /// Estima la distancia real en metros a una persona segun la altura relativa de su bounding box
    public static func estimatePersonDistanceMeters(
        bboxHeightRatio: Double,
        personRealHeightM: Double = 1.72
    ) -> Double {
        let safeH = max(0.025, min(0.95, bboxHeightRatio))
        let vfovRad = MavicMiniConstants.verticalFOVDeg * .pi / 180.0
        let focalNorm = 0.5 / tan(vfovRad * 0.5) // ~1.193
        let dist = (personRealHeightM * focalNorm) / safeH
        return (dist * 10.0).rounded() / 10.0
    }

    /// Calcula la coordenada GPS real de una columna de humo o fuego a distancia usando trigonometria
    public static func estimateFireGPS(
        droneLat: Double,
        droneLon: Double,
        altitudeM: Double,
        headingDeg: Double,
        gimbalPitchDeg: Double,
        targetCX: Double = 0.5,
        targetCY: Double = 0.5
    ) -> GeoPointEstimate {
        let safeAlt = max(1.5, altitudeM)

        let pixelOffsetV = (targetCY - 0.5) * MavicMiniConstants.verticalFOVDeg
        let rawDepression = abs(gimbalPitchDeg) + pixelOffsetV
        let depressionDeg = max(4.0, min(89.5, rawDepression))

        let rawGroundDist = safeAlt / tan(depressionDeg * .pi / 180.0)
        let groundDistM = min(600.0, rawGroundDist)

        let pixelOffsetH = (targetCX - 0.5) * MavicMiniConstants.horizontalFOVDeg
        var bearingDeg = (headingDeg + pixelOffsetH).truncatingRemainder(dividingBy: 360.0)
        if bearingDeg < 0 { bearingDeg += 360.0 }
        let bearingRad = bearingDeg * .pi / 180.0

        let deltaNorthM = groundDistM * cos(bearingRad)
        let deltaEastM = groundDistM * sin(bearingRad)

        let metersPerDegLat = 111_320.0
        let metersPerDegLon = max(1e-5, 111_320.0 * cos(droneLat * .pi / 180.0))

        let estLat = droneLat + (deltaNorthM / metersPerDegLat)
        let estLon = droneLon + (deltaEastM / metersPerDegLon)

        return GeoPointEstimate(
            latitude: (estLat * 1_000_000).rounded() / 1_000_000,
            longitude: (estLon * 1_000_000).rounded() / 1_000_000,
            groundDistanceM: (groundDistM * 10.0).rounded() / 10.0,
            bearingDeg: (bearingDeg * 10.0).rounded() / 10.0
        )
    }
}

/// Controlador PID discreto de un eje con derivada filtrada, zona muerta y rampa de aceleracion
public final class PIDAxisController {
    public var kp: Double
    public var ki: Double
    public var kd: Double
    public var deadband: Double
    public var outputMin: Double
    public var outputMax: Double
    public var emaAlpha: Double
    public var dAlpha: Double
    public var expo: Double
    public var maxSlewPerSec: Double
    public var integralLimit: Double

    private var filteredError: Double?
    private var prevFilteredError: Double = 0.0
    private var filteredDerivative: Double = 0.0
    private var integral: Double = 0.0
    private var prevOutput: Double = 0.0

    public init(
        kp: Double,
        ki: Double,
        kd: Double,
        deadband: Double = 0.04,
        outputMin: Double = -1.0,
        outputMax: Double = 1.0,
        emaAlpha: Double = 0.28,
        dAlpha: Double = 0.22,
        expo: Double = 0.28,
        maxSlewPerSec: Double = 1.6,
        integralLimit: Double = 0.30
    ) {
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.deadband = deadband
        self.outputMin = outputMin
        self.outputMax = outputMax
        self.emaAlpha = emaAlpha
        self.dAlpha = dAlpha
        self.expo = expo
        self.maxSlewPerSec = maxSlewPerSec
        self.integralLimit = integralLimit
    }

    public func reset() {
        filteredError = nil
        prevFilteredError = 0.0
        filteredDerivative = 0.0
        integral = 0.0
        prevOutput = 0.0
    }

    public func update(rawError: Double, dt: Double) -> Double {
        guard dt > 1e-4 else { return prevOutput }

        // 1. Filtro EMA del error escalado por dt respecto a 20 Hz
        let currentFiltered: Double
        if let existing = filteredError {
            let alphaDt = 1.0 - pow(1.0 - emaAlpha, dt * 20.0)
            currentFiltered = existing + alphaDt * (rawError - existing)
        } else {
            currentFiltered = rawError
            prevFilteredError = rawError
        }
        filteredError = currentFiltered

        // 2. Zona muerta central continua (sin salto de escalon)
        let effectiveErr: Double
        if abs(currentFiltered) <= deadband {
            effectiveErr = 0.0
            integral *= 0.88
        } else {
            let sign = currentFiltered > 0.0 ? 1.0 : -1.0
            effectiveErr = currentFiltered - sign * deadband
        }

        // 3. Derivada filtrada de paso bajo (cero latigazos entre cuadros de YOLO)
        let rawDeriv = (currentFiltered - prevFilteredError) / dt
        prevFilteredError = currentFiltered
        let dAlphaDt = 1.0 - pow(1.0 - dAlpha, dt * 20.0)
        filteredDerivative += dAlphaDt * (rawDeriv - filteredDerivative)

        // 4. Integral con anti-windup
        integral += effectiveErr * dt
        integral = max(-integralLimit, min(integralLimit, integral))

        let rawOut = (kp * effectiveErr) + (ki * integral) + (kd * filteredDerivative)

        // 5. Curva Expo suave
        let span = max(1e-6, max(abs(outputMin), abs(outputMax)))
        var normOut = max(-1.0, min(1.0, rawOut / span))
        if expo > 0.0 {
            normOut = FlightMath.applyDJIExpo(normOut, expo: expo)
        }
        var shapedOut = max(outputMin, min(outputMax, normOut * span))

        // 6. Rampa maxima de aceleracion (Slew Rate Limiter)
        let maxDelta = maxSlewPerSec * dt
        let delta = shapedOut - prevOutput
        if abs(delta) > maxDelta {
            shapedOut = prevOutput + (delta > 0 ? maxDelta : -maxDelta)
        }

        if abs(shapedOut) < 1e-3 && effectiveErr == 0.0 {
            shapedOut = 0.0
        }

        prevOutput = shapedOut
        return shapedOut
    }
}

/// Coordinador de 4 ejes + Gimbal para el Mavic Mini 1
public final class DroneFlightController {
    public static let minTargetHeightRatio: Double = 0.08 // ~25.5 metros (muy lejos)
    public static let maxTargetHeightRatio: Double = 0.36 // ~5.7 metros (cerca)

    public private(set) var targetPersonHeightRatio: Double
    public var currentGimbalPitchDeg: Double = -14.0

    public let yawPID: PIDAxisController
    public let pitchPID: PIDAxisController
    public let rollPID: PIDAxisController
    public let gimbalPID: PIDAxisController

    public init(targetPersonHeightRatio: Double = 0.18) {
        self.targetPersonHeightRatio = max(
            Self.minTargetHeightRatio,
            min(Self.maxTargetHeightRatio, targetPersonHeightRatio)
        )

        self.yawPID = PIDAxisController(
            kp: 78.0,
            ki: 1.8,
            kd: 12.0,
            deadband: 0.038,
            outputMin: -MavicMiniConstants.maxSafeYawRateDegS,
            outputMax: MavicMiniConstants.maxSafeYawRateDegS,
            emaAlpha: 0.32,
            dAlpha: 0.22,
            expo: 0.28,
            maxSlewPerSec: 75.0
        )

        self.pitchPID = PIDAxisController(
            kp: 3.4,
            ki: 0.10,
            kd: 0.55,
            deadband: 0.022,
            outputMin: -0.60,
            outputMax: MavicMiniConstants.maxSafeAutonomousSpeedMS,
            emaAlpha: 0.26,
            dAlpha: 0.20,
            expo: 0.22,
            maxSlewPerSec: 0.95
        )

        self.rollPID = PIDAxisController(
            kp: 0.95,
            ki: 0.0,
            kd: 0.18,
            deadband: 0.055,
            outputMin: -0.45,
            outputMax: 0.45,
            emaAlpha: 0.25,
            dAlpha: 0.20,
            expo: 0.35,
            maxSlewPerSec: 0.75
        )

        self.gimbalPID = PIDAxisController(
            kp: 26.0,
            ki: 0.0,
            kd: 4.5,
            deadband: 0.045,
            outputMin: -20.0,
            outputMax: 20.0,
            emaAlpha: 0.30,
            dAlpha: 0.25,
            expo: 0.20,
            maxSlewPerSec: 38.0
        )
    }

    public var targetDistanceMetersApprox: Double {
        FlightMath.estimatePersonDistanceMeters(bboxHeightRatio: targetPersonHeightRatio)
    }

    @discardableResult
    public func adjustFollowDistance(makeFarther: Bool) -> Double {
        let step = makeFarther ? -0.03 : +0.03
        targetPersonHeightRatio = max(
            Self.minTargetHeightRatio,
            min(Self.maxTargetHeightRatio, targetPersonHeightRatio + step)
        )
        return targetDistanceMetersApprox
    }

    public func resetAll() {
        yawPID.reset()
        pitchPID.reset()
        rollPID.reset()
        gimbalPID.reset()
    }

    /// Calcula vector coordinado de seguimiento "Sigueme" de largo alcance
    public func computeFollowPerson(
        cx: Double,
        cy: Double,
        bboxH: Double,
        dt: Double
    ) -> VirtualStickCommand {
        let errorX = cx - 0.5
        let yawCmd = yawPID.update(rawError: errorX, dt: dt)
        let rollCmd = rollPID.update(rawError: errorX, dt: dt)

        let scaleRef = max(0.12, targetPersonHeightRatio)
        let normalizedSizeError = (targetPersonHeightRatio - bboxH) / scaleRef
        var pitchCmd = pitchPID.update(rawError: normalizedSizeError * 0.22, dt: dt)

        if abs(errorX) > 0.30 && pitchCmd > 0.0 {
            pitchCmd *= 0.40
        }

        let errorY = 0.52 - cy
        let gimbalRate = gimbalPID.update(rawError: errorY, dt: dt)
        currentGimbalPitchDeg = max(-80.0, min(0.0, currentGimbalPitchDeg + gimbalRate * dt))

        return VirtualStickCommand(
            pitch: (pitchCmd * 1000).rounded() / 1000,
            roll: (rollCmd * 1000).rounded() / 1000,
            yaw: (yawCmd * 100).rounded() / 100,
            throttle: 0.0,
            yawIsAngleMode: false,
            yawVisualRateNorm: yawCmd / MavicMiniConstants.maxSafeYawRateDegS,
            gimbalPitchDeg: (currentGimbalPitchDeg * 10).rounded() / 10
        )
    }

    /// Frena el dron en hover y centra con Yaw + Gimbal un foco de humo/fuego
    public func computeCenterTargetHover(
        cx: Double,
        cy: Double,
        dt: Double
    ) -> VirtualStickCommand {
        let errorX = cx - 0.5
        let yawCmd = yawPID.update(rawError: errorX, dt: dt)

        let errorY = 0.50 - cy
        let gimbalRate = gimbalPID.update(rawError: errorY, dt: dt)
        currentGimbalPitchDeg = max(-85.0, min(0.0, currentGimbalPitchDeg + gimbalRate * dt))

        return VirtualStickCommand(
            pitch: 0.0,
            roll: 0.0,
            yaw: (yawCmd * 100).rounded() / 100,
            throttle: 0.0,
            yawIsAngleMode: false,
            yawVisualRateNorm: yawCmd / MavicMiniConstants.maxSafeYawRateDegS,
            gimbalPitchDeg: (currentGimbalPitchDeg * 10).rounded() / 10
        )
    }
}
