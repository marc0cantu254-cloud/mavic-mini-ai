//
//  PIDController.swift
//  MavicMiniAI
//
//  Controlador de Persecucion Metrica Directa (ActiveTrack Pro) para el DJI Mavic Mini 1:
//  1. Regula la distancia directamente en METROS REALES (por defecto 1.50 m) en lugar de
//     fraccion cruda de pixeles, por lo que tiene fuerza constante tanto a 1.5m como a 6m!
//  2. Enclavamiento Estacionario: si estas entre 1.36m y 1.64m y no caminas, clava Pitch = 0.0 m/s.
//  3. Igualacion Dinamica de Velocidad (Feed-Forward en m/s): suma tu velocidad radial real
//     (radialVelocityMS) para caminar lento si vas lento, o acelerar hasta 1.3 - 2.2 m/s si vas rapido!
//  4. Giro rapido (hasta 75 deg/s) + Encuadre Vertical con Gimbal + Asistencia suave de Altura.
//

import Foundation

public enum FlightMath {
    /// Curva exponencial suave tipo DJI RC sobre un valor normalizado [-1.0 .. +1.0]
    public static func applyDJIExpo(_ normVal: Double, expo: Double = 0.32) -> Double {
        let x = max(-1.0, min(1.0, normVal))
        return (1.0 - expo) * x + expo * (x * x * x)
    }

    /// Convierte la escala efectiva compensada (inmune a piernas cortadas) a metros reales.
    /// Calibrado para Mavic Mini 1: effectiveScale = 0.58 -> 1.50 m.
    public static func estimatePersonDistanceMeters(
        bboxHeightRatio: Double,
        personRealHeightM: Double = 1.72
    ) -> Double {
        let safeScale = max(0.04, min(1.15, bboxHeightRatio))
        let dist = 0.87 / safeScale
        return (dist * 100.0).rounded() / 100.0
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
        emaAlpha: Double = 0.35,
        dAlpha: Double = 0.25,
        expo: Double = 0.0,
        maxSlewPerSec: Double = 1.8,
        integralLimit: Double = 0.35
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

        let currentFiltered: Double
        if let existing = filteredError {
            let alphaDt = 1.0 - pow(1.0 - emaAlpha, dt * 20.0)
            currentFiltered = existing + alphaDt * (rawError - existing)
        } else {
            currentFiltered = rawError
            prevFilteredError = rawError
        }
        filteredError = currentFiltered

        let effectiveErr: Double
        if abs(currentFiltered) <= deadband {
            effectiveErr = 0.0
            integral *= 0.85
        } else {
            let sign = currentFiltered > 0.0 ? 1.0 : -1.0
            effectiveErr = currentFiltered - sign * deadband
        }

        let rawDeriv = (currentFiltered - prevFilteredError) / dt
        prevFilteredError = currentFiltered
        let dAlphaDt = 1.0 - pow(1.0 - dAlpha, dt * 20.0)
        filteredDerivative += dAlphaDt * (rawDeriv - filteredDerivative)

        integral += effectiveErr * dt
        integral = max(-integralLimit, min(integralLimit, integral))

        let rawOut = (kp * effectiveErr) + (ki * integral) + (kd * filteredDerivative)

        let span = max(1e-6, max(abs(outputMin), abs(outputMax)))
        var normOut = max(-1.0, min(1.0, rawOut / span))
        if expo > 0.0 {
            normOut = FlightMath.applyDJIExpo(normOut, expo: expo)
        }
        var shapedOut = max(outputMin, min(outputMax, normOut * span))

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

/// Coordinador de Persecucion de 4 ejes + Gimbal para el Mavic Mini 1
public final class DroneFlightController {
    public static let minTargetDistanceM: Double = 1.00
    public static let maxTargetDistanceM: Double = 8.00

    /// Distancia objetivo exacta en metros (por defecto 1.50 m como pidio el piloto)
    public private(set) var targetDistanceMeters: Double
    public var currentGimbalPitchDeg: Double = -12.0
    public var maxSpeedLimitMS: Double = 1.30
    public var maxYawLimitDegS: Double = 58.0
    public var invertPitchAxis: Bool = false
    public var invertYawRollAxis: Bool = false

    private var smoothedPitchOut: Double = 0.0

    public let yawPID: PIDAxisController
    public let rollPID: PIDAxisController
    public let gimbalPID: PIDAxisController

    public init(targetDistanceMeters: Double = 1.50) {
        self.targetDistanceMeters = max(
            Self.minTargetDistanceM,
            min(Self.maxTargetDistanceM, targetDistanceMeters)
        )

        // Yaw agil (hasta 75 deg/s) para que no pierdas encuadre al rodear al dron a 1.5m
        self.yawPID = PIDAxisController(
            kp: 95.0,
            ki: 1.5,
            kd: 14.0,
            deadband: 0.032,
            outputMin: -MavicMiniConstants.maxSafeYawRateDegS,
            outputMax: MavicMiniConstants.maxSafeYawRateDegS,
            emaAlpha: 0.45,
            dAlpha: 0.28,
            expo: 0.12,
            maxSlewPerSec: 120.0
        )

        // Roll lateral suave que acompana giros cerrados
        self.rollPID = PIDAxisController(
            kp: 1.15,
            ki: 0.0,
            kd: 0.22,
            deadband: 0.048,
            outputMin: -0.75,
            outputMax: 0.75,
            emaAlpha: 0.35,
            dAlpha: 0.22,
            expo: 0.20,
            maxSlewPerSec: 1.25
        )

        // Gimbal vertical agil para mantener tu pecho siempre centrado en Y
        self.gimbalPID = PIDAxisController(
            kp: 32.0,
            ki: 0.0,
            kd: 5.0,
            deadband: 0.040,
            outputMin: -28.0,
            outputMax: 28.0,
            emaAlpha: 0.40,
            dAlpha: 0.25,
            expo: 0.10,
            maxSlewPerSec: 55.0
        )
    }

    public var targetDistanceMetersApprox: Double {
        (targetDistanceMeters * 10.0).rounded() / 10.0
    }

    @discardableResult
    public func adjustFollowDistance(makeFarther: Bool) -> Double {
        let step = makeFarther ? 0.25 : -0.25
        targetDistanceMeters = max(
            Self.minTargetDistanceM,
            min(Self.maxTargetDistanceM, (targetDistanceMeters + step))
        )
        return targetDistanceMetersApprox
    }

    /// Permite fijar tu distancia actual frente al dron como la nueva referencia exacta!
    @discardableResult
    public func lockTargetDistance(_ meters: Double) -> Double {
        targetDistanceMeters = max(
            Self.minTargetDistanceM,
            min(Self.maxTargetDistanceM, meters)
        )
        return targetDistanceMetersApprox
    }

    public func resetAll() {
        yawPID.reset()
        rollPID.reset()
        gimbalPID.reset()
        smoothedPitchOut = 0.0
    }

    /// Controlador de Persecucion Real:
    /// - Mantiene 1.50m (o targetDistanceMeters).
    /// - Quieto (0.0 m/s) si estas dentro de +-14 cm y sin caminar.
    /// - Iguala tu velocidad real en m/s cuando te alejas o te acercas.
    public func computeFollowPerson(
        cx: Double,
        cy: Double,
        estimatedDistM: Double,
        vx: Double,
        vy: Double,
        radialVelocityMS: Double,
        droneAltitudeM: Double,
        dt: Double
    ) -> VirtualStickCommand {
        let safeDt = max(1e-3, min(0.20, dt))
        let dirSign = invertYawRollAxis ? -1.0 : 1.0
        let pitchSign = invertPitchAxis ? -1.0 : 1.0

        // 1. Giro Yaw + acompanamiento lateral Roll con feed-forward de tu velocidad lateral vx
        let errorX = (cx - 0.5) * dirSign
        var yawCmd = yawPID.update(rawError: errorX, dt: safeDt) + (vx * dirSign * 28.0)
        var rollCmd = rollPID.update(rawError: errorX, dt: safeDt) + (vx * dirSign * 0.35)

        // Si estas muy al borde de la pantalla (> 28%), priorizar girar rapido hacia ti antes que desplazarse de lado
        if abs(errorX) > 0.28 {
            rollCmd *= 0.35
        }

        // 2. Control Metrico Directo de Distancia (distErrorM > 0 significa estas mas lejos de 1.5m -> AVANZAR!)
        let distErrorM = estimatedDistM - targetDistanceMeters
        let isStationary = abs(radialVelocityMS) < 0.16 && abs(vx) < 0.08
        let withinHoldBand = abs(distErrorM) <= 0.14 // 1.36 m .. 1.64 m

        var desiredPitchMS: Double
        if withinHoldBand && isStationary {
            desiredPitchMS = 0.0
            if abs(errorX) < 0.045 {
                yawCmd = 0.0
                rollCmd = 0.0
            }
        } else {
            // Ley PD en metros reales:
            // - kpDist (0.92 s^-1): a 2.5m (error +1.0m) empuja a +0.92 m/s
            // - kvDist (0.78): suma directamente el 78% de tu velocidad de caminata!
            let kpDist = 0.92
            let kvDist = 0.78
            var rawSpeed = (kpDist * distErrorM) + (kvDist * radialVelocityMS)

            // Si apenas estas saliendo del borde de la camara (> 36% descentrado), moderar avance para no rebasarte mientras gira
            if abs(errorX) > 0.36 && rawSpeed > 0.0 {
                rawSpeed *= 0.45
            }

            // En reversa (cuando tu caminas hacia el dron a < 1.5m), retroceder suave y controlado (hasta 0.95 m/s)
            let maxReverse = min(0.95, maxSpeedLimitMS * 0.80)
            rawSpeed = max(-maxReverse, min(maxSpeedLimitMS, rawSpeed))
            desiredPitchMS = rawSpeed * pitchSign
        }

        // Rampa suave de aceleracion longitudinal (1.8 m/s^2) para vuelo firme y sin latigazos
        let maxPitchDelta = 1.85 * safeDt
        let deltaP = desiredPitchMS - smoothedPitchOut
        if abs(deltaP) > maxPitchDelta {
            smoothedPitchOut += (deltaP > 0 ? maxPitchDelta : -maxPitchDelta)
        } else {
            smoothedPitchOut = desiredPitchMS
        }
        if desiredPitchMS == 0.0 && abs(smoothedPitchOut) < 0.04 {
            smoothedPitchOut = 0.0
        }

        // 3. Aplicar topes del Modo de Velocidad activo
        let finalPitch = max(-maxSpeedLimitMS, min(maxSpeedLimitMS, smoothedPitchOut))
        let finalRoll = max(-maxSpeedLimitMS * 0.65, min(maxSpeedLimitMS * 0.65, rollCmd))
        let finalYaw = max(-maxYawLimitDegS, min(maxYawLimitDegS, yawCmd))

        // 4. Encuadre vertical: Gimbal + Asistencia suave de Altura si subes/bajas pendiente
        let errorY = 0.48 - cy
        let gimbalRate = gimbalPID.update(rawError: errorY, dt: safeDt)
        currentGimbalPitchDeg = max(-78.0, min(0.0, currentGimbalPitchDeg + gimbalRate * safeDt))

        var throttleCmd: Double = 0.0
        if currentGimbalPitchDeg > -3.0 && cy < 0.36 {
            // Estas mas arriba que el horizonte de la camara -> subir dron suavemente
            throttleCmd = 0.22
        } else if currentGimbalPitchDeg < -48.0 && estimatedDistM < 2.5 && droneAltitudeM > 1.7 {
            // El dron quedo muy alto mirando casi picado a 1.5m -> bajar suavemente a altura de ojos/pecho
            throttleCmd = -0.18
        }

        return VirtualStickCommand(
            pitch: (finalPitch * 1000).rounded() / 1000,
            roll: (finalRoll * 1000).rounded() / 1000,
            yaw: (finalYaw * 100).rounded() / 100,
            throttle: throttleCmd,
            yawIsAngleMode: false,
            yawVisualRateNorm: finalYaw / MavicMiniConstants.maxSafeYawRateDegS,
            gimbalPitchDeg: (currentGimbalPitchDeg * 10).rounded() / 10
        )
    }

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
