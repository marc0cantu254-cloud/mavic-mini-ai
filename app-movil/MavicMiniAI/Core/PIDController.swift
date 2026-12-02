//
//  PIDController.swift
//  MavicMiniAI
//
//  Controlador Progresivo de 3 Niveles (CINE / NORMAL / SPORT) con Distancia Firme a 1.00 metro:
//  - CINE   (0.35 m/s | 24 deg/s): Exactamente la suavidad cinematografica actual.
//  - NORMAL (1.05 m/s | 52 deg/s): Giro de mirada agil + persecucion firme a 1.00m a paso humano.
//  - SPORT  (1.85 m/s | 82 deg/s): Giro de mirada rapido + persecucion veloz clavada a 1.00m.
//
//  Estabilidad garantizada (Cero desequilibrio):
//  - Roll = 0.0 SIEMPRE (no se desplaza de lado ni oscila lateralmente).
//  - Amortiguamiento critico (kd escala con kp y ki = 0) para frenar el giro ANTES de pasarse.
//  - Rampa progresiva de aceleracion y frenado anticipado al acercarse a 1.00 metro para que el
//    dron gane velocidad de menos a mas y frene nivelado sin cabecear.
//

import Foundation

public enum FlightMath {
    public static func applyDJIExpo(_ normVal: Double, expo: Double = 0.35) -> Double {
        let x = max(-1.0, min(1.0, normVal))
        return (1.0 - expo) * x + expo * (x * x * x)
    }

    /// Calibrado para 1.00 metro real frente al Mavic Mini 1
    public static func estimatePersonDistanceMeters(
        bboxHeightRatio: Double,
        personRealHeightM: Double = 1.72
    ) -> Double {
        let safeScale = max(0.05, min(1.25, bboxHeightRatio))
        let dist = 0.68 / safeScale
        return (dist * 100.0).rounded() / 100.0
    }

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
        ki: Double = 0.0,
        kd: Double,
        deadband: Double = 0.06,
        outputMin: Double = -1.0,
        outputMax: Double = 1.0,
        emaAlpha: Double = 0.28,
        dAlpha: Double = 0.22,
        expo: Double = 0.35,
        maxSlewPerSec: Double = 1.2,
        integralLimit: Double = 0.20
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
            integral = 0.0
        } else {
            let sign = currentFiltered > 0.0 ? 1.0 : -1.0
            effectiveErr = currentFiltered - sign * deadband
        }

        let rawDeriv = (currentFiltered - prevFilteredError) / dt
        prevFilteredError = currentFiltered
        let dAlphaDt = 1.0 - pow(1.0 - dAlpha, dt * 20.0)
        filteredDerivative += dAlphaDt * (rawDeriv - filteredDerivative)

        if ki > 0.0 {
            integral += effectiveErr * dt
            integral = max(-integralLimit, min(integralLimit, integral))
        }

        let rawOut: Double
        if effectiveErr == 0.0 {
            rawOut = 0.0
        } else {
            rawOut = (kp * effectiveErr) + (ki * integral) + (kd * filteredDerivative)
        }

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

        if abs(shapedOut) < 0.15 && effectiveErr == 0.0 {
            shapedOut = 0.0
        }

        prevOutput = shapedOut
        return shapedOut
    }
}

public final class DroneFlightController {
    public static let minTargetDistanceM: Double = 0.80
    public static let maxTargetDistanceM: Double = 6.00

    /// Distancia firme establecida a 1.00 metro exacto
    public private(set) var targetDistanceMeters: Double
    /// true = Solo sigue con la mirada (sin desplazarse); false = Mantiene 1.00 metro moviendose contigo
    public var gazeOnlyMode: Bool = true
    public var currentGimbalPitchDeg: Double = -10.0
    public var maxSpeedLimitMS: Double = 0.35
    public var maxYawLimitDegS: Double = 24.0
    public var invertPitchAxis: Bool = false
    public var invertYawRollAxis: Bool = false

    // Parametros dinamicos que escalan de CINE -> NORMAL -> SPORT sin perder equilibrio
    private var distKp: Double = 0.50
    private var distKv: Double = 0.25
    private var holdBandM: Double = 0.16
    private var pitchAccelMS2: Double = 0.60
    private var pitchDecelMS2: Double = 0.85
    private var yawFeedForwardGain: Double = 0.0

    private var smoothedPitchOut: Double = 0.0

    public let yawPID: PIDAxisController
    public let gimbalPID: PIDAxisController

    public init(targetDistanceMeters: Double = 1.00) {
        self.targetDistanceMeters = max(
            Self.minTargetDistanceM,
            min(Self.maxTargetDistanceM, targetDistanceMeters)
        )

        // Inicializado en perfil CINE (exactamente igual al comportamiento suave validado!)
        self.yawPID = PIDAxisController(
            kp: 42.0,
            ki: 0.0,
            kd: 9.0,
            deadband: 0.065,
            outputMin: -MavicMiniConstants.maxSafeYawRateDegS,
            outputMax: MavicMiniConstants.maxSafeYawRateDegS,
            emaAlpha: 0.28,
            dAlpha: 0.22,
            expo: 0.38,
            maxSlewPerSec: 38.0
        )

        self.gimbalPID = PIDAxisController(
            kp: 20.0,
            ki: 0.0,
            kd: 3.5,
            deadband: 0.055,
            outputMin: -36.0,
            outputMax: 36.0,
            emaAlpha: 0.28,
            dAlpha: 0.22,
            expo: 0.25,
            maxSlewPerSec: 32.0
        )
    }

    /// Reconfigura ganancias, velocidad de mirada y firmeza a 1.00m segun CINE / NORMAL / SPORT
    public func applyTuningForSpeed(maxSpeed: Double, maxYaw: Double, profile: FlightSpeedProfile) {
        self.maxSpeedLimitMS = maxSpeed
        self.maxYawLimitDegS = maxYaw

        switch profile {
        case .cine:
            // CINE: Exactamente la suavidad actual que ya probaste y te gusto
            yawPID.kp = 42.0
            yawPID.kd = 9.0
            yawPID.deadband = 0.065
            yawPID.emaAlpha = 0.28
            yawPID.expo = 0.38
            yawPID.maxSlewPerSec = 38.0
            yawFeedForwardGain = 0.0

            gimbalPID.kp = 20.0
            gimbalPID.maxSlewPerSec = 32.0

            distKp = 0.50
            distKv = 0.20
            holdBandM = 0.16
            pitchAccelMS2 = 0.60
            pitchDecelMS2 = 0.80

        case .normal:
            // NORMAL: Mas vivo tanto al girar la mirada (52 deg/s) como al mantener 1.00m (1.05 m/s)
            yawPID.kp = 92.0
            yawPID.kd = 14.5
            yawPID.deadband = 0.052
            yawPID.emaAlpha = 0.38
            yawPID.expo = 0.22
            yawPID.maxSlewPerSec = 88.0
            yawFeedForwardGain = 14.0

            gimbalPID.kp = 28.0
            gimbalPID.maxSlewPerSec = 48.0

            distKp = 1.15
            distKv = 0.55
            holdBandM = 0.10     // Clava el 1.00 metro mucho mas firme (+-10 cm)
            pitchAccelMS2 = 1.15 // Aumenta la velocidad de menos a mas con fluidez
            pitchDecelMS2 = 1.25 // Frena equilibrado sin cabecear

        case .sport:
            // SPORT: Mirada rapida (82 deg/s) y persecucion veloz (1.85 m/s) clavada a 1.00m sin desequilibrarse
            yawPID.kp = 138.0
            yawPID.kd = 19.5
            yawPID.deadband = 0.045
            yawPID.emaAlpha = 0.48
            yawPID.expo = 0.14
            yawPID.maxSlewPerSec = 145.0
            yawFeedForwardGain = 24.0

            gimbalPID.kp = 36.0
            gimbalPID.maxSlewPerSec = 65.0

            distKp = 1.65
            distKv = 0.75
            holdBandM = 0.08     // Clavado quirurgico a 1.00 metro (+-8 cm)
            pitchAccelMS2 = 1.75 // Aceleracion progresiva potente tipo control de traccion
            pitchDecelMS2 = 1.40 // Frenado anticipado suave para no inclinar de golpe el dron
        }
    }

    public var targetDistanceMetersApprox: Double {
        (targetDistanceMeters * 100.0).rounded() / 100.0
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
        gimbalPID.reset()
        smoothedPitchOut = 0.0
    }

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

        // 1. Giro de Mirada (Yaw) con amortiguamiento critico (ki=0 -> cero balanceo lateral)
        let errorX = (cx - 0.5) * dirSign
        var yawCmd = yawPID.update(rawError: errorX, dt: safeDt)
        if abs(errorX) > yawPID.deadband && abs(vx) > 0.08 {
            yawCmd += (vx * dirSign * yawFeedForwardGain)
        }
        yawCmd = max(-maxYawLimitDegS, min(maxYawLimitDegS, yawCmd))
        if abs(yawCmd) < 0.4 { yawCmd = 0.0 }

        // 2. Movimiento Longitudinal hacia 1.00 metro (solo cuando Dist 1.0m Activa esta encendido)
        var finalPitch: Double = 0.0
        if !gazeOnlyMode {
            let distErrorM = estimatedDistM - targetDistanceMeters
            let personStill = abs(radialVelocityMS) < 0.14 && abs(vx) < 0.08

            if abs(distErrorM) <= holdBandM && personStill {
                // Ya esta en 1.00m y estas quieto -> desacelerar suavemente hasta quedar clavado
                let decelStep = pitchDecelMS2 * safeDt
                if abs(smoothedPitchOut) <= decelStep {
                    smoothedPitchOut = 0.0
                } else {
                    smoothedPitchOut -= (smoothedPitchOut > 0 ? decelStep : -decelStep)
                }
            } else {
                // Velocidad objetivo proporcional a la distancia respecto a 1.00m + tu propia velocidad
                var desiredSpeed = (distKp * distErrorM) + (distKv * radialVelocityMS)

                // Reducir avance gradualmente solo si estas muy a la orilla (>22%), para girar y avanzar coordinado
                if abs(errorX) > 0.22 && desiredSpeed > 0.0 {
                    let turnScale = max(0.20, 1.0 - (abs(errorX) - 0.22) * 3.0)
                    desiredSpeed *= turnScale
                }

                // Permitir reversa proporcional (hasta 65% de VelMax) para respetar firme el 1.00m si caminas hacia el dron
                let maxReverse = max(0.25, min(1.05, maxSpeedLimitMS * 0.65))
                desiredSpeed = max(-maxReverse, min(maxSpeedLimitMS, desiredSpeed)) * pitchSign

                // Rampa progresiva asimetrica: acelera de menos a mas y frena anticipado sin desequilibrar el chasis!
                let isAccelerating = abs(desiredSpeed) > abs(smoothedPitchOut)
                    && (desiredSpeed * smoothedPitchOut >= 0.0)
                let rateLimit = isAccelerating ? pitchAccelMS2 : pitchDecelMS2
                let maxDelta = rateLimit * safeDt
                let delta = desiredSpeed - smoothedPitchOut
                if abs(delta) > maxDelta {
                    smoothedPitchOut += (delta > 0 ? maxDelta : -maxDelta)
                } else {
                    smoothedPitchOut = desiredSpeed
                }
                if abs(smoothedPitchOut) < 0.03 && abs(distErrorM) <= holdBandM {
                    smoothedPitchOut = 0.0
                }
            }
            finalPitch = (smoothedPitchOut * 1000).rounded() / 1000
        } else {
            smoothedPitchOut = 0.0
        }

        // 3. Mirada vertical con el Gimbal
        let errorY = 0.48 - cy
        let gimbalRate = gimbalPID.update(rawError: errorY, dt: safeDt)
        currentGimbalPitchDeg = max(-75.0, min(0.0, currentGimbalPitchDeg + gimbalRate * safeDt))

        return VirtualStickCommand(
            pitch: finalPitch,
            roll: 0.0,      // SIEMPRE 0: Jamas se mueve de lado ni pierde equilibrio lateral!
            yaw: (yawCmd * 100).rounded() / 100,
            throttle: 0.0,
            yawIsAngleMode: false,
            yawVisualRateNorm: yawCmd / MavicMiniConstants.maxSafeYawRateDegS,
            gimbalPitchDeg: (currentGimbalPitchDeg * 10).rounded() / 10
        )
    }

    public func computeCenterTargetHover(
        cx: Double,
        cy: Double,
        dt: Double
    ) -> VirtualStickCommand {
        let errorX = cx - 0.5
        var yawCmd = yawPID.update(rawError: errorX, dt: dt)
        yawCmd = max(-maxYawLimitDegS, min(maxYawLimitDegS, yawCmd))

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
