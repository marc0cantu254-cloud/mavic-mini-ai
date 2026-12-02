//
//  PIDController.swift
//  MavicMiniAI
//
//  Controlador Ultra-Estable de Seguimiento con la Mirada (Spotlight Gaze Tracking)
//  y Distancia de Referencia de 1.00 metro para el DJI Mavic Mini 1:
//
//  Reglas clave pedidas por el piloto:
//  1. Distancia de referencia por defecto = 1.00 metro (sin empujones hacia atras).
//  2. CERO cambio de ubicacion lateral: Roll = 0.0 m/s SIEMPRE y Throttle = 0.0 m/s SIEMPRE.
//  3. Modo por defecto "Solo con la Mirada" (gazeOnlyMode = true): Pitch = 0.0 m/s y Roll = 0.0 m/s,
//     el dron permanece clavado en su punto (1.0m) y UNICAMENTE gira suave sobre su propio eje (Yaw)
//     y ajusta el angulo de la camara (Gimbal) sin oscilar de lado a lado cuando te quedas parado.
//  4. Cero termino integral (ki = 0) + Zona Muerta central amplia (+-6.5%) + Curva Expo suave
//     para eliminar al 100% el efecto pendulo / tambaleo.
//

import Foundation

public enum FlightMath {
    /// Curva exponencial suave tipo DJI RC sobre un valor normalizado [-1.0 .. +1.0]
    public static func applyDJIExpo(_ normVal: Double, expo: Double = 0.35) -> Double {
        let x = max(-1.0, min(1.0, normVal))
        return (1.0 - expo) * x + expo * (x * x * x)
    }

    /// Calibrado para corta distancia: cuando estas parado a 1.00 metro frente al dron -> ~1.00 m
    public static func estimatePersonDistanceMeters(
        bboxHeightRatio: Double,
        personRealHeightM: Double = 1.72
    ) -> Double {
        let safeScale = max(0.05, min(1.20, bboxHeightRatio))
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

/// Controlador PD amortiguado sin sobrepaso (ki = 0 por defecto para cero oscilaciones laterales)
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
        emaAlpha: Double = 0.25,
        dAlpha: Double = 0.20,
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

        // Si ya estamos dentro de la zona muerta central, amortiguar salida suavemente a 0 sin rebote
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

/// Controlador de Mirada Estabilizada (1.00m de referencia, Roll=0 siempre)
public final class DroneFlightController {
    public static let minTargetDistanceM: Double = 0.80
    public static let maxTargetDistanceM: Double = 6.00

    /// Distancia de referencia = 1.00 metro exacto como pidio el piloto
    public private(set) var targetDistanceMeters: Double
    /// true = Solo te sigue girando la vista en su mismo sitio (Pitch=0, Roll=0) sin desplazarse!
    public var gazeOnlyMode: Bool = true
    public var currentGimbalPitchDeg: Double = -10.0
    public var maxSpeedLimitMS: Double = 0.35
    public var maxYawLimitDegS: Double = 24.0
    public var invertPitchAxis: Bool = false
    public var invertYawRollAxis: Bool = false

    private var smoothedPitchOut: Double = 0.0

    public let yawPID: PIDAxisController
    public let gimbalPID: PIDAxisController

    public init(targetDistanceMeters: Double = 1.00) {
        self.targetDistanceMeters = max(
            Self.minTargetDistanceM,
            min(Self.maxTargetDistanceM, targetDistanceMeters)
        )

        // Giro Yaw tipo tripie de cine: zona muerta central de +-6.5%, ki=0 (cero oscilacion),
        // rampa suave de 38 deg/s^2 y curva Expo 0.38 para que al quedarte parado quede 100% quieto!
        self.yawPID = PIDAxisController(
            kp: 42.0,
            ki: 0.0,
            kd: 9.0,
            deadband: 0.065,
            outputMin: -48.0,
            outputMax: 48.0,
            emaAlpha: 0.28,
            dAlpha: 0.22,
            expo: 0.38,
            maxSlewPerSec: 38.0
        )

        // Seguimiento vertical suave con la camara (Gimbal)
        self.gimbalPID = PIDAxisController(
            kp: 20.0,
            ki: 0.0,
            kd: 3.5,
            deadband: 0.055,
            outputMin: -18.0,
            outputMax: 18.0,
            emaAlpha: 0.25,
            dAlpha: 0.20,
            expo: 0.25,
            maxSlewPerSec: 30.0
        )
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

    /// Sigueme con la Mirada:
    /// - Roll = 0.0 SIEMPRE (jamas cambia de sitio lateralmente ni tambalea de lado a lado).
    /// - Throttle = 0.0 SIEMPRE (mantiene su altura fija).
    /// - Si gazeOnlyMode == true (por defecto): Pitch = 0.0 SIEMPRE (solo da la vuelta con la vista!).
    /// - Si gazeOnlyMode == false: conserva 1.00 m suavemente cuando estas centrado y sin tirones.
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

        // 1. Giro suave sobre su propio eje (SOLO VISTA, sin Roll lateral!)
        let errorX = (cx - 0.5) * dirSign
        var yawCmd = yawPID.update(rawError: errorX, dt: safeDt)
        yawCmd = max(-maxYawLimitDegS, min(maxYawLimitDegS, yawCmd))
        if abs(yawCmd) < 0.4 { yawCmd = 0.0 }

        // 2. Posicion: en modo "Solo Mirada" (por defecto) Pitch = 0.0 para NO moverse de sitio!
        var finalPitch: Double = 0.0
        if !gazeOnlyMode {
            let distErrorM = estimatedDistM - targetDistanceMeters
            // Banda comoda amplia (+-18 cm alrededor de 1.0m) + bloqueo de avance mientras gira la vista
            if abs(distErrorM) <= 0.18 || abs(errorX) > 0.16 {
                smoothedPitchOut *= 0.82
                if abs(smoothedPitchOut) < 0.03 { smoothedPitchOut = 0.0 }
            } else {
                // Ajuste ultra suave hacia 1.00 metro sin reversas violentas
                let gentleSpeed = max(-0.25, min(maxSpeedLimitMS, distErrorM * 0.45)) * pitchSign
                let maxDelta = 0.55 * safeDt
                let delta = gentleSpeed - smoothedPitchOut
                if abs(delta) > maxDelta {
                    smoothedPitchOut += (delta > 0 ? maxDelta : -maxDelta)
                } else {
                    smoothedPitchOut = gentleSpeed
                }
            }
            finalPitch = (smoothedPitchOut * 1000).rounded() / 1000
        } else {
            smoothedPitchOut = 0.0
        }

        // 3. Mirada vertical (Gimbal suave)
        let errorY = 0.48 - cy
        let gimbalRate = gimbalPID.update(rawError: errorY, dt: safeDt)
        currentGimbalPitchDeg = max(-75.0, min(0.0, currentGimbalPitchDeg + gimbalRate * safeDt))

        return VirtualStickCommand(
            pitch: finalPitch,
            roll: 0.0,      // BLOQUEADO EN 0: Nunca se desplaza de lado ni cambia de ubicacion!
            yaw: (yawCmd * 100).rounded() / 100,
            throttle: 0.0,  // Altura clavada estable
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
