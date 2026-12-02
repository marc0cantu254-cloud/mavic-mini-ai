//
//  TargetPersonTracker.swift
//  MavicMiniAI
//
//  Rastreador ActiveTrack Pro sincronizado por secuencia real de camara:
//  1. Elimina el tartamudeo 20Hz vs Camara: solo actualiza velocidades (vx, vy, radialVelocityMS)
//     cuando llega un frame NUEVO de VisionPipeline, e interpola suavemente en los ticks intermedios.
//  2. Compensacion de Ego-Motion (Giro Yaw del dron): descuenta la rotacion de la camara para saber
//     tu velocidad real en el mundo y predecir exactamente donde apareces mientras el dron gira.
//  3. Bloqueo de Identidad por Color de Ropa (Similitud Coseno de torsoSignature): no cambia de
//     persona si alguien se cruza y te re-engancha con prioridad cuando vuelves a entrar al cuadro.
//  4. Ventana de persecucion amplia (hasta 0.62 de salto rapido a 1.5m) + Coasting suave sin frenazo.
//

import Foundation

public final class TargetPersonTracker {
    public let maxCoastSeconds: Double
    public private(set) var isLocked: Bool = false
    public private(set) var targetID: Int = 0
    public private(set) var currentCX: Double = 0.5
    public private(set) var currentCY: Double = 0.5
    public private(set) var currentW: Double = 0.22
    public private(set) var currentH: Double = 0.55
    public private(set) var currentScale: Double = 0.58
    public private(set) var estimatedDistanceM: Double = 1.5

    private var vx: Double = 0.0
    private var vy: Double = 0.0
    private var radialVelocityMS: Double = 0.0
    private var lastConfidence: Double = 0.85
    private var lostTime: Double = 0.0
    private var lastProcessedSequence: UInt64 = 0
    private var lastVisionTimestamp: TimeInterval = 0
    private var referenceSignature: [Float]?

    /// Guarda hacia que lado saliste (-1 izq, +1 der) para girar a buscarte activamente
    public private(set) var lastExitDirectionX: Double = 0.0

    public init(maxCoastSeconds: Double = 4.5) {
        self.maxCoastSeconds = maxCoastSeconds
    }

    public func reset() {
        isLocked = false
        vx = 0.0
        vy = 0.0
        radialVelocityMS = 0.0
        lostTime = 0.0
        lastProcessedSequence = 0
        lastVisionTimestamp = 0
        referenceSignature = nil
        lastExitDirectionX = 0.0
    }

    public static func computeIoU(
        a: (x1: Double, y1: Double, x2: Double, y2: Double),
        b: (x1: Double, y1: Double, x2: Double, y2: Double)
    ) -> Double {
        let ix1 = max(a.x1, b.x1)
        let iy1 = max(a.y1, b.y1)
        let ix2 = min(a.x2, b.x2)
        let iy2 = min(a.y2, b.y2)

        let iw = max(0.0, ix2 - ix1)
        let ih = max(0.0, iy2 - iy1)
        let inter = iw * ih
        guard inter > 0.0 else { return 0.0 }

        let areaA = max(1e-6, (a.x2 - a.x1) * (a.y2 - a.y1))
        let areaB = max(1e-6, (b.x2 - b.x1) * (b.y2 - b.y1))
        return inter / (areaA + areaB - inter)
    }

    private static func cosineSimilarity(_ a: [Float], _ b: [Float]) -> Double {
        guard a.count == b.count, !a.isEmpty else { return 0.5 }
        var dot: Float = 0
        for i in 0..<a.count { dot += a[i] * b[i] }
        return Double(max(0.0, min(1.0, dot)))
    }

    /// Actualiza o interpola el objetivo a 20 Hz.
    /// - frameSequence: contador monotono de VisionPipeline (evita procesar el mismo frame dos veces).
    /// - droneYawRateDegS: velocidad de giro actual del dron (+ derecha) para compensar el movimiento de camara.
    public func update(
        personDetections: [DetectionBox],
        frameSequence: UInt64,
        frameTimestamp: TimeInterval,
        controlDt: Double,
        droneYawRateDegS: Double = 0.0
    ) -> TrackedTarget? {
        let safeCtrlDt = max(1e-3, min(0.20, controlDt))
        let hasNewVisionFrame = (frameSequence != 0 && frameSequence != lastProcessedSequence)
            || (frameSequence == 0 && !personDetections.isEmpty)

        // Desplazamiento aparente en imagen provocado por el propio giro Yaw del dron
        let cameraShiftPerSecX = -droneYawRateDegS / MavicMiniConstants.horizontalFOVDeg

        // Si este tick de 20 Hz NO trae un frame nuevo de camara, interpolar suavemente sin ensuciar vx/radialVelocity!
        if !hasNewVisionFrame {
            guard isLocked else { return nil }
            let coastFlag = lostTime > 0.18
            if coastFlag {
                lostTime += safeCtrlDt
                if lostTime > maxCoastSeconds {
                    isLocked = false
                    vx = 0.0
                    vy = 0.0
                    radialVelocityMS = 0.0
                    return nil
                }
                vx *= 0.94
                vy *= 0.94
                radialVelocityMS *= 0.92
            }

            currentCX = max(0.03, min(0.97, currentCX + (vx + cameraShiftPerSecX) * safeCtrlDt))
            currentCY = max(0.05, min(0.95, currentCY + vy * safeCtrlDt))

            return TrackedTarget(
                targetID: targetID,
                cx: currentCX,
                cy: currentCY,
                w: currentW,
                h: currentH,
                effectiveScale: currentScale,
                estimatedDistanceM: estimatedDistanceM,
                vx: vx,
                vy: vy,
                radialVelocityMS: radialVelocityMS,
                confidence: lastConfidence,
                isCoasting: coastFlag,
                coastProgress: min(1.0, lostTime / maxCoastSeconds)
            )
        }

        // Llego un frame NUEVO de VisionPipeline: calcular el dt real entre inferencias
        let visionDt: Double
        if lastVisionTimestamp > 0 && frameTimestamp > lastVisionTimestamp {
            visionDt = max(0.02, min(0.45, frameTimestamp - lastVisionTimestamp))
        } else {
            visionDt = 0.06
        }
        lastProcessedSequence = frameSequence
        lastVisionTimestamp = frameTimestamp

        // Caso 1: Enganchar objetivo (o re-enganchar tras busqueda giratoria priorizando tu color de ropa!)
        if !isLocked {
            guard let best = selectInitialOrRelockCandidate(personDetections) else {
                return nil
            }

            isLocked = true
            if targetID == 0 { targetID = 1 }
            currentCX = best.cx
            currentCY = best.cy
            currentW = best.w
            currentH = best.h
            currentScale = best.effectiveScale
            estimatedDistanceM = FlightMath.estimatePersonDistanceMeters(bboxHeightRatio: best.effectiveScale)
            vx = 0.0
            vy = 0.0
            radialVelocityMS = 0.0
            lostTime = 0.0
            lastConfidence = best.confidence
            if let sig = best.torsoSignature {
                referenceSignature = sig
            }
            if abs(currentCX - 0.5) > 0.06 {
                lastExitDirectionX = currentCX > 0.5 ? 1.0 : -1.0
            }

            return TrackedTarget(
                targetID: targetID,
                cx: currentCX,
                cy: currentCY,
                w: currentW,
                h: currentH,
                effectiveScale: currentScale,
                estimatedDistanceM: estimatedDistanceM,
                vx: 0.0,
                vy: 0.0,
                radialVelocityMS: 0.0,
                confidence: best.confidence,
                isCoasting: false,
                coastProgress: 0.0
            )
        }

        // Caso 2: Predecir posicion en el nuevo frame compensando el giro del dron
        let predCX = max(0.02, min(0.98, currentCX + (vx + cameraShiftPerSecX) * visionDt))
        let predCY = max(0.04, min(0.96, currentCY + vy * visionDt))
        let predRect = (
            x1: predCX - currentW * 0.5,
            y1: predCY - currentH * 0.5,
            x2: predCX + currentW * 0.5,
            y2: predCY + currentH * 0.5
        )

        var bestMatch: DetectionBox?
        var bestScore: Double = -1.0

        for cand in personDetections {
            let candRect = (x1: cand.x1, y1: cand.y1, x2: cand.x2, y2: cand.y2)
            let iou = Self.computeIoU(a: predRect, b: candRect)
            let centerDist = hypot(cand.cx - predCX, cand.cy - predCY)

            // Ventana amplia (0.62) para que pasos rapidos a 1.5m de distancia JAMAS te suelten!
            if iou < 0.01 && centerDist > 0.62 {
                continue
            }

            let spatialScore = max(0.0, 1.0 - centerDist * 1.55)
            let scaleRatio = min(cand.effectiveScale, currentScale) / max(1e-4, max(cand.effectiveScale, currentScale))
            if scaleRatio < 0.22 && iou < 0.02 {
                continue
            }

            var colorScore: Double = 0.65
            if let refSig = referenceSignature, let candSig = cand.torsoSignature {
                colorScore = Self.cosineSimilarity(refSig, candSig)
            }

            let totalScore = (0.22 * iou) + (0.40 * spatialScore) + (0.18 * scaleRatio) + (0.20 * colorScore)
            if totalScore > bestScore {
                bestScore = totalScore
                bestMatch = cand
            }
        }

        if let match = bestMatch, bestScore >= 0.20 {
            // Velocidad aparente en pantalla menos el giro de la camara = velocidad real tuya!
            let apparentVX = (match.cx - currentCX) / visionDt
            let worldVX = max(-2.5, min(2.5, apparentVX - cameraShiftPerSecX))
            let instVY = max(-2.0, min(2.0, (match.cy - currentCY) / visionDt))

            vx = 0.58 * vx + 0.42 * worldVX
            vy = 0.62 * vy + 0.38 * instVY

            let prevDistM = estimatedDistanceM
            // Filtro Adaptativo Inteligente:
            // - Si estas quieto, suaviza fuerte (cero temblor).
            // - Si te mueves rapido, responde al instante sin retraso para que Normal y Sport vuelen!
            let motionMag = hypot(match.cx - currentCX, match.cy - currentCY)
            let scaleDiff = abs(match.effectiveScale - currentScale)
            let posAlpha = motionMag > 0.045 ? 0.75 : 0.35
            let scaleAlpha = scaleDiff > 0.05 ? 0.62 : 0.32

            let newScale = (1.0 - scaleAlpha) * currentScale + scaleAlpha * match.effectiveScale
            let newDistM = FlightMath.estimatePersonDistanceMeters(bboxHeightRatio: newScale)

            let instRadialMS = max(-2.2, min(2.2, (newDistM - prevDistM) / visionDt))
            radialVelocityMS = 0.65 * radialVelocityMS + 0.35 * instRadialMS

            currentCX = (1.0 - posAlpha) * currentCX + posAlpha * match.cx
            currentCY = (1.0 - posAlpha) * currentCY + posAlpha * match.cy
            currentW = 0.65 * currentW + 0.35 * match.w
            currentH = 0.65 * currentH + 0.35 * match.h
            currentScale = newScale
            estimatedDistanceM = newDistM
            lastConfidence = match.confidence
            lostTime = 0.0

            // Solo guardar direccion de salida si realmente llegaste muy cerca de la orilla de la pantalla
            if currentCX < 0.22 {
                lastExitDirectionX = -1.0
            } else if currentCX > 0.78 {
                lastExitDirectionX = 1.0
            } else {
                lastExitDirectionX = 0.0
            }

            // Actualizar suavemente la firma de color de tu torso
            if let candSig = match.torsoSignature {
                if var refSig = referenceSignature, refSig.count == candSig.count {
                    var normSq: Float = 1e-6
                    for i in 0..<refSig.count {
                        refSig[i] = 0.92 * refSig[i] + 0.08 * candSig[i]
                        normSq += refSig[i] * refSig[i]
                    }
                    let inv = 1.0 / sqrt(normSq)
                    referenceSignature = refSig.map { $0 * inv }
                } else {
                    referenceSignature = candSig
                }
            }

            return TrackedTarget(
                targetID: targetID,
                cx: currentCX,
                cy: currentCY,
                w: currentW,
                h: currentH,
                effectiveScale: currentScale,
                estimatedDistanceM: estimatedDistanceM,
                vx: vx,
                vy: vy,
                radialVelocityMS: radialVelocityMS,
                confidence: match.confidence,
                isCoasting: false,
                coastProgress: 0.0
            )
        }

        // Caso 3: Perdiste deteccion en este frame -> Coasting activo (NO frena de golpe!)
        lostTime += visionDt
        if currentCX < 0.25 { lastExitDirectionX = -1.0 }
        else if currentCX > 0.75 { lastExitDirectionX = 1.0 }

        if lostTime <= maxCoastSeconds {
            vx *= 0.88
            vy *= 0.88
            radialVelocityMS *= 0.85
            currentCX = predCX
            currentCY = predCY
            return TrackedTarget(
                targetID: targetID,
                cx: currentCX,
                cy: currentCY,
                w: currentW,
                h: currentH,
                effectiveScale: currentScale,
                estimatedDistanceM: estimatedDistanceM,
                vx: vx,
                vy: vy,
                radialVelocityMS: radialVelocityMS,
                confidence: 0.40,
                isCoasting: true,
                coastProgress: min(1.0, lostTime / maxCoastSeconds)
            )
        }

        isLocked = false
        vx = 0.0
        vy = 0.0
        radialVelocityMS = 0.0
        return nil
    }

    private func selectInitialOrRelockCandidate(_ detections: [DetectionBox]) -> DetectionBox? {
        guard !detections.isEmpty else { return nil }
        return detections.max { a, b in
            let centerScoreA = 1.0 - hypot(a.cx - 0.5, a.cy - 0.5)
            let centerScoreB = 1.0 - hypot(b.cx - 0.5, b.cy - 0.5)
            var colorA = 0.5
            var colorB = 0.5
            if let ref = referenceSignature {
                if let sa = a.torsoSignature { colorA = Self.cosineSimilarity(ref, sa) }
                if let sb = b.torsoSignature { colorB = Self.cosineSimilarity(ref, sb) }
            }
            let totalA = 0.50 * centerScoreA + 0.35 * colorA + 0.15 * a.confidence
            let totalB = 0.50 * centerScoreB + 0.35 * colorB + 0.15 * b.confidence
            return totalA < totalB
        }
    }
}
