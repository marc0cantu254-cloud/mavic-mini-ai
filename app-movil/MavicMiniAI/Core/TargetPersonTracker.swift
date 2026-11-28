//
//  TargetPersonTracker.swift
//  MavicMiniAI
//
//  Rastreador con Identidad Persistente optimizado para Corta y Larga Distancia
//  en el modo "Sigueme" del DJI Mavic Mini 1.
//  Incluye prediccion cinematica 2D, ponderacion adaptativa por escala (para que a 25m
//  no pierda el ID aunque el IoU sea bajo) y memoria de oclusion (coasting de 1.4s).
//

import Foundation

public final class TargetPersonTracker {
    public let maxCoastSeconds: Double
    public private(set) var isLocked: Bool = false
    public private(set) var targetID: Int = 0
    public private(set) var currentCX: Double = 0.5
    public private(set) var currentCY: Double = 0.5
    public private(set) var currentW: Double = 0.10
    public private(set) var currentH: Double = 0.20

    private var vx: Double = 0.0
    private var vy: Double = 0.0
    private var lostTime: Double = 0.0
    /// Guarda hacia que lado salio la persona (-1 izq, +1 der) para girar a buscarla sin soltar el modo Sigueme
    public private(set) var lastExitDirectionX: Double = 0.0

    public init(maxCoastSeconds: Double = 4.0) {
        self.maxCoastSeconds = maxCoastSeconds
    }

    public func reset() {
        isLocked = false
        vx = 0.0
        vy = 0.0
        lostTime = 0.0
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

    public func update(
        personDetections: [DetectionBox],
        dt: Double
    ) -> TrackedTarget? {
        let safeDt = max(1e-3, dt)

        // Caso 1: Enganchar por primera vez a la persona mas cercana al centro de la mira
        if !isLocked {
            guard let best = personDetections.min(by: { a, b in
                let scoreA = pow(a.cx - 0.5, 2) + pow(a.cy - 0.5, 2) - 0.08 * a.confidence
                let scoreB = pow(b.cx - 0.5, 2) + pow(b.cy - 0.5, 2) - 0.08 * b.confidence
                return scoreA < scoreB
            }) else {
                return nil
            }

            isLocked = true
            targetID += 1
            currentCX = best.cx
            currentCY = best.cy
            currentW = best.w
            currentH = best.h
            vx = 0.0
            vy = 0.0
            lostTime = 0.0

            return TrackedTarget(
                targetID: targetID,
                cx: currentCX,
                cy: currentCY,
                w: currentW,
                h: currentH,
                vx: 0.0,
                vy: 0.0,
                confidence: best.confidence,
                isCoasting: false
            )
        }

        // Caso 2: Prediccion cinematica 2D
        let predCX = max(0.03, min(0.97, currentCX + vx * safeDt))
        let predCY = max(0.03, min(0.97, currentCY + vy * safeDt))
        let predRect = (
            x1: predCX - currentW * 0.5,
            y1: predCY - currentH * 0.5,
            x2: predCX + currentW * 0.5,
            y2: predCY + currentH * 0.5
        )

        let isFarTarget = currentH < 0.16
        let wIoU = isFarTarget ? 0.22 : 0.45
        let wSpatial = isFarTarget ? 0.53 : 0.35
        let wScale = 0.25

        var bestMatch: DetectionBox?
        var bestScore: Double = -1.0

        for cand in personDetections {
            let candRect = (x1: cand.x1, y1: cand.y1, x2: cand.x2, y2: cand.y2)
            let iou = Self.computeIoU(a: predRect, b: candRect)
            let centerDist = hypot(cand.cx - predCX, cand.cy - predCY)
            let spatialScore = max(0.0, 1.0 - centerDist * 2.4)

            if iou < 0.02 && centerDist > 0.34 {
                continue
            }

            let sizeRatio = min(cand.h, currentH) / max(1e-4, max(cand.h, currentH))
            if sizeRatio < 0.35 && iou < 0.05 {
                continue
            }

            let totalScore = (wIoU * iou) + (wSpatial * spatialScore) + (wScale * sizeRatio)
            if totalScore > bestScore {
                bestScore = totalScore
                bestMatch = cand
            }
        }

        if let match = bestMatch, bestScore >= 0.22 {
            let instVX = (match.cx - currentCX) / safeDt
            let instVY = (match.cy - currentCY) / safeDt
            vx = 0.70 * vx + 0.30 * instVX
            vy = 0.70 * vy + 0.30 * instVY

            currentCX = 0.35 * currentCX + 0.65 * match.cx
            currentCY = 0.35 * currentCY + 0.65 * match.cy
            currentW = 0.72 * currentW + 0.28 * match.w
            currentH = 0.72 * currentH + 0.28 * match.h
            lostTime = 0.0
            if abs(currentCX - 0.5) > 0.08 {
                lastExitDirectionX = currentCX > 0.5 ? 1.0 : -1.0
            }

            return TrackedTarget(
                targetID: targetID,
                cx: currentCX,
                cy: currentCY,
                w: currentW,
                h: currentH,
                vx: vx,
                vy: vy,
                confidence: match.confidence,
                isCoasting: false
            )
        }

        // Caso 3: Coasting prolongado (hasta 4.0s) para que NO te deje de seguir si te mueves rapido o sales un momento
        lostTime += safeDt
        if lostTime <= maxCoastSeconds {
            vx *= 0.90
            vy *= 0.90
            currentCX = predCX
            currentCY = predCY
            return TrackedTarget(
                targetID: targetID,
                cx: currentCX,
                cy: currentCY,
                w: currentW,
                h: currentH,
                vx: vx,
                vy: vy,
                confidence: 0.35,
                isCoasting: true
            )
        }

        // Mantener lastExitDirectionX para que el dron pueda girar suave buscandote y re-enganchar en cuanto entres
        isLocked = false
        vx = 0.0
        vy = 0.0
        return nil
    }
}
