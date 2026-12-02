//
//  VisionPipeline.swift
//  MavicMiniAI
//
//  Motor de Vision Pro en el Neural Engine (iPhone 12 Pro A14 Bionic):
//  1. Modo Turbo "Sigueme" (20 FPS dedicados): apaga inferencias innecesarias de fuego/flujo
//     para entregar latencia < 45 ms en persecucion activa.
//  2. Triple Fusion Humana:
//     - VNDetectHumanBodyPoseRequest (Esqueleto 2D de 19 articulaciones de Apple): mide ancho de hombros
//       y largo de torso (cuello-cadera) para que a 1.5m la distancia NUNCA salte aunque tus piernas
//       queden fuera del borde inferior de la camara!
//     - YOLO11n_Person (HD 544x960 + Teleobjetivo 2x cuando estas lejos > 4m).
//     - VNDetectHumanRectanglesRequest (cuerpo completo de respaldo).
//  3. Extraccion ultrarrapida de Firma de Color del Torso (12 descriptores cromaticos) para que el
//     Tracker reconozca tu ropa y no te cambie ni te suelte.
//  4. Escudo Frontal sin auto-sabotaje: solo mide expansion positiva y excluye el area de las personas.
//

import Foundation
import Vision
import CoreML
import CoreImage
import CoreVideo

public final class VisionPipeline {

    public struct Output {
        public let frameSequence: UInt64
        public let timestamp: TimeInterval
        public let detections: [DetectionBox]
        public let frontalHazard: Double
        public let telephotoActive: Bool
        public let thermalWarning: Bool
        public let modelsLoaded: String
    }

    private struct PoseObservationSummary {
        let chestCX: Double
        let chestCY: Double
        let boxX1: Double
        let boxY1: Double
        let boxX2: Double
        let boxY2: Double
        let equivalentFullScale: Double
        let confidence: Double
    }

    public var onOutput: ((Output) -> Void)?

    // Configuracion base
    public var standardYoloFPS: Double = 14.0
    public var followMeTurboFPS: Double = 22.0
    public var shieldTargetFPS: Double = 6.0
    public var enableTelephoto: Bool = true
    public var flowNormalization: Double = 2.2

    private let queue = DispatchQueue(label: "com.mavicminiai.vision", qos: .userInteractive)
    private let ciContext = CIContext(options: [.cacheIntermediates: false])

    private let personModel: VNCoreMLModel?
    private let fireModel: VNCoreMLModel?
    private let depthModel: VNCoreMLModel?

    private let stateLock = NSLock()
    private var isBusy = false
    private var lastYoloTime: TimeInterval = 0
    private var lastShieldTime: TimeInterval = 0
    private var advancing = false
    private var followMeActive = false
    private var focusPoint: (cx: Double, cy: Double)?

    private var sequenceCounter: UInt64 = 0
    private var cachedDetections: [DetectionBox] = []
    private var cachedHazard: Double = 0.0
    private var telephotoActive = false
    private var previousSmall: CVPixelBuffer?

    public init() {
        personModel = Self.loadModel(named: "YOLO11n_Person", confidence: 0.20, iou: 0.45)
        fireModel = Self.loadModel(named: "YOLO11n_FireSmoke", confidence: 0.38, iou: 0.45)
        depthModel = Self.loadModel(named: "DepthAnythingV2_Small", confidence: nil, iou: nil)
    }

    public var modelsSummary: String {
        "Personas:\(personModel != nil ? "OK" : "ApplePose") Fuego:\(fireModel != nil ? "OK" : "FALTA")"
    }

    private static func loadModel(named name: String, confidence: Double?, iou: Double?) -> VNCoreMLModel? {
        guard let url = Bundle.main.url(forResource: name, withExtension: "mlmodelc") else { return nil }
        let config = MLModelConfiguration()
        config.computeUnits = .all
        guard let ml = try? MLModel(contentsOf: url, configuration: config),
              let vn = try? VNCoreMLModel(for: ml) else { return nil }
        if let confidence = confidence, let iou = iou {
            vn.featureProvider = try? MLDictionaryFeatureProvider(dictionary: [
                "confidenceThreshold": confidence,
                "iouThreshold": iou
            ])
        }
        return vn
    }

    public func update(advancing: Bool, followMeActive: Bool = false, focus: (cx: Double, cy: Double)?) {
        stateLock.lock()
        self.advancing = advancing
        self.followMeActive = followMeActive
        self.focusPoint = focus
        stateLock.unlock()
    }

    private var thermalScale: Double {
        switch ProcessInfo.processInfo.thermalState {
        case .nominal: return 1.0
        case .fair: return 1.2
        case .serious: return 1.8
        case .critical: return 3.0
        @unknown default: return 1.0
        }
    }

    public func submit(_ pixelBuffer: CVPixelBuffer) {
        let now = ProcessInfo.processInfo.systemUptime
        stateLock.lock()
        if isBusy { stateLock.unlock(); return }

        let scale = thermalScale
        let targetFPS = followMeActive ? followMeTurboFPS : standardYoloFPS
        let yoloDue = (now - lastYoloTime) >= (1.0 / targetFPS) * scale

        // En modo Sigueme NO corremos el escudo de flujo optico porque tu propio cuerpo en el centro
        // generaba falsos frenazos; la distancia hacia ti la regula el controlador metrico a 1.5m!
        let shieldInterval = (1.0 / shieldTargetFPS) * (advancing ? 1.0 : 2.5) * scale
        let shieldDue = !followMeActive && ((now - lastShieldTime) >= shieldInterval)

        guard yoloDue || shieldDue else { stateLock.unlock(); return }
        if yoloDue { lastYoloTime = now }
        if shieldDue { lastShieldTime = now }
        isBusy = true
        let adv = advancing
        let isFollow = followMeActive
        let focus = focusPoint
        stateLock.unlock()

        queue.async { [weak self] in
            guard let self = self else { return }
            self.runCycle(
                pixelBuffer,
                frameTimestamp: now,
                doYolo: yoloDue,
                doShield: shieldDue,
                advancing: adv,
                isFollowMe: isFollow,
                focus: focus
            )
            self.stateLock.lock()
            self.isBusy = false
            self.stateLock.unlock()
        }
    }

    // MARK: - Ciclo Principal

    private func runCycle(
        _ pb: CVPixelBuffer,
        frameTimestamp: TimeInterval,
        doYolo: Bool,
        doShield: Bool,
        advancing: Bool,
        isFollowMe: Bool,
        focus: (cx: Double, cy: Double)?
    ) {
        if doYolo {
            sequenceCounter &+= 1
            var detections: [DetectionBox] = []

            // 1. Deteccion Humana Fusionada (Esqueleto 2D Apple + YOLO11n + Rectangulos cuerpo completo)
            let poses = detectHumanPoses(buffer: pb)
            var rawPersons = detectHumansFullBodyApple(buffer: pb)
            if let model = personModel {
                let yoloPersons = detectObjects(model: model, buffer: pb) { $0 == "person" ? "person" : nil }
                rawPersons = Self.mergePersons(rawPersons, yoloPersons)
            }

            // Teleobjetivo 2x SOLO cuando la persona esta realmente lejos (> 3.8m -> maxH < 0.23)
            let maxVisibleH = max(
                rawPersons.map { $0.h }.max() ?? 0.0,
                poses.map { $0.equivalentFullScale }.max() ?? 0.0
            )
            if enableTelephoto, let f = focus, maxVisibleH < 0.23, let model = personModel {
                let x0 = min(0.5, max(0.0, f.cx - 0.25))
                let y0 = min(0.5, max(0.0, f.cy - 0.25))
                let roi = CGRect(x: x0, y: y0, width: 0.5, height: 0.5)
                if let crop = cropBuffer(pb, normalizedTopLeftRect: roi) {
                    let localYolo = detectObjects(model: model, buffer: crop) { $0 == "person" ? "person" : nil }
                    let remapped: [DetectionBox] = localYolo.compactMap { d in
                        if d.x1 <= 0.01 || d.y1 <= 0.01 || d.x2 >= 0.99 || d.y2 >= 0.99 { return nil }
                        return DetectionBox(
                            label: "person",
                            confidence: d.confidence,
                            cx: roi.minX + d.cx * roi.width,
                            cy: roi.minY + d.cy * roi.height,
                            w: d.w * roi.width,
                            h: d.h * roi.height
                        )
                    }
                    rawPersons = Self.mergePersons(rawPersons, remapped)
                }
                telephotoActive = true
            } else {
                telephotoActive = false
            }

            // Enriquecer cada persona con Esqueleto 2D (escala inmune a piernas cortadas) + Firma de Color
            let fusedPersons = fusePersonsWithPosesAndColor(boxes: rawPersons, poses: poses, pixelBuffer: pb)
            detections.append(contentsOf: fusedPersons)

            // 2. Solo correr modelo de Fuego/Humo cuando NO estamos en modo Turbo Sigueme
            if !isFollowMe, let model = fireModel {
                let fire = detectObjects(model: model, buffer: pb) { name in
                    let n = name.lowercased()
                    if n.contains("fire") || n.contains("flame") { return "fire" }
                    if n.contains("smoke") { return "smoke" }
                    return nil
                }.filter { box in
                    if box.label == "smoke" && box.y1 < 0.03 && box.cy < 0.22 && box.confidence < 0.75 {
                        return false
                    }
                    return true
                }
                detections.append(contentsOf: fire)
            }

            cachedDetections = detections
        }

        if isFollowMe {
            cachedHazard = 0.0
        } else if doShield {
            let personBoxes = cachedDetections.filter { $0.label == "person" }
            cachedHazard = computeShield(pb, advancing: advancing, excludingBoxes: personBoxes)
        }

        let thermal = ProcessInfo.processInfo.thermalState
        let output = Output(
            frameSequence: sequenceCounter,
            timestamp: frameTimestamp,
            detections: cachedDetections,
            frontalHazard: cachedHazard,
            telephotoActive: telephotoActive,
            thermalWarning: thermal == .serious || thermal == .critical,
            modelsLoaded: modelsSummary
        )
        onOutput?(output)
    }

    // MARK: - Esqueleto Humano 2D de Apple (Inmune a piernas cortadas a 1.5m!)

    private func detectHumanPoses(buffer: CVPixelBuffer) -> [PoseObservationSummary] {
        let req = VNDetectHumanBodyPoseRequest()
        let handler = VNImageRequestHandler(cvPixelBuffer: buffer, orientation: .up, options: [:])
        do { try handler.perform([req]) } catch { return [] }
        guard let observations = req.results else { return [] }

        var summaries: [PoseObservationSummary] = []
        for obs in observations {
            guard let pts = try? obs.recognizedPoints(.all) else { continue }
            let valid = pts.values.filter { $0.confidence >= 0.22 }
            guard valid.count >= 3 else { continue }

            // Convertir de Vision (abajo-izq) a Top-Left [0..1]
            let xs = valid.map { Double($0.location.x) }
            let ys = valid.map { 1.0 - Double($0.location.y) }
            guard let minX = xs.min(), let maxX = xs.max(),
                  let minY = ys.min(), let maxY = ys.max() else { continue }

            // Punto estable de punteria: pecho/cuello/hombros
            let neck = pts[.neck]
            let lSh = pts[.leftShoulder]
            let rSh = pts[.rightShoulder]
            let root = pts[.root]

            var aimX = (minX + maxX) * 0.5
            var aimY = minY + (maxY - minY) * 0.35

            if let n = neck, n.confidence >= 0.25, let r = root, r.confidence >= 0.25 {
                aimX = 0.6 * Double(n.location.x) + 0.4 * Double(r.location.x)
                aimY = 1.0 - (0.6 * Double(n.location.y) + 0.4 * Double(r.location.y))
            } else if let n = neck, n.confidence >= 0.25 {
                aimX = Double(n.location.x)
                aimY = min(0.88, (1.0 - Double(n.location.y)) + 0.10)
            } else if let ls = lSh, let rs = rSh, ls.confidence >= 0.25, rs.confidence >= 0.25 {
                aimX = 0.5 * (Double(ls.location.x) + Double(rs.location.x))
                aimY = min(0.88, 1.0 - 0.5 * (Double(ls.location.y) + Double(rs.location.y)) + 0.10)
            }

            // Calcular escala equivalente a cuerpo completo usando proporciones anatomicas humanas:
            // - Largo cuello -> cadera (root) ~ 31% de la estatura total (x 3.20)
            // - Ancho biacromial de hombros ~ 25% de la estatura pero en 16:9 horizontal equivale a x 3.65 de altura vertical
            var torsoEquiv: Double = 0.0
            if let n = neck, let r = root, n.confidence >= 0.25, r.confidence >= 0.25 {
                let dx = (Double(n.location.x) - Double(r.location.x)) * (16.0 / 9.0)
                let dy = Double(n.location.y) - Double(r.location.y)
                torsoEquiv = hypot(dx, dy) * 3.18
            }

            var shoulderEquiv: Double = 0.0
            if let ls = lSh, let rs = rSh, ls.confidence >= 0.28, rs.confidence >= 0.28 {
                let spanX = abs(Double(ls.location.x) - Double(rs.location.x))
                let spanY = abs(Double(ls.location.y) - Double(rs.location.y))
                shoulderEquiv = hypot(spanX, spanY) * 3.55
            }

            let visibleSpanY = (maxY - minY) * 1.12
            let equivScale = min(1.15, max(visibleSpanY, max(torsoEquiv, shoulderEquiv)))
            guard equivScale >= 0.06 else { continue }

            let padX = max(0.04, (maxX - minX) * 0.22)
            let padY = max(0.05, (maxY - minY) * 0.15)
            let avgConf = Double(valid.map { $0.confidence }.reduce(0, +)) / Double(valid.count)

            summaries.append(PoseObservationSummary(
                chestCX: max(0.02, min(0.98, aimX)),
                chestCY: max(0.05, min(0.95, aimY)),
                boxX1: max(0.0, minX - padX),
                boxY1: max(0.0, minY - padY),
                boxX2: min(1.0, maxX + padX),
                boxY2: min(1.0, maxY + padY),
                equivalentFullScale: equivScale,
                confidence: min(0.98, max(0.45, avgConf))
            ))
        }
        return summaries
    }

    private func detectHumansFullBodyApple(buffer: CVPixelBuffer) -> [DetectionBox] {
        let reqFull = VNDetectHumanRectanglesRequest()
        reqFull.upperBodyOnly = false
        let handler = VNImageRequestHandler(cvPixelBuffer: buffer, orientation: .up, options: [:])
        do { try handler.perform([reqFull]) } catch { return [] }
        guard let results = reqFull.results else { return [] }

        return results.compactMap { obs in
            guard obs.confidence >= 0.28 else { return nil }
            let r = obs.boundingBox
            return DetectionBox(
                label: "person",
                confidence: Double(obs.confidence),
                cx: Double(r.midX),
                cy: Double(1.0 - r.midY),
                w: Double(r.width),
                h: Double(r.height)
            )
        }
    }

    private func fusePersonsWithPosesAndColor(
        boxes: [DetectionBox],
        poses: [PoseObservationSummary],
        pixelBuffer: CVPixelBuffer
    ) -> [DetectionBox] {
        var usedPoseIndices = Set<Int>()
        var result: [DetectionBox] = []

        for box in boxes {
            let bRect = (x1: box.x1, y1: box.y1, x2: box.x2, y2: box.y2)
            var matchedPose: PoseObservationSummary?

            for (idx, p) in poses.enumerated() where !usedPoseIndices.contains(idx) {
                let pRect = (x1: p.boxX1, y1: p.boxY1, x2: p.boxX2, y2: p.boxY2)
                let iou = TargetPersonTracker.computeIoU(a: bRect, b: pRect)
                let chestInside = p.chestCX >= box.x1 && p.chestCX <= box.x2
                    && p.chestCY >= box.y1 && p.chestCY <= box.y2
                if iou > 0.20 || chestInside {
                    matchedPose = p
                    usedPoseIndices.insert(idx)
                    break
                }
            }

            // Compensar si la persona esta tan cerca (~1.2m - 1.7m) que sus pies se cortan abajo (y2 > 0.93)
            let bottomClipped = box.y2 >= 0.93
            let widthBasedScale = box.w * 2.45
            var effScale = bottomClipped ? max(box.h, widthBasedScale) : box.h
            var finalCX = box.cx
            var finalCY = box.cy

            if let pose = matchedPose {
                // El esqueleto conoce el tamano real de hombros/torso incluso si las piernas estan cortadas!
                effScale = bottomClipped
                    ? max(effScale, pose.equivalentFullScale)
                    : (0.55 * box.h + 0.45 * pose.equivalentFullScale)
                finalCX = 0.45 * box.cx + 0.55 * pose.chestCX
                finalCY = 0.50 * box.cy + 0.50 * pose.chestCY
            }

            let sig = extractTorsoColorSignature(pixelBuffer: pixelBuffer, cx: finalCX, cy: finalCY, w: box.w, h: box.h)
            result.append(DetectionBox(
                label: "person",
                confidence: max(box.confidence, matchedPose?.confidence ?? 0.0),
                cx: finalCX,
                cy: finalCY,
                w: box.w,
                h: box.h,
                effectiveScale: effScale,
                torsoSignature: sig
            ))
        }

        // Si el Esqueleto 2D vio a una persona muy cerca que YOLO no encuadro (ej. solo torso a 1.2m), agregarla!
        for (idx, p) in poses.enumerated() where !usedPoseIndices.contains(idx) {
            let w = max(0.08, p.boxX2 - p.boxX1)
            let h = max(0.14, p.boxY2 - p.boxY1)
            let sig = extractTorsoColorSignature(pixelBuffer: pixelBuffer, cx: p.chestCX, cy: p.chestCY, w: w, h: h)
            result.append(DetectionBox(
                label: "person",
                confidence: p.confidence,
                cx: p.chestCX,
                cy: p.chestCY,
                w: w,
                h: h,
                effectiveScale: p.equivalentFullScale,
                torsoSignature: sig
            ))
        }

        return result
    }

    /// Extrae una huella de color invariante a brillo (8x8 pixeles sobre el torso -> 9 descriptores L2-normalizados)
    private func extractTorsoColorSignature(
        pixelBuffer: CVPixelBuffer,
        cx: Double,
        cy: Double,
        w: Double,
        h: Double
    ) -> [Float]? {
        let image = CIImage(cvPixelBuffer: pixelBuffer)
        let fw = image.extent.width
        let fh = image.extent.height
        guard fw > 32, fh > 32 else { return nil }

        let tw = max(8.0, min(fw * 0.4, w * 0.45 * fw))
        let th = max(8.0, min(fh * 0.4, h * 0.36 * fh))
        let tx = max(0.0, min(fw - tw, cx * fw - tw * 0.5))
        let tyTop = max(0.0, min(fh - th, (cy - h * 0.08) * fh - th * 0.5))
        let ciY = fh - tyTop - th

        let crop = image.cropped(to: CGRect(x: tx, y: ciY, width: tw, height: th))
            .transformed(by: CGAffineTransform(translationX: -tx, y: -ciY))
            .transformed(by: CGAffineTransform(scaleX: 8.0 / tw, y: 8.0 / th))

        var rgba = [UInt8](repeating: 0, count: 8 * 8 * 4)
        ciContext.render(
            crop,
            toBitmap: &rgba,
            rowBytes: 8 * 4,
            bounds: CGRect(x: 0, y: 0, width: 8, height: 8),
            format: .RGBA8,
            colorSpace: CGColorSpaceCreateDeviceRGB()
        )

        // Histograma compacto de cromaticidad (6 bins Hue + 2 saturacion + 1 luma relativa)
        var bins = [Float](repeating: 0, count: 9)
        for i in 0..<64 {
            let r = Float(rgba[4 * i]) / 255.0
            let g = Float(rgba[4 * i + 1]) / 255.0
            let b = Float(rgba[4 * i + 2]) / 255.0
            let maxC = max(r, max(g, b))
            let minC = min(r, min(g, b))
            let delta = maxC - minC
            let sat = maxC > 1e-3 ? (delta / maxC) : 0.0
            bins[8] += (0.299 * r + 0.587 * g + 0.114 * b)

            if sat < 0.16 {
                bins[6] += (maxC > 0.55 ? 1.0 : 0.2) // Ropa blanca/clara
                bins[7] += (maxC <= 0.55 ? 1.0 : 0.2) // Ropa negra/gris oscura
            } else {
                var hue: Float = 0
                if maxC == r {
                    hue = ((g - b) / max(1e-4, delta)).truncatingRemainder(dividingBy: 6.0)
                } else if maxC == g {
                    hue = ((b - r) / max(1e-4, delta)) + 2.0
                } else {
                    hue = ((r - g) / max(1e-4, delta)) + 4.0
                }
                if hue < 0 { hue += 6.0 }
                let hIdx = min(5, max(0, Int(hue)))
                bins[hIdx] += sat
            }
        }

        var normSq: Float = 1e-6
        for v in bins { normSq += v * v }
        let invNorm = 1.0 / sqrt(normSq)
        return bins.map { $0 * invNorm }
    }

    // MARK: - YOLO Core ML

    private func detectObjects(
        model: VNCoreMLModel,
        buffer: CVPixelBuffer,
        mapLabel: (String) -> String?
    ) -> [DetectionBox] {
        let request = VNCoreMLRequest(model: model)
        request.imageCropAndScaleOption = .scaleFill
        let handler = VNImageRequestHandler(cvPixelBuffer: buffer, orientation: .up, options: [:])
        do { try handler.perform([request]) } catch { return [] }
        guard let results = request.results as? [VNRecognizedObjectObservation] else { return [] }

        return results.compactMap { obs in
            guard let top = obs.labels.first, let label = mapLabel(top.identifier) else { return nil }
            let r = obs.boundingBox
            return DetectionBox(
                label: label,
                confidence: Double(top.confidence),
                cx: Double(r.midX),
                cy: Double(1.0 - r.midY),
                w: Double(r.width),
                h: Double(r.height)
            )
        }
    }

    private static func mergePersons(_ primary: [DetectionBox], _ secondary: [DetectionBox]) -> [DetectionBox] {
        var merged = primary
        for s in secondary {
            let sr = (x1: s.x1, y1: s.y1, x2: s.x2, y2: s.y2)
            var duplicate = false
            for (i, p) in merged.enumerated() {
                let pr = (x1: p.x1, y1: p.y1, x2: p.x2, y2: p.y2)
                let centerDist = hypot(s.cx - p.cx, s.cy - p.cy)
                if TargetPersonTracker.computeIoU(a: sr, b: pr) > 0.35 || centerDist < 0.08 {
                    // Conservar la caja mas completa (mayor cobertura vertical) para evitar saltos por torso parcial
                    if s.h > p.h * 1.12 || (s.confidence > p.confidence && s.h >= p.h * 0.88) {
                        merged[i] = s
                    }
                    duplicate = true
                    break
                }
            }
            if !duplicate { merged.append(s) }
        }
        return merged
    }

    // MARK: - Escudo Frontal (solo en Patrulla / Manual, excluyendo personas)

    private func computeShield(
        _ pb: CVPixelBuffer,
        advancing: Bool,
        excludingBoxes: [DetectionBox]
    ) -> Double {
        guard let small = scaledBGRABuffer(pb, width: 160, height: 90) else { return cachedHazard }
        defer { previousSmall = small }

        var flowScore = 0.0
        if advancing, let prev = previousSmall {
            flowScore = radialFlowScore(previous: prev, current: small, excluding: excludingBoxes)
        }

        var depthScore = 0.0
        if advancing, let model = depthModel {
            depthScore = depthProximityScore(model: model, buffer: pb)
        }

        let raw = max(flowScore, 0.8 * depthScore)
        return 0.50 * raw + 0.50 * cachedHazard
    }

    private func radialFlowScore(
        previous: CVPixelBuffer,
        current: CVPixelBuffer,
        excluding boxes: [DetectionBox]
    ) -> Double {
        let request = VNGenerateOpticalFlowRequest(targetedCVPixelBuffer: previous, options: [:])
        request.computationAccuracy = .low
        request.outputPixelFormat = kCVPixelFormatType_TwoComponent32Float
        let handler = VNImageRequestHandler(cvPixelBuffer: current, options: [:])
        do { try handler.perform([request]) } catch { return 0.0 }
        guard let obs = request.results?.first as? VNPixelBufferObservation else { return 0.0 }

        let fb = obs.pixelBuffer
        CVPixelBufferLockBaseAddress(fb, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(fb, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddress(fb) else { return 0.0 }

        let w = CVPixelBufferGetWidth(fb)
        let h = CVPixelBufferGetHeight(fb)
        let bytesPerRow = CVPixelBufferGetBytesPerRow(fb)
        let x1 = Int(Double(w) * 0.28), x2 = Int(Double(w) * 0.72)
        let y1 = Int(Double(h) * 0.22), y2 = Int(Double(h) * 0.78)
        let cx = Double(w) * 0.5, cy = Double(h) * 0.5

        var positiveDivSum = 0.0
        var n = 0.0
        for y in y1..<y2 {
            let ny = Double(y) / Double(h)
            let row = base.advanced(by: y * bytesPerRow).assumingMemoryBound(to: Float.self)
            for x in x1..<x2 {
                let nx = Double(x) / Double(w)
                if boxes.contains(where: { nx >= $0.x1 && nx <= $0.x2 && ny >= $0.y1 && ny <= $0.y2 }) {
                    continue
                }
                let fx = Double(row[2 * x])
                let fy = Double(row[2 * x + 1])
                let dx = Double(x) - cx
                let dy = Double(y) - cy
                let norm = (dx * dx + dy * dy).squareRoot() + 1e-4
                // Solo expansion hacia afuera (current -> previous es negativo hacia el centro -> -radial > 0)
                let outward = -(fx * dx + fy * dy) / norm
                if outward > 0.25 {
                    positiveDivSum += min(8.0, outward)
                }
                n += 1.0
            }
        }
        guard n > 20 else { return 0.0 }
        return min(1.0, (positiveDivSum / n) / flowNormalization)
    }

    private func depthProximityScore(model: VNCoreMLModel, buffer: CVPixelBuffer) -> Double {
        let request = VNCoreMLRequest(model: model)
        request.imageCropAndScaleOption = .scaleFill
        let handler = VNImageRequestHandler(cvPixelBuffer: buffer, orientation: .up, options: [:])
        do { try handler.perform([request]) } catch { return 0.0 }
        guard let obs = request.results?.first as? VNCoreMLFeatureValueObservation,
              let arr = obs.featureValue.multiArrayValue else { return 0.0 }

        let nd = arr.shape.count
        guard nd >= 2 else { return 0.0 }
        let h = arr.shape[nd - 2].intValue
        let w = arr.shape[nd - 1].intValue
        let rowStride = arr.strides[nd - 2].intValue
        let colStride = arr.strides[nd - 1].intValue
        let ptr = arr.dataPointer

        let read: (Int) -> Float
        switch arr.dataType {
        case .float32:
            let p = ptr.assumingMemoryBound(to: Float.self)
            read = { p[$0] }
        default:
            read = { arr[$0].floatValue }
        }

        var centerSum: Float = 0
        var centerN: Float = 0
        var globalMax: Float = 1e-6
        let step = 4
        var y = 0
        while y < h {
            var x = 0
            while x < w {
                let v = read(y * rowStride + x * colStride)
                if v > globalMax { globalMax = v }
                let inCenter = Double(x) > Double(w) * 0.28 && Double(x) < Double(w) * 0.72
                    && Double(y) > Double(h) * 0.22 && Double(y) < Double(h) * 0.78
                if inCenter { centerSum += v; centerN += 1 }
                x += step
            }
            y += step
        }
        guard centerN > 0 else { return 0.0 }
        let ratio = Double((centerSum / centerN) / globalMax)
        return max(0.0, min(1.0, (ratio - 0.74) / 0.26))
    }

    // MARK: - Buffers

    private func makeBuffer(width: Int, height: Int) -> CVPixelBuffer? {
        var out: CVPixelBuffer?
        let attrs: [String: Any] = [
            kCVPixelBufferIOSurfacePropertiesKey as String: [String: Any]()
        ]
        let status = CVPixelBufferCreate(
            kCFAllocatorDefault, width, height, kCVPixelFormatType_32BGRA, attrs as CFDictionary, &out
        )
        return status == kCVReturnSuccess ? out : nil
    }

    private func scaledBGRABuffer(_ pb: CVPixelBuffer, width: Int, height: Int) -> CVPixelBuffer? {
        let image = CIImage(cvPixelBuffer: pb)
        let sx = CGFloat(width) / image.extent.width
        let sy = CGFloat(height) / image.extent.height
        let scaled = image.transformed(by: CGAffineTransform(scaleX: sx, y: sy))
        guard let out = makeBuffer(width: width, height: height) else { return nil }
        ciContext.render(scaled, to: out)
        return out
    }

    private func cropBuffer(_ pb: CVPixelBuffer, normalizedTopLeftRect r: CGRect) -> CVPixelBuffer? {
        let image = CIImage(cvPixelBuffer: pb)
        let fw = image.extent.width
        let fh = image.extent.height
        let cropRect = CGRect(
            x: r.minX * fw,
            y: (1.0 - r.maxY) * fh,
            width: r.width * fw,
            height: r.height * fh
        ).integral
        let cropped = image
            .cropped(to: cropRect)
            .transformed(by: CGAffineTransform(translationX: -cropRect.minX, y: -cropRect.minY))
        guard let out = makeBuffer(width: Int(cropRect.width), height: Int(cropRect.height)) else { return nil }
        ciContext.render(cropped, to: out)
        return out
    }
}
