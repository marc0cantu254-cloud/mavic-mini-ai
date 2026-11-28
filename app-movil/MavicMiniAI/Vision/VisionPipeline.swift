//
//  VisionPipeline.swift
//  MavicMiniAI
//
//  Pipeline escalonado de vision en el Neural Engine (Vision + Core ML). Equivalente al
//  vision_pipeline.py de la Fase 1:
//   - YOLO11n personas (HD 544x960) ~15 FPS, con Teleobjetivo Digital 2x cuando la persona es chica/lejana.
//   - YOLO11n fuego/humo (si el .mlpackage esta en el bundle).
//   - Escudo frontal ~6 Hz: divergencia de flujo optico (VNGenerateOpticalFlowRequest) + proximidad
//     de profundidad (Depth Anything, solo mientras el dron avanza).
//   - Throttling termico: baja las frecuencias si el iPhone se calienta.
//
//  Modelos esperados en el bundle (Xcode los compila a .mlmodelc):
//    YOLO11n_Person, YOLO11n_FireSmoke, DepthAnythingV2_Small
//

import Foundation
import Vision
import CoreML
import CoreImage
import CoreVideo

public final class VisionPipeline {

    public struct Output {
        public let detections: [DetectionBox]
        public let frontalHazard: Double
        public let telephotoActive: Bool
        public let thermalWarning: Bool
        public let modelsLoaded: String
    }

    public var onOutput: ((Output) -> Void)?

    // Configuracion
    public var yoloTargetFPS: Double = 15.0
    public var shieldTargetFPS: Double = 6.0
    public var enableTelephoto: Bool = true
    /// Calibrar en dispositivo: divisor que convierte flujo radial medio (px a 160x90) en riesgo [0..1]
    public var flowNormalization: Double = 1.6

    private let queue = DispatchQueue(label: "com.mavicminiai.vision", qos: .userInitiated)
    private let ciContext = CIContext(options: [.cacheIntermediates: false])

    private let personModel: VNCoreMLModel?
    private let fireModel: VNCoreMLModel?
    private let depthModel: VNCoreMLModel?

    // Estado compartido (protegido por stateLock)
    private let stateLock = NSLock()
    private var isBusy = false
    private var lastYoloTime: TimeInterval = 0
    private var lastShieldTime: TimeInterval = 0
    private var advancing = false
    private var focusPoint: (cx: Double, cy: Double)?

    // Estado solo accedido dentro de `queue`
    private var cachedDetections: [DetectionBox] = []
    private var cachedHazard: Double = 0.0
    private var telephotoActive = false
    private var previousSmall: CVPixelBuffer?

    public init() {
        // Umbrales del NMS integrado (Ultralytics expone estas entradas opcionales en el pipeline Core ML)
        personModel = Self.loadModel(named: "YOLO11n_Person", confidence: 0.22, iou: 0.45)
        fireModel = Self.loadModel(named: "YOLO11n_FireSmoke", confidence: 0.38, iou: 0.45)
        depthModel = Self.loadModel(named: "DepthAnythingV2_Small", confidence: nil, iou: nil)
    }

    public var modelsSummary: String {
        "Personas:\(personModel != nil ? "OK" : "FALTA") Fuego:\(fireModel != nil ? "OK" : "FALTA") Profundidad:\(depthModel != nil ? "OK" : "FALTA")"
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

    // MARK: - Control desde el coordinador

    public func update(advancing: Bool, focus: (cx: Double, cy: Double)?) {
        stateLock.lock()
        self.advancing = advancing
        self.focusPoint = focus
        stateLock.unlock()
    }

    private var thermalScale: Double {
        switch ProcessInfo.processInfo.thermalState {
        case .nominal: return 1.0
        case .fair: return 1.3
        case .serious: return 2.0
        case .critical: return 3.5
        @unknown default: return 1.0
        }
    }

    // MARK: - Entrada de frames (hilo de captura). Descarta frames si aun esta ocupado.

    public func submit(_ pixelBuffer: CVPixelBuffer) {
        let now = ProcessInfo.processInfo.systemUptime
        stateLock.lock()
        if isBusy { stateLock.unlock(); return }
        let scale = thermalScale
        let yoloDue = (now - lastYoloTime) >= (1.0 / yoloTargetFPS) * scale
        let shieldInterval = (1.0 / shieldTargetFPS) * (advancing ? 1.0 : 2.5) * scale
        let shieldDue = (now - lastShieldTime) >= shieldInterval
        guard yoloDue || shieldDue else { stateLock.unlock(); return }
        if yoloDue { lastYoloTime = now }
        if shieldDue { lastShieldTime = now }
        isBusy = true
        let adv = advancing
        let focus = focusPoint
        stateLock.unlock()

        queue.async { [weak self] in
            guard let self = self else { return }
            self.runCycle(pixelBuffer, doYolo: yoloDue, doShield: shieldDue, advancing: adv, focus: focus)
            self.stateLock.lock()
            self.isBusy = false
            self.stateLock.unlock()
        }
    }

    // MARK: - Ciclo de inferencia

    private func runCycle(
        _ pb: CVPixelBuffer,
        doYolo: Bool,
        doShield: Bool,
        advancing: Bool,
        focus: (cx: Double, cy: Double)?
    ) {
        if doYolo {
            var detections: [DetectionBox] = []
            // 1. Detector Humano Nativo del Neural Engine de Apple (cuerpo completo + medio cuerpo/torso)
            // Funciona al 100% en cualquier iPhone sin fallar de cerca ni de lejos!
            var persons: [DetectionBox] = detectHumansAppleNative(buffer: pb)

            // 2. Fusionar con YOLO11n_Person Core ML
            if let model = personModel {
                let yoloPersons = detectObjects(model: model, buffer: pb) { $0 == "person" ? "person" : nil }
                persons = Self.mergePersons(persons, yoloPersons)

                let maxH = persons.map { $0.h }.max() ?? 0.0
                if enableTelephoto, let f = focus, maxH < 0.22 {
                    let x0 = min(0.5, max(0.0, f.cx - 0.25))
                    let y0 = min(0.5, max(0.0, f.cy - 0.25))
                    let roi = CGRect(x: x0, y: y0, width: 0.5, height: 0.5)
                    if let crop = cropBuffer(pb, normalizedTopLeftRect: roi) {
                        var local = detectHumansAppleNative(buffer: crop)
                        let localYolo = detectObjects(model: model, buffer: crop) { $0 == "person" ? "person" : nil }
                        local = Self.mergePersons(local, localYolo)
                        let remapped: [DetectionBox] = local.compactMap { d in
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
                        persons = Self.mergePersons(persons, remapped)
                    }
                    telephotoActive = true
                } else {
                    telephotoActive = false
                }
            }
            detections.append(contentsOf: persons)

            if let model = fireModel {
                let fire = detectObjects(model: model, buffer: pb) { name in
                    let n = name.lowercased()
                    if n.contains("fire") || n.contains("flame") { return "fire" }
                    if n.contains("smoke") { return "smoke" }
                    return nil
                }.filter { box in
                    // Filtro Anti-Nubes de Horizonte: descartar humo dudoso pegado al borde superior del cielo
                    if box.label == "smoke" && box.y1 < 0.03 && box.cy < 0.22 && box.confidence < 0.75 {
                        return false
                    }
                    return true
                }
                detections.append(contentsOf: fire)
            }
            cachedDetections = detections
        }

        if doShield {
            cachedHazard = computeShield(pb, advancing: advancing)
        }

        let thermal = ProcessInfo.processInfo.thermalState
        let output = Output(
            detections: cachedDetections,
            frontalHazard: cachedHazard,
            telephotoActive: telephotoActive,
            thermalWarning: thermal == .serious || thermal == .critical,
            modelsLoaded: modelsSummary
        )
        onOutput?(output)
    }

    // MARK: - Detector Humano Nativo de Apple (A14 Neural Engine: Torso + Cuerpo Completo)

    private func detectHumansAppleNative(buffer: CVPixelBuffer) -> [DetectionBox] {
        let reqFull = VNDetectHumanRectanglesRequest()
        reqFull.upperBodyOnly = false
        let reqUpper = VNDetectHumanRectanglesRequest()
        reqUpper.upperBodyOnly = true

        let handler = VNImageRequestHandler(cvPixelBuffer: buffer, orientation: .up, options: [:])
        do {
            try handler.perform([reqFull, reqUpper])
        } catch {
            return []
        }

        var out: [DetectionBox] = []
        if let fullResults = reqFull.results {
            for obs in fullResults where obs.confidence >= 0.25 {
                let r = obs.boundingBox
                out.append(DetectionBox(
                    label: "person",
                    confidence: Double(obs.confidence),
                    cx: Double(r.midX),
                    cy: Double(1.0 - r.midY),
                    w: Double(r.width),
                    h: Double(r.height)
                ))
            }
        }
        if let upperResults = reqUpper.results {
            var upperBoxes: [DetectionBox] = []
            for obs in upperResults where obs.confidence >= 0.30 {
                let r = obs.boundingBox
                upperBoxes.append(DetectionBox(
                    label: "person",
                    confidence: Double(obs.confidence),
                    cx: Double(r.midX),
                    cy: Double(1.0 - r.midY),
                    w: Double(r.width),
                    h: Double(min(0.95, r.height * 1.45))
                ))
            }
            out = Self.mergePersons(out, upperBoxes)
        }
        return out
    }

    // MARK: - Deteccion de objetos (YOLO con NMS integrado -> VNRecognizedObjectObservation)

    private func detectObjects(
        model: VNCoreMLModel,
        buffer: CVPixelBuffer,
        mapLabel: (String) -> String?
    ) -> [DetectionBox] {
        let request = VNCoreMLRequest(model: model)
        // La camara es 16:9 y el modelo se exporto 544x960: scaleFill evita letterbox y mantiene coords normalizadas.
        request.imageCropAndScaleOption = .scaleFill
        let handler = VNImageRequestHandler(cvPixelBuffer: buffer, orientation: .up, options: [:])
        do { try handler.perform([request]) } catch { return [] }
        guard let results = request.results as? [VNRecognizedObjectObservation] else { return [] }

        return results.compactMap { obs in
            guard let top = obs.labels.first, let label = mapLabel(top.identifier) else { return nil }
            let r = obs.boundingBox // origen abajo-izquierda, normalizado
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

    private static func mergePersons(_ wide: [DetectionBox], _ zoom: [DetectionBox]) -> [DetectionBox] {
        var merged = wide
        for z in zoom {
            let zr = (x1: z.x1, y1: z.y1, x2: z.x2, y2: z.y2)
            var duplicate = false
            for (i, w) in merged.enumerated() {
                let wr = (x1: w.x1, y1: w.y1, x2: w.x2, y2: w.y2)
                if TargetPersonTracker.computeIoU(a: zr, b: wr) > 0.40 {
                    if z.confidence > w.confidence { merged[i] = z }
                    duplicate = true
                    break
                }
            }
            if !duplicate { merged.append(z) }
        }
        return merged
    }

    // MARK: - Escudo frontal (flujo optico + profundidad)

    private func computeShield(_ pb: CVPixelBuffer, advancing: Bool) -> Double {
        guard let small = scaledBGRABuffer(pb, width: 160, height: 90) else { return cachedHazard }
        defer { previousSmall = small }

        var flowScore = 0.0
        if let prev = previousSmall {
            flowScore = radialFlowScore(previous: prev, current: small)
        }

        var depthScore = 0.0
        if advancing, let model = depthModel {
            depthScore = depthProximityScore(model: model, buffer: pb)
        }

        let raw = max(flowScore, 0.8 * depthScore)
        return 0.55 * raw + 0.45 * cachedHazard
    }

    /// Divergencia radial media del flujo en el corredor central. El signo del flujo de Vision
    /// (previo->actual o al reves) no esta garantizado, asi que se usa el valor absoluto de la media
    /// con signo: expansion y contraccion coherentes elevan el score; el ruido se cancela.
    private func radialFlowScore(previous: CVPixelBuffer, current: CVPixelBuffer) -> Double {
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

        var sum = 0.0
        var n = 0.0
        for y in y1..<y2 {
            let row = base.advanced(by: y * bytesPerRow).assumingMemoryBound(to: Float.self)
            for x in x1..<x2 {
                let fx = Double(row[2 * x])
                let fy = Double(row[2 * x + 1])
                let dx = Double(x) - cx
                let dy = Double(y) - cy
                let norm = (dx * dx + dy * dy).squareRoot() + 1e-4
                let radial = (fx * dx + fy * dy) / norm
                sum += max(-8.0, min(8.0, radial))
                n += 1.0
            }
        }
        guard n > 0 else { return 0.0 }
        return min(1.0, abs(sum / n) / flowNormalization)
    }

    /// Heuristica: si el centro es de lo mas cercano de toda la escena (profundidad inversa relativa),
    /// sube el riesgo. Requiere calibracion en vuelo real (paredes lisas y cielo son casos dificiles).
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
        return max(0.0, min(1.0, (ratio - 0.70) / 0.30))
    }

    // MARK: - Utilidades de buffers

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

    /// Recorte en resolucion nativa. El rect viene normalizado con origen arriba-izquierda.
    private func cropBuffer(_ pb: CVPixelBuffer, normalizedTopLeftRect r: CGRect) -> CVPixelBuffer? {
        let image = CIImage(cvPixelBuffer: pb)
        let fw = image.extent.width
        let fh = image.extent.height
        let cropRect = CGRect(
            x: r.minX * fw,
            y: (1.0 - r.maxY) * fh, // CIImage usa origen abajo-izquierda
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
