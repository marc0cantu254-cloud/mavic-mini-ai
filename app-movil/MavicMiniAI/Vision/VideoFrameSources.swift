//
//  VideoFrameSources.swift
//  MavicMiniAI
//
//  Fuentes de video intercambiables:
//   - PhoneCameraFrameSource: camara trasera del iPhone (modo simulacion, sin dron).
//   - DJIVideoFrameSource: video del Mavic Mini 1 via DJI MSDK v4 + DJIWidget (solo compila con los pods).
//

import Foundation
import AVFoundation
import CoreVideo

public protocol VideoFrameSource: AnyObject {
    var onFrame: ((CVPixelBuffer) -> Void)? { get set }
    func start()
    func stop()
}

// MARK: - Camara del iPhone (modo simulacion)

public final class PhoneCameraFrameSource: NSObject, VideoFrameSource, AVCaptureVideoDataOutputSampleBufferDelegate {
    public var onFrame: ((CVPixelBuffer) -> Void)?

    private let session = AVCaptureSession()
    private let sessionQueue = DispatchQueue(label: "com.mavicminiai.camera.session")
    private let outputQueue = DispatchQueue(label: "com.mavicminiai.camera.output", qos: .userInitiated)
    private var configured = false

    public func start() {
        AVCaptureDevice.requestAccess(for: .video) { [weak self] granted in
            guard granted, let self = self else { return }
            self.sessionQueue.async {
                if !self.configured { self.configure() }
                if !self.session.isRunning { self.session.startRunning() }
            }
        }
    }

    public func stop() {
        sessionQueue.async { [weak self] in
            guard let self = self, self.session.isRunning else { return }
            self.session.stopRunning()
        }
    }

    private func configure() {
        session.beginConfiguration()
        session.sessionPreset = .hd1280x720

        guard let device = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back),
              let input = try? AVCaptureDeviceInput(device: device),
              session.canAddInput(input) else {
            session.commitConfiguration()
            return
        }
        session.addInput(input)

        let output = AVCaptureVideoDataOutput()
        output.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA]
        output.alwaysDiscardsLateVideoFrames = true
        output.setSampleBufferDelegate(self, queue: outputQueue)
        if session.canAddOutput(output) { session.addOutput(output) }

        // App en horizontal (landscape right): el sensor ya entrega 16:9 en esa orientacion
        if let connection = output.connection(with: .video) {
            if #available(iOS 17.0, *) {
                if connection.isVideoRotationAngleSupported(0) { connection.videoRotationAngle = 0 }
            } else if connection.isVideoOrientationSupported {
                connection.videoOrientation = .landscapeRight
            }
        }
        session.commitConfiguration()
        configured = true
    }

    public func captureOutput(
        _ output: AVCaptureOutput,
        didOutput sampleBuffer: CMSampleBuffer,
        from connection: AVCaptureConnection
    ) {
        guard let pb = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        onFrame?(pb)
    }
}

// MARK: - Video del Mavic Mini 1 (DJI MSDK v4 + DJIWidget)

#if canImport(DJISDK) && canImport(DJIWidget)
import UIKit
import DJISDK
import DJIWidget

/// Fuente de video de la camara del Mavic Mini 1.
/// Crea un UIView contenedor real para que DJIVideoPreviewer inicialice su contexto OpenGL/Metal
/// y entregue frames decodificados por hardware a videoProcessFrame.
public final class DJIVideoFrameSource: NSObject, VideoFrameSource, DJIVideoFeedListener, VideoFrameProcessor {
    public var onFrame: ((CVPixelBuffer) -> Void)?
    private var running = false
    private var hiddenPreviewView: UIView?

    public func start() {
        guard !running else { return }
        running = true
        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            let hostView = UIView(frame: CGRect(x: 0, y: 0, width: 1280, height: 720))
            hostView.isHidden = true
            if let window = UIApplication.shared.connectedScenes
                .compactMap({ $0 as? UIWindowScene })
                .first?.windows.first {
                window.insertSubview(hostView, at: 0)
            }
            self.hiddenPreviewView = hostView

            let previewer = DJIVideoPreviewer.instance()
            previewer?.setView(hostView)
            previewer?.type = .autoAdapt
            previewer?.enableHardwareDecode = true
            previewer?.enableFastUpload = true
            previewer?.registFrameProcessor(self)
            previewer?.start()
            DJISDKManager.videoFeeder()?.primaryVideoFeed.add(self, with: nil)
        }
    }

    public func stop() {
        guard running else { return }
        running = false
        DJISDKManager.videoFeeder()?.primaryVideoFeed.remove(self)
        DispatchQueue.main.async { [weak self] in
            DJIVideoPreviewer.instance()?.unSetView()
            DJIVideoPreviewer.instance()?.close()
            self?.hiddenPreviewView?.removeFromSuperview()
            self?.hiddenPreviewView = nil
        }
    }

    // DJIVideoFeedListener: H.264 crudo -> decodificador
    public func videoFeed(_ videoFeed: DJIVideoFeed, didUpdateVideoData videoData: Data) {
        videoData.withUnsafeBytes { (raw: UnsafeRawBufferPointer) in
            guard let base = raw.baseAddress else { return }
            let ptr = UnsafeMutablePointer<UInt8>(mutating: base.assumingMemoryBound(to: UInt8.self))
            DJIVideoPreviewer.instance()?.push(ptr, length: Int32(videoData.count))
        }
    }

    // VideoFrameProcessor
    public func videoProcessorEnabled() -> Bool { true }

    public func videoProcessFrame(_ frame: UnsafeMutablePointer<VideoFrameYUV>!) {
        guard let frame = frame else { return }

        if let fast = frame.pointee.cv_pixelbuffer_fastupload {
            let pb = unsafeBitCast(fast, to: CVPixelBuffer.self)
            onFrame?(pb)
            return
        }

        guard let luma = frame.pointee.luma,
              let cb = frame.pointee.chromaB,
              let cr = frame.pointee.chromaR else { return }
        let w = Int(frame.pointee.width)
        let h = Int(frame.pointee.height)
        if let pb = Self.makeNV12(luma: luma, cb: cb, cr: cr, width: w, height: h) {
            onFrame?(pb)
        }
    }

    /// I420 (planar) -> NV12 (bi-planar). Asume stride = width (luma) y width/2 (croma).
    private static func makeNV12(
        luma: UnsafePointer<UInt8>,
        cb: UnsafePointer<UInt8>,
        cr: UnsafePointer<UInt8>,
        width: Int,
        height: Int
    ) -> CVPixelBuffer? {
        var out: CVPixelBuffer?
        let attrs: [String: Any] = [kCVPixelBufferIOSurfacePropertiesKey as String: [String: Any]()]
        guard CVPixelBufferCreate(
            kCFAllocatorDefault, width, height,
            kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, attrs as CFDictionary, &out
        ) == kCVReturnSuccess, let buf = out else { return nil }

        CVPixelBufferLockBaseAddress(buf, [])
        defer { CVPixelBufferUnlockBaseAddress(buf, []) }

        guard let yBase = CVPixelBufferGetBaseAddressOfPlane(buf, 0),
              let uvBase = CVPixelBufferGetBaseAddressOfPlane(buf, 1) else { return nil }
        let yStride = CVPixelBufferGetBytesPerRowOfPlane(buf, 0)
        let uvStride = CVPixelBufferGetBytesPerRowOfPlane(buf, 1)

        for row in 0..<height {
            memcpy(yBase + row * yStride, luma + row * width, width)
        }
        let cw = width / 2
        let ch = height / 2
        for row in 0..<ch {
            let dst = (uvBase + row * uvStride).assumingMemoryBound(to: UInt8.self)
            let rb = cb + row * cw
            let rr = cr + row * cw
            for x in 0..<cw {
                dst[2 * x] = rb[x]
                dst[2 * x + 1] = rr[x]
            }
        }
        return buf
    }
}
#endif
